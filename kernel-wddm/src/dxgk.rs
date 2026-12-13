//! WDDM 3.3 display miniport DDI (`displib!DxgkInitialize` + `DRIVER_INITIALIZATION_DATA` + `DxgkDdi*`).
//!
//! All 56 wired `DRIVER_INITIALIZATION_DATA` callback offsets (`0x608` B, `Version = 0x11007`) and
//! `DxgkInitialize` IOCTL handshakes are verified via REA (`[A]`) against `621.47` `nvlddmkm.sys`
//! (`DriverEntry` `0x1461f00b0`, `0x1461f2e10`, `0x1461f3f70`, `displib!DxgkInitialize` `0x1400e2b1c`).

use crate::admin::{
    clear_active_adapter_ctx, destroy_admin_device, ensure_admin_device_created,
    hook_major_functions, set_active_adapter_ctx,
};
use core::sync::atomic::{AtomicU32, Ordering};

static LIVE_ADAPTER_COUNT: AtomicU32 = AtomicU32::new(0);

pub(crate) struct GspLockGuard<'a> {
    lock: &'a AtomicU32,
}
impl<'a> GspLockGuard<'a> {
    #[inline(never)]
    pub(crate) fn acquire(lock: &'a AtomicU32) -> Self {
        while lock
            .compare_exchange_weak(0, 1, Ordering::Acquire, Ordering::Relaxed)
            .is_err()
        {
            // IRQL-safe spin (called at both PASSIVE_LEVEL and DISPATCH_LEVEL):
            // never call KeDelayExecutionThread while state_lock may be held at DISPATCH_LEVEL.
            unsafe { crate::nt::KeStallExecutionProcessor(5) };
            core::hint::spin_loop();
        }
        Self { lock }
    }
}
impl Drop for GspLockGuard<'_> {
    fn drop(&mut self) {
        self.lock.store(0, Ordering::Release);
    }
}
use crate::gsp_session::GspRuntimeSession;
use crate::hw_exec::HwExecManager;
use crate::klog;
use crate::nt::{
    CmResourceList, DbgPrintEx, DeviceObject, DriverObject, ExAllocatePool2, ExFreePoolWithTag,
    FileObject, Handle, IoBuildDeviceIoControlRequest, IoGetDeviceObjectPointer, IoStatusBlock,
    IofCallDriver, KEvent, KeDelayExecutionThread, KeInitializeEvent, KeQueryUnbiasedInterruptTime,
    KeWaitForSingleObject, MmGetPhysicalAddress, NtStatusRaw, ObReferenceObjectByHandle,
    ObfDereferenceObject, PsCreateSystemThread, PsTerminateSystemThread, Pvoid,
    RtlInitUnicodeString, UnicodeString, ZwClose, DPFLTR_ERROR_LEVEL, DPFLTR_IHVVIDEO_ID,
    NVWIN_POOL_TAG, POOL_FLAG_NON_PAGED,
};
use crate::pci::{extract_all_bars_from_cm_resource_list, try_function_level_reset, MappedBar0};
use crate::sync::SpinLock;
use core::ffi::c_void;
use core::mem::{offset_of, size_of};
use nv_win_abi::wddm::{
    is_supported_dxgk_interface_version, QueryAdapterInfoType,
    DRIVER_INITIALIZATION_DATA_SIZE_WDDM3_3, DXGKDDI_INTERFACE_VERSION_WDDM2_0,
    IOCTL_DXGK_INITIALIZE_V1, IOCTL_DXGK_INITIALIZE_V2, UMDRIVERPRIVATE_COMPACT_SIZE,
    UMDRIVERPRIVATE_SIZE_582, UMDRIVERPRIVATE_SIZE_621,
};
use nv_win_abi::NtStatus;
use nv_win_core::gpu::chip_arch::ArchFamily;
use nv_win_core::gpu::display::dcb::{parse_edid_detailed_timings, EdidTiming};
use nv_win_core::gpu::display::{DisplayEngine, DisplayMode};
use nv_win_core::gpu::GpuAdapter;
use nv_win_core::gpu::MmioAccess;
use nv_win_core::mmu::{
    encode_dual_pde0_v3, encode_pde_v3, encode_pte_v3_with_kind, Aperture, Protection, Pte,
    V3_PDE_INVALID,
};
use nv_win_core::rmapi::{
    dispatch_escape, fill_driver_caps_baseline, fill_gpu_mmu_caps, fill_node_metadata,
    fill_page_table_level_desc, fill_query_segment4_header, fill_segment_descriptor4,
    fill_umdriver_private, RmServer,
};
use nv_win_core::wddm_state::{WddmAllocationDesc, WddmState};

/// Kernel `dxgkrnl!DxgkInitialize` entry function returned by `\Device\DxgKrnl`
/// internal IOCTL `0x00230047` (or fallback `0x0023003F`).
type DxgkInitializeFn = unsafe extern "system" fn(
    *mut DriverObject,
    *const UnicodeString,
    *mut DriverInitializationData,
) -> NtStatusRaw;

/// WDK `DXGK_DEVICE_INFO` (`0x50` B) returned by `DxgkCbGetDeviceInformation` (`DXGKRNL_INTERFACE+0x18`).
#[repr(C)]
pub struct DxgkDeviceInfo {
    pub miniport_device_context: Pvoid,
    pub physical_device_object: *mut DeviceObject,
    pub device_registry_path: UnicodeString,
    pub translated_resource_list: *const CmResourceList,
    pub system_memory_size: u64,
    pub highest_physical_address: u64,
    pub agp_aperture_base: u64,
    pub agp_aperture_size: usize,
    pub docking_state: u32,
    pub _pad: u32,
}

/// Exact x64 WDK `DXGKARGCB_NOTIFY_INTERRUPT_DATA` (`d3dkmddi.h:1009`) for `DxgkCbNotifyInterrupt`.
/// Union arm starts at `+0x08` (8-byte aligned): `DmaCompleted` puts `SubmissionFenceId` at `+0x08`,
/// `NodeOrdinal` at `+0x0c`, and `EngineOrdinal` at `+0x10`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DxgkArgCbNotifyInterruptData {
    /// `DXGK_INTERRUPT_TYPE`: 1 = `DMA_COMPLETED`, 11 = `MONITORED_FENCE_SIGNALED`.
    pub interrupt_type: u32,
    pub _pad0: u32,
    pub submission_fence_id: u32,
    pub node_ordinal: u32,
    pub engine_ordinal: u32,
    pub _pad1: u32,
    pub payload_tail: [u64; 5],
}

const _: () = {
    assert!(offset_of!(DxgkArgCbNotifyInterruptData, interrupt_type) == 0x00);
    assert!(offset_of!(DxgkArgCbNotifyInterruptData, submission_fence_id) == 0x08);
    assert!(offset_of!(DxgkArgCbNotifyInterruptData, node_ordinal) == 0x0c);
    assert!(offset_of!(DxgkArgCbNotifyInterruptData, engine_ordinal) == 0x10);
};

/// Exact x64 WDDM `DXGKRNL_INTERFACE` (`dispmprt.h`) passed as arg 3 to `DxgkDdiStartDevice`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DxgkInterface {
    pub size: u32,
    pub version: u32,
    pub device_handle: Handle,
    /// `+0x10`: `DxgkCbEvalAcpiMethod`
    pub dxgk_cb_eval_acpi_method: Pvoid,
    /// `+0x18`: `DxgkCbGetDeviceInformation`
    pub dxgk_cb_get_device_information:
        Option<unsafe extern "system" fn(Handle, *mut DxgkDeviceInfo) -> NtStatusRaw>,
    /// `+0x20`: `DxgkCbIndicateChildStatus`
    pub dxgk_cb_indicate_child_status: Pvoid,
    /// `+0x28`: `DxgkCbMapMemory`
    pub dxgk_cb_map_memory: Pvoid,
    /// `+0x30`: `DxgkCbQueueDpc`
    pub dxgk_cb_queue_dpc: Option<unsafe extern "system" fn(Handle) -> u8>,
    /// `+0x38`: `DxgkCbQueryServices`
    pub dxgk_cb_query_services: Pvoid,
    /// `+0x40`: `DxgkCbReadDeviceSpace`
    pub dxgk_cb_read_device_space: Pvoid,
    /// `+0x48`: `DxgkCbSynchronizeExecution`
    pub dxgk_cb_synchronize_execution: Option<
        unsafe extern "system" fn(
            Handle,
            unsafe extern "system" fn(Pvoid) -> u8,
            Pvoid,
            u32,
            *mut u8,
        ) -> NtStatusRaw,
    >,
    /// `+0x50`: `DxgkCbUnmapMemory`
    pub dxgk_cb_unmap_memory: Pvoid,
    /// `+0x58`: `DxgkCbWriteDeviceSpace`
    pub dxgk_cb_write_device_space: Pvoid,
    /// `+0x60`: `DxgkCbIsDevicePresent`
    pub dxgk_cb_is_device_present: Pvoid,
    /// `+0x68..+0x78`: `GetHandleData`, `GetHandleParent`, `EnumHandleChildren`
    pub _reserved_68_80: [Pvoid; 3],
    /// `+0x80`: `DxgkCbNotifyInterrupt`
    pub dxgk_cb_notify_interrupt:
        Option<unsafe extern "system" fn(Handle, *const DxgkArgCbNotifyInterruptData)>,
    /// `+0x88`: `DxgkCbNotifyDpc`
    pub dxgk_cb_notify_dpc: Option<unsafe extern "system" fn(Handle)>,
    /// `+0x90`: `DxgkCbQueryVidPnInterface` — hands back the
    /// [`DxgkVidPnInterface`] for a functional VidPN (Wave 17 Part D).
    pub dxgk_cb_query_vid_pn_interface: Option<
        unsafe extern "system" fn(DxgkHVIDPN, u32, *mut *const DxgkVidPnInterface) -> NtStatusRaw,
    >,
    /// `+0x98`: `DxgkCbQueryMonitorInterface`
    pub dxgk_cb_query_monitor_interface: Pvoid,
}

const _: () = {
    assert!(offset_of!(DxgkInterface, device_handle) == 0x08);
    assert!(offset_of!(DxgkInterface, dxgk_cb_get_device_information) == 0x18);
    assert!(offset_of!(DxgkInterface, dxgk_cb_queue_dpc) == 0x30);
    assert!(offset_of!(DxgkInterface, dxgk_cb_synchronize_execution) == 0x48);
    assert!(offset_of!(DxgkInterface, dxgk_cb_notify_interrupt) == 0x80);
    assert!(offset_of!(DxgkInterface, dxgk_cb_notify_dpc) == 0x88);
    assert!(offset_of!(DxgkInterface, dxgk_cb_query_vid_pn_interface) == 0x90);
};

impl DxgkInterface {
    pub const fn empty() -> Self {
        Self {
            size: 0,
            version: 0,
            device_handle: core::ptr::null_mut(),
            dxgk_cb_eval_acpi_method: core::ptr::null_mut(),
            dxgk_cb_get_device_information: None,
            dxgk_cb_indicate_child_status: core::ptr::null_mut(),
            dxgk_cb_map_memory: core::ptr::null_mut(),
            dxgk_cb_queue_dpc: None,
            dxgk_cb_query_services: core::ptr::null_mut(),
            dxgk_cb_read_device_space: core::ptr::null_mut(),
            dxgk_cb_synchronize_execution: None,
            dxgk_cb_unmap_memory: core::ptr::null_mut(),
            dxgk_cb_write_device_space: core::ptr::null_mut(),
            dxgk_cb_is_device_present: core::ptr::null_mut(),
            _reserved_68_80: [core::ptr::null_mut(); 3],
            dxgk_cb_notify_interrupt: None,
            dxgk_cb_notify_dpc: None,
            dxgk_cb_query_vid_pn_interface: None,
            dxgk_cb_query_monitor_interface: core::ptr::null_mut(),
        }
    }
}

/// Deferred D3D12 GPU submission handed from `DxgkDdiSubmitCommandVirtual` (DISPATCH_LEVEL)
/// to `hw_completion_poller` (PASSIVE_LEVEL) so GPU-resident GPFIFO arrays can be read safely.
#[repr(C)]
#[derive(Copy, Clone)]
pub struct PendingD3dSub {
    pub ch: u32,
    pub node_ord: u32,
    pub eng_ord: u32,
    pub fence_id: u32,
    pub gp_va: u64,
    pub gp_count: u32,
    pub sub_gp_count: u32,
    pub sub_gp_va: u64,
    pub enqueued_us: u64,
}

impl PendingD3dSub {
    pub const fn zeroed() -> Self {
        Self {
            ch: 0,
            node_ord: 0,
            eng_ord: 0,
            fence_id: 0,
            gp_va: 0,
            gp_count: 0,
            sub_gp_count: 0,
            sub_gp_va: 0,
            enqueued_us: 0,
        }
    }
}

/// Per-adapter kernel context allocated in NonPagedPool during `DxgkDdiAddDevice`.
#[repr(C)]
pub struct WddmAdapterContext {
    pub physical_device_object: *mut DeviceObject,
    pub dxgk_interface: DxgkInterface,
    pub state_lock: SpinLock,
    pub bar0_map: MappedBar0,
    pub adapter_luid: u64,
    pub bar1_pa: u64,
    pub bar1_size: u64,
    pub d3d_q: [PendingD3dSub; 64],
    pub d3d_q_head: AtomicU32,
    pub d3d_q_tail: AtomicU32,
    pub gsp_session: *mut GspRuntimeSession,
    pub hw_exec: *mut HwExecManager,
    pub poller_thread: Pvoid,
    pub poller_stop: AtomicU32,
    pub gsp_lock: AtomicU32,
    pub last_completed_fence: [AtomicU32; 8],
    pub adapter: GpuAdapter,
    pub rm_server: RmServer,
    pub wddm_state: WddmState,
    pub display: DisplayEngine,
}

/// NonPagedPool wrapper handed back to `dxgkrnl` as `hDevice` from `DxgkDdiCreateDevice`.
#[repr(C)]
struct WddmDeviceWrapper {
    adapter: *mut WddmAdapterContext,
    handle: u32,
}

/// NonPagedPool wrapper handed back to `dxgkrnl` as `hContext` from `DxgkDdiCreateContext`.
#[repr(C)]
struct WddmContextWrapper {
    adapter: *mut WddmAdapterContext,
    handle: u32,
    node_ordinal: u32,
}

/// NonPagedPool wrapper handed back to `dxgkrnl` as `hKmdProcess` from `DxgkDdiCreateProcess`.
#[repr(C)]
struct WddmProcessWrapper {
    adapter: *mut WddmAdapterContext,
    handle: u32,
}

/// NonPagedPool wrapper handed back to `dxgkrnl` as `hAllocation` from `DxgkDdiCreateAllocation`.
#[repr(C)]
struct WddmAllocationWrapper {
    adapter: *mut WddmAdapterContext,
    handle: u32,
    _pad: u32,
    size: u64,
}

/// NonPagedPool wrapper handed back to `dxgkrnl` as `hHwQueue` from `DxgkDdiCreateHwQueue`.
#[repr(C)]
struct WddmHwQueueWrapper {
    adapter: *mut WddmAdapterContext,
    handle: u32,
}

/// Subset of WDDM `DXGK_START_INFO` handed to `DxgkDdiStartDevice`.
#[repr(C)]
pub struct DxgkStartInfo {
    pub required_dma_queue_entry: u32,
    pub adapter_guid: [u8; 16],
    pub adapter_luid_low: u32,
    pub adapter_luid_high: i32,
    pub flags: u32,
}

/// Exact WDDM `DXGKARG_ESCAPE` layout verified against `nvlddmkm.sys` (`0x140e4d14d..0x140e4d170`).
#[repr(C)]
pub struct DxgkArgEscape {
    pub h_device: Pvoid,
    pub flags: u32,
    pub _pad0: u32,
    pub private_driver_data: Pvoid,
    pub private_driver_data_size: u32,
    pub _pad1: u32,
    pub h_context: Pvoid,
}

/// Exact WDDM `DXGKARG_QUERYADAPTERINFO` layout verified against `nvlddmkm.sys` (`0x141890de8..0x141890f85`).
#[repr(C)]
pub struct DxgkArgQueryAdapterInfo {
    pub r#type: u32,
    pub _pad0: u32,
    pub input_data: Pvoid,
    pub input_data_size: u32,
    pub _pad1: u32,
    pub output_data: Pvoid,
    pub output_data_size: u32,
    pub flags: u32,
    pub h_kmd_process_handle: Pvoid,
}

/// WDDM `DXGKARG_CREATEDEVICE` (`+0x00`: `hDevice` in/out, `+0x08`: `Flags`).
#[repr(C)]
pub struct DxgkArgCreateDevice {
    pub h_device: Pvoid,
    pub flags: u32,
    pub _pad: u32,
}

/// Exact WDK `DXGK_CONTEXTINFO` (`0x20` B, 4-byte aligned, starts at `+0x24` inside `DXGKARG_CREATECONTEXT`).
#[repr(C)]
pub struct DxgkContextInfo {
    pub dma_buffer_size: u32,
    pub dma_buffer_segment_set: u32,
    pub dma_buffer_private_data_size: u32,
    pub allocation_list_size: u32,
    pub patch_location_list_size: u32,
    pub reserved: u32,
    pub caps: u32,
    pub paging_companion_node_id: u32,
}

/// Exact WDK `DXGKARG_CREATECONTEXT` (`+0x00`: `hContext` in/out, `+0x08`: `NodeOrdinal`,
/// `+0x0c`: `EngineAffinity`, `+0x10`: `Flags`, `+0x18`: `pPrivateDriverData`,
/// `+0x20`: `PrivateDriverDataSize`, `+0x24`: `ContextInfo`).
#[repr(C)]
pub struct DxgkArgCreateContext {
    pub h_context: Pvoid,
    pub node_ordinal: u32,
    pub engine_affinity: u32,
    pub flags: u32,
    pub _pad: u32,
    pub private_driver_data: Pvoid,
    pub private_driver_data_size: u32,
    pub context_info: DxgkContextInfo,
    pub _pad_tail: u32,
}

const _: () = {
    assert!(core::mem::offset_of!(DxgkArgCreateContext, private_driver_data) == 0x18);
    assert!(core::mem::offset_of!(DxgkArgCreateContext, private_driver_data_size) == 0x20);
    assert!(core::mem::offset_of!(DxgkArgCreateContext, context_info) == 0x24);
    assert!(size_of::<DxgkContextInfo>() == 0x20);
    assert!(size_of::<DxgkArgCreateContext>() == 0x48);
};

/// Exact x64 WDK `DXGKARG_SUBMITCOMMAND` (`d3dkmddi.h`, `0x60` B).
#[repr(C)]
pub struct DxgkArgSubmitCommand {
    pub h_context: Pvoid,
    pub dma_buffer_segment_id: u32,
    pub _pad0: u32,
    pub dma_buffer_physical_address: u64,
    pub dma_buffer_size: u32,
    pub dma_buffer_submission_start_offset: u32,
    pub dma_buffer_submission_end_offset: u32,
    pub _pad1: u32,
    pub dma_buffer_private_data: Pvoid,
    pub dma_buffer_private_data_size: u32,
    pub dma_buffer_private_data_start_offset: u32,
    pub dma_buffer_private_data_end_offset: u32,
    pub submission_fence_id: u32,
    pub vid_pn_source_id: u32,
    pub flip_interval: u32,
    pub flags: u32,
    pub engine_ordinal: u32,
    pub dma_buffer_virtual_address: u64,
    pub node_ordinal: u32,
    pub _pad2: u32,
}

const _: () = {
    assert!(offset_of!(DxgkArgSubmitCommand, dma_buffer_physical_address) == 0x10);
    assert!(offset_of!(DxgkArgSubmitCommand, dma_buffer_size) == 0x18);
    assert!(offset_of!(DxgkArgSubmitCommand, submission_fence_id) == 0x3c);
    assert!(offset_of!(DxgkArgSubmitCommand, engine_ordinal) == 0x4c);
    assert!(offset_of!(DxgkArgSubmitCommand, dma_buffer_virtual_address) == 0x50);
    assert!(offset_of!(DxgkArgSubmitCommand, node_ordinal) == 0x58);
};

/// Exact x64 WDK `DXGKARG_SUBMITCOMMANDVIRTUAL` (`d3dkmddi.h:5344`, `0x40` B).
#[repr(C)]
pub struct DxgkArgSubmitCommandVirtual {
    pub h_context: Pvoid,
    pub dma_buffer_virtual_address: u64,
    pub dma_buffer_size: u32,
    pub _pad0: u32,
    pub dma_buffer_private_data: Pvoid,
    pub dma_buffer_private_data_size: u32,
    pub dma_buffer_umd_private_data_size: u32,
    pub submission_fence_id: u32,
    pub vid_pn_source_id: u32,
    pub flip_interval: u32,
    pub flags: u32,
    pub engine_ordinal: u32,
    pub node_ordinal: u32,
}

const _: () = {
    assert!(offset_of!(DxgkArgSubmitCommandVirtual, dma_buffer_private_data) == 0x18);
    assert!(offset_of!(DxgkArgSubmitCommandVirtual, dma_buffer_private_data_size) == 0x20);
    assert!(
        offset_of!(
            DxgkArgSubmitCommandVirtual,
            dma_buffer_umd_private_data_size
        ) == 0x24
    );
    assert!(offset_of!(DxgkArgSubmitCommandVirtual, submission_fence_id) == 0x28);
    assert!(offset_of!(DxgkArgSubmitCommandVirtual, flags) == 0x34);
    assert!(offset_of!(DxgkArgSubmitCommandVirtual, engine_ordinal) == 0x38);
    assert!(offset_of!(DxgkArgSubmitCommandVirtual, node_ordinal) == 0x3c);
    assert!(size_of::<DxgkArgSubmitCommandVirtual>() == 0x40);
};

/// WDDM `DXGKARG_PREEMPTCOMMAND` subset (`+0x00`: `PreemptionFenceId`, `+0x04`: `NodeOrdinal`).
#[repr(C)]
pub struct DxgkArgPreemptCommand {
    pub preemption_fence_id: u32,
    pub node_ordinal: u32,
    pub engine_ordinal: u32,
    pub flags: u32,
}

/// WDDM `DXGK_CHILD_STATUS` subset (`+0x00`: `Type`, `+0x04`: `ChildUid`, `+0x08`: `HotPlug.Connected`).
#[repr(C)]
pub struct DxgkChildStatus {
    pub r#type: u32,
    pub child_uid: u32,
    pub value: u8,
    pub _pad: [u8; 7],
}

/// WDDM `DXGK_DEVICE_DESCRIPTOR` (`+0x00`: `DescriptorOffset`, `+0x04`: `DescriptorLength`, `+0x08`: `DescriptorBuffer`).
#[repr(C)]
pub struct DxgkDeviceDescriptor {
    pub descriptor_offset: u32,
    pub descriptor_length: u32,
    pub descriptor_buffer: Pvoid,
}

/// WDDM `DXGKARG_ISSUPPORTEDVIDPN` (`+0x00`: `hDesiredVidPn`, `+0x08`: `IsVidPnSupported`).
#[repr(C)]
pub struct DxgkArgIsSupportedVidPn {
    pub h_desired_vid_pn: Pvoid,
    pub is_vid_pn_supported: u8,
    pub _pad: [u8; 7],
}

/// WDDM `DXGKARG_RECOMMENDFUNCTIONALVIDPN` (48 bytes): two reserved fields,
/// the output `hRecommendedFunctionalVidPn` handle, a `RequestReason` enum,
/// and private driver data. Layout verified against the WDK docs
/// (learn.microsoft.com, _DXGKARG_RECOMMENDFUNCTIONALVIDPN).
#[repr(C)]
pub struct DxgkArgRecommendFunctionalVidPn {
    pub number_of_vid_pn_targets: u32,
    pub _pad0: u32,
    pub p_vid_pn_target_prioritization_vector: Pvoid,
    pub h_recommended_functional_vid_pn: Pvoid,
    pub request_reason: u32,
    pub _pad1: u32,
    pub p_private_driver_data: Pvoid,
    pub private_driver_data_size: u32,
    pub _pad2: u32,
}

const _: () = assert!(size_of::<DxgkArgRecommendFunctionalVidPn>() == 48);
const _: () = assert!(
    offset_of!(
        DxgkArgRecommendFunctionalVidPn,
        h_recommended_functional_vid_pn
    ) == 16
);
const _: () = assert!(offset_of!(DxgkArgRecommendFunctionalVidPn, request_reason) == 24);

/// WDDM `D3DKMDT_VIDPN_PRESENT_PATH` header (first 28 bytes: source, target, importance, transformation).
/// Used by `DxgkDdiUpdateActiveVidPnPresentPath` to log the present path configuration.
#[repr(C)]
pub struct DxgkVidPnPresentPathHeader {
    pub vid_pn_source_id: u32,
    pub vid_pn_target_id: u32,
    pub importance_ordinal: i32,
    pub scaling: i32,
    pub scaling_support: u32,
    pub rotation: i32,
    pub rotation_support: u32,
}

const _: () = assert!(size_of::<DxgkVidPnPresentPathHeader>() == 28);
const _: () = assert!(offset_of!(DxgkVidPnPresentPathHeader, vid_pn_source_id) == 0);
const _: () = assert!(offset_of!(DxgkVidPnPresentPathHeader, vid_pn_target_id) == 4);
const _: () = assert!(offset_of!(DxgkVidPnPresentPathHeader, importance_ordinal) == 8);
const _: () = assert!(offset_of!(DxgkVidPnPresentPathHeader, scaling) == 12);
const _: () = assert!(offset_of!(DxgkVidPnPresentPathHeader, rotation) == 20);

/// WDDM `DXGKARG_SETVIDPNSOURCEADDRESS` (`+0x00`: `VidPnSourceId`, `+0x04`: `PrimarySegment`, `+0x08`: `PrimaryAddress`).
#[repr(C)]
pub struct DxgkArgSetVidPnSourceAddress {
    pub vid_pn_source_id: u32,
    pub primary_segment: u32,
    pub primary_address: u64,
    pub h_allocation: Pvoid,
    pub context_count: u32,
    pub _pad: u32,
}

/// WDDM `DXGKARG_SETVIDPNSOURCEVISIBILITY` (`+0x00`: `VidPnSourceId`, `+0x04`: `Visible`).
#[repr(C)]
pub struct DxgkArgSetVidPnSourceVisibility {
    pub vid_pn_source_id: u32,
    pub visible: u8,
    pub _pad: [u8; 3],
}

/// WDDM `DXGKARG_GETSCANLINE` (`+0x00`: `VidPnTargetId`, `+0x04`: `InVerticalBlank`, `+0x08`: `ScanLine`).
#[repr(C)]
pub struct DxgkArgGetScanLine {
    pub vid_pn_target_id: u32,
    pub in_vertical_blank: u8,
    pub _pad: [u8; 3],
    pub scan_line: u32,
}

/// WDDM `DXGKARG_CONTROLINTERRUPT2` (`+0x00`: `InterruptType`, `+0x04`: `InterruptState`).
/// Passed **by value** (8 bytes in `RDX` on x64) to `DXGKDDI_CONTROLINTERRUPT2`.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DxgkArgControlInterrupt2 {
    pub interrupt_type: u32,
    pub interrupt_state: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkArgControlInterrupt2>() == 8);

/// WDDM `DXGKARG_CONTROLINTERRUPT3` (`+0x00`: `InterruptType`, `+0x04`: `InterruptState`, `+0x08`: `VidPnSourceId`).
#[repr(C)]
pub struct DxgkArgControlInterrupt3 {
    pub interrupt_type: u32,
    pub interrupt_state: u32,
    pub vid_pn_source_id: u32,
}

/// WDDM `DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY3` (d3dkmddi.h,
/// 64 bytes on x64): the full MPO3 flip argument. `pp_plates` is an array of
/// `PlaneCount` pointers to `DxgkMultiplaneOverlayPlane3`.
#[repr(C)]
pub struct DxgkArgSetVidPnSourceAddressMpo3 {
    pub vid_pn_source_id: u32,
    pub input_flags: u32,
    pub output_flags: u32,
    pub plane_count: u32,
    pub pp_planes: *mut *const DxgkMultiplaneOverlayPlane3,
    pub p_post_composition: Pvoid,
    pub duration: u64,
    pub p_hdr_meta_data: Pvoid,
    pub target_flip_time: i64,
}

const _: () = assert!(core::mem::size_of::<DxgkArgSetVidPnSourceAddressMpo3>() == 56);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo3, pp_planes) == 0x10);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo3, p_post_composition) == 0x18);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo3, duration) == 0x20);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo3, p_hdr_meta_data) == 0x28);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo3, target_flip_time) == 0x30);

/// WDDM `DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES3` (d3dkmddi.h): overlay plane
/// attributes. Three `RECT`s (16 bytes each: `left`, `top`, `right`, `bottom`
/// as `i32`), then rotation/blend/color-space/stretch enums, the SDR white
/// level in nits, and the dirty-rect list.
#[repr(C)]
pub struct DxgkMultiplaneOverlayAttributes3 {
    pub flags: u32,
    pub src_rect: DxgkRect,
    pub dst_rect: DxgkRect,
    pub clip_rect: DxgkRect,
    pub rotation: u32,
    pub blend: u32,
    pub color_space_type: u32,
    pub stretch_quality: u32,
    pub sdr_white_level: f32,
    pub dirty_rect_cnt: u32,
    pub p_dirty_rects: Pvoid,
}

/// WDDM `RECT` (windef.h): four signed coordinates.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkRect {
    pub left: i32,
    pub top: i32,
    pub right: i32,
    pub bottom: i32,
}

const _: () = assert!(core::mem::size_of::<DxgkRect>() == 16);
const _: () = assert!(core::mem::size_of::<DxgkMultiplaneOverlayAttributes3>() == 88);
const _: () = assert!(core::mem::offset_of!(DxgkMultiplaneOverlayAttributes3, dst_rect) == 20);

/// WDDM `DXGK_MULTIPLANE_OVERLAY_PLANE3` (d3dkmddi.h): one overlay plane in
/// an MPO3 flip. `layer_index` 0 is the top plane; `present_id` is the
/// per-plane completion identifier; `input_flags`/`output_flags` are the
/// plane-specific flag unions; `plane_attributes` carries the geometry.
#[repr(C)]
pub struct DxgkMultiplaneOverlayPlane3 {
    pub layer_index: u32,
    pub present_id: u64,
    pub input_flags: u32,
    pub output_flags: u32,
    pub max_immediate_flip_line: i32,
    pub context_count: u32,
    pub pp_context_data: Pvoid,
    pub driver_private_data_size: u32,
    pub p_driver_private_data: Pvoid,
    pub plane_attributes: DxgkMultiplaneOverlayAttributes3,
}

const _: () = assert!(core::mem::size_of::<DxgkMultiplaneOverlayPlane3>() == 144);
const _: () = assert!(core::mem::offset_of!(DxgkMultiplaneOverlayPlane3, present_id) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkMultiplaneOverlayPlane3, input_flags) == 0x10);
const _: () = assert!(core::mem::offset_of!(DxgkMultiplaneOverlayPlane3, output_flags) == 0x14);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiplaneOverlayPlane3, max_immediate_flip_line) == 0x18);
const _: () = assert!(core::mem::offset_of!(DxgkMultiplaneOverlayPlane3, plane_attributes) == 0x38);

/// `DXGK_PLANE_SPECIFIC_INPUT_FLAGS` bits (d3dkmddi.h).
const PLANE_INPUT_ENABLED: u32 = 1 << 0;
const PLANE_INPUT_FLIP_IMMEDIATE: u32 = 1 << 1;
#[allow(dead_code)] // documented for the MPO3 DDI; not consumed yet
const PLANE_INPUT_FLIP_ON_NEXT_VSYNC: u32 = 1 << 2;

/// `DXGK_PLANE_SPECIFIC_OUTPUT_FLAGS` bits (d3dkmddi.h).
const PLANE_OUTPUT_FLIP_CONVERTED_TO_IMMEDIATE: u32 = 1 << 0;
#[allow(dead_code)] // documented for the MPO3 DDI; not consumed yet
const PLANE_OUTPUT_POST_PRESENT_NEEDED: u32 = 1 << 1;
#[allow(dead_code)] // documented for the MPO3 DDI; not consumed yet
const PLANE_OUTPUT_HSYNC_INTERRUPT_COMPLETION: u32 = 1 << 2;

// ── MPO2 structs for DxgkDdiCheckMultiPlaneOverlaySupport2 (slot 95) ─────────

/// WDDM `DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES2` (88 bytes): MPO2 plane attributes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkMultiPlaneOverlayAttributes2 {
    pub flags: u32,
    pub src_rect: DxgkRect,
    pub dst_rect: DxgkRect,
    pub clip_rect: DxgkRect,
    pub rotation: u32,
    pub blend: u32,
    pub video_frame_format: u32,
    pub color_space_type: u32,
    pub stereo_format: u32,
    pub stereo_left_view_frame0: u32,
    pub stereo_base_view_frame0: u32,
    pub stereo_flip_mode: u32,
    pub stretch_quality: u32,
    pub reserved1: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkMultiPlaneOverlayAttributes2>() == 92);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, src_rect) == 4);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, dst_rect) == 20);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, clip_rect) == 36);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, rotation) == 52);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, blend) == 56);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, video_frame_format) == 60);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, color_space_type) == 64);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, stereo_format) == 68);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, stereo_left_view_frame0) == 72);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, stereo_base_view_frame0) == 76);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, stereo_flip_mode) == 80);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes2, stretch_quality) == 84);

/// WDDM `DXGK_MULTIPLANE_OVERLAY_PLANE_WITH_SOURCE` (104 bytes): MPO2 plane with source.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkMultiPlaneOverlayPlaneWithSource {
    pub h_allocation: Pvoid,
    pub vid_pn_source_id: u32,
    pub layer_index: u32,
    pub plane_attributes: DxgkMultiPlaneOverlayAttributes2,
}

const _: () = assert!(core::mem::size_of::<DxgkMultiPlaneOverlayPlaneWithSource>() == 112);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlaneWithSource, h_allocation) == 0);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlaneWithSource, vid_pn_source_id) == 8);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlaneWithSource, layer_index) == 12);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlaneWithSource, plane_attributes) == 16);

/// WDDM `DXGK_CHECK_MULTIPLANE_OVERLAY_SUPPORT_RETURN_INFO` (4 bytes): return info union.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkCheckMultiPlaneOverlaySupportReturnInfo {
    pub raw: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkCheckMultiPlaneOverlaySupportReturnInfo>() == 4);

/// WDDM `DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT2` (24 bytes): arg for slot 95.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgCheckMultiPlaneOverlaySupport2 {
    pub plane_count: u32,
    pub _pad: u32,
    pub p_planes: *mut DxgkMultiPlaneOverlayPlaneWithSource,
    pub supported: i32,
    pub return_info: DxgkCheckMultiPlaneOverlaySupportReturnInfo,
}

const _: () = assert!(core::mem::size_of::<DxgkArgCheckMultiPlaneOverlaySupport2>() == 24);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport2, plane_count) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport2, p_planes) == 8);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport2, supported) == 16);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport2, return_info) == 20);

// ── Original MPO structs (slot 86: DxgkDdiCheckMultiPlaneOverlaySupport) ──

/// WDDM `DXGK_MULTIPLANE_OVERLAY_ATTRIBUTES` (84 bytes): original MPO plane attributes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkMultiPlaneOverlayAttributes {
    pub flags: u32,
    pub src_rect: DxgkRect,
    pub dst_rect: DxgkRect,
    pub clip_rect: DxgkRect,
    pub rotation: u32,
    pub blend: u32,
    pub video_frame_format: u32,
    pub ycbcr_flags: u32,
    pub stereo_format: u32,
    pub stereo_left_view_frame0: u32,
    pub stereo_base_view_frame0: u32,
    pub stereo_flip_mode: u32,
    pub stretch_quality: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkMultiPlaneOverlayAttributes>() == 88);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, flags) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, src_rect) == 4);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, dst_rect) == 20);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, clip_rect) == 36);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, rotation) == 52);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, blend) == 56);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, video_frame_format) == 60);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, ycbcr_flags) == 64);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, stereo_format) == 68);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, stereo_left_view_frame0) == 72);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, stereo_base_view_frame0) == 76);
const _: () =
    assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayAttributes, stereo_flip_mode) == 80);

/// WDDM `DXGK_CHECK_MULTIPLANE_OVERLAY_SUPPORT_PLANE` (96 bytes): plane for slot 86.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkCheckMultiPlaneOverlaySupportPlane {
    pub h_allocation: *mut core::ffi::c_void,
    pub vid_pn_source_id: u32,
    pub plane_attributes: DxgkMultiPlaneOverlayAttributes,
}

const _: () = assert!(core::mem::size_of::<DxgkCheckMultiPlaneOverlaySupportPlane>() == 104);
const _: () =
    assert!(core::mem::offset_of!(DxgkCheckMultiPlaneOverlaySupportPlane, h_allocation) == 0);
const _: () =
    assert!(core::mem::offset_of!(DxgkCheckMultiPlaneOverlaySupportPlane, vid_pn_source_id) == 8);
const _: () =
    assert!(core::mem::offset_of!(DxgkCheckMultiPlaneOverlaySupportPlane, plane_attributes) == 12);

/// WDDM `DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT` (24 bytes): arg for slot 86.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgCheckMultiPlaneOverlaySupport {
    pub plane_count: u32,
    pub _pad: u32,
    pub p_planes: *mut DxgkCheckMultiPlaneOverlaySupportPlane,
    pub supported: i32,
    pub return_info: DxgkCheckMultiPlaneOverlaySupportReturnInfo,
}

const _: () = assert!(core::mem::size_of::<DxgkArgCheckMultiPlaneOverlaySupport>() == 24);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport, plane_count) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport, p_planes) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport, supported) == 16);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport, return_info) == 20);
// ── Slot 81: DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay ──

/// WDDM `DXGK_MULTIPLANE_OVERLAY_PLANE` (120 bytes): plane for slot 81.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkMultiPlaneOverlayPlane {
    pub layer_index: u32,
    pub enabled: i32,
    pub allocation_segment: u32,
    pub _pad: u32,
    pub allocation_address: i64,
    pub h_allocation: *mut core::ffi::c_void,
    pub plane_attributes: DxgkMultiPlaneOverlayAttributes,
}

const _: () = assert!(core::mem::size_of::<DxgkMultiPlaneOverlayPlane>() == 120);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane, layer_index) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane, enabled) == 4);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane, allocation_segment) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane, allocation_address) == 16);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane, h_allocation) == 24);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane, plane_attributes) == 32);

/// WDDM `DXGK_MULTIPLANE_OVERLAY_PLANE2` (128 bytes): plane for slot 98.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkMultiPlaneOverlayPlane2 {
    pub layer_index: u32,
    pub enabled: i32,
    pub allocation_segment: u32,
    pub _pad: u32,
    pub allocation_address: i64,
    pub h_allocation: *mut core::ffi::c_void,
    pub plane_attributes: DxgkMultiPlaneOverlayAttributes2,
    pub _pad2: [u8; 4],
}

const _: () = assert!(core::mem::size_of::<DxgkMultiPlaneOverlayPlane2>() == 128);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane2, layer_index) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane2, enabled) == 4);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane2, allocation_segment) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane2, allocation_address) == 16);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane2, h_allocation) == 24);
const _: () = assert!(core::mem::offset_of!(DxgkMultiPlaneOverlayPlane2, plane_attributes) == 32);

/// WDDM `DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY` (560 bytes): arg for slot 81.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DxgkArgSetVidPnSourceAddressMpo {
    pub context_count: u32,
    pub _pad: u32,
    pub context: [*mut core::ffi::c_void; 65],
    pub flags: u32,
    pub vid_pn_source_id: u32,
    pub plane_count: u32,
    pub _pad2: u32,
    pub p_planes: *mut DxgkMultiPlaneOverlayPlane,
    pub duration: u32,
    pub _pad3: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkArgSetVidPnSourceAddressMpo>() == 560);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo, context_count) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo, context) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo, flags) == 528);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo, vid_pn_source_id) == 532);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo, plane_count) == 536);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo, p_planes) == 544);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo, duration) == 552);

/// WDDM `DXGKARG_SETVIDPNSOURCEADDRESSWITHMULTIPLANEOVERLAY2` (560 bytes): arg for slot 98.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DxgkArgSetVidPnSourceAddressMpo2 {
    pub context_count: u32,
    pub _pad: u32,
    pub context: [*mut core::ffi::c_void; 65],
    pub flags: u32,
    pub vid_pn_source_id: u32,
    pub plane_count: u32,
    pub _pad2: u32,
    pub p_planes: *mut DxgkMultiPlaneOverlayPlane2,
    pub duration: u32,
    pub _pad3: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkArgSetVidPnSourceAddressMpo2>() == 560);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo2, context_count) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo2, context) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo2, flags) == 528);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo2, vid_pn_source_id) == 532);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo2, plane_count) == 536);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo2, p_planes) == 544);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVidPnSourceAddressMpo2, duration) == 552);

// ── Slot 106: DxgkDdiPostMultiPlaneOverlayPresent ──

/// WDDM `DXGKARG_POSTMULTIPLANEOVERLAYPRESENT` (24 bytes): arg for slot 106.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgPostMultiPlaneOverlayPresent {
    pub vid_pn_target_id: u32,
    pub physical_adapter_mask: u32,
    pub layer_index: u32,
    pub _pad: u32,
    pub present_id: u64,
}

const _: () = assert!(core::mem::size_of::<DxgkArgPostMultiPlaneOverlayPresent>() == 24);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgPostMultiPlaneOverlayPresent, vid_pn_target_id) == 0);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgPostMultiPlaneOverlayPresent, physical_adapter_mask) == 4);
const _: () = assert!(core::mem::offset_of!(DxgkArgPostMultiPlaneOverlayPresent, layer_index) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkArgPostMultiPlaneOverlayPresent, present_id) == 16);

// ── Slot 107: DxgkDdiValidateUpdateAllocationProperty ──

/// WDDM `DXGKARG_VALIDATEUPDATEALLOCPROPERTY` (24 bytes): arg for slot 107.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgValidateUpdateAllocationProperty {
    pub h_allocation: *mut core::ffi::c_void,
    pub supported_segment_set: u32,
    pub preferred_segment: u32,
    pub flags: u32,
    pub property_mask_value: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkArgValidateUpdateAllocationProperty>() == 24);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgValidateUpdateAllocationProperty, h_allocation) == 0);
const _: () = assert!(
    core::mem::offset_of!(
        DxgkArgValidateUpdateAllocationProperty,
        supported_segment_set
    ) == 8
);
const _: () = assert!(
    core::mem::offset_of!(DxgkArgValidateUpdateAllocationProperty, preferred_segment) == 12
);
const _: () = assert!(core::mem::offset_of!(DxgkArgValidateUpdateAllocationProperty, flags) == 16);
const _: () = assert!(
    core::mem::offset_of!(DxgkArgValidateUpdateAllocationProperty, property_mask_value) == 20
);

// ── Slot 108: DxgkDdiControlModeBehavior ──

/// WDDM `DXGK_MODE_BEHAVIOR_FLAGS` (4 bytes): mode behavior flags union.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkModeBehaviorFlags {
    pub value: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkModeBehaviorFlags>() == 4);

/// WDDM `DXGKARG_CONTROLMODEBEHAVIOR` (12 bytes): control mode behavior arguments.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgControlModeBehavior {
    pub request: DxgkModeBehaviorFlags,
    pub satisfied: DxgkModeBehaviorFlags,
    pub not_satisfied: DxgkModeBehaviorFlags,
}

const _: () = assert!(core::mem::size_of::<DxgkArgControlModeBehavior>() == 12);
const _: () = assert!(core::mem::offset_of!(DxgkArgControlModeBehavior, request) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgControlModeBehavior, satisfied) == 4);
const _: () = assert!(core::mem::offset_of!(DxgkArgControlModeBehavior, not_satisfied) == 8);

// ── Slot 109: DxgkDdiUpdateMonitorLinkInfo ──

/// WDDM `DXGK_MONITORLINKINFO_USAGEHINTS` (4 bytes): usage hints union.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkMonitorLinkInfoUsageHints {
    pub value: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkMonitorLinkInfoUsageHints>() == 4);

/// WDDM `DXGK_MONITORLINKINFO_CAPABILITIES` (4 bytes): capabilities union.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkMonitorLinkInfoCapabilities {
    pub value: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkMonitorLinkInfoCapabilities>() == 4);

/// WDK `D3DKMDT_WIRE_FORMAT_AND_PREFERENCE` (4 bytes): wire format and preference union.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkWireFormatAndPreference {
    pub value: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkWireFormatAndPreference>() == 4);

/// WDDM `DXGK_MONITORLINKINFO` (12 bytes): monitor link info.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkMonitorLinkInfo {
    pub usage_hints: DxgkMonitorLinkInfoUsageHints,
    pub capabilities: DxgkMonitorLinkInfoCapabilities,
    pub dithering_support: DxgkWireFormatAndPreference,
}

const _: () = assert!(core::mem::size_of::<DxgkMonitorLinkInfo>() == 12);
const _: () = assert!(core::mem::offset_of!(DxgkMonitorLinkInfo, usage_hints) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkMonitorLinkInfo, capabilities) == 4);
const _: () = assert!(core::mem::offset_of!(DxgkMonitorLinkInfo, dithering_support) == 8);

/// WDDM `DXGKARG_UPDATEMONITORLINKINFO` (16 bytes): update monitor link info arguments.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgUpdateMonitorLinkInfo {
    pub video_present_target_id: u32,
    pub monitor_link_info: DxgkMonitorLinkInfo,
}

const _: () = assert!(core::mem::size_of::<DxgkArgUpdateMonitorLinkInfo>() == 16);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgUpdateMonitorLinkInfo, video_present_target_id) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgUpdateMonitorLinkInfo, monitor_link_info) == 4);

// ── Slot 88: DxgkDdiFormatHistoryBuffer ──

/// WDDM `DXGKARG_HISTORYBUFFERPRECISION` (4 bytes): precision for history buffer formatting.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkHistoryBufferPrecision {
    pub precision_bits: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkHistoryBufferPrecision>() == 4);

/// WDDM `DXGKARG_FORMATHISTORYBUFFER` (40 bytes): arg for slot 88.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgFormatHistoryBuffer {
    pub p_history_buffer: *mut core::ffi::c_void,
    pub history_buffer_size: u32,
    pub _pad: u32,
    pub p_formatted_buffer: *mut core::ffi::c_void,
    pub formatted_buffer_size: u32,
    pub num_timestamps: u32,
    pub precision: DxgkHistoryBufferPrecision,
    pub offset: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkArgFormatHistoryBuffer>() == 40);
const _: () = assert!(core::mem::offset_of!(DxgkArgFormatHistoryBuffer, p_history_buffer) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgFormatHistoryBuffer, history_buffer_size) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkArgFormatHistoryBuffer, p_formatted_buffer) == 16);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgFormatHistoryBuffer, formatted_buffer_size) == 24);
const _: () = assert!(core::mem::offset_of!(DxgkArgFormatHistoryBuffer, num_timestamps) == 28);
const _: () = assert!(core::mem::offset_of!(DxgkArgFormatHistoryBuffer, precision) == 32);
const _: () = assert!(core::mem::offset_of!(DxgkArgFormatHistoryBuffer, offset) == 36);

// ── Slot 104: DxgkDdiCheckMultiPlaneOverlaySupport3 ──

/// WDDM `DXGKARG_CHECKMULTIPLANEOVERLAYSUPPORT3` (40 bytes): arg for slot 104.
/// Pointee arrays typed as raw double pointers (stubs never deref them).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgCheckMultiPlaneOverlaySupport3 {
    pub plane_count: u32,
    pub _pad: u32,
    pub pp_planes: *mut *mut core::ffi::c_void,
    pub post_composition_count: u32,
    pub _pad2: u32,
    pub pp_post_composition: *mut *mut core::ffi::c_void,
    pub supported: i32,
    pub return_info: DxgkCheckMultiPlaneOverlaySupportReturnInfo,
}

const _: () = assert!(core::mem::size_of::<DxgkArgCheckMultiPlaneOverlaySupport3>() == 40);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport3, plane_count) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport3, pp_planes) == 8);
const _: () = assert!(
    core::mem::offset_of!(
        DxgkArgCheckMultiPlaneOverlaySupport3,
        post_composition_count
    ) == 16
);
const _: () = assert!(
    core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport3, pp_post_composition) == 24
);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport3, supported) == 32);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgCheckMultiPlaneOverlaySupport3, return_info) == 36);

/// WDDM `DXGKARG_CREATEOVERLAY` (88 bytes): arg for slot 49.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgCreateOverlay {
    pub vid_pn_source_id: u32,
    pub _pad: u32,
    pub overlay_info: DxgkOverlayInfo,
    pub h_overlay: *mut core::ffi::c_void,
}

const _: () = assert!(core::mem::size_of::<DxgkArgCreateOverlay>() == 88);
const _: () = assert!(core::mem::offset_of!(DxgkArgCreateOverlay, vid_pn_source_id) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgCreateOverlay, overlay_info) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkArgCreateOverlay, h_overlay) == 80);

/// WDDM `DXGKARG_RENDERGDI` (72 bytes): arg for slot 89.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgRenderGdi {
    pub p_command: *const core::ffi::c_void,
    pub command_length: u32,
    pub _pad0: u32,
    pub p_dma_buffer: *mut core::ffi::c_void,
    pub dma_buffer_gpu_virtual_address: u64,
    pub dma_size: u32,
    pub _pad1: u32,
    pub p_dma_buffer_private_data: *mut core::ffi::c_void,
    pub dma_buffer_private_data_size: u32,
    pub _pad2: u32,
    pub p_allocation_list: *mut core::ffi::c_void,
    pub allocation_list_size: u32,
    pub multipass_offset: u32,
}

const _: () = assert!(core::mem::size_of::<DxgkArgRenderGdi>() == 72);
const _: () = assert!(core::mem::offset_of!(DxgkArgRenderGdi, p_command) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgRenderGdi, command_length) == 8);
const _: () = assert!(core::mem::offset_of!(DxgkArgRenderGdi, p_dma_buffer) == 16);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgRenderGdi, dma_buffer_gpu_virtual_address) == 24);
const _: () = assert!(core::mem::offset_of!(DxgkArgRenderGdi, dma_size) == 32);
const _: () = assert!(core::mem::offset_of!(DxgkArgRenderGdi, p_dma_buffer_private_data) == 40);
const _: () = assert!(core::mem::offset_of!(DxgkArgRenderGdi, dma_buffer_private_data_size) == 48);
const _: () = assert!(core::mem::offset_of!(DxgkArgRenderGdi, p_allocation_list) == 56);
const _: () = assert!(core::mem::offset_of!(DxgkArgRenderGdi, allocation_list_size) == 64);
const _: () = assert!(core::mem::offset_of!(DxgkArgRenderGdi, multipass_offset) == 68);

/// WDDM `DXGKARG_SETVIDEOPROTECTEDREGION` (48 bytes): arg for slot 103.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgSetVideoProtectedRegion {
    pub physical_adapter_index: u32,
    pub segment_index: u32,
    pub vpr_index: u32,
    pub _pad: u32,
    pub current_start_offset: usize,
    pub current_size: usize,
    pub new_start_offset: usize,
    pub new_size: usize,
}

const _: () = assert!(core::mem::size_of::<DxgkArgSetVideoProtectedRegion>() == 48);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgSetVideoProtectedRegion, physical_adapter_index) == 0);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVideoProtectedRegion, segment_index) == 4);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVideoProtectedRegion, vpr_index) == 8);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgSetVideoProtectedRegion, current_start_offset) == 16);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVideoProtectedRegion, current_size) == 24);
const _: () =
    assert!(core::mem::offset_of!(DxgkArgSetVideoProtectedRegion, new_start_offset) == 32);
const _: () = assert!(core::mem::offset_of!(DxgkArgSetVideoProtectedRegion, new_size) == 40);

/// WDDM `D3DKMDT_HMONITORSOURCEMODESET` — an opaque handle for the OS-owned
/// monitor source mode set (a `DECLARE_HANDLE`: pointer-sized).
pub type DxgkHMonitorSourceModeSet = *mut core::ffi::c_void;

/// WDDM `D3DDDI_RATIONAL` (`+0x00`: `Numerator`, `+0x04`: `Denominator`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkRational {
    pub numerator: u32,
    pub denominator: u32,
}

/// WDDM `D3DKMDT_2DREGION` (`+0x00`: `cx`, `+0x04`: `cy`).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Dxgk2DRegion {
    pub cx: u32,
    pub cy: u32,
}

/// WDDM `D3DKMDT_VIDEO_SIGNAL_INFO` — the full 56-byte layout (x64).
/// `+0x00`: `VideoStandard`, `+0x04`: `TotalSize`, `+0x08`: `ActiveSize`,
/// `+0x10`: `VSyncFreq`, `+0x18`: `HSyncFreq`, `+0x28`: `PixelRate` (`SIZE_T`,
/// 4 bytes of C padding after `HSyncFreq`), `+0x30`: the `ScanLineOrdering`
/// union (bitfield form for WDDM 1.3+).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkVideoSignalInfo {
    pub video_standard: u32,
    pub total_size: Dxgk2DRegion,
    pub active_size: Dxgk2DRegion,
    pub vsync_freq: DxgkRational,
    pub hsync_freq: DxgkRational,
    pub pixel_rate: usize,
    /// Union: `AdditionalSignalInfo.ScanLineOrdering` (3-bit) |
    /// `VSyncFreqDivider` (6-bit) | `Reserved` (23-bit), or the plain
    /// `ScanLineOrdering` enum. Progressive = 1.
    pub scanline_ordering_bits: u32,
    pub _pad: u32,
}

/// `SIZE_T` forces 8-byte alignment, so C pads 4 bytes after `HSyncFreq`:
/// `PixelRate` lands at `+0x28` and the union at `+0x30` (total 56).
const _: () = assert!(size_of::<DxgkVideoSignalInfo>() == 56);
const _: () = assert!(offset_of!(DxgkVideoSignalInfo, pixel_rate) == 0x28);
const _: () = assert!(offset_of!(DxgkVideoSignalInfo, scanline_ordering_bits) == 0x30);

/// WDDM `D3DKMDT_MONITOR_SOURCE_MODE` — the full 96-byte layout (x64).
/// `+0x00`: `Id`, `+0x08`: `VideoSignalInfo` (C pads 4 bytes after `Id`: the
/// signal struct is 8-byte aligned through its `SIZE_T` `PixelRate`),
/// `+0x40`: `ColorBasis`, `+0x44`: `ColorCoeffDynamicRanges`, `+0x54`:
/// `Origin`, `+0x58`: `Preference`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkMonitorSourceMode {
    pub id: u32,
    pub video_signal_info: DxgkVideoSignalInfo,
    pub color_basis: u32,
    pub color_coeff_dynamic_ranges: [u32; 4],
    pub origin: u32,
    pub preference: u32,
}

const _: () = assert!(size_of::<DxgkMonitorSourceMode>() == 96);
const _: () = assert!(offset_of!(DxgkMonitorSourceMode, video_signal_info) == 8);
const _: () = assert!(offset_of!(DxgkMonitorSourceMode, color_basis) == 0x40);
const _: () = assert!(offset_of!(DxgkMonitorSourceMode, origin) == 0x54);
const _: () = assert!(offset_of!(DxgkMonitorSourceMode, preference) == 0x58);

/// WDDM `DXGK_MONITORSOURCEMODESET_INTERFACE` — the seven callbacks dxgkrnl
/// hands the driver in `RecommendMonitorModes` (no `Version` field; verified
/// against the MSDN ddi page and the ReactOS `d3dkmddi.h`).
#[repr(C)]
pub struct DxgkMonitorSourceModeSetInterface {
    pub pfn_get_num_modes:
        Option<unsafe extern "system" fn(DxgkHMonitorSourceModeSet, *mut usize) -> NtStatusRaw>,
    pub pfn_acquire_preferred_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHMonitorSourceModeSet,
            *mut *const DxgkMonitorSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_acquire_first_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHMonitorSourceModeSet,
            *mut *const DxgkMonitorSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_acquire_next_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHMonitorSourceModeSet,
            *const DxgkMonitorSourceMode,
            *mut *const DxgkMonitorSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_create_new_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHMonitorSourceModeSet,
            *mut *mut DxgkMonitorSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_add_mode: Option<
        unsafe extern "system" fn(
            DxgkHMonitorSourceModeSet,
            *const DxgkMonitorSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_release_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHMonitorSourceModeSet,
            *const DxgkMonitorSourceMode,
        ) -> NtStatusRaw,
    >,
}

/// WDDM `DXGKARG_RECOMMENDMONITORMODES` (`+0x00`: `VideoPresentTargetId`,
/// `+0x08`: `hMonitorSourceModeSet`, `+0x10`: `pMonitorSourceModeSetInterface`).
#[repr(C)]
pub struct DxgkArgRecommendMonitorModes {
    pub video_present_target_id: u32,
    pub _pad: u32,
    pub h_monitor_source_mode_set: DxgkHMonitorSourceModeSet,
    pub p_monitor_source_mode_set_interface: *const DxgkMonitorSourceModeSetInterface,
}

const _: () = assert!(size_of::<DxgkArgRecommendMonitorModes>() == 24);
const _: () = assert!(offset_of!(DxgkArgRecommendMonitorModes, h_monitor_source_mode_set) == 8);
const _: () = assert!(
    offset_of!(
        DxgkArgRecommendMonitorModes,
        p_monitor_source_mode_set_interface
    ) == 0x10
);

/// `D3DKMDT_VIDEO_SIGNAL_STANDARD::D3DKMDT_VSS_OTHER`
const VSS_OTHER: u32 = 255;
/// `D3DDDI_SCANLINEORDERING::D3DDDI_SCANLINEORDERING_PROGRESSIVE`
const SCANLINE_PROGRESSIVE: u32 = 1;
/// `D3DKMDT_COLOR_BASIS::D3DKMDT_CB_SRGB`
const CB_SRGB: u32 = 2;
/// `D3DKMDT_MONITOR_CAPABILITIES_ORIGIN::D3DKMDT_MCO_DRIVER`
const MCO_DRIVER: u32 = 5;
/// `D3DKMDT_MODE_PREFERENCE::D3DKMDT_MP_PREFERRED`
const MP_PREFERRED: u32 = 1;
/// `D3DKMDT_MODE_PREFERENCE::D3DKMDT_MP_NOTPREFERRED`
const MP_NOTPREFERRED: u32 = 2;

// ---------------------------------------------------------------------------
// Wave 17 Part D: VidPN source mode set plumbing (honest CommitVidPn).
// Layouts verified against the ReactOS WDK copies kept in `target/`
// (`d3dkmdt_ros8.h`, `d3dkmddi_ros8.h`) and the MSDN ddi pages.
// ---------------------------------------------------------------------------

/// WDDM `D3DKMDT_HVIDPN` (a `DECLARE_HANDLE`: pointer-sized).
pub type DxgkHVIDPN = *mut core::ffi::c_void;
/// WDDM `D3DKMDT_HVIDPNSOURCEMODESET` (a `DECLARE_HANDLE`: pointer-sized).
pub type DxgkHVidPnSourceModeSet = *mut core::ffi::c_void;
/// WDDM `D3DKMDT_HVIDPNTOPOLOGY` (a `DECLARE_HANDLE`: pointer-sized).
pub type DxgkHVIDPNTopology = *mut core::ffi::c_void;

/// WDDM `DXGKARG_RECOMMENDVIDPNTOPOLOGY` (`+0x00`: `hVidPnTopology`).
#[repr(C)]
pub struct DxgkArgRecommendVidPnTopology {
    pub h_vid_pn_topology: DxgkHVIDPNTopology,
}

const _: () = assert!(size_of::<DxgkArgRecommendVidPnTopology>() == 8);
const _: () = assert!(offset_of!(DxgkArgRecommendVidPnTopology, h_vid_pn_topology) == 0);

/// WDDM `D3DKMDT_VIDPN_HW_CAPABILITY` — 32-bit bitfield:
/// bit 0: DriverRotation, bit 1: DriverScaling, bit 2: DriverCloning,
/// bit 3: DriverColorConvert, bit 4: DriverLinkedAdapaterOutput,
/// bit 5: DriverRemoteDisplay, bits 6-31: Reserved.
pub type DxgkVidPnHWCaps = u32;

/// WDDM `DXGKARG_QUERYVIDPNHWCAPABILITY` (`+0x00`: `hFunctionalVidPn`,
/// `+0x08`: `SourceId`, `+0x0c`: `TargetId`, `+0x10`: `VidPnHWCaps`).
#[repr(C)]
pub struct DxgkArgQueryVidPnHWCaps {
    pub h_functional_vid_pn: DxgkHVIDPN,
    pub source_id: u32,
    pub target_id: u32,
    pub vid_pn_hw_caps: DxgkVidPnHWCaps,
}

const _: () = assert!(size_of::<DxgkArgQueryVidPnHWCaps>() == 24);
const _: () = assert!(offset_of!(DxgkArgQueryVidPnHWCaps, h_functional_vid_pn) == 0);
const _: () = assert!(offset_of!(DxgkArgQueryVidPnHWCaps, source_id) == 8);
const _: () = assert!(offset_of!(DxgkArgQueryVidPnHWCaps, target_id) == 12);
const _: () = assert!(offset_of!(DxgkArgQueryVidPnHWCaps, vid_pn_hw_caps) == 16);

/// WDDM `DXGKARG_QUERYCURRENTFENCE` (`+0x00`: `CurrentFence` [out],
/// `+0x08`: `NodeOrdinal` [in], `+0x0c`: `EngineOrdinal` [in]).
#[repr(C)]
pub struct DxgkArgQueryCurrentFence {
    pub current_fence: u64,
    pub node_ordinal: u32,
    pub engine_ordinal: u32,
}

const _: () = assert!(size_of::<DxgkArgQueryCurrentFence>() == 16);
const _: () = assert!(offset_of!(DxgkArgQueryCurrentFence, current_fence) == 0);
const _: () = assert!(offset_of!(DxgkArgQueryCurrentFence, node_ordinal) == 8);
const _: () = assert!(offset_of!(DxgkArgQueryCurrentFence, engine_ordinal) == 12);

/// WDDM `DXGKARG_RESETENGINE` (`+0x00`: `NodeOrdinal` [in],
/// `+0x04`: `EngineOrdinal` [in], `+0x08`: `LastAbortedFenceId` [out]).
#[repr(C)]
pub struct DxgkArgResetEngine {
    pub node_ordinal: u32,
    pub engine_ordinal: u32,
    pub last_aborted_fence_id: u32,
}

const _: () = assert!(size_of::<DxgkArgResetEngine>() == 12);
const _: () = assert!(offset_of!(DxgkArgResetEngine, node_ordinal) == 0);
const _: () = assert!(offset_of!(DxgkArgResetEngine, engine_ordinal) == 4);
const _: () = assert!(offset_of!(DxgkArgResetEngine, last_aborted_fence_id) == 8);

/// WDDM `DXGKARG_QUERYDEPENDENTENGINEGROUP` (12 bytes): the node and engine
/// whose dependent node ordinal mask is requested, and the mask the miniport
/// fills in (a bit set for each node the engine depends on).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgQueryDependentEngineGroup {
    pub node_ordinal: u32,
    pub engine_ordinal: u32,
    pub dependent_node_ordinal_mask: u32,
}

const _: () = assert!(size_of::<DxgkArgQueryDependentEngineGroup>() == 12);
const _: () = assert!(offset_of!(DxgkArgQueryDependentEngineGroup, node_ordinal) == 0);
const _: () = assert!(offset_of!(DxgkArgQueryDependentEngineGroup, engine_ordinal) == 4);
const _: () = assert!(
    offset_of!(
        DxgkArgQueryDependentEngineGroup,
        dependent_node_ordinal_mask
    ) == 8
);

/// WDDM `DXGKARG_QUERYENGINESTATUS` (12 bytes): the node and engine whose
/// progress is queried, and the `DXGK_ENGINESTATUS` the miniport fills in.
/// `DXGK_ENGINESTATUS` is a 4-byte union of `{Responsive:1, Reserved:31}` and
/// `Value:u32`, so it is modelled as a plain `u32` here.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgQueryEngineStatus {
    pub node_ordinal: u32,
    pub engine_ordinal: u32,
    pub engine_status: u32,
}

const _: () = assert!(size_of::<DxgkArgQueryEngineStatus>() == 12);
const _: () = assert!(offset_of!(DxgkArgQueryEngineStatus, node_ordinal) == 0);
const _: () = assert!(offset_of!(DxgkArgQueryEngineStatus, engine_ordinal) == 4);
const _: () = assert!(offset_of!(DxgkArgQueryEngineStatus, engine_status) == 8);

/// `DXGK_ENGINESTATUS.Responsive` bit (bit 0 of the union `Value`).
const DXGK_ENGINESTATUS_RESPONSIVE: u32 = 1;

/// WDDM `DXGKARG_GETSTANDARDALLOCATIONDRIVERDATA` (56 bytes): the standard
/// allocation type, a union of creation-data pointers, allocation and resource
/// private-driver-data buffers with their sizes, and the physical adapter index.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgGetStandardAllocationDriverData {
    pub standard_allocation_type: u32,
    pub _pad0: u32,
    pub p_create_data: *mut core::ffi::c_void,
    pub p_allocation_private_driver_data: *mut core::ffi::c_void,
    pub allocation_private_driver_data_size: u32,
    pub _pad1: u32,
    pub p_resource_private_driver_data: *mut core::ffi::c_void,
    pub resource_private_driver_data_size: u32,
    pub _pad2: u32,
    pub physical_adapter_index: u32,
    pub _pad3: u32,
}

const _: () = assert!(size_of::<DxgkArgGetStandardAllocationDriverData>() == 56);
const _: () = assert!(
    offset_of!(
        DxgkArgGetStandardAllocationDriverData,
        standard_allocation_type
    ) == 0
);
const _: () = assert!(offset_of!(DxgkArgGetStandardAllocationDriverData, p_create_data) == 8);
const _: () = assert!(
    offset_of!(
        DxgkArgGetStandardAllocationDriverData,
        p_allocation_private_driver_data
    ) == 16
);
const _: () = assert!(
    offset_of!(
        DxgkArgGetStandardAllocationDriverData,
        allocation_private_driver_data_size
    ) == 24
);
const _: () = assert!(
    offset_of!(
        DxgkArgGetStandardAllocationDriverData,
        p_resource_private_driver_data
    ) == 32
);
const _: () = assert!(
    offset_of!(
        DxgkArgGetStandardAllocationDriverData,
        resource_private_driver_data_size
    ) == 40
);
const _: () = assert!(
    offset_of!(
        DxgkArgGetStandardAllocationDriverData,
        physical_adapter_index
    ) == 48
);

/// WDDM `DXGKARG_CANCELCOMMAND` (slot 78, `DxgkDdiCancelCommand`).
///
/// Layout verified from `d3dkmddi.h` (tpn/winsdk-10) L2812-2844.
/// Total size: 112 bytes (x86-64, 8-byte alignment).
#[repr(C)]
pub struct DxgkArgCancelCommand {
    h_context: *mut c_void,
    p_dma_buffer: *mut c_void,
    dma_buffer_size: u32,
    dma_buffer_submission_start_offset: u32,
    dma_buffer_submission_end_offset: u32,
    _pad0: u32,
    p_dma_buffer_private_data: *mut c_void,
    dma_buffer_private_data_size: u32,
    dma_buffer_private_data_submission_start_offset: u32,
    dma_buffer_private_data_submission_end_offset: u32,
    _pad1: u32,
    p_allocation_list: *const c_void,
    allocation_list_size: u32,
    _pad2: u32,
    p_patch_location_list: *const c_void,
    patch_location_list_size: u32,
    patch_location_list_submission_start: u32,
    patch_location_list_submission_length: u32,
    _pad3: u32,
    dma_buffer_virtual_address: u64,
    dma_buffer_umd_private_data_size: u32,
    _pad4: u32,
}

const _: () = assert!(size_of::<DxgkArgCancelCommand>() == 112);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, h_context) == 0);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, p_dma_buffer) == 8);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, dma_buffer_size) == 16);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, dma_buffer_submission_start_offset) == 20);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, dma_buffer_submission_end_offset) == 24);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, p_dma_buffer_private_data) == 32);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, dma_buffer_private_data_size) == 40);
const _: () = assert!(
    offset_of!(
        DxgkArgCancelCommand,
        dma_buffer_private_data_submission_start_offset
    ) == 44
);
const _: () = assert!(
    offset_of!(
        DxgkArgCancelCommand,
        dma_buffer_private_data_submission_end_offset
    ) == 48
);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, p_allocation_list) == 56);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, allocation_list_size) == 64);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, p_patch_location_list) == 72);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, patch_location_list_size) == 80);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, patch_location_list_submission_start) == 84);
const _: () =
    assert!(offset_of!(DxgkArgCancelCommand, patch_location_list_submission_length) == 88);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, dma_buffer_virtual_address) == 96);
const _: () = assert!(offset_of!(DxgkArgCancelCommand, dma_buffer_umd_private_data_size) == 104);

/// WDDM `DXGKARG_SETTARGETCONTENTTYPE` (slot 121, `DxgkDdiSetTargetContentType`).
///
/// Layout: {TargetId u32@0, ContentType u32@4} = 8 bytes.
#[repr(C)]
pub struct DxgkArgSetTargetContentType {
    pub target_id: u32,
    pub content_type: u32,
}

const _: () = assert!(size_of::<DxgkArgSetTargetContentType>() == 8);
const _: () = assert!(offset_of!(DxgkArgSetTargetContentType, target_id) == 0);
const _: () = assert!(offset_of!(DxgkArgSetTargetContentType, content_type) == 4);

/// WDDM `DXGKARG_SETTARGETANALOGCOPYPROTECTION` (slot 122, `DxgkDdiSetTargetAnalogCopyProtection`).
///
/// Layout: {TargetId u32@0, CopyProtectionType u32@4, APSTriggerBits u32@8, CopyProtectionSupport u32@12} = 16 bytes.
#[repr(C)]
pub struct DxgkArgSetTargetAnalogCopyProtection {
    pub target_id: u32,
    pub copy_protection_type: u32,
    pub aps_trigger_bits: u32,
    pub copy_protection_support: u32,
}

const _: () = assert!(size_of::<DxgkArgSetTargetAnalogCopyProtection>() == 16);
const _: () = assert!(offset_of!(DxgkArgSetTargetAnalogCopyProtection, target_id) == 0);
const _: () = assert!(offset_of!(DxgkArgSetTargetAnalogCopyProtection, copy_protection_type) == 4);
const _: () = assert!(offset_of!(DxgkArgSetTargetAnalogCopyProtection, aps_trigger_bits) == 8);
const _: () = assert!(
    offset_of!(
        DxgkArgSetTargetAnalogCopyProtection,
        copy_protection_support
    ) == 12
);

/// WDDM `DXGKARG_DISPLAYDETECTCONTROL` (slot 124, `DxgkDdiDisplayDetectControl`).
///
/// Layout: {TargetId u32@0, Type u32@4, NonDestructiveOnly u32@8, Reserved u32@12} = 16 bytes.
#[repr(C)]
pub struct DxgkArgDisplayDetectControl {
    pub target_id: u32,
    pub detect_type: u32,
    pub non_destructive_only: u32,
    pub reserved: u32,
}

const _: () = assert!(size_of::<DxgkArgDisplayDetectControl>() == 16);
const _: () = assert!(offset_of!(DxgkArgDisplayDetectControl, target_id) == 0);
const _: () = assert!(offset_of!(DxgkArgDisplayDetectControl, detect_type) == 4);
const _: () = assert!(offset_of!(DxgkArgDisplayDetectControl, non_destructive_only) == 8);
const _: () = assert!(offset_of!(DxgkArgDisplayDetectControl, reserved) == 12);

/// WDDM `DXGK_CONNECTION_CHANGE` (slot 125, `DxgkDdiQueryConnectionChange`).
///
/// Layout: {ConnectionChangeId u64@0, bitfield(TargetId:24, ConnectionStatus:4, Reserved:4) u32@8,
///          union(BaseTargetType u32, NewTargetId u32)@12, pad u32@20} = 24 bytes.
#[repr(C)]
pub struct DxgkConnectionChange {
    pub connection_change_id: u64,
    pub target_id: u32, // bitfield: TargetId:24, ConnectionStatus:4, Reserved:4
    pub base_target_type: u32, // union member
    pub new_target_id: u32, // union member
    pub _pad: u32,
}

const _: () = assert!(size_of::<DxgkConnectionChange>() == 24);
const _: () = assert!(offset_of!(DxgkConnectionChange, connection_change_id) == 0);
const _: () = assert!(offset_of!(DxgkConnectionChange, target_id) == 8);
const _: () = assert!(offset_of!(DxgkConnectionChange, base_target_type) == 12);
const _: () = assert!(offset_of!(DxgkConnectionChange, new_target_id) == 16);
const _: () = assert!(offset_of!(DxgkConnectionChange, _pad) == 20);

/// WDDM `DXGKARG_QUERYCONNECTIONCHANGE` (slot 125, `DxgkDdiQueryConnectionChange`).
///
/// Layout: {ConnectionChange DxgkConnectionChange} = 24 bytes.
#[repr(C)]
pub struct DxgkArgQueryConnectionChange {
    pub connection_change: DxgkConnectionChange,
}

const _: () = assert!(size_of::<DxgkArgQueryConnectionChange>() == 24);
const _: () = assert!(offset_of!(DxgkArgQueryConnectionChange, connection_change) == 0);

/// WDDM `DXGK_PRE_START_INFO` (slot 126, `DxgkDdiExchangePreStartInfo`).
///
/// Layout: union {struct {UINT ReservedIn}; UINT Input} @0,
///         union {struct {UINT SupportPreserveBootDisplay:1, IsUEFIFrameBufferCpuAccessibleDuringStartup:1, ReservedOut:30}; UINT Output} @4.
/// Total: 8 bytes (two u32s).
#[repr(C)]
pub struct DxgkPreStartInfo {
    pub input: u32,
    pub output: u32,
}

const _: () = assert!(size_of::<DxgkPreStartInfo>() == 8);
const _: () = assert!(offset_of!(DxgkPreStartInfo, input) == 0);
const _: () = assert!(offset_of!(DxgkPreStartInfo, output) == 4);

/// WDDM `DXGKARG_STOPCAPTURE` (slot 47, `DxgkDdiStopCapture`).
///
/// Layout: {hAllocation HANDLE@0} = 8 bytes.
#[repr(C)]
pub struct DxgkArgStopCapture {
    pub h_allocation: *mut c_void,
}

const _: () = assert!(size_of::<DxgkArgStopCapture>() == 8);
const _: () = assert!(offset_of!(DxgkArgStopCapture, h_allocation) == 0);

/// WDDM `DXGKARG_SWITCHTOHWCONTEXTLIST` (slot 115, `DxgkDdiSwitchToHwContextList`).
///
/// Layout: {hHwContextFirst HANDLE@0, hHwContextSecond HANDLE@8, NodeOrdinal UINT@16, EngineOrdinal UINT@20}.
/// Total: 24 bytes.
#[repr(C)]
pub struct DxgkArgSwitchToHwContextList {
    pub h_hw_context_first: *mut c_void,
    pub h_hw_context_second: *mut c_void,
    pub node_ordinal: u32,
    pub engine_ordinal: u32,
}

const _: () = assert!(size_of::<DxgkArgSwitchToHwContextList>() == 24);
const _: () = assert!(offset_of!(DxgkArgSwitchToHwContextList, h_hw_context_first) == 0);
const _: () = assert!(offset_of!(DxgkArgSwitchToHwContextList, h_hw_context_second) == 8);
const _: () = assert!(offset_of!(DxgkArgSwitchToHwContextList, node_ordinal) == 16);
const _: () = assert!(offset_of!(DxgkArgSwitchToHwContextList, engine_ordinal) == 20);

/// WDDM `DXGKARG_CREATEPERIODICFRAMENOTIFICATION` (slot 117, `DxgkDdiCreatePeriodicFrameNotification`).
///
/// Layout: {hAdapter HANDLE@0, VidPnTargetId u32@8, Time u64@16, NotificationID u32@24, hNotification HANDLE@32}.
/// Total: 40 bytes.
#[repr(C)]
pub struct DxgkArgCreatePeriodicFrameNotification {
    pub h_adapter: *mut c_void,
    pub vid_pn_target_id: u32,
    pub _pad0: u32,
    pub time: u64,
    pub notification_id: u32,
    pub _pad1: u32,
    pub h_notification: *mut c_void,
}

const _: () = assert!(size_of::<DxgkArgCreatePeriodicFrameNotification>() == 40);
const _: () = assert!(offset_of!(DxgkArgCreatePeriodicFrameNotification, h_adapter) == 0);
const _: () = assert!(offset_of!(DxgkArgCreatePeriodicFrameNotification, vid_pn_target_id) == 8);
const _: () = assert!(offset_of!(DxgkArgCreatePeriodicFrameNotification, time) == 16);
const _: () = assert!(offset_of!(DxgkArgCreatePeriodicFrameNotification, notification_id) == 24);
const _: () = assert!(offset_of!(DxgkArgCreatePeriodicFrameNotification, h_notification) == 32);

/// WDDM `DXGKARG_DESTROYPERIODICFRAMENOTIFICATION` (slot 118, `DxgkDdiDestroyPeriodicFrameNotification`).
///
/// Layout: {hNotification HANDLE@0, hAdapter HANDLE@8}.
/// Total: 16 bytes.
#[repr(C)]
pub struct DxgkArgDestroyPeriodicFrameNotification {
    pub h_notification: *mut c_void,
    pub h_adapter: *mut c_void,
}

const _: () = assert!(size_of::<DxgkArgDestroyPeriodicFrameNotification>() == 16);
const _: () = assert!(offset_of!(DxgkArgDestroyPeriodicFrameNotification, h_notification) == 0);
const _: () = assert!(offset_of!(DxgkArgDestroyPeriodicFrameNotification, h_adapter) == 8);

/// WDDM `DXGK_DISPLAY_INFORMATION` (slot 75, `DxgkDdiStopDeviceAndReleasePostDisplayOwnership`).
///
/// Layout: Width u32@0, Height u32@4, Pitch u32@8, ColorFormat u32@12,
///         PhysicAddress i64@16, TargetId u32@24, AcpiId u32@28.
/// Total: 32 bytes.
#[repr(C)]
pub struct DxgkDisplayInformation {
    pub width: u32,
    pub height: u32,
    pub pitch: u32,
    pub color_format: u32,
    pub physic_address: i64,
    pub target_id: u32,
    pub acpi_id: u32,
}

const _: () = assert!(size_of::<DxgkDisplayInformation>() == 32);
const _: () = assert!(offset_of!(DxgkDisplayInformation, width) == 0);
const _: () = assert!(offset_of!(DxgkDisplayInformation, height) == 4);
const _: () = assert!(offset_of!(DxgkDisplayInformation, pitch) == 8);
const _: () = assert!(offset_of!(DxgkDisplayInformation, color_format) == 12);
const _: () = assert!(offset_of!(DxgkDisplayInformation, physic_address) == 16);
const _: () = assert!(offset_of!(DxgkDisplayInformation, target_id) == 24);
const _: () = assert!(offset_of!(DxgkDisplayInformation, acpi_id) == 28);

/// WDDM `DXGKARG_SYSTEM_DISPLAY_ENABLE_FLAGS` (slot 76, `DxgkDdiSystemDisplayEnable`).
///
/// Layout: union {struct {UINT Reserved:32}; UINT Value} = 4 bytes.
#[repr(C)]
pub union DxgkArgSystemDisplayEnableFlags {
    pub value: u32,
}

const _: () = assert!(size_of::<DxgkArgSystemDisplayEnableFlags>() == 4);

/// WDDM `DXGK_OVERLAYINFO` (slots 55-57, `DxgkDdiUpdateOverlay`/`FlipOverlay`/`DestroyOverlay`).
///
/// Layout: h_allocation *mut c_void@0, physical_address i64@8, segment_id u32@16,
///         dst_rect DxgkRect@20, src_rect DxgkRect@36, _pad0 u32@52,
///         p_private_driver_data *mut c_void@56, private_driver_data_size u32@64, _pad1 u32@68.
/// Total: 72 bytes.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkOverlayInfo {
    pub h_allocation: *mut c_void,
    pub physical_address: i64,
    pub segment_id: u32,
    pub dst_rect: DxgkRect,
    pub src_rect: DxgkRect,
    pub _pad0: u32,
    pub p_private_driver_data: *mut c_void,
    pub private_driver_data_size: u32,
    pub _pad1: u32,
}

const _: () = assert!(size_of::<DxgkOverlayInfo>() == 72);
const _: () = assert!(offset_of!(DxgkOverlayInfo, h_allocation) == 0);
const _: () = assert!(offset_of!(DxgkOverlayInfo, physical_address) == 8);
const _: () = assert!(offset_of!(DxgkOverlayInfo, segment_id) == 16);
const _: () = assert!(offset_of!(DxgkOverlayInfo, dst_rect) == 20);
const _: () = assert!(offset_of!(DxgkOverlayInfo, src_rect) == 36);
const _: () = assert!(offset_of!(DxgkOverlayInfo, _pad0) == 52);
const _: () = assert!(offset_of!(DxgkOverlayInfo, p_private_driver_data) == 56);
const _: () = assert!(offset_of!(DxgkOverlayInfo, private_driver_data_size) == 64);
const _: () = assert!(offset_of!(DxgkOverlayInfo, _pad1) == 68);

/// WDDM `DXGKARG_UPDATEOVERLAY` (slot 55, `DxgkDdiUpdateOverlay`).
///
/// Layout: overlay_info DxgkOverlayInfo@0.
/// Total: 72 bytes.
#[repr(C)]
pub struct DxgkArgUpdateOverlay {
    pub overlay_info: DxgkOverlayInfo,
}

const _: () = assert!(size_of::<DxgkArgUpdateOverlay>() == 72);
const _: () = assert!(offset_of!(DxgkArgUpdateOverlay, overlay_info) == 0);

/// WDDM `DXGKARG_FLIPOVERLAY` (slot 56, `DxgkDdiFlipOverlay`).
///
/// Layout: h_source *mut c_void@0, src_physical_address i64@8, src_segment_id u32@16,
///         _pad0 u32@20, p_private_driver_data *mut c_void@24,
///         private_driver_data_size u32@32, _pad1 u32@36.
/// Total: 40 bytes.
#[repr(C)]
pub struct DxgkArgFlipOverlay {
    pub h_source: *mut c_void,
    pub src_physical_address: i64,
    pub src_segment_id: u32,
    pub _pad0: u32,
    pub p_private_driver_data: *mut c_void,
    pub private_driver_data_size: u32,
    pub _pad1: u32,
}

const _: () = assert!(size_of::<DxgkArgFlipOverlay>() == 40);
const _: () = assert!(offset_of!(DxgkArgFlipOverlay, h_source) == 0);
const _: () = assert!(offset_of!(DxgkArgFlipOverlay, src_physical_address) == 8);
const _: () = assert!(offset_of!(DxgkArgFlipOverlay, src_segment_id) == 16);
const _: () = assert!(offset_of!(DxgkArgFlipOverlay, _pad0) == 20);
const _: () = assert!(offset_of!(DxgkArgFlipOverlay, p_private_driver_data) == 24);
const _: () = assert!(offset_of!(DxgkArgFlipOverlay, private_driver_data_size) == 32);
const _: () = assert!(offset_of!(DxgkArgFlipOverlay, _pad1) == 36);

/// WDDM `DXGK_CHILD_CONTAINER_ID` (slot 79, `DxgkDdiGetChildContainerId`).
///
/// Layout: {GUID ContainerId (16B), struct {ULONG64 PortId (8B), USHORT ManufacturerName (2B), USHORT ProductCode (2B)} EldInfo (12B)} = 28B.
#[repr(C)]
pub struct DxgkChildContainerId {
    pub container_id: [u8; 16],
    pub eld_info: DxgkChildContainerIdEldInfo,
}

/// WDDM `DXGK_CHILD_CONTAINER_ID::EldInfo` (embedded struct).
#[repr(C)]
pub struct DxgkChildContainerIdEldInfo {
    pub port_id: u64,
    pub manufacturer_name: u16,
    pub product_code: u16,
}

const _: () = assert!(size_of::<DxgkChildContainerIdEldInfo>() == 16);
const _: () = assert!(offset_of!(DxgkChildContainerIdEldInfo, port_id) == 0);
const _: () = assert!(offset_of!(DxgkChildContainerIdEldInfo, manufacturer_name) == 8);
const _: () = assert!(offset_of!(DxgkChildContainerIdEldInfo, product_code) == 10);

const _: () = assert!(size_of::<DxgkChildContainerId>() == 32);
const _: () = assert!(offset_of!(DxgkChildContainerId, container_id) == 0);
const _: () = assert!(offset_of!(DxgkChildContainerId, eld_info) == 16);

/// WDDM `DXGK_GPUCLOCKDATA_FLAGS` (slot 87, `DxgkDdiCalibrateGpuClock`).
///
/// Layout: union {struct {UINT ContextManagementProcessor:1, Reserved:31}; UINT Value} = 4 bytes.
#[repr(C)]
pub union DxgkGpuClockDataFlags {
    pub value: u32,
}

const _: () = assert!(size_of::<DxgkGpuClockDataFlags>() == 4);

/// WDDM `DXGK_GPUCLOCKDATA` / `DXGKARG_CALIBRATEGPUCLOCK` (slot 87, `DxgkDdiCalibrateGpuClock`).
///
/// Layout: GpuFrequency u64@0, GpuClockCounter u64@8, CpuClockCounter u64@16,
///         Flags u32@24 (WDDM 2.4+). Total: 28B padded to 32B.
#[repr(C)]
pub struct DxgkGpuClockData {
    pub gpu_frequency: u64,
    pub gpu_clock_counter: u64,
    pub cpu_clock_counter: u64,
    pub flags: DxgkGpuClockDataFlags,
}

const _: () = assert!(size_of::<DxgkGpuClockData>() == 32);
const _: () = assert!(offset_of!(DxgkGpuClockData, gpu_frequency) == 0);
const _: () = assert!(offset_of!(DxgkGpuClockData, gpu_clock_counter) == 8);
const _: () = assert!(offset_of!(DxgkGpuClockData, cpu_clock_counter) == 16);
const _: () = assert!(offset_of!(DxgkGpuClockData, flags) == 24);

/// WDDM `DXGK_SET_TIMING_FLAGS` (slot 119, `DxgkDdiSetTimingsFromVidPn`).
///
/// Layout: union {struct {UINT Reserved}; UINT Value} = 4 bytes.
#[repr(C)]
pub union DxgkSetTimingFlags {
    pub reserved: u32,
    pub value: u32,
}

const _: () = assert!(size_of::<DxgkSetTimingFlags>() == 4);

/// WDDM `DXGK_SET_TIMING_RESULTS` (slot 119, `DxgkDdiSetTimingsFromVidPn`).
///
/// Layout: union {struct {UINT ConnectionStatusChanges:1, Reserved:31}; UINT Value} = 4 bytes.
#[repr(C)]
pub union DxgkSetTimingResults {
    pub value: u32,
}

const _: () = assert!(size_of::<DxgkSetTimingResults>() == 4);

/// WDDM `DXGK_SET_TIMING_PATH_INFO` (slot 119, `DxgkDdiSetTimingsFromVidPn`).
///
/// Layout: {VidPnTargetId u32@0, OutputColorSpace u32@4, SelectedWireFormat u32@8,
///          InputFlags u32@12, OutputFlags u32@16, pad u32@20,
///          TargetState DxgkConnectionChange@24(24B), DiagnosticInfo u32@48, pad u32@52} = 56 bytes.
#[repr(C)]
pub struct DxgkSetTimingPathInfo {
    pub vid_pn_target_id: u32,
    pub output_color_space: u32,
    pub selected_wire_format: u32,
    pub input_flags: u32,
    pub output_flags: u32,
    pub _pad0: u32,
    pub target_state: DxgkConnectionChange,
    pub diagnostic_info: u32,
    pub _pad1: u32,
}

const _: () = assert!(size_of::<DxgkSetTimingPathInfo>() == 56);
const _: () = assert!(offset_of!(DxgkSetTimingPathInfo, vid_pn_target_id) == 0);
const _: () = assert!(offset_of!(DxgkSetTimingPathInfo, output_color_space) == 4);
const _: () = assert!(offset_of!(DxgkSetTimingPathInfo, selected_wire_format) == 8);
const _: () = assert!(offset_of!(DxgkSetTimingPathInfo, input_flags) == 12);
const _: () = assert!(offset_of!(DxgkSetTimingPathInfo, output_flags) == 16);
const _: () = assert!(offset_of!(DxgkSetTimingPathInfo, _pad0) == 20);
const _: () = assert!(offset_of!(DxgkSetTimingPathInfo, target_state) == 24);
const _: () = assert!(offset_of!(DxgkSetTimingPathInfo, diagnostic_info) == 48);
const _: () = assert!(offset_of!(DxgkSetTimingPathInfo, _pad1) == 52);

/// WDDM `DXGKARG_SETTIMINGSFROMVIDPN` (slot 119, `DxgkDdiSetTimingsFromVidPn`).
///
/// Layout: {hFunctionalVidPn HANDLE@0(8B ptr), SetFlags DxgkSetTimingFlags@8(4B),
///          pad u32@12, pResultsFlags *DxgkSetTimingResults@16(8B ptr),
///          PathCount u32@24(4B), pad u32@28,
///          pSetTimingPathInfo *DxgkSetTimingPathInfo@32(8B ptr)} = 40 bytes.
#[repr(C)]
pub struct DxgkArgSetTimingsFromVidPn {
    pub h_functional_vid_pn: *mut core::ffi::c_void,
    pub set_flags: DxgkSetTimingFlags,
    pub _pad0: u32,
    pub p_results_flags: *mut DxgkSetTimingResults,
    pub path_count: u32,
    pub _pad1: u32,
    pub p_set_timing_path_info: *mut DxgkSetTimingPathInfo,
}

const _: () = assert!(size_of::<DxgkArgSetTimingsFromVidPn>() == 40);
const _: () = assert!(offset_of!(DxgkArgSetTimingsFromVidPn, h_functional_vid_pn) == 0);
const _: () = assert!(offset_of!(DxgkArgSetTimingsFromVidPn, set_flags) == 8);
const _: () = assert!(offset_of!(DxgkArgSetTimingsFromVidPn, _pad0) == 12);
const _: () = assert!(offset_of!(DxgkArgSetTimingsFromVidPn, p_results_flags) == 16);
const _: () = assert!(offset_of!(DxgkArgSetTimingsFromVidPn, path_count) == 24);
const _: () = assert!(offset_of!(DxgkArgSetTimingsFromVidPn, _pad1) == 28);
const _: () = assert!(offset_of!(DxgkArgSetTimingsFromVidPn, p_set_timing_path_info) == 32);

/// WDDM `DXGKARG_PATCH` (slot 25, `DxgkDdiPatch`).
///
/// Layout (x64, 120 bytes):
/// - @0: union { hDevice, hContext } - 8 bytes (HANDLE)
/// - @8: DmaBufferSegmentId - 4 bytes (UINT)
/// - @12: padding - 4 bytes
/// - @16: DmaBufferPhysicalAddress - 8 bytes (PHYSICAL_ADDRESS)
/// - @24: pDmaBuffer - 8 bytes (VOID*)
/// - @32: DmaBufferSize - 4 bytes (UINT)
/// - @36: DmaBufferSubmissionStartOffset - 4 bytes (UINT)
/// - @40: DmaBufferSubmissionEndOffset - 4 bytes (UINT)
/// - @44: padding - 4 bytes
/// - @48: pDmaBufferPrivateData - 8 bytes (VOID*)
/// - @56: DmaBufferPrivateDataSize - 4 bytes (UINT)
/// - @60: DmaBufferPrivateDataSubmissionStartOffset - 4 bytes (UINT)
/// - @64: DmaBufferPrivateDataSubmissionEndOffset - 4 bytes (UINT)
/// - @68: padding - 4 bytes
/// - @72: pAllocationList - 8 bytes (CONST DXGK_ALLOCATIONLIST*)
/// - @80: AllocationListSize - 4 bytes (UINT)
/// - @84: padding - 4 bytes
/// - @88: pPatchLocationList - 8 bytes (CONST D3DDDI_PATCHLOCATIONLIST*)
/// - @96: PatchLocationListSize - 4 bytes (UINT)
/// - @100: PatchLocationListSubmissionStart - 4 bytes (UINT)
/// - @104: PatchLocationListSubmissionLength - 4 bytes (UINT)
/// - @108: SubmissionFenceId - 4 bytes (UINT)
/// - @112: Flags - 4 bytes (DXGK_PATCHFLAGS)
/// - @116: EngineOrdinal - 4 bytes (UINT)
#[repr(C)]
pub struct DxgkArgPatch {
    pub h_context: *mut c_void,           // @0: union { hDevice, hContext }
    pub dma_buffer_segment_id: u32,       // @8
    pub _pad0: u32,                       // @12: padding to align PHYSICAL_ADDRESS
    pub dma_buffer_physical_address: i64, // @16: PHYSICAL_ADDRESS
    pub p_dma_buffer: *mut c_void,        // @24
    pub dma_buffer_size: u32,             // @32
    pub dma_buffer_submission_start_offset: u32, // @36
    pub dma_buffer_submission_end_offset: u32, // @40
    pub _pad1: u32,                       // @44: padding to align pDmaBufferPrivateData
    pub p_dma_buffer_private_data: *mut c_void, // @48
    pub dma_buffer_private_data_size: u32, // @56
    pub dma_buffer_private_data_submission_start_offset: u32, // @60
    pub dma_buffer_private_data_submission_end_offset: u32, // @64
    pub _pad2: u32,                       // @68: padding to align pAllocationList
    pub p_allocation_list: *const c_void, // @72
    pub allocation_list_size: u32,        // @80
    pub _pad3: u32,                       // @84: padding to align pPatchLocationList
    pub p_patch_location_list: *const c_void, // @88
    pub patch_location_list_size: u32,    // @96
    pub patch_location_list_submission_start: u32, // @100
    pub patch_location_list_submission_length: u32, // @104
    pub submission_fence_id: u32,         // @108
    pub flags: u32,                       // @112: DXGK_PATCHFLAGS
    pub engine_ordinal: u32,              // @116
}

const _: () = assert!(core::mem::size_of::<DxgkArgPatch>() == 120);
const _: () = assert!(offset_of!(DxgkArgPatch, h_context) == 0);
const _: () = assert!(offset_of!(DxgkArgPatch, dma_buffer_segment_id) == 8);
const _: () = assert!(offset_of!(DxgkArgPatch, dma_buffer_physical_address) == 16);
const _: () = assert!(offset_of!(DxgkArgPatch, p_dma_buffer) == 24);
const _: () = assert!(offset_of!(DxgkArgPatch, dma_buffer_size) == 32);
const _: () = assert!(offset_of!(DxgkArgPatch, dma_buffer_submission_start_offset) == 36);
const _: () = assert!(offset_of!(DxgkArgPatch, dma_buffer_submission_end_offset) == 40);
const _: () = assert!(offset_of!(DxgkArgPatch, p_dma_buffer_private_data) == 48);
const _: () = assert!(offset_of!(DxgkArgPatch, dma_buffer_private_data_size) == 56);
const _: () = assert!(
    offset_of!(
        DxgkArgPatch,
        dma_buffer_private_data_submission_start_offset
    ) == 60
);
const _: () =
    assert!(offset_of!(DxgkArgPatch, dma_buffer_private_data_submission_end_offset) == 64);
const _: () = assert!(offset_of!(DxgkArgPatch, p_allocation_list) == 72);
const _: () = assert!(offset_of!(DxgkArgPatch, allocation_list_size) == 80);
const _: () = assert!(offset_of!(DxgkArgPatch, p_patch_location_list) == 88);
const _: () = assert!(offset_of!(DxgkArgPatch, patch_location_list_size) == 96);
const _: () = assert!(offset_of!(DxgkArgPatch, patch_location_list_submission_start) == 100);
const _: () = assert!(offset_of!(DxgkArgPatch, patch_location_list_submission_length) == 104);
const _: () = assert!(offset_of!(DxgkArgPatch, submission_fence_id) == 108);
const _: () = assert!(offset_of!(DxgkArgPatch, flags) == 112);
const _: () = assert!(offset_of!(DxgkArgPatch, engine_ordinal) == 116);

/// WDDM `DXGKARG_GETNODEMETADATA` (slot 83, `DxgkDdiGetNodeMetadata`).
///
/// Layout verified from `d3dkmdt_ros8.h` L2056-2073 (clean-room).
/// `DXGKARG_GETNODEMETADATA` is a typedef alias for `DXGK_NODEMETADATA`.
/// C sizeof = 74 (0x4a) per WDK, but repr(C) pads to 76 for u32 alignment.
/// We use `#[repr(C, packed)]` to match the exact WDK layout.
///
/// ```text
/// +0x00  EngineType          u32        (DXGK_ENGINE_TYPE)
/// +0x04  FriendlyName        [u16; 32]  (WCHAR, 64 bytes)
/// +0x44  Flags               u32        (DXGK_NODEMETADATA_FLAGS, WDDM 2.2+)
/// +0x48  GpuMmuSupported     u8         (BOOLEAN, WDDM 2.0+)
/// +0x49  IoMmuSupported      u8         (BOOLEAN, WDDM 2.0+)
/// ```
#[repr(C, packed)]
pub struct DxgkArgGetNodeMetadata {
    pub engine_type: u32,
    pub friendly_name: [u16; 32],
    pub flags: u32,
    pub gpu_mmu_supported: u8,
    pub io_mmu_supported: u8,
}

const _: () = assert!(size_of::<DxgkArgGetNodeMetadata>() == 74);
const _: () = assert!(offset_of!(DxgkArgGetNodeMetadata, engine_type) == 0);
const _: () = assert!(offset_of!(DxgkArgGetNodeMetadata, friendly_name) == 4);
const _: () = assert!(offset_of!(DxgkArgGetNodeMetadata, flags) == 68);
const _: () = assert!(offset_of!(DxgkArgGetNodeMetadata, gpu_mmu_supported) == 72);
const _: () = assert!(offset_of!(DxgkArgGetNodeMetadata, io_mmu_supported) == 73);

/// WDDM `DXGKARG_SETSTABLEPOWERSTATE` (slot 102, `DxgkDdiSetStablePowerState`).
///
/// Layout verified from `d3dkmddi.h` (tpn/winsdk-10) L3506-3509.
/// Total size: 4 bytes (BOOL = i32).
#[repr(C)]
pub struct DxgkArgSetStablePowerState {
    pub enabled: i32,
}

const _: () = assert!(size_of::<DxgkArgSetStablePowerState>() == 4);
const _: () = assert!(offset_of!(DxgkArgSetStablePowerState, enabled) == 0);

/// WDDM `DXGKARG_ACQUIRESWIZZLINGRANGE` (slot 23, `DxgkDdiAcquireSwizzlingRange`).
///
/// Layout verified from `d3dkmddi.h` (tpn/winsdk-10) L2236-2244.
/// Total size: 40 bytes (x86-64, 8-byte alignment).
#[repr(C)]
pub struct DxgkArgAcquireSwizzlingRange {
    pub h_allocation: *mut c_void,
    pub private_driver_data: u32,
    pub range_id: u32,
    pub segment_id: u32,
    _pad0: u32,
    pub range_size: usize,
    pub cpu_translated_address: i64,
}

const _: () = assert!(size_of::<DxgkArgAcquireSwizzlingRange>() == 40);
const _: () = assert!(offset_of!(DxgkArgAcquireSwizzlingRange, h_allocation) == 0);
const _: () = assert!(offset_of!(DxgkArgAcquireSwizzlingRange, private_driver_data) == 8);
const _: () = assert!(offset_of!(DxgkArgAcquireSwizzlingRange, range_id) == 12);
const _: () = assert!(offset_of!(DxgkArgAcquireSwizzlingRange, segment_id) == 16);
const _: () = assert!(offset_of!(DxgkArgAcquireSwizzlingRange, range_size) == 24);
const _: () = assert!(offset_of!(DxgkArgAcquireSwizzlingRange, cpu_translated_address) == 32);

/// WDDM `DXGKARG_RELEASESWIZZLINGRANGE` (slot 24, `DxgkDdiReleaseSwizzlingRange`).
///
/// Layout verified from `d3dkmddi.h` (tpn/winsdk-10) L2259-2264.
/// Total size: 16 bytes (x86-64, 8-byte alignment).
#[repr(C)]
pub struct DxgkArgReleaseSwizzlingRange {
    pub h_allocation: *mut c_void,
    pub private_driver_data: u32,
    pub range_id: u32,
}

const _: () = assert!(size_of::<DxgkArgReleaseSwizzlingRange>() == 16);
const _: () = assert!(offset_of!(DxgkArgReleaseSwizzlingRange, h_allocation) == 0);
const _: () = assert!(offset_of!(DxgkArgReleaseSwizzlingRange, private_driver_data) == 8);
const _: () = assert!(offset_of!(DxgkArgReleaseSwizzlingRange, range_id) == 12);

/// WDDM `DXGKARG_COLLECTDBGINFO_EXT` (slot 35 extension, `DxgkDdiCollectDbgInfo`).
///
/// Layout verified from `d3dkmddi.h` (tpn/winsdk-10) L3571-3581.
/// Total size: 32 bytes.
#[repr(C)]
pub struct DxgkArgCollectDbgInfoExt {
    pub bucketing_key: u32,
    pub current_dma_buffer_offset: u32,
    pub reserved2: u32,
    pub reserved3: u32,
    pub reserved4: u32,
    pub reserved5: u32,
    pub reserved6: u32,
    pub reserved7: u32,
}

const _: () = assert!(size_of::<DxgkArgCollectDbgInfoExt>() == 32);
const _: () = assert!(offset_of!(DxgkArgCollectDbgInfoExt, bucketing_key) == 0);
const _: () = assert!(offset_of!(DxgkArgCollectDbgInfoExt, current_dma_buffer_offset) == 4);

/// WDDM `DXGKARG_COLLECTDBGINFO` (slot 35, `DxgkDdiCollectDbgInfo`).
///
/// Layout verified from `d3dkmddi.h` (tpn/winsdk-10) L3583-3589.
/// Total size: 32 bytes (x86-64, 8-byte alignment).
#[repr(C)]
pub struct DxgkArgCollectDbgInfo {
    pub reason: u32,
    _pad0: u32,
    pub p_buffer: *mut c_void,
    pub buffer_size: usize,
    pub p_extension: *mut DxgkArgCollectDbgInfoExt,
}

const _: () = assert!(size_of::<DxgkArgCollectDbgInfo>() == 32);
const _: () = assert!(offset_of!(DxgkArgCollectDbgInfo, reason) == 0);
const _: () = assert!(offset_of!(DxgkArgCollectDbgInfo, p_buffer) == 8);
const _: () = assert!(offset_of!(DxgkArgCollectDbgInfo, buffer_size) == 16);
const _: () = assert!(offset_of!(DxgkArgCollectDbgInfo, p_extension) == 24);

/// WDDM `DXGK_VIDPN_INTERFACE_VERSION` (`UNINITIALIZED` = 0, `V1` = 1,
/// `V2` = 2).
const VIDPN_INTERFACE_V2: u32 = 2;

/// WDDM `D3DKMDT_GRAPHICS_RENDERING_FORMAT` — 32 bytes:
/// `PrimSurfSize`, `VisibleRegionSize`, `Stride`, `PixelFormat`, `ColorBasis`,
/// `PixelValueAccessMode`.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkGraphicsRenderingFormat {
    pub prim_surf_size: Dxgk2DRegion,
    pub visible_region_size: Dxgk2DRegion,
    pub stride: u32,
    pub pixel_format: u32,
    pub color_basis: u32,
    pub pixel_value_access_mode: u32,
}

const _: () = assert!(size_of::<DxgkGraphicsRenderingFormat>() == 32);

/// WDDM `D3DKMDT_VIDPN_SOURCE_MODE` — 40 bytes: `Id`, `Type`
/// (`RMT_GRAPHICS` = 1), then the `Format` union whose graphics arm is
/// [`DxgkGraphicsRenderingFormat`] (32 bytes).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkVidPnSourceMode {
    pub id: u32,
    pub r#type: u32,
    pub graphics: DxgkGraphicsRenderingFormat,
}

const _: () = assert!(size_of::<DxgkVidPnSourceMode>() == 40);
const _: () = assert!(offset_of!(DxgkVidPnSourceMode, graphics) == 8);

/// `D3DKMDT_VIDPN_SOURCE_MODE_TYPE::D3DKMDT_RMT_GRAPHICS`
const RMT_GRAPHICS: u32 = 1;

/// WDDM `DXGK_VIDPNSOURCEMODESET_INTERFACE` — the eight callbacks dxgkrnl
/// hands back through `DxgkCbQueryVidPnInterface` (no `Version` field; order
/// verified against the ReactOS `d3dkmddi.h` L965-975).
#[repr(C)]
pub struct DxgkVidPnSourceModeSetInterface {
    pub pfn_get_num_modes:
        Option<unsafe extern "system" fn(DxgkHVidPnSourceModeSet, *mut usize) -> NtStatusRaw>,
    pub pfn_acquire_first_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHVidPnSourceModeSet,
            *mut *const DxgkVidPnSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_acquire_next_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHVidPnSourceModeSet,
            *const DxgkVidPnSourceMode,
            *mut *const DxgkVidPnSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_acquire_pinned_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHVidPnSourceModeSet,
            *mut *const DxgkVidPnSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_release_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHVidPnSourceModeSet,
            *const DxgkVidPnSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_create_new_mode_info: Option<
        unsafe extern "system" fn(
            DxgkHVidPnSourceModeSet,
            *mut *mut DxgkVidPnSourceMode,
        ) -> NtStatusRaw,
    >,
    pub pfn_add_mode: Option<
        unsafe extern "system" fn(DxgkHVidPnSourceModeSet, *mut DxgkVidPnSourceMode) -> NtStatusRaw,
    >,
    pub pfn_pin_mode:
        Option<unsafe extern "system" fn(DxgkHVidPnSourceModeSet, u32) -> NtStatusRaw>,
}

/// WDDM `DXGK_VIDPN_INTERFACE` — `Version` first, then the ten callbacks
/// (order verified against the ReactOS `d3dkmddi.h` L1212-1225). Only the
/// source-mode-set callbacks are typed; the rest are opaque pointers.
#[repr(C)]
pub struct DxgkVidPnInterface {
    pub version: u32,
    pub _pad: u32,
    pub pfn_get_topology: Pvoid,
    pub pfn_acquire_source_mode_set: Option<
        unsafe extern "system" fn(
            DxgkHVIDPN,
            u32,
            *mut DxgkHVidPnSourceModeSet,
            *mut *const DxgkVidPnSourceModeSetInterface,
        ) -> NtStatusRaw,
    >,
    pub pfn_release_source_mode_set: Pvoid,
    pub pfn_create_new_source_mode_set: Pvoid,
    pub pfn_assign_source_mode_set: Pvoid,
    pub pfn_assign_multisampling_method_set: Pvoid,
    pub pfn_acquire_target_mode_set: Pvoid,
    pub pfn_release_target_mode_set: Pvoid,
    pub pfn_create_new_target_mode_set: Pvoid,
    pub pfn_assign_target_mode_set: Pvoid,
}

const _: () = assert!(size_of::<DxgkVidPnInterface>() == 88);
const _: () = assert!(offset_of!(DxgkVidPnInterface, pfn_acquire_source_mode_set) == 0x10);

/// WDDM `DXGKARG_COMMITVIDPN` (`d3dkmddi.h` L874-881): `hFunctionalVidPn`,
/// `AffectedVidPnSourceId`, `Flags` (a `UINT` union), `hPrimaryAllocation`,
/// `MonitorConnectivityChecks`.
#[repr(C)]
pub struct DxgkArgCommitVidPn {
    pub h_functional_vid_pn: DxgkHVIDPN,
    pub affected_vid_pn_source_id: u32,
    pub flags: u32,
    pub h_primary_allocation: Pvoid,
    pub monitor_connectivity_checks: u32,
    pub _pad: u32,
}

const _: () = assert!(size_of::<DxgkArgCommitVidPn>() == 32);
const _: () = assert!(offset_of!(DxgkArgCommitVidPn, affected_vid_pn_source_id) == 8);
const _: () = assert!(offset_of!(DxgkArgCommitVidPn, h_primary_allocation) == 0x10);
const _: () = assert!(offset_of!(DxgkArgCommitVidPn, monitor_connectivity_checks) == 0x18);

/// WDDM `D3DKMDT_GAMMA_RAMP` header (first 24 bytes): `Type`, `DataSize`, `Data` union pointer.
/// `Type` is a `D3DDDI_GAMMARAMP_TYPE` enum (UNINITIALIZED=0, DEFAULT=1, RGB256x3x16=2, DXGI_1=3, MATRIX_3x4=4, MATRIX_V2=5).
#[repr(C)]
pub struct DxgkGammaRampHeader {
    pub ramp_type: u32,
    pub _pad: u32,
    pub data_size: usize,
    pub data: Pvoid,
}

const _: () = assert!(size_of::<DxgkGammaRampHeader>() == 24);
const _: () = assert!(offset_of!(DxgkGammaRampHeader, ramp_type) == 0);
const _: () = assert!(offset_of!(DxgkGammaRampHeader, data_size) == 8);
const _: () = assert!(offset_of!(DxgkGammaRampHeader, data) == 16);

/// WDDM `DXGKARG_SETTARGETGAMMA` (`d3dkmddi.h`): `TargetId`, `GammaRamp`.
#[repr(C)]
pub struct DxgkArgSetTargetGamma {
    pub target_id: u32,
    pub _pad: u32,
    pub gamma_ramp: DxgkGammaRampHeader,
}

const _: () = assert!(size_of::<DxgkArgSetTargetGamma>() == 32);
const _: () = assert!(offset_of!(DxgkArgSetTargetGamma, target_id) == 0);
const _: () = assert!(offset_of!(DxgkArgSetTargetGamma, gamma_ramp) == 8);

/// Win32 `POINT` (two `i32`s), used for cursor hotspots and positions.
#[repr(C)]
pub struct DxgkPoint {
    pub x: i32,
    pub y: i32,
}

const _: () = assert!(size_of::<DxgkPoint>() == 8);

/// WDDM `DXGKARG_SETPOINTERSHAPE` (`d3dkmddi.h`): `VidPnSourceId`, `Width`, `Height`,
/// `Pitch`, `HotSpot` (`POINT`), `pPixels`.
#[repr(C)]
pub struct DxgkArgSetPointerShape {
    pub vid_pn_source_id: u32,
    pub width: u32,
    pub height: u32,
    pub pitch: u32,
    pub hot_spot: DxgkPoint,
    pub pixels: Pvoid,
}

const _: () = assert!(size_of::<DxgkArgSetPointerShape>() == 32);
const _: () = assert!(offset_of!(DxgkArgSetPointerShape, vid_pn_source_id) == 0);
const _: () = assert!(offset_of!(DxgkArgSetPointerShape, width) == 4);
const _: () = assert!(offset_of!(DxgkArgSetPointerShape, height) == 8);
const _: () = assert!(offset_of!(DxgkArgSetPointerShape, pitch) == 12);
const _: () = assert!(offset_of!(DxgkArgSetPointerShape, hot_spot) == 16);
const _: () = assert!(offset_of!(DxgkArgSetPointerShape, pixels) == 24);

/// WDDM `DXGK_SETPOINTERPOSITION_FLAGS` (`d3dkmddi.h`): a `UINT` union whose
/// bit 0 is `Visible` (bits 1..31 reserved).
#[repr(C)]
pub struct DxgkSetPointerPositionFlags {
    pub value: u32,
}

const _: () = assert!(size_of::<DxgkSetPointerPositionFlags>() == 4);

/// WDDM `DXGKARG_SETPOINTERPOSITION` (`d3dkmddi.h`): `VidPnSourceId`, `Flags`,
/// `Position` (`POINT`).
#[repr(C)]
pub struct DxgkArgSetPointerPosition {
    pub vid_pn_source_id: u32,
    pub flags: DxgkSetPointerPositionFlags,
    pub position: DxgkPoint,
}

const _: () = assert!(size_of::<DxgkArgSetPointerPosition>() == 16);
const _: () = assert!(offset_of!(DxgkArgSetPointerPosition, vid_pn_source_id) == 0);
const _: () = assert!(offset_of!(DxgkArgSetPointerPosition, flags) == 4);
const _: () = assert!(offset_of!(DxgkArgSetPointerPosition, position) == 8);

/// WDDM `DXGKARG_SETPALETTE` (`d3dkmdt.h`): `VidPnSourceId`, `FirstEntry`,
/// `NumEntries`, `pLookupTable` (a `D3DKMDT_PALETTEDATA*`).
#[repr(C)]
pub struct DxgkArgSetPalette {
    pub vid_pn_source_id: u32,
    pub first_entry: u32,
    pub num_entries: u32,
    pub _pad: u32,
    pub p_lookup_table: Pvoid,
}

const _: () = assert!(size_of::<DxgkArgSetPalette>() == 24);
const _: () = assert!(offset_of!(DxgkArgSetPalette, vid_pn_source_id) == 0);
const _: () = assert!(offset_of!(DxgkArgSetPalette, first_entry) == 4);
const _: () = assert!(offset_of!(DxgkArgSetPalette, num_entries) == 8);
const _: () = assert!(offset_of!(DxgkArgSetPalette, p_lookup_table) == 16);

/// WDDM `DXGK_ENUM_PIVOT` (`d3dkmddi.h` L782-786): `VidPnSourceId`,
/// `VidPnTargetId`.
#[repr(C)]
pub struct DxgkEnumPivot {
    pub vid_pn_source_id: u32,
    pub vid_pn_target_id: u32,
}

const _: () = assert!(size_of::<DxgkEnumPivot>() == 8);

/// WDDM `DXGKARG_ENUMVIDPNCOFUNCMODALITY` (`d3dkmddi.h` L788-793):
/// `hConstrainingVidPn`, `EnumPivotType`, `EnumPivot`.
#[repr(C)]
pub struct DxgkArgEnumVidPnCofuncModality {
    pub h_constraining_vid_pn: DxgkHVIDPN,
    pub enum_pivot_type: u32,
    pub enum_pivot: DxgkEnumPivot,
}

const _: () = assert!(size_of::<DxgkArgEnumVidPnCofuncModality>() == 24);
const _: () = assert!(offset_of!(DxgkArgEnumVidPnCofuncModality, enum_pivot_type) == 8);
const _: () = assert!(offset_of!(DxgkArgEnumVidPnCofuncModality, enum_pivot) == 0xc);

/// WDDM `DXGKARG_RENDER` (`d3dkmddi.h` L150-167): command buffer + DMA buffer
/// + allocation/patch lists for a single render dispatch.
#[repr(C)]
pub struct DxgkArgRender {
    pub p_command: *const c_void,
    pub command_length: u32,
    pub _pad0: u32,
    pub p_dma_buffer: *mut c_void,
    pub dma_size: u32,
    pub _pad1: u32,
    pub p_dma_buffer_private_data: *mut c_void,
    pub dma_buffer_private_data_size: u32,
    pub _pad2: u32,
    pub p_allocation_list: *const c_void,
    pub allocation_list_size: u32,
    pub _pad3: u32,
    pub p_patch_location_list_in: *const c_void,
    pub patch_location_list_in_size: u32,
    pub _pad4: u32,
    pub p_patch_location_list_out: *mut c_void,
    pub patch_location_list_out_size: u32,
    pub _pad5: u32,
    pub multipass_offset: u32,
    pub dma_buffer_segment_id: u32,
    pub dma_buffer_physical_address: i64,
}

const _: () = assert!(size_of::<DxgkArgRender>() == 112);
const _: () = assert!(offset_of!(DxgkArgRender, p_command) == 0);
const _: () = assert!(offset_of!(DxgkArgRender, command_length) == 8);
const _: () = assert!(offset_of!(DxgkArgRender, p_dma_buffer) == 16);
const _: () = assert!(offset_of!(DxgkArgRender, dma_size) == 24);
const _: () = assert!(offset_of!(DxgkArgRender, p_dma_buffer_private_data) == 32);
const _: () = assert!(offset_of!(DxgkArgRender, dma_buffer_private_data_size) == 40);
const _: () = assert!(offset_of!(DxgkArgRender, p_allocation_list) == 48);
const _: () = assert!(offset_of!(DxgkArgRender, allocation_list_size) == 56);
const _: () = assert!(offset_of!(DxgkArgRender, p_patch_location_list_in) == 64);
const _: () = assert!(offset_of!(DxgkArgRender, patch_location_list_in_size) == 72);
const _: () = assert!(offset_of!(DxgkArgRender, p_patch_location_list_out) == 80);
const _: () = assert!(offset_of!(DxgkArgRender, patch_location_list_out_size) == 88);
const _: () = assert!(offset_of!(DxgkArgRender, multipass_offset) == 96);
const _: () = assert!(offset_of!(DxgkArgRender, dma_buffer_segment_id) == 100);
const _: () = assert!(offset_of!(DxgkArgRender, dma_buffer_physical_address) == 104);

/// WDDM `DXGKARG_PRESENT` (`d3dkmddi.h` L256-299, WDDM 2.0+): present/flip
/// arguments including DMA buffer, destination rect, flip interval and flags.
#[repr(C)]
pub struct DxgkArgPresent {
    pub p_dma_buffer: *mut c_void,
    pub dma_size: u32,
    pub _pad0: u32,
    pub p_dma_buffer_private_data: *mut c_void,
    pub dma_buffer_private_data_size: u32,
    pub _pad1: u32,
    pub p_allocation_list: *const c_void,
    pub p_patch_location_list_out: *mut c_void,
    pub patch_location_list_out_size: u32,
    pub _pad2: u32,
    pub multipass_offset: u32,
    pub color: u32,
    pub dst_rect: DxgkRect,
    pub src_rect: DxgkRect,
    pub sub_rect_cnt: u32,
    pub _pad3: u32,
    pub p_dst_sub_rects: *const DxgkRect,
    pub flip_interval: u32,
    pub flags: u32,
    pub dma_buffer_segment_id: u32,
    pub _pad4: u32,
    pub dma_buffer_physical_address: i64,
    pub reserved: u32,
    pub _pad5: u32,
    pub dma_buffer_gpu_virtual_address: u64,
    pub num_src_allocations: u32,
    pub num_dst_allocations: u32,
    pub private_driver_data_size: u32,
    pub _pad6: u32,
    pub p_private_driver_data: *mut c_void,
}

const _: () = assert!(size_of::<DxgkArgPresent>() == 176);
const _: () = assert!(offset_of!(DxgkArgPresent, p_dma_buffer) == 0);
const _: () = assert!(offset_of!(DxgkArgPresent, dma_size) == 8);
const _: () = assert!(offset_of!(DxgkArgPresent, p_dma_buffer_private_data) == 16);
const _: () = assert!(offset_of!(DxgkArgPresent, dma_buffer_private_data_size) == 24);
const _: () = assert!(offset_of!(DxgkArgPresent, p_allocation_list) == 32);
const _: () = assert!(offset_of!(DxgkArgPresent, p_patch_location_list_out) == 40);
const _: () = assert!(offset_of!(DxgkArgPresent, patch_location_list_out_size) == 48);
const _: () = assert!(offset_of!(DxgkArgPresent, multipass_offset) == 56);
const _: () = assert!(offset_of!(DxgkArgPresent, color) == 60);
const _: () = assert!(offset_of!(DxgkArgPresent, dst_rect) == 64);
const _: () = assert!(offset_of!(DxgkArgPresent, src_rect) == 80);
const _: () = assert!(offset_of!(DxgkArgPresent, sub_rect_cnt) == 96);
const _: () = assert!(offset_of!(DxgkArgPresent, p_dst_sub_rects) == 104);
const _: () = assert!(offset_of!(DxgkArgPresent, flip_interval) == 112);
const _: () = assert!(offset_of!(DxgkArgPresent, flags) == 116);
const _: () = assert!(offset_of!(DxgkArgPresent, dma_buffer_segment_id) == 120);
const _: () = assert!(offset_of!(DxgkArgPresent, dma_buffer_physical_address) == 128);
const _: () = assert!(offset_of!(DxgkArgPresent, reserved) == 136);
const _: () = assert!(offset_of!(DxgkArgPresent, dma_buffer_gpu_virtual_address) == 144);
const _: () = assert!(offset_of!(DxgkArgPresent, num_src_allocations) == 152);
const _: () = assert!(offset_of!(DxgkArgPresent, num_dst_allocations) == 156);
const _: () = assert!(offset_of!(DxgkArgPresent, private_driver_data_size) == 160);
const _: () = assert!(offset_of!(DxgkArgPresent, p_private_driver_data) == 168);

/// `D3DKMDT_ENUMCOFUNCMODALITY_PIVOT_TYPE` (`d3dkmdt.h` L1303-1312).
const EPT_VIDPN_SOURCE: u32 = 1;

/// WDDM `DXGKARG_CREATEPROCESS` (`+0x00`: `hDxgkProcess`, `+0x08`: `hKmdProcess` out, `+0x10`: `Flags`).
#[repr(C)]
pub struct DxgkArgCreateProcess {
    pub h_dxgk_process: Pvoid,
    pub h_kmd_process: Pvoid,
    pub flags: u32,
    pub _pad: u32,
}

/// WDDM `DXGKARG_GETROOTPAGETABLESIZE` (`+0x00`: `NumberOfPte` in/out, `+0x04`: `PhysicalAdapterIndex`).
#[repr(C)]
pub struct DxgkArgGetRootPageTableSize {
    pub number_of_pte: u32,
    pub physical_adapter_index: u32,
}

/// WDDM `DXGKARG_SETROOTPAGETABLE` (`+0x00`: `hContext`, `+0x08`: `Address` phys/segment, `+0x18`: `NumEntries`).
#[repr(C)]
pub struct DxgkArgSetRootPageTable {
    pub h_context: Pvoid,
    pub segment_id: u32,
    pub _pad0: u32,
    pub segment_offset: u64,
    pub num_entries: u32,
    pub _pad1: u32,
}

/// WDDM `DXGKARG_MAPCPUHOSTAPERTURE` (`+0x00`: `hAllocation`, `+0x08`: `SegmentId`, `+0x10`: `NumberOfPages`, `+0x18`: `pPages`).
#[repr(C)]
pub struct DxgkArgMapCpuHostAperture {
    pub h_allocation: Pvoid,
    pub segment_id: u16,
    pub physical_adapter_index: u16,
    pub number_of_pages: u32,
    pub p_pages: *const u32,
    pub p_cpu_host_aperture_pages: *const u32,
}

/// WDDM `DXGKARG_UNMAPCPUHOSTAPERTURE` (`+0x00`: `NumberOfPages`, `+0x08`: `pCpuHostAperturePages`).
#[repr(C)]
pub struct DxgkArgUnmapCpuHostAperture {
    pub number_of_pages: u32,
    pub physical_adapter_index: u16,
    pub _pad: u16,
    pub p_cpu_host_aperture_pages: *const u32,
}

/// Exact x64 WDK `DXGK_ALLOCATIONINFO` (`0x58` B).
#[repr(C)]
pub struct DxgkAllocationInfo {
    pub p_private_driver_data: Pvoid,
    pub private_driver_data_size: u32,
    pub alignment: u32,
    pub size: usize,
    pub pitch_aligned_size: usize,
    pub hinted_bank: u32,
    pub preferred_segment: u32,
    pub supported_read_segment_set: u32,
    pub supported_write_segment_set: u32,
    pub eviction_segment_set: u32,
    pub physical_adapter_index: u32,
    pub h_allocation: Pvoid,
    pub flags: u32,
    pub _pad0: u32,
    pub p_allocation_usage_hint: Pvoid,
    pub allocation_priority: u32,
    pub flags2: u32,
}

const _: () = {
    assert!(core::mem::offset_of!(DxgkAllocationInfo, size) == 0x10);
    assert!(core::mem::offset_of!(DxgkAllocationInfo, preferred_segment) == 0x24);
    assert!(core::mem::offset_of!(DxgkAllocationInfo, supported_read_segment_set) == 0x28);
    assert!(core::mem::offset_of!(DxgkAllocationInfo, h_allocation) == 0x38);
    assert!(core::mem::offset_of!(DxgkAllocationInfo, flags) == 0x40);
    assert!(core::mem::offset_of!(DxgkAllocationInfo, allocation_priority) == 0x50);
    assert!(size_of::<DxgkAllocationInfo>() == 0x58);
};

/// Exact x64 WDK `DXGKARG_CREATEALLOCATION` (`0x28` B).
#[repr(C)]
pub struct DxgkArgCreateAllocation {
    pub private_driver_data: Pvoid,
    pub private_driver_data_size: u32,
    pub num_allocations: u32,
    pub p_allocation_info: *mut DxgkAllocationInfo,
    pub h_resource: Pvoid,
    pub flags: u32,
    pub _pad: u32,
}

/// Exact x64 WDK `DXGKARG_DESTROYALLOCATION` (`0x20` B).
#[repr(C)]
pub struct DxgkArgDestroyAllocation {
    pub num_allocations: u32,
    pub _pad0: u32,
    pub p_allocation_list: *const Pvoid,
    pub h_resource: Pvoid,
    pub flags: u32,
    pub _pad1: u32,
}

/// Exact x64 WDK `DXGK_OPENALLOCATIONINFO` (`0x20` B).
#[repr(C)]
pub struct DxgkOpenAllocationInfo {
    pub h_allocation: u32,
    pub _pad0: u32,
    pub p_private_driver_data: Pvoid,
    pub private_driver_data_size: u32,
    pub _pad1: u32,
    pub h_device_specific_allocation: Pvoid,
}

/// Exact x64 WDK `DXGKARG_OPENALLOCATION` prefix (`0x28` B).
#[repr(C)]
pub struct DxgkArgOpenAllocation {
    pub num_allocations: u32,
    pub _pad0: u32,
    pub p_open_allocation: *mut DxgkOpenAllocationInfo,
    pub p_private_driver_data: Pvoid,
    pub private_driver_size: u32,
    pub flags: u32,
}

/// Exact x64 WDK `DXGKARG_CLOSEALLOCATION` (`0x10` B).
#[repr(C)]
pub struct DxgkArgCloseAllocation {
    pub num_allocations: u32,
    pub _pad0: u32,
    pub p_open_handle_list: *const Pvoid,
}

const _: () = {
    assert!(core::mem::offset_of!(DxgkArgCreateAllocation, p_allocation_info) == 0x10);
    assert!(core::mem::offset_of!(DxgkArgDestroyAllocation, p_allocation_list) == 0x08);
    assert!(core::mem::offset_of!(DxgkOpenAllocationInfo, h_device_specific_allocation) == 0x18);
    assert!(size_of::<DxgkOpenAllocationInfo>() == 0x20);
    assert!(core::mem::offset_of!(DxgkArgCloseAllocation, p_open_handle_list) == 0x08);
    assert!(size_of::<DxgkArgCloseAllocation>() == 0x10);
};

/// WDDM `DXGKARG_DESCRIBEALLOCATION` (44 B): hAllocation, Width, Height, Format, MultisampleMethod, RefreshRate, PrivateDriverFormatAttribute, Flags, Rotation.
#[repr(C)]
pub struct DxgkArgDescribeAllocation {
    pub h_allocation: Pvoid,
    pub width: u32,
    pub height: u32,
    pub format: u32,
    pub multisample_method: u32,
    pub refresh_rate: [u32; 2],
    pub private_driver_format_attribute: u32,
    pub flags: u32,
    pub rotation: u32,
}
const _: () = {
    assert!(core::mem::size_of::<DxgkArgDescribeAllocation>() == 48);
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, h_allocation) == 0);
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, width) == 8);
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, height) == 12);
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, format) == 16);
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, multisample_method) == 20);
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, refresh_rate) == 24);
    assert!(
        core::mem::offset_of!(DxgkArgDescribeAllocation, private_driver_format_attribute) == 32
    );
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, flags) == 36);
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, rotation) == 40);
};

/// Exact x64 WDK `DXGK_PTE` (`0x10` B, `PageAddress` is byte-addressed PA/segment offset).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct DxgkPte {
    pub flags: u64,
    pub page_address: u64,
}

/// Exact x64 WDK `DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE` (`0x68` B, starts at `+0x28` of `DXGKARG_BUILDPAGINGBUFFER`).
#[repr(C)]
pub struct DxgkBuildPagingUpdatePageTable {
    pub page_table_level: u32,
    pub _pad0: u32,
    pub h_allocation: Pvoid,
    pub page_table_address_lo: u64, // CpuVirtual / GpuVirtual / GpuPhysical.SegmentId
    pub page_table_address_hi: u64, // GpuPhysical.SegmentOffset
    pub p_page_table_entries: *const DxgkPte,
    pub start_index: u32,
    pub num_page_table_entries: u32,
    pub reserved0: u32,
    pub flags: u32,
    pub driver_protection: u64,
    pub allocation_offset_in_bytes: u64,
    pub h_process: Pvoid,
    pub update_mode: u32,
    pub _pad1: u32,
    pub p_page_table_entries_64kb: *const DxgkPte,
    pub first_pte_virtual_address: u64,
}

/// Exact x64 WDK `DXGK_BUILDPAGINGBUFFER_FLUSHTLB` (`0x28` B, starts at `+0x28`).
#[repr(C)]
pub struct DxgkBuildPagingFlushTlb {
    pub root_segment_id: u32,
    pub _pad0: u32,
    pub root_segment_offset: u64,
    pub h_process: Pvoid,
    pub start_virtual_address: u64,
    pub end_virtual_address: u64,
}

/// Exact x64 WDK `DXGK_BUILDPAGINGBUFFER_FILLVIRTUAL` (`0x28` B, starts at `+0x28`).
#[repr(C)]
pub struct DxgkBuildPagingFillVirtual {
    pub h_allocation: Pvoid,
    pub allocation_offset_in_bytes: u64,
    pub fill_size_in_bytes: u64,
    pub fill_pattern: u32,
    pub _pad0: u32,
    pub destination_virtual_address: u64,
}

/// Exact x64 WDK `DXGK_BUILDPAGINGBUFFER_TRANSFERVIRTUAL` (`0x40` B, starts at `+0x28`).
#[repr(C)]
pub struct DxgkBuildPagingTransferVirtual {
    pub h_allocation: Pvoid,
    pub allocation_offset_in_bytes: u64,
    pub transfer_size_in_bytes: u64,
    pub source_virtual_address: u64,
    pub destination_virtual_address: u64,
    pub source_page_table: u64,
    pub transfer_direction: u32,
    pub flags: u32,
    pub destination_page_table: u64,
}

/// Exact x64 WDK `DXGKARG_BUILDPAGINGBUFFER` (`0x140` B; union payload at `+0x28`, `0x100` B).
#[repr(C)]
pub struct DxgkArgBuildPagingBuffer {
    pub p_dma_buffer: Pvoid,
    pub dma_size: u32,
    pub _pad0: u32,
    pub p_dma_buffer_private_data: Pvoid,
    pub dma_buffer_private_data_size: u32,
    pub operation: u32,
    pub multipass_offset: u32,
    pub _pad1: u32,
    pub payload: [u64; 32],
    pub h_system_context: Pvoid,
    pub dma_buffer_gpu_va: u64,
    pub dma_buffer_write_offset: u32,
    pub _pad2: u32,
}

const _: () = {
    assert!(size_of::<DxgkPte>() == 0x10);
    assert!(offset_of!(DxgkArgBuildPagingBuffer, operation) == 0x1c);
    assert!(offset_of!(DxgkArgBuildPagingBuffer, payload) == 0x28);
    assert!(size_of::<DxgkArgBuildPagingBuffer>() == 0x140);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, page_table_address_lo) == 0x10);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, p_page_table_entries) == 0x20);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, start_index) == 0x28);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, flags) == 0x34);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, h_process) == 0x48);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, update_mode) == 0x50);
    assert!(size_of::<DxgkBuildPagingUpdatePageTable>() == 0x68);
};

/// WDDM 2.4 `DXGKARG_CREATEHWQUEUE` subset (`+0x00`: `hHwQueue` in/out, `+0x08`: `PrivateDriverDataSize`, `+0x10`: `pPrivateDriverData`, `+0x18`: `hHwQueueProgressFence`, `+0x28`: `HwQueueProgressFenceGPUVirtualAddress`).
#[repr(C)]
pub struct DxgkArgCreateHwQueue {
    pub h_hw_queue: Pvoid,
    pub private_driver_data_size: u32,
    pub flags: u32,
    pub p_private_driver_data: Pvoid,
    pub h_hw_queue_progress_fence: Pvoid,
    pub hw_queue_progress_fence_cpu_va: Pvoid,
    pub hw_queue_progress_fence_gpu_va: u64,
}

/// WDDM 2.4 `DXGKARG_SUBMITCOMMANDTOHWQUEUE` verified in `621.47` (`0x140e09d77..0x140e09dac`):
/// `+0x00`: `hHwQueue`, `+0x08`: `DmaBufferVirtualAddress`, `+0x10`: `DmaBufferSize`, `+0x20`: `DmaBufferPrivateData`.
#[repr(C)]
pub struct DxgkArgSubmitCommandToHwQueue {
    pub h_hw_queue: Pvoid,
    pub dma_buffer_virtual_address: u64,
    pub dma_buffer_size: u32,
    pub _pad0: u32,
    pub dma_buffer_private_data_size: u32,
    pub _pad1: u32,
    pub dma_buffer_private_data: Pvoid,
    pub hw_queue_progress_fence_id: u64,
}

/// Exact x64 WDK `DXGKARG_SIGNALMONITOREDFENCE` (`d3dkmddi.h:5731`, `0x50` B).
#[repr(C)]
pub struct DxgkArgSignalMonitoredFence {
    pub kernel_submission_type: u32,
    pub _pad0: u32,
    pub p_dma_buffer: Pvoid,
    pub dma_buffer_gpu_va: u64,
    pub dma_size: u32,
    pub _pad1: u32,
    pub p_dma_buffer_private_data: Pvoid,
    pub dma_buffer_private_data_size: u32,
    pub multipass_offset: u32,
    pub monitored_fence_gpu_va: u64,
    pub monitored_fence_value: u64,
    pub monitored_fence_cpu_va: Pvoid,
    pub h_hw_queue: Pvoid,
}

const _: () = {
    assert!(offset_of!(DxgkArgSignalMonitoredFence, p_dma_buffer) == 0x08);
    assert!(offset_of!(DxgkArgSignalMonitoredFence, dma_size) == 0x18);
    assert!(offset_of!(DxgkArgSignalMonitoredFence, p_dma_buffer_private_data) == 0x20);
    assert!(offset_of!(DxgkArgSignalMonitoredFence, monitored_fence_gpu_va) == 0x30);
    assert!(offset_of!(DxgkArgSignalMonitoredFence, monitored_fence_value) == 0x38);
    assert!(offset_of!(DxgkArgSignalMonitoredFence, monitored_fence_cpu_va) == 0x40);
    assert!(size_of::<DxgkArgSignalMonitoredFence>() == 0x50);
};

/// Exact `0x608`-byte (1,544-byte) WDDM 3.3 `DRIVER_INITIALIZATION_DATA` verified from
/// `621.47` `nvlddmkm.sys` (`0x1461f0563`, `0x1461f2e10`, `0x1461f3f70`).
///
/// Allocated in NonPagedPool during `DriverEntry` to keep kernel stack frames well below 1,024 bytes.
#[repr(C)]
pub struct DriverInitializationData {
    /// `+0x000`: `DXGKDDI_INTERFACE_VERSION` (`0x11007` for WDDM 3.3 / `621.47`).
    pub version: u32,
    pub _pad0: u32,
    /// `+0x008` (slot 1): `DxgkDdiAddDevice`
    pub dxgk_ddi_add_device:
        Option<unsafe extern "system" fn(*mut DeviceObject, *mut Pvoid) -> NtStatusRaw>,
    /// `+0x010` (slot 2): `DxgkDdiStartDevice`
    pub dxgk_ddi_start_device: Option<
        unsafe extern "system" fn(
            Pvoid,
            *const DxgkStartInfo,
            *const DxgkInterface,
            *mut u32,
            *mut u32,
        ) -> NtStatusRaw,
    >,
    /// `+0x018` (slot 3): `DxgkDdiStopDevice`
    pub dxgk_ddi_stop_device: Option<unsafe extern "system" fn(Pvoid) -> NtStatusRaw>,
    /// `+0x020` (slot 4): `DxgkDdiRemoveDevice`
    pub dxgk_ddi_remove_device: Option<unsafe extern "system" fn(Pvoid) -> NtStatusRaw>,
    /// `+0x028` (slot 5): `DxgkDdiDispatchIoRequest`
    pub dxgk_ddi_dispatch_io_request:
        Option<unsafe extern "system" fn(Pvoid, u32, Pvoid) -> NtStatusRaw>,
    /// `+0x030` (slot 6): `DxgkDdiInterruptRoutine` (non-paged)
    pub dxgk_ddi_interrupt_routine: Option<unsafe extern "system" fn(Pvoid, u32) -> u8>,
    /// `+0x038` (slot 7): `DxgkDdiDpcRoutine` (non-paged)
    pub dxgk_ddi_dpc_routine: Option<unsafe extern "system" fn(Pvoid)>,
    /// `+0x040` (slot 8): `DxgkDdiQueryChildRelations` (`0x141988f00`)
    pub dxgk_ddi_query_child_relations:
        Option<unsafe extern "system" fn(Pvoid, Pvoid, u32) -> NtStatusRaw>,
    /// `+0x048` (slot 9): `DxgkDdiQueryChildStatus` (`0x141989240`)
    pub dxgk_ddi_query_child_status:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkChildStatus, u8) -> NtStatusRaw>,
    /// `+0x050` (slot 10): `DxgkDdiQueryDeviceDescriptor` (`0x141989600`)
    pub dxgk_ddi_query_device_descriptor:
        Option<unsafe extern "system" fn(Pvoid, u32, *mut DxgkDeviceDescriptor) -> NtStatusRaw>,
    /// `+0x058` (slot 11): `DxgkDdiSetPowerState` (`0x141989e80`)
    pub dxgk_ddi_set_power_state:
        Option<unsafe extern "system" fn(Pvoid, u32, u32, u32) -> NtStatusRaw>,
    /// `+0x060` (slot 12): `DxgkDdiNotifyAcpiEvent`
    pub _reserved_60: Pvoid,
    /// `+0x068` (slot 13): `DxgkDdiResetDevice` (non-paged)
    pub dxgk_ddi_reset_device: Option<unsafe extern "system" fn(Pvoid)>,
    /// `+0x070` (slot 14): `DxgkDdiUnload`
    pub dxgk_ddi_unload: Option<unsafe extern "system" fn()>,
    /// `+0x078..+0x080`: `QueryInterface`, `ControlEtwLogging` (2 slots)
    pub _reserved_78_88: [Pvoid; 2],
    /// `+0x088` (slot 17): `DxgkDdiQueryAdapterInfo` (`0x141890db0`)
    pub dxgk_ddi_query_adapter_info:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgQueryAdapterInfo) -> NtStatusRaw>,
    /// `+0x090` (slot 18): `DxgkDdiCreateDevice` (`0x14188a770`)
    pub dxgk_ddi_create_device:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgCreateDevice) -> NtStatusRaw>,
    /// `+0x098` (slot 19): `DxgkDdiCreateAllocation` (`0x141889f60`)
    pub dxgk_ddi_create_allocation:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgCreateAllocation) -> NtStatusRaw>,
    /// `+0x0a0` (slot 20): `DxgkDdiDestroyAllocation` (`0x14188b710`)
    pub dxgk_ddi_destroy_allocation:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgDestroyAllocation) -> NtStatusRaw>,
    /// `+0x0a8` (slot 21): `DxgkDdiDescribeAllocation` (`0x14188b4b0`)
    pub dxgk_ddi_describe_allocation:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgDescribeAllocation) -> NtStatusRaw>,
    /// `+0x0b0` (slot 22): `DxgkDdiGetStandardAllocationDriverData` (`0x14188ea70`)
    pub dxgk_ddi_get_standard_allocation_driver_data: Option<
        unsafe extern "system" fn(
            Pvoid,
            *mut DxgkArgGetStandardAllocationDriverData,
        ) -> NtStatusRaw,
    >,
    /// `+0x0b8` (slot 23): `DxgkDdiAcquireSwizzlingRange`
    pub dxgk_ddi_acquire_swizzling_range:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgAcquireSwizzlingRange) -> NtStatusRaw>,
    pub dxgk_ddi_release_swizzling_range: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgReleaseSwizzlingRange) -> NtStatusRaw,
    >,
    pub dxgk_ddi_patch:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgPatch) -> NtStatusRaw>,
    /// `+0x0d0` (slot 26): `DxgkDdiSubmitCommand` (non-paged)
    pub dxgk_ddi_submit_command:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgSubmitCommand) -> NtStatusRaw>,
    /// `+0x0d8` (slot 27): `DxgkDdiPreemptCommand` (non-paged)
    pub dxgk_ddi_preempt_command:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgPreemptCommand) -> NtStatusRaw>,
    /// `+0x0e0` (slot 28): `DxgkDdiBuildPagingBuffer`
    pub dxgk_ddi_build_paging_buffer:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgBuildPagingBuffer) -> NtStatusRaw>,
    /// `+0x0e8` (slot 29): `DxgkDdiSetPalette`
    pub dxgk_ddi_set_palette:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgSetPalette) -> NtStatusRaw>,
    /// `+0x0f0` (slot 30): `DxgkDdiSetPointerPosition`
    pub dxgk_ddi_set_pointer_position:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgSetPointerPosition) -> NtStatusRaw>,
    /// `+0x0f8` (slot 31): `DxgkDdiSetPointerShape`
    pub dxgk_ddi_set_pointer_shape:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgSetPointerShape) -> NtStatusRaw>,
    /// `+0x100` (slot 32): `DxgkDdiResetFromTimeout`
    pub dxgk_ddi_reset_from_timeout: Option<unsafe extern "system" fn(Pvoid) -> NtStatusRaw>,
    /// `+0x108` (slot 33): `DxgkDdiRestartFromTimeout`
    pub dxgk_ddi_restart_from_timeout: Option<unsafe extern "system" fn(Pvoid) -> NtStatusRaw>,
    /// `+0x110` (slot 34): `DxgkDdiEscape`
    pub dxgk_ddi_escape:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgEscape) -> NtStatusRaw>,
    /// `+0x118` (slot 35): `DxgkDdiCollectDbgInfo`
    pub dxgk_ddi_collect_dbg_info:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgCollectDbgInfo) -> NtStatusRaw>,
    /// `+0x120` (slot 36): `DxgkDdiQueryCurrentFence` (WDK `dispmprt.h`)
    pub dxgk_ddi_query_current_fence:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgQueryCurrentFence) -> NtStatusRaw>,
    /// `+0x128` (slot 37): `DxgkDdiIsSupportedVidPn`
    pub dxgk_ddi_is_supported_vid_pn:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgIsSupportedVidPn) -> NtStatusRaw>,
    /// `+0x130` (slot 38): `DxgkDdiRecommendFunctionalVidPn` (WDK `dispmprt.h`)
    pub dxgk_ddi_recommend_functional_vid_pn: Option<
        unsafe extern "system" fn(Pvoid, *mut DxgkArgRecommendFunctionalVidPn) -> NtStatusRaw,
    >,
    /// `+0x138` (slot 39): `DxgkDdiEnumVidPnCofuncModality`
    pub dxgk_ddi_enum_vid_pn_cofunc_modality: Option<
        unsafe extern "system" fn(Pvoid, *mut DxgkArgEnumVidPnCofuncModality) -> NtStatusRaw,
    >,
    /// `+0x140` (slot 40): `DxgkDdiSetVidPnSourceAddress` (non-paged)
    pub dxgk_ddi_set_vid_pn_source_address: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgSetVidPnSourceAddress) -> NtStatusRaw,
    >,
    /// `+0x148` (slot 41): `DxgkDdiSetVidPnSourceVisibility`
    pub dxgk_ddi_set_vid_pn_source_visibility: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgSetVidPnSourceVisibility) -> NtStatusRaw,
    >,
    /// `+0x150` (slot 42): `DxgkDdiCommitVidPn`
    pub dxgk_ddi_commit_vid_pn:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgCommitVidPn) -> NtStatusRaw>,
    /// `+0x158` (slot 43): `DxgkDdiUpdateActiveVidPnPresentPath`
    pub dxgk_ddi_update_active_vid_pn_present_path:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkVidPnPresentPathHeader) -> NtStatusRaw>,
    /// `+0x160` (slot 44): `DxgkDdiRecommendMonitorModes` (WDK `dispmprt.h`)
    pub dxgk_ddi_recommend_monitor_modes: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgRecommendMonitorModes) -> NtStatusRaw,
    >,
    /// `+0x168` (slot 45): `DxgkDdiRecommendVidPnTopology` (WDK `dispmprt.h`)
    pub dxgk_ddi_recommend_vid_pn_topology: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgRecommendVidPnTopology) -> NtStatusRaw,
    >,
    /// `+0x170` (slot 46): `DxgkDdiGetScanLine`
    pub dxgk_ddi_get_scan_line:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgGetScanLine) -> NtStatusRaw>,
    /// `+0x178` (slot 47): `DxgkDdiStopCapture`
    pub dxgk_ddi_stop_capture:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgStopCapture) -> NtStatusRaw>,
    /// `+0x180` (slot 48): `DxgkDdiControlInterrupt`
    pub dxgk_ddi_control_interrupt:
        Option<unsafe extern "system" fn(Pvoid, u32, u8) -> NtStatusRaw>,
    /// `+0x188` (slot 49): `DxgkDdiCreateOverlay`
    pub dxgk_ddi_create_overlay:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgCreateOverlay) -> NtStatusRaw>,
    /// `+0x190` (slot 50): `DxgkDdiDestroyDevice`
    pub dxgk_ddi_destroy_device: Option<unsafe extern "system" fn(Pvoid) -> NtStatusRaw>,
    /// `+0x198` (slot 51): `DxgkDdiOpenAllocation`
    pub dxgk_ddi_open_allocation:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgOpenAllocation) -> NtStatusRaw>,
    /// `+0x1a0` (slot 52): `DxgkDdiCloseAllocation`
    pub dxgk_ddi_close_allocation:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgCloseAllocation) -> NtStatusRaw>,
    /// `+0x1a8` (slot 53): `DxgkDdiRender`
    pub dxgk_ddi_render:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgRender) -> NtStatusRaw>,
    /// `+0x1b0` (slot 54): `DxgkDdiPresent`
    pub dxgk_ddi_present:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgPresent) -> NtStatusRaw>,
    /// `+0x1b8` (slot 55): `DxgkDdiUpdateOverlay`
    pub dxgk_ddi_update_overlay:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgUpdateOverlay) -> NtStatusRaw>,
    /// `+0x1c0` (slot 56): `DxgkDdiFlipOverlay`
    pub dxgk_ddi_flip_overlay:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgFlipOverlay) -> NtStatusRaw>,
    /// `+0x1c8` (slot 57): `DxgkDdiDestroyOverlay`
    pub dxgk_ddi_destroy_overlay: Option<unsafe extern "system" fn(Pvoid) -> NtStatusRaw>,
    /// `+0x1d0` (slot 58): `DxgkDdiCreateContext`
    pub dxgk_ddi_create_context:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgCreateContext) -> NtStatusRaw>,
    /// `+0x1d8` (slot 59): `DxgkDdiDestroyContext`
    pub dxgk_ddi_destroy_context: Option<unsafe extern "system" fn(Pvoid) -> NtStatusRaw>,
    /// `+0x1e0` (slot 60): `DxgkDdiDescribePageTable` (WDDM 1.1, opaque)
    pub dxgk_ddi_describe_page_table: Pvoid,
    /// `+0x1e8` (slot 61): `DxgkDdiUpdatePageTable` (WDDM 1.1, opaque)
    pub dxgk_ddi_update_page_table: Pvoid,
    /// `+0x1f0` (slot 62): `DxgkDdiUpdatePageDirectory` (WDDM 1.1, opaque)
    pub dxgk_ddi_update_page_directory: Pvoid,
    /// `+0x1f8` (slot 63): `DxgkDdiMovePageDirectory` (WDDM 1.1, opaque)
    pub dxgk_ddi_move_page_directory: Pvoid,
    /// `+0x200` (slot 64): `DxgkDdiSubmitRender` (WDDM 1.1, opaque)
    pub dxgk_ddi_submit_render: Pvoid,
    /// `+0x208` (slot 65): `DxgkDdiCreateAllocation2` (WDDM 1.1, opaque)
    pub dxgk_ddi_create_allocation2: Pvoid,
    /// `+0x210` (slot 66): `DxgkDdiRenderKm` (WDDM 1.1, same sig as DxgkDdiRender)
    pub dxgk_ddi_render_km:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgRender) -> NtStatusRaw>,
    /// `+0x218` (slot 67): Reserved (WDDM 1.1)
    pub _reserved_218: Pvoid,
    /// `+0x220` (slot 68): WDDM 1.1 reserved
    pub _reserved_220: Pvoid,
    /// `+0x228` (slot 69): WDDM 1.1 reserved
    pub _reserved_228: Pvoid,
    /// `+0x230` (slot 70): `DxgkDdiQueryVidPnHWCapability`
    pub dxgk_ddi_query_vid_pn_hw_capability:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgQueryVidPnHWCaps) -> NtStatusRaw>,
    /// `+0x238` (slot 71): `DxgkDdiSetPowerComponentFState`
    pub dxgk_ddi_set_power_component_f_state:
        Option<unsafe extern "system" fn(Pvoid, u32, u32) -> NtStatusRaw>,
    /// `+0x240` (slot 72): `DxgkDdiQueryDependentEngineGroup`
    pub dxgk_ddi_query_dependent_engine_group: Option<
        unsafe extern "system" fn(Pvoid, *mut DxgkArgQueryDependentEngineGroup) -> NtStatusRaw,
    >,
    /// `+0x248` (slot 73): `DxgkDdiQueryEngineStatus`
    pub dxgk_ddi_query_engine_status:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgQueryEngineStatus) -> NtStatusRaw>,
    /// `+0x250` (slot 74): `DxgkDdiResetEngine`
    pub dxgk_ddi_reset_engine:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgResetEngine) -> NtStatusRaw>,
    /// `+0x258` (slot 75): `DxgkDdiStopDeviceAndReleasePostDisplayOwnership`
    pub dxgk_ddi_stop_device_and_release_post_display_ownership:
        Option<unsafe extern "system" fn(Pvoid, u32, *mut DxgkDisplayInformation) -> NtStatusRaw>,
    /// `+0x260` (slot 76): `DxgkDdiSystemDisplayEnable`
    pub dxgk_ddi_system_display_enable: Option<
        unsafe extern "system" fn(
            Pvoid,
            u32,
            *const DxgkArgSystemDisplayEnableFlags,
            *mut u32,
            *mut u32,
            *mut u32,
        ) -> NtStatusRaw,
    >,
    /// `+0x268` (slot 77): `DxgkDdiSystemDisplayWrite`
    pub dxgk_ddi_system_display_write:
        Option<unsafe extern "system" fn(Pvoid, Pvoid, u32, u32, u32, u32, u32)>,
    /// `+0x270` (slot 78): `DxgkDdiCancelCommand`
    pub dxgk_ddi_cancel_command:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgCancelCommand) -> NtStatusRaw>,
    /// `+0x278` (slot 79): `DxgkDdiGetChildContainerId`
    pub dxgk_ddi_get_child_container_id:
        Option<unsafe extern "system" fn(Pvoid, u32, *mut DxgkChildContainerId) -> NtStatusRaw>,
    /// `+0x280` (slot 80): `DxgkDdiPowerRuntimeControlRequest`
    pub dxgk_ddi_power_runtime_control_request: Option<
        unsafe extern "system" fn(
            Pvoid,
            *const u8,
            Pvoid,
            usize,
            Pvoid,
            usize,
            *mut usize,
        ) -> NtStatusRaw,
    >,
    /// `+0x288` (slot 81): `DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay`
    pub dxgk_ddi_set_vid_pn_mpo: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgSetVidPnSourceAddressMpo) -> NtStatusRaw,
    >,
    /// `+0x290` (slot 82): `DxgkDdiNotifySurpriseRemoval`
    pub dxgk_ddi_notify_surprise_removal:
        Option<unsafe extern "system" fn(Pvoid, u32) -> NtStatusRaw>,
    /// `+0x298` (slot 83): `DxgkDdiGetNodeMetadata`
    pub dxgk_ddi_get_node_metadata:
        Option<unsafe extern "system" fn(Pvoid, u32, *mut DxgkArgGetNodeMetadata) -> NtStatusRaw>,
    /// `+0x2a0` (slot 84): `DxgkDdiSetPowerPState`
    pub dxgk_ddi_set_power_p_state:
        Option<unsafe extern "system" fn(Pvoid, u32, u32) -> NtStatusRaw>,
    /// `+0x2a8` (slot 85): `DxgkDdiControlInterrupt2` (8-byte struct passed by value in `RDX`)
    pub dxgk_ddi_control_interrupt2:
        Option<unsafe extern "system" fn(Pvoid, DxgkArgControlInterrupt2) -> NtStatusRaw>,
    /// `+0x2b0` (slot 86): `DxgkDdiCheckMultiPlaneOverlaySupport`
    pub dxgk_ddi_check_multi_plane_overlay_support: Option<
        unsafe extern "system" fn(
            Pvoid,
            *const DxgkArgCheckMultiPlaneOverlaySupport,
        ) -> NtStatusRaw,
    >,
    /// `+0x2b8` (slot 87): `DxgkDdiCalibrateGpuClock` (mandatory in WDDM 2.0+)
    pub dxgk_ddi_calibrate_gpu_clock:
        Option<unsafe extern "system" fn(Pvoid, u32, u32, *mut DxgkGpuClockData) -> NtStatusRaw>,
    /// `+0x2c0` (slot 88): `DxgkDdiFormatHistoryBuffer`
    pub dxgk_ddi_format_history_buffer:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgFormatHistoryBuffer) -> NtStatusRaw>,
    /// `+0x2c8` (slot 89): `DxgkDdiRenderGdi`
    pub dxgk_ddi_render_gdi:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgRenderGdi) -> NtStatusRaw>,
    /// `+0x2d0` (slot 90): `DxgkDdiSubmitCommandVirtual` (non-paged)
    pub dxgk_ddi_submit_command_virtual:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgSubmitCommandVirtual) -> NtStatusRaw>,
    /// `+0x2d8` (slot 91): `DxgkDdiSetRootPageTable`
    pub dxgk_ddi_set_root_page_table:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgSetRootPageTable)>,
    /// `+0x2e0` (slot 92): `DxgkDdiGetRootPageTableSize`
    pub dxgk_ddi_get_root_page_table_size:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgGetRootPageTableSize) -> usize>,
    /// `+0x2e8` (slot 93): `DxgkDdiMapCpuHostAperture`
    pub dxgk_ddi_map_cpu_host_aperture:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgMapCpuHostAperture) -> NtStatusRaw>,
    /// `+0x2f0` (slot 94): `DxgkDdiUnmapCpuHostAperture`
    pub dxgk_ddi_unmap_cpu_host_aperture:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgUnmapCpuHostAperture) -> NtStatusRaw>,
    /// `+0x2f8` (slot 95): `DxgkDdiCheckMultiPlaneOverlaySupport2`
    pub dxgk_ddi_check_multi_plane_overlay_support2: Option<
        unsafe extern "system" fn(
            Pvoid,
            *const DxgkArgCheckMultiPlaneOverlaySupport2,
        ) -> NtStatusRaw,
    >,
    /// `+0x300` (slot 96): `DxgkDdiCreateProcess`
    pub dxgk_ddi_create_process:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgCreateProcess) -> NtStatusRaw>,
    /// `+0x308` (slot 97): `DxgkDdiDestroyProcess`
    pub dxgk_ddi_destroy_process: Option<unsafe extern "system" fn(Pvoid, Pvoid) -> NtStatusRaw>,
    /// `+0x310` (slot 98): `DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay2`
    pub dxgk_ddi_set_vid_pn_mpo2: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgSetVidPnSourceAddressMpo2) -> NtStatusRaw,
    >,
    /// `+0x318` (slot 99): Reserved1
    pub dxgk_ddi_reserved1: Pvoid,
    /// `+0x320` (slot 100): Reserved2
    pub dxgk_ddi_reserved2: Pvoid,
    /// `+0x328` (slot 101): `DxgkDdiPowerRuntimeSetDeviceHandle`
    pub dxgk_ddi_power_runtime_set_device_handle:
        Option<unsafe extern "system" fn(Pvoid, Pvoid) -> NtStatusRaw>,
    /// `+0x330` (slot 102): `DxgkDdiSetStablePowerState` (mandatory in WDDM 2.0+)
    pub dxgk_ddi_set_stable_power_state:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgSetStablePowerState)>,
    /// `+0x338` (slot 103): `DxgkDdiSetVideoProtectedRegion`
    pub dxgk_ddi_set_video_protected_region: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgSetVideoProtectedRegion) -> NtStatusRaw,
    >,
    /// `+0x340` (slot 104): `DxgkDdiCheckMultiPlaneOverlaySupport3`
    pub dxgk_ddi_check_multi_plane_overlay_support3: Option<
        unsafe extern "system" fn(
            Pvoid,
            *const DxgkArgCheckMultiPlaneOverlaySupport3,
        ) -> NtStatusRaw,
    >,
    /// `+0x348` (slot 105): `DxgkDdiSetVidPnSourceAddressWithMultiPlaneOverlay3` (non-paged)
    pub dxgk_ddi_set_vid_pn_source_address_mpo3: Option<
        unsafe extern "system" fn(Pvoid, *mut DxgkArgSetVidPnSourceAddressMpo3) -> NtStatusRaw,
    >,
    /// `+0x350` (slot 106): `DxgkDdiPostMultiPlaneOverlayPresent`
    pub dxgk_ddi_post_mpo_present: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgPostMultiPlaneOverlayPresent) -> NtStatusRaw,
    >,
    /// `+0x358` (slot 107): `DxgkDdiValidateUpdateAllocationProperty`
    pub dxgk_ddi_validate_update_alloc_property: Option<
        unsafe extern "system" fn(
            Pvoid,
            *const DxgkArgValidateUpdateAllocationProperty,
        ) -> NtStatusRaw,
    >,
    /// `+0x360` (slot 108): `DxgkDdiControlModeBehavior`
    pub dxgk_ddi_control_mode_behavior:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgControlModeBehavior) -> NtStatusRaw>,
    /// `+0x368` (slot 109): `DxgkDdiUpdateMonitorLinkInfo`
    pub dxgk_ddi_update_monitor_link_info:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgUpdateMonitorLinkInfo) -> NtStatusRaw>,
    /// `+0x370` (slot 110): `DxgkDdiCreateHwContext`
    pub dxgk_ddi_create_hw_context:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgCreateHwContext) -> NtStatusRaw>,
    /// `+0x378` (slot 111): `DxgkDdiDestroyHwContext`
    pub dxgk_ddi_destroy_hw_context: Option<unsafe extern "system" fn(Pvoid) -> NtStatusRaw>,
    /// `+0x380` (slot 112): `DxgkDdiCreateHwQueue`
    pub dxgk_ddi_create_hw_queue:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgCreateHwQueue) -> NtStatusRaw>,
    /// `+0x388` (slot 113): `DxgkDdiDestroyHwQueue`
    pub dxgk_ddi_destroy_hw_queue: Option<unsafe extern "system" fn(Pvoid) -> NtStatusRaw>,
    /// `+0x390` (slot 114): `DxgkDdiSubmitCommandToHwQueue` (non-paged)
    pub dxgk_ddi_submit_command_to_hw_queue: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgSubmitCommandToHwQueue) -> NtStatusRaw,
    >,
    /// `+0x398` (slot 115): `DxgkDdiSwitchToHwContextList`
    pub dxgk_ddi_switch_to_hw_context_list: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgSwitchToHwContextList) -> NtStatusRaw,
    >,
    /// `+0x3a0` (slot 116): `DxgkDdiResetHwEngine` (WDK `dispmprt.h`)
    pub dxgk_ddi_reset_hw_engine: Option<unsafe extern "system" fn(Pvoid, Pvoid) -> NtStatusRaw>,
    /// `+0x3a8` (slot 117): `DxgkDdiCreatePeriodicFrameNotification`
    pub dxgk_ddi_create_periodic_frame_notification: Option<
        unsafe extern "system" fn(
            Pvoid,
            *const DxgkArgCreatePeriodicFrameNotification,
        ) -> NtStatusRaw,
    >,
    /// `+0x3b0` (slot 118): `DxgkDdiDestroyPeriodicFrameNotification`
    pub dxgk_ddi_destroy_periodic_frame_notification: Option<
        unsafe extern "system" fn(
            Pvoid,
            *const DxgkArgDestroyPeriodicFrameNotification,
        ) -> NtStatusRaw,
    >,
    /// `+0x3b8` (slot 119): `DxgkDdiSetTimingsFromVidPn` (mandatory in WDDM 2.2+)
    pub dxgk_ddi_set_timings_from_vid_pn:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgSetTimingsFromVidPn) -> NtStatusRaw>,
    /// `+0x3c0` (slot 120): `DxgkDdiSetTargetGamma`
    pub dxgk_ddi_set_target_gamma:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgSetTargetGamma) -> NtStatusRaw>,
    /// `+0x3c8` (slot 121): `DxgkDdiSetTargetContentType`
    pub dxgk_ddi_set_target_content_type:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgSetTargetContentType) -> NtStatusRaw>,
    /// `+0x3d0` (slot 122): `DxgkDdiSetTargetAnalogCopyProtection`
    pub dxgk_ddi_set_target_analog_copy_protection: Option<
        unsafe extern "system" fn(
            Pvoid,
            *const DxgkArgSetTargetAnalogCopyProtection,
        ) -> NtStatusRaw,
    >,
    /// `+0x3d8` (slot 123): `DxgkDdiSetTargetAdjustedColorimetry`
    pub dxgk_ddi_set_target_adjusted_colorimetry:
        Option<unsafe extern "system" fn(Pvoid, u32, u32) -> NtStatusRaw>,
    /// `+0x3e0` (slot 124): `DxgkDdiDisplayDetectControl`
    pub dxgk_ddi_display_detect_control:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgDisplayDetectControl) -> NtStatusRaw>,
    /// `+0x3e8` (slot 125): `DxgkDdiQueryConnectionChange`
    pub dxgk_ddi_query_connection_change:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgQueryConnectionChange) -> NtStatusRaw>,
    /// `+0x3f0` (slot 126): `DxgkDdiExchangePreStartInfo`
    pub dxgk_ddi_exchange_pre_start_info:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkPreStartInfo) -> NtStatusRaw>,
    /// `+0x3f8..+0x478`: Remaining WDDM 2.2??????????????????2.4 slots (17 slots)
    pub _reserved_3f8_480: [Pvoid; 17],
    /// `+0x480` (slot 144): `DxgkDdiSignalMonitoredFence` (WDK `dispmprt.h`, non-paged)
    pub dxgk_ddi_signal_monitored_fence:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgSignalMonitoredFence) -> NtStatusRaw>,
    /// `+0x488` (slot 145): `DxgkDdiPresentToHwQueue` (WDK `dispmprt.h`)
    pub dxgk_ddi_present_to_hw_queue:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgPresent) -> NtStatusRaw>,
    /// `+0x490..+0x4c0`: WDDM 2.5??????????????????2.6 slots (7 slots)
    pub _reserved_490_4c8: [Pvoid; 7],
    /// `+0x4c8` (slot 153): `DxgkDdiControlInterrupt3`
    pub dxgk_ddi_control_interrupt3:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgControlInterrupt3) -> NtStatusRaw>,
    /// `+0x4d0..+0x608`: Remaining WDDM 2.9??????????????????3.3 DDI slots (39 slots)
    pub _reserved_4d0_608: [Pvoid; 39],
}

// Compile-time layout proofs verified 1:1 against WDK 10.0.28000.0 `km\dispmprt.h`.
const _: () = {
    assert!(size_of::<DriverInitializationData>() == DRIVER_INITIALIZATION_DATA_SIZE_WDDM3_3);
    assert!(offset_of!(DriverInitializationData, version) == 0x000);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_add_device) == 0x008);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_start_device) == 0x010);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_stop_device) == 0x018);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_remove_device) == 0x020);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_dispatch_io_request) == 0x028);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_interrupt_routine) == 0x030);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_dpc_routine) == 0x038);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_query_child_relations) == 0x040);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_query_child_status) == 0x048);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_query_device_descriptor) == 0x050);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_power_state) == 0x058);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_reset_device) == 0x068);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_unload) == 0x070);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_query_adapter_info) == 0x088);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_create_device) == 0x090);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_create_allocation) == 0x098);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_destroy_allocation) == 0x0a0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_describe_allocation) == 0x0a8);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_get_standard_allocation_driver_data
        ) == 0x0b0
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_acquire_swizzling_range) == 0x0b8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_release_swizzling_range) == 0x0c0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_patch) == 0x0c8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_submit_command) == 0x0d0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_preempt_command) == 0x0d8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_build_paging_buffer) == 0x0e0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_palette) == 0x0e8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_pointer_position) == 0x0f0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_pointer_shape) == 0x0f8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_reset_from_timeout) == 0x100);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_restart_from_timeout) == 0x108);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_escape) == 0x110);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_collect_dbg_info) == 0x118);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_query_current_fence) == 0x120);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_is_supported_vid_pn) == 0x128);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_recommend_functional_vid_pn
        ) == 0x130
    );
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_enum_vid_pn_cofunc_modality
        ) == 0x138
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_vid_pn_source_address) == 0x140);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_set_vid_pn_source_visibility
        ) == 0x148
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_commit_vid_pn) == 0x150);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_update_active_vid_pn_present_path
        ) == 0x158
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_recommend_monitor_modes) == 0x160);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_recommend_vid_pn_topology) == 0x168);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_get_scan_line) == 0x170);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_stop_capture) == 0x178);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_control_interrupt) == 0x180);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_create_overlay) == 0x188);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_destroy_device) == 0x190);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_open_allocation) == 0x198);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_close_allocation) == 0x1a0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_render) == 0x1a8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_present) == 0x1b0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_update_overlay) == 0x1b8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_flip_overlay) == 0x1c0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_destroy_overlay) == 0x1c8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_create_context) == 0x1d0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_destroy_context) == 0x1d8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_render_km) == 0x210);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_query_vid_pn_hw_capability
        ) == 0x230
    );
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_set_power_component_f_state
        ) == 0x238
    );
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_stop_device_and_release_post_display_ownership
        ) == 0x258
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_system_display_enable) == 0x260);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_system_display_write) == 0x268);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_cancel_command) == 0x270);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_get_child_container_id) == 0x278);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_power_runtime_control_request
        ) == 0x280
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_vid_pn_mpo) == 0x288);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_notify_surprise_removal) == 0x290);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_get_node_metadata) == 0x298);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_power_p_state) == 0x2a0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_control_interrupt2) == 0x2a8);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_check_multi_plane_overlay_support
        ) == 0x2b0
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_calibrate_gpu_clock) == 0x2b8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_format_history_buffer) == 0x2c0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_render_gdi) == 0x2c8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_submit_command_virtual) == 0x2d0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_root_page_table) == 0x2d8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_get_root_page_table_size) == 0x2e0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_map_cpu_host_aperture) == 0x2e8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_unmap_cpu_host_aperture) == 0x2f0);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_check_multi_plane_overlay_support2
        ) == 0x2f8
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_create_process) == 0x300);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_destroy_process) == 0x308);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_vid_pn_mpo2) == 0x310);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_reserved1) == 0x318);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_reserved2) == 0x320);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_power_runtime_set_device_handle
        ) == 0x328
    );
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_set_video_protected_region
        ) == 0x338
    );
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_check_multi_plane_overlay_support3
        ) == 0x340
    );
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_set_vid_pn_source_address_mpo3
        ) == 0x348
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_post_mpo_present) == 0x350);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_validate_update_alloc_property
        ) == 0x358
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_control_mode_behavior) == 0x360);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_update_monitor_link_info) == 0x368);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_create_hw_context) == 0x370);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_destroy_hw_context) == 0x378);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_create_hw_queue) == 0x380);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_destroy_hw_queue) == 0x388);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_submit_command_to_hw_queue
        ) == 0x390
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_reset_hw_engine) == 0x3a0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_switch_to_hw_context_list) == 0x398);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_create_periodic_frame_notification
        ) == 0x3a8
    );
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_destroy_periodic_frame_notification
        ) == 0x3b0
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_timings_from_vid_pn) == 0x3b8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_target_gamma) == 0x3c0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_target_content_type) == 0x3c8);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_set_target_analog_copy_protection
        ) == 0x3d0
    );
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_set_target_adjusted_colorimetry
        ) == 0x3d8
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_display_detect_control) == 0x3e0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_query_connection_change) == 0x3e8);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_exchange_pre_start_info) == 0x3f0);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_signal_monitored_fence) == 0x480);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_present_to_hw_queue) == 0x488);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_control_interrupt3) == 0x4c8);

    assert!(offset_of!(DxgkInterface, device_handle) == 0x08);
    assert!(offset_of!(DxgkInterface, dxgk_cb_get_device_information) == 0x18);
    assert!(offset_of!(DxgkInterface, dxgk_cb_queue_dpc) == 0x30);
    assert!(offset_of!(DxgkInterface, dxgk_cb_notify_interrupt) == 0x80);
    assert!(offset_of!(DxgkInterface, dxgk_cb_notify_dpc) == 0x88);
    assert!(offset_of!(DxgkDeviceInfo, translated_resource_list) == 0x20);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, dma_buffer_virtual_address) == 0x08);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, dma_buffer_size) == 0x10);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, dma_buffer_private_data) == 0x20);

    assert!(offset_of!(DxgkArgEscape, h_device) == 0x00);
    assert!(offset_of!(DxgkArgEscape, flags) == 0x08);
    assert!(offset_of!(DxgkArgEscape, private_driver_data) == 0x10);
    assert!(offset_of!(DxgkArgEscape, private_driver_data_size) == 0x18);
    assert!(offset_of!(DxgkArgEscape, h_context) == 0x20);

    assert!(offset_of!(DxgkArgQueryAdapterInfo, r#type) == 0x00);
    assert!(offset_of!(DxgkArgQueryAdapterInfo, input_data) == 0x08);
    assert!(offset_of!(DxgkArgQueryAdapterInfo, input_data_size) == 0x10);
    assert!(offset_of!(DxgkArgQueryAdapterInfo, output_data) == 0x18);
    assert!(offset_of!(DxgkArgQueryAdapterInfo, output_data_size) == 0x20);

    assert!(offset_of!(DxgkArgSubmitCommandVirtual, h_context) == 0x00);
    assert!(offset_of!(DxgkArgSubmitCommandVirtual, submission_fence_id) == 0x28);
    assert!(offset_of!(DxgkArgSubmitCommandVirtual, engine_ordinal) == 0x38);
    assert!(offset_of!(DxgkArgSubmitCommandVirtual, node_ordinal) == 0x3c);
};

impl DriverInitializationData {
    /// Initializes a zeroed NonPagedPool `DriverInitializationData` in-place (zero stack footprint).
    pub unsafe fn init_in_place(dst: *mut Self) {
        unsafe {
            core::ptr::write_bytes(dst, 0, 1);
            let table = &mut *dst;
            table.version = nv_win_abi::wddm::DXGKDDI_INTERFACE_VERSION_WDDM2_6;
            table.dxgk_ddi_add_device = Some(dxgk_ddi_add_device);
            table.dxgk_ddi_start_device = Some(dxgk_ddi_start_device);
            table.dxgk_ddi_stop_device = Some(dxgk_ddi_stop_device);
            table.dxgk_ddi_remove_device = Some(dxgk_ddi_remove_device);
            table.dxgk_ddi_dispatch_io_request = Some(dxgk_ddi_dispatch_io_request);
            table.dxgk_ddi_interrupt_routine = Some(dxgk_ddi_interrupt_routine);
            table.dxgk_ddi_dpc_routine = Some(dxgk_ddi_dpc_routine);
            table.dxgk_ddi_query_child_relations = Some(dxgk_ddi_query_child_relations);
            table.dxgk_ddi_query_child_status = Some(dxgk_ddi_query_child_status);
            table.dxgk_ddi_query_device_descriptor = Some(dxgk_ddi_query_device_descriptor);
            table.dxgk_ddi_set_power_state = Some(dxgk_ddi_set_power_state);
            table.dxgk_ddi_reset_device = Some(dxgk_ddi_reset_device);
            table.dxgk_ddi_unload = Some(dxgk_ddi_unload);
            table.dxgk_ddi_query_adapter_info = Some(dxgk_ddi_query_adapter_info);
            table.dxgk_ddi_create_device = Some(dxgk_ddi_create_device);
            table.dxgk_ddi_create_allocation = Some(dxgk_ddi_create_allocation);
            table.dxgk_ddi_destroy_allocation = Some(dxgk_ddi_destroy_allocation);
            table.dxgk_ddi_describe_allocation = Some(dxgk_ddi_describe_allocation);
            table.dxgk_ddi_get_standard_allocation_driver_data =
                Some(dxgk_ddi_get_standard_allocation_driver_data);
            table.dxgk_ddi_acquire_swizzling_range = Some(dxgk_ddi_acquire_swizzling_range);
            table.dxgk_ddi_release_swizzling_range = Some(dxgk_ddi_release_swizzling_range);
            table.dxgk_ddi_patch = Some(dxgk_ddi_patch);
            table.dxgk_ddi_submit_command = Some(dxgk_ddi_submit_command);
            table.dxgk_ddi_preempt_command = Some(dxgk_ddi_preempt_command);
            table.dxgk_ddi_build_paging_buffer = Some(dxgk_ddi_build_paging_buffer);
            table.dxgk_ddi_set_palette = Some(dxgk_ddi_set_palette);
            table.dxgk_ddi_set_pointer_position = Some(dxgk_ddi_set_pointer_position);
            table.dxgk_ddi_set_pointer_shape = Some(dxgk_ddi_set_pointer_shape);
            table.dxgk_ddi_reset_from_timeout = Some(dxgk_ddi_reset_from_timeout);
            table.dxgk_ddi_restart_from_timeout = Some(dxgk_ddi_restart_from_timeout);
            table.dxgk_ddi_escape = Some(dxgk_ddi_escape);
            table.dxgk_ddi_collect_dbg_info = Some(dxgk_ddi_collect_dbg_info);
            table.dxgk_ddi_query_current_fence = Some(dxgk_ddi_query_current_fence);
            table.dxgk_ddi_is_supported_vid_pn = Some(dxgk_ddi_is_supported_vid_pn);
            table.dxgk_ddi_recommend_functional_vid_pn = Some(dxgk_ddi_recommend_functional_vid_pn);
            table.dxgk_ddi_enum_vid_pn_cofunc_modality = Some(dxgk_ddi_enum_vid_pn_cofunc_modality);
            table.dxgk_ddi_set_vid_pn_source_address = Some(dxgk_ddi_set_vid_pn_source_address);
            table.dxgk_ddi_set_vid_pn_source_visibility =
                Some(dxgk_ddi_set_vid_pn_source_visibility);
            table.dxgk_ddi_commit_vid_pn = Some(dxgk_ddi_commit_vid_pn);
            table.dxgk_ddi_update_active_vid_pn_present_path =
                Some(dxgk_ddi_update_active_vid_pn_present_path);
            table.dxgk_ddi_recommend_monitor_modes = Some(dxgk_ddi_recommend_monitor_modes);
            table.dxgk_ddi_recommend_vid_pn_topology = Some(dxgk_ddi_recommend_vid_pn_topology);
            table.dxgk_ddi_get_scan_line = Some(dxgk_ddi_get_scan_line);
            table.dxgk_ddi_stop_capture = Some(dxgk_ddi_stop_capture);
            table.dxgk_ddi_control_interrupt = Some(dxgk_ddi_control_interrupt);
            table.dxgk_ddi_create_overlay = Some(dxgk_ddi_create_overlay);
            table.dxgk_ddi_destroy_device = Some(dxgk_ddi_destroy_device);
            table.dxgk_ddi_open_allocation = Some(dxgk_ddi_open_allocation);
            table.dxgk_ddi_close_allocation = Some(dxgk_ddi_close_allocation);
            table.dxgk_ddi_render = Some(dxgk_ddi_render);
            table.dxgk_ddi_present = Some(dxgk_ddi_present);
            table.dxgk_ddi_create_context = Some(dxgk_ddi_create_context);
            table.dxgk_ddi_destroy_context = Some(dxgk_ddi_destroy_context);
            table.dxgk_ddi_render_km = Some(dxgk_ddi_render_km);
            table.dxgk_ddi_query_vid_pn_hw_capability = Some(dxgk_ddi_query_vid_pn_hw_capability);
            table.dxgk_ddi_query_dependent_engine_group =
                Some(dxgk_ddi_query_dependent_engine_group);
            table.dxgk_ddi_query_engine_status = Some(dxgk_ddi_query_engine_status);
            table.dxgk_ddi_reset_engine = Some(dxgk_ddi_reset_engine);
            table.dxgk_ddi_stop_device_and_release_post_display_ownership =
                Some(dxgk_ddi_stop_device_and_release_post_display_ownership);
            table.dxgk_ddi_system_display_enable = Some(dxgk_ddi_system_display_enable);
            table.dxgk_ddi_system_display_write = Some(dxgk_ddi_system_display_write);
            table.dxgk_ddi_update_overlay = Some(dxgk_ddi_update_overlay);
            table.dxgk_ddi_flip_overlay = Some(dxgk_ddi_flip_overlay);
            table.dxgk_ddi_destroy_overlay = Some(dxgk_ddi_destroy_overlay);
            table.dxgk_ddi_cancel_command = Some(dxgk_ddi_cancel_command);
            table.dxgk_ddi_get_child_container_id = Some(dxgk_ddi_get_child_container_id);
            table.dxgk_ddi_power_runtime_control_request =
                Some(dxgk_ddi_power_runtime_control_request);
            table.dxgk_ddi_notify_surprise_removal = Some(dxgk_ddi_notify_surprise_removal);
            table.dxgk_ddi_get_node_metadata = Some(dxgk_ddi_get_node_metadata);
            table.dxgk_ddi_set_power_p_state = Some(dxgk_ddi_set_power_p_state);
            table.dxgk_ddi_set_power_component_f_state = Some(dxgk_ddi_set_power_component_f_state);
            table.dxgk_ddi_control_interrupt2 = Some(dxgk_ddi_control_interrupt2);
            table.dxgk_ddi_check_multi_plane_overlay_support =
                Some(dxgk_ddi_check_multi_plane_overlay_support);
            table.dxgk_ddi_calibrate_gpu_clock = Some(dxgk_ddi_calibrate_gpu_clock);
            table.dxgk_ddi_format_history_buffer = Some(dxgk_ddi_format_history_buffer);
            table.dxgk_ddi_render_gdi = Some(dxgk_ddi_render_gdi);
            table.dxgk_ddi_submit_command_virtual = Some(dxgk_ddi_submit_command_virtual);
            table.dxgk_ddi_set_root_page_table = Some(dxgk_ddi_set_root_page_table);
            table.dxgk_ddi_get_root_page_table_size = Some(dxgk_ddi_get_root_page_table_size);
            table.dxgk_ddi_map_cpu_host_aperture = Some(dxgk_ddi_map_cpu_host_aperture);
            table.dxgk_ddi_unmap_cpu_host_aperture = Some(dxgk_ddi_unmap_cpu_host_aperture);
            table.dxgk_ddi_check_multi_plane_overlay_support2 =
                Some(dxgk_ddi_check_multi_plane_overlay_support2);
            table.dxgk_ddi_create_process = Some(dxgk_ddi_create_process);
            table.dxgk_ddi_destroy_process = Some(dxgk_ddi_destroy_process);
            table.dxgk_ddi_power_runtime_set_device_handle =
                Some(dxgk_ddi_power_runtime_set_device_handle);
            table.dxgk_ddi_set_stable_power_state = Some(dxgk_ddi_set_stable_power_state);
            table.dxgk_ddi_set_video_protected_region = Some(dxgk_ddi_set_video_protected_region);
            table.dxgk_ddi_check_multi_plane_overlay_support3 =
                Some(dxgk_ddi_check_multi_plane_overlay_support3);
            table.dxgk_ddi_set_vid_pn_source_address_mpo3 =
                Some(dxgk_ddi_set_vid_pn_source_address_mpo3);
            table.dxgk_ddi_set_vid_pn_mpo = Some(dxgk_ddi_set_vid_pn_mpo);
            table.dxgk_ddi_set_vid_pn_mpo2 = Some(dxgk_ddi_set_vid_pn_mpo2);
            table.dxgk_ddi_post_mpo_present = Some(dxgk_ddi_post_mpo_present);
            table.dxgk_ddi_validate_update_alloc_property =
                Some(dxgk_ddi_validate_update_alloc_property);
            table.dxgk_ddi_control_mode_behavior = Some(dxgk_ddi_control_mode_behavior);
            table.dxgk_ddi_update_monitor_link_info = Some(dxgk_ddi_update_monitor_link_info);
            table.dxgk_ddi_create_hw_context = Some(dxgk_ddi_create_hw_context);
            table.dxgk_ddi_destroy_hw_context = Some(dxgk_ddi_destroy_hw_context);
            table.dxgk_ddi_create_hw_queue = Some(dxgk_ddi_create_hw_queue);
            table.dxgk_ddi_destroy_hw_queue = Some(dxgk_ddi_destroy_hw_queue);
            table.dxgk_ddi_submit_command_to_hw_queue = Some(dxgk_ddi_submit_command_to_hw_queue);
            table.dxgk_ddi_switch_to_hw_context_list = Some(dxgk_ddi_switch_to_hw_context_list);
            table.dxgk_ddi_reset_hw_engine = Some(dxgk_ddi_reset_hw_engine);
            table.dxgk_ddi_create_periodic_frame_notification =
                Some(dxgk_ddi_create_periodic_frame_notification);
            table.dxgk_ddi_destroy_periodic_frame_notification =
                Some(dxgk_ddi_destroy_periodic_frame_notification);
            table.dxgk_ddi_set_timings_from_vid_pn = Some(dxgk_ddi_set_timings_from_vid_pn);
            table.dxgk_ddi_set_target_gamma = Some(dxgk_ddi_set_target_gamma);
            table.dxgk_ddi_set_target_content_type = Some(dxgk_ddi_set_target_content_type);
            table.dxgk_ddi_set_target_analog_copy_protection =
                Some(dxgk_ddi_set_target_analog_copy_protection);
            table.dxgk_ddi_set_target_adjusted_colorimetry =
                Some(dxgk_ddi_set_target_adjusted_colorimetry);
            table.dxgk_ddi_display_detect_control = Some(dxgk_ddi_display_detect_control);
            table.dxgk_ddi_query_connection_change = Some(dxgk_ddi_query_connection_change);
            table.dxgk_ddi_exchange_pre_start_info = Some(dxgk_ddi_exchange_pre_start_info);
            table.dxgk_ddi_signal_monitored_fence = Some(dxgk_ddi_signal_monitored_fence);
            table.dxgk_ddi_present_to_hw_queue = Some(dxgk_ddi_present_to_hw_queue);
            table.dxgk_ddi_control_interrupt3 = Some(dxgk_ddi_control_interrupt3);
        }
    }
}

/// Sends an internal IOCTL to `\Device\DxgKrnl` requesting the 8-byte `pfnDxgkInitialize` pointer.
unsafe fn query_dxgkrnl_init_fn(
    dev_obj: *mut DeviceObject,
    ioctl_code: u32,
) -> Result<DxgkInitializeFn, NtStatus> {
    let mut pfn_raw: usize = 0;
    let mut event = KEvent::zeroed();
    let mut iosb = IoStatusBlock::default();
    unsafe { KeInitializeEvent(&mut event, 0, 0) };

    let irp = unsafe {
        IoBuildDeviceIoControlRequest(
            ioctl_code,
            dev_obj,
            core::ptr::null_mut(),
            0,
            (&mut pfn_raw as *mut usize).cast::<c_void>(),
            size_of::<usize>() as u32,
            1, // InternalDeviceIoControl
            &mut event,
            &mut iosb,
        )
    };
    if irp.is_null() {
        return Err(NtStatus::INSUFFICIENT_RESOURCES);
    }

    let call_st = unsafe { IofCallDriver(dev_obj, irp) };
    let final_st = if call_st == NtStatus::PENDING.raw() {
        unsafe {
            KeWaitForSingleObject(
                (&mut event as *mut KEvent).cast(),
                0,
                0,
                0,
                core::ptr::null(),
            );
        }
        NtStatus(iosb.status)
    } else {
        NtStatus(call_st)
    };

    if !final_st.is_success() {
        return Err(final_st);
    }
    if pfn_raw == 0 {
        return Err(NtStatus::UNSUCCESSFUL);
    }
    Ok(unsafe { core::mem::transmute::<usize, DxgkInitializeFn>(pfn_raw) })
}

/// Exact REA-verified `displib!DxgkInitialize` sequence (`0x1400e2b1c`).
pub unsafe fn dxgk_initialize(
    driver_object: *mut DriverObject,
    registry_path: *const UnicodeString,
    init_data: *mut DriverInitializationData,
) -> NtStatus {
    if driver_object.is_null() || registry_path.is_null() || init_data.is_null() {
        return NtStatus::INVALID_PARAMETER;
    }
    let version = unsafe { (*init_data).version };
    if !is_supported_dxgk_interface_version(version) {
        return NtStatus::REVISION_MISMATCH;
    }

    const DXGKRNL_NAME: [u16; 16] = [
        b'\\' as u16,
        b'D' as u16,
        b'e' as u16,
        b'v' as u16,
        b'i' as u16,
        b'c' as u16,
        b'e' as u16,
        b'\\' as u16,
        b'D' as u16,
        b'x' as u16,
        b'g' as u16,
        b'K' as u16,
        b'r' as u16,
        b'n' as u16,
        b'l' as u16,
        0,
    ];

    let mut dev_name = UnicodeString::empty();
    unsafe { RtlInitUnicodeString(&mut dev_name, DXGKRNL_NAME.as_ptr()) };

    let mut file_obj: *mut FileObject = core::ptr::null_mut();
    let mut dev_obj: *mut DeviceObject = core::ptr::null_mut();
    let st = unsafe {
        IoGetDeviceObjectPointer(
            &dev_name,
            0xC000_0000, // GENERIC_READ | GENERIC_WRITE
            &mut file_obj,
            &mut dev_obj,
        )
    };
    if st < 0 || dev_obj.is_null() {
        return NtStatus(st);
    }

    let pfn_res = match unsafe { query_dxgkrnl_init_fn(dev_obj, IOCTL_DXGK_INITIALIZE_V2) } {
        Err(NtStatus::INVALID_DEVICE_REQUEST) => unsafe {
            query_dxgkrnl_init_fn(dev_obj, IOCTL_DXGK_INITIALIZE_V1)
        },
        other => other,
    };

    unsafe { ObfDereferenceObject(file_obj.cast()) };

    match pfn_res {
        Ok(pfn) => NtStatus(unsafe { pfn(driver_object, registry_path, init_data) }),
        Err(err) => err,
    }
}

/// Allocates `DriverInitializationData` in NonPagedPool, populates it, runs `dxgk_initialize`,
/// hooks `\Device\NvAdminDevice`, and frees the init table.
pub unsafe fn initialize_miniport_driver(
    driver_object: *mut DriverObject,
    registry_path: *const UnicodeString,
) -> NtStatus {
    unsafe { klog::init() };
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<DriverInitializationData>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        return NtStatus::INSUFFICIENT_RESOURCES;
    }

    let init_data = raw.cast::<DriverInitializationData>();
    unsafe { DriverInitializationData::init_in_place(init_data) };
    let ddi_ver = unsafe { (*init_data).version };
    let status = unsafe { dxgk_initialize(driver_object, registry_path, init_data) };
    klog::record(
        b"DxgkInit",
        u64::from(ddi_ver),
        u64::from(status.raw() as u32),
        0,
        0,
    );
    unsafe {
        DbgPrintEx(
            DPFLTR_IHVVIDEO_ID,
            DPFLTR_ERROR_LEVEL,
            c"[nvdriver_wddm] DriverEntry DxgkInitialize(ver=0x%x) -> 0x%08x\n"
                .as_ptr()
                .cast(),
            DXGKDDI_INTERFACE_VERSION_WDDM2_0,
            status.raw() as u32,
        );
    }
    unsafe { ExFreePoolWithTag(raw, NVWIN_POOL_TAG) };
    if status.is_success() {
        let hook_st = unsafe { hook_major_functions(driver_object) };
        klog::record(b"HookMJ", u64::from(hook_st.raw() as u32), 0, 0, 0);
    }
    status
}

unsafe extern "system" fn dxgk_ddi_add_device(
    physical_device_object: *mut DeviceObject,
    miniport_device_context: *mut Pvoid,
) -> NtStatusRaw {
    if physical_device_object.is_null() || miniport_device_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }

    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<WddmAdapterContext>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    }

    let ctx = raw.cast::<WddmAdapterContext>();
    unsafe {
        core::ptr::write_bytes(ctx, 0, 1);
        let c = &mut *ctx;
        c.physical_device_object = physical_device_object;
        c.dxgk_interface = DxgkInterface::empty();
        c.state_lock = SpinLock::uninit();
        c.state_lock.init();
        c.bar0_map = MappedBar0::unmapped();
        c.bar1_pa = 0;
        c.bar1_size = 0;
        c.d3d_q = [PendingD3dSub::zeroed(); 64];
        c.d3d_q_head = AtomicU32::new(0);
        c.d3d_q_tail = AtomicU32::new(0);
        c.gsp_session = GspRuntimeSession::alloc_uninit();
        c.hw_exec = HwExecManager::alloc_uninit();
        c.adapter = GpuAdapter::new_added();
        c.rm_server.init_zeroed();
        c.wddm_state.init_zeroed();
        c.display.init_zeroed();
        *miniport_device_context = raw;
    }
    LIVE_ADAPTER_COUNT.fetch_add(1, Ordering::AcqRel);
    let admin_st = unsafe { ensure_admin_device_created() };
    klog::record(b"AddDevice", u64::from(admin_st.raw() as u32), 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_start_device(
    miniport_device_context: Pvoid,
    dxgk_start_info: *const DxgkStartInfo,
    dxgk_interface: *const DxgkInterface,
    number_of_video_present_sources: *mut u32,
    number_of_children: *mut u32,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || dxgk_interface.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }

    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    ctx.dxgk_interface = unsafe { *dxgk_interface };
    if !dxgk_start_info.is_null() {
        let si = unsafe { &*dxgk_start_info };
        ctx.adapter_luid =
            (u64::from(si.adapter_luid_high as u32) << 32) | u64::from(si.adapter_luid_low);
    }
    for f in &LAST_NOTIFIED_NODE_FENCE {
        f.store(0, Ordering::Release);
    }
    for f in &LAST_SUBMITTED_NODE_FENCE {
        f.store(0, Ordering::Release);
    }
    for f in &ctx.last_completed_fence {
        f.store(0, Ordering::Release);
    }
    ctx.d3d_q_head.store(0, Ordering::Release);
    ctx.d3d_q_tail.store(0, Ordering::Release);
    ctx.gsp_lock.store(0, Ordering::Release);
    ctx.rm_server.init_zeroed();

    // Query translated PCI BAR resources via `DXGKRNL_INTERFACE::DxgkCbGetDeviceInformation` (`+0x18`).
    let mut dev_info = DxgkDeviceInfo {
        miniport_device_context: core::ptr::null_mut(),
        physical_device_object: core::ptr::null_mut(),
        device_registry_path: UnicodeString::empty(),
        translated_resource_list: core::ptr::null(),
        system_memory_size: 0,
        highest_physical_address: 0,
        agp_aperture_base: 0,
        agp_aperture_size: 0,
        docking_state: 0,
        _pad: 0,
    };
    if let Some(get_info) = ctx.dxgk_interface.dxgk_cb_get_device_information {
        let st = unsafe { get_info(ctx.dxgk_interface.device_handle, &mut dev_info) };
        klog::record(
            b"GetDevInf",
            u64::from(st as u32),
            dev_info.translated_resource_list as u64,
            0,
            0,
        );
        if st < 0 {
            return st;
        }
    }

    let (bar0, bar1, bar2) =
        unsafe { extract_all_bars_from_cm_resource_list(dev_info.translated_resource_list) };
    klog::record_u64x2(b"StartBAR0", bar0.physical_address, bar0.size);
    ctx.bar1_pa = bar1.physical_address;
    ctx.bar1_size = bar1.size;
    klog::record_u64x2(b"StartBAR1", bar1.physical_address, bar1.size);
    klog::record_u64x2(b"StartBAR2", bar2.physical_address, bar2.size);
    unsafe {
        DbgPrintEx(
            DPFLTR_IHVVIDEO_ID,
            DPFLTR_ERROR_LEVEL,
            c"[nvdriver_wddm] StartDevice BAR0=0x%llx(0x%llx) BAR1=0x%llx(0x%llx) BAR2=0x%llx(0x%llx)\n"
                .as_ptr()
                .cast(),
            bar0.physical_address,
            bar0.size,
            bar1.physical_address,
            bar1.size,
            bar2.physical_address,
            bar2.size,
        );
    }
    let Some(mapped) = (unsafe { MappedBar0::map(bar0) }) else {
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    };
    ctx.bar0_map = mapped;

    let identity = match ctx
        .adapter
        .start_with_bars_mmio(bar0, bar1, bar2, &ctx.bar0_map)
    {
        Ok(id) => id,
        Err(nv_err) => {
            klog::record(b"ProbeErr", u64::from(nv_err.0), 0, 0, 0);
            unsafe {
                DbgPrintEx(
                    DPFLTR_IHVVIDEO_ID,
                    DPFLTR_ERROR_LEVEL,
                    c"[nvdriver_wddm] StartDevice probe failed nv=0x%x\n"
                        .as_ptr()
                        .cast(),
                    nv_err.0,
                );
                ctx.bar0_map.unmap();
            }
            return NtStatus::from_nv_status(nv_err).raw();
        }
    };

    klog::record(
        b"ProbeOK",
        u64::from(identity.boot0),
        u64::from(identity.boot42),
        u64::from(identity.boot_id.chip_id),
        u64::from(identity.arch_family as u32),
    );

    unsafe {
        DbgPrintEx(
            DPFLTR_IHVVIDEO_ID,
            DPFLTR_ERROR_LEVEL,
            c"[nvdriver_wddm] StartDevice probed boot0=0x%08x boot42=0x%08x chip_id=0x%x arch=%u\n"
                .as_ptr()
                .cast(),
            identity.boot0,
            identity.boot42,
            identity.boot_id.chip_id,
            identity.arch_family as u32,
        );
    }

    // Attempt live DriverStore GSP-RM boot (coherent DMA + FSP CoT + WPR2 + LibOS3 + R620 MCTP).
    // Pre-GSP GPUs or unstaged environments cleanly fall back to local RmServer mode.
    if !ctx.gsp_session.is_null() {
        let mut sbr_restart_pending = false;
        if identity.arch_family == nv_win_core::gpu::chip_arch::ArchFamily::Blackwell2 {
            // Wait up to 6 seconds for FSP GFW/ROM boot to finish (`THERM_FSP_BOOT_COMPLETE == 0xff`).
            // Right after a PCIe Secondary Bus Reset, FSP temporarily holds `WPR2_LO=0, WPR2_HI=0x0e00`
            // until FSP boot completes and clears WPR2 to `0x7ffffe00..0x0`.
            let mut waited_ms: u32 = 0;
            let mut fsp_done = ctx
                .bar0_map
                .read32(nv_win_core::gpu::fsp::THERM_FSP_BOOT_COMPLETE);
            let wait_50ms: i64 = -500_000;
            while (fsp_done & 0xff) != nv_win_core::gpu::fsp::FSP_BOOT_SUCCESS && waited_ms < 6_000
            {
                unsafe { crate::nt::KeDelayExecutionThread(0, 0, &wait_50ms) };
                waited_ms += 50;
                fsp_done = ctx
                    .bar0_map
                    .read32(nv_win_core::gpu::fsp::THERM_FSP_BOOT_COMPLETE);
            }
            let wpr_lo = ctx
                .bar0_map
                .read32(nv_win_core::gpu::gsp_boot::NV_PFB_PRI_MMU_WPR2_ADDR_LO);
            let wpr_hi = ctx
                .bar0_map
                .read32(nv_win_core::gpu::gsp_boot::NV_PFB_PRI_MMU_WPR2_ADDR_HI);
            klog::record(
                b"FspWait",
                u64::from(waited_ms),
                u64::from(fsp_done),
                u64::from(wpr_lo),
                u64::from(wpr_hi),
            );

            // If FSP boot is complete AND WPR2 is still latched from a prior abnormal GSP shutdown,
            // invoke Windows `pci.sys`'s sanctioned `GUID_DEVICE_RESET_INTERFACE_STANDARD` V2 reset
            // to clear WPR2 cleanly without rebooting the VM.
            if (fsp_done & 0xff) == nv_win_core::gpu::fsp::FSP_BOOT_SUCCESS
                && nv_win_core::gpu::gsp_boot::is_wpr2_up(&ctx.bar0_map)
            {
                klog::record(b"FlrTrig", u64::from(wpr_lo), u64::from(wpr_hi), 0, 0);
                unsafe { ctx.bar0_map.unmap() };
                let flr_st = unsafe { try_function_level_reset(ctx.physical_device_object) };
                if flr_st == crate::nt::STATUS_PENDING {
                    // Async `SecondaryBusReset` causes Windows PnP to immediately Stop/Remove/Start
                    // this device stack onto the freshly reset GPU; skip GSP boot on the dying instance.
                    klog::record(b"FlrPend", u64::from(flr_st as u32), 0, 0, 0);
                    sbr_restart_pending = true;
                } else {
                    let wait_250ms: i64 = -2_500_000;
                    unsafe { crate::nt::KeDelayExecutionThread(0, 0, &wait_250ms) };
                    if let Some(remapped) = unsafe { MappedBar0::map(bar0) } {
                        ctx.bar0_map = remapped;
                        let mut post_ms: u32 = 0;
                        let mut post_fsp = ctx
                            .bar0_map
                            .read32(nv_win_core::gpu::fsp::THERM_FSP_BOOT_COMPLETE);
                        while (post_fsp & 0xff) != nv_win_core::gpu::fsp::FSP_BOOT_SUCCESS
                            && post_ms < 6_000
                        {
                            unsafe { crate::nt::KeDelayExecutionThread(0, 0, &wait_50ms) };
                            post_ms += 50;
                            post_fsp = ctx
                                .bar0_map
                                .read32(nv_win_core::gpu::fsp::THERM_FSP_BOOT_COMPLETE);
                        }
                        klog::record(
                            b"FlrPost",
                            u64::from(flr_st as u32),
                            u64::from(post_fsp),
                            u64::from(
                                ctx.bar0_map.read32(
                                    nv_win_core::gpu::gsp_boot::NV_PFB_PRI_MMU_WPR2_ADDR_LO,
                                ),
                            ),
                            u64::from(
                                ctx.bar0_map.read32(
                                    nv_win_core::gpu::gsp_boot::NV_PFB_PRI_MMU_WPR2_ADDR_HI,
                                ),
                            ),
                        );
                    }
                }
            }
        }
        if !sbr_restart_pending {
            let pci_bus = if !dev_info.translated_resource_list.is_null() {
                let rl = unsafe { &*dev_info.translated_resource_list };
                if rl.count > 0 {
                    rl.list[0].bus_number
                } else {
                    0
                }
            } else {
                0
            };
            if pci_bus != 0 {
                ctx.rm_server.set_gpu_id(pci_bus << 8);
            }
            let gsp = unsafe { &mut *ctx.gsp_session };
            let mut gsp_res = unsafe {
                gsp.try_start_live(&mut ctx.bar0_map, identity, bar0, bar1, bar2, pci_bus)
            };
            // If GSP boot failed (e.g. prior FECS/GR fault left GPU dirty even with WPR2 clear),
            // trigger sanctioned PCIe FLR/SBR via pci.sys and retry GSP boot once.
            if !gsp.ready && gsp_res.is_err() {
                klog::record(b"GspFlr", 1, 0, 0, 0);
                unsafe { ctx.bar0_map.unmap() };
                let flr_st = unsafe { try_function_level_reset(ctx.physical_device_object) };
                if flr_st == crate::nt::STATUS_PENDING {
                    klog::record(b"FlrPend", u64::from(flr_st as u32), 1, 0, 0);
                } else {
                    let wait_250ms: i64 = -2_500_000;
                    let wait_50ms: i64 = -500_000;
                    unsafe { crate::nt::KeDelayExecutionThread(0, 0, &wait_250ms) };
                    if let Some(remapped) = unsafe { MappedBar0::map(bar0) } {
                        ctx.bar0_map = remapped;
                        let mut post_ms: u32 = 0;
                        while (ctx
                            .bar0_map
                            .read32(nv_win_core::gpu::fsp::THERM_FSP_BOOT_COMPLETE)
                            & 0xff)
                            != nv_win_core::gpu::fsp::FSP_BOOT_SUCCESS
                            && post_ms < 6_000
                        {
                            unsafe { crate::nt::KeDelayExecutionThread(0, 0, &wait_50ms) };
                            post_ms += 50;
                        }
                        gsp_res = unsafe {
                            gsp.try_start_live(
                                &mut ctx.bar0_map,
                                identity,
                                bar0,
                                bar1,
                                bar2,
                                pci_bus,
                            )
                        };
                    }
                }
            }
            if gsp.ready && gsp.static_info.fb_length != 0 {
                ctx.rm_server.set_vram_total(gsp.static_info.fb_length);
            }
            // Ensure GB202 BAR1 is in PHYSICAL VID_MEM mode (base 0) so CPU BAR1 writes
            // (D3DKMTLock2 on Segment 1) land 1:1 at the exact VRAM offset mapped by GPU PTEs.
            let b1_lo_before = ctx.bar0_map.read32(0x00b8_0f60);
            if gsp.ready && b1_lo_before != u32::MAX && (b1_lo_before & 0x200) != 0 {
                ctx.bar0_map.write32(0x00b8_0f60, 0);
                ctx.bar0_map.write32(0x00b8_0f64, 0);
                let mut spins = 0u32;
                while (ctx.bar0_map.read32(0x00b8_0f60) & 0x3) != 0 && spins < 10_000 {
                    core::hint::spin_loop();
                    spins += 1;
                }
            }
            let b1_lo_after = ctx.bar0_map.read32(0x00b8_0f60);
            let (mut b1_orig, mut b1_rd) = (0u32, 0u32);
            if gsp.ready && bar1.physical_address != 0 {
                let p = unsafe {
                    crate::nt::MmMapIoSpaceEx(
                        bar1.physical_address + 0x0010_0000,
                        0x1000,
                        crate::nt::PAGE_READWRITE | crate::nt::PAGE_NOCACHE,
                    )
                };
                if !p.is_null() {
                    let u = p.cast::<u32>();
                    b1_orig = unsafe { core::ptr::read_volatile(u) };
                    unsafe { core::ptr::write_volatile(u, 0x1234_5678) };
                    b1_rd = unsafe { core::ptr::read_volatile(u) };
                    unsafe { core::ptr::write_volatile(u, b1_orig) };
                    unsafe { crate::nt::MmUnmapIoSpace(p, 0x1000) };
                }
            }
            klog::record(
                b"Bar1Cfg",
                u64::from(b1_lo_before),
                u64::from(b1_lo_after),
                u64::from(b1_orig),
                u64::from(b1_rd),
            );
            klog::record(
                b"GspDone",
                u64::from(gsp.ready),
                u64::from(gsp_res.err().map_or(0u32, |e| e.0)),
                u64::from(pci_bus),
                u64::from(b1_lo_after),
            );
            unsafe {
                DbgPrintEx(
                    DPFLTR_IHVVIDEO_ID,
                    DPFLTR_ERROR_LEVEL,
                    c"[nvdriver_wddm] StartDevice GSP ready=%u res=0x%x\n"
                        .as_ptr()
                        .cast(),
                    u32::from(gsp.ready),
                    gsp_res.err().map_or(0u32, |e| e.0),
                );
            }
            // Best-effort display EDID probe: allocate NV04_DISPLAY_COMMON
            // (class 0x0073) under the GSP internal device and fetch block 0
            // via NV0073_CTRL_CMD_SPECIFIC_GET_EDID_V2. Never fails StartDevice.
            if gsp.ready
                && gsp.static_info.internal_client != 0
                && gsp.static_info.internal_device != 0
            {
                let disp_obj: u32 = 0x57ed_0073;
                let alloc = gsp.forward_rm_alloc_live(
                    &mut ctx.bar0_map,
                    gsp.static_info.internal_client,
                    gsp.static_info.internal_device,
                    disp_obj,
                    nv_win_core::gpu::display::edid_rm::NV04_DISPLAY_COMMON_CLASS,
                    &mut [],
                );
                let alloc_ok = matches!(alloc, Ok(nv_win_abi::NvStatus::OK));
                klog::record(
                    b"DispAlloc",
                    u64::from(alloc_ok),
                    u64::from(disp_obj),
                    u64::from(gsp.static_info.internal_device),
                    0,
                );
                if alloc_ok {
                    let mut edid_ok = 0u64;
                    let mut edid_len = 0u64;
                    let params_bytes = nv_win_core::gpu::display::edid_rm::GET_EDID_PARAMS_BYTES;
                    let buf = unsafe {
                        ExAllocatePool2(POOL_FLAG_NON_PAGED, params_bytes, NVWIN_POOL_TAG)
                    };
                    if !buf.is_null() {
                        let wire = unsafe {
                            core::slice::from_raw_parts_mut(buf.cast::<u8>(), params_bytes)
                        };
                        if nv_win_core::gpu::display::edid_rm::encode_get_edid_request(
                            wire,
                            0,
                            nv_win_core::gpu::display::edid_rm::DISPLAY_ID_INVALID,
                        ) {
                            let ctrl = gsp.forward_rm_control_obj_live(
                                &mut ctx.bar0_map,
                                gsp.static_info.internal_client,
                                disp_obj,
                                nv_win_core::gpu::display::edid_rm::NV0073_CTRL_CMD_SPECIFIC_GET_EDID_V2,
                                wire,
                            );
                            if matches!(ctrl, Ok(nv_win_abi::NvStatus::OK)) {
                                if let Some(block) =
                                    nv_win_core::gpu::display::edid_rm::edid_block0_from_wire(wire)
                                {
                                    if ctx.display.set_edid_block0(*block).is_ok() {
                                        edid_ok = 1;
                                        edid_len = nv_win_core::gpu::display::edid_rm::get_edid_returned_len(
                                            wire,
                                        )
                                        .unwrap_or(0) as u64;
                                    }
                                }
                            }
                        }
                        unsafe { ExFreePoolWithTag(buf, NVWIN_POOL_TAG) };
                    }
                    klog::record(b"DispEdid", edid_ok, edid_len, 0, 0);
                }
            }
        }
    }

    set_active_adapter_ctx(ctx as *mut WddmAdapterContext);
    unsafe { start_hw_completion_poller(ctx) };

    if !number_of_video_present_sources.is_null() {
        unsafe { *number_of_video_present_sources = 1 };
    }
    if !number_of_children.is_null() {
        unsafe { *number_of_children = 1 };
    }
    unsafe { klog::flush_to_file() };
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_stop_device(miniport_device_context: Pvoid) -> NtStatusRaw {
    klog::record(b"StopDevice", 0, 0, 0, 0);
    if miniport_device_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx_ptr = miniport_device_context.cast::<WddmAdapterContext>();
    clear_active_adapter_ctx(ctx_ptr);
    let ctx = unsafe { &mut *ctx_ptr };
    unsafe { stop_hw_completion_poller(ctx) };
    // Leave LAST_NOTIFIED_NODE_FENCE intact until StartDevice resets it.
    for f in &ctx.last_completed_fence {
        f.store(0, Ordering::Release);
    }
    ctx.d3d_q_head.store(0, Ordering::Release);
    ctx.d3d_q_tail.store(0, Ordering::Release);
    if !ctx.hw_exec.is_null() {
        let gsp_opt = if ctx.gsp_session.is_null() {
            None
        } else {
            Some(unsafe { &mut *ctx.gsp_session })
        };
        unsafe { HwExecManager::teardown_and_free(ctx.hw_exec, gsp_opt, &mut ctx.bar0_map) };
        ctx.hw_exec = core::ptr::null_mut();
    }
    if !ctx.gsp_session.is_null() {
        unsafe { (*ctx.gsp_session).stop_live(&mut ctx.bar0_map) };
    }
    ctx.adapter.stop();
    unsafe { ctx.bar0_map.unmap() };
    unsafe { klog::flush_to_file() };
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_remove_device(miniport_device_context: Pvoid) -> NtStatusRaw {
    klog::record(b"RemoveDevice", 0, 0, 0, 0);
    unsafe { klog::flush_to_file() };
    if miniport_device_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx_ptr = miniport_device_context.cast::<WddmAdapterContext>();
    clear_active_adapter_ctx(ctx_ptr);
    let ctx = unsafe { &mut *ctx_ptr };
    unsafe { stop_hw_completion_poller(ctx) };
    if !ctx.hw_exec.is_null() {
        unsafe { HwExecManager::teardown_and_free(ctx.hw_exec, None, &mut ctx.bar0_map) };
        ctx.hw_exec = core::ptr::null_mut();
    }
    if !ctx.gsp_session.is_null() {
        unsafe { GspRuntimeSession::destroy(ctx.gsp_session) };
        ctx.gsp_session = core::ptr::null_mut();
    }
    ctx.adapter.remove();
    unsafe { ctx.bar0_map.unmap() };
    unsafe { ExFreePoolWithTag(miniport_device_context, NVWIN_POOL_TAG) };
    if LIVE_ADAPTER_COUNT.fetch_sub(1, Ordering::AcqRel) == 1 {
        unsafe { destroy_admin_device() };
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_dispatch_io_request(
    _miniport_device_context: Pvoid,
    _vid_pn_source_id: u32,
    _video_request_packet: Pvoid,
) -> NtStatusRaw {
    NtStatus::NOT_SUPPORTED.raw()
}

unsafe extern "system" fn dxgk_ddi_query_child_relations(
    miniport_device_context: Pvoid,
    child_relations: Pvoid,
    child_relations_size: u32,
) -> NtStatusRaw {
    // Exact x64 WDK `sizeof(DXGK_CHILD_DESCRIPTOR) == 0x1c` (28 B).
    // `StartDevice` reports `*number_of_children = 1`, so `dxgkrnl` allocates `2 * 0x1c = 0x38` B
    // (1 child descriptor + 1 zero-terminated `TypeUninitialized` sentinel).
    const CHILD_DESC_SIZE: usize = 0x1c;
    if miniport_device_context.is_null()
        || child_relations.is_null()
        || (child_relations_size as usize) < CHILD_DESC_SIZE * 2
    {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let buf = unsafe {
        core::slice::from_raw_parts_mut(child_relations.cast::<u8>(), child_relations_size as usize)
    };
    for b in buf.iter_mut() {
        *b = core::hint::black_box(0);
    }
    // Entry 0: TypeVideoOutput (1), DisplayPortExternal (10), MOA_NONE (1),
    // HpdAwarenessPolled (3), AcpiUid = 0, ChildUid = 0x100.
    buf[0x00..0x04].copy_from_slice(&1u32.to_le_bytes()); // ChildDeviceType = TypeVideoOutput
    buf[0x04..0x08].copy_from_slice(&10u32.to_le_bytes()); // InterfaceTechnology = DisplayPortExternal
    buf[0x08..0x0c].copy_from_slice(&1u32.to_le_bytes()); // MonitorOrientationAwareness = D3DKMDT_MOA_NONE
    buf[0x0c] = 0; // SupportsSdtvModes = FALSE
    buf[0x10..0x14].copy_from_slice(&3u32.to_le_bytes()); // HpdAwareness = HpdAwarenessPolled
    buf[0x14..0x18].copy_from_slice(&0u32.to_le_bytes()); // AcpiUid = 0
    buf[0x18..0x1c].copy_from_slice(&0x100u32.to_le_bytes()); // ChildUid = 0x100
    klog::record(b"ChildRel", u64::from(child_relations_size), 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_query_child_status(
    miniport_device_context: Pvoid,
    child_status: *mut DxgkChildStatus,
    _non_destructive_only: u8,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || child_status.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &*miniport_device_context.cast::<WddmAdapterContext>() };
    let uid = unsafe { (*child_status).child_uid };
    let connected = ctx
        .display
        .heads
        .iter()
        .any(|h| h.target_uid == uid && h.connected);
    unsafe { (*child_status).value = u8::from(connected) };
    klog::record(b"ChildStat", u64::from(uid), u64::from(connected), 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_query_device_descriptor(
    miniport_device_context: Pvoid,
    _child_uid: u32,
    descriptor: *mut DxgkDeviceDescriptor,
) -> NtStatusRaw {
    klog::record(b"QDevDesc", u64::from(_child_uid), 0, 0, 0);
    if miniport_device_context.is_null() || descriptor.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &*miniport_device_context.cast::<WddmAdapterContext>() };
    let desc = unsafe { &*descriptor };
    if desc.descriptor_buffer.is_null() || desc.descriptor_length == 0 {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let out = unsafe {
        core::slice::from_raw_parts_mut(
            desc.descriptor_buffer.cast::<u8>(),
            desc.descriptor_length as usize,
        )
    };
    match ctx.display.read_edid(desc.descriptor_offset as usize, out) {
        Ok(_) => NtStatus::SUCCESS.raw(),
        Err(e) => NtStatus::from_nv_status(e).raw(),
    }
}

unsafe extern "system" fn dxgk_ddi_recommend_functional_vid_pn(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgRecommendFunctionalVidPn,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &*args };
    // Wave 17 Part H: log why the OS wants a functional VidPN. The caller
    // hands us an empty VidPN handle (h_recommended_functional_vid_pn) that a
    // full implementation would populate with a source-target path and pinned
    // modes. Until the topology interface is typed, the best-effort answer is
    // SUCCESS and the OS falls back to its own functional VidPN construction,
    // never breaking setup.
    klog::record(b"RecVidPn", u64::from(arg.request_reason), 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_is_supported_vid_pn(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgIsSupportedVidPn,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &*miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    // Wave 17 Part G: answer honestly. Walk the desired VidPN's source mode
    // set for source 0 and report supported only when the engine can drive at
    // least one of its modes. Best-effort: a missing callback or a failing
    // query keeps the previous answer (the OS default), never breaks setup.
    let mut supported = arg.is_vid_pn_supported;
    let hvid_pn = arg.h_desired_vid_pn;
    if let (Some(query), false) = (
        ctx.dxgk_interface.dxgk_cb_query_vid_pn_interface,
        hvid_pn.is_null(),
    ) {
        let mut vid_pn_iface: *const DxgkVidPnInterface = core::ptr::null();
        if unsafe { query(hvid_pn, VIDPN_INTERFACE_V2, &mut vid_pn_iface) } == 0
            && !vid_pn_iface.is_null()
        {
            let vid_pn_iface = unsafe { &*vid_pn_iface };
            if let Some(acquire) = vid_pn_iface.pfn_acquire_source_mode_set {
                let mut hset: DxgkHVidPnSourceModeSet = core::ptr::null_mut();
                let mut sms_iface: *const DxgkVidPnSourceModeSetInterface = core::ptr::null();
                if unsafe { acquire(hvid_pn, 0, &mut hset, &mut sms_iface) } == 0
                    && !hset.is_null()
                    && !sms_iface.is_null()
                {
                    let sms_iface = unsafe { &*sms_iface };
                    if let (Some(first), Some(next), Some(release)) = (
                        sms_iface.pfn_acquire_first_mode_info,
                        sms_iface.pfn_acquire_next_mode_info,
                        sms_iface.pfn_release_mode_info,
                    ) {
                        let mut cur: *const DxgkVidPnSourceMode = core::ptr::null();
                        if unsafe { first(hset, &mut cur) } == 0 && !cur.is_null() {
                            let mut cursor = cur;
                            let mut found = 0u64;
                            loop {
                                let m = unsafe { &*cursor };
                                if m.r#type == RMT_GRAPHICS {
                                    let cx = m.graphics.prim_surf_size.cx;
                                    let cy = m.graphics.prim_surf_size.cy;
                                    if cx != 0
                                        && cy != 0
                                        && DisplayEngine::is_mode_supported(DisplayMode {
                                            width: cx,
                                            height: cy,
                                            refresh_hz: 60,
                                            bits_per_pixel: 32,
                                        })
                                    {
                                        found = 1;
                                        break;
                                    }
                                }
                                let mut nxt: *const DxgkVidPnSourceMode = core::ptr::null();
                                if unsafe { next(hset, cursor, &mut nxt) } != 0
                                    || nxt.is_null()
                                    || found != 0
                                {
                                    break;
                                }
                                cursor = nxt;
                            }
                            supported = u8::from(found != 0);
                            unsafe {
                                release(hset, cur);
                            }
                        }
                    }
                }
            }
        }
    }
    unsafe { (*args).is_vid_pn_supported = supported };
    klog::record(b"IsSupVPn", 0, u64::from(supported), 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_recommend_monitor_modes(
    miniport_device_context: Pvoid,
    args: *const DxgkArgRecommendMonitorModes,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &*miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    // Decode the stored EDID block-0 detailed timings so the OS can enumerate
    // real monitor modes instead of an empty list (Wave 17 scanout groundwork).
    let mut modes = [DisplayMode::ZERO; 4];
    let n = ctx.display.modes_from_edid(&mut modes);
    // Hand the decoded timings to dxgkrnl through the monitor source mode set
    // interface (CreateNewModeInfo -> fill -> AddMode -> ReleaseModeInfo) for
    // every mode the engine accepts. Best-effort: a missing or failing pfn
    // never fails the DDI; the OS then falls back to its own monitor profile.
    let mut added = 0u64;
    let iface = arg.p_monitor_source_mode_set_interface;
    if n != 0 && !iface.is_null() {
        let iface = unsafe { &*iface };
        let hset = arg.h_monitor_source_mode_set;
        let (Some(create), Some(add), Some(release)) = (
            iface.pfn_create_new_mode_info,
            iface.pfn_add_mode,
            iface.pfn_release_mode_info,
        ) else {
            return NtStatus::SUCCESS.raw();
        };
        let mut timings = [EdidTiming::ZERO; 4];
        let parsed = parse_edid_detailed_timings(&ctx.display.edid_block0, &mut timings);
        for t in &timings[..parsed] {
            if !DisplayEngine::is_mode_supported(DisplayMode::from_timing(*t)) {
                continue;
            }
            let htotal = (t.h_active as u32) + (t.h_blank as u32);
            let vtotal = (t.v_active as u32) + (t.v_blank as u32);
            if htotal == 0 || vtotal == 0 {
                continue;
            }
            let pclk_hz = (t.pixel_clock_10khz as u64) * 10_000;
            let mut raw: *mut DxgkMonitorSourceMode = core::ptr::null_mut();
            if unsafe { create(hset, &mut raw) } != 0 || raw.is_null() {
                break;
            }
            let mode_info = DxgkMonitorSourceMode {
                id: added as u32 + 1,
                video_signal_info: DxgkVideoSignalInfo {
                    video_standard: VSS_OTHER,
                    total_size: Dxgk2DRegion {
                        cx: htotal,
                        cy: vtotal,
                    },
                    active_size: Dxgk2DRegion {
                        cx: t.h_active as u32,
                        cy: t.v_active as u32,
                    },
                    // Exact rationals: pclk / totals (e.g. 4K@60 = 59.995 Hz).
                    vsync_freq: DxgkRational {
                        numerator: pclk_hz as u32,
                        denominator: htotal * vtotal,
                    },
                    hsync_freq: DxgkRational {
                        numerator: pclk_hz as u32,
                        denominator: htotal,
                    },
                    pixel_rate: pclk_hz as usize,
                    scanline_ordering_bits: SCANLINE_PROGRESSIVE,
                    _pad: 0,
                },
                color_basis: CB_SRGB,
                color_coeff_dynamic_ranges: [8, 8, 8, 0],
                origin: MCO_DRIVER,
                preference: if added == 0 {
                    MP_PREFERRED
                } else {
                    MP_NOTPREFERRED
                },
            };
            unsafe { *raw = mode_info };
            if unsafe { add(hset, raw) } == 0 {
                added += 1;
            }
            unsafe {
                release(hset, raw);
            }
        }
    }
    klog::record(
        b"RecModes",
        n as u64,
        modes[0].width as u64 | (modes[0].height as u64) << 32,
        modes[0].refresh_hz as u64,
        added,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_enum_vid_pn_cofunc_modality(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgEnumVidPnCofuncModality,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &*miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };

    // A source pivot pins the enumeration: the pivot's mode set must not
    // change, so there is nothing to make cofunctional for this source.
    if arg.enum_pivot_type == EPT_VIDPN_SOURCE {
        klog::record(
            b"Cofunc",
            arg.enum_pivot.vid_pn_source_id as u64,
            arg.enum_pivot_type as u64,
            0,
            0,
        );
        return NtStatus::SUCCESS.raw();
    }

    // Examine the constraining VidPN's source mode set and report how many of
    // its modes the display engine can actually drive. Best-effort: a missing
    // callback or a failing query never fails the DDI (the single-source
    // topology is trivially cofunctional, so the OS keeps its mode list).
    let mut total = 0u64;
    let mut supported = 0u64;
    let hvid_pn = arg.h_constraining_vid_pn;
    if let (Some(query), false) = (
        ctx.dxgk_interface.dxgk_cb_query_vid_pn_interface,
        hvid_pn.is_null(),
    ) {
        let mut vid_pn_iface: *const DxgkVidPnInterface = core::ptr::null();
        if unsafe { query(hvid_pn, VIDPN_INTERFACE_V2, &mut vid_pn_iface) } == 0
            && !vid_pn_iface.is_null()
        {
            let vid_pn_iface = unsafe { &*vid_pn_iface };
            if let Some(acquire) = vid_pn_iface.pfn_acquire_source_mode_set {
                let mut hset: DxgkHVidPnSourceModeSet = core::ptr::null_mut();
                let mut sms_iface: *const DxgkVidPnSourceModeSetInterface = core::ptr::null();
                if unsafe {
                    acquire(
                        hvid_pn,
                        arg.enum_pivot.vid_pn_source_id,
                        &mut hset,
                        &mut sms_iface,
                    )
                } == 0
                    && !hset.is_null()
                    && !sms_iface.is_null()
                {
                    let sms_iface = unsafe { &*sms_iface };
                    if let (Some(first), Some(next), Some(release)) = (
                        sms_iface.pfn_acquire_first_mode_info,
                        sms_iface.pfn_acquire_next_mode_info,
                        sms_iface.pfn_release_mode_info,
                    ) {
                        let mut cur: *const DxgkVidPnSourceMode = core::ptr::null();
                        if unsafe { first(hset, &mut cur) } == 0 && !cur.is_null() {
                            let mut cursor = cur;
                            loop {
                                let m = unsafe { &*cursor };
                                total += 1;
                                if m.r#type == RMT_GRAPHICS {
                                    let cx = m.graphics.prim_surf_size.cx;
                                    let cy = m.graphics.prim_surf_size.cy;
                                    if cx != 0
                                        && cy != 0
                                        && DisplayEngine::is_mode_supported(DisplayMode {
                                            width: cx,
                                            height: cy,
                                            refresh_hz: 60,
                                            bits_per_pixel: 32,
                                        })
                                    {
                                        supported += 1;
                                    }
                                }
                                let mut nxt: *const DxgkVidPnSourceMode = core::ptr::null();
                                if unsafe { next(hset, cursor, &mut nxt) } != 0
                                    || nxt.is_null()
                                    || total >= 16
                                {
                                    break;
                                }
                                cursor = nxt;
                            }
                            unsafe {
                                release(hset, cur);
                            }
                        }
                    }
                }
            }
        }
    }
    klog::record(
        b"Cofunc",
        arg.enum_pivot.vid_pn_source_id as u64,
        arg.enum_pivot_type as u64,
        total,
        supported,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_vid_pn_source_address(
    miniport_device_context: Pvoid,
    args: *const DxgkArgSetVidPnSourceAddress,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    NtStatus::from_nv_status(ctx.display.flip_primary(
        arg.vid_pn_source_id,
        arg.primary_segment,
        arg.primary_address,
        1,
        Some(&mut ctx.bar0_map),
    ))
    .raw()
}

unsafe extern "system" fn dxgk_ddi_set_vid_pn_source_address_mpo3(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgSetVidPnSourceAddressMpo3,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };

    // The MPO3 flip must carry at least one plane and a plane array.
    if arg.plane_count == 0 || arg.pp_planes.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }

    // Walk the plane array: count enabled planes, take the first enabled
    // plane's destination rectangle as the on-screen geometry, and promote
    // VSYNC flips to immediate flips when the OS asks and the line allows.
    let mut enabled_planes: u32 = 0;
    let mut dst_w: u32 = 0;
    let mut dst_h: u32 = 0;
    let planes = unsafe { core::slice::from_raw_parts(arg.pp_planes, arg.plane_count as usize) };
    for plane_ptr in planes {
        if plane_ptr.is_null() {
            continue;
        }
        let plane = unsafe { &**plane_ptr };
        let attrs = &plane.plane_attributes;
        let w = attrs.dst_rect.right.wrapping_sub(attrs.dst_rect.left);
        let h = attrs.dst_rect.bottom.wrapping_sub(attrs.dst_rect.top);
        if plane.input_flags & PLANE_INPUT_ENABLED != 0 {
            enabled_planes = enabled_planes.saturating_add(1);
            if dst_w == 0 && w > 0 && h > 0 {
                dst_w = w as u32;
                dst_h = h as u32;
            }
        }
        // Promote a VSYNC flip to an immediate flip when the OS requested it
        // and the hardware has not started scanning past the flip line.
        if plane.input_flags & PLANE_INPUT_FLIP_IMMEDIATE != 0 && plane.max_immediate_flip_line >= 0
        {
            let inner = *plane_ptr as *mut DxgkMultiplaneOverlayPlane3;
            unsafe {
                (*inner).output_flags |= PLANE_OUTPUT_FLIP_CONVERTED_TO_IMMEDIATE;
            }
        }
    }

    // MPO3 carries no primary segment/address (the planes reference contexts,
    // not a linear primary surface), so the primary address stays at the
    // overlay base the engine programs; the plane count is what matters.
    let status = ctx.display.flip_primary(
        arg.vid_pn_source_id,
        2,
        0,
        enabled_planes.max(1),
        Some(&mut ctx.bar0_map),
    );
    klog::record(
        b"Mpo3Flp",
        dst_w as u64 | (dst_h as u64) << 32,
        arg.vid_pn_source_id as u64,
        enabled_planes as u64,
        arg.plane_count as u64,
    );
    NtStatus::from_nv_status(status).raw()
}

unsafe extern "system" fn dxgk_ddi_set_vid_pn_source_visibility(
    miniport_device_context: Pvoid,
    args: *const DxgkArgSetVidPnSourceVisibility,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    NtStatus::from_nv_status(
        ctx.display
            .set_visibility(arg.vid_pn_source_id, arg.visible != 0),
    )
    .raw()
}

unsafe extern "system" fn dxgk_ddi_commit_vid_pn(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgCommitVidPn,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
    let arg = unsafe { &*args };
    // Wave 17 Part D: honour the VidPN dxgkrnl actually asks for. The source
    // id comes from the argument (not a hardcoded 0) and the resolution is
    // read back from the functional VidPN's source mode set when dxgkrnl
    // exposes one; otherwise fall back to the EDID-preferred mode. Best-effort
    // throughout: a missing callback or a failing query never fails the DDI.
    let source_id = arg.affected_vid_pn_source_id;
    let pref = ctx.display.preferred_mode();
    let mut mode = pref;
    let mut from_vid_pn = 0u64;
    if let (Some(query), false) = (
        ctx.dxgk_interface.dxgk_cb_query_vid_pn_interface,
        arg.h_functional_vid_pn.is_null(),
    ) {
        let mut vid_pn_iface: *const DxgkVidPnInterface = core::ptr::null();
        if unsafe {
            query(
                arg.h_functional_vid_pn,
                VIDPN_INTERFACE_V2,
                &mut vid_pn_iface,
            )
        } == 0
            && !vid_pn_iface.is_null()
        {
            let vid_pn_iface = unsafe { &*vid_pn_iface };
            if let Some(acquire) = vid_pn_iface.pfn_acquire_source_mode_set {
                let mut hset: DxgkHVidPnSourceModeSet = core::ptr::null_mut();
                let mut sms_iface: *const DxgkVidPnSourceModeSetInterface = core::ptr::null();
                if unsafe {
                    acquire(
                        arg.h_functional_vid_pn,
                        source_id,
                        &mut hset,
                        &mut sms_iface,
                    )
                } == 0
                    && !hset.is_null()
                    && !sms_iface.is_null()
                {
                    let sms_iface = unsafe { &*sms_iface };
                    if let (Some(first), Some(next)) = (
                        sms_iface.pfn_acquire_first_mode_info,
                        sms_iface.pfn_acquire_next_mode_info,
                    ) {
                        let mut cur: *const DxgkVidPnSourceMode = core::ptr::null();
                        if unsafe { first(hset, &mut cur) } == 0 && !cur.is_null() {
                            let m = unsafe { &*cur };
                            if m.r#type == RMT_GRAPHICS {
                                let cx = m.graphics.prim_surf_size.cx;
                                let cy = m.graphics.prim_surf_size.cy;
                                if cx != 0 && cy != 0 {
                                    let candidate = DisplayMode {
                                        width: cx,
                                        height: cy,
                                        refresh_hz: pref.refresh_hz,
                                        bits_per_pixel: 32,
                                    };
                                    if DisplayEngine::is_mode_supported(candidate) {
                                        mode = candidate;
                                        from_vid_pn = 1;
                                    }
                                }
                            }
                            // Walk the rest so the klog can report the set size.
                            let mut count = 1u64;
                            let mut cursor = cur;
                            let mut nxt: *const DxgkVidPnSourceMode = core::ptr::null();
                            while count < 8 {
                                if unsafe { next(hset, cursor, &mut nxt) } != 0 || nxt.is_null() {
                                    break;
                                }
                                cursor = nxt;
                                count += 1;
                            }
                            klog::record(b"VidPnModes", source_id as u64, count, 0, 0);
                        }
                    }
                }
            }
        }
    }
    klog::record(
        b"CommitVP",
        mode.width as u64 | (mode.height as u64) << 32,
        mode.refresh_hz as u64,
        source_id as u64,
        from_vid_pn,
    );
    NtStatus::from_nv_status(ctx.display.commit_mode(source_id, mode)).raw()
}

unsafe extern "system" fn dxgk_ddi_update_active_vid_pn_present_path(
    miniport_device_context: Pvoid,
    args: *mut DxgkVidPnPresentPathHeader,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let path = unsafe { &*args };
    klog::record(
        b"UpdVidPn",
        path.vid_pn_source_id as u64,
        path.vid_pn_target_id as u64,
        path.rotation as u64,
        path.scaling as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_get_scan_line(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgGetScanLine,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &mut *args };
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    match ctx.display.get_scanline(arg.vid_pn_target_id) {
        Ok((sl, vb)) => {
            arg.scan_line = sl;
            arg.in_vertical_blank = u8::from(vb);
            NtStatus::SUCCESS.raw()
        }
        Err(e) => NtStatus::from_nv_status(e).raw(),
    }
}

unsafe extern "system" fn dxgk_ddi_control_interrupt2(
    miniport_device_context: Pvoid,
    arg: DxgkArgControlInterrupt2,
) -> NtStatusRaw {
    klog::record(
        b"CtrlInt2",
        arg.interrupt_type as u64,
        arg.interrupt_state as u64,
        0,
        0,
    );
    if miniport_device_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let enable = arg.interrupt_state != 0;
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let _ = ctx.display.control_vsync(0, enable);
    NtStatus::from_nv_status(ctx.wddm_state.control_interrupt(arg.interrupt_type, enable)).raw()
}

unsafe extern "system" fn dxgk_ddi_control_interrupt3(
    miniport_device_context: Pvoid,
    args: *const DxgkArgControlInterrupt3,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let enable = arg.interrupt_state != 0;
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let _ = ctx.display.control_vsync(arg.vid_pn_source_id, enable);
    NtStatus::from_nv_status(ctx.wddm_state.control_interrupt(arg.interrupt_type, enable)).raw()
}

unsafe extern "system" fn dxgk_ddi_set_power_state(
    miniport_device_context: Pvoid,
    _hardware_uid: u32,
    device_power_state: u32,
    _action_type: u32,
) -> NtStatusRaw {
    klog::record(
        b"SetPwr",
        u64::from(_hardware_uid),
        u64::from(device_power_state),
        u64::from(_action_type),
        0,
    );
    if miniport_device_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    NtStatus::from_nv_status(ctx.wddm_state.set_power_state(device_power_state)).raw()
}

unsafe extern "system" fn dxgk_ddi_reset_device(_miniport_device_context: Pvoid) {}
unsafe extern "system" fn dxgk_ddi_query_dependent_engine_group(
    _miniport_device_context: Pvoid,
    p_args: *mut DxgkArgQueryDependentEngineGroup,
) -> NtStatusRaw {
    if !p_args.is_null() {
        let args = unsafe { &mut *p_args };
        // The miniport reports which nodes the requested engine depends on.
        // Our single-node topology means the engine only depends on its own
        // node, so set that node's bit in the mask.
        args.dependent_node_ordinal_mask = 1u32.checked_shl(args.node_ordinal).unwrap_or(0);
    }
    NtStatus::SUCCESS.raw()
}
unsafe extern "system" fn dxgk_ddi_query_engine_status(
    _miniport_device_context: Pvoid,
    p_args: *mut DxgkArgQueryEngineStatus,
) -> NtStatusRaw {
    if !p_args.is_null() {
        let args = unsafe { &mut *p_args };
        // Report the engine as responsive. `DXGK_ENGINESTATUS` is a union of
        // `{Responsive:1, Reserved:31}` and `Value:u32`; setting bit 0 marks
        // the node as making progress (the WDK docs require 1 when the engine
        // responds to progress queries, 0 otherwise).
        args.engine_status = DXGK_ENGINESTATUS_RESPONSIVE;
    }
    NtStatus::SUCCESS.raw()
}
unsafe extern "system" fn dxgk_ddi_reset_engine(
    miniport_device_context: Pvoid,
    p_args: *mut DxgkArgResetEngine,
) -> NtStatusRaw {
    if !p_args.is_null() {
        let args = unsafe { &mut *p_args };
        let node = args.node_ordinal;
        let eng = args.engine_ordinal;
        let mut last_fence = 0u32;
        if !miniport_device_context.is_null() {
            let ctx = unsafe { &*miniport_device_context.cast::<WddmAdapterContext>() };
            if !ctx.hw_exec.is_null() {
                let hw = unsafe { &*ctx.hw_exec };
                for ch in &hw.channels {
                    if ch.in_use && ch.node_ordinal == node {
                        let sub = ch.submitted_fence.load(Ordering::Acquire);
                        let sem_va = ch.sem_cpu_va.load(Ordering::Acquire);
                        if sem_va != 0 && sub > 0 {
                            unsafe { core::ptr::write_volatile(sem_va as *mut u32, sub) };
                        }
                        ch.notified_fence.fetch_max(sub, Ordering::AcqRel);
                        if sub > last_fence {
                            last_fence = sub;
                        }
                    }
                }
                if (node as usize) < 8 {
                    let sub_max = LAST_SUBMITTED_NODE_FENCE[node as usize].load(Ordering::Acquire);
                    if sub_max > last_fence {
                        last_fence = sub_max;
                    }
                    if last_fence > 0 {
                        LAST_NOTIFIED_NODE_FENCE[node as usize]
                            .fetch_max(last_fence, Ordering::AcqRel);
                    }
                }
            }
        }
        args.last_aborted_fence_id = last_fence;
        klog::record(
            b"ResetEng",
            u64::from(node),
            u64::from(eng),
            u64::from(last_fence),
            0,
        );
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_unload() {
    klog::record(b"Unload", 0, 0, 0, 0);
    unsafe { klog::flush_to_file() };
    unsafe { destroy_admin_device() };
}

unsafe extern "system" fn dxgk_ddi_query_adapter_info(
    miniport_device_context: Pvoid,
    query: *mut DxgkArgQueryAdapterInfo,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || query.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &*miniport_device_context.cast::<WddmAdapterContext>() };
    let q = unsafe { &mut *query };
    let status = match QueryAdapterInfoType::from_raw(q.r#type) {
        Some(QueryAdapterInfoType::UmDriverPrivate) => {
            let valid_size = matches!(
                q.output_data_size as usize,
                UMDRIVERPRIVATE_SIZE_621 | UMDRIVERPRIVATE_SIZE_582 | UMDRIVERPRIVATE_COMPACT_SIZE
            );
            if q.output_data.is_null() || !valid_size {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                // On live Windows dxgkrnl, D3DKMTQueryAdapterInfo(UMDRIVERPRIVATE) passes the
                // caller's NVDA/NV** header in pInputData while pOutputData starts zeroed.
                if !q.input_data.is_null() && q.input_data_size >= 0x10 && out.len() >= 0x10 {
                    let inp =
                        unsafe { core::slice::from_raw_parts(q.input_data.cast::<u8>(), 0x10) };
                    out[..0x10].copy_from_slice(inp);
                }
                match fill_umdriver_private(ctx.adapter.identity, 1, ctx.rm_server.gpu_id(), out) {
                    Ok(()) => {
                        if out.len() >= 0xccb4 && ctx.adapter_luid != 0 {
                            out[0xccac..0xccb4].copy_from_slice(&ctx.adapter_luid.to_le_bytes());
                        }
                        NtStatus::SUCCESS.raw()
                    }
                    Err(nv_err) => NtStatus::from_nv_status(nv_err).raw(),
                }
            }
        }
        Some(QueryAdapterInfoType::DriverCaps) => {
            if q.output_data.is_null() || q.output_data_size == 0 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                match fill_driver_caps_baseline(out) {
                    Ok(()) => NtStatus::SUCCESS.raw(),
                    Err(nv_err) => NtStatus::from_nv_status(nv_err).raw(),
                }
            }
        }
        Some(QueryAdapterInfoType::NumPowerComponents) => {
            if q.output_data.is_null() || q.output_data_size < 4 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                unsafe { *q.output_data.cast::<u32>() = 0 };
                NtStatus::SUCCESS.raw()
            }
        }
        Some(
            QueryAdapterInfoType::QuerySegment
            | QueryAdapterInfoType::QuerySegment2
            | QueryAdapterInfoType::QuerySegment3
            | QueryAdapterInfoType::QuerySegment4,
        ) => {
            if q.output_data.is_null() || q.output_data_size < 0x28 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                // Save caller-provided pSegmentDescriptor (+0x08) and stride (+0x20) before writing header.
                let desc_ptr = u64::from_le_bytes(out[0x08..0x10].try_into().unwrap()) as *mut u8;
                let in_stride = u64::from_le_bytes(out[0x20..0x28].try_into().unwrap());
                klog::record_u64x2(b"Seg4Arg", desc_ptr as u64, in_stride);
                match fill_query_segment4_header(out) {
                    Ok(()) => {
                        let stride =
                            u64::from_le_bytes(out[0x20..0x28].try_into().unwrap()) as usize;
                        if !desc_ptr.is_null() && stride >= 0x58 {
                            let s0 = unsafe { core::slice::from_raw_parts_mut(desc_ptr, stride) };
                            let _ = fill_segment_descriptor4(
                                0,
                                ctx.adapter.bar1.physical_address,
                                ctx.adapter.bar1.size,
                                s0,
                            );
                            let s1 = unsafe {
                                core::slice::from_raw_parts_mut(desc_ptr.add(stride), stride)
                            };
                            let _ = fill_segment_descriptor4(
                                1,
                                ctx.adapter.bar1.physical_address,
                                ctx.adapter.bar1.size,
                                s1,
                            );
                        }
                        NtStatus::SUCCESS.raw()
                    }
                    Err(nv_err) => NtStatus::from_nv_status(nv_err).raw(),
                }
            }
        }
        Some(QueryAdapterInfoType::GpuMmuCaps) => {
            if q.output_data.is_null() || q.output_data_size == 0 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                match fill_gpu_mmu_caps(ctx.adapter.identity, out) {
                    Ok(()) => NtStatus::SUCCESS.raw(),
                    Err(nv_err) => NtStatus::from_nv_status(nv_err).raw(),
                }
            }
        }
        Some(QueryAdapterInfoType::PageTableLevelDesc) => {
            if q.output_data.is_null() || q.output_data_size < 0x14 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let level_index = if !q.input_data.is_null() && q.input_data_size >= 2 {
                    unsafe { *q.input_data.cast::<u16>() }
                } else {
                    0
                };
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                match fill_page_table_level_desc(level_index, out) {
                    Ok(()) => NtStatus::SUCCESS.raw(),
                    Err(nv_err) => NtStatus::from_nv_status(nv_err).raw(),
                }
            }
        }
        Some(QueryAdapterInfoType::PhysicalAdapterCaps) => {
            if q.output_data.is_null() || q.output_data_size < 0x14 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                let in_handle = u64::from_le_bytes(out[0x08..0x10].try_into().unwrap());
                let dev_handle = ctx.dxgk_interface.device_handle as u64;
                klog::record_u64x2(b"PhysAdpH", in_handle, dev_handle);
                out.fill(0);
                // +0x00: NumExecutionNodes = 3, +0x02: PagingNodeIndex = 2
                out[0x00..0x02].copy_from_slice(&4u16.to_le_bytes());
                out[0x02..0x04].copy_from_slice(&2u16.to_le_bytes());
                // +0x08: DxgkPhysicalAdapterHandle = DXGKRNL_INTERFACE.DeviceHandle
                out[0x08..0x10].copy_from_slice(&dev_handle.to_le_bytes());
                // +0x10: Flags = GpuMmuSupported (bit 1 = 0x2)
                out[0x10..0x14].copy_from_slice(&0x2u32.to_le_bytes());
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::DisplayDriverCapsExt) => {
            if q.output_data.is_null() || q.output_data_size < 4 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                unsafe { *q.output_data.cast::<u32>() = 0 };
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::QueryColorimetryOverrides) => {
            if q.output_data.is_null() || q.output_data_size == 0 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                // Zeroed DXGK_COLORIMETRY signals "no EDID colorimetry overrides".
                out.fill(0);
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::NodePerfData) => {
            if q.output_data.is_null() || q.output_data_size < 0x20 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                // DXGK_NODE_PERFDATA: Frequency / MaxFrequency / MaxFrequencyOC (Hz)
                let hz: u64 = 2_407_000_000;
                out[0x00..0x08].copy_from_slice(&hz.to_le_bytes());
                out[0x08..0x10].copy_from_slice(&hz.to_le_bytes());
                out[0x10..0x18].copy_from_slice(&hz.to_le_bytes());
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::AdapterPerfData) => {
            // Packed `#pragma pack(push, 1)` in `d3dkmdt.h:1493..2501` -> `sizeof(DXGK_ADAPTER_PERFDATA) == 0x35`.
            if q.output_data.is_null() || q.output_data_size < 0x35 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let mut temp_deci_c: u32 = 0;
                if !ctx.gsp_session.is_null() {
                    const THERM_BUF_LEN: usize = 0xcfc;
                    let raw = unsafe {
                        ExAllocatePool2(POOL_FLAG_NON_PAGED, THERM_BUF_LEN, NVWIN_POOL_TAG)
                    };
                    if !raw.is_null() {
                        let ctx_mut =
                            unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
                        let scratch = unsafe {
                            core::slice::from_raw_parts_mut(raw.cast::<u8>(), THERM_BUF_LEN)
                        };
                        let _gsp_guard = GspLockGuard::acquire(&ctx_mut.gsp_lock);
                        if !ctx_mut.gsp_session.is_null() {
                            let gsp = unsafe { &mut *ctx_mut.gsp_session };
                            if let Some(t) = unsafe {
                                gsp.query_live_temp_deci_c(&mut ctx_mut.bar0_map, scratch)
                            } {
                                temp_deci_c = t;
                            }
                        }
                        drop(_gsp_guard);
                        unsafe { ExFreePoolWithTag(raw, NVWIN_POOL_TAG) };
                    }
                }
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                // DXGK_ADAPTER_PERFDATA (d3dkmdt.h, 0x38 B):
                // +0x00 MemoryFrequency, +0x08 MaxMemoryFrequency, +0x10 MaxMemoryFrequencyOC,
                // +0x28 FanRPM, +0x2c Power (0.1%), +0x30 Temperature (0.1 C)
                let mem_hz: u64 = 14_000_000_000;
                out[0x00..0x08].copy_from_slice(&mem_hz.to_le_bytes());
                out[0x08..0x10].copy_from_slice(&mem_hz.to_le_bytes());
                out[0x10..0x18].copy_from_slice(&mem_hz.to_le_bytes());
                out[0x28..0x2c].copy_from_slice(&0u32.to_le_bytes());
                out[0x2c..0x30].copy_from_slice(&73u32.to_le_bytes());
                out[0x30..0x34].copy_from_slice(&temp_deci_c.to_le_bytes());
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::AdapterPerfDataCaps) => {
            if q.output_data.is_null() || q.output_data_size < 0x1c {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                // DXGK_ADAPTER_PERFDATACAPS (d3dkmdt.h, 0x1c B)
                out[0x00..0x08].copy_from_slice(&1_792_000_000_000u64.to_le_bytes());
                out[0x08..0x10].copy_from_slice(&64_000_000_000u64.to_le_bytes());
                out[0x10..0x14].copy_from_slice(&3200u32.to_le_bytes());
                out[0x14..0x18].copy_from_slice(&900u32.to_le_bytes());
                out[0x18..0x1c].copy_from_slice(&880u32.to_le_bytes());
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::GpuVersion) => {
            if q.output_data.is_null() || q.output_data_size < 0x80 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                // DXGK_GPUVERSION: BiosVersion[32] (UTF-16LE @ +0x00), GpuArchitecture[32] (@ +0x40)
                for (i, &b) in b"98.02.2E.00.01".iter().enumerate() {
                    out[i * 2] = b;
                }
                for (i, &b) in b"Blackwell (GB202)".iter().enumerate() {
                    out[0x40 + i * 2] = b;
                }
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::WddmDeviceCaps) => {
            if q.output_data.is_null() || q.output_data_size < 4 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                // Match DXGK_DRIVERCAPS.WDDMVersion (DXGKDDI_WDDMv2_4 = 0x2400).
                unsafe { *q.output_data.cast::<u32>() = 0x2400 };
                NtStatus::SUCCESS.raw()
            }
        }
        _ => NtStatus::NOT_SUPPORTED.raw(),
    };
    if q.r#type != 24 && q.r#type != 25 {
        let _ = (
            b"QAI",
            u64::from(q.r#type),
            u64::from(q.input_data_size),
            u64::from(q.output_data_size),
            u64::from(status as u32),
        );
    }
    unsafe {
        DbgPrintEx(
            DPFLTR_IHVVIDEO_ID,
            DPFLTR_ERROR_LEVEL,
            c"[nvdriver_wddm] QueryAdapterInfo(type=%u, out=%u) -> 0x%08x\n"
                .as_ptr()
                .cast(),
            q.r#type,
            q.output_data_size,
            status as u32,
        );
    }
    status
}

unsafe extern "system" fn dxgk_ddi_create_device(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgCreateDevice,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let adapter_ptr = miniport_device_context.cast::<WddmAdapterContext>();
    let ctx = unsafe { &mut *adapter_ptr };
    let arg = unsafe { &mut *args };
    let handle = match ctx.wddm_state.create_device(arg.flags) {
        Ok(h) => h,
        Err(nv_err) => return NtStatus::from_nv_status(nv_err).raw(),
    };
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<WddmDeviceWrapper>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        let _ = ctx.wddm_state.destroy_device(handle);
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    }
    unsafe {
        let w = raw.cast::<WddmDeviceWrapper>();
        (*w).adapter = adapter_ptr;
        (*w).handle = handle;
        arg.h_device = raw;
    }
    klog::record(b"CreateDev", u64::from(handle), u64::from(arg.flags), 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_destroy_device(h_device: Pvoid) -> NtStatusRaw {
    if h_device.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let w = unsafe { &*h_device.cast::<WddmDeviceWrapper>() };
    if !w.adapter.is_null() {
        let ctx = unsafe { &mut *w.adapter };
        let _ = ctx.wddm_state.destroy_device(w.handle);
    }
    unsafe { ExFreePoolWithTag(h_device, NVWIN_POOL_TAG) };
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_create_allocation(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgCreateAllocation,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let adapter_ptr = miniport_device_context.cast::<WddmAdapterContext>();
    let ctx = unsafe { &mut *adapter_ptr };
    let arg = unsafe { &mut *args };
    if arg.num_allocations == 0 || arg.p_allocation_info.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let count = arg.num_allocations as usize;
    let infos = unsafe { core::slice::from_raw_parts_mut(arg.p_allocation_info, count) };
    let mut first_handle: u32 = 0;

    for info in infos.iter_mut() {
        let mut alloc_size: u64 = 0x1000;
        let mut seg_pref: u32 = 1; // 1=VRAM, 2=SysMem, 3=VRAM|SysMem
        let mut is_nvdx = false;
        if !info.p_private_driver_data.is_null() && info.private_driver_data_size >= 0x120 {
            let pdata = unsafe {
                core::slice::from_raw_parts_mut(
                    info.p_private_driver_data.cast::<u8>(),
                    info.private_driver_data_size as usize,
                )
            };
            let magic = u32::from_le_bytes(pdata[0..4].try_into().unwrap());
            if magic == nv_win_abi::wddm::NVL_ESC_SIGNATURE {
                let sub_magic = u32::from_le_bytes(pdata[0x0c..0x10].try_into().unwrap());
                let hdr_flags = u32::from_le_bytes(pdata[0x10..0x14].try_into().unwrap());
                // "NVDX" (D3D12/DXGI), "NVGL" (Vulkan/OpenGL), or "NV**" with hdr_flags==0x80
                // (`nvcuvid.dll` +0x6ecb VidMm-backed SysMem with pSystemMem==NULL).
                is_nvdx = sub_magic == 0x4e56_4458
                    || sub_magic == 0x4e56_474c
                    || (sub_magic == 0x4e56_2a2a && hdr_flags == 0x80);
                let sz_hi = u64::from_le_bytes(pdata[0x116..0x11e].try_into().unwrap());
                let sz_lo = u64::from_le_bytes(pdata[0xce..0xd6].try_into().unwrap());
                let is_nvgl = sub_magic == 0x4e56_474c;
                let sz_dx = if is_nvgl {
                    let s70 = u64::from(u32::from_le_bytes(pdata[0x70..0x74].try_into().unwrap()));
                    let s74 = u64::from(u32::from_le_bytes(pdata[0x74..0x78].try_into().unwrap()));
                    s70.max(s74)
                } else if is_nvdx {
                    let s30 = u64::from(u32::from_le_bytes(pdata[0x30..0x34].try_into().unwrap()));
                    let s112 =
                        u64::from(u32::from_le_bytes(pdata[0x112..0x116].try_into().unwrap()));
                    s30.max(s112)
                } else {
                    0
                };
                let raw_sz = if sz_hi != 0 {
                    sz_hi
                } else if sz_lo != 0 {
                    sz_lo
                } else {
                    sz_dx
                };
                if raw_sz != 0 {
                    alloc_size = (raw_sz + 0xfff) & !0xfff;
                }
                // For chunked NVGL allocations (e.g. 72 MiB split into 32 MiB chunks via `sz_hi`),
                // `nvoglv64.dll` (`0xA7E207`) reads back `pdata[+0xCE]` to know how many bytes
                // this chunk satisfied and loops to allocate remaining chunks when `< total`.
                if is_nvdx && (sz_lo == 0 || (is_nvgl && sz_hi != 0 && sz_hi < sz_lo)) {
                    pdata[0xce..0xd6].copy_from_slice(&alloc_size.to_le_bytes());
                }
                seg_pref = u32::from_le_bytes(pdata[0x72..0x76].try_into().unwrap());
            }
        }
        // NVIDIA UMD private-data segment preference (+0x72):
        //   0x01 / 0x03 = local VRAM (pSystemMem == NULL)
        //   0x02 / 0x40 = SysMem; NVDX with seg_pref==2 uses VidMm-backed SysMem (pSystemMem==NULL),
        //                 while CUDA / 0x40 uses ExistingSysMem (pSystemMem!=NULL).
        let sysmem_only = seg_pref == 2 || (seg_pref & 0x40) != 0;
        let existing_sysmem = !is_nvdx && sysmem_only;
        let handle = {
            let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
            match ctx.wddm_state.create_allocation(&WddmAllocationDesc {
                device_handle: 0,
                size: alloc_size,
                alignment: 0x1000,
                prefer_vram: !sysmem_only,
                width: 0,
                height: 0,
                pitch: 0,
                format: 0,
            }) {
                Ok(entry) => entry.handle,
                Err(e) => return NtStatus::from_nv_status(e).raw(),
            }
        };
        if first_handle == 0 {
            first_handle = handle;
        }
        let raw = unsafe {
            ExAllocatePool2(
                POOL_FLAG_NON_PAGED,
                size_of::<WddmAllocationWrapper>(),
                NVWIN_POOL_TAG,
            )
        };
        if raw.is_null() {
            return NtStatus::INSUFFICIENT_RESOURCES.raw();
        }
        unsafe {
            let w = raw.cast::<WddmAllocationWrapper>();
            (*w).adapter = adapter_ptr;
            (*w).handle = handle;
            (*w)._pad = 0;
            (*w).size = alloc_size;
        }
        info.alignment = 0x1000;
        info.size = alloc_size as usize;
        info.pitch_aligned_size = 0;
        info.hinted_bank = 0;
        if sysmem_only {
            // Segment 2 = coherent SysMem Aperture (upgraded to implicit system memory Segment 0
            // by VidMm under WDDM 2.0 GpuMmuSupported), pinning user-mode pSystemMem via
            // ExistingSysMem (0x10) | Cached (0x4).
            info.preferred_segment = 2;
            info.supported_read_segment_set = 2; // bit 1 = Segment 2
            info.supported_write_segment_set = 2;
            info.eviction_segment_set = 0;
            info.flags = if existing_sysmem { 0x14 } else { 0x05 }; // Cached | ExistingSysMem vs CpuVisible | Cached
        } else {
            // Segment 1 = local BAR1 VRAM (`CpuVisible | LocalBudgetGroup`).
            info.preferred_segment = 1;
            info.supported_read_segment_set = 1;
            info.supported_write_segment_set = 1;
            info.eviction_segment_set = 0;
            info.flags = 0x1; // CpuVisible
        }
        info.physical_adapter_index = 0;
        info.h_allocation = raw;
        info.allocation_priority = 0x7800_0000; // D3DDDI_ALLOCATIONPRIORITY_NORMAL
        if seg_pref != 1 && seg_pref != 2 && seg_pref != 3 && seg_pref != 0x40 {
            klog::record(
                b"CreateAl",
                u64::from(handle),
                alloc_size,
                u64::from(seg_pref),
                u64::from(info.private_driver_data_size),
            );
        }
    }
    if (arg.flags & 1) != 0 && arg.h_resource.is_null() && first_handle != 0 {
        arg.h_resource = (0x5245_0000usize | (first_handle as usize)) as Pvoid;
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_destroy_allocation(
    miniport_device_context: Pvoid,
    args: *const DxgkArgDestroyAllocation,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    if arg.num_allocations > 0 && !arg.p_allocation_list.is_null() {
        let list = unsafe {
            core::slice::from_raw_parts(arg.p_allocation_list, arg.num_allocations as usize)
        };
        for &h_alloc in list {
            if !h_alloc.is_null() {
                let w = unsafe { &*h_alloc.cast::<WddmAllocationWrapper>() };
                {
                    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                    let _ = ctx.wddm_state.destroy_allocation(w.handle);
                }
                unsafe { ExFreePoolWithTag(h_alloc, NVWIN_POOL_TAG) };
            }
        }
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_describe_allocation(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgDescribeAllocation,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &mut *args };
    if arg.width == 0 {
        arg.width = 1;
        arg.height = 1;
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_open_allocation(
    h_device: Pvoid,
    args: *mut DxgkArgOpenAllocation,
) -> NtStatusRaw {
    if h_device.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &*args };
    if arg.num_allocations > 0 && !arg.p_open_allocation.is_null() {
        let list = unsafe {
            core::slice::from_raw_parts_mut(arg.p_open_allocation, arg.num_allocations as usize)
        };
        for item in list.iter_mut() {
            item.h_device_specific_allocation =
                (0x4F50_0000_0000usize | (item.h_allocation as usize)) as Pvoid;
            if !item.p_private_driver_data.is_null() && item.private_driver_data_size >= 0x120 {
                let pdata = unsafe {
                    core::slice::from_raw_parts_mut(
                        item.p_private_driver_data.cast::<u8>(),
                        item.private_driver_data_size as usize,
                    )
                };
                let magic = u32::from_le_bytes(pdata[0..4].try_into().unwrap());
                let sub_magic = u32::from_le_bytes(pdata[0x0c..0x10].try_into().unwrap());
                if magic == nv_win_abi::wddm::NVL_ESC_SIGNATURE
                    && (sub_magic == 0x4e56_4458 || sub_magic == 0x4e56_474c)
                {
                    let sz_hi = u64::from_le_bytes(pdata[0x116..0x11e].try_into().unwrap());
                    let sz_lo = u64::from_le_bytes(pdata[0xce..0xd6].try_into().unwrap());
                    let s30 = u64::from(u32::from_le_bytes(pdata[0x30..0x34].try_into().unwrap()));
                    let s112 =
                        u64::from(u32::from_le_bytes(pdata[0x112..0x116].try_into().unwrap()));
                    let raw = if sz_hi != 0 {
                        sz_hi
                    } else if sz_lo != 0 {
                        sz_lo
                    } else {
                        s30.max(s112)
                    };
                    let aligned = if raw != 0 {
                        (raw + 0xfff) & !0xfff
                    } else {
                        0x1000
                    };
                    pdata[0xce..0xd6].copy_from_slice(&aligned.to_le_bytes());
                }
            }
        }
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_render(
    h_context: Pvoid,
    args: *mut DxgkArgRender,
) -> NtStatusRaw {
    if h_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &*args };
    // Best-effort: log the DMA buffer size and command length via klog,
    // then return SUCCESS (the real render dispatch is not yet implemented).
    klog::record(
        b"Render",
        arg.dma_size as u64,
        arg.command_length as u64,
        0,
        0,
    );
    NtStatus::SUCCESS.raw()
}

/// `DxgkDdiRenderKm` (WDDM 1.1 kernel-mode render). Same signature as
/// `DxgkDdiRender`; logs under a distinct klog tag then delegates.
unsafe extern "system" fn dxgk_ddi_render_km(
    h_context: Pvoid,
    args: *mut DxgkArgRender,
) -> NtStatusRaw {
    if h_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &*args };
    klog::record(
        b"RnKm",
        arg.dma_size as u64,
        arg.command_length as u64,
        0,
        0,
    );
    NtStatus::SUCCESS.raw()
}
unsafe extern "system" fn dxgk_ddi_present(
    h_context: Pvoid,
    args: *mut DxgkArgPresent,
) -> NtStatusRaw {
    if h_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &*args };
    // Best-effort: log the DMA buffer size and flip interval via klog,
    // then return SUCCESS (the real present/flip is not yet implemented).
    klog::record(
        b"Present",
        arg.dma_size as u64,
        arg.flip_interval as u64,
        0,
        0,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_present_to_hw_queue(
    h_hw_queue: Pvoid,
    args: *const DxgkArgPresent,
) -> NtStatusRaw {
    if h_hw_queue.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"P2HWQ",
        a.dma_size as u64,
        a.flip_interval as u64,
        0u64,
        0u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_create_process(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgCreateProcess,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let adapter_ptr = miniport_device_context.cast::<WddmAdapterContext>();
    let ctx = unsafe { &mut *adapter_ptr };
    let family = ctx
        .adapter
        .identity
        .map_or(ArchFamily::Blackwell2, |id| id.arch_family);
    let handle = {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        match ctx.wddm_state.create_process(family) {
            Ok(h) => h,
            Err(e) => return NtStatus::from_nv_status(e).raw(),
        }
    };
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<WddmProcessWrapper>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.destroy_process(handle);
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    }
    unsafe {
        let w = raw.cast::<WddmProcessWrapper>();
        (*w).adapter = adapter_ptr;
        (*w).handle = handle;
        (*args).h_kmd_process = raw;
    }
    klog::record(b"CreateProc", u64::from(handle), 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_destroy_process(
    miniport_device_context: Pvoid,
    h_kmd_process: Pvoid,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || h_kmd_process.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let w = unsafe { &*h_kmd_process.cast::<WddmProcessWrapper>() };
    {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.destroy_process(w.handle);
    }
    unsafe { ExFreePoolWithTag(h_kmd_process, NVWIN_POOL_TAG) };
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_get_root_page_table_size(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgGetRootPageTableSize,
) -> usize {
    if miniport_device_context.is_null() || args.is_null() {
        return 0x1000;
    }
    let n_pte = unsafe { (*args).number_of_pte };
    let sz = ((n_pte as usize).saturating_mul(8)).max(0x1000);
    klog::record(b"RootPtSz", sz as u64, u64::from(n_pte), 0, 0);
    sz
}

#[repr(C)]
struct SyncNotifyCtx {
    dxgk_interface: *const DxgkInterface,
    data: DxgkArgCbNotifyInterruptData,
}

unsafe extern "system" fn sync_notify_dma_completed(context: Pvoid) -> u8 {
    if context.is_null() {
        return 0;
    }
    let s = unsafe { &mut *context.cast::<SyncNotifyCtx>() };
    if s.data.interrupt_type == 1 {
        let node = s.data.node_ordinal as usize;
        let fence = s.data.submission_fence_id;
        if node < 8 {
            let prev = LAST_NOTIFIED_NODE_FENCE[node].load(Ordering::Acquire);
            if fence <= prev && prev.wrapping_sub(fence) < 0x8000_0000 {
                return 0;
            }
            let sub_max = LAST_SUBMITTED_NODE_FENCE[node].load(Ordering::Acquire);
            if sub_max != 0 && fence > sub_max && fence.wrapping_sub(sub_max) < 0x8000_0000 {
                return 0;
            }
            LAST_NOTIFIED_NODE_FENCE[node].store(fence, Ordering::Release);
        }
    } else if s.data.interrupt_type == 2 {
        // DXGK_INTERRUPT_DMA_PREEMPTED:
        // +0x08 submission_fence_id = PreemptionFenceId
        // +0x0c node_ordinal        = LastCompletedFenceId
        // +0x10 engine_ordinal      = NodeOrdinal
        let node = s.data.engine_ordinal as usize;
        if node < 8 {
            let prev = LAST_NOTIFIED_NODE_FENCE[node].load(Ordering::Acquire);
            s.data.node_ordinal = prev;
        }
    }
    let iface = unsafe { &*s.dxgk_interface };
    if let Some(notify) = iface.dxgk_cb_notify_interrupt {
        unsafe { notify(iface.device_handle, &s.data) };
    }
    if let Some(queue_dpc) = iface.dxgk_cb_queue_dpc {
        let _ = unsafe { queue_dpc(iface.device_handle) };
    }
    1
}

/// Safely reports `DXGK_INTERRUPT_DMA_COMPLETED` + queues DPC at device DIRQL via
/// `DxgkCbSynchronizeExecution`. Must NOT hold `ctx.state_lock`.
static LAST_NOTIFIED_NODE_FENCE: [AtomicU32; 8] = [
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
];

static LAST_SUBMITTED_NODE_FENCE: [AtomicU32; 8] = [
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
    AtomicU32::new(0),
];

#[inline(never)]
unsafe fn notify_dma_completed_sync(
    ctx: &WddmAdapterContext,
    fence_id: u32,
    node_ordinal: u32,
    engine_ordinal: u32,
) {
    if (node_ordinal as usize) < 8 {
        let prev = LAST_NOTIFIED_NODE_FENCE[node_ordinal as usize].load(Ordering::Acquire);
        if fence_id <= prev && prev.wrapping_sub(fence_id) < 0x8000_0000 {
            return;
        }
    }
    if (node_ordinal as usize) < ctx.last_completed_fence.len() {
        ctx.last_completed_fence[node_ordinal as usize].fetch_max(fence_id, Ordering::Release);
    }
    let Some(sync_exec) = ctx.dxgk_interface.dxgk_cb_synchronize_execution else {
        return;
    };
    let mut payload = SyncNotifyCtx {
        dxgk_interface: &ctx.dxgk_interface,
        data: DxgkArgCbNotifyInterruptData {
            interrupt_type: 1, // DXGK_INTERRUPT_DMA_COMPLETED
            _pad0: 0,
            submission_fence_id: fence_id,
            node_ordinal,
            engine_ordinal,
            _pad1: 0,
            payload_tail: [0; 5],
        },
    };
    let mut ret: u8 = 0;
    unsafe {
        let _ = sync_exec(
            ctx.dxgk_interface.device_handle,
            sync_notify_dma_completed,
            (&mut payload as *mut SyncNotifyCtx).cast(),
            0,
            &mut ret,
        );
    }
}

/// Dedicated PASSIVE_LEVEL kernel thread that polls asynchronous GPU channel semaphores
/// and notifies `dxgkrnl` via `DxgkCbNotifyInterrupt(DXGK_INTERRUPT_DMA_COMPLETED)` as soon
/// as hardware completes each submission. Keeps `DxgkDdiSubmitCommandVirtual` non-blocking
/// so `GR0` and `COPY0` can pipeline concurrently without deadlocking `dxgmms2`.
unsafe extern "system" fn hw_completion_poller(start_ctx: Pvoid) {
    if start_ctx.is_null() {
        unsafe { PsTerminateSystemThread(0) };
        return;
    }
    let ctx = unsafe { &mut *(start_ctx.cast::<WddmAdapterContext>()) };
    while ctx.poller_stop.load(Ordering::Acquire) == 0 {
        let mut any_pending = false;
        if !ctx.hw_exec.is_null() {
            let hw = unsafe { &*ctx.hw_exec };
            hw.poller_epoch.fetch_add(1, Ordering::AcqRel);
            let now_us = unsafe { KeQueryUnbiasedInterruptTime() / 10 };
            for ch in hw.channels.iter() {
                let sem_va = ch.sem_cpu_va.load(Ordering::Acquire);
                if sem_va == 0 {
                    continue;
                }
                let sub = ch.submitted_fence.load(Ordering::Acquire);
                let not = ch.notified_fence.load(Ordering::Acquire);
                if sub != not && sub.wrapping_sub(not) < 0x8000_0000 {
                    any_pending = true;
                    let cur = unsafe { core::ptr::read_volatile(sem_va as *const u64) } as u32;
                    let mut all_sibs_done = true;
                    let mut s = 0usize;
                    while s < ch.siblings.len() {
                        let target_s = ch.siblings[s].submitted_fence.load(Ordering::Acquire);
                        if target_s != 0 {
                            let sv = ch.siblings[s].sem_cpu_va.load(Ordering::Acquire);
                            if sv != 0 {
                                let cs =
                                    unsafe { core::ptr::read_volatile(sv as *const u64) } as u32;
                                if cs.wrapping_sub(target_s) >= 0x8000_0000 {
                                    all_sibs_done = false;
                                    break;
                                }
                            }
                        }
                        s += 1;
                    }
                    if cur != not && cur.wrapping_sub(not) < 0x8000_0000 && all_sibs_done {
                        let done = if cur.wrapping_sub(sub) < 0x8000_0000 {
                            sub
                        } else {
                            cur
                        };
                        if ch
                            .notified_fence
                            .compare_exchange(not, done, Ordering::AcqRel, Ordering::Acquire)
                            .is_ok()
                        {
                            if done == sub {
                                ch.stall_fence.store(0, Ordering::Release);
                            }
                            let eng = ch.engine_ordinal.load(Ordering::Acquire);
                            unsafe { notify_dma_completed_sync(ctx, done, ch.node_ordinal, eng) };
                        }
                    } else {
                        let since = ch.pending_since_us.load(Ordering::Acquire);
                        if now_us.saturating_sub(since) > 500_000
                            && ch.hung_logged.swap(1, Ordering::AcqRel) == 0
                        {
                            klog::record(
                                b"HwHung",
                                u64::from(ch.node_ordinal),
                                u64::from(sub),
                                u64::from(cur),
                                u64::from(ch.stall_fence.load(Ordering::Acquire)),
                            );
                            klog::record_u64x2(
                                b"HwSgp",
                                ch.stall_gp0.load(Ordering::Acquire),
                                ch.stall_gp1.load(Ordering::Acquire),
                            );
                            klog::record_u64x2(
                                b"HwHgp0",
                                ch.last_gp0.load(Ordering::Acquire),
                                ch.last_gp1.load(Ordering::Acquire),
                            );
                            klog::record_u64x2(
                                b"HwHgp1",
                                ch.last_gp2.load(Ordering::Acquire),
                                ch.pb0_ring_base
                                    | (u64::from(ch.stall_gp_count.load(Ordering::Acquire)) << 48),
                            );
                            let s0_sub = ch.siblings[0].submitted_fence.load(Ordering::Acquire);
                            let s0_va = ch.siblings[0].sem_cpu_va.load(Ordering::Acquire);
                            let s0_cur = if s0_va != 0 {
                                (unsafe { core::ptr::read_volatile(s0_va as *const u64) }) as u32
                            } else {
                                0
                            };
                            let s1_sub = ch.siblings[1].submitted_fence.load(Ordering::Acquire);
                            let s1_va = ch.siblings[1].sem_cpu_va.load(Ordering::Acquire);
                            let s1_cur = if s1_va != 0 {
                                (unsafe { core::ptr::read_volatile(s1_va as *const u64) }) as u32
                            } else {
                                0
                            };
                            klog::record(
                                b"HwHsib",
                                u64::from(s0_sub),
                                u64::from(s0_cur),
                                u64::from(s1_sub),
                                u64::from(s1_cur),
                            );
                            // Walk live 6-level Ver3 page table for faulting VA 0x0000_0002_0282_7000
                            // (PD4[0]->PD3[0]->PD2[0]->PD1[16]->PD0[20]->PT[39])!
                            let rd_phys_u64 = |pa: u64, qidx: usize| -> u64 {
                                if pa == 0 || (pa & 0xfff) != 0 {
                                    return 0xdead_0000;
                                }
                                let p = unsafe {
                                    crate::nt::MmMapIoSpaceEx(pa, 0x1000, crate::nt::PAGE_READWRITE)
                                };
                                if p.is_null() {
                                    return 0xdead_0001;
                                }
                                let v =
                                    unsafe { core::ptr::read_volatile(p.cast::<u64>().add(qidx)) };
                                unsafe { crate::nt::MmUnmapIoSpace(p, 0x1000) };
                                v
                            };
                            let va_i = ch.vaspace_idx;
                            if va_i < hw.vaspaces.len() {
                                let pd2_pa = hw.vaspaces[va_i].root_pd2_pa;
                                let pd2_0 = rd_phys_u64(pd2_pa, 0);
                                let pd1_pa = pd2_0 & 0x000f_ffff_ffff_f000;
                                let pd1_16 = rd_phys_u64(pd1_pa, 16);
                                let pd0_pa = pd1_16 & 0x000f_ffff_ffff_f000;
                                let pd0_20_lo = rd_phys_u64(pd0_pa, 20 * 2);
                                let pd0_20_hi = rd_phys_u64(pd0_pa, 20 * 2 + 1);
                                let pt_pa = pd0_20_hi & 0x000f_ffff_ffff_f000;
                                let pt_39 = rd_phys_u64(pt_pa, 39);
                                klog::record_u64x2(b"Wlk0", pd2_pa, pd2_0);
                                klog::record_u64x2(b"Wlk1", pd1_16, pd0_20_hi);
                                klog::record_u64x2(b"Wlk2", pd0_20_lo, pt_39);
                            }
                        }
                    }
                }
            }
        }
        // Drain any D3D12 submissions queued from DISPATCH_LEVEL and submit them to the GPU.
        while !ctx.hw_exec.is_null() {
            let head = ctx.d3d_q_head.load(Ordering::Acquire);
            let tail = ctx.d3d_q_tail.load(Ordering::Acquire);
            if head == tail {
                break;
            }
            let item = ctx.d3d_q[(head & 63) as usize];
            any_pending = true;
            let poll_now_us = unsafe { KeQueryUnbiasedInterruptTime() / 10 };
            if poll_now_us.saturating_sub(item.enqueued_us) < 100 {
                break;
            }
            let already_aborted = (item.node_ord as usize) < 8 && {
                let prev = LAST_NOTIFIED_NODE_FENCE[item.node_ord as usize].load(Ordering::Acquire);
                item.fence_id <= prev && prev.wrapping_sub(item.fence_id) < 0x8000_0000
            };
            if !already_aborted {
                let hw = unsafe { &mut *ctx.hw_exec };
                let done_now = if let Some(ch_idx) = hw.find_channel(item.ch) {
                    unsafe {
                        hw.submit_d3d_async(
                            &mut ctx.bar0_map,
                            ch_idx,
                            item.gp_va,
                            item.gp_count,
                            item.sub_gp_va,
                            item.sub_gp_count,
                            item.fence_id,
                            item.eng_ord,
                            ctx.bar1_pa,
                            ctx.bar1_size,
                        )
                    }
                } else {
                    true
                };
                if done_now {
                    unsafe {
                        notify_dma_completed_sync(ctx, item.fence_id, item.node_ord, item.eng_ord)
                    };
                }
            }
            ctx.d3d_q_head
                .store(head.wrapping_add(1), Ordering::Release);
        }
        // Poll every 100 us while work is in flight, 1 ms when idle.
        let interval: i64 = if any_pending { -1_000 } else { -10_000 };
        unsafe { KeDelayExecutionThread(0, 0, &interval) };
    }
    unsafe { PsTerminateSystemThread(0) };
}

unsafe fn start_hw_completion_poller(ctx: &mut WddmAdapterContext) {
    if !ctx.poller_thread.is_null() {
        return;
    }
    ctx.poller_stop.store(0, Ordering::Release);
    let mut th: Handle = core::ptr::null_mut();
    let st = unsafe {
        PsCreateSystemThread(
            &mut th,
            0x001F_03FF, // THREAD_ALL_ACCESS
            core::ptr::null_mut(),
            core::ptr::null_mut(),
            core::ptr::null_mut(),
            hw_completion_poller,
            (ctx as *mut WddmAdapterContext).cast(),
        )
    };
    if st >= 0 && !th.is_null() {
        let mut obj: Pvoid = core::ptr::null_mut();
        let rst = unsafe {
            ObReferenceObjectByHandle(
                th,
                0x0010_0000, // SYNCHRONIZE
                core::ptr::null_mut(),
                0, // KernelMode
                &mut obj,
                core::ptr::null_mut(),
            )
        };
        let _ = unsafe { ZwClose(th) };
        if rst >= 0 && !obj.is_null() {
            ctx.poller_thread = obj;
        }
    }
}

unsafe fn stop_hw_completion_poller(ctx: &mut WddmAdapterContext) {
    if ctx.poller_thread.is_null() {
        return;
    }
    ctx.poller_stop.store(1, Ordering::Release);
    let _ = unsafe { KeWaitForSingleObject(ctx.poller_thread, 0, 0, 0, core::ptr::null()) };
    unsafe { ObfDereferenceObject(ctx.poller_thread) };
    ctx.poller_thread = core::ptr::null_mut();
}

unsafe extern "system" fn dxgk_ddi_set_root_page_table(
    miniport_device_context: Pvoid,
    args: *const DxgkArgSetRootPageTable,
) {
    if miniport_device_context.is_null() || args.is_null() {
        return;
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let (ctx_h, node_ord) = if arg.h_context.is_null() {
        (0u32, 0u32)
    } else {
        let cw = unsafe { &*arg.h_context.cast::<WddmContextWrapper>() };
        (cw.handle, cw.node_ordinal)
    };
    let ap = if arg.segment_id == 1 {
        Aperture::Video
    } else {
        Aperture::SystemCoherent
    };
    {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.set_root_page_table(
            ctx_h,
            arg.segment_offset,
            ap,
            Some(&mut ctx.bar0_map),
        );
    }
    klog::record(
        b"SetRootPT",
        u64::from(ctx_h),
        u64::from(arg.segment_id),
        arg.segment_offset,
        u64::from(arg.num_entries),
    );
    // At PASSIVE_LEVEL (outside state_lock): bind Blackwell PD4->PD3->WDDM PD2 into live GSP-RM
    // and ensure this WDDM context owns a scheduled GB202 hardware channel (Node 0 or Node 1).
    if !ctx.hw_exec.is_null() && !ctx.gsp_session.is_null() && arg.segment_offset != 0 {
        let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
        let hw = unsafe { &mut *ctx.hw_exec };
        let gsp = unsafe { &mut *ctx.gsp_session };
        if let Some(va_idx) =
            unsafe { hw.bind_vaspace_live(gsp, &mut ctx.bar0_map, arg.segment_offset, ap) }
        {
            if ctx_h != 0 && node_ord < 4 {
                let _ = unsafe {
                    hw.ensure_channel_live(gsp, &mut ctx.bar0_map, ctx_h, node_ord, va_idx)
                };
            }
        }
    }
}

unsafe extern "system" fn dxgk_ddi_map_cpu_host_aperture(
    miniport_device_context: Pvoid,
    args: *const DxgkArgMapCpuHostAperture,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let first_page = if arg.p_cpu_host_aperture_pages.is_null() {
        0
    } else {
        unsafe { *arg.p_cpu_host_aperture_pages }
    };
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    NtStatus::from_nv_status(ctx.wddm_state.map_cpu_host_aperture(
        arg.h_allocation as u32,
        u64::from(first_page),
        arg.number_of_pages,
    ))
    .raw()
}

unsafe extern "system" fn dxgk_ddi_unmap_cpu_host_aperture(
    miniport_device_context: Pvoid,
    args: *const DxgkArgUnmapCpuHostAperture,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let first_page = if arg.p_cpu_host_aperture_pages.is_null() {
        0
    } else {
        unsafe { *arg.p_cpu_host_aperture_pages }
    };
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let _ = ctx
        .wddm_state
        .unmap_cpu_host_aperture(u64::from(first_page));
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_create_hw_queue(
    h_context: Pvoid,
    args: *mut DxgkArgCreateHwQueue,
) -> NtStatusRaw {
    if h_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let cw = unsafe { &*h_context.cast::<WddmContextWrapper>() };
    if cw.adapter.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *cw.adapter };
    let arg = unsafe { &mut *args };
    let handle = {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        match ctx
            .wddm_state
            .create_hw_queue(cw.handle, arg.hw_queue_progress_fence_gpu_va)
        {
            Ok(h) => h,
            Err(e) => return NtStatus::from_nv_status(e).raw(),
        }
    };
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<WddmHwQueueWrapper>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.destroy_hw_queue(handle);
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    }
    unsafe {
        let w = raw.cast::<WddmHwQueueWrapper>();
        (*w).adapter = cw.adapter;
        (*w).handle = handle;
        arg.h_hw_queue = raw;
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_destroy_hw_queue(h_hw_queue: Pvoid) -> NtStatusRaw {
    if h_hw_queue.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let w = unsafe { &*h_hw_queue.cast::<WddmHwQueueWrapper>() };
    if !w.adapter.is_null() {
        let ctx = unsafe { &mut *w.adapter };
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.destroy_hw_queue(w.handle);
    }
    unsafe { ExFreePoolWithTag(h_hw_queue, NVWIN_POOL_TAG) };
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_submit_command_to_hw_queue(
    miniport_device_context: Pvoid,
    args: *const DxgkArgSubmitCommandToHwQueue,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let hwq_h = if arg.h_hw_queue.is_null() {
        0
    } else {
        unsafe { (*arg.h_hw_queue.cast::<WddmHwQueueWrapper>()).handle }
    };
    let family = ctx
        .adapter
        .identity
        .map_or(ArchFamily::Blackwell2, |id| id.arch_family);
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let res = ctx.wddm_state.submit_gpfifo_work(
        family,
        hwq_h,
        0,
        arg.dma_buffer_virtual_address,
        arg.dma_buffer_size,
        arg.hw_queue_progress_fence_id as u32,
        arg.hw_queue_progress_fence_id,
        true,
        Some(&mut ctx.bar0_map),
    );
    match res {
        Ok(_) => NtStatus::SUCCESS.raw(),
        Err(e) => NtStatus::from_nv_status(e).raw(),
    }
}

unsafe extern "system" fn dxgk_ddi_signal_monitored_fence(
    h_context: Pvoid,
    args: *mut DxgkArgSignalMonitoredFence,
) -> NtStatusRaw {
    if h_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let cw = unsafe { &*h_context.cast::<WddmContextWrapper>() };
    if cw.adapter.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *cw.adapter };
    let arg = unsafe { &*args };
    if !arg.monitored_fence_cpu_va.is_null() {
        unsafe {
            core::ptr::write_volatile(
                arg.monitored_fence_cpu_va.cast::<u64>(),
                arg.monitored_fence_value,
            );
        }
    }
    {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx
            .wddm_state
            .signal_monitored_fence(arg.monitored_fence_value);
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_get_standard_allocation_driver_data(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgGetStandardAllocationDriverData,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &*args };
    klog::record(
        b"get_std_alloc_drv_data",
        arg.standard_allocation_type as u64,
        arg.allocation_private_driver_data_size as u64,
        arg.resource_private_driver_data_size as u64,
        arg.physical_adapter_index as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_create_context(
    h_device: Pvoid,
    args: *mut DxgkArgCreateContext,
) -> NtStatusRaw {
    if h_device.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let dev = unsafe { &*h_device.cast::<WddmDeviceWrapper>() };
    if dev.adapter.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *dev.adapter };
    let arg = unsafe { &mut *args };
    let handle = {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        match ctx
            .wddm_state
            .create_context(dev.handle, arg.node_ordinal, arg.engine_affinity)
        {
            Ok(h) => h,
            Err(nv_err) => return NtStatus::from_nv_status(nv_err).raw(),
        }
    };
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<WddmContextWrapper>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.destroy_context(handle);
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    }
    let is_va = (arg.flags & 0x4) != 0;
    unsafe {
        let w = raw.cast::<WddmContextWrapper>();
        (*w).adapter = dev.adapter;
        (*w).handle = handle;
        (*w).node_ordinal = arg.node_ordinal;
        arg.h_context = raw;
        if !arg.private_driver_data.is_null() && arg.private_driver_data_size >= 0x0db4 {
            let pdata = core::slice::from_raw_parts_mut(
                arg.private_driver_data.cast::<u8>(),
                arg.private_driver_data_size as usize,
            );
            let magic = u32::from_le_bytes(pdata[0..4].try_into().unwrap());
            let sub_magic = u32::from_le_bytes(pdata[0x0c..0x10].try_into().unwrap());
            if magic == nv_win_abi::wddm::NVL_ESC_SIGNATURE && sub_magic == 0x4e56_4458 {
                pdata[0x0d70..0x0d74].copy_from_slice(&handle.to_le_bytes());
                pdata[0x0d74..0x0d78].copy_from_slice(&1u32.to_le_bytes());
                pdata[0x0d80..0x0d84].copy_from_slice(&1u32.to_le_bytes());
                pdata[0x0dac..0x0db0].copy_from_slice(&0x10000u32.to_le_bytes());
                pdata[0x0db0..0x0db4].copy_from_slice(&0x4000u32.to_le_bytes());
            }
        }
        arg.context_info = DxgkContextInfo {
            dma_buffer_size: if is_va { 0 } else { 0x10000 },
            dma_buffer_segment_set: 0,
            dma_buffer_private_data_size: 0x4000,
            allocation_list_size: if is_va { 0 } else { 0x200 },
            patch_location_list_size: 0,
            reserved: 0,
            caps: 1, // NoPatchingRequired
            paging_companion_node_id: 0,
        };
    }
    klog::record(
        b"CreateCtx",
        u64::from(handle),
        u64::from(arg.node_ordinal),
        u64::from(arg.flags),
        u64::from(arg.private_driver_data_size),
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_destroy_context(h_context: Pvoid) -> NtStatusRaw {
    if h_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let w = unsafe { &*h_context.cast::<WddmContextWrapper>() };
    klog::record(
        b"DestrCtx",
        u64::from(w.handle),
        u64::from(w.node_ordinal),
        0,
        0,
    );
    if !w.adapter.is_null() {
        let ctx = unsafe { &mut *w.adapter };
        if !ctx.hw_exec.is_null() {
            let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
            let gsp_opt = if ctx.gsp_session.is_null() {
                None
            } else {
                Some(unsafe { &mut *ctx.gsp_session })
            };
            unsafe { (*ctx.hw_exec).destroy_channel(gsp_opt, &mut ctx.bar0_map, w.handle) };
        }
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.destroy_context(w.handle);
    }
    unsafe { ExFreePoolWithTag(h_context, NVWIN_POOL_TAG) };
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_build_paging_buffer(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgBuildPagingBuffer,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    match arg.operation {
        11 => {
            // DXGK_OPERATION_UPDATE_PAGE_TABLE: write native Blackwell Ver3 PDEs/dual-PDE0s/PTEs.
            let upd = unsafe {
                &*(arg
                    .payload
                    .as_ptr()
                    .cast::<DxgkBuildPagingUpdatePageTable>())
            };
            let pt_cpu = upd.page_table_address_lo as *mut u8;
            let repeat = (upd.flags & 1) != 0;
            if upd.update_mode == 0 && !pt_cpu.is_null() && !upd.p_page_table_entries.is_null() {
                let count = upd.num_page_table_entries as usize;
                let start = upd.start_index as usize;
                let mut i = 0usize;
                while i < count {
                    let src = unsafe { *upd.p_page_table_entries.add(if repeat { 0 } else { i }) };
                    let valid = (src.flags & 1) != 0 && (src.flags & 2) == 0;
                    let cached = (src.flags & 4) != 0 || ((src.flags >> 5) & 0x1f) == 1;
                    let ro = (src.flags & 8) != 0;
                    let seg = ((src.flags >> 5) & 0x1f) as u32;
                    let ap = if seg == 1 {
                        Aperture::Video
                    } else {
                        Aperture::SystemCoherent
                    };
                    let pa = src.page_address << 12;
                    let idx = start + i;
                    match upd.page_table_level {
                        0 if idx < 512 => {
                            let val = if valid {
                                encode_pte_v3_with_kind(
                                    Pte {
                                        address: pa,
                                        aperture: ap,
                                        protection: if ro {
                                            Protection::ReadOnly
                                        } else {
                                            Protection::ReadWriteAtomic
                                        },
                                        cached,
                                        access_counters_disabled: true,
                                    },
                                    6, // NV_MMU_PTE_KIND_GENERIC_MEMORY (required on GB202 VID_MEM)
                                )
                                .unwrap_or(0)
                            } else {
                                0
                            };
                            unsafe {
                                core::ptr::write_volatile(pt_cpu.cast::<u64>().add(idx), val)
                            };
                        }
                        1 if idx < 256 => {
                            let [lo, hi] = if valid {
                                encode_dual_pde0_v3(None, Some((pa, ap, !cached)))
                                    .unwrap_or([V3_PDE_INVALID, V3_PDE_INVALID])
                            } else {
                                [V3_PDE_INVALID, V3_PDE_INVALID]
                            };
                            unsafe {
                                let dst = pt_cpu.cast::<u64>().add(idx * 2);
                                core::ptr::write_volatile(dst, lo);
                                core::ptr::write_volatile(dst.add(1), hi);
                            }
                        }
                        2 | 3 if idx < 512 => {
                            // Never clobber KMD's private PD2[3] entry at level 3.
                            if upd.page_table_level == 3 && idx == 3 {
                                i += 1;
                                continue;
                            }
                            let val = if valid {
                                encode_pde_v3(pa, ap, !cached).unwrap_or(V3_PDE_INVALID)
                            } else {
                                V3_PDE_INVALID
                            };
                            unsafe {
                                core::ptr::write_volatile(pt_cpu.cast::<u64>().add(idx), val)
                            };
                        }
                        _ => {}
                    }
                    i += 1;
                }
                if upd.page_table_level == 3 && !ctx.hw_exec.is_null() {
                    let pd2_pa = unsafe { MmGetPhysicalAddress(pt_cpu.cast()) };
                    unsafe { (*ctx.hw_exec).patch_wddm_pd2(pd2_pa, pt_cpu) };
                }
                core::sync::atomic::fence(Ordering::SeqCst);
                if count > 0 {
                    let s0 = unsafe { *upd.p_page_table_entries };
                    if upd.page_table_level == 0
                        && upd.first_pte_virtual_address == 0x0000_0002_0260_0000
                        && (s0.flags & 1) != 0
                        && !ctx.hw_exec.is_null()
                    {
                        unsafe { (*ctx.hw_exec).last_ce_pb_pa = s0.page_address << 12 };
                    }
                }
            }
        }
        12 => {
            // DXGK_OPERATION_FLUSH_TLB: synchronous Blackwell GB202 MMU TLB + L2 sysmem flush.
            crate::hw_exec::flush_tlb_gb202(&mut ctx.bar0_map);
        }
        9 => {
            let fv = unsafe { &*(arg.payload.as_ptr().cast::<DxgkBuildPagingFillVirtual>()) };
            let _ = (
                b"PgFill",
                fv.destination_virtual_address,
                fv.fill_size_in_bytes,
                u64::from(fv.fill_pattern),
                0,
            );
        }
        8 => {
            let tv = unsafe {
                &*(arg
                    .payload
                    .as_ptr()
                    .cast::<DxgkBuildPagingTransferVirtual>())
            };
            klog::record(
                b"PgXfer",
                tv.source_virtual_address,
                tv.destination_virtual_address,
                tv.transfer_size_in_bytes,
                u64::from(tv.transfer_direction),
            );
        }
        _ => {
            let _ = (
                b"BuildPg",
                u64::from(arg.operation),
                u64::from(arg.dma_size),
                0,
                0,
            );
        }
    }
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let _ = ctx
        .wddm_state
        .build_paging_op(arg.operation, 0, 0, 0, Aperture::Video, None);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_submit_command(
    miniport_device_context: Pvoid,
    args: *const DxgkArgSubmitCommand,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let fence_id = arg.submission_fence_id;
    let node_ord = arg.node_ordinal;
    let eng_ord = arg.engine_ordinal;
    if (node_ord as usize) < 8 {
        LAST_SUBMITTED_NODE_FENCE[node_ord as usize].fetch_max(fence_id, Ordering::AcqRel);
    }
    klog::record(
        b"Submit",
        u64::from(fence_id),
        u64::from(node_ord),
        u64::from(arg.dma_buffer_size),
        u64::from(arg.flags),
    );
    {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.submit_command(0, fence_id, false);
    }
    // Paging buffer work (CPU-virtual page table updates) already completed in BuildPagingBuffer;
    // notify completion at DIRQL so paging node fences never stall.
    unsafe { notify_dma_completed_sync(ctx, fence_id, node_ord, eng_ord) };
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_submit_command_virtual(
    miniport_device_context: Pvoid,
    args: *const DxgkArgSubmitCommandVirtual,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let ch = if arg.h_context.is_null() {
        0
    } else {
        unsafe { (*arg.h_context.cast::<WddmContextWrapper>()).handle }
    };
    let fence_id = arg.submission_fence_id;
    let node_ord = arg.node_ordinal;
    let eng_ord = arg.engine_ordinal;
    if (node_ord as usize) < 8 {
        LAST_SUBMITTED_NODE_FENCE[node_ord as usize].fetch_max(fence_id, Ordering::AcqRel);
    }

    // Decode pre-encoded 64-bit Blackwell GPFIFO entries from nvcuda64.dll's NVDA private data.
    // CRITICAL: use `dma_buffer_umd_private_data_size` (actual UMD payload copied by dxgkrnl),
    // NOT `dma_buffer_private_data_size` (full reusable 0x400 kernel buffer with stale tail bytes!).
    let mut gp_entries = [0u64; 64];
    let mut gp_count = 0usize;
    let mut gp_overflow = false;
    let mut d3d_gp_va = 0u64;
    let mut d3d_gp_count = 0u32;
    let mut d3d_sub_gp_va = 0u64;
    let mut d3d_sub_gp_count = 0u32;
    let umd_priv_sz = if arg.dma_buffer_umd_private_data_size != 0 {
        arg.dma_buffer_umd_private_data_size
            .min(arg.dma_buffer_private_data_size)
    } else {
        arg.dma_buffer_private_data_size
    };
    if !arg.dma_buffer_private_data.is_null() && umd_priv_sz >= 0x10 {
        let pdata = unsafe {
            core::slice::from_raw_parts(
                arg.dma_buffer_private_data.cast::<u8>(),
                umd_priv_sz as usize,
            )
        };
        let magic = u32::from_le_bytes(pdata[0..4].try_into().unwrap());
        if magic == nv_win_abi::wddm::NVL_ESC_SIGNATURE {
            let off = u32::from_le_bytes(pdata[0x0c..0x10].try_into().unwrap()) as usize;
            if (off == 0x30 || off == 0x354) && off + 8 <= pdata.len() {
                // CUDA nvcuda64.dll NVDA private data: raw 64-bit GPFIFO entries at [off..].
                let mut pos = off;
                while pos + 8 <= pdata.len() {
                    let entry = u64::from_le_bytes(pdata[pos..pos + 8].try_into().unwrap());
                    if entry != 0 {
                        if gp_count < gp_entries.len() {
                            gp_entries[gp_count] = entry;
                            gp_count += 1;
                        } else {
                            gp_overflow = true;
                        }
                    }
                    pos += 8;
                }
            }
            if gp_count == 0 && (off == 0x180 || off == 0x354) {
                // D3D12 nvwgf2umx.dll NVDA private data: GPU-resident GPFIFO array at pdata[0x20], count at pdata[0x18].
                let h18 = if pdata.len() >= 0x1c {
                    u32::from_le_bytes(pdata[0x18..0x1c].try_into().unwrap())
                } else {
                    0
                };
                let h20 = if pdata.len() >= 0x28 {
                    u64::from_le_bytes(pdata[0x20..0x28].try_into().unwrap())
                } else {
                    0
                };
                if h18 > 0 && h20 != 0 {
                    d3d_gp_va = h20;
                    d3d_gp_count = h18;
                    if node_ord == 3 && pdata.len() >= 0x290 {
                        let sub_n = u32::from_le_bytes(pdata[0x274..0x278].try_into().unwrap());
                        let sub_cnt = u32::from_le_bytes(pdata[0x284..0x288].try_into().unwrap());
                        let sub_off = u64::from_le_bytes(pdata[0x288..0x290].try_into().unwrap());
                        if sub_n >= 2 && sub_cnt > 0 && sub_off != 0 {
                            d3d_sub_gp_count = sub_cnt;
                            d3d_sub_gp_va = h20.wrapping_add(sub_off);
                            klog::record_u64x2(
                                b"D3dSub",
                                (u64::from(fence_id) << 32) | u64::from(sub_cnt),
                                d3d_sub_gp_va,
                            );
                        }
                    }
                }
            } else if gp_count == 0 {
                // Unknown/D3D11/DWM NVDA layout: log and complete cleanly without slamming
                // non-GPFIFO metadata into the GB202 host engine.
                klog::record(
                    b"SubOth",
                    u64::from(ch),
                    (u64::from(node_ord) << 32) | u64::from(fence_id),
                    off as u64,
                    u64::from(umd_priv_sz),
                );
            }
        }
    }
    if gp_overflow {
        klog::record(
            b"SubGp",
            u64::from(ch),
            (u64::from(node_ord) << 32) | u64::from(fence_id),
            gp_count as u64,
            u64::from(gp_overflow),
        );
    }
    if gp_count > 0 {
        // Synchronous GB202 TLB + L2 flush right before doorbell ring so freshly written PTEs/pushbuffers are visible.
        crate::hw_exec::flush_tlb_gb202(&mut ctx.bar0_map);
    }

    let mut completed_now = true;
    let q_non_empty =
        ctx.d3d_q_head.load(Ordering::Acquire) != ctx.d3d_q_tail.load(Ordering::Acquire);
    if !ctx.hw_exec.is_null() && (d3d_gp_count > 0 || (gp_count == 0 && q_non_empty)) {
        let head = ctx.d3d_q_head.load(Ordering::Acquire);
        let tail = ctx.d3d_q_tail.load(Ordering::Acquire);
        if tail.wrapping_sub(head) < 64 {
            ctx.d3d_q[(tail & 63) as usize] = PendingD3dSub {
                ch,
                node_ord,
                eng_ord,
                fence_id,
                gp_va: d3d_gp_va,
                gp_count: d3d_gp_count,
                sub_gp_count: d3d_sub_gp_count,
                sub_gp_va: d3d_sub_gp_va,
                enqueued_us: unsafe { KeQueryUnbiasedInterruptTime() / 10 },
            };
            ctx.d3d_q_tail
                .store(tail.wrapping_add(1), Ordering::Release);
            completed_now = false;
        }
    } else if !ctx.hw_exec.is_null() {
        let hw = unsafe { &mut *ctx.hw_exec };
        if let Some(ch_idx) = hw.find_channel(ch) {
            let in_flight = hw.channels[ch_idx].submitted_fence.load(Ordering::Acquire)
                > hw.channels[ch_idx].notified_fence.load(Ordering::Acquire);
            if gp_count > 0 || in_flight {
                completed_now = unsafe {
                    hw.submit_async(
                        &mut ctx.bar0_map,
                        ch_idx,
                        &gp_entries[..gp_count],
                        fence_id,
                        eng_ord,
                        200,
                    )
                };
            }
        } else {
            klog::record(
                b"HwNoCh",
                u64::from(ch),
                u64::from(node_ord),
                u64::from(fence_id),
                0,
            );
        }
    }

    {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.submit_command(ch, fence_id, true);
    }
    // Fast path: notify completion immediately if hardware already finished within 200 us;
    // otherwise the background completion poller notifies DIRQL as soon as sem_dma advances.
    if completed_now {
        unsafe { notify_dma_completed_sync(ctx, fence_id, node_ord, eng_ord) };
    }
    NtStatus::SUCCESS.raw()
}

#[inline(never)]
unsafe fn notify_dma_preempted_sync(
    ctx: &WddmAdapterContext,
    preemption_fence_id: u32,
    node_ordinal: u32,
    engine_ordinal: u32,
    last_completed_fence_id: u32,
) {
    let Some(sync_exec) = ctx.dxgk_interface.dxgk_cb_synchronize_execution else {
        return;
    };
    let mut payload = SyncNotifyCtx {
        dxgk_interface: &ctx.dxgk_interface,
        data: DxgkArgCbNotifyInterruptData {
            interrupt_type: 2, // DXGK_INTERRUPT_DMA_PREEMPTED
            _pad0: 0,
            // WDK DmaPreempted layout: +0x08 PreemptionFenceId, +0x0C LastCompletedFenceId,
            // +0x10 NodeOrdinal, +0x14 EngineOrdinal.
            submission_fence_id: preemption_fence_id,
            node_ordinal: last_completed_fence_id,
            engine_ordinal: node_ordinal,
            _pad1: engine_ordinal,
            payload_tail: [0; 5],
        },
    };
    let mut ret: u8 = 0;
    unsafe {
        let _ = sync_exec(
            ctx.dxgk_interface.device_handle,
            sync_notify_dma_completed,
            (&mut payload as *mut SyncNotifyCtx).cast(),
            0,
            &mut ret,
        );
    }
}
unsafe extern "system" fn dxgk_ddi_preempt_command(
    miniport_device_context: Pvoid,
    args: *const DxgkArgPreemptCommand,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let fence = arg.preemption_fence_id;
    let node_ord = arg.node_ordinal;
    let eng_ord = arg.engine_ordinal;
    klog::record(
        b"Preempt",
        u64::from(fence),
        u64::from(node_ord),
        u64::from(eng_ord),
        u64::from(arg.flags),
    );
    let last_done = if (node_ord as usize) < 8 {
        LAST_NOTIFIED_NODE_FENCE[node_ord as usize].load(Ordering::Acquire)
    } else {
        0
    };
    let st = {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        ctx.wddm_state.preempt_command(fence)
    };
    unsafe { notify_dma_preempted_sync(ctx, fence, node_ord, eng_ord, last_done) };
    NtStatus::from_nv_status(st).raw()
}

unsafe extern "system" fn dxgk_ddi_control_interrupt(
    miniport_device_context: Pvoid,
    interrupt_type: u32,
    enable: u8,
) -> NtStatusRaw {
    klog::record(
        b"CtrlInt",
        u64::from(interrupt_type),
        u64::from(enable),
        0,
        0,
    );
    if miniport_device_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    NtStatus::from_nv_status(
        ctx.wddm_state
            .control_interrupt(interrupt_type, enable != 0),
    )
    .raw()
}

unsafe extern "system" fn dxgk_ddi_escape(
    miniport_device_context: Pvoid,
    escape: *const DxgkArgEscape,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || escape.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let esc = unsafe { &*escape };
    if esc.private_driver_data.is_null() || esc.private_driver_data_size == 0 {
        return NtStatus::INVALID_PARAMETER.raw();
    }

    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let buf = unsafe {
        core::slice::from_raw_parts_mut(
            esc.private_driver_data.cast::<u8>(),
            esc.private_driver_data_size as usize,
        )
    };
    // Handle pointer-bearing `NV2080_CTRL_CMD_GR_GET_INFO` (`0x2080_1201`) at PASSIVE_LEVEL
    // before raising to DISPATCH_LEVEL (for both RM_CONTROL 0x0500_0024 and RM_CONTROL_INLINE 0x0500_002b).
    if buf.len() >= 0x50 {
        let eid = u32::from_le_bytes(buf[0x10..0x14].try_into().unwrap());
        let (gr_cnt, gr_uptr, status_off) = if eid == 0x0500_002b && buf.len() >= 0x54 {
            let cmd = u32::from_le_bytes(buf[0x38..0x3c].try_into().unwrap());
            let psize = u32::from_le_bytes(buf[0x3c..0x40].try_into().unwrap()) as usize;
            if cmd == 0x2080_1201 && psize >= 16 {
                let cnt = u32::from_le_bytes(buf[0x44..0x48].try_into().unwrap()) as usize;
                let uptr = u64::from_le_bytes(buf[0x4c..0x54].try_into().unwrap());
                (cnt, uptr, 0x40usize)
            } else {
                (0, 0, 0)
            }
        } else if eid == 0x0500_0024 && buf.len() >= 0x50 {
            let cmd = u32::from_le_bytes(buf[0x38..0x3c].try_into().unwrap());
            let params_uptr = u64::from_le_bytes(buf[0x40..0x48].try_into().unwrap());
            let psize = u32::from_le_bytes(buf[0x48..0x4c].try_into().unwrap()) as usize;
            if cmd == 0x2080_1201
                && psize >= 16
                && params_uptr >= 0x10000
                && params_uptr < 0x0000_7fff_ffff_0000
            {
                let mut hdr16 = [0u8; 16];
                unsafe {
                    core::ptr::copy_nonoverlapping(params_uptr as *const u8, hdr16.as_mut_ptr(), 16)
                };
                let cnt = u32::from_le_bytes(hdr16[0..4].try_into().unwrap()) as usize;
                let uptr = u64::from_le_bytes(hdr16[8..16].try_into().unwrap());
                (cnt, uptr, 0x4cusize)
            } else {
                (0, 0, 0)
            }
        } else {
            (0, 0, 0)
        };
        if gr_cnt > 0 && gr_cnt <= 64 && gr_uptr >= 0x10000 && gr_uptr < 0x0000_7fff_ffff_0000 {
            let bytes = gr_cnt * 8;
            let ep = unsafe { ExAllocatePool2(POOL_FLAG_NON_PAGED, bytes, NVWIN_POOL_TAG) };
            if !ep.is_null() {
                let eslice = unsafe { core::slice::from_raw_parts_mut(ep.cast::<u8>(), bytes) };
                unsafe {
                    core::ptr::copy_nonoverlapping(gr_uptr as *const u8, eslice.as_mut_ptr(), bytes)
                };
                nv_win_core::rmapi::fill_gr_info_entries(ctx.adapter.identity, eslice);
                unsafe {
                    core::ptr::copy_nonoverlapping(eslice.as_ptr(), gr_uptr as *mut u8, bytes)
                };
                unsafe { ExFreePoolWithTag(ep, NVWIN_POOL_TAG) };
                buf[status_off..status_off + 4].copy_from_slice(&0u32.to_le_bytes());
                buf[0x2c..0x30].copy_from_slice(&0u32.to_le_bytes());
                return NtStatus::SUCCESS.raw();
            }
        }
    }
    // Handle pointer-bearing `NV2080_CTRL_CMD_BUS_GET_INFO` (`0x2080_1802`) and
    // `NV2080_CTRL_CMD_CLK_GET_INFO` (`0x2080_1002`) at PASSIVE_LEVEL for D3DKMTEscape callers
    // (such as `nvml.dll` / `nvidia-smi` / `nvcuda64.dll`).
    if buf.len() >= 0x50 {
        let eid = u32::from_le_bytes(buf[0x10..0x14].try_into().unwrap());
        let (esc_cmd, hdr16, status_off) = if eid == 0x0500_002b && buf.len() >= 0x54 {
            let cmd = u32::from_le_bytes(buf[0x38..0x3c].try_into().unwrap());
            let psize = u32::from_le_bytes(buf[0x3c..0x40].try_into().unwrap()) as usize;
            if (cmd == 0x2080_1802 || cmd == 0x2080_1002) && psize >= 16 {
                let mut h = [0u8; 16];
                h.copy_from_slice(&buf[0x44..0x54]);
                (cmd, h, 0x40usize)
            } else {
                (0, [0u8; 16], 0)
            }
        } else if eid == 0x0500_0024 && buf.len() >= 0x50 {
            let cmd = u32::from_le_bytes(buf[0x38..0x3c].try_into().unwrap());
            let params_uptr = u64::from_le_bytes(buf[0x40..0x48].try_into().unwrap());
            let psize = u32::from_le_bytes(buf[0x48..0x4c].try_into().unwrap()) as usize;
            if (cmd == 0x2080_1802 || cmd == 0x2080_1002)
                && psize >= 16
                && params_uptr >= 0x10000
                && params_uptr < 0x0000_7fff_ffff_0000
            {
                let mut h = [0u8; 16];
                unsafe {
                    core::ptr::copy_nonoverlapping(params_uptr as *const u8, h.as_mut_ptr(), 16)
                };
                (cmd, h, 0x4cusize)
            } else {
                (0, [0u8; 16], 0)
            }
        } else {
            (0, [0u8; 16], 0)
        };
        if esc_cmd == 0x2080_1802 {
            let cnt = u32::from_le_bytes(hdr16[0..4].try_into().unwrap()) as usize;
            let uptr = u64::from_le_bytes(hdr16[8..16].try_into().unwrap());
            if cnt > 0 && cnt <= 52 && uptr >= 0x10000 && uptr < 0x0000_7fff_ffff_0000 {
                const BUS_V2_SIZE: usize = 4 + 52 * 8;
                let vp =
                    unsafe { ExAllocatePool2(POOL_FLAG_NON_PAGED, BUS_V2_SIZE, NVWIN_POOL_TAG) };
                if !vp.is_null() {
                    let vslice =
                        unsafe { core::slice::from_raw_parts_mut(vp.cast::<u8>(), BUS_V2_SIZE) };
                    vslice.fill(0);
                    vslice[0..4].copy_from_slice(&(cnt as u32).to_le_bytes());
                    unsafe {
                        core::ptr::copy_nonoverlapping(
                            uptr as *const u8,
                            vslice[4..4 + cnt * 8].as_mut_ptr(),
                            cnt * 8,
                        );
                    }
                    let pci_bus = (ctx.rm_server.gpu_id() >> 8) & 0xff;
                    let rm_st = {
                        let _state_guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                        let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
                        if !ctx.gsp_session.is_null() {
                            let gsp = unsafe { &mut *ctx.gsp_session };
                            gsp.forward_rm_control_live(&mut ctx.bar0_map, 0x2080_1823, vslice)
                                .unwrap_or(nv_win_abi::NvStatus::OK)
                        } else {
                            nv_win_abi::NvStatus::OK
                        }
                    };
                    for i in 0..cnt {
                        let base = 4 + i * 8;
                        let idx = u32::from_le_bytes(vslice[base..base + 4].try_into().unwrap());
                        let val =
                            u32::from_le_bytes(vslice[base + 4..base + 8].try_into().unwrap());
                        if idx == 0x00 && val == 0 {
                            vslice[base + 4..base + 8].copy_from_slice(&3u32.to_le_bytes());
                        } else if idx == 0x0d && val == 0 {
                            vslice[base + 4..base + 8]
                                .copy_from_slice(&0x0001_0000u32.to_le_bytes());
                        } else if idx == 0x0f && val == 0 {
                            vslice[base + 4..base + 8].copy_from_slice(&pci_bus.to_le_bytes());
                        }
                    }
                    unsafe {
                        core::ptr::copy_nonoverlapping(
                            vslice[4..4 + cnt * 8].as_ptr(),
                            uptr as *mut u8,
                            cnt * 8,
                        );
                        ExFreePoolWithTag(vp, NVWIN_POOL_TAG);
                    }
                    buf[status_off..status_off + 4].copy_from_slice(&rm_st.0.to_le_bytes());
                    buf[0x2c..0x30].copy_from_slice(&0u32.to_le_bytes());
                    return NtStatus::SUCCESS.raw();
                }
            }
        } else if esc_cmd == 0x2080_1002 {
            let cnt = u32::from_le_bytes(hdr16[4..8].try_into().unwrap()) as usize;
            let uptr = u64::from_le_bytes(hdr16[8..16].try_into().unwrap());
            if cnt > 0 && cnt <= 32 && uptr >= 0x10000 && uptr < 0x0000_7fff_ffff_0000 {
                let mut entry = [0u8; 28];
                for i in 0..cnt {
                    let ea = uptr.wrapping_add((i * 28) as u64);
                    unsafe {
                        core::ptr::copy_nonoverlapping(ea as *const u8, entry.as_mut_ptr(), 28);
                    }
                    let dom = u32::from_le_bytes(entry[4..8].try_into().unwrap());
                    let freq_khz: u32 = match dom {
                        0x0000_0020 | 0x0000_0040 => 14_000_000,
                        0x0000_0001 | 0x0000_0080 | 0x0001_0000 => 2_407_000,
                        _ => 1_500_000,
                    };
                    entry[8..12].copy_from_slice(&freq_khz.to_le_bytes());
                    entry[12..16].copy_from_slice(&freq_khz.to_le_bytes());
                    unsafe {
                        core::ptr::copy_nonoverlapping(entry.as_ptr(), ea as *mut u8, 28);
                    }
                }
                buf[status_off..status_off + 4].copy_from_slice(&0u32.to_le_bytes());
                buf[0x2c..0x30].copy_from_slice(&0u32.to_le_bytes());
                return NtStatus::SUCCESS.raw();
            }
        }
    }
    // Generic PASSIVE_LEVEL user-pointer marshaling for out-of-line `NVL_ESC_RM_CONTROL`
    // (`0x0500_0024`, used by `nvEncodeAPI64.dll`, `nvcuvid.dll`, and legacy RM clients):
    // bounce `params` into an inline `0x0500_002b` buffer so live GSP-RM + local RM controls work.
    if buf.len() >= 0x50 {
        let eid = u32::from_le_bytes(buf[0x10..0x14].try_into().unwrap());
        if eid == 0x0500_0024 {
            let h_client = u32::from_le_bytes(buf[0x30..0x34].try_into().unwrap());
            let h_object = u32::from_le_bytes(buf[0x34..0x38].try_into().unwrap());
            let cmd = u32::from_le_bytes(buf[0x38..0x3c].try_into().unwrap());
            let params_uptr = u64::from_le_bytes(buf[0x40..0x48].try_into().unwrap());
            let psize = u32::from_le_bytes(buf[0x48..0x4c].try_into().unwrap()) as usize;
            let uptr_ok =
                psize == 0 || (params_uptr >= 0x10000 && params_uptr < 0x0000_7fff_ffff_0000);
            if psize <= 65536 && uptr_ok {
                let total = 0x44 + psize;
                let bp = unsafe { ExAllocatePool2(POOL_FLAG_NON_PAGED, total, NVWIN_POOL_TAG) };
                if !bp.is_null() {
                    let bslice = unsafe { core::slice::from_raw_parts_mut(bp.cast::<u8>(), total) };
                    bslice[0..0x30].copy_from_slice(&buf[0..0x30]);
                    bslice[0x08..0x0c].copy_from_slice(&(total as u32).to_le_bytes());
                    bslice[0x10..0x14].copy_from_slice(&0x0500_002bu32.to_le_bytes());
                    bslice[0x30..0x34].copy_from_slice(&h_client.to_le_bytes());
                    bslice[0x34..0x38].copy_from_slice(&h_object.to_le_bytes());
                    bslice[0x38..0x3c].copy_from_slice(&cmd.to_le_bytes());
                    bslice[0x3c..0x40].copy_from_slice(&(psize as u32).to_le_bytes());
                    bslice[0x40..0x44].copy_from_slice(&0u32.to_le_bytes());
                    if psize > 0 {
                        unsafe {
                            core::ptr::copy_nonoverlapping(
                                params_uptr as *const u8,
                                bslice[0x44..total].as_mut_ptr(),
                                psize,
                            );
                        }
                    }
                    let res = {
                        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                        let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
                        if !ctx.gsp_session.is_null() {
                            let gsp = unsafe { &mut *ctx.gsp_session };
                            unsafe {
                                gsp.dispatch_escape(
                                    &mut ctx.bar0_map,
                                    &mut ctx.rm_server,
                                    ctx.adapter.identity,
                                    bslice,
                                )
                            }
                        } else {
                            dispatch_escape(&mut ctx.rm_server, ctx.adapter.identity, bslice)
                        }
                    };
                    if psize > 0 {
                        unsafe {
                            core::ptr::copy_nonoverlapping(
                                bslice[0x44..total].as_ptr(),
                                params_uptr as *mut u8,
                                psize,
                            );
                        }
                    }
                    let rm_st = u32::from_le_bytes(bslice[0x40..0x44].try_into().unwrap());
                    let esc_st = u32::from_le_bytes(bslice[0x2c..0x30].try_into().unwrap());
                    buf[0x4c..0x50].copy_from_slice(&rm_st.to_le_bytes());
                    buf[0x2c..0x30].copy_from_slice(&esc_st.to_le_bytes());
                    unsafe { ExFreePoolWithTag(bp, NVWIN_POOL_TAG) };
                    return match res {
                        Ok(_) => NtStatus::SUCCESS.raw(),
                        Err(nv_err) => NtStatus::from_nv_status(nv_err).raw(),
                    };
                }
            }
        }
    }
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let (esc_id, esc_sub) = if buf.len() >= 0x30 {
        // NvlEscapeHeader: +0x00 sig, +0x04 ver, +0x08 size, +0x0c client_sig, +0x10 escape_id
        let eid = u32::from_le_bytes(buf[0x10..0x14].try_into().unwrap());
        let sub = match eid {
            0x0500_002b | 0x0500_0024 if buf.len() >= 0x3c => {
                u32::from_le_bytes(buf[0x38..0x3c].try_into().unwrap())
            }
            0x0500_0003 | 0x0500_0021 | 0x0500_002a if buf.len() >= 0x40 => {
                u32::from_le_bytes(buf[0x3c..0x40].try_into().unwrap())
            }
            _ => u32::from_le_bytes(buf[0x00..0x04].try_into().unwrap()),
        };
        (eid, sub)
    } else {
        (0, 0)
    };
    let res = {
        let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
        if !ctx.gsp_session.is_null() {
            let gsp = unsafe { &mut *ctx.gsp_session };
            unsafe {
                gsp.dispatch_escape(
                    &mut ctx.bar0_map,
                    &mut ctx.rm_server,
                    ctx.adapter.identity,
                    buf,
                )
            }
        } else {
            dispatch_escape(&mut ctx.rm_server, ctx.adapter.identity, buf)
        }
    };
    if let Err(nv_err) = res {
        klog::record(
            b"DgkEsErr",
            u64::from(esc_id),
            buf.len() as u64,
            u64::from(esc_sub),
            u64::from(nv_err.0),
        );
    }
    match res {
        Ok(_) => NtStatus::SUCCESS.raw(),
        Err(nv_err) => NtStatus::from_nv_status(nv_err).raw(),
    }
}

unsafe extern "system" fn dxgk_ddi_interrupt_routine(
    _miniport_device_context: Pvoid,
    _message_number: u32,
) -> u8 {
    // All DMA_COMPLETED notifications are serialized at DIRQL through
    // `notify_dma_completed_sync` (`DxgkCbSynchronizeExecution`) with monotonic
    // `LAST_NOTIFIED_NODE_FENCE` tracking. Do not pop `wddm_state`'s synthetic
    // queue here -- doing so at DIRQL races with `state_lock` (DISPATCH_LEVEL)
    // and can report a fence already notified via `notify_dma_completed_sync`,
    // triggering BUGCHECK 0x119 (Arg1=1, Arg2==Arg3).
    0
}

unsafe extern "system" fn dxgk_ddi_dpc_routine(miniport_device_context: Pvoid) {
    if miniport_device_context.is_null() {
        return;
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    {
        let _guard = unsafe { ctx.state_lock.lock_at_dpc() };
        if !ctx.gsp_session.is_null() {
            let gsp = unsafe { &mut *ctx.gsp_session };
            if gsp.ready {
                let _ = gsp.msgq_used(&ctx.bar0_map);
            }
        }
        ctx.wddm_state.record_dpc_completed();
    }
    if let Some(notify_dpc) = ctx.dxgk_interface.dxgk_cb_notify_dpc {
        unsafe { notify_dpc(ctx.dxgk_interface.device_handle) };
    }
}

unsafe extern "system" fn dxgk_ddi_reset_from_timeout(
    miniport_device_context: Pvoid,
) -> NtStatusRaw {
    if miniport_device_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    klog::record(b"TdrRst", 0, 0, 0, 0);
    if !ctx.hw_exec.is_null() {
        let hw = unsafe { &*ctx.hw_exec };
        for ch in hw.channels.iter() {
            let sub = ch.submitted_fence.load(Ordering::Acquire);
            let done = ch.notified_fence.load(Ordering::Acquire);
            if sub > done {
                let sem_va = ch.sem_cpu_va.load(Ordering::Acquire);
                if sem_va != 0 {
                    unsafe { core::ptr::write_volatile(sem_va as *mut u32, sub) };
                }
                ch.notified_fence.store(sub, Ordering::Release);
                let eng = ch.engine_ordinal.load(Ordering::Acquire);
                unsafe { notify_dma_completed_sync(ctx, sub, ch.node_ordinal, eng) };
            }
        }
    }
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    NtStatus::from_nv_status(ctx.wddm_state.reset_from_timeout()).raw()
}

unsafe extern "system" fn dxgk_ddi_restart_from_timeout(
    miniport_device_context: Pvoid,
) -> NtStatusRaw {
    if miniport_device_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    NtStatus::from_nv_status(ctx.wddm_state.restart_from_timeout()).raw()
}

unsafe extern "system" fn dxgk_ddi_acquire_swizzling_range(
    _adapter: Pvoid,
    args: *mut DxgkArgAcquireSwizzlingRange,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let range_id = unsafe { (*args).range_id };
    let segment_id = unsafe { (*args).segment_id };
    let range_size = unsafe { (*args).range_size };
    klog::record(
        b"ACQ_SWIZ",
        range_id as u64,
        segment_id as u64,
        range_size as u64,
        0,
    );
    NtStatus::NOT_SUPPORTED.raw()
}

unsafe extern "system" fn dxgk_ddi_release_swizzling_range(
    _adapter: Pvoid,
    args: *const DxgkArgReleaseSwizzlingRange,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let range_id = unsafe { (*args).range_id };
    klog::record(b"REL_SWIZ", range_id as u64, 0, 0, 0);
    NtStatus::SUCCESS.raw()
}
unsafe extern "system" fn dxgk_ddi_patch(
    _adapter: Pvoid,
    args: *const DxgkArgPatch,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let dma_size = unsafe { (*args).dma_buffer_size };
    let fence_id = unsafe { (*args).submission_fence_id };
    klog::record(b"Patch", dma_size as u64, fence_id as u64, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_palette(
    _adapter: Pvoid,
    args: *mut DxgkArgSetPalette,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let source_id = unsafe { (*args).vid_pn_source_id };
    let first_entry = unsafe { (*args).first_entry };
    let num_entries = unsafe { (*args).num_entries };
    klog::record(
        b"SetPal",
        source_id as u64,
        first_entry as u64,
        num_entries as u64,
        0,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_pointer_position(
    _adapter: Pvoid,
    args: *mut DxgkArgSetPointerPosition,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let source_id = unsafe { (*args).vid_pn_source_id };
    let visible = unsafe { (*args).flags.value } & 1;
    let x = unsafe { (*args).position.x };
    let y = unsafe { (*args).position.y };
    klog::record(
        b"PtrPos",
        source_id as u64,
        visible as u64,
        x as u64,
        y as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_pointer_shape(
    _adapter: Pvoid,
    args: *mut DxgkArgSetPointerShape,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let source_id = unsafe { (*args).vid_pn_source_id };
    let width = unsafe { (*args).width };
    let height = unsafe { (*args).height };
    let pitch = unsafe { (*args).pitch };
    klog::record(
        b"PtrShp",
        source_id as u64,
        width as u64,
        height as u64,
        pitch as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_collect_dbg_info(
    _adapter: Pvoid,
    _args: *const DxgkArgCollectDbgInfo,
) -> NtStatusRaw {
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_query_current_fence(
    _adapter: Pvoid,
    args: *mut DxgkArgQueryCurrentFence,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &mut *args };
    klog::record(
        b"QryFence",
        u64::from(arg.node_ordinal),
        u64::from(arg.engine_ordinal),
        0,
        0,
    );
    arg.current_fence = 0;
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_recommend_vid_pn_topology(
    _adapter: Pvoid,
    args: *const DxgkArgRecommendVidPnTopology,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &*args };
    klog::record(b"RecVidPnTopo", arg.h_vid_pn_topology as u64, 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_close_allocation(
    _device: Pvoid,
    args: *const DxgkArgCloseAllocation,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &*args };
    klog::record(b"CloseAlloc", u64::from(arg.num_allocations), 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_query_vid_pn_hw_capability(
    _adapter: Pvoid,
    args: *mut DxgkArgQueryVidPnHWCaps,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &mut *args };
    klog::record(
        b"VidPnHW",
        arg.h_functional_vid_pn as u64,
        u64::from(arg.source_id),
        u64::from(arg.target_id),
        u64::from(arg.vid_pn_hw_caps),
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_stop_device_and_release_post_display_ownership(
    miniport_device_context: Pvoid,
    target_id: u32,
    display_info: *mut DxgkDisplayInformation,
) -> NtStatusRaw {
    if !display_info.is_null() {
        let info = unsafe { &*display_info };
        klog::record(
            b"StopDevRel",
            u64::from(target_id),
            u64::from(info.width),
            u64::from(info.height),
            u64::from(info.pitch),
        );
    }
    unsafe { dxgk_ddi_stop_device(miniport_device_context) }
}

unsafe extern "system" fn dxgk_ddi_system_display_enable(
    _miniport_device_context: Pvoid,
    target_id: u32,
    _flags: *const DxgkArgSystemDisplayEnableFlags,
    _width: *mut u32,
    _height: *mut u32,
    _color_format: *mut u32,
) -> NtStatusRaw {
    klog::record(b"SysDispEn", u64::from(target_id), 0, 0, 0);
    NtStatus::NOT_SUPPORTED.raw()
}

unsafe extern "system" fn dxgk_ddi_update_overlay(
    _miniport_device_context: Pvoid,
    _update_overlay: *const DxgkArgUpdateOverlay,
) -> NtStatusRaw {
    klog::record(b"UpdateOvl", 0, 0, 0, 0);
    NtStatus::NOT_SUPPORTED.raw()
}

unsafe extern "system" fn dxgk_ddi_flip_overlay(
    _miniport_device_context: Pvoid,
    _flip_overlay: *const DxgkArgFlipOverlay,
) -> NtStatusRaw {
    klog::record(b"FlipOvl", 0, 0, 0, 0);
    NtStatus::NOT_SUPPORTED.raw()
}

unsafe extern "system" fn dxgk_ddi_destroy_overlay(_miniport_device_context: Pvoid) -> NtStatusRaw {
    klog::record(b"DestroyOvl", 0, 0, 0, 0);
    NtStatus::NOT_SUPPORTED.raw()
}

unsafe extern "system" fn dxgk_ddi_system_display_write(
    _miniport_device_context: Pvoid,
    _source: Pvoid,
    _source_width: u32,
    _source_height: u32,
    _source_stride: u32,
    _pos_x: u32,
    _pos_y: u32,
) {
}

unsafe extern "system" fn dxgk_ddi_cancel_command(
    _adapter: Pvoid,
    _args: *const DxgkArgCancelCommand,
) -> NtStatusRaw {
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_get_child_container_id(
    _adapter: Pvoid,
    _child_uid: u32,
    _container_id: *mut DxgkChildContainerId,
) -> NtStatusRaw {
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_power_runtime_control_request(
    _adapter: Pvoid,
    _power_control_code: *const u8,
    _in_buffer: Pvoid,
    _in_buffer_size: usize,
    _out_buffer: Pvoid,
    _out_buffer_size: usize,
    _bytes_returned: *mut usize,
) -> NtStatusRaw {
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_notify_surprise_removal(
    miniport_device_context: Pvoid,
    _removal_type: u32,
) -> NtStatusRaw {
    if !miniport_device_context.is_null() {
        clear_active_adapter_ctx(miniport_device_context.cast::<WddmAdapterContext>());
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_get_node_metadata(
    _adapter: Pvoid,
    node_ordinal_and_adapter_index: u32,
    node_metadata: *mut DxgkArgGetNodeMetadata,
) -> NtStatusRaw {
    if node_metadata.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    // fill_node_metadata expects a raw byte slice; cast the typed pointer.
    let out = unsafe {
        core::slice::from_raw_parts_mut(
            node_metadata.cast::<u8>(),
            size_of::<DxgkArgGetNodeMetadata>(),
        )
    };
    let node_ordinal = node_ordinal_and_adapter_index & 0xffff;
    let st = match fill_node_metadata(node_ordinal, out) {
        Ok(()) => NtStatus::SUCCESS.raw(),
        Err(nv_err) => NtStatus::from_nv_status(nv_err).raw(),
    };
    klog::record(
        b"NodeMeta",
        u64::from(node_ordinal_and_adapter_index),
        u64::from(st as u32),
        0,
        0,
    );
    st
}

/// WDDM 2.4+ `DXGKARG_CREATEHWCONTEXT` (`0x28` B) for Hardware-Accelerated GPU Scheduling (HAGS).
#[repr(C)]
pub struct DxgkArgCreateHwContext {
    pub h_hw_context: Pvoid,
    pub node_ordinal: u32,
    pub engine_affinity: u32,
    pub flags: u32,
    pub private_driver_data_size: u32,
    pub p_private_driver_data: Pvoid,
    pub context_info_flags: u32,
    pub _pad: u32,
}

const _: () = assert!(size_of::<DxgkArgCreateHwContext>() == 40);
const _: () = assert!(offset_of!(DxgkArgCreateHwContext, h_hw_context) == 0);
const _: () = assert!(offset_of!(DxgkArgCreateHwContext, node_ordinal) == 8);
const _: () = assert!(offset_of!(DxgkArgCreateHwContext, engine_affinity) == 12);
const _: () = assert!(offset_of!(DxgkArgCreateHwContext, flags) == 16);
const _: () = assert!(offset_of!(DxgkArgCreateHwContext, private_driver_data_size) == 20);
const _: () = assert!(offset_of!(DxgkArgCreateHwContext, p_private_driver_data) == 24);
const _: () = assert!(offset_of!(DxgkArgCreateHwContext, context_info_flags) == 32);
const _: () = assert!(offset_of!(DxgkArgCreateHwContext, _pad) == 36);

unsafe extern "system" fn dxgk_ddi_create_hw_context(
    device: Pvoid,
    args: *mut DxgkArgCreateHwContext,
) -> NtStatusRaw {
    if device.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let dev = unsafe { &*device.cast::<WddmDeviceWrapper>() };
    if dev.adapter.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *dev.adapter };
    let arg = unsafe { &mut *args };
    let handle = {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        match ctx
            .wddm_state
            .create_context(dev.handle, arg.node_ordinal, arg.engine_affinity)
        {
            Ok(h) => h,
            Err(e) => return NtStatus::from_nv_status(e).raw(),
        }
    };
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<WddmContextWrapper>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.destroy_context(handle);
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    }
    unsafe {
        let cw = raw.cast::<WddmContextWrapper>();
        (*cw).adapter = dev.adapter;
        (*cw).handle = handle;
        (*cw).node_ordinal = arg.node_ordinal;
    }
    arg.h_hw_context = raw;
    klog::record(
        b"CrHwCtx",
        u64::from(handle),
        u64::from(arg.node_ordinal),
        u64::from(arg.flags),
        0,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_destroy_hw_context(h_hw_context: Pvoid) -> NtStatusRaw {
    if h_hw_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let cw = unsafe { &*h_hw_context.cast::<WddmContextWrapper>() };
    if !cw.adapter.is_null() {
        let ctx = unsafe { &mut *cw.adapter };
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let _ = ctx.wddm_state.destroy_context(cw.handle);
    }
    unsafe { ExFreePoolWithTag(h_hw_context, NVWIN_POOL_TAG) };
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_reset_hw_engine(adapter: Pvoid, args: Pvoid) -> NtStatusRaw {
    if adapter.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *adapter.cast::<WddmAdapterContext>() };
    let node_ordinal = unsafe { *args.cast::<u32>() };
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let _ = ctx.wddm_state.reset_from_timeout();
    klog::record(b"RstHwEng", u64::from(node_ordinal), 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_timings_from_vid_pn(
    _adapter: Pvoid,
    args: *mut DxgkArgSetTimingsFromVidPn,
) -> NtStatusRaw {
    if !args.is_null() {
        unsafe {
            let arg = &*args;
            klog::record(
                b"SetTimingsFromVidPn",
                arg.h_functional_vid_pn as u64,
                arg.path_count as u64,
                arg.p_set_timing_path_info as u64,
                0,
            );
        }
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_target_gamma(
    _adapter: Pvoid,
    args: *mut DxgkArgSetTargetGamma,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let target_id = unsafe { (*args).target_id };
    let ramp_type = unsafe { (*args).gamma_ramp.ramp_type };
    klog::record(b"GammaTgt", target_id as u64, ramp_type as u64, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_target_content_type(
    _adapter: Pvoid,
    args: *const DxgkArgSetTargetContentType,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    unsafe {
        klog::record(
            b"SetTargetContentType",
            (*args).target_id as u64,
            (*args).content_type as u64,
            0,
            0,
        );
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_target_analog_copy_protection(
    _adapter: Pvoid,
    args: *const DxgkArgSetTargetAnalogCopyProtection,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    unsafe {
        klog::record(
            b"SetTargetAnalogCP",
            (*args).target_id as u64,
            (*args).copy_protection_type as u64,
            0,
            0,
        );
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_target_adjusted_colorimetry(
    _adapter: Pvoid,
    _target_id: u32,
    _adjusted_colorimetry: u32,
) -> NtStatusRaw {
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_display_detect_control(
    _adapter: Pvoid,
    args: *const DxgkArgDisplayDetectControl,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    unsafe {
        klog::record(
            b"DisplayDetectControl",
            (*args).target_id as u64,
            (*args).detect_type as u64,
            0,
            0,
        );
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_query_connection_change(
    _adapter: Pvoid,
    args: *mut DxgkArgQueryConnectionChange,
) -> NtStatusRaw {
    if !args.is_null() {
        unsafe {
            let arg = &mut *args;
            // Zero out the connection change struct (no pending connection changes)
            arg.connection_change.connection_change_id = 0;
            arg.connection_change.target_id = 0;
            arg.connection_change.base_target_type = 0;
            arg.connection_change.new_target_id = 0;
            arg.connection_change._pad = 0;
            klog::record(b"QueryConnChange", 0, 0, 0, 0);
        }
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_exchange_pre_start_info(
    _adapter: Pvoid,
    args: *mut DxgkPreStartInfo,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    unsafe {
        let info = &mut *args;
        klog::record(
            b"ExchangePreStartInfo",
            info.input as u64,
            info.output as u64,
            0,
            0,
        );
        // Zero output fields (no boot display support, no UEFI framebuffer access)
        info.output = 0;
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_calibrate_gpu_clock(
    adapter: Pvoid,
    _node_ordinal: u32,
    _engine_ordinal: u32,
    clock_data: *mut DxgkGpuClockData,
) -> NtStatusRaw {
    if adapter.is_null() || clock_data.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    use nv_win_core::gpu::MmioAccess;
    let ctx = unsafe { &*adapter.cast::<WddmAdapterContext>() };
    // Read real 64-bit GPU PTIMER nanosecond counter (NV_PTIMER_TIME_1 0x9410 / TIME_0 0x9400).
    let hi = u64::from(ctx.bar0_map.read32(0x9410));
    let lo = u64::from(ctx.bar0_map.read32(0x9400));
    let gpu_ns = (hi << 32) | lo;
    let out = unsafe { &mut *clock_data };
    // DXGK_GPUCLOCKDATA: GpuFrequency@0, GpuClockCounter@8, CpuClockCounter@16, Flags@24
    out.gpu_frequency = 1_500_000_000; // Estimate: 1.5 GHz
    out.gpu_clock_counter = gpu_ns;
    out.cpu_clock_counter = gpu_ns;
    out.flags.value = 0;
    klog::record(
        b"CGC!",
        out.gpu_frequency,
        out.gpu_clock_counter,
        out.cpu_clock_counter,
        0,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_check_multi_plane_overlay_support2(
    _adapter: Pvoid,
    args: *const DxgkArgCheckMultiPlaneOverlaySupport2,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"MPO2",
        a.plane_count as u64,
        a.supported as u64,
        a.return_info.raw as u64,
        0,
    );
    // Report supported=0 (no MPO2 planes), return_info=0 (no failing plane).
    let out = unsafe { &mut *(args as *mut DxgkArgCheckMultiPlaneOverlaySupport2) };
    out.supported = 0;
    out.return_info.raw = 0;
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_check_multi_plane_overlay_support(
    _adapter: Pvoid,
    args: *const DxgkArgCheckMultiPlaneOverlaySupport,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"MPO1",
        a.plane_count as u64,
        a.supported as u64,
        a.return_info.raw as u64,
        0,
    );
    // Report supported=0 (no MPO planes), return_info=0 (no failing plane).
    let out = unsafe { &mut *(args as *mut DxgkArgCheckMultiPlaneOverlaySupport) };
    out.supported = 0;
    out.return_info.raw = 0;
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_stable_power_state(
    _adapter: Pvoid,
    args: *mut DxgkArgSetStablePowerState,
) {
    let enabled = if args.is_null() {
        0
    } else {
        unsafe { (*args).enabled }
    };
    klog::record(b"SPS!", enabled as u64, 0, 0, 0);
}

unsafe extern "system" fn dxgk_ddi_stop_capture(
    _adapter: Pvoid,
    args: *const DxgkArgStopCapture,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(b"STPC", a.h_allocation as u64, 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_switch_to_hw_context_list(
    _adapter: Pvoid,
    args: *const DxgkArgSwitchToHwContextList,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"SWTC",
        a.h_hw_context_first as u64,
        a.h_hw_context_second as u64,
        a.node_ordinal as u64,
        a.engine_ordinal as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_create_periodic_frame_notification(
    _adapter: Pvoid,
    args: *const DxgkArgCreatePeriodicFrameNotification,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"CPFN",
        a.h_adapter as u64,
        a.vid_pn_target_id as u64,
        a.time,
        a.notification_id as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_destroy_periodic_frame_notification(
    _adapter: Pvoid,
    args: *const DxgkArgDestroyPeriodicFrameNotification,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(b"DPFN", a.h_notification as u64, a.h_adapter as u64, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_create_overlay(
    _adapter: Pvoid,
    args: *mut DxgkArgCreateOverlay,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &mut *args };
    klog::record(
        b"CRLO",
        a.vid_pn_source_id as u64,
        a.overlay_info.h_allocation as u64,
        a.h_overlay as u64,
        0,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_render_gdi(
    _adapter: Pvoid,
    args: *const DxgkArgRenderGdi,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"RNDG",
        a.p_command as u64,
        a.command_length as u64,
        a.p_dma_buffer as u64,
        a.dma_size as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_video_protected_region(
    _adapter: Pvoid,
    args: *const DxgkArgSetVideoProtectedRegion,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"SVPR",
        a.physical_adapter_index as u64,
        a.segment_index as u64,
        a.vpr_index as u64,
        a.new_start_offset as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_power_p_state(
    _adapter: Pvoid,
    _component_index: u32,
    _requested_p_state: u32,
) -> NtStatusRaw {
    klog::record(
        b"PPS",
        _component_index as u64,
        _requested_p_state as u64,
        0,
        0,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_power_component_f_state(
    _adapter: Pvoid,
    _component_index: u32,
    _f_state: u32,
) -> NtStatusRaw {
    klog::record(b"PCFS", _component_index as u64, _f_state as u64, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_format_history_buffer(
    _adapter: Pvoid,
    args: *const DxgkArgFormatHistoryBuffer,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"FMTB",
        a.p_history_buffer as u64,
        a.history_buffer_size as u64,
        a.formatted_buffer_size as u64,
        a.num_timestamps as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_check_multi_plane_overlay_support3(
    _adapter: Pvoid,
    args: *const DxgkArgCheckMultiPlaneOverlaySupport3,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"MPO3",
        a.plane_count as u64,
        a.post_composition_count as u64,
        a.supported as u64,
        0,
    );
    let out = unsafe { &mut *(args as *mut DxgkArgCheckMultiPlaneOverlaySupport3) };
    out.supported = 0;
    let out = unsafe { &mut *(args as *mut DxgkArgCheckMultiPlaneOverlaySupport3) };
    out.supported = 0;
    out.return_info.raw = 0;
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_vid_pn_mpo(
    _adapter: Pvoid,
    args: *const DxgkArgSetVidPnSourceAddressMpo,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"SMPO",
        a.vid_pn_source_id as u64,
        a.plane_count as u64,
        a.p_planes as u64,
        a.duration as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_vid_pn_mpo2(
    _adapter: Pvoid,
    args: *const DxgkArgSetVidPnSourceAddressMpo2,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"SMPO",
        a.vid_pn_source_id as u64,
        a.plane_count as u64,
        a.p_planes as u64,
        a.duration as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_post_mpo_present(
    _adapter: Pvoid,
    args: *const DxgkArgPostMultiPlaneOverlayPresent,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"PMPO",
        a.vid_pn_target_id as u64,
        a.physical_adapter_mask as u64,
        a.layer_index as u64,
        a.present_id,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_validate_update_alloc_property(
    _adapter: Pvoid,
    args: *const DxgkArgValidateUpdateAllocationProperty,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"VUAP",
        a.h_allocation as u64,
        a.supported_segment_set as u64,
        a.preferred_segment as u64,
        a.flags as u64,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_power_runtime_set_device_handle(
    _adapter: Pvoid,
    _po_device_handle: Pvoid,
) -> NtStatusRaw {
    klog::record(b"PRDH", 0, 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_control_mode_behavior(
    _adapter: Pvoid,
    args: *mut DxgkArgControlModeBehavior,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"CMBH",
        a.request.value as u64,
        a.satisfied.value as u64,
        a.not_satisfied.value as u64,
        0,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_update_monitor_link_info(
    _adapter: Pvoid,
    args: *mut DxgkArgUpdateMonitorLinkInfo,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &*args };
    klog::record(
        b"UMLI",
        a.video_present_target_id as u64,
        a.monitor_link_info.usage_hints.value as u64,
        a.monitor_link_info.capabilities.value as u64,
        a.monitor_link_info.dithering_support.value as u64,
    );
    NtStatus::SUCCESS.raw()
}
