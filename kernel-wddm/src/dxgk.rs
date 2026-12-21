//! WDDM display miniport DDI (`displib!DxgkInitialize` + `DRIVER_INITIALIZATION_DATA` + `DxgkDdi*`).
//!
//! Registration uses WDDM 2.6. The allocation includes later slots so its layout
//! can be checked against the full WDK 10.0.28000.0 table as well.

#[path = "dxgk/allocation.rs"]
mod allocation;
#[path = "dxgk/clock.rs"]
mod clock;
#[path = "dxgk/page_table.rs"]
mod page_table;
#[path = "dxgk/paging_sync.rs"]
mod paging_sync;
#[path = "dxgk/poller.rs"]
mod poller;

#[path = "cpu_sample.rs"]
mod cpu_sample;

use crate::admin::{
    clear_active_adapter_ctx, destroy_admin_device, ensure_admin_device_created,
    hook_major_functions, set_active_adapter_ctx,
};
use core::sync::atomic::{AtomicU32, Ordering};

#[path = "boot_registry.rs"]
pub mod boot_registry;
#[path = "driver_settings.rs"]
mod driver_settings;
#[path = "rm_pool.rs"]
pub(crate) mod rm_pool;

static LIVE_ADAPTER_COUNT: AtomicU32 = AtomicU32::new(0);

pub(crate) struct GspLockGuard<'a> {
    lock: &'a AtomicU32,
}
impl<'a> GspLockGuard<'a> {
    fn try_acquire(lock: &'a AtomicU32) -> Option<Self> {
        lock.compare_exchange(0, 1, Ordering::Acquire, Ordering::Relaxed)
            .ok()
            .map(|_| Self { lock })
    }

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
    KeWaitForSingleObject, MmGetPhysicalAddress, NtStatusRaw, ObfDereferenceObject,
    PsTerminateSystemThread, Pvoid, RtlInitUnicodeString, UnicodeString, DPFLTR_ERROR_LEVEL,
    DPFLTR_IHVVIDEO_ID, NVWIN_POOL_TAG, POOL_FLAG_NON_PAGED,
};
use crate::pci::{resources::DeviceResources, MappedBar0};
use crate::sync::SpinLock;
use core::ffi::c_void;
use core::mem::{offset_of, size_of};
use core::sync::atomic::AtomicBool;
use nv_win_abi::wddm::{
    is_supported_dxgk_interface_version, QueryAdapterInfoType,
    DRIVER_INITIALIZATION_DATA_SIZE_WDDM3_2, DXGKDDI_INTERFACE_VERSION_WDDM2_0,
    IOCTL_DXGK_INITIALIZE_V1, IOCTL_DXGK_INITIALIZE_V2, UMDRIVERPRIVATE_COMPACT_SIZE,
    UMDRIVERPRIVATE_SIZE_582, UMDRIVERPRIVATE_SIZE_621,
};
use nv_win_abi::NtStatus;
use nv_win_core::gpu::chip_arch::ArchFamily;
use nv_win_core::gpu::display::dcb::{parse_edid_detailed_timings, EdidTiming};
use nv_win_core::gpu::display::{DisplayEngine, DisplayMode};
use nv_win_core::gpu::GpuAdapter;
use nv_win_core::gpu::MmioAccess;
use nv_win_core::mmu::process::{Reservation, ReservationPolicy};
use nv_win_core::mmu::{update::Entry as DxgkPte, Aperture};
use nv_win_core::paging;
use nv_win_core::rmapi::{
    dispatch_escape, fill_driver_caps_for_model, fill_gpu_mmu_caps, fill_node_metadata,
    fill_page_table_level_desc, fill_query_segment4_header, fill_segment_descriptor4, RmServer,
};
use nv_win_core::scheduler::{self, Observation, Preemption};
use nv_win_core::segments;
use nv_win_core::wddm_state::publication::{Access, Publication};
use nv_win_core::wddm_state::{gp_lane, reserve_gp_sequence, GpContext, GP_CHANNELS, GP_LANES};
use nv_win_core::wddm_state::{preempt_ready, scheduler_node, WddmAllocationDesc, WddmState};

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
    // The largest union arm occupies 64 bytes. VidSch can copy the
    // entire notification, including Flags at +0x48 and the final padding.
    pub payload_tail: [u64; 6],
    pub flags: u32,
    pub _pad2: u32,
}

const _: () = {
    assert!(size_of::<DxgkArgCbNotifyInterruptData>() == 0x50);
    assert!(offset_of!(DxgkArgCbNotifyInterruptData, _pad1) == 0x14);
    assert!(offset_of!(DxgkArgCbNotifyInterruptData, flags) == 0x48);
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
        Option<unsafe extern "system" fn(Handle, *mut DxgkArgCbNotifyInterruptData)>,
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

type ReserveRange = unsafe extern "system" fn(Handle, *mut Reservation) -> NtStatusRaw;

// 1400a998e. The original prefix remains valid on a shorter interface.
// Read only this trailing function pointer, after version and size checks.
#[repr(C)]
struct DxgkInterfaceV2 {
    prefix: DxgkInterface,
    intervening: [Pvoid; 15],
    reserve: Option<ReserveRange>,
}
const _: () = {
    assert!(size_of::<DxgkInterface>() == 0xa0);
    assert!(offset_of!(DxgkInterfaceV2, reserve) == 0x118);
    assert!(size_of::<DxgkInterfaceV2>() == 0x120);
};

impl DxgkInterface {
    unsafe fn reserve_callback(interface: *const Self) -> Option<ReserveRange> {
        let prefix = unsafe { &*interface };
        if prefix.version < DXGKDDI_INTERFACE_VERSION_WDDM2_0
            || (prefix.size as usize) < size_of::<DxgkInterfaceV2>()
        {
            return None;
        }
        unsafe { (*interface.cast::<DxgkInterfaceV2>()).reserve }
    }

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

/// Adapter dispatch FIFO. A preemption uses only its tag, ticket and
/// four argument words. Submissions own decoded spans until dispatch.
#[repr(C)]
#[derive(Copy, Clone)]
pub struct PendingD3dSub {
    preempt_ticket: u64,
    // Original device identity before any effective context redirect.
    original_device: usize,
    preempt_flags: u32,
    ticket: u32,
    pub sequence: u32,
    pub lane: u8,
    pub indexed: bool,
    pub ch: u32,
    pub node_ord: u32,
    pub eng_ord: u32,
    pub fence_id: u32,
    pub gp_va: u64,
    pub gp_count: u32,
    pub sub_n: u8,
    pub pre_n: u16,
    kind: u8,
    legacy: bool,
    pub sub_counts: [u32; GP_CHANNELS],
    pub sub_offsets: [u32; GP_CHANNELS],
    pub pre_gp: [u64; paging::DESCRIPTORS],
}

/// Per-adapter kernel context allocated in NonPagedPool during `DxgkDdiAddDevice`.
#[repr(C)]
pub struct WddmAdapterContext {
    pub physical_device_object: *mut DeviceObject,
    pub dxgk_interface: DxgkInterface,
    reserve_range: Option<ReserveRange>,
    handles: allocation::Callbacks,
    allocations: allocation::Store,
    reservation_extra: u64,
    access: Access,
    // 1418A3C47. Adapter lifetime, independent of each StartDevice call.
    marked_objects: AtomicU32,
    dispatch_mutex: crate::sync::DispatchMutex,
    pub state_lock: SpinLock,
    pub bar0_map: MappedBar0,
    resources: DeviceResources,
    pci_bus: Option<crate::pci::bus::Bus>,
    pci_snapshot: crate::pci::bus::Snapshot,
    pub adapter_luid: u64,
    emulator: bool,
    emulator_clock: bool,
    clock_cache: nv_win_core::gpu::clock::Cache,
    clock_diagnostics: clock::Diagnostics,
    platform: crate::dma::policy::Platform,
    model: driver_settings::DeviceModel,
    vpr_setting: u8,
    preemption_settings: nv_win_core::settings::PreemptionSettings,
    preemption_caps: scheduler::capabilities::Capabilities,
    pub bar1_pa: u64,
    pub bar1_size: u64,
    // Reserved under state_lock across physical and virtual submission.
    gp_sequences: [u32; GP_LANES],
    // Nonpaged. Its all-zero representation denotes no outstanding builds.
    paging_batches: paging::Batches<256>,
    paging_events: paging_sync::Events,
    // 14194aae0. The cleared pool initializes counters and stops to zero.
    paging_mutex: crate::sync::DispatchMutex,
    paging_counts: paging::manager::Counts,
    paging_stops: paging::manager::Stops,
    tracking: [scheduler::Tracking; GP_LANES],
    pub d3d_q: [PendingD3dSub; scheduler::DISPATCH_SLOTS],
    pub d3d_q_head: AtomicU32,
    pub d3d_q_tail: AtomicU32,
    pub gsp_session: *mut GspRuntimeSession,
    pub hw_exec: *mut HwExecManager,
    poller: poller::Worker,
    pub gsp_lock: AtomicU32,
    // Owned by this adapter. gp_lane uses 8 * NodeOrdinal + EngineOrdinal.
    lanes: [SchedulerLane; GP_LANES],
    dpc: scheduler::dpc::Delivery,
    pub adapter: GpuAdapter,
    pub rm_server: RmServer,
    device_group: rm_pool::DeviceGroup,
    pub wddm_state: WddmState,
    pub display: DisplayEngine,
}

/// NonPagedPool wrapper handed back to `dxgkrnl` as `hDevice` from `DxgkDdiCreateDevice`.
#[repr(C)]
struct WddmDeviceWrapper {
    adapter: *mut WddmAdapterContext,
    handle: u32,
    opens: allocation::Device,
}

/// NonPagedPool wrapper handed back to `dxgkrnl` as `hContext` from `DxgkDdiCreateContext`.
#[repr(C)]
struct WddmContextWrapper {
    device: usize,
    factory: nv_win_core::wddm_state::context::Factory,
    policy: nv_win_core::wddm_state::context::Policy,
    adapter: *mut WddmAdapterContext,
    handle: u32,
    node_ordinal: u32,
    physical_adapter: u32,
}

/// NonPagedPool wrapper handed back to `dxgkrnl` as `hKmdProcess` from `DxgkDdiCreateProcess`.
#[repr(C)]
struct WddmProcessWrapper {
    adapter: *mut WddmAdapterContext,
    handle: u32,
}

/// NonPagedPool wrapper handed back to `dxgkrnl` as `hHwQueue` from `DxgkDdiCreateHwQueue`.
#[repr(C)]
struct WddmHwQueueWrapper {
    adapter: *mut WddmAdapterContext,
    handle: u32,
    fence_mode: nv_win_core::scheduler::monitored_fence::Mode,
}

/// Subset of WDDM `DXGK_START_INFO` handed to `DxgkDdiStartDevice`.
#[repr(C)]
pub struct DxgkStartInfo {
    pub required_dma_queue_entry: u32,
    pub adapter_guid: [u8; 16],
    pub adapter_luid_low: u32,
    pub adapter_luid_high: i32,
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
    pub h_kmd_process_handle: Pvoid,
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
    pub pasid: u32,
    pub _pad1: u32,
    pub h_kmd_process: Pvoid,
}
const _: () = {
    assert!(offset_of!(DxgkArgCreateDevice, h_kmd_process) == 0x18);
    assert!(size_of::<DxgkArgCreateDevice>() == 0x20);
};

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

/// WDDM `DXGKARG_QUERYCURRENTFENCE` (12 bytes: `CurrentFence` u32 [out]
/// `+0x00`, `NodeOrdinal` u32 [in] `+0x04`, `EngineOrdinal` u32 [in] `+0x08`).
#[repr(C)]
pub struct DxgkArgQueryCurrentFence {
    pub current_fence: u32,
    pub node_ordinal: u32,
    pub engine_ordinal: u32,
}

const _: () = assert!(size_of::<DxgkArgQueryCurrentFence>() == 12);
const _: () = assert!(offset_of!(DxgkArgQueryCurrentFence, current_fence) == 0);
const _: () = assert!(offset_of!(DxgkArgQueryCurrentFence, node_ordinal) == 4);
const _: () = assert!(offset_of!(DxgkArgQueryCurrentFence, engine_ordinal) == 8);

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

/// WDDM `DXGKARG_QUERYDEPENDENTENGINEGROUP` (16 bytes): the node and engine
/// whose dependent node ordinal mask is requested, and the `ULONGLONG` mask
/// the miniport fills in at `+0x08` (a bit set for each node the engine
/// depends on).
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct DxgkArgQueryDependentEngineGroup {
    pub node_ordinal: u32,
    pub engine_ordinal: u32,
    pub dependent_node_ordinal_mask: u64,
}

const _: () = assert!(size_of::<DxgkArgQueryDependentEngineGroup>() == 16);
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
    pub physical_adapter_index: u32,
}

const _: () = assert!(size_of::<DxgkArgGetStandardAllocationDriverData>() == 48);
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
    ) == 44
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
    pub num_pasid: u32,
    pub pasids: *const u32,
    pub vm_worker: Pvoid,
    pub process_name_length: u32,
    pub process_name: *const u16,
}
const _: () = {
    assert!(size_of::<DxgkArgCreateProcess>() == 0x38);
    assert!(offset_of!(DxgkArgCreateProcess, h_kmd_process) == 8);
    assert!(offset_of!(DxgkArgCreateProcess, flags) == 0x10);
    assert!(offset_of!(DxgkArgCreateProcess, num_pasid) == 0x14);
    assert!(offset_of!(DxgkArgCreateProcess, pasids) == 0x18);
    assert!(offset_of!(DxgkArgCreateProcess, vm_worker) == 0x20);
    assert!(offset_of!(DxgkArgCreateProcess, process_name_length) == 0x28);
    assert!(offset_of!(DxgkArgCreateProcess, process_name) == 0x30);
};

/// WDDM `DXGKARG_GETROOTPAGETABLESIZE` (`+0x00`: `NumberOfPte` in/out, `+0x04`: `PhysicalAdapterIndex`).
#[repr(C)]
pub struct DxgkArgGetRootPageTableSize {
    pub number_of_pte: u32,
    pub physical_adapter_index: u32,
}

const _: () = {
    assert!(size_of::<DxgkArgGetRootPageTableSize>() == 8);
    assert!(offset_of!(DxgkArgGetRootPageTableSize, number_of_pte) == 0);
    assert!(offset_of!(DxgkArgGetRootPageTableSize, physical_adapter_index) == 4);
};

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

/// WDDM 2.6 map input. The two page arrays use different index widths.
#[repr(C)]
pub struct DxgkArgMapCpuHostAperture {
    pub h_allocation: Pvoid,
    pub segment_id: u16,
    pub physical_adapter_index: u16,
    pub _pad: u32,
    pub number_of_pages: u64,
    pub p_cpu_host_aperture_pages: *const u32,
    pub p_memory_segment_pages: *const u64,
}

#[repr(C)]
pub struct DxgkArgUnmapCpuHostAperture {
    pub number_of_pages: u64,
    pub p_cpu_host_aperture_pages: *const u32,
    pub segment_id: u16,
    pub physical_adapter_index: u16,
    pub _pad: u32,
}

const _: () = {
    assert!(size_of::<DxgkArgMapCpuHostAperture>() == 0x28);
    assert!(offset_of!(DxgkArgMapCpuHostAperture, segment_id) == 0x08);
    assert!(offset_of!(DxgkArgMapCpuHostAperture, physical_adapter_index) == 0x0a);
    assert!(offset_of!(DxgkArgMapCpuHostAperture, number_of_pages) == 0x10);
    assert!(offset_of!(DxgkArgMapCpuHostAperture, p_cpu_host_aperture_pages) == 0x18);
    assert!(offset_of!(DxgkArgMapCpuHostAperture, p_memory_segment_pages) == 0x20);
    assert!(size_of::<DxgkArgUnmapCpuHostAperture>() == 0x18);
    assert!(offset_of!(DxgkArgUnmapCpuHostAperture, number_of_pages) == 0x00);
    assert!(offset_of!(DxgkArgUnmapCpuHostAperture, p_cpu_host_aperture_pages) == 0x08);
    assert!(offset_of!(DxgkArgUnmapCpuHostAperture, segment_id) == 0x10);
    assert!(offset_of!(DxgkArgUnmapCpuHostAperture, physical_adapter_index) == 0x12);
};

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
    assert!(core::mem::offset_of!(DxgkAllocationInfo, p_allocation_usage_hint) == 0x48);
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

/// Exact x64 WDK `DXGKARG_OPENALLOCATION` (`0x38` B).
#[repr(C)]
pub struct DxgkArgOpenAllocation {
    pub num_allocations: u32,
    pub _pad0: u32,
    pub p_open_allocation: *mut DxgkOpenAllocationInfo,
    pub p_private_driver_data: Pvoid,
    pub private_driver_size: u32,
    pub flags: u32,
    pub subresource_index: u32,
    pub _pad1: u32,
    pub subresource_offset: usize,
    pub pitch: u32,
    pub _pad2: u32,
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
    assert!(size_of::<DxgkArgOpenAllocation>() == 0x38);
    assert!(core::mem::offset_of!(DxgkArgOpenAllocation, subresource_index) == 0x20);
    assert!(core::mem::offset_of!(DxgkArgOpenAllocation, subresource_offset) == 0x28);
    assert!(core::mem::offset_of!(DxgkArgOpenAllocation, pitch) == 0x30);
    assert!(core::mem::offset_of!(DxgkArgCloseAllocation, p_open_handle_list) == 0x08);
    assert!(size_of::<DxgkArgCloseAllocation>() == 0x10);
};

/// WDDM `DXGKARG_DESCRIBEALLOCATION` (48 B): hAllocation, Width, Height, Format, MultisampleMethod (8B union: SampleCount/Quality), RefreshRate, PrivateDriverFormatAttribute, Flags, Rotation.
#[repr(C)]
pub struct DxgkArgDescribeAllocation {
    pub h_allocation: Pvoid,
    pub width: u32,
    pub height: u32,
    pub format: u32,
    pub multisample_method: [u32; 2],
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
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, refresh_rate) == 28);
    assert!(
        core::mem::offset_of!(DxgkArgDescribeAllocation, private_driver_format_attribute) == 36
    );
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, flags) == 40);
    assert!(core::mem::offset_of!(DxgkArgDescribeAllocation, rotation) == 44);
};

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
    assert!(offset_of!(DxgkArgBuildPagingBuffer, h_system_context) == 0x128);
    assert!(offset_of!(DxgkArgBuildPagingBuffer, dma_buffer_gpu_va) == 0x130);
    assert!(offset_of!(DxgkArgBuildPagingBuffer, dma_buffer_write_offset) == 0x138);
    assert!(offset_of!(DxgkBuildPagingFillVirtual, destination_virtual_address) == 0x20);
    assert!(offset_of!(DxgkBuildPagingTransferVirtual, transfer_direction) == 0x30);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, page_table_address_lo) == 0x10);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, p_page_table_entries) == 0x20);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, start_index) == 0x28);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, flags) == 0x34);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, h_process) == 0x48);
    assert!(offset_of!(DxgkBuildPagingUpdatePageTable, update_mode) == 0x50);
    assert!(size_of::<DxgkBuildPagingUpdatePageTable>() == 0x68);
};

/// DXGKARG_CREATEHWQUEUE in WDK 10.0.28000.0. The native progress
/// handle is unused by this miniport.
#[repr(C)]
pub struct DxgkArgCreateHwQueue {
    pub h_hw_queue: Pvoid,
    pub flags: u32,
    pub private_driver_data_size: u32,
    pub p_private_driver_data: Pvoid,
    pub h_hw_queue_progress_fence: u32,
    pub _pad: u32,
    pub hw_queue_progress_fence_cpu_va: Pvoid,
    pub hw_queue_progress_fence_gpu_va: u64,
    pub h_hw_queue_native_progress_fence: Pvoid,
}

/// WDK d3dkmddi.h DXGKARG_SUBMITCOMMANDTOHWQUEUE. The 64-bit progress
/// value precedes the DMA address (621.47, 0x140e617ed and 0x140e617fa).
#[repr(C)]
pub struct DxgkArgSubmitCommandToHwQueue {
    pub h_hw_queue: Pvoid,
    pub hw_queue_progress_fence_id: u64,
    pub dma_buffer_virtual_address: u64,
    pub dma_buffer_size: u32,
    pub dma_buffer_private_data_size: u32,
    pub dma_buffer_private_data: Pvoid,
    pub flags: u32,
    pub _pad: u32,
    pub hw_queue_progress_fence_gpu_va: u64,
    pub hw_queue_progress_fence_cpu_va: Pvoid,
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

/// Full `0x608`-byte (1,544-byte) `DRIVER_INITIALIZATION_DATA` verified from
/// `621.47` `nvlddmkm.sys` (`0x1461f0563`, `0x1461f2e10`, `0x1461f3f70`).
///
/// Allocated in NonPagedPool during `DriverEntry` to keep kernel stack frames well below 1,024 bytes.
#[repr(C)]
pub struct DriverInitializationData {
    /// Interface version registered by init_in_place.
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
    pub dxgk_ddi_notify_acpi_event:
        Option<unsafe extern "system" fn(Pvoid, u32, u32, Pvoid, *mut u32) -> NtStatusRaw>,
    /// `+0x068` (slot 13): `DxgkDdiResetDevice` (non-paged)
    pub dxgk_ddi_reset_device: Option<unsafe extern "system" fn(Pvoid)>,
    /// `+0x070` (slot 14): `DxgkDdiUnload`
    pub dxgk_ddi_unload: Option<unsafe extern "system" fn()>,
    /// `+0x078..+0x080`: `QueryInterface`, `ControlEtwLogging` (2 slots)
    pub dxgk_ddi_query_interface: Option<unsafe extern "system" fn(Pvoid, Pvoid) -> NtStatusRaw>,
    pub dxgk_ddi_control_etw_logging: Option<unsafe extern "system" fn(u8, u32, u8)>,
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
    /// `+0x1e0` (slot 60): `DxgkDdiLinkDevice` (WDDM 1.1, opaque)
    pub dxgk_ddi_link_device: Pvoid,
    /// `+0x1e8` (slot 61): `DxgkDdiSetDisplayPrivateDriverFormat` (WDDM 1.1, opaque)
    pub dxgk_ddi_set_display_private_driver_format: Pvoid,
    /// `+0x1f0` (slot 62): `DxgkDdiDescribePageTable` (WDDM 1.1, opaque)
    pub dxgk_ddi_describe_page_table: Pvoid,
    /// `+0x1f8` (slot 63): `DxgkDdiUpdatePageTable` (WDDM 1.1, opaque)
    pub dxgk_ddi_update_page_table: Pvoid,
    /// `+0x200` (slot 64): `DxgkDdiUpdatePageDirectory` (WDDM 1.1, opaque)
    pub dxgk_ddi_update_page_directory: Pvoid,
    /// `+0x208` (slot 65): `DxgkDdiMovePageDirectory` (WDDM 1.1, opaque)
    pub dxgk_ddi_move_page_directory: Pvoid,
    /// `+0x210` (slot 66): `DxgkDdiSubmitRender` (WDDM 1.1, opaque)
    pub dxgk_ddi_submit_render: Pvoid,
    /// `+0x218` (slot 67): `DxgkDdiCreateAllocation2` (WDDM 1.1, opaque)
    pub dxgk_ddi_create_allocation2: Pvoid,
    /// `+0x220` (slot 68): `DxgkDdiRenderKm` (WDDM 1.1, same sig as DxgkDdiRender)
    pub dxgk_ddi_render_km:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgRender) -> NtStatusRaw>,
    /// `+0x228` (slot 69): Reserved (WDDM 1.1)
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
    pub dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay: Option<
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
    pub dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay_2: Option<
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
    pub dxgk_ddi_post_multi_plane_overlay_present: Option<
        unsafe extern "system" fn(Pvoid, *const DxgkArgPostMultiPlaneOverlayPresent) -> NtStatusRaw,
    >,
    /// `+0x358` (slot 107): `DxgkDdiValidateUpdateAllocationProperty`
    pub dxgk_ddi_validate_update_allocation_property: Option<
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
        Option<unsafe extern "system" fn(Pvoid, u32, Pvoid) -> NtStatusRaw>,
    /// `+0x3e0` (slot 124): `DxgkDdiDisplayDetectControl`
    pub dxgk_ddi_display_detect_control:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgDisplayDetectControl) -> NtStatusRaw>,
    /// `+0x3e8` (slot 125): `DxgkDdiQueryConnectionChange`
    pub dxgk_ddi_query_connection_change:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgQueryConnectionChange) -> NtStatusRaw>,
    /// `+0x3f0` (slot 126): `DxgkDdiExchangePreStartInfo`
    pub dxgk_ddi_exchange_pre_start_info:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkPreStartInfo) -> NtStatusRaw>,
    /// `+0x3f8` (slot 127): `DxgkDdiGetMultiPlaneOverlayCaps`
    pub dxgk_ddi_get_multi_plane_overlay_caps:
        Option<unsafe extern "system" fn(Pvoid, Pvoid) -> NtStatusRaw>,
    /// `+0x400` (slot 128): `DxgkDdiGetPostCompositionCaps`
    pub dxgk_ddi_get_post_composition_caps:
        Option<unsafe extern "system" fn(Pvoid, Pvoid) -> NtStatusRaw>,
    pub _reserved_408_480: [Pvoid; 15],
    /// `+0x480` (slot 144): `DxgkDdiSignalMonitoredFence` (WDK `dispmprt.h`, non-paged)
    pub dxgk_ddi_signal_monitored_fence:
        Option<unsafe extern "system" fn(Pvoid, *mut DxgkArgSignalMonitoredFence) -> NtStatusRaw>,
    /// `+0x488` (slot 145): `DxgkDdiPresentToHwQueue` (WDK `dispmprt.h`)
    pub dxgk_ddi_present_to_hw_queue:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgPresent) -> NtStatusRaw>,
    /// `+0x490..+0x4b8`: WDDM 2.5/2.6 slots (5 slots)
    pub _reserved_490_4b8: [Pvoid; 5],
    /// `+0x4b8` (slot 151): `DxgkDdiCollectDiagInfo` (WDDM 2.5+)
    pub dxgk_ddi_collect_diagnostic_info:
        Option<unsafe extern "system" fn(Pvoid, Pvoid) -> NtStatusRaw>,
    pub _reserved_4c0: Pvoid,
    /// `+0x4c8` (slot 153): `DxgkDdiControlInterrupt3`
    pub dxgk_ddi_control_interrupt3:
        Option<unsafe extern "system" fn(Pvoid, *const DxgkArgControlInterrupt3) -> NtStatusRaw>,
    pub _reserved_4d0_608: [Pvoid; 39],
}

// Compile-time layout proofs verified 1:1 against WDK 10.0.28000.0 `km\dispmprt.h`.
const _: () = {
    assert!(size_of::<DriverInitializationData>() == DRIVER_INITIALIZATION_DATA_SIZE_WDDM3_2);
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
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_notify_acpi_event) == 0x060);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_reset_device) == 0x068);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_unload) == 0x070);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_query_interface) == 0x078);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_control_etw_logging) == 0x080);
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
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_render_km) == 0x220);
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
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay
        ) == 0x288
    );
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
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay_2
        ) == 0x310
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_reserved1) == 0x318);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_reserved2) == 0x320);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_power_runtime_set_device_handle
        ) == 0x328
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_set_stable_power_state) == 0x330);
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
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_post_multi_plane_overlay_present
        ) == 0x350
    );
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_validate_update_allocation_property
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
    assert!(offset_of!(DxgkDeviceInfo, system_memory_size) == 0x28);
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_query_dependent_engine_group
        ) == 0x240
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_query_engine_status) == 0x248);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_reset_engine) == 0x250);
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
    assert!(
        offset_of!(
            DriverInitializationData,
            dxgk_ddi_get_multi_plane_overlay_caps
        ) == 0x3f8
    );
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_get_post_composition_caps) == 0x400);
    assert!(offset_of!(DriverInitializationData, dxgk_ddi_collect_diagnostic_info) == 0x4b8);
    assert!(size_of::<DxgkArgCreateHwQueue>() == 0x38);
    assert!(offset_of!(DxgkArgCreateHwQueue, h_hw_queue_native_progress_fence) == 0x30);
    assert!(offset_of!(DxgkArgCreateAllocation, flags) == 0x20);
    assert!(size_of::<DxgkArgCreateAllocation>() == 0x28);
    assert!(offset_of!(DxgkArgCreateHwQueue, flags) == 0x08);
    assert!(offset_of!(DxgkArgCreateHwQueue, private_driver_data_size) == 0x0c);
    assert!(offset_of!(DxgkArgCreateHwQueue, p_private_driver_data) == 0x10);
    assert!(offset_of!(DxgkArgCreateHwQueue, h_hw_queue_progress_fence) == 0x18);
    assert!(offset_of!(DxgkArgCreateHwQueue, hw_queue_progress_fence_cpu_va) == 0x20);
    assert!(offset_of!(DxgkArgCreateHwQueue, hw_queue_progress_fence_gpu_va) == 0x28);
    assert!(size_of::<DxgkArgSubmitCommandToHwQueue>() == 0x40);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, h_hw_queue) == 0x00);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, hw_queue_progress_fence_id) == 0x08);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, dma_buffer_virtual_address) == 0x10);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, dma_buffer_size) == 0x18);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, dma_buffer_private_data_size) == 0x1c);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, dma_buffer_private_data) == 0x20);
    assert!(offset_of!(DxgkArgSubmitCommandToHwQueue, flags) == 0x28);
    assert!(
        offset_of!(
            DxgkArgSubmitCommandToHwQueue,
            hw_queue_progress_fence_gpu_va
        ) == 0x30
    );
    assert!(
        offset_of!(
            DxgkArgSubmitCommandToHwQueue,
            hw_queue_progress_fence_cpu_va
        ) == 0x38
    );

    assert!(size_of::<DxgkStartInfo>() == 0x1c);
    assert!(offset_of!(DxgkStartInfo, adapter_luid_low) == 0x14);
    assert!(size_of::<DxgkArgEscape>() == 0x30);
    assert!(offset_of!(DxgkArgEscape, h_kmd_process_handle) == 0x28);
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

// The 621.01 negotiation table includes versions beyond the set of
// DDIs registered by this miniport. Use the actual registration as the
// upper bound until the higher-version contracts are implemented.
const REGISTERED_INTERFACE: u32 = nv_win_abi::wddm::DXGKDDI_INTERFACE_VERSION_WDDM2_6;

impl DriverInitializationData {
    /// Initializes a zeroed NonPagedPool `DriverInitializationData` in-place (zero stack footprint).
    pub unsafe fn init_in_place(dst: *mut Self) {
        unsafe {
            core::ptr::write_bytes(dst, 0, 1);
            let table = &mut *dst;
            table.version = REGISTERED_INTERFACE;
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
            // SchedulingCaps.CancelCommandAware is clear (0x4f). Stock
            // leaves slot 0x270 empty. CancelCommand carries byte ranges,
            // not node/engine ordinals or a submitted fence to retire.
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
            table.dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay =
                Some(dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay);
            table.dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay_2 =
                Some(dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay_2);
            table.dxgk_ddi_post_multi_plane_overlay_present =
                Some(dxgk_ddi_post_multi_plane_overlay_present);
            table.dxgk_ddi_validate_update_allocation_property =
                Some(dxgk_ddi_validate_update_allocation_property);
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
            table.dxgk_ddi_notify_acpi_event = Some(dxgk_ddi_notify_acpi_event);
            table.dxgk_ddi_query_interface = Some(dxgk_ddi_query_interface);
            table.dxgk_ddi_control_etw_logging = Some(dxgk_ddi_control_etw_logging);
            table.dxgk_ddi_collect_diagnostic_info = Some(dxgk_ddi_collect_diagnostic_info);
            table.dxgk_ddi_get_multi_plane_overlay_caps =
                Some(dxgk_ddi_get_multi_plane_overlay_caps);
            table.dxgk_ddi_get_post_composition_caps = Some(dxgk_ddi_get_post_composition_caps);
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
    if !driver_object.is_null() && !registry_path.is_null() {
        unsafe {
            // 1461E250E. A failed PCI survey precedes registry and WDDM
            // setup. It has no published device or driver handles.
            let status = crate::pci::bus::inventory::initialize();
            if status.raw() < 0 {
                return status;
            }
            driver_settings::init(driver_object, &*registry_path);
            if let Err(status) = boot_registry::publish(driver_object, &*registry_path) {
                return status;
            }
        }
    }
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<DriverInitializationData>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        unsafe { boot_registry::unpublish() };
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
    } else {
        unsafe { boot_registry::unpublish() };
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

    // 1418C3480. A single interface reference survives stop/start
    // and is released in RemoveDevice, after the last PCI user.
    let bus = match unsafe { crate::pci::bus::Bus::attach(physical_device_object) } {
        Ok(bus) => bus,
        Err(status) => {
            unsafe { ExFreePoolWithTag(raw, NVWIN_POOL_TAG) };
            return status.raw();
        }
    };
    let ctx = raw.cast::<WddmAdapterContext>();
    unsafe {
        core::ptr::write_bytes(ctx, 0, 1);
        (&raw mut (*ctx).device_group).write(rm_pool::DeviceGroup::default());
        let c = &mut *ctx;
        c.physical_device_object = physical_device_object;
        c.pci_bus = Some(bus);
        c.emulator = driver_settings::emulator();
        c.emulator_clock = driver_settings::emulator_clock();
        c.platform = driver_settings::platform();
        c.model = driver_settings::DeviceModel::default();
        c.vpr_setting = driver_settings::vpr_setting();
        c.preemption_settings = driver_settings::preemption();
        c.dxgk_interface = DxgkInterface::empty();
        c.state_lock = SpinLock::uninit();
        c.state_lock.init();
        c.dispatch_mutex.init();
        c.paging_mutex.init();
        c.paging_events.init();
        c.bar0_map = MappedBar0::unmapped();
        c.resources = DeviceResources::empty();
        c.bar1_pa = 0;
        c.bar1_size = 0;
        // Queue and per-engine records are zero-valid in the cleared pool.
        c.d3d_q_head = AtomicU32::new(0);
        c.d3d_q_tail = AtomicU32::new(0);
        c.marked_objects = AtomicU32::new(0);
        // Allocate runtime owners on StartDevice, including a restart
        // without another AddDevice. Cleared pool means no pending owner.
        c.adapter = GpuAdapter::new_added();
        rm_pool::initialize(&mut c.rm_server);
        c.wddm_state.init_zeroed();
        c.display.init_zeroed();
        *miniport_device_context = raw;
    }
    LIVE_ADAPTER_COUNT.fetch_add(1, Ordering::AcqRel);
    let admin_st = unsafe { ensure_admin_device_created() };
    klog::record(b"AddDevice", u64::from(admin_st.raw() as u32), 0, 0, 0);
    NtStatus::SUCCESS.raw()
}

const _: () = {
    assert!(size_of::<DxgkDeviceInfo>() == 0x50);
    assert!(core::mem::offset_of!(DxgkDeviceInfo, device_registry_path) == 0x10);
    assert!(core::mem::offset_of!(DxgkDeviceInfo, translated_resource_list) == 0x20);
};

/// 1419361F0. PASSIVE_LEVEL, exclusive StartDevice with a live
/// DXGKRNL_INTERFACE. Return the original successful callback status.
#[inline(never)]
unsafe fn capture_device_info(ctx: &mut WddmAdapterContext) -> NtStatusRaw {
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

    let Some(get_info) = ctx.dxgk_interface.dxgk_cb_get_device_information else {
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    };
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
    if let Err(err) = unsafe {
        ctx.resources.capture(
            dev_info.translated_resource_list,
            &dev_info.device_registry_path,
        )
    } {
        return err.raw();
    }
    ctx.rm_server.system_memory_bytes = dev_info.system_memory_size;
    st
}

/// 141938158 -> 141937530. PASSIVE_LEVEL after users have stopped,
/// including unwind of partial StartDevice initialization.
unsafe fn release_device_info(ctx: &mut WddmAdapterContext) {
    // 1400F6871/6886 and 1400F53FB/5402 withdraw the object before
    // releasing the group. Registration retirement is a later stage.
    ctx.rm_server.detach_gpu();
    ctx.device_group.end(&mut ctx.rm_server);
    unsafe {
        ctx.resources.release();
        ctx.bar0_map.unmap();
    }
    ctx.bar1_pa = 0;
    ctx.bar1_size = 0;
}

/// Fresh GB202 device. 140680460 takes the low revision byte and
/// two full IDs. The snapshot is the header read from this device's PDO.
/// 14019C180 reacquires the PCI token for STB separately from BAR discovery.
#[inline(never)]
fn boot_board(
    ctx: &WddmAdapterContext,
    platform: nv_win_core::rmapi::virtualization::Platform,
    device: nv_win_core::rmapi::virtualization::Device,
) -> crate::gsp_session::BootBoard {
    let mut record = nv_win_core::gpu::gsp_boot::request::PlatformRecord {
        selector: platform.hypervisor.map(|vendor| vendor as u32),
        stb: 0,
    };
    if device.passthrough {
        if let Some(bus) = &ctx.pci_bus {
            if let Some(head) = bus.config_word(0).and_then(|_| bus.capabilities()) {
                record.scan_stb(head, |off| bus.config_word(off));
            }
        }
    }
    let header = &ctx.pci_snapshot.config;
    let dword = |off: usize| {
        u32::from_le_bytes([
            header[off],
            header[off + 1],
            header[off + 2],
            header[off + 3],
        ])
    };
    crate::gsp_session::BootBoard {
        location: ctx.pci_snapshot.location(),
        identity: [dword(0), dword(0x2c), u32::from(header[8])],
        passthrough: device.passthrough,
        platform: record,
    }
}

/// PASSIVE_LEVEL. The caller serializes adapter start and stop.
/// 1400F648C → 1400F698F → 1400F3D75 → 14193A792. The session owns
/// boot retries. Only an initialized session can be published. A failed
/// start has no completion poller, published children or hardware contexts.
/// The caller holds the exclusive StartDevice lifecycle and a mapped BAR0.
#[inline(never)]
unsafe fn start_gsp(
    ctx: &mut WddmAdapterContext,
    boot: impl FnOnce(&mut GspRuntimeSession, &mut MappedBar0) -> Result<(), nv_win_abi::NvStatus>,
) -> Result<(), NtStatus> {
    use nv_win_abi::NvStatus;
    let result = match unsafe { ctx.gsp_session.as_mut() } {
        None => Err(NvStatus::INSUFFICIENT_RESOURCES),
        Some(session) if session.fsp_sent || session.ready => Err(NvStatus::STATE_IN_USE),
        Some(session) => boot(session, &mut ctx.bar0_map),
    };
    if let Err(cause) = result {
        // 1418B51E1 reads the mark count before unwinding. The adapter
        // count is distinct from the RM reason reported at 1400F698A.
        let status = if ctx.marked_objects.load(Ordering::Acquire) != 0 {
            NtStatus::UNSUCCESSFUL
        } else {
            NtStatus::INSUFFICIENT_RESOURCES
        };
        klog::record(
            b"GspFail",
            u64::from(cause.0),
            u64::from(status.raw() as u32),
            0,
            0,
        );
        ctx.access.unbind();
        ctx.adapter.stop();
        // Never reclaim memory still exposed to the device here. The
        // session survives the failed start and owns any outstanding DMA.
        if let Some(session) = unsafe { ctx.gsp_session.as_mut() } {
            session.release_inactive();
        }
        unsafe { release_device_info(ctx) };
        return Err(status);
    }
    Ok(())
}

/// 14197D246, 14197D33C and 1418B4948. Only a new start owns the
/// following initialization. A duplicate leaves the caller's outputs intact.
/// PASSIVE_LEVEL, serialized with StopDevice and RemoveDevice.
#[inline(never)]
unsafe fn admit_start(
    miniport_device_context: Pvoid,
    dxgk_start_info: *const DxgkStartInfo,
    dxgk_interface: *const DxgkInterface,
    number_of_video_present_sources: *mut u32,
    number_of_children: *mut u32,
) -> Result<bool, NtStatusRaw> {
    if miniport_device_context.is_null()
        || dxgk_start_info.is_null()
        || dxgk_interface.is_null()
        || number_of_video_present_sources.is_null()
        || number_of_children.is_null()
    {
        return Err(NtStatus::INVALID_PARAMETER.raw());
    }
    let ptr = miniport_device_context.cast::<WddmAdapterContext>();
    if unsafe { (*ptr).access.bound() } {
        return Ok(false);
    }
    if unsafe { (*dxgk_interface).size } < size_of::<DxgkInterface>() as u32 {
        return Err(NtStatus::INVALID_PARAMETER.raw());
    }
    // A failed join leaves the adapter allocated but unavailable.
    if unsafe { (*ptr).poller.owned() } {
        return Err(NtStatus::INSUFFICIENT_RESOURCES.raw());
    }
    let ctx = unsafe { &mut *ptr };
    if ctx.resources.active()
        || !ctx.hw_exec.is_null()
        || unsafe { ctx.gsp_session.as_ref() }.is_some_and(|s| s.fsp_sent || s.ready)
    {
        return Err(NtStatus::INSUFFICIENT_RESOURCES.raw());
    }
    let new_session = ctx.gsp_session.is_null();
    let session = if new_session {
        unsafe { GspRuntimeSession::alloc_uninit() }
    } else {
        ctx.gsp_session
    };
    if session.is_null() {
        return Err(NtStatus::NO_MEMORY.raw());
    }
    let hw = unsafe { HwExecManager::alloc_uninit() };
    if hw.is_null() {
        if new_session {
            unsafe { GspRuntimeSession::destroy(session) };
        }
        return Err(NtStatus::NO_MEMORY.raw());
    }
    ctx.gsp_session = session;
    ctx.hw_exec = hw;
    ctx.dxgk_interface = unsafe { *dxgk_interface };
    ctx.reserve_range = unsafe { DxgkInterface::reserve_callback(dxgk_interface) };
    ctx.handles = unsafe { allocation::Callbacks::load(dxgk_interface) };
    ctx.reservation_extra = 0;
    ctx.access = Access::default();
    let si = unsafe { &*dxgk_start_info };
    ctx.adapter_luid =
        (u64::from(si.adapter_luid_high as u32) << 32) | u64::from(si.adapter_luid_low);
    for lane in &mut ctx.lanes {
        *lane = SchedulerLane::new();
    }
    for records in &mut ctx.tracking {
        records.clear();
    }
    ctx.gp_sequences.fill(0);
    ctx.d3d_q_head.store(0, Ordering::Release);
    ctx.d3d_q_tail.store(0, Ordering::Release);
    ctx.gsp_lock.store(0, Ordering::Release);
    rm_pool::initialize(&mut ctx.rm_server);
    Ok(true)
}

/// Bind all members of each exposed ordinal to the same depth before
/// dispatch can begin. The selected ordinal belongs to this inventory.
fn configure_tracking(ctx: &mut WddmAdapterContext, config: scheduler::TrackingConfig) -> bool {
    ctx.tracking.iter_mut().enumerate().all(|(i, records)| {
        records.configure(config, (i / 8) as u32, nv_win_core::wddm_state::PAGING_NODE)
    })
}

unsafe extern "system" fn dxgk_ddi_start_device(
    miniport_device_context: Pvoid,
    dxgk_start_info: *const DxgkStartInfo,
    dxgk_interface: *const DxgkInterface,
    number_of_video_present_sources: *mut u32,
    number_of_children: *mut u32,
) -> NtStatusRaw {
    match unsafe {
        admit_start(
            miniport_device_context,
            dxgk_start_info,
            dxgk_interface,
            number_of_video_present_sources,
            number_of_children,
        )
    } {
        Ok(true) => {}
        Ok(false) => return NtStatus::SUCCESS.raw(),
        Err(status) => return status,
    }
    let ptr = miniport_device_context.cast::<WddmAdapterContext>();
    let initialized = unsafe { start_runtime(&mut *ptr, dxgk_interface) };
    unsafe {
        finish_start(
            ptr,
            initialized,
            number_of_video_present_sources,
            number_of_children,
        )
    }
}

/// 1418B4D96 and 1418B51E1. The worker belongs to this activation.
/// The global adapter pointer and outputs are the final publication.
#[inline(never)]
unsafe fn finish_start(
    ptr: *mut WddmAdapterContext,
    initialized: NtStatusRaw,
    number_of_video_present_sources: *mut u32,
    number_of_children: *mut u32,
) -> NtStatusRaw {
    let status = if initialized < 0 {
        initialized
    } else {
        let worker = unsafe { start_hw_completion_poller(&mut *ptr) };
        if worker < 0 && unsafe { (*ptr).marked_objects.load(Ordering::Acquire) } != 0 {
            NtStatus::UNSUCCESSFUL.raw()
        } else {
            worker
        }
    };
    if status < 0 {
        // No output or global publication until all dependencies succeed.
        // Never release adapter storage when a worker might still use it.
        let cleanup = unsafe { stop_runtime(ptr) };
        if cleanup < 0 {
            klog::record(
                b"StartUnw",
                status as u32 as u64,
                cleanup as u32 as u64,
                0,
                0,
            );
        }
        return status;
    }
    unsafe {
        *number_of_video_present_sources = 1;
        *number_of_children = 1;
        (*ptr).access.bind();
    }
    set_active_adapter_ctx(ptr);
    unsafe { klog::flush_to_file() };
    status
}

#[inline(never)]
unsafe fn start_runtime(
    ctx: &mut WddmAdapterContext,
    dxgk_interface: *const DxgkInterface,
) -> NtStatusRaw {
    // Snapshot once at PASSIVE_LEVEL, outside the RM and hardware locks.
    // 621.01 0x1401cbf20 and 0x1400fac60. The WDK all-groups query
    // supplies the sum of active masks without restricting it to group 0.
    let processors = unsafe { crate::nt::KeQueryActiveProcessorCountEx(u16::MAX) };
    let cr4: u64;
    // SAFETY: read only the current processor's OSFXSR state.
    unsafe { core::arch::asm!("mov {}, cr4",out(reg) cr4,options(nomem,nostack,preserves_flags)) };
    let cpu = cpu_sample::capture(processors, cr4 & 0x200 != 0, || {
        let mut frequency = 0i64;
        let ticks = unsafe { crate::nt::KeQueryPerformanceCounter(&mut frequency) };
        (ticks as u64, frequency as u64)
    });
    ctx.rm_server.set_cpu_info(cpu);

    let st = unsafe { capture_device_info(ctx) };
    if st < 0 {
        return st;
    }
    // 1419364D0 captures the ordinary PCI header after GetDeviceInformation
    // and before decoding the translated ranges. Never use a partial read.
    let st = unsafe { ctx.pci_snapshot.capture(ctx.physical_device_object) };
    if st < 0 {
        return st;
    }
    if let Err(err) = unsafe { ctx.resources.decode() } {
        return err.raw();
    }
    let bar0 = ctx.resources.memory(0);
    let bar1 = ctx.resources.memory(1);
    let bar2 = ctx.resources.memory(2);
    let (ports, shared) = ctx.resources.attributes();
    klog::record(
        b"StartBAR0",
        bar0.physical_address,
        bar0.size,
        u64::from(ports),
        u64::from(shared),
    );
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
    // 1419365A9 starts with a zero limit on the optional second
    // mapping. There is no proven nonzero override on this path.
    if !unsafe { ctx.bar0_map.map_ranges(bar0, bar1, 0) } {
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    }
    // 1418B4965 initializes the provider. 14193A623 then preserves
    // the adapter choice if a type-29 query already published one.
    // StartDevice owns the context exclusively at PASSIVE_LEVEL.
    unsafe {
        ctx.model.select(
            ctx.platform.os,
            ctx.physical_device_object,
            ctx.resources.path(),
            ctx.dxgk_interface.version.min(REGISTERED_INTERFACE),
            true,
        );
    }

    let tracking = unsafe {
        driver_settings::tracking(
            ctx.platform.os,
            ctx.physical_device_object,
            ctx.resources.path(),
        )
    };
    if !configure_tracking(ctx, tracking) {
        // Local safety failure. A zero divisor cannot support any submissions.
        return NtStatus::INVALID_PARAMETER.raw();
    }

    if let Some(hw) = unsafe { ctx.hw_exec.as_mut() } {
        hw.physical = unsafe {
            crate::dma::physical::Callbacks::load(
                dxgk_interface,
                REGISTERED_INTERFACE,
                ctx.platform,
                ctx.model.provider(),
            )
        };
    }

    let location = ctx.pci_snapshot.location();
    if ctx
        .rm_server
        .register_gpu(location, bar0.physical_address)
        .is_err()
    {
        return NtStatus::INSUFFICIENT_RESOURCES.raw();
    }
    let instance = match ctx.device_group.begin(&mut ctx.rm_server) {
        Ok(instance) => instance,
        Err(cause) => {
            klog::record(b"GroupFail", u64::from(cause.0), 0, 0, 0);

            return NtStatus::INSUFFICIENT_RESOURCES.raw();
        }
    };
    let identity = match ctx.adapter.start_with_pci(
        bar0,
        bar1,
        bar2,
        &ctx.bar0_map,
        Some(&ctx.pci_snapshot.config),
    ) {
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
            }
            return NtStatus::from_nv_status(nv_err).raw();
        }
    };

    // The host RM is attached to this adapter after PCI and BAR admission.
    // As at 1400f6b69, this is independent of subsequent GSP startup.
    let platform = cpu_sample::platform();
    let Some(boot) = ctx.adapter.boot_probe else {
        return NtStatus::UNSUCCESSFUL.raw();
    };
    let device = match nv_win_core::rmapi::virtualization::Device::probe(
        boot,
        platform,
        &ctx.bar0_map,
        |offset| ctx.pci_bus.as_ref()?.config_word(offset),
    ) {
        Ok(device) => device,
        Err(status) => {
            return NtStatus::from_nv_status(status).raw();
        }
    };
    ctx.rm_server.attach_instance(instance);
    ctx.rm_server.set_virtualization(device);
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

    // The live session implementation supports Blackwell2. A terminal
    // error on this path cannot fall through to adapter publication.
    let mut uuid = None;
    if identity.arch_family == nv_win_core::gpu::chip_arch::ArchFamily::Blackwell2 {
        let board = boot_board(ctx, platform, device);
        let result = unsafe {
            start_gsp(ctx, |session, bar| {
                session.try_start_live(bar, identity, bar0, bar1, bar2, &board)
            })
        };
        if let Err(status) = result {
            return status.raw();
        }
        let gsp = unsafe { &mut *ctx.gsp_session };
        if gsp.ready && gsp.static_info.fb_length != 0 {
            ctx.rm_server.set_vram_total(gsp.static_info.fb_length);
        }
        // PASSIVE_LEVEL, after the internal subdevice has been negotiated
        // and before publishing this adapter to the admin interface.
        if gsp.ready && identity.gsp_abi == nv_win_core::gpu::gsp_rpc::GspAbiVersion::R620 {
            uuid = gsp.ordinary_uuid();
            let mut last_cmd = 0;
            let status = ctx.rm_server.engines.discover(|cmd, p| {
                last_cmd = cmd;
                gsp.forward_rm_control_live(&mut ctx.bar0_map, cmd, p)
            });
            // 14196B4F0, 14196CA50. Query the GR0 relationships once,
            // after CE class filtering. Preserve the per-association
            // status for local 906F0101 and reuse the WDDM selection in
            // channel construction. Both belong to this adapter attach.
            if identity.boot_id.chip_id == 0x1b2 && status == nv_win_abi::NvStatus::OK {
                ctx.rm_server.engines.discover_associations(|cmd, p| {
                    gsp.forward_rm_control_live(&mut ctx.bar0_map, cmd, p)
                });
            }
            gsp.r620_engines = Some(ctx.rm_server.engines);
            // 1400f6475, 1401b6db4 and 140564ee0. This physical
            // adapter's R620 client completed GSP_INIT. A PCI ID
            // or the presence of firmware alone is insufficient.
            ctx.reservation_extra = ReservationPolicy {
                gsp_managed: true,
                flag_5475: false,
                flag_547f: false,
            }
            .extra();
            if status != nv_win_abi::NvStatus::OK {
                klog::record(b"EngQuery", u64::from(status.0), u64::from(last_cmd), 0, 0);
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
                let alloc_ok = matches!(alloc, crate::gsp_session::AllocReceipt::Accepted);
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

    // The last available result on successful single-adapter startup.
    // Earlier stage results are independent of instance attachment.
    ctx.rm_server
        .complete_gpu_init(nv_win_abi::NvStatus::OK, uuid.unwrap_or_default());
    ctx.preemption_caps = nv_win_core::rmapi::native_preemption_for_model(
        identity,
        ctx.preemption_settings,
        ctx.model.adapter(),
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_stop_device(miniport_device_context: Pvoid) -> NtStatusRaw {
    klog::record(b"StopDevice", 0, 0, 0, 0);
    if miniport_device_context.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    unsafe { stop_runtime(miniport_device_context.cast()) }
}

/// Includes the common failed-start unwind (1418B58B0). The handle is
/// the lifetime gate for every adapter field accessed by the worker.
#[inline(never)]
unsafe fn stop_runtime(ctx_ptr: *mut WddmAdapterContext) -> NtStatusRaw {
    unsafe { (*ctx_ptr).access.unbind() };
    clear_active_adapter_ctx(ctx_ptr);
    let status = unsafe { (*ctx_ptr).poller.stop() };
    if status != 0 {
        return status;
    }
    let ctx = unsafe { &mut *ctx_ptr };
    // Preserve the queried progress until StartDevice resets this adapter.
    for records in &mut ctx.tracking {
        records.clear();
    }
    ctx.gp_sequences.fill(0);
    ctx.d3d_q_head.store(0, Ordering::Release);
    ctx.d3d_q_tail.store(0, Ordering::Release);
    if !ctx.hw_exec.is_null() {
        let gsp_opt = if ctx.gsp_session.is_null() {
            None
        } else {
            Some(unsafe { &mut *ctx.gsp_session })
        };
        if !unsafe { HwExecManager::teardown_and_free(ctx.hw_exec, gsp_opt, &mut ctx.bar0_map) } {
            klog::record(b"StopHeld", 0, 0, 0, 0);
            return NtStatus::UNSUCCESSFUL.raw();
        }
        ctx.hw_exec = core::ptr::null_mut();
    }
    if !ctx.gsp_session.is_null() {
        unsafe { (*ctx.gsp_session).stop_live(&mut ctx.bar0_map) };
    }
    ctx.rm_server.recovery.clear();
    ctx.rm_server.engines = nv_win_core::rmapi::engines::EngineInventory::EMPTY;
    ctx.adapter.stop();
    unsafe { release_device_info(ctx) };
    ctx.rm_server.unregister_gpu();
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
    let status = unsafe { stop_runtime(ctx_ptr) };
    if status != 0 {
        return status;
    }
    let ctx = unsafe { &mut *ctx_ptr };
    if !ctx.gsp_session.is_null() {
        unsafe { GspRuntimeSession::destroy(ctx.gsp_session) };
        ctx.gsp_session = core::ptr::null_mut();
    }
    unsafe { allocation::drain(ctx) };
    ctx.adapter.remove();
    drop(ctx.pci_bus.take());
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
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let arg = unsafe { &*args };
    // Wave 17 Part D: honour the VidPN dxgkrnl actually asks for. The source
    // id comes from the argument (not a hardcoded 0) and the resolution is
    // read back from the functional VidPN's source mode set when dxgkrnl
    // exposes one; otherwise fall back to the EDID-preferred mode (preferred
    // timing decoded from block 0). Best-effort throughout: a missing
    // callback or a failing query never fails the DDI.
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

// 621.01 14187bfcf, 14187c41f, 14187c8cf. V1 uses a BOOLEAN.
// V2/V3 encode DXGK_INTERRUPT_ENABLE as zero. Only V3 names a source.
unsafe fn control_crtc_interrupt(
    adapter: Pvoid,
    interrupt_type: u32,
    source: u32,
    enable: bool,
) -> NtStatusRaw {
    const CRTC_VSYNC: u32 = 3;
    if adapter.is_null() || interrupt_type != CRTC_VSYNC {
        return NtStatus::NOT_IMPLEMENTED.raw();
    }
    let ctx = adapter.cast::<WddmAdapterContext>();
    let _guard = unsafe { (*ctx).state_lock.lock_raise_to_dpc() };
    let display = unsafe { &mut (*ctx).display };
    if display.control_vsync(source, enable) != nv_win_abi::NvStatus::OK {
        return NtStatus::NOT_IMPLEMENTED.raw();
    }
    let state = unsafe { &mut (*ctx).wddm_state };
    NtStatus::from_nv_status(state.control_interrupt(CRTC_VSYNC, display.any_vsync_enabled())).raw()
}

unsafe extern "system" fn dxgk_ddi_control_interrupt2(
    miniport_device_context: Pvoid,
    arg: DxgkArgControlInterrupt2,
) -> NtStatusRaw {
    unsafe {
        control_crtc_interrupt(
            miniport_device_context,
            arg.interrupt_type,
            DisplayEngine::ALL_SOURCES,
            arg.interrupt_state == 0,
        )
    }
}

unsafe extern "system" fn dxgk_ddi_control_interrupt3(
    miniport_device_context: Pvoid,
    args: *const DxgkArgControlInterrupt3,
) -> NtStatusRaw {
    let Some(arg) = (unsafe { args.as_ref() }) else {
        return NtStatus::NOT_IMPLEMENTED.raw();
    };
    unsafe {
        control_crtc_interrupt(
            miniport_device_context,
            arg.interrupt_type,
            arg.vid_pn_source_id,
            arg.interrupt_state == 0,
        )
    }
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
    miniport_device_context: Pvoid,
    p_args: *mut DxgkArgQueryDependentEngineGroup,
) -> NtStatusRaw {
    if !miniport_device_context.is_null() && !p_args.is_null() {
        let args = unsafe { &mut *p_args };
        // 1419a9830: the dependent mask comes from the active inventory.
        // The WDK arg's mask is ULONGLONG at +0x08.
        args.dependent_node_ordinal_mask = (nv_win_core::rmapi::dependent_nodes(args.node_ordinal)
            .unwrap_or(0) as u64)
            .max(1u64.checked_shl(args.node_ordinal).unwrap_or(0));
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_query_engine_status(
    miniport_device_context: Pvoid,
    p_args: *mut DxgkArgQueryEngineStatus,
) -> NtStatusRaw {
    if !miniport_device_context.is_null() && !p_args.is_null() {
        let args = unsafe { &mut *p_args };
        let (node, engine) = (args.node_ordinal, args.engine_ordinal);
        let Some(i) = gp_lane(node, engine) else {
            return NtStatus::SUCCESS.raw();
        };
        let ctx = unsafe { &*miniport_device_context.cast::<WddmAdapterContext>() };
        let mut hz = 0;
        // 1419a9cce. Neither video-only override applies to the
        // current inventory. Snapshot the first pending record and
        // its completion reference in the same scheduling epoch.
        let (p, now) = {
            let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
            let now = unsafe { crate::nt::KeQueryPerformanceCounter(&mut hz) };
            (ctx.tracking[i].progress(), now)
        };
        args.engine_status = p.status(args.engine_status, now, hz);
    }
    NtStatus::SUCCESS.raw()
}
// The current port binds one physical adapter and exposes the same
// ordinals in both reset DDIs. Validate before touching the returned
// fence or modifying a channel. Sample IRQL outside the state lock.
fn check_engine_reset(ctx: &WddmAdapterContext, node: u32, engine: u32) -> Result<(), NtStatus> {
    ctx.rm_server.recovery.begin_engine_reset(
        engine == 0 && ctx.access.engine_reset(),
        node,
        engine,
        SpinLock::current_irql(),
    )
}

struct ResetSync<'a> {
    records: &'a mut scheduler::Tracking,
    lane: &'a SchedulerLane,
    worker: scheduler::reset::Worker,
    policy: scheduler::reset::Policy,
    result: scheduler::reset::Outcome,
    intervention: bool,
}

/// DIRQL. The calling thread pins the channel inventory, owns the
/// dispatch mutex and holds state_lock across this synchronous call.
/// No waits, allocation, hardware writes or DMA notifications here.
unsafe extern "system" fn sync_reset_engine(data: Pvoid) -> u8 {
    let Some(p) = (unsafe { data.cast::<ResetSync<'_>>().as_mut() }) else {
        return 0;
    };
    let ok = p.records.reset(p.worker, p.policy, &mut p.result, |event| {
        if matches!(event, scheduler::reset::Event::Cancel { .. }) {
            p.intervention = true;
        }
    });
    if ok {
        p.lane.preemption.reset_engine();
    }
    u8::from(ok)
}

/// Caller holds the GSP lifetime guard. An unmatched device release
/// cannot be repaired by writing a fence into its DMA allocation.
/// Check siblings independently, even when the primary has caught up.
fn pending_channel_dma(hw: Option<&HwExecManager>, pair: Option<(u32, u32)>) -> bool {
    let Some(hw) = hw else {
        return false;
    };
    hw.channels.iter().any(|ch| {
        if !ch.in_use
            || pair.is_some_and(|(node, engine)| {
                ch.node_ordinal != node || ch.engine_ordinal.load(Ordering::Acquire) != engine
            })
        {
            return false;
        }
        if ch.primary_busy()
            || ch.submitted_fence.load(Ordering::Acquire)
                != ch.notified_fence.load(Ordering::Acquire)
        {
            return true;
        }
        ch.siblings.iter().any(|s| {
            let target = s.submitted_fence.load(Ordering::Acquire);
            if target == 0 {
                return false;
            }
            let va = s.sem_cpu_va.load(Ordering::Acquire);
            // SAFETY: hardware publishes the CPU mapping before
            // submitted_fence. Teardown requires the same lifetime guard.
            va == 0
                || ((unsafe { core::ptr::read_volatile(va as *const u64) } as u32)
                    .wrapping_sub(target) as i32)
                    < 0
        })
    })
}

/// PASSIVE_LEVEL. 140e55ed0. DXGKARG_RESETENGINE words 0 and 1
/// select the lane. Word 2 is an output only after a true callback.
unsafe extern "system" fn dxgk_ddi_reset_engine(
    miniport_device_context: Pvoid,
    p_args: *mut DxgkArgResetEngine,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || p_args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &mut *p_args };
    let (node, engine) = (arg.node_ordinal, arg.engine_ordinal);
    if let Err(status) = check_engine_reset(ctx, node, engine) {
        return status.raw();
    }
    let Some(i) = gp_lane(node, engine) else {
        return NtStatus::INVALID_PARAMETER.raw();
    };
    let iface = &ctx.dxgk_interface;
    let Some(sync) = iface.dxgk_cb_synchronize_execution else {
        return NtStatus::UNSUCCESSFUL.raw();
    };
    let Some(_dispatch) = (unsafe { ctx.dispatch_mutex.acquire() }) else {
        return NtStatus::UNSUCCESSFUL.raw();
    };
    // Never wait for a GSP owner while excluding the passive poller.
    let Some(_owner) = GspLockGuard::try_acquire(&ctx.gsp_lock) else {
        return NtStatus::UNSUCCESSFUL.raw();
    };
    let device_busy = pending_channel_dma(unsafe { ctx.hw_exec.as_ref() }, Some((node, engine)));
    let Some((_, descriptor_flags)) =
        nv_win_core::rmapi::context_descriptor(node, ctx.preemption_caps)
    else {
        return NtStatus::INVALID_PARAMETER.raw();
    };
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let records = &mut ctx.tracking[i];
    let mut payload = ResetSync {
        intervention: device_busy || records.unresolved_dma(),
        lane: &ctx.lanes[i],
        records,
        worker: ctx.preemption_caps.worker(),
        policy: scheduler::reset::Policy {
            adapter_flags: 0, // One physical adapter, no linked group.
            enable_kernel_reset: u8::from(ctx.preemption_settings.kernel_reset()),
            descriptor_flags,
        },
        result: scheduler::reset::Outcome {
            status: scheduler::reset::FAILED,
            ..Default::default()
        },
    };
    let mut returned = 0u8;
    let status = unsafe {
        sync(
            iface.device_handle,
            sync_reset_engine,
            core::ptr::from_mut(&mut payload).cast(),
            0,
            &mut returned,
        )
    };
    let out = &payload.result;
    if status >= 0 && returned != 0 {
        arg.last_aborted_fence_id = out.aborted;
    }
    klog::record(
        b"ResetEng",
        u64::from(node),
        u64::from(engine),
        u64::from(arg.last_aborted_fence_id),
        0,
    );
    let result = out.dispatch_status(status, returned != 0) as i32;
    if result != 0 {
        return result;
    }
    // 140e5644d..56533. Do not advertise physical recovery until
    // group cancellation, RM control and release have all succeeded.
    if payload.intervention || out.channel != 0 {
        return NtStatus::UNSUCCESSFUL.raw();
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_unload() {
    klog::record(b"Unload", 0, 0, 0, 0);
    unsafe { klog::flush_to_file() };
    unsafe { destroy_admin_device() };
    unsafe { boot_registry::unpublish() };
}

/// Caller provides the header and, for the second pass, NbSegment
/// writable elements at the requested stride. The two legacy layouts
/// have no stride member. 621.01 1419523b0, 1419524a8, 141955a00.
unsafe fn query_segments(ctx: &WddmAdapterContext, q: &mut DxgkArgQueryAdapterInfo) -> NtStatusRaw {
    use nv_win_core::rmapi::{coherent_aperture_bytes, fill_legacy_segment, fill_segment_header};
    let modern = q.r#type == 11;
    let header_size = if modern { 0x28 } else { 0x20 };
    if q.output_data.is_null()
        || (q.output_data_size as usize) < header_size
        || (q.r#type == 2 && q.input_data.is_null())
    {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let out = unsafe { core::slice::from_raw_parts_mut(q.output_data.cast::<u8>(), header_size) };
    let ptr = unsafe { out.as_ptr().add(8).cast::<*mut u8>().read_unaligned() };
    let (stride, len) = match q.r#type {
        2 => (0x38, 0x38),
        5 => (0x48, 0x48),
        _ => (
            usize::from_le_bytes(out[0x20..0x28].try_into().unwrap()),
            0x58,
        ),
    };
    if !ptr.is_null() {
        let count = u32::from_le_bytes(out[..4].try_into().unwrap());
        // Keep the FFI bounded even when a caller supplies a bad extent.
        if count < segments::COUNT
            || stride < len
            || stride > isize::MAX as usize / segments::COUNT as usize
        {
            return NtStatus::INVALID_PARAMETER.raw();
        }
        let aperture =
            coherent_aperture_bytes(ctx.adapter.identity, ctx.rm_server.system_memory_bytes);
        let bar = ctx.adapter.bar1;
        // GB202 BAR1 is virtualized behind GSP-RM BAR1 page tables and is not
        // flat-mapped 1:1 to VRAM; exposing `bar.physical_address` as a direct
        // `CpuVisible` segment without `DxgkDdiMapCpuHostAperture` causes CPU
        // mappings (e.g. `D3D12_HEAP_TYPE_UPLOAD`) to hit unmapped BAR1
        // (`0xBAD0AC00`) and silently drop writes. Keep `bar.size` for the
        // local VRAM segment capacity while passing `0` for direct CPU base.
        for i in 0..segments::COUNT {
            let d = unsafe { core::slice::from_raw_parts_mut(ptr.add(i as usize * stride), len) };
            let result = if modern {
                fill_segment_descriptor4(i, 0, bar.size, aperture, d)
            } else {
                fill_legacy_segment(i, 0, bar.size, aperture, q.r#type == 5, d)
            };
            if let Err(status) = result {
                return NtStatus::from_nv_status(status).raw();
            }
        }
    }
    let result = if modern {
        fill_query_segment4_header(out)
    } else {
        fill_segment_header(out)
    };
    match result {
        Ok(()) => NtStatus::SUCCESS.raw(),
        Err(e) => NtStatus::from_nv_status(e).raw(),
    }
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
                // Private data is delivered in the output buffer. The full
                // writer at 0x1419560f1 expects zero separate input bytes.
                match ctx.rm_server.write_private_with_runlist(
                    ctx.adapter.identity,
                    1,
                    &driver_settings::RUNLIST,
                    out,
                ) {
                    Ok(()) => {
                        if out.len() == UMDRIVERPRIVATE_SIZE_621
                            && ctx.adapter.lifecycle == nv_win_core::gpu::AdapterLifecycle::Started
                        {
                            // WDK ntddk.h, 621.01 0x141975c4e. Read once for
                            // the calling thread, never cache on the adapter.
                            // SAFETY: this DDI runs at PASSIVE_LEVEL. The
                            // returned HANDLE is an ID and is never dereferenced.
                            let pid = unsafe { crate::nt::PsGetCurrentProcessId() } as usize as u32;
                            nv_win_core::rmapi::fill_private_empty_process_table(
                                ctx.adapter.identity,
                                pid,
                                out,
                            );
                        }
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
                // No verified mid-buffer role-1 descriptor in this topology.
                match fill_driver_caps_for_model(
                    out,
                    ctx.preemption_caps,
                    None,
                    ctx.model.adapter(),
                ) {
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
            | QueryAdapterInfoType::QuerySegment3
            | QueryAdapterInfoType::QuerySegment4,
        ) => unsafe { query_segments(ctx, q) },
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
            use nv_win_core::wddm_state::{PhysicalAdapterCaps, PAGING_NODE, SCHEDULER_NODES};
            if q.output_data.is_null() || q.input_data.is_null() || q.input_data_size < 4 {
                return NtStatus::INVALID_PARAMETER.raw();
            }
            // 1419525b6..623 indexes a physical member. This adapter is
            // unlinked and has exactly one device handle from StartDevice.
            let member = unsafe { q.input_data.cast::<u32>().read_unaligned() };
            if member != 0 {
                return NtStatus::INVALID_PARAMETER.raw();
            }
            let caps = PhysicalAdapterCaps {
                nodes: SCHEDULER_NODES,
                paging: PAGING_NODE,
                handle: ctx.dxgk_interface.device_handle as u64,
                version: ctx.model.adapter(),
                vpr_setting: ctx.vpr_setting,
                vpr_node: PAGING_NODE,
            };
            let len = (q.output_data_size as usize).min(0x18);
            let out = unsafe { core::slice::from_raw_parts_mut(q.output_data.cast::<u8>(), len) };
            if caps.write(out).is_some() {
                NtStatus::SUCCESS.raw()
            } else {
                NtStatus::INVALID_PARAMETER.raw()
            }
        }
        Some(QueryAdapterInfoType::DisplayDriverCapsExt) => {
            if q.output_data.is_null() || q.output_data_size < 4 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                // Exact stock 621.01 DRIVERCAPS_EXT = 0x3 (SecureDisplaySupport | VirtualModeSupport)
                unsafe { *q.output_data.cast::<u32>() = 0x3 };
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
        Some(QueryAdapterInfoType::PowerComponentInfo) => NtStatus::INVALID_PARAMETER.raw(),
        Some(QueryAdapterInfoType::HistoryBufferPrecision) => {
            if q.output_data.is_null() || q.output_data_size < 4 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let count = (q.output_data_size as usize) / 4;
                let out =
                    unsafe { core::slice::from_raw_parts_mut(q.output_data.cast::<u32>(), count) };
                if nv_win_core::wddm_state::history_precision(out).is_none() {
                    return NtStatus::INVALID_PARAMETER.raw();
                }
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::SegmentMemoryState) => {
            if q.output_data.is_null() || q.output_data_size < 0x10 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                // Stock 0x141955e90: zero unusable memory ranges.
                NtStatus::SUCCESS.raw()
            }
        }
        Some(
            QueryAdapterInfoType::IntegratedDisplayDescriptor
            | QueryAdapterInfoType::DisplayIdDescriptor
            | QueryAdapterInfoType::IntegratedDisplayDescriptor2
            | QueryAdapterInfoType::QueryTargetGammaCaps,
        ) => NtStatus::NOT_SUPPORTED.raw(),
        Some(QueryAdapterInfoType::UefiFramebufferRanges) => {
            if q.output_data.is_null() || q.output_data_size < 4 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::FramebufferSaveSize) => {
            if q.output_data.is_null() || q.output_data_size < 8 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                unsafe { *q.output_data.cast::<u64>() = 0 };
                NtStatus::SUCCESS.raw()
            }
        }
        Some(
            QueryAdapterInfoType::HardwareReservedRanges
            | QueryAdapterInfoType::HardwareReservedRanges2,
        ) => {
            if q.output_data.is_null() || q.output_data_size < 0x10 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::DeviceTypeCaps) => {
            if q.output_data.is_null() || q.output_data_size < 4 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                unsafe { *q.output_data.cast::<u32>() = 0 };
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::WddmDeviceCaps) => {
            // 141952016. A missing input and an explicit zero have
            // different defaults. Do not dereference short buffers.
            if q.output_data.is_null()
                || q.output_data_size < 4
                || (!q.input_data.is_null() && q.input_data_size < 4)
            {
                return NtStatus::INVALID_PARAMETER.raw();
            }
            let requested = if q.input_data.is_null() {
                0x1052
            } else {
                unsafe { q.input_data.cast::<u32>().read_unaligned() }
            };
            let cached = ctx.model.adapter();
            let selected = if cached != 0 {
                cached
            } else {
                let Some(_guard) = (unsafe { ctx.dispatch_mutex.acquire() }) else {
                    return NtStatus::UNSUCCESSFUL.raw();
                };
                // Before StartDevice the legacy device path has not
                // been populated. The modern path uses the AddDevice PDO.
                unsafe {
                    ctx.model.select(
                        ctx.platform.os,
                        ctx.physical_device_object,
                        &UnicodeString::empty(),
                        requested.min(REGISTERED_INTERFACE),
                        false,
                    )
                }
            };
            unsafe { q.output_data.cast::<u32>().write_unaligned(selected) };
            NtStatus::SUCCESS.raw()
        }
        Some(QueryAdapterInfoType::GpupCaps) => {
            if q.output_data.is_null() || q.output_data_size < 4 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                // Exact stock 0x141952b11: *out = 0x3
                unsafe { *q.output_data.cast::<u32>() = 0x3 };
                NtStatus::SUCCESS.raw()
            }
        }
        Some(
            QueryAdapterInfoType::ScanoutCaps
            | QueryAdapterInfoType::IommuCaps
            | QueryAdapterInfoType::UserModeSubmissionCaps
            | QueryAdapterInfoType::DirtyBitTrackingCaps,
        ) => {
            if q.output_data.is_null() || q.output_data_size == 0 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::PhysicalMemoryCaps) => {
            if q.output_data.is_null() || q.output_data_size < 8 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                // Exact stock 0x141952be9: 49-bit physical address mask (0x1ffffffffffff)
                unsafe { *q.output_data.cast::<u64>() = (1u64 << 49) - 1 };
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::NativeFenceCaps) => {
            if q.output_data.is_null() || q.output_data_size < 4 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                // Stock 0x141952cfc: MonitoredValueStride = 8 bytes.
                out[0..4].copy_from_slice(&8u32.to_le_bytes());
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::DirtyBitTrackingSegmentCaps) => {
            // Stock 0x141952cd3: STATUS_NOT_IMPLEMENTED when dirty bit tracking is disabled.
            NtStatus::NOT_IMPLEMENTED.raw()
        }
        // The shipping 2.6 profile does not enable PBMM. The three
        // gated queries leave all caller storage untouched on rejection
        // (621.01 141952d38, 141952d7c, 141952f22). Type 4 goes to
        // the default invalid-parameter branch at 141952f4e.
        Some(
            QueryAdapterInfoType::QuerySegment2
            | QueryAdapterInfoType::QueryPagingBufferInfo
            | QueryAdapterInfoType::QuerySegmentCount
            | QueryAdapterInfoType::QueryMmuCount,
        ) => NtStatus::INVALID_PARAMETER.raw(),
        Some(QueryAdapterInfoType::QuerySegment5) => {
            if q.output_data.is_null() || q.output_data_size == 0 {
                NtStatus::INVALID_PARAMETER.raw()
            } else {
                let out = unsafe {
                    core::slice::from_raw_parts_mut(
                        q.output_data.cast::<u8>(),
                        q.output_data_size as usize,
                    )
                };
                out.fill(0);
                NtStatus::SUCCESS.raw()
            }
        }
        Some(QueryAdapterInfoType::QueryMmus) => NtStatus::SUCCESS.raw(),
        _ => NtStatus::NOT_SUPPORTED.raw(),
    };
    if status != 0 && q.r#type != 37 {
        klog::record(
            b"QaiErr",
            u64::from(q.r#type),
            u64::from(q.output_data_size),
            u64::from(status as u32),
            0,
        );
    }
    if q.r#type != 24 && q.r#type != 25 {
        let _ = (
            b"QAI",
            u64::from(q.r#type),
            u64::from(q.input_data_size),
            u64::from(q.output_data_size),
            u64::from(status as u32),
        );
    }
    #[cfg(not(test))]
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
        return NtStatus::NO_MEMORY.raw();
    }
    let adapter = miniport_device_context.cast::<WddmAdapterContext>();
    let ctx = unsafe { &mut *adapter };
    let arg = unsafe { &mut *args };
    // 14187d8da clears only the device on rejection. Once past admission
    // 141921091-099 clears both handles on factory failure.
    if !ctx.access.device() {
        arg.h_device = core::ptr::null_mut();
        return NtStatus::NO_MEMORY.raw();
    }
    let owner = arg.h_kmd_process;
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<WddmDeviceWrapper>(),
            NVWIN_POOL_TAG,
        )
    };
    if !raw.is_null() {
        let handle = {
            let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
            let process = if owner.is_null() {
                Some(0)
            } else {
                ctx.wddm_state.process_owner(owner as usize)
            };
            process.and_then(|process| {
                ctx.wddm_state
                    .create_device_for_process(arg.flags, process)
                    .ok()
            })
        };
        if let Some(handle) = handle {
            unsafe {
                raw.cast::<WddmDeviceWrapper>().write(WddmDeviceWrapper {
                    adapter,
                    handle,
                    opens: allocation::Device::new(arg.flags),
                });
                allocation::add_device(raw.cast())
            };
            arg.h_device = raw;
            arg.h_kmd_process = owner;
            klog::record(b"CreateDev", u64::from(handle), u64::from(arg.flags), 0, 0);
            return NtStatus::SUCCESS.raw();
        }
        unsafe { ExFreePoolWithTag(raw, NVWIN_POOL_TAG) };
    }
    arg.h_device = core::ptr::null_mut();
    arg.h_kmd_process = core::ptr::null_mut();
    NtStatus::NO_MEMORY.raw()
}

unsafe extern "system" fn dxgk_ddi_destroy_device(h_device: Pvoid) -> NtStatusRaw {
    if h_device.is_null() {
        return NtStatus::SUCCESS.raw();
    }
    let d = h_device.cast::<WddmDeviceWrapper>();
    unsafe {
        let adapter = (*d).adapter;
        if adapter.is_null() || !allocation::remove_device(d) {
            return NtStatus::SUCCESS.raw();
        }
        let _guard = (*adapter).state_lock.lock_raise_to_dpc();
        let _ = (*adapter).wddm_state.destroy_device((*d).handle);
    }
    unsafe { ExFreePoolWithTag(h_device, NVWIN_POOL_TAG) };
    NtStatus::SUCCESS.raw()
}

// 14187d038-0d6 and 141882c78. The allocation DDIs have a smaller
// set of permitted failure statuses than the escape dispatcher.
fn allocation_status(status: NtStatus) -> NtStatus {
    if status.is_success()
        || matches!(
            status,
            NtStatus::NO_MEMORY | NtStatus::INVALID_PARAMETER | NtStatus::GRAPHICS_DRIVER_MISMATCH
        )
    {
        status
    } else {
        NtStatus::INVALID_PARAMETER
    }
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
    if !ctx.access.running() {
        arg.h_resource = core::ptr::null_mut();
        return NtStatus::NO_MEMORY.raw();
    }
    if arg.num_allocations == 0 || arg.p_allocation_info.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let count = arg.num_allocations as usize;
    let infos = unsafe { core::slice::from_raw_parts_mut(arg.p_allocation_info, count) };
    let first = nv_win_core::wddm_state::create_allocation_batch(
        ctx,
        infos,
        |ctx, info| unsafe { create_allocation_record(ctx, info) },
        |ctx, info| {
            // Clear the output before dropping its backing state. No other
            // hAllocation in the caller's array belongs to this attempt.
            let raw = core::mem::replace(&mut info.h_allocation, core::ptr::null_mut());
            // Leave published scalar fields intact but never expose
            // the address of a usage hint after freeing the allocation.
            info.p_allocation_usage_hint = core::ptr::null_mut();
            unsafe { release_allocation_record(ctx, raw) };
        },
    );
    match first {
        // 14187d170 writes the resource only on admission failure.
        Ok(_) => {}
        Err(status) => return allocation_status(status).raw(),
    }
    NtStatus::SUCCESS.raw()
}

/// The private buffer in info must be valid for the lifetime of this DDI.
unsafe fn create_allocation_record(
    ctx: &mut WddmAdapterContext,
    info: &mut DxgkAllocationInfo,
) -> Result<u32, NtStatus> {
    let adapter_ptr = core::ptr::from_mut(ctx);
    use nv_win_core::wddm_state::AllocationInput;
    if info.p_private_driver_data.is_null()
        || info.private_driver_data_size as usize != AllocationInput::PRIVATE_BYTES
    {
        return Err(NtStatus::INVALID_PARAMETER);
    }
    // SAFETY: VidMm supplies this writable private buffer for the full
    // callback. The fixed size was validated before making a reference.
    let pdata = unsafe {
        &mut *info
            .p_private_driver_data
            .cast::<[u8; AllocationInput::PRIVATE_BYTES]>()
    };
    let input = AllocationInput::decode_for(
        pdata,
        nv_win_core::wddm_state::allocation::access::Versions {
            major: ctx.platform.os.major,
            build: ctx.platform.os.build,
            provider: ctx.model.provider(),
        },
    )?;
    let policy = &input.policy;
    let placement = policy.placement;
    let aperture = nv_win_core::rmapi::coherent_aperture_bytes(
        ctx.adapter.identity,
        ctx.rm_server.system_memory_bytes,
    );
    if !placement.fits(
        input.size,
        segments::local_bytes(ctx.adapter.bar1.size),
        segments::aperture_bytes(aperture),
    ) {
        return Err(NtStatus::NO_MEMORY);
    }
    // Acquire wrapper storage before registering state. Pool operations
    // must stay outside the adapter state lock.
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<allocation::Backing>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        return Err(NtStatus::NO_MEMORY);
    }
    let entry = {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        ctx.wddm_state.create_allocation(&WddmAllocationDesc {
            device_handle: 0,
            size: input.size,
            alignment: policy.alignment,
            prefer_vram: placement.preferred & 31 == segments::LOCAL,
            width: input.width,
            height: input.height,
            pitch: input.pitch,
            format: input.format,
        })
    };
    let entry = match entry {
        Ok(value) => value,
        Err(e) => {
            unsafe { ExFreePoolWithTag(raw, NVWIN_POOL_TAG) };
            klog::record(
                b"CrAlErr",
                input.size,
                u64::from(placement.preferred),
                u64::from(e.0),
                0,
            );
            return Err(NtStatus::from_nv_status(e));
        }
    };
    // 1418d5291 starts publication with a clean 0x58-byte entry.
    // Do not clear the pointer or any outputs on an earlier failure.
    *info = unsafe { core::mem::zeroed() };
    info.alignment = policy.alignment;
    info.size = input.size as usize;
    info.preferred_segment = placement.preferred;
    info.supported_read_segment_set = placement.read;
    info.supported_write_segment_set = placement.write;
    info.eviction_segment_set = placement.eviction;
    info.flags = policy.flags;
    info.h_allocation = raw;
    // SAFETY: the nonpaged wrapper remains live until DestroyAllocation.
    info.p_allocation_usage_hint =
        unsafe { core::ptr::addr_of_mut!((*raw.cast::<allocation::Backing>()).usage_hint).cast() };
    info.allocation_priority = input.priority;
    unsafe {
        allocation::register(adapter_ptr, raw.cast(), entry, input, pdata);
    }
    Ok(entry.handle)
}

unsafe fn release_allocation_record(ctx: *mut WddmAdapterContext, h_alloc: Pvoid) {
    unsafe { allocation::retire(ctx, h_alloc) }
}

unsafe extern "system" fn dxgk_ddi_destroy_allocation(
    miniport_device_context: Pvoid,
    args: *const DxgkArgDestroyAllocation,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::SUCCESS.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    if arg.num_allocations > 0 && !arg.p_allocation_list.is_null() {
        let list = unsafe {
            core::slice::from_raw_parts(arg.p_allocation_list, arg.num_allocations as usize)
        };
        for &h_alloc in list {
            if !h_alloc.is_null() {
                unsafe { release_allocation_record(ctx, h_alloc) };
            }
        }
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_describe_allocation(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgDescribeAllocation,
) -> NtStatusRaw {
    if !miniport_device_context.is_null() && !args.is_null() {
        unsafe { allocation::describe(miniport_device_context.cast(), &mut *args) };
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
    match unsafe { allocation::open(h_device.cast(), args.cast()) } {
        Ok(()) => NtStatus::SUCCESS.raw(),
        Err(e) => allocation_status(e).raw(),
    }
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
    // Stock nvlddmkm.sys 0x14188357c: h_context may be NULL when SupportContextlessPresent == 1.
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    static PRES_LOG: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
    if !h_context.is_null() && PRES_LOG.fetch_add(1, Ordering::Relaxed) < 8 {
        let arg = unsafe { &*args };
        klog::record(
            b"Pres",
            h_context as u64,
            u64::from(arg.flags),
            arg.p_dma_buffer as u64,
            u64::from(arg.dma_size),
        );
    }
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
    let adapter = miniport_device_context.cast::<WddmAdapterContext>();
    let version = unsafe { (*adapter).model.adapter() };
    let arg = unsafe { &mut *args };
    arg.h_kmd_process = core::ptr::null_mut();
    let os = arg.h_dxgk_process as u64;
    let flags = arg.flags;
    let (cached, family, reserve, device, extra) = {
        let ctx = unsafe { &mut *adapter };
        if let Err(status) = ctx.access.process(version, flags, !arg.vm_worker.is_null()) {
            return status.raw();
        }
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let cached = match ctx.wddm_state.cached_process(flags) {
            Ok(cached) => cached,
            Err(status) => return status.raw(),
        };
        (
            cached,
            ctx.adapter
                .identity
                .map_or(ArchFamily::Blackwell2, |id| id.arch_family),
            ctx.reserve_range,
            ctx.dxgk_interface.device_handle,
            ctx.reservation_extra,
        )
    };
    let mut pending = if let Some(pending) = cached {
        pending
    } else {
        let raw = unsafe {
            ExAllocatePool2(
                POOL_FLAG_NON_PAGED,
                size_of::<WddmProcessWrapper>(),
                NVWIN_POOL_TAG,
            )
        };
        if raw.is_null() {
            return NtStatus::NO_MEMORY.raw();
        }
        let result = {
            let ctx = unsafe { &mut *adapter };
            let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
            ctx.wddm_state
                .prepare_process(family, raw as usize, os, flags)
        };
        match result {
            Ok(pending) => {
                unsafe {
                    raw.cast::<WddmProcessWrapper>().write(WddmProcessWrapper {
                        adapter,
                        handle: pending.handle(),
                    })
                };
                pending
            }
            Err(status) => {
                unsafe { ExFreePoolWithTag(raw, NVWIN_POOL_TAG) };
                return status.raw();
            }
        }
    };

    // WDK restricts this callback to process creation at PASSIVE_LEVEL.
    // Keep the pinned process, no adapter borrow or lock across the call.
    let result = pending.reserve(version, flags, extra, |request| match reserve {
        Some(callback) => NtStatus(unsafe { callback(device, request) }),
        None => NtStatus::NOT_SUPPORTED,
    });
    let handle = pending.handle();
    let publication = {
        let ctx = unsafe { &mut *adapter };
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        ctx.wddm_state
            .finish_process(pending, os, result == NtStatus::SUCCESS)
    };
    match publication {
        Publication::Published(token) => {
            unsafe { (*args).h_kmd_process = token as Pvoid };
            klog::record(b"CreateProc", u64::from(handle), 0, 0, 0);
            NtStatus::SUCCESS.raw()
        }
        Publication::Release(token) => {
            unsafe { ExFreePoolWithTag(token as Pvoid, NVWIN_POOL_TAG) };
            NtStatus::NO_MEMORY.raw()
        }
        Publication::Retained => NtStatus::NO_MEMORY.raw(),
    }
}

unsafe extern "system" fn dxgk_ddi_destroy_process(
    miniport_device_context: Pvoid,
    h_kmd_process: Pvoid,
) -> NtStatusRaw {
    if miniport_device_context.is_null()
        || h_kmd_process.is_null()
        || h_kmd_process as u32 == 0xdead_cafe
    {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let result = {
        let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        ctx.wddm_state.release_process(h_kmd_process as usize)
    };
    match result {
        Ok(Publication::Release(token)) => unsafe {
            ExFreePoolWithTag(token as Pvoid, NVWIN_POOL_TAG)
        },
        Ok(_) => {}
        Err(status) => return status.raw(),
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_get_root_page_table_size(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgGetRootPageTableSize,
) -> usize {
    if miniport_device_context.is_null() || args.is_null() {
        // The wrapper initializes its size output to zero. Do not read a
        // missing argument for diagnostics.
        return 0;
    }
    // WDK DXGKARG_GETROOTPAGETABLESIZE is in/out at PASSIVE_LEVEL.
    let arg = unsafe { &mut *args };
    let requested = arg.number_of_pte;
    let bytes = nv_win_core::mmu::root_table_bytes(&mut arg.number_of_pte);
    klog::record(
        b"RootPtSz",
        bytes as u64,
        u64::from(requested),
        u64::from(arg.number_of_pte),
        u64::from(arg.physical_adapter_index),
    );
    bytes
}

// All-zero storage is valid in the adapter's nonpaged allocation.
struct SchedulerLane {
    tracked: AtomicBool,
    submitted: AtomicU32,
    completed: AtomicU32,
    queued: AtomicU32,
    preemption: Preemption,
}

impl SchedulerLane {
    const fn new() -> Self {
        Self {
            tracked: AtomicBool::new(false),
            submitted: AtomicU32::new(0),
            completed: AtomicU32::new(0),
            queued: AtomicU32::new(0),
            preemption: Preemption::new(0),
        }
    }

    fn drained(&self, completed: u32) -> bool {
        preempt_ready(
            self.submitted.load(Ordering::Acquire),
            completed,
            self.queued.load(Ordering::Acquire) != 0 || self.tracked.load(Ordering::Acquire),
        )
    }
}

struct SyncNotifyCtx<'a> {
    dpc: &'a scheduler::dpc::Delivery,
    dxgk_interface: &'a DxgkInterface,
    lane: &'a SchedulerLane,
    data: DxgkArgCbNotifyInterruptData,
}

unsafe extern "system" fn sync_notify_preemption(context: Pvoid) -> u8 {
    if context.is_null() {
        return 0;
    }
    // The synchronous caller owns the stack packet and the adapter stays
    // resident until the callback returns. No spinlock at DIRQL.
    let s = unsafe { &mut *context.cast::<SyncNotifyCtx<'_>>() };
    let iface = s.dxgk_interface;
    let (Some(notify), Some(queue)) = (iface.dxgk_cb_notify_interrupt, iface.dxgk_cb_queue_dpc)
    else {
        return 0;
    };
    let lane = s.lane;
    let fence = s.data.submission_fence_id;
    let completed = lane.completed.load(Ordering::Acquire);
    if s.data.interrupt_type != 2 {
        return 0;
    }
    // 140e2e932..985 rechecks the lane after synchronization.
    let Some(ack) = lane.preemption.confirm(
        Observation::Synchronized,
        fence,
        lane.drained(completed),
        completed,
        None,
    ) else {
        return 0;
    };
    s.data.node_ordinal = ack.completed;
    // 140e260e0 then 140e25130. QueueDpc can find an existing DPC.
    unsafe {
        notify(iface.device_handle, &mut s.data);
        s.dpc.published();
        queue(iface.device_handle);
    }
    1
}

#[inline(never)]
unsafe fn synchronize_preemption(
    ctx: &WddmAdapterContext,
    lane: &SchedulerLane,
    data: DxgkArgCbNotifyInterruptData,
) -> bool {
    let Some(sync) = ctx.dxgk_interface.dxgk_cb_synchronize_execution else {
        return false;
    };
    let mut payload = SyncNotifyCtx {
        dpc: &ctx.dpc,
        dxgk_interface: &ctx.dxgk_interface,
        lane,
        data,
    };
    let mut ret = 0u8;
    let status = unsafe {
        sync(
            ctx.dxgk_interface.device_handle,
            sync_notify_preemption,
            core::ptr::from_mut(&mut payload).cast(),
            0,
            &mut ret,
        )
    };
    status >= 0 && ret != 0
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
    let ptr = start_ctx.cast::<WddmAdapterContext>();
    let initialized = unsafe { !(*ptr).hw_exec.is_null() && !(*ptr).gsp_session.is_null() };
    unsafe { (*ptr).poller.arrive(initialized) };
    if !initialized {
        unsafe { PsTerminateSystemThread(NtStatus::INSUFFICIENT_RESOURCES.raw()) };
        return;
    }
    while !unsafe { (*ptr).poller.stopping() } {
        // The creator finishes output initialization before publication.
        if !unsafe { (*ptr).access.bound() } {
            let interval = -10_000i64;
            unsafe { KeDelayExecutionThread(0, 0, &interval) };
            continue;
        }
        let mut any_pending = unsafe { scan_channel_fences(ptr) };
        let ctx = unsafe { &mut *ptr };
        any_pending |= unsafe { service_deferred_submissions(ctx) };
        // Low-latency bounded spin (up to 50 us) when work is in flight or recently active
        // (20 ms burst window) so D3D12 multi-pass frames never hit 15.6 ms timer-tick stalls;
        // yield cleanly via KeDelayExecutionThread when genuinely idle.
        static LAST_ACTIVE_US: core::sync::atomic::AtomicU64 =
            core::sync::atomic::AtomicU64::new(0);
        let cur_us = unsafe { KeQueryUnbiasedInterruptTime() / 10 };
        if any_pending {
            LAST_ACTIVE_US.store(cur_us, Ordering::Relaxed);
        }
        let recently_active =
            any_pending || cur_us.saturating_sub(LAST_ACTIVE_US.load(Ordering::Relaxed)) < 250_000;
        if recently_active {
            let spin_dl = unsafe { KeQueryUnbiasedInterruptTime() }.saturating_add(100);
            while unsafe { KeQueryUnbiasedInterruptTime() } < spin_dl
                && !ctx.poller.stopping()
                && ctx.d3d_q_head.load(Ordering::Acquire) == ctx.d3d_q_tail.load(Ordering::Acquire)
            {
                core::hint::spin_loop();
            }
        } else {
            let interval: i64 = -10_000;
            unsafe { KeDelayExecutionThread(0, 0, &interval) };
        }
    }
    unsafe { PsTerminateSystemThread(0) };
}

/// One read-side interval per pass. 140E00760 and 1418B2390
/// serialize software withdrawal separately from a device release.
/// Obtain the manager guard before loading any primary or sibling
/// address. Never wait for the dispatcher or notify Windows under it.
#[inline(never)]
unsafe fn scan_channel_fences(ptr: *mut WddmAdapterContext) -> bool {
    let Some(_owner) = GspLockGuard::try_acquire(unsafe { &(*ptr).gsp_lock }) else {
        return false;
    };
    let manager = unsafe { (*ptr).hw_exec };
    let session = unsafe { (*ptr).gsp_session };
    let bar = unsafe { &mut (*ptr).bar0_map };
    let mut any_pending = false;
    if !manager.is_null() {
        let hw = unsafe { &*manager };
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
                let mut done = if cur.wrapping_sub(sub) < 0x8000_0000 {
                    sub
                } else {
                    cur
                };
                // Compute the true TSG-wide completed fence: if any sibling is still behind its
                // own latest `target_s`, cap `done` at `min(done, cs)` instead of blocking ALL
                // completion notifications until the entire pipeline drains (which otherwise
                // starves VidSch under continuous D3D12 pipelining and causes false TDRs!).
                let mut s = 0usize;
                while s < ch.siblings.len() {
                    let target_s = ch.siblings[s].submitted_fence.load(Ordering::Acquire);
                    if target_s != 0 {
                        let sv = ch.siblings[s].sem_cpu_va.load(Ordering::Acquire);
                        if sv == 0 {
                            // No observation is available for this live
                            // sibling. Keep the last confirmed value.
                            done = not;
                            break;
                        } else {
                            let cs = unsafe { core::ptr::read_volatile(sv as *const u64) } as u32;
                            if cs.wrapping_sub(target_s) >= 0x8000_0000 {
                                // Sibling is still behind target_s: cap done at cs if cs < done.
                                if done.wrapping_sub(cs) < 0x8000_0000 {
                                    done = cs;
                                }
                            }
                        }
                    }
                    s += 1;
                }
                if done != not && done.wrapping_sub(not) < 0x8000_0000 {
                    if ch
                        .notified_fence
                        .compare_exchange(not, done, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok()
                    {
                        ch.pending_since_us.store(now_us, Ordering::Release);
                        ch.hung_logged.store(0, Ordering::Release);
                        if done == sub {
                            ch.stall_fence.store(0, Ordering::Release);
                        }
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
                        if let Some(ref ud) = ch.userd_dma {
                            let up = ud.as_ptr().cast::<u32>();
                            let gget = unsafe { core::ptr::read_volatile(up.add(0x88 / 4)) };
                            let gput = unsafe { core::ptr::read_volatile(up.add(0x8c / 4)) };
                            let pget = unsafe { core::ptr::read_volatile(up.add(0x44 / 4)) };
                            let pput = unsafe { core::ptr::read_volatile(up.add(0x40 / 4)) };
                            klog::record(
                                b"HwUd",
                                u64::from(gget),
                                u64::from(gput),
                                u64::from(pget),
                                u64::from(pput),
                            );
                        }
                        klog::record(
                            b"HwGr",
                            u64::from(bar.read32(0x0040_0700)),
                            u64::from(bar.read32(0x0040_0108)),
                            u64::from(bar.read32(0x0040_0704)),
                            u64::from(bar.read32(0x0040_0708)),
                        );
                        for (oci, och) in hw.channels.iter().enumerate() {
                            if och.in_use {
                                let osub = och.submitted_fence.load(Ordering::Acquire);
                                let onot = och.notified_fence.load(Ordering::Acquire);
                                if osub != onot {
                                    klog::record(
                                        b"HwCh",
                                        (oci as u64) | (u64::from(och.node_ordinal) << 16),
                                        u64::from(osub),
                                        u64::from(onot),
                                        u64::from(och.context_handle),
                                    );
                                }
                            }
                        }
                        klog::record(
                            b"HwMmu",
                            u64::from(bar.read32(0x0010_0e04)),
                            u64::from(bar.read32(0x0010_0e24)),
                            u64::from(bar.read32(0x0010_0e28)),
                            u64::from(bar.read32(0x0010_0e2c)),
                        );
                        if !session.is_null() {
                            unsafe { (*session).drain_async_events(bar) };
                        }
                    }
                }
            }
        }
    }

    any_pending
}

unsafe fn start_hw_completion_poller(ctx: &mut WddmAdapterContext) -> NtStatusRaw {
    let ptr = core::ptr::from_mut(ctx);
    unsafe { (*ptr).poller.start(ptr.cast(), hw_completion_poller) }
}

/// Publish and install under the same short lock used by CPU paging.
#[inline(never)]
unsafe fn install_private_root(
    state_lock: &SpinLock,
    state: &mut WddmState,
    handle: u32,
    pa: u64,
    pde: u64,
) -> Option<()> {
    let root = unsafe { crate::nt::MmMapIoSpaceEx(pa, 0x1000, crate::nt::PAGE_READWRITE) };
    if root.is_null() {
        return None;
    }
    let result = {
        let _guard = unsafe { state_lock.lock_raise_to_dpc() };
        let result = state.publish_context_root(handle, pa, pde);
        if result.is_ok() {
            unsafe {
                core::ptr::write_volatile(
                    root.cast::<u64>().add(crate::hw_exec::KMD_PD2_INDEX),
                    pde,
                )
            };
            core::sync::atomic::fence(Ordering::SeqCst);
        }
        result
    };
    unsafe { crate::nt::MmUnmapIoSpace(root, 0x1000) };
    result.ok()
}

/// Sample under state_lock while holding gsp_lock. The channel owning
/// a retiring directory must already have withdrawn its publication.
#[inline(never)]
fn retained_directories(batches: &paging::Batches<256>, tracking: &[scheduler::Tracking]) -> u64 {
    tracking.iter().fold(batches.directories(), |mask, lane| {
        mask | lane.directories()
    })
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
    let ap = segments::gmmu_aperture(arg.segment_id);
    let members = {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        ctx.wddm_state.gp_members(ctx_h)
    };
    klog::record(
        b"SetRootPT",
        u64::from(ctx_h),
        u64::from(arg.segment_id),
        arg.segment_offset,
        u64::from(arg.num_entries),
    );
    if ctx.hw_exec.is_null()
        || ctx.gsp_session.is_null()
        || arg.segment_offset == 0
        || ctx_h == 0
        || node_ord >= nv_win_core::wddm_state::SCHEDULER_NODES
    {
        return;
    }
    let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
    let hw = unsafe { &mut *ctx.hw_exec };
    let gsp = unsafe { &mut *ctx.gsp_session };
    // PageTableSegmentId is zero at all four levels on this adapter.
    let binding = if arg.segment_id == 0 && arg.num_entries as usize > crate::hw_exec::KMD_PD2_INDEX
    {
        let retained = {
            let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
            retained_directories(&ctx.paging_batches, &ctx.tracking)
        };
        unsafe { hw.bind_vaspace_live(gsp, &mut ctx.bar0_map, arg.segment_offset, retained, ap) }
    } else {
        None
    };
    let ready = binding.and_then(|idx| {
        let pde = hw.private_pde(idx)?;
        unsafe {
            install_private_root(
                &ctx.state_lock,
                &mut ctx.wddm_state,
                ctx_h,
                arg.segment_offset,
                pde,
            )?
        };
        // Keep the registered primary_bound paging path off on live silicon until
        // 0x5080 (NV50_DEFERRED_API_CLASS) and 0x906f0101 (GET_CLASS_ENGINE_ID)
        // are backed by real GSP-RM allocations rather than LocalChildren
        // (start_service binds subchannel 5 with local handle 1, which hangs
        // Node 5 on real GB202 PBDMA: 2474/2475 WATCHDOG 0x141).
        let ch = unsafe {
            hw.ensure_channel_live(gsp, &mut ctx.bar0_map, ctx_h, node_ord, idx, members)
        }?;
        let installed = hw.installed_directory(ch)?;
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        ctx.wddm_state
            .publish_installed(ctx_h, installed)
            .then_some(ch)
    });
    if ready.is_none() {
        // 621.01 0x14188903d..65 marks the context on failed dispatch.
        // The void DDI must not leave an older channel eligible for work.
        if let Some(i) = hw.find_channel(ctx_h) {
            hw.channels[i].ready = false;
        }
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        ctx.wddm_state.withdraw_context_root(ctx_h);
        klog::record(
            b"RootFail",
            u64::from(ctx_h),
            u64::from(node_ord),
            u64::from(members),
            u64::from(binding.is_some()),
        );
    }
    let retired = hw.take_retired_queue();
    drop(_gsp_guard);
    drop(retired);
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
    let first_page = if arg.number_of_pages == 0 || arg.p_cpu_host_aperture_pages.is_null() {
        0
    } else {
        unsafe { *arg.p_cpu_host_aperture_pages }
    };
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    NtStatus::from_nv_status(ctx.wddm_state.map_cpu_host_aperture(
        arg.h_allocation as u64,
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
    let first_page = if arg.number_of_pages == 0 || arg.p_cpu_host_aperture_pages.is_null() {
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
    // The runtime handle is an input, never a valid output on failure.
    // 621.01 1419093DF-3F9 writes the constructor result even when null.
    arg.h_hw_queue = core::ptr::null_mut();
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
        (*w).fence_mode = nv_win_core::rmapi::monitored_fence_mode(cw.node_ordinal);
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
    // 621.01 140E3B6EB-71F. Reject before changing queue state,
    // ringing a doorbell or publishing progress.
    if arg.dma_buffer_private_data.is_null()
        || arg.h_hw_queue.is_null()
        || arg.dma_buffer_virtual_address == 0
        || arg.dma_buffer_size == 0
    {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let hwq = unsafe { &*arg.h_hw_queue.cast::<WddmHwQueueWrapper>() };
    if hwq.adapter.cast() != miniport_device_context {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let hwq_h = hwq.handle;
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
    // 621.01 14188FAC5-FB19 checks the queue before any buffer or
    // fence state. A context alone does not authorize a signal.
    if unsafe { (*args).h_hw_queue.is_null() } {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let cw = unsafe { &*h_context.cast::<WddmContextWrapper>() };
    if cw.adapter.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *cw.adapter };
    let arg = unsafe { &mut *args };
    static SIG_MF_LOG: AtomicU32 = AtomicU32::new(0);
    if SIG_MF_LOG.fetch_add(1, Ordering::Relaxed) < 16 {
        klog::record(
            b"SigMF",
            (u64::from(arg.kernel_submission_type) << 32) | u64::from(arg.dma_size),
            arg.monitored_fence_gpu_va,
            arg.monitored_fence_value,
            arg.p_dma_buffer as u64,
        );
    }
    // 621.01 14190ddad: only KernelSubmissionType 0, 1, 2 are valid.
    match arg.kernel_submission_type {
        0 => {
            let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
            let _ = ctx
                .wddm_state
                .signal_monitored_fence(arg.monitored_fence_value);
            NtStatus::SUCCESS.raw()
        }
        1 | 2 => {
            // 14190de6a..de84: require floor(dma_size / 4) > 10 (>= 44 bytes).
            if !nv_win_core::scheduler::monitored_fence::has_sufficient_dma(arg.dma_size) {
                return 0xC01E_0001u32 as i32; // STATUS_GRAPHICS_INSUFFICIENT_DMA_BUFFER
            }
            if arg.p_dma_buffer.is_null() {
                return NtStatus::INVALID_PARAMETER.raw();
            }
            let qw = unsafe { &*arg.h_hw_queue.cast::<WddmHwQueueWrapper>() };
            let mut words = [0u32; nv_win_core::scheduler::monitored_fence::MAX_DWORDS];
            let count = nv_win_core::scheduler::monitored_fence::encode(
                qw.fence_mode,
                ctx.preemption_caps.wide_signal,
                arg.monitored_fence_gpu_va,
                arg.monitored_fence_value,
                arg.p_dma_buffer as usize,
                &mut words,
            );
            let ptr = arg.p_dma_buffer.cast::<u32>();
            for (i, &w) in words[..count].iter().enumerate() {
                unsafe {
                    core::ptr::write_volatile(ptr.add(i), w);
                }
            }
            let consumed = (count * 4) as u32;
            arg.p_dma_buffer = unsafe { ptr.add(count).cast() };
            arg.dma_size = arg.dma_size.saturating_sub(consumed);
            if !arg.p_dma_buffer_private_data.is_null() && arg.dma_buffer_private_data_size >= 8 {
                let priv_ptr = arg.p_dma_buffer_private_data.cast::<u32>();
                unsafe {
                    let prev = core::ptr::read_volatile(priv_ptr.add(1));
                    core::ptr::write_volatile(priv_ptr.add(1), prev.wrapping_add(consumed));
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
        _ => NtStatus::INVALID_PARAMETER.raw(),
    }
}

unsafe extern "system" fn dxgk_ddi_get_standard_allocation_driver_data(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgGetStandardAllocationDriverData,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let a = unsafe { &mut *args };
    // Type 6 is the WDDM 3.2 fence storage query. This WDDM 2.6
    // miniport has no such union member.
    if a.standard_allocation_type == 6 {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    use nv_win_core::{surface, wddm_state::AllocationInput};
    const BYTES: usize = AllocationInput::PRIVATE_BYTES;
    // A null output only asks for the allocation-private size (1418c9d5f).
    if a.p_allocation_private_driver_data.is_null() {
        a.allocation_private_driver_data_size = BYTES as u32;
        return NtStatus::SUCCESS.raw();
    }
    if (a.allocation_private_driver_data_size as usize) < BYTES {
        a.allocation_private_driver_data_size = BYTES as u32;
        return NtStatus::BUFFER_TOO_SMALL.raw();
    }
    // SAFETY: VidMm owns the validated output for this call. Each input
    // below is a separate, naturally aligned WDK type-specific structure.
    let out = unsafe { &mut *a.p_allocation_private_driver_data.cast::<[u8; BYTES]>() };
    surface::initialize(out);
    if a.physical_adapter_index != 0 || a.p_create_data.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let Some(words) = surface::input_words(a.standard_allocation_type) else {
        return NtStatus::INVALID_PARAMETER.raw();
    };
    // SAFETY: Access only the required prefix of the selected member.
    let data = unsafe { core::slice::from_raw_parts_mut(a.p_create_data.cast::<u32>(), words) };
    surface::generate(out, a.standard_allocation_type, data).raw()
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
    use nv_win_core::wddm_state::{
        context::{self, Creation, Factory, Ordinary},
        ordinary_members,
    };
    let rejected = NtStatus::NO_MEMORY.raw();
    // 140e0ec03..ee3c checks dispatch before touching hContext. There
    // is one physical member. Out-of-range bits are diagnostic if bit
    // zero is also present. Hardware queues are not advertised.
    let Some((_, descriptor)) =
        nv_win_core::rmapi::context_descriptor(arg.node_ordinal, ctx.preemption_caps)
    else {
        return rejected;
    };
    if arg.engine_affinity & 1 == 0
        || Factory::select(arg.flags, false, descriptor) != Some(Factory::Ordinary)
    {
        return rejected;
    }
    arg.h_context = core::ptr::null_mut();
    let private = if arg.private_driver_data.is_null() {
        None
    } else {
        let len = arg.private_driver_data_size as usize;
        if len != Factory::Ordinary.input_size() {
            return rejected;
        }
        // SAFETY: dxgkrnl supplies a writable CreateContext buffer for
        // this call. Decode at PASSIVE_LEVEL, outside state_lock.
        Some(unsafe { core::slice::from_raw_parts_mut(arg.private_driver_data.cast::<u8>(), len) })
    };
    let Some(request) = Ordinary::decode(arg.flags, descriptor, private.as_deref()) else {
        return rejected;
    };
    let mut grants = 0;
    if driver_settings::RUNLIST
        .admit(
            &mut driver_settings::Roles,
            arg.node_ordinal,
            request.class,
            request.role_request(),
            &mut grants,
        )
        .is_err()
    {
        return rejected;
    }
    let Some(limit_ms) = request.timing(ctx.preemption_caps.context_timeout()) else {
        return rejected;
    };
    let policy = context::Policy {
        class: request.class,
        primary_flags: request.primary_flags(),
        grants,
        limit_ms,
    };
    let gp = match private.as_deref() {
        Some(p) if request.class != 0 => {
            let Some(gp) = GpContext::decode(p) else {
                return rejected;
            };
            Some((gp, ordinary_members(p)))
        }
        _ => None,
    };
    let raw = unsafe {
        ExAllocatePool2(
            POOL_FLAG_NON_PAGED,
            size_of::<WddmContextWrapper>(),
            NVWIN_POOL_TAG,
        )
    };
    if raw.is_null() {
        return rejected;
    }
    let mut caps = arg.context_info.caps;
    let admission = {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let state = &mut ctx.wddm_state;
        state
            .create_context(dev.handle, arg.node_ordinal, arg.engine_affinity)
            .ok()
            .and_then(|handle| {
                let accepted = request
                    .preference
                    .is_none_or(|b| state.select_context_cap(dev.handle, b));
                caps = context::context_caps(caps, Factory::Ordinary, request.preference, accepted);
                if accepted
                    && request
                        .peer
                        .is_none_or(|name| state.has_context_peer(handle, name))
                {
                    let bound = gp.is_none_or(|(info, members)| {
                        if !state.bind_gp(handle, info) {
                            return false;
                        }
                        state.publish_standalone_members(handle, members);
                        true
                    });
                    if bound {
                        // The current topology uses a fresh primary. No
                        // per-adapter shared-channel fallback is published.
                        let channel = Some(policy.primary_flags as u8);
                        if let Some(limits) = request.requested.resolve(
                            request.mode,
                            channel,
                            true,
                            state.context_count(),
                        ) && (request.class != 0 || state.publish_system_context(handle))
                        {
                            state.set_context_policy(handle, policy);
                            return Some((handle, limits));
                        }
                    }
                }
                let _ = state.destroy_context(handle);
                None
            })
    };
    arg.context_info.caps = caps;
    let Some((handle, limits)) = admission else {
        unsafe { ExFreePoolWithTag(raw, NVWIN_POOL_TAG) };
        return rejected;
    };
    let sizes = Creation::Ordinary {
        limits,
        class: request.class,
        physical: 0,
    }
    .finish(descriptor, arg.flags & 4 != 0);
    let out = &mut arg.context_info;
    out.dma_buffer_size = sizes.dma;
    out.allocation_list_size = sizes.allocations;
    out.patch_location_list_size = sizes.patches;
    out.dma_buffer_segment_set = segments::APERTURE_MASK;
    out.dma_buffer_private_data_size = context::private_capacity(ctx.platform.os.build);
    if let Some(p) = private {
        // 1418d9f30 + 140e49ca0 (`ctxroles.out:82`, `ctxresolve.out:66`):
        // channel RM handles are not allocated yet (leave 0, never fabricate
        // a software handle). Virtual-capable contexts (`flags & 4` with
        // descriptor bit 16) advertise bit 7 (`0x80` -> `+0xD80 = 1`) so
        // `nvwgf2umx.dll` (`+0x1ed79c -> +0x1ef110`) allocates the separate
        // GPU-resident GPFIFO ring (`h20`) instead of clamping inline
        // private-data GPFIFO capacity to `(0x354 - 0x354) >> 6 == 0`.
        let virtual_node = (arg.flags & 4) != 0 && (descriptor & 0x1_0000) != 0;
        let engine_flags = if virtual_node {
            descriptor | 0x80
        } else {
            descriptor
        };
        let channel_value =
            context::channel_gpfifo_limit(engine_flags, crate::hw_exec::GPFIFO_ENTRIES);
        // 141925f70 (`ctxresolve.out:68`): `+0xD90` (`provider_value`) supplies
        // a dedicated reserved GPU VA base (isolated from KMD's own GR context
        // buffers at `KMD_GR_VA_BASE`); `nvwgf2umx.dll` (`+0x1eeaaa`,
        // `vtable+0x620`) forwards it to `nvrtum64.dll` (`+0x534df`), which
        // aborts `CreateStateObject` initialization if zero.
        let provider_value = if virtual_node {
            crate::hw_exec::KMD_UMD_PROVIDER_VA_BASE
        } else {
            0
        };
        context::write_private_channel(
            p,
            Some(context::ChannelInfo {
                id_130: 0,
                id_08: 0,
                id_10: 0,
                channel_flags: 0,
                engine_flags,
                role: request.class,
                provider_value,
                role_value: 0,
                channel_value,
            }),
        );
    }
    // SAFETY: one fresh allocation, published only after all fallible steps.
    unsafe {
        raw.cast::<WddmContextWrapper>().write(WddmContextWrapper {
            device: h_device as usize,
            factory: Factory::Ordinary,
            adapter: dev.adapter,
            handle,
            node_ordinal: arg.node_ordinal,
            physical_adapter: 0,
            policy,
        })
    };
    arg.h_context = raw;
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
        // 14187E97C..E9AC diagnoses the absent owner and skips dispatch.
        klog::record(
            b"NullCtx",
            NtStatus::INVALID_PARAMETER.raw() as u32 as u64,
            0,
            0,
            0,
        );
        return NtStatus::SUCCESS.raw();
    }
    let w = unsafe { &*h_context.cast::<WddmContextWrapper>() };
    paging_summary();
    if !w.adapter.is_null() {
        let ctx = unsafe { &mut *w.adapter };
        if let Some(lane) = gp_lane(w.node_ordinal, w.physical_adapter) {
            klog::record(
                b"DestrCtx",
                u64::from(w.handle),
                u64::from(w.node_ordinal),
                u64::from(ctx.lanes[lane].submitted.load(Ordering::Acquire)),
                u64::from(ctx.lanes[lane].completed.load(Ordering::Acquire)),
            );
        }
        if !ctx.hw_exec.is_null() {
            let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
            let gsp_opt = if ctx.gsp_session.is_null() {
                None
            } else {
                Some(unsafe { &mut *ctx.gsp_session })
            };
            let retained = {
                let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                ctx.wddm_state.withdraw_context_root(w.handle);
                let hw = unsafe { &*ctx.hw_exec };
                for (i, records) in ctx.tracking.iter_mut().enumerate() {
                    if records.outstanding() != 0 {
                        retire_submissions(
                            CompletionTarget {
                                interface: &ctx.dxgk_interface,
                                dpc: &ctx.dpc,
                                lane: &ctx.lanes[i],
                                index: i,
                                emulator: ctx.emulator,
                            },
                            records,
                            Some(hw),
                            &mut ctx.paging_batches.progress,
                            &ctx.paging_events,
                        );
                        records.withdraw(w.handle);
                    }
                }
                retained_directories(&ctx.paging_batches, &ctx.tracking)
            };
            unsafe {
                (*ctx.hw_exec).destroy_channel(gsp_opt, &mut ctx.bar0_map, retained, w.handle)
            };
            let retired = unsafe { (*ctx.hw_exec).take_retired_queue() };
            drop(_gsp_guard);
            drop(retired);
        }
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        ctx.paging_batches.discard_context(h_context as usize);
        let _ = ctx.wddm_state.destroy_context(w.handle);
    }
    unsafe { ExFreePoolWithTag(h_context, NVWIN_POOL_TAG) };
    NtStatus::SUCCESS.raw()
}

// Temporary VM measurement. Retain only counts and first failing shapes.
// Counters 0..17 are raw WDK op frequencies, 18..23 DMA emission
// for transfer/fill/signal and submission with a nonempty range.
// 24..27 classify fills, 28..31 count lost DMA ranges and rejected ops.
static PG_OBS: [AtomicU32; 32] = [const { AtomicU32::new(0) }; 32];
static PG_FIRST: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];

fn pg_hit(i: usize) -> u32 {
    PG_OBS[i].fetch_add(1, Ordering::Relaxed)
}

#[inline(never)]
fn paging_summary() {
    static LAST: AtomicU32 = AtomicU32::new(0);
    let n = PG_OBS[9]
        .load(Ordering::Relaxed)
        .wrapping_add(PG_OBS[8].load(Ordering::Relaxed))
        .wrapping_add(PG_OBS[16].load(Ordering::Relaxed))
        .wrapping_add(PG_OBS[31].load(Ordering::Relaxed))
        .wrapping_add(PG_OBS[21].load(Ordering::Relaxed));
    if LAST.swap(n, Ordering::Relaxed) == n {
        return;
    }
    let get = |n: usize| u64::from(PG_OBS[n].load(Ordering::Relaxed));
    for (i, label) in [
        b"Page0", b"Page1", b"Page2", b"Page3", b"Page4", b"Page5", b"Page6", b"Page7",
    ]
    .iter()
    .enumerate()
    {
        klog::record(
            *label,
            get(4 * i),
            get(4 * i + 1),
            get(4 * i + 2),
            get(4 * i + 3),
        );
    }
    for (i, f) in PG_FIRST.iter().enumerate() {
        let v = f.swap(0, Ordering::Relaxed);
        if v != 0 {
            klog::record(b"PageDif", i as u64, u64::from(v), 0, 0);
        }
    }
}

#[inline(never)]
fn paging_result(arg: &DxgkArgBuildPagingBuffer, before: Pvoid, i: usize, valid: bool) {
    if arg.p_dma_buffer != before {
        pg_hit(18 + i);
    } else if valid && pg_hit(28 + i) == 0 {
        let shape = u32::from(before.is_null())
            | (u32::from(arg.dma_buffer_gpu_va == 0) << 1)
            | (u32::from(arg.dma_buffer_gpu_va < 0x10000) << 2)
            | (u32::from(arg.p_dma_buffer_private_data.is_null()) << 3)
            | (u32::from(arg.h_system_context.is_null()) << 4)
            | (u32::from(arg.dma_buffer_gpu_va >> 32 != 0) << 5)
            | (u32::from(arg.dma_buffer_write_offset != 0) << 6)
            | (arg.dma_size.min(0x7fffff) << 8);
        PG_FIRST[i].store(shape | 0x8000_0000, Ordering::Relaxed);
    }
}

/// WDK supplies disjoint writable DMA and private ranges for the callback.
/// With the declared aperture VidMm supplies the DMA mapping at build time.
#[inline(never)]
unsafe fn build_page_dma(
    ctx: &mut WddmAdapterContext,
    arg: &mut DxgkArgBuildPagingBuffer,
    cmd: Option<paging::Command>,
    accounting: Option<(
        &mut paging::accounting::Charge,
        paging::accounting::Mode,
        u32,
    )>,
) -> Result<(), NtStatusRaw> {
    unsafe {
        build_dma_with(ctx, arg, |ctx, id, packet, dma, private| {
            let _guard = ctx.state_lock.lock_raise_to_dpc();
            let n = ctx
                .paging_batches
                .issue_with(id, packet, cmd, dma, private, || {
                    if let Some((charge, mode, size)) = accounting {
                        charge.update(mode, size, &mut ctx.allocations.bytes, None);
                    }
                })?;
            Ok((n, ()))
        })
    }
}

/// The build operation owns its lock scope. In particular, do not hold
/// state_lock while reading page-table input arrays at PASSIVE_LEVEL.
/// The callback returns the consumed extent separately from its progress.
#[inline(never)]
unsafe fn build_dma_with<R>(
    ctx: &mut WddmAdapterContext,
    arg: &mut DxgkArgBuildPagingBuffer,
    build: impl FnOnce(
        &mut WddmAdapterContext,
        paging::Identity,
        &mut paging::builder::Packet,
        &mut [u32],
        &mut [u8],
    ) -> Result<(usize, R), paging::Error>,
) -> Result<R, NtStatusRaw> {
    if arg.p_dma_buffer.is_null()
        || arg.p_dma_buffer_private_data.is_null()
        || (arg.dma_buffer_private_data_size as usize) < paging::PRIVATE_SIZE
        || arg.p_dma_buffer as usize & 3 != 0
    {
        klog::record(
            b"PgBuild",
            u64::from(arg.operation),
            u64::from(arg.dma_size),
            u64::from(arg.dma_buffer_private_data_size),
            u64::from(arg.p_dma_buffer.is_null()),
        );
        return Err(NtStatus::INVALID_PARAMETER.raw());
    }
    // VidMm retains the system context and private block throughout the
    // call. Context creation records the factory separately from class.
    let Some(system) = (unsafe { arg.h_system_context.cast::<WddmContextWrapper>().as_ref() })
    else {
        return Err(NtStatus::INVALID_PARAMETER.raw());
    };
    if !core::ptr::eq(system.adapter, ctx) || system.physical_adapter != 0 {
        return Err(NtStatus::INVALID_PARAMETER.raw());
    }
    let Some((_, paging_flags)) = nv_win_core::rmapi::context_descriptor(
        nv_win_core::wddm_state::PAGING_NODE,
        ctx.preemption_caps,
    ) else {
        return Err(NtStatus::NOT_SUPPORTED.raw());
    };
    let cap = arg
        .dma_size
        .min(paging::DMA_SIZE.saturating_sub(arg.dma_buffer_write_offset)) as usize;
    let cursor = arg.p_dma_buffer as usize;
    let dma = unsafe { core::slice::from_raw_parts_mut(arg.p_dma_buffer.cast::<u32>(), cap / 4) };
    let private = unsafe {
        core::slice::from_raw_parts_mut(
            arg.p_dma_buffer_private_data.cast::<u8>(),
            paging::PRIVATE_SIZE,
        )
    };
    let id = paging::Identity {
        context: arg.h_system_context as usize,
        private: arg.p_dma_buffer_private_data as usize,
        base: arg.dma_buffer_gpu_va,
    };
    let mut packet = paging::builder::Packet {
        device: system.device,
        cursor,
        offset: arg.dma_buffer_write_offset,
        capacity: arg.dma_size,
        engine: paging::builder::Engine {
            member: system.physical_adapter,
            virtual_context: system.factory == nv_win_core::wddm_state::context::Factory::Virtual,
            paging_flags,
            wide_signal: ctx.preemption_caps.wide_signal,
        },
    };
    let result = build(ctx, id, &mut packet, dma, private);
    let (n, progress) = match result {
        Ok(n) => n,
        Err(paging::Error::Full) => return Err(0xc01e_0001u32 as i32),
        Err(paging::Error::Invalid) => {
            klog::record(
                b"PgBuild",
                u64::from(arg.operation),
                u64::from(arg.dma_size),
                u64::from(arg.dma_buffer_private_data_size),
                u64::from(arg.dma_buffer_gpu_va == 0) << 8,
            );
            return Err(NtStatus::INVALID_PARAMETER.raw());
        }
    };
    // A partial table copy publishes its real cursor before the caller
    // requests a new buffer. The private cursor remains unchanged.
    core::sync::atomic::fence(Ordering::Release);
    arg.dma_size = packet.capacity;
    arg.p_dma_buffer = unsafe { arg.p_dma_buffer.cast::<u8>().add(n).cast() };
    Ok(progress)
}

unsafe extern "system" fn dxgk_ddi_build_paging_buffer(
    miniport_device_context: Pvoid,
    args: *mut DxgkArgBuildPagingBuffer,
) -> NtStatusRaw {
    use crate::sync::DispatchMutex;
    use paging::manager::{outer, Route};
    // 14187a710. Before manager dispatch the outer status is zero.
    if miniport_device_context.is_null() || args.is_null() {
        return NtStatus::SUCCESS.raw();
    }
    let ctx = miniport_device_context.cast::<WddmAdapterContext>();
    let arg = unsafe { &mut *args.cast::<DxgkArgBuildPagingBuffer>() };
    if arg.h_system_context.is_null() || !unsafe { (*ctx).access.running() } {
        return NtStatus::SUCCESS.raw();
    }
    // SAFETY: BuildPagingBuffer runs at PASSIVE_LEVEL. The adapter and
    // both embedded mutexes remain resident throughout this callback.
    // 140e38cb0 precedes 14194ad04. Never wait under state_lock.
    let Some(_dispatch) =
        (unsafe { DispatchMutex::acquire_resident(&raw const (*ctx).dispatch_mutex) })
    else {
        return NtStatus::UNSUCCESSFUL.raw();
    };
    let Some(_manager) =
        (unsafe { DispatchMutex::acquire_resident(&raw const (*ctx).paging_mutex) })
    else {
        return NtStatus::UNSUCCESSFUL.raw();
    };
    let route = unsafe {
        (*ctx)
            .paging_stops
            .route(arg.operation, (*ctx).model.adapter())
    };
    let status = match route {
        Err(stopped) => return stopped.raw(),
        Ok(Route::Reject(e)) => {
            if pg_hit(31) == 0 {
                PG_FIRST[3].store(arg.operation | 0x8000_0000, Ordering::Relaxed);
            }
            paging_summary();
            outer(e).raw()
        }
        // This adapter negotiates WDDM 2.6. Do not translate a missing
        // newer handler or local service failure into a successful build.
        Ok(Route::MapAperture2) => NtStatus::NOT_SUPPORTED.raw(),
        Ok(Route::Operation(operation)) => unsafe { dispatch_paging(&mut *ctx, arg, operation) },
    };
    // 14194af73. No early exit here, even after a failed or empty build.
    unsafe {
        (*ctx).paging_counts.finish(arg.dma_size);
        (*ctx).paging_events.rearm();
    }
    status
}

#[inline(never)]
unsafe fn dispatch_paging(
    ctx: &mut WddmAdapterContext,
    arg: &mut DxgkArgBuildPagingBuffer,
    operation: nv_win_core::wddm_state::PagingOperation,
) -> NtStatusRaw {
    use nv_win_core::wddm_state::PagingOperation;
    pg_hit(arg.operation as usize);
    let before = arg.p_dma_buffer;
    match operation {
        PagingOperation::UpdatePageTable => {
            if let Err(status) = unsafe { page_table::apply(ctx, arg) } {
                return status.raw();
            }
        }
        PagingOperation::FlushTlb => {
            if let Err(status) = unsafe { page_table::flush(ctx, arg) } {
                return status;
            }
        }
        PagingOperation::FillVirtual => {
            // DXGK_OPERATION_VIRTUAL_FILL, 621.01 0x14199eb30, 0x141999530.
            // Emit Blackwell DMA_COPY (0xcab5, subch 4) REMAP_CONST_A fill commands into p_dma_buffer.
            let fv = unsafe {
                core::ptr::read(arg.payload.as_ptr().cast::<DxgkBuildPagingFillVirtual>())
            };
            let dst_base = fv.destination_virtual_address;
            let total = fv.fill_size_in_bytes;
            let pat = fv.fill_pattern;
            if pat != 0 {
                pg_hit(24);
            }
            if fv.h_allocation.is_null() {
                pg_hit(25);
            }
            if total >= 0x400000 {
                pg_hit(26);
            }
            if arg.dma_buffer_gpu_va == 0 {
                pg_hit(27);
            }
            if let Err(e) = unsafe { allocation::fill(ctx, arg, &fv) } {
                return e;
            }
            paging_result(arg, before, 1, dst_base != 0 && total >= 4);
        }
        PagingOperation::TransferVirtual => {
            // DXGK_OPERATION_VIRTUAL_TRANSFER (WDDM 2.0+):
            // Emit Blackwell DMA_COPY (0xcab5, subch 4) linear pitch copy into p_dma_buffer.
            let tv = unsafe {
                core::ptr::read(
                    arg.payload
                        .as_ptr()
                        .cast::<DxgkBuildPagingTransferVirtual>(),
                )
            };
            let src_base = tv.source_virtual_address;
            let dst_base = tv.destination_virtual_address;
            let total = tv.transfer_size_in_bytes;
            if total != 0 {
                let cmd = paging::Command::Transfer {
                    src: src_base,
                    dst: dst_base,
                    bytes: total,
                    direction: tv.transfer_direction,
                };
                if let Err(e) = unsafe { build_page_dma(ctx, arg, Some(cmd), None) } {
                    return e;
                }
            }
            paging_result(arg, before, 0, src_base != 0 && dst_base != 0 && total != 0);
        }
        PagingOperation::Discard => {
            if let Err(e) = unsafe { allocation::discard(ctx, arg) } {
                return e.raw();
            }
        }
        PagingOperation::MapAperture | PagingOperation::UnmapAperture => {
            // Aperture map/unmap. WDDM 2.6 does not expose MAP_APERTURE_SEGMENT2.
            crate::hw_exec::flush_tlb_gb202(&mut ctx.bar0_map);
        }
        PagingOperation::InitContextResource => {
            // DXGK_OPERATION_INIT_CONTEXT_RESOURCE (stock 0x14194aeee)
        }
        PagingOperation::UpdateContextAllocation => {
            // DXGK_OPERATION_UPDATE_CONTEXT_ALLOCATION (stock 0x14194af08)
            crate::hw_exec::flush_tlb_gb202(&mut ctx.bar0_map);
        }
        PagingOperation::NotifyResidency => {
            // 1419977c0 starts the builder even on the CPU-only route.
            if let Err(status) = unsafe { build_page_dma(ctx, arg, None, None) } {
                return status;
            }
            if let Err(status) = unsafe { allocation::notify(ctx, arg) } {
                return status.raw();
            }
        }
        PagingOperation::SignalMonitoredFence => {
            let cmd = paging::Command::Signal {
                dst: arg.payload[0],
                value: arg.payload[1],
            };
            if let Err(e) = unsafe { build_page_dma(ctx, arg, Some(cmd), None) } {
                return e;
            }
            paging_result(arg, before, 2, true);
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
        // 621.01 140DE272E-27BA, no submission and no notification.
        return NtStatus::SUCCESS.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let arg = unsafe { &*args };
    let fence_id = arg.submission_fence_id;
    let (ch, node_ord, physical, policy, original_device) = if arg.h_context.is_null() {
        (
            0u32,
            arg.node_ordinal,
            arg.engine_ordinal,
            Default::default(),
            0,
        )
    } else {
        let cw = unsafe { &*arg.h_context.cast::<WddmContextWrapper>() };
        (
            cw.handle,
            cw.node_ordinal,
            cw.physical_adapter,
            cw.policy,
            cw.device,
        )
    };
    let eng_ord = arg.engine_ordinal;
    let start = arg.dma_buffer_submission_start_offset;
    let end = arg.dma_buffer_submission_end_offset;
    let Some(sub_len) = end.checked_sub(start) else {
        return NtStatus::SUCCESS.raw();
    };
    let (Some(lane), Some(i)) = (gp_lane(node_ord, physical), gp_lane(node_ord, eng_ord)) else {
        return NtStatus::SUCCESS.raw();
    };
    let entry = if sub_len != 0 {
        let Some(va) = arg.dma_buffer_virtual_address.checked_add(u64::from(start)) else {
            return NtStatus::SUCCESS.raw();
        };
        if ch == 0 || arg.dma_buffer_virtual_address < 0x10000 || sub_len < 8 || sub_len & 3 != 0 {
            return NtStatus::SUCCESS.raw();
        }
        let Ok(gp) = nv_win_core::channels::GpEntry::encode(
            nv_win_core::channels::HostFormat::Hopper { segment_base: 0 },
            va,
            sub_len,
            false,
        ) else {
            return NtStatus::SUCCESS.raw();
        };
        Some(gp.0)
    } else {
        None
    };
    // 140de23a0 hides negative dispatcher status. This does not
    // constitute an observation of the requested fence.
    if ctx.hw_exec.is_null() {
        return NtStatus::SUCCESS.raw();
    }
    let source = RecordSource {
        paging: None,
        policy,
        kind: unsafe {
            private_kind(
                arg.dma_buffer_private_data,
                arg.dma_buffer_private_data_size,
            )
        },
        present: !arg.dma_buffer_private_data.is_null(),
        contextless: arg.flags & 0x40 != 0,
    };
    let owner = GspLockGuard::try_acquire(&ctx.gsp_lock);
    let hw = ctx.hw_exec;
    // Under the lifetime guard, distinguish an absent channel from
    // one still waiting for descriptor and completion ring space.
    let wait_for_ring = owner.is_some()
        && entry.is_some()
        && unsafe {
            let hw = &*hw;
            hw.find_channel(ch)
                .is_some_and(|id| !hw.group_ready(id, fence_id, 0, 1, false, &[]))
        };
    let ticket;
    {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let head = ctx.d3d_q_head.load(Ordering::Acquire);
        let tail = ctx.d3d_q_tail.load(Ordering::Acquire);
        let defer = head != tail || owner.is_none() || wait_for_ring;
        if ctx.tracking[i].full() || (defer && !scheduler::slot_available(head, tail)) {
            return NtStatus::SUCCESS.raw();
        }
        let seq = reserve_gp_sequence(&mut ctx.gp_sequences, lane).unwrap();
        ticket = source.queue(
            &ctx.lanes[i],
            &mut ctx.tracking[i],
            seq,
            fence_id,
            ch,
            defer,
        );
        let _ = ctx.wddm_state.submit_command(ch, fence_id, false);
        if defer {
            let slot = &mut ctx.d3d_q[scheduler::dispatch_slot(tail)];
            slot.ticket = ticket;
            slot.kind = scheduler::SUBMIT;
            slot.legacy = true;
            slot.sequence = seq;
            slot.lane = lane as u8;
            slot.indexed = false;
            slot.original_device = original_device;
            slot.ch = ch;
            slot.node_ord = node_ord;
            slot.eng_ord = eng_ord;
            slot.fence_id = fence_id;
            slot.gp_va = 0;
            slot.gp_count = 0;
            slot.sub_n = 0;
            slot.pre_n = u16::from(entry.is_some());
            slot.pre_gp[0] = entry.unwrap_or(0);
            ctx.lanes[i].queued.fetch_add(1, Ordering::AcqRel);
            ctx.d3d_q_tail
                .store(tail.wrapping_add(1), Ordering::Release);
            return NtStatus::SUCCESS.raw();
        }
    }
    let hw = unsafe { &mut *hw };
    let selected = entry.and_then(|_| hw.find_channel(ch));
    let done = if let Some(gp) = entry {
        if let Some(ch_idx) = selected {
            if !issue_record(
                &ctx.state_lock,
                &mut ctx.tracking[i],
                ticket,
                hw.channels[ch_idx].chan_handle,
            ) {
                return NtStatus::SUCCESS.raw();
            }
            crate::hw_exec::flush_tlb_gb202(&mut ctx.bar0_map);
            Some(unsafe {
                hw.submit_async(&mut ctx.bar0_map, ch_idx, &[gp], fence_id, eng_ord, 5_000)
            })
        } else {
            None
        }
    } else {
        issue_record(&ctx.state_lock, &mut ctx.tracking[i], ticket, 0).then_some(true)
    };
    {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let records = &mut ctx.tracking[i];
        if let Some(finished) = done {
            if records.end_issue(ticket, finished) {
                if let Some(index) = selected {
                    hw.publish_channel(lane, index, false, original_device, ch);
                }
            }
        } else if let Some(r) = records.record(ticket) {
            r.check_channel(false, true);
        }
        retire_submissions(
            CompletionTarget {
                interface: &ctx.dxgk_interface,
                dpc: &ctx.dpc,
                lane: &ctx.lanes[i],
                index: i,
                emulator: ctx.emulator,
            },
            records,
            Some(hw),
            &mut ctx.paging_batches.progress,
            &ctx.paging_events,
        );
    }
    drop(owner);
    klog::record(
        b"Submit",
        u64::from(fence_id),
        u64::from(node_ord),
        u64::from(sub_len),
        arg.dma_buffer_virtual_address,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_submit_command_virtual(
    miniport_device_context: Pvoid,
    args: *const DxgkArgSubmitCommandVirtual,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        // This wrapper has a different contract from legacy submit.
        return NtStatus::NOT_SUPPORTED.raw();
    }
    let arg = unsafe { &*args };
    // 621.01 1418A39CF -> 140E3BD96-BE2C. Check presence before
    // interpreting the reusable private block or reserving a GP sequence.
    if arg.dma_buffer_private_data.is_null() {
        return NtStatus::NOT_SUPPORTED.raw();
    }
    if arg.h_context.is_null() && arg.flags & 0x40 == 0 {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let (mut ch, node_ord, physical, mut policy, original_device) = if arg.h_context.is_null() {
        (
            0,
            arg.node_ordinal,
            arg.engine_ordinal,
            Default::default(),
            0,
        )
    } else {
        let w = unsafe { &*arg.h_context.cast::<WddmContextWrapper>() };
        (
            w.handle,
            w.node_ordinal,
            w.physical_adapter,
            w.policy,
            w.device,
        )
    };
    let Some(lane) = gp_lane(node_ord, physical) else {
        return NtStatus::INVALID_PARAMETER.raw();
    };
    let fence_id = arg.submission_fence_id;
    let mut indexed = false;
    let eng_ord = arg.engine_ordinal;
    if arg.flags & 1 != 0 {
        pg_hit(21);
        if arg.dma_buffer_size != 0 && arg.dma_buffer_virtual_address != 0 {
            pg_hit(22);
        }
    }
    static PG_INTERVAL: AtomicU32 = AtomicU32::new(0);
    if PG_INTERVAL
        .fetch_add(1, Ordering::Relaxed)
        .is_multiple_of(1024)
    {
        paging_summary();
    }

    // Decode pre-encoded 64-bit Blackwell GPFIFO entries from nvcuda64.dll's NVDA private data.
    // CRITICAL: use `dma_buffer_umd_private_data_size` (actual UMD payload copied by dxgkrnl),
    // NOT `dma_buffer_private_data_size` (full reusable 0x400 kernel buffer with stale tail bytes!).
    let mut gp_entries = [0u64; nv_win_core::wddm_state::INLINE_GP_CAPACITY];
    let mut gp_count = 0usize;
    let mut d3d_gp_va = 0u64;
    let mut d3d_gp_count = 0u32;
    let mut d3d_sub_n = 0u8;
    let mut d3d_pre_n = 0u8;
    let mut d3d_sub_counts = [0u32; GP_CHANNELS];
    let mut d3d_sub_offsets = [0u32; GP_CHANNELS];
    let mut d3d_has_extra = false;
    let umd_priv_sz = if arg.dma_buffer_umd_private_data_size != 0 {
        arg.dma_buffer_umd_private_data_size
            .min(arg.dma_buffer_private_data_size)
    } else {
        arg.dma_buffer_private_data_size
    };
    let mut kind = unsafe { private_kind(arg.dma_buffer_private_data, umd_priv_sz) };
    // The KMD paging path owns its own fixed-size data. UMD payloads
    // and the contiguous fallback are distinct from the private ranges.
    let paging_dma = arg.flags & 1 != 0 && arg.dma_buffer_size != 0;
    if arg.flags & 1 == 0 && !arg.dma_buffer_private_data.is_null() && umd_priv_sz >= 0x10 {
        let pdata = unsafe {
            core::slice::from_raw_parts(
                arg.dma_buffer_private_data.cast::<u8>(),
                umd_priv_sz as usize,
            )
        };
        let magic = u32::from_le_bytes(pdata[0..4].try_into().unwrap());
        if magic == nv_win_abi::wddm::NVL_ESC_SIGNATURE {
            // The effective converted record at 140e3c478 is type 1.
            kind = 1;
            let off = u32::from_le_bytes(pdata[0x0c..0x10].try_into().unwrap()) as usize;
            let h18_hdr = if pdata.len() >= 0x1c {
                u32::from_le_bytes(pdata[0x18..0x1c].try_into().unwrap())
            } else {
                0
            };
            let h20_hdr = if pdata.len() >= 0x28 {
                u64::from_le_bytes(pdata[0x20..0x28].try_into().unwrap())
            } else {
                0
            };
            // Exact stock nvlddmkm.sys 0x140e3c72a + 0x140e3cf3b..0x140e3cfc1:
            // inline GPFIFO entries at off == 0x354 are ONLY used when gp_va (pdata[0x20]) == 0,
            // and bounded by h18 (pdata[0x18]) so stale tail bytes are never read.
            if (off == 0x30 || (off == 0x354 && h20_hdr == 0)) && off + 8 <= pdata.len() {
                let count = if off == 0x354 { Some(h18_hdr) } else { None };
                gp_count = nv_win_core::wddm_state::decode_inline_gp(
                    &pdata[off..],
                    count,
                    &mut gp_entries,
                );
            }
            if gp_count == 0 && off >= 0x28 {
                // NVDA private data fields (nvlddmkm.sys 0x140e3c6a0 + 0x140e59173..0x140e595a0):
                // - pdata[0x18]: primary gp_count
                // - pdata[0x20]: GPU-resident GPFIFO array base VA
                // - pdata[0x28] bit 5 (0x20): context redirect -> pdata[0x164]
                // - pdata[0x170..0x270] + pdata[0x270]: prefix GP words and inclusive last index
                // - pdata[0x274]: TSG sub-channel count (0..=16)
                // - pdata[0x27c + s*8] / pdata[0x280 + s*8]: (u32 count, u32 byte_offset) for sub-channel s
                let redirect = if pdata.len() >= 0x168 && pdata[0x28] & 0x20 != 0 {
                    Some(u32::from_le_bytes(pdata[0x164..0x168].try_into().unwrap()))
                } else {
                    None
                };
                let effective = {
                    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                    let resolved = ctx.wddm_state.effective_gp(ch, redirect);
                    if let Some((id, _)) = resolved
                        && id != ch
                    {
                        let Some(target) = ctx.wddm_state.context_policy(id) else {
                            return NtStatus::INVALID_PARAMETER.raw();
                        };
                        policy = target;
                    }
                    resolved
                };
                if redirect.is_some() && effective.is_none() {
                    return NtStatus::INVALID_PARAMETER.raw();
                }
                let route = if let Some((target, role)) = effective {
                    ch = target;
                    role
                } else {
                    GpContext::default()
                };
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
                if h20 >= 0x10000 && (h20 & 7) == 0 {
                    d3d_gp_va = h20;
                    if h18 > 0 && h18 <= 65000 {
                        d3d_gp_count = h18;
                    } else if h18 > 65000 {
                        klog::record(
                            b"D3dBig",
                            u64::from(node_ord),
                            u64::from(fence_id),
                            u64::from(h18),
                            0,
                        );
                    }
                    // Translate once, before either the scratch or streaming producer.
                    // Slot zero of an indexed prefix is independent of the scalar flag.
                    // 0x140e3c80b, 0x140e39e09: explicit alternate channel
                    // has priority over the indexed producer.
                    let group = route.indexed()
                        && off == 0x354
                        && pdata.len() >= 0x2a
                        && (pdata[0x29] & 0x20) == 0;
                    // The resident path is entered only with gp_count == 0
                    // (0x140e3c72a..731). Reuse the inline staging space.
                    let prefix = gp_entries
                        .first_chunk_mut::<{ nv_win_core::wddm_state::GP_PREFIX_CAPACITY }>()
                        .unwrap();
                    match nv_win_core::wddm_state::decode_gp_prefix(pdata, group, prefix) {
                        Some(n) => {
                            indexed = group && n != 0;
                            d3d_pre_n = n as u8;
                            d3d_has_extra = n != 0;
                        }
                        None => return NtStatus::INVALID_PARAMETER.raw(),
                    }
                    // Multi-subchannel TSG table at pdata[0x274..] for ALL nodes (0x140e5920b..0x140e59597).
                    if group && pdata.len() >= 0x284 {
                        let sub_n = u32::from_le_bytes(pdata[0x274..0x278].try_into().unwrap());
                        if sub_n != 0 && route.mode == 1 && !indexed {
                            return NtStatus::INVALID_PARAMETER.raw();
                        }
                        if sub_n > 0 && sub_n as usize <= GP_CHANNELS {
                            let lim = sub_n as usize;
                            let mut s = 0usize;
                            while s < lim && 0x284 + s * 8 <= pdata.len() {
                                let sc = u32::from_le_bytes(
                                    pdata[0x27c + s * 8..0x280 + s * 8].try_into().unwrap(),
                                );
                                let so = u32::from_le_bytes(
                                    pdata[0x280 + s * 8..0x284 + s * 8].try_into().unwrap(),
                                ) & !7u32;
                                d3d_sub_counts[s] = sc;
                                d3d_sub_offsets[s] = so;
                                if sc > 0 && (s > 0 || d3d_gp_count == 0) {
                                    d3d_has_extra = true;
                                }
                                s += 1;
                            }
                            d3d_sub_n = s as u8;
                        }
                    }
                } else if pdata.len() >= 0x278 {
                    let first_pre = u64::from_le_bytes(pdata[0x170..0x178].try_into().unwrap());
                    let last_pre = u32::from_le_bytes(pdata[0x270..0x274].try_into().unwrap());
                    let sub_n = u32::from_le_bytes(pdata[0x274..0x278].try_into().unwrap());
                    if first_pre != 0 || last_pre != 0 || sub_n != 0 || h18 != 0 {
                        klog::record(
                            b"D3dNo20",
                            u64::from(node_ord),
                            u64::from(fence_id),
                            u64::from(h18),
                            (u64::from(sub_n) << 16) | u64::from(last_pre),
                        );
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
    if !paging_dma
        && kind != 1
        && gp_count == 0
        && d3d_gp_count == 0
        && !d3d_has_extra
        && arg.dma_buffer_virtual_address >= 0x10000
        && arg.dma_buffer_size >= 8
        && (arg.dma_buffer_size & 3) == 0
    {
        if let Ok(gp) = nv_win_core::channels::GpEntry::encode(
            nv_win_core::channels::HostFormat::Hopper { segment_base: 0 },
            arg.dma_buffer_virtual_address,
            arg.dma_buffer_size,
            false,
        ) {
            gp_entries[0] = gp.0;
            gp_count = 1;
        }
    }
    let Some(queue_index) = gp_lane(node_ord, eng_ord) else {
        return NtStatus::INVALID_PARAMETER.raw();
    };
    if ctx.hw_exec.is_null() {
        return NtStatus::NOT_SUPPORTED.raw();
    }
    let mut source = RecordSource {
        paging: None,
        policy,
        kind,
        present: true,
        contextless: arg.flags & 0x40 != 0,
    };
    let has_work = paging_dma || d3d_gp_count > 0 || d3d_has_extra || gp_count > 0;
    if !has_work && kind != 1 && arg.dma_buffer_size != 0 {
        // A nonempty unrepresentable input is not an ordering marker.
        return NtStatus::INVALID_PARAMETER.raw();
    }
    {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let head = ctx.d3d_q_head.load(Ordering::Acquire);
        let tail = ctx.d3d_q_tail.load(Ordering::Acquire);
        let records = &mut ctx.tracking[queue_index];
        if records.full() {
            return NtStatus::NO_MEMORY.raw();
        }
        if has_work || head != tail || records.outstanding() != 0 {
            if tail.wrapping_add(1) == head || !scheduler::slot_available(head, tail) {
                return NtStatus::NO_MEMORY.raw();
            }
            let slot = &mut ctx.d3d_q[scheduler::dispatch_slot(tail)];
            // The submitted base includes the prior flush offset. Select
            // only the newly flushed spans and snapshot them in the
            // reserved queue slot before publishing the sequence or tail.
            if paging_dma {
                let id = paging::Identity {
                    context: arg.h_context as usize,
                    private: arg.dma_buffer_private_data as usize,
                    base: arg.dma_buffer_virtual_address,
                };
                match ctx.paging_batches.take_snapshot(
                    id,
                    arg.dma_buffer_size,
                    arg.dma_buffer_private_data_size,
                    &mut slot.pre_gp,
                ) {
                    Ok((n, snapshot)) => {
                        source.paging = Some(snapshot);
                        // Batches::take_snapshot verified our KMD-owned type-zero
                        // descriptor even when WDDM reports zero UMD bytes.
                        source.kind = 0;
                        slot.pre_n = n as u16;
                        PG_OBS[23].fetch_add(n as u32, Ordering::Relaxed);
                    }
                    Err(_) => {
                        klog::record(
                            b"PgSub",
                            2 | (u64::from(id.base == 0) << 8) | (u64::from(id.private == 0) << 9),
                            u64::from(arg.dma_buffer_size),
                            u64::from(arg.dma_buffer_private_data_size),
                            u64::from(arg.dma_buffer_umd_private_data_size),
                        );
                        return NtStatus::INVALID_PARAMETER.raw();
                    }
                }
            } else {
                let n = if d3d_gp_count == 0 && !d3d_has_extra {
                    gp_count
                } else {
                    d3d_pre_n as usize
                };
                slot.pre_n = n as u16;
                slot.pre_gp[..n].copy_from_slice(&gp_entries[..n]);
            }
            let sequence = reserve_gp_sequence(&mut ctx.gp_sequences, lane).unwrap();
            slot.kind = scheduler::SUBMIT;
            slot.legacy = false;
            slot.ticket = source.queue(
                &ctx.lanes[queue_index],
                records,
                sequence,
                fence_id,
                ch,
                true,
            );
            slot.sequence = sequence;
            slot.lane = lane as u8;
            slot.indexed = indexed;
            slot.original_device = original_device;
            slot.ch = ch;
            slot.node_ord = node_ord;
            slot.eng_ord = eng_ord;
            slot.fence_id = fence_id;
            slot.gp_va = d3d_gp_va;
            slot.gp_count = d3d_gp_count;
            slot.sub_n = d3d_sub_n;
            slot.sub_counts = d3d_sub_counts;
            slot.sub_offsets = d3d_sub_offsets;
            let _ = ctx.wddm_state.submit_command(ch, fence_id, true);
            ctx.lanes[queue_index].queued.fetch_add(1, Ordering::AcqRel);
            ctx.d3d_q_tail
                .store(tail.wrapping_add(1), Ordering::Release);
            return NtStatus::SUCCESS.raw();
        }
        let seq = reserve_gp_sequence(&mut ctx.gp_sequences, lane).unwrap();
        let ticket = source.queue(&ctx.lanes[queue_index], records, seq, fence_id, ch, false);
        records.begin_issue(ticket, 0, scheduler_ticks());
        records.end_issue(ticket, true);
        let _ = ctx.wddm_state.submit_command(ch, fence_id, true);
        retire_submissions(
            CompletionTarget {
                interface: &ctx.dxgk_interface,
                dpc: &ctx.dpc,
                lane: &ctx.lanes[queue_index],
                index: queue_index,
                emulator: ctx.emulator,
            },
            records,
            None,
            &mut ctx.paging_batches.progress,
            &ctx.paging_events,
        );
    }
    NtStatus::SUCCESS.raw()
}

#[inline]
fn scheduler_ticks() -> u64 {
    unsafe { crate::nt::KeQueryPerformanceCounter(core::ptr::null_mut()) as u64 }
}

/// Caller guarantees that a non-null WDK private pointer covers the
/// advertised range. Length zero does not authorize a pointer read.
unsafe fn private_kind(p: Pvoid, length: u32) -> u32 {
    if p.is_null() || length < 4 {
        6
    } else {
        unsafe { p.cast::<u32>().read_unaligned() }
    }
}

#[derive(Clone, Copy)]
struct RecordSource {
    paging: Option<paging::completion::Snapshot>,
    policy: nv_win_core::wddm_state::context::Policy,
    kind: u32,
    present: bool,
    contextless: bool,
}

impl RecordSource {
    // Keep temporary record construction out of the WDDM frames which
    // already hold inline GP entries and the per-channel slice tables.
    #[inline(never)]
    fn queue(
        &self,
        lane: &SchedulerLane,
        records: &mut scheduler::Tracking,
        sequence: u32,
        fence: u32,
        context: u32,
        deferred: bool,
    ) -> u32 {
        let mut r = scheduler::SubmissionRecord::new(sequence, fence, context, self.present);
        if self.contextless {
            r.flags |= 0x40;
        }
        r.private_kind = self.kind;
        r.paging = self.paging;
        r.context_mode = self.policy.class;
        r.channel_flags = self.policy.primary_flags;
        r.limit_ms = self.policy.limit_ms;
        if deferred {
            r.enqueue_ticks = scheduler_ticks();
        }
        queue_record(lane, records, r)
    }
}

// Call after the final fallible resource check and before any PUT.
// A retry after a partial publication must reuse the original claim.
fn issue_record(
    lock: &SpinLock,
    records: &mut scheduler::Tracking,
    ticket: u32,
    channel: u32,
) -> bool {
    let _guard = unsafe { lock.lock_raise_to_dpc() };
    records.begin_issue(ticket, channel, scheduler_ticks())
}

#[cfg(test)]
fn accept_submission(
    lane: &SchedulerLane,
    records: &mut scheduler::Tracking,
    sequence: u32,
    fence: u32,
    context: u32,
    private: bool,
) -> u32 {
    queue_record(
        lane,
        records,
        scheduler::SubmissionRecord::new(sequence, fence, context, private),
    )
}

/// The caller owns state_lock and has reserved physical storage.
fn queue_record(
    lane: &SchedulerLane,
    records: &mut scheduler::Tracking,
    record: scheduler::SubmissionRecord,
) -> u32 {
    let fence = record.fence;
    let ticket = records.accept(record).unwrap();
    lane.tracked.store(true, Ordering::Release);
    lane.submitted
        .update(Ordering::AcqRel, Ordering::Acquire, |old| {
            if (fence.wrapping_sub(old) as i32) > 0 {
                fence
            } else {
                old
            }
        });
    ticket
}

/// One retained submission lane. The caller owns state_lock at DISPATCH
/// and pins the channel inventory until the samples have been copied.
struct CompletionTarget<'a> {
    interface: &'a DxgkInterface,
    dpc: &'a scheduler::dpc::Delivery,
    lane: &'a SchedulerLane,
    index: usize,
    emulator: bool,
}

struct CompletionWindow<'a> {
    target: CompletionTarget<'a>,
    records: &'a mut scheduler::Tracking,
    progress: &'a mut paging::completion::Progress,
}

/// DIRQL, synchronous and nonpageable. The initiating thread already
/// excludes submission/reset. No lock acquisition, channel access, waits,
/// allocation, deferred event signaling or private pointers in this pass.
unsafe extern "system" fn sync_completion_window(data: Pvoid) -> u8 {
    let Some(window) = (unsafe { data.cast::<CompletionWindow<'_>>().as_mut() }) else {
        return 0;
    };
    let target = &window.target;
    let iface = target.interface;
    let (Some(notify), Some(queue)) = (iface.dxgk_cb_notify_interrupt, iface.dxgk_cb_queue_dpc)
    else {
        return 0;
    };
    let engine = (target.index % 8) as u32;
    let node = (target.index / 8) as u32;
    let lane = target.lane;
    let last = window.records.process_ready(
        scheduler::DEFAULT_IN_FLIGHT,
        || (!target.emulator).then(scheduler_ticks),
        |event, record, _| {
            // 140e4086e..140e40938. The fence belongs to this record,
            // even when the same sample completes several records.
            if event != scheduler::Retirement::Report {
                return;
            }
            window.progress.publish_ticket(engine, record);
            lane.completed.store(record.fence, Ordering::Release);
            let mut packet = DxgkArgCbNotifyInterruptData {
                interrupt_type: 1,
                _pad0: 0,
                submission_fence_id: record.fence,
                node_ordinal: node,
                engine_ordinal: engine,
                _pad1: 0,
                payload_tail: [0; 6],
                flags: 0,
                _pad2: 0,
            };
            unsafe { notify(iface.device_handle, &mut packet) };
            target.dpc.published();
        },
    );
    // 140e2e4c0 tests the processing cursor, independently of cleanup.
    // A deferred or replaced request still has to pass confirm().
    let state = window.records.cursors();
    if last.is_some()
        && state.processed == state.submitted
        && window.records.pending_cleanup() == window.records.outstanding()
        && lane.queued.load(Ordering::Acquire) == 0
        && lane.submitted.load(Ordering::Acquire) == state.fence
        && let Some(id) = lane.preemption.ready(Observation::Synchronized)
        && let Some(ack) =
            lane.preemption
                .confirm(Observation::Synchronized, id, true, state.fence, None)
    {
        let mut packet = DxgkArgCbNotifyInterruptData {
            interrupt_type: 2,
            _pad0: 0,
            submission_fence_id: id,
            node_ordinal: ack.completed,
            engine_ordinal: node,
            _pad1: engine,
            payload_tail: [0; 6],
            flags: 0,
            _pad2: 0,
        };
        unsafe { notify(iface.device_handle, &mut packet) };
        target.dpc.published();
        unsafe { queue(iface.device_handle) };
    }
    if last.is_some() {
        // 140e264c7. Aggregate the DPC request, not the DMA messages.
        // QueueDpc can report a previously queued DPC.
        unsafe { queue(iface.device_handle) };
    }
    1
}

fn dec_queued(lane: &SchedulerLane) {
    loop {
        let cur = lane.queued.load(Ordering::Acquire);
        let Some(next) = cur.checked_sub(1) else {
            break;
        };
        if lane
            .queued
            .compare_exchange_weak(cur, next, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            break;
        }
    }
}

#[inline(never)]
fn retire_submissions(
    target: CompletionTarget<'_>,
    records: &mut scheduler::Tracking,
    hw: Option<&HwExecManager>,
    progress: &mut paging::completion::Progress,
    events: &paging_sync::Events,
) {
    let engine = (target.index % 8) as u32;
    let node = (target.index / 8) as u32;
    // 140e25810, 140e40f10. A measured scheduler sequence belongs to
    // one registered lane. The synchronized callback below is the sole
    // publisher of each corresponding Windows fence. A stale or malformed
    // sample cannot be reinterpreted as an observation of a private fence.
    if node == nv_win_core::wddm_state::PAGING_NODE
        && engine == 0
        && let Some(hw) = hw
        && let Some(r) = records.unprocessed_front()
        && r.issued
        && !r.withdrawn
        && r.paging.is_some()
        && let Some(id) = hw.find_channel(r.context)
        && let ch = &hw.channels[id]
        && r.channel == ch.chan_handle
        && let Some(sample) = ch.primary_receipt()
    {
        let _ = records.observe_ticket(Observation::Polled, sample, |rec| {
            rec.context == ch.context_handle
                && rec.channel == ch.chan_handle
                && rec.paging.is_some()
                && rec.private_kind == 0
        });
    }
    records.observe(|r| {
        let Some(hw) = hw else {
            return false;
        };
        let Some(index) = hw.find_channel(r.context) else {
            return false;
        };
        let ch = &hw.channels[index];
        !ch.primary_bound()
            && ch.node_ordinal == node
            && ch.chan_handle == r.channel
            && ch.engine_ordinal.load(Ordering::Acquire) == engine
            && ch.sem_cpu_va.load(Ordering::Acquire) != 0
            && (ch
                .notified_fence
                .load(Ordering::Acquire)
                .wrapping_sub(r.fence) as i32)
                >= 0
    });
    let iface = target.interface;
    let lane = target.lane;
    if records.ready()
        && let Some(sync) = iface.dxgk_cb_synchronize_execution
    {
        let mut window = CompletionWindow {
            target,
            records,
            progress,
        };
        let mut returned = 0;
        // No entry leaves every record intact. If Windows ran the callback
        // despite a later error, only the processed prefix may be cleaned.
        unsafe {
            sync(
                iface.device_handle,
                sync_completion_window,
                core::ptr::from_mut(&mut window).cast(),
                0,
                &mut returned,
            );
        }
    }
    // 140e255a0 checks the two cursors even after failed synchronization.
    // Exclusive ownership gives a stable target throughout this pass.
    records.cleanup_with(records.pending_cleanup(), |event, record, _| match event {
        scheduler::Cleanup::Callback => progress.signal_cleanup(record, |e| events.signal(e)),
        scheduler::Cleanup::Published => progress.publish_ticket(engine, record),
    });
    lane.tracked
        .store(records.outstanding() != 0, Ordering::Release);
}

// Only the poller consumes the adapter FIFO. An unresolved GSP lifetime
// or a transient lack of ring space leaves the slot with the consumer.
// A failed channel lookup ends this dispatch, without completing the DMA.
#[inline(never)]
unsafe fn service_deferred_submissions(ctx: &mut WddmAdapterContext) -> bool {
    let mut any_pending = false;
    {
        // 141932e63..e74 shares this guard with ResetEngine. Acquire
        // before reading the consumer, release before reporting DMA.
        let Some(_dispatch) = (unsafe { ctx.dispatch_mutex.acquire() }) else {
            return true;
        };
        loop {
            let head = ctx.d3d_q_head.load(Ordering::Acquire);
            if head == ctx.d3d_q_tail.load(Ordering::Acquire) {
                break;
            }
            any_pending = true;
            let item = &ctx.d3d_q[scheduler::dispatch_slot(head)];
            let Some(i) = gp_lane(item.node_ord, item.eng_ord) else {
                ctx.d3d_q_head
                    .store(head.wrapping_add(1), Ordering::Release);
                continue;
            };
            let lane = &ctx.lanes[i];
            match scheduler::dispatch(!ctx.hw_exec.is_null(), true, false, item.kind) {
                scheduler::Dispatch::Wait => break,
                scheduler::Dispatch::Preempt => {
                    lane.preemption.activate(item.preempt_ticket);
                }
                scheduler::Dispatch::Skip => {}
                scheduler::Dispatch::Submit => {
                    // Teardown waits for the poller epoch. Never wait on its
                    // GSP guard here, and pin the channel through publication.
                    let Some(_owner) = GspLockGuard::try_acquire(&ctx.gsp_lock) else {
                        break;
                    };
                    let hw = unsafe { &mut *ctx.hw_exec };
                    let (withdrawn, primary) = {
                        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                        let Some(r) = ctx.tracking[i].record(item.ticket) else {
                            dec_queued(lane);
                            ctx.d3d_q_head
                                .store(head.wrapping_add(1), Ordering::Release);
                            continue;
                        };
                        (
                            r.withdrawn,
                            r.paging.is_some()
                                && r.private_kind == 0
                                && r.context == item.ch
                                && r.fence == item.fence_id
                                && r.sequence == item.sequence,
                        )
                    };
                    let counts = &item.sub_counts[..item.sub_n as usize];
                    let inline = &item.pre_gp[..item.pre_n as usize];
                    let need_channel =
                        nv_win_core::wddm_state::needs_channel(item.gp_count, inline.len(), counts);
                    let selected = if need_channel && !withdrawn {
                        hw.find_channel(item.ch)
                    } else {
                        None
                    };
                    let done = if !need_channel {
                        issue_record(&ctx.state_lock, &mut ctx.tracking[i], item.ticket, 0)
                            .then_some(true)
                    } else if let Some(ch_idx) = selected {
                        if hw.channels[ch_idx].primary_bound() {
                            if !primary
                                || item.legacy
                                || item.indexed
                                || !counts.is_empty()
                                || item.gp_count != 0
                                || item.eng_ord != 0
                                || item.node_ord != nv_win_core::wddm_state::PAGING_NODE
                            {
                                let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                                if let Some(record) = ctx.tracking[i].record(item.ticket) {
                                    record.reject_builder();
                                }
                                dec_queued(lane);
                                ctx.d3d_q_head
                                    .store(head.wrapping_add(1), Ordering::Release);
                                continue;
                            }
                            let ch = &mut hw.channels[ch_idx];
                            let channel = ch.chan_handle;
                            let request = scheduler::copy::primary::Request {
                                ticket: item.ticket,
                                sequence: item.sequence,
                                descriptors: inline,
                            };
                            // A credit stall can occur after the prefix PUT.
                            // Retain both the queue item and producer phase only
                            // on transient Pending; permanent builder errors must
                            // consume the slot without fabricating completion.
                            match ch.issue_primary(&mut ctx.bar0_map, request, |write| {
                                let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                                ctx.tracking[i].write_primary(
                                    item.ticket,
                                    item.sequence,
                                    channel,
                                    write,
                                    scheduler_ticks,
                                )
                            }) {
                                Ok(()) => Some(false),
                                Err(scheduler::copy::primary::Failure::Ring(
                                    scheduler::ring::RingError::Pending,
                                )) => break,
                                Err(_) => {
                                    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                                    if let Some(record) = ctx.tracking[i].record(item.ticket) {
                                        record.reject_builder();
                                    }
                                    dec_queued(lane);
                                    ctx.d3d_q_head
                                        .store(head.wrapping_add(1), Ordering::Release);
                                    continue;
                                }
                            }
                        } else {
                            // group_readiness distinguishes transient ring/channel
                            // backpressure (Busy) from permanent per-submission
                            // defects (Rejected) before any PUT.
                            match unsafe {
                                hw.group_readiness(
                                    ch_idx,
                                    item.fence_id,
                                    item.gp_count,
                                    inline.len(),
                                    item.indexed,
                                    counts,
                                )
                            } {
                                crate::hw_exec::Readiness::Busy => break,
                                crate::hw_exec::Readiness::Rejected => {
                                    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                                    if let Some(record) = ctx.tracking[i].record(item.ticket) {
                                        record.reject_builder();
                                    }
                                    dec_queued(lane);
                                    ctx.d3d_q_head
                                        .store(head.wrapping_add(1), Ordering::Release);
                                    continue;
                                }
                                crate::hw_exec::Readiness::Ready => {}
                            }
                            let channel = hw.channels[ch_idx].chan_handle;
                            if item.legacy {
                                if !issue_record(
                                    &ctx.state_lock,
                                    &mut ctx.tracking[i],
                                    item.ticket,
                                    channel,
                                ) {
                                    dec_queued(lane);
                                    ctx.d3d_q_head
                                        .store(head.wrapping_add(1), Ordering::Release);
                                    continue;
                                }
                                crate::hw_exec::flush_tlb_gb202(&mut ctx.bar0_map);
                                Some(unsafe {
                                    hw.submit_async(
                                        &mut ctx.bar0_map,
                                        ch_idx,
                                        inline,
                                        item.fence_id,
                                        item.eng_ord,
                                        0,
                                    )
                                })
                            } else {
                                let Some(done) = (unsafe {
                                    hw.submit_d3d_async(
                                        &mut ctx.bar0_map,
                                        ch_idx,
                                        item.gp_va,
                                        item.gp_count,
                                        counts.len(),
                                        &item.sub_counts,
                                        &item.sub_offsets,
                                        inline,
                                        item.indexed,
                                        item.sequence,
                                        item.lane as usize,
                                        item.fence_id,
                                        item.eng_ord,
                                        ctx.bar1_pa,
                                        ctx.bar1_size,
                                        || {
                                            issue_record(
                                                &ctx.state_lock,
                                                &mut ctx.tracking[i],
                                                item.ticket,
                                                channel,
                                            )
                                        },
                                    )
                                }) else {
                                    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                                    if let Some(record) = ctx.tracking[i].record(item.ticket) {
                                        record.reject_builder();
                                    }
                                    dec_queued(lane);
                                    ctx.d3d_q_head
                                        .store(head.wrapping_add(1), Ordering::Release);
                                    continue;
                                };
                                Some(done)
                            }
                        }
                    } else {
                        klog::record(
                            b"D3dNoCh",
                            u64::from(item.node_ord),
                            u64::from(item.fence_id),
                            u64::from(item.ch),
                            u64::from(item.sequence),
                        );
                        None
                    };
                    {
                        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                        let records = &mut ctx.tracking[i];
                        if let Some(finished) = done {
                            if !records.end_issue(item.ticket, finished) {
                                break;
                            }
                            if let Some(index) = selected {
                                hw.publish_channel(
                                    item.lane as usize,
                                    index,
                                    item.indexed,
                                    item.original_device,
                                    item.ch,
                                );
                            }
                        } else if let Some(record) = records.record(item.ticket) {
                            record.check_channel(false, !withdrawn);
                        }
                        dec_queued(lane);
                    }
                }
            }
            ctx.d3d_q_head
                .store(head.wrapping_add(1), Ordering::Release);
        }
    }
    // 140e405c0 uses the completed *record*. Neither an arbitrary
    // predecessor fence nor the latest accepted fence is an observation.
    for (index, lane) in ctx.lanes.iter().enumerate() {
        if lane.submitted.load(Ordering::Acquire) != lane.completed.load(Ordering::Acquire)
            || lane.tracked.load(Ordering::Acquire)
        {
            if let Some(_owner) = GspLockGuard::try_acquire(&ctx.gsp_lock) {
                let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                let hw = unsafe { ctx.hw_exec.as_ref() };
                let records = &mut ctx.tracking[index];
                retire_submissions(
                    CompletionTarget {
                        interface: &ctx.dxgk_interface,
                        dpc: &ctx.dpc,
                        lane: lane,
                        index: index,
                        emulator: ctx.emulator,
                    },
                    records,
                    hw,
                    &mut ctx.paging_batches.progress,
                    &ctx.paging_events,
                );
                let live = records.outstanding() != 0;
                any_pending |= live;
            }
        }
        if lane.preemption.ready(Observation::Synchronized).is_some() {
            any_pending = true;
            unsafe {
                service_preemption(ctx, index);
            }
        }
    }
    any_pending
}

#[inline(never)]
unsafe fn service_preemption(ctx: &WddmAdapterContext, index: usize) -> bool {
    let lane = &ctx.lanes[index];
    let Some(fence) = lane.preemption.ready(Observation::Synchronized) else {
        return false;
    };
    let completed = lane.completed.load(Ordering::Acquire);
    if !lane.drained(completed) {
        return false;
    }
    // This driver's DMA-buffer boundary is the eligibility check.
    // 140e2e4c0 packet offsets +08/+0c/+10/+14 and Flags at +48.
    let data = DxgkArgCbNotifyInterruptData {
        interrupt_type: 2,
        _pad0: 0,
        submission_fence_id: fence,
        node_ordinal: completed,
        engine_ordinal: (index / 8) as u32,
        _pad1: (index % 8) as u32,
        payload_tail: [0; 6],
        flags: 0,
        _pad2: 0,
    };
    unsafe { synchronize_preemption(ctx, lane, data) }
}

unsafe extern "system" fn dxgk_ddi_preempt_command(
    miniport_device_context: Pvoid,
    args: *const DxgkArgPreemptCommand,
) -> NtStatusRaw {
    if miniport_device_context.is_null() || args.is_null() {
        // Suppressed at the outer DDI. No command, reset or callback.
        return NtStatus::SUCCESS.raw();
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
    let Some(index) = gp_lane(node_ord, eng_ord) else {
        // 140de17d5 suppresses internal dispatch failures.
        return NtStatus::SUCCESS.raw();
    };
    {
        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
        let head = ctx.d3d_q_head.load(Ordering::Acquire);
        let tail = ctx.d3d_q_tail.load(Ordering::Acquire);
        // 140e2d410..5ae. No auxiliary dispatch service is registered
        // on this adapter. Check storage before publishing any request.
        let admission = scheduler::preemption_admission(head, tail, None);
        if admission == scheduler::Admission::Full
            || (admission == scheduler::Admission::Deferred
                && !scheduler::slot_available(head, tail))
        {
            return NtStatus::SUCCESS.raw();
        }
        let _ = ctx.wddm_state.preempt_command(fence);
        if admission == scheduler::Admission::Deferred {
            let slot = &mut ctx.d3d_q[scheduler::dispatch_slot(tail)];
            slot.kind = scheduler::PREEMPT;
            slot.preempt_ticket = ctx.lanes[index].preemption.defer(fence);
            slot.fence_id = fence;
            slot.node_ord = node_ord;
            slot.eng_ord = eng_ord;
            slot.preempt_flags = arg.flags;
            ctx.d3d_q_tail
                .store(tail.wrapping_add(1), Ordering::Release);
            return NtStatus::SUCCESS.raw();
        }
        ctx.lanes[index].preemption.request(fence);
    }
    unsafe {
        service_preemption(ctx, index);
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_control_interrupt(
    miniport_device_context: Pvoid,
    interrupt_type: u32,
    enable: u8,
) -> NtStatusRaw {
    unsafe {
        control_crtc_interrupt(
            miniport_device_context,
            interrupt_type,
            DisplayEngine::ALL_SOURCES,
            enable != 0,
        )
    }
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
        return if esc.flags & 2 != 0 {
            NtStatus::SUCCESS.raw()
        } else {
            NtStatus::INVALID_PARAMETER.raw()
        };
    }

    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    let buf = unsafe {
        core::slice::from_raw_parts_mut(
            esc.private_driver_data.cast::<u8>(),
            esc.private_driver_data_size as usize,
        )
    };
    // Keep the private diagnostic protocol separate from stock NVL.
    // 1418803b0 selects caller mode 1. Check all external packets before
    // touching pointer parameters or entering the live GSP fast path.
    if buf.starts_with(&nv_win_abi::wddm::NVWIN_ESCAPE_MAGIC.to_le_bytes()) {
        return match nv_win_core::rmapi::dispatch_native_escape(ctx.adapter.identity, buf) {
            Ok(_) => NtStatus::SUCCESS.raw(),
            Err(st) => NtStatus::from_nv_status(st).for_escape().raw(),
        };
    }
    let handles = nv_win_core::rmapi::EscapeHandles {
        device: !esc.h_device.is_null(),
        context: !esc.h_context.is_null(),
        process: !esc.h_kmd_process_handle.is_null(),
    };
    match nv_win_core::rmapi::check_kmt_escape(buf, esc.flags, handles) {
        Err(st) => return st.for_escape().raw(),
        Ok(false) => return NtStatus::SUCCESS.raw(),
        Ok(true) => {}
    }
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
                    let rm_st = {
                        let _state_guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
                        let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
                        if !ctx.gsp_session.is_null() {
                            let gsp = unsafe { &mut *ctx.gsp_session };
                            gsp.forward_rm_control_live(&mut ctx.bar0_map, 0x2080_1823, vslice)
                                .unwrap_or_else(|status| status)
                        } else {
                            nv_win_abi::NvStatus::NOT_SUPPORTED
                        }
                    };
                    let rm_st = nv_win_core::rmapi::controls::finish_bus_info(
                        rm_st,
                        ctx.rm_server.gpu_id(),
                        vslice,
                    );
                    if rm_st == nv_win_abi::NvStatus::OK {
                        unsafe {
                            core::ptr::copy_nonoverlapping(
                                vslice[4..4 + cnt * 8].as_ptr(),
                                uptr as *mut u8,
                                cnt * 8,
                            );
                        }
                    }
                    unsafe { ExFreePoolWithTag(vp, NVWIN_POOL_TAG) };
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
                        // Strict lock order: gsp_lock (PASSIVE) -> state_lock (DISPATCH) to prevent
                        // AB-BA deadlock with dxgk_ddi_dpc_routine (which acquires state_lock at DPC).
                        let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
                        let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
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
                    if rm_st != 0 {
                        klog::record(
                            b"Esc2bSt",
                            u64::from(cmd),
                            u64::from(rm_st),
                            u64::from(esc_st),
                            psize as u64,
                        );
                    }
                    buf[0x4c..0x50].copy_from_slice(&rm_st.to_le_bytes());
                    buf[0x2c..0x30].copy_from_slice(&esc_st.to_le_bytes());
                    unsafe { ExFreePoolWithTag(bp, NVWIN_POOL_TAG) };
                    return match res {
                        Ok(_) => NtStatus::SUCCESS.raw(),
                        Err(nv_err) => NtStatus::from_nv_status(nv_err).for_escape().raw(),
                    };
                }
            }
        }
    }
    let _gsp_guard = GspLockGuard::acquire(&ctx.gsp_lock);
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    let (esc_id, esc_sub) = if buf.len() >= 0x30 {
        // NvlEscapeHeader: +0x00 sig, +0x04 ver, +0x08 size, +0x0c client_sig, +0x10 escape_id
        let eid = u32::from_le_bytes(buf[0x10..0x14].try_into().unwrap());
        let sub = match eid {
            0x0500_002b | 0x0500_0024 if buf.len() >= 0x3c => {
                u32::from_le_bytes(buf[0x38..0x3c].try_into().unwrap())
            }
            0x0500_0003 | 0x0500_000a | 0x0500_001d | 0x0500_0022 | 0x0500_002a
                if buf.len() >= 0x40 =>
            {
                u32::from_le_bytes(buf[0x3c..0x40].try_into().unwrap())
            }
            _ => u32::from_le_bytes(buf[0x00..0x04].try_into().unwrap()),
        };
        (eid, sub)
    } else {
        (0, 0)
    };
    let res = {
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
    } else if buf.len() >= 0x30 {
        let esc_st = u32::from_le_bytes(buf[0x2c..0x30].try_into().unwrap());
        if esc_st != 1 {
            klog::record(
                b"DgkEsN1",
                u64::from(esc_id),
                buf.len() as u64,
                u64::from(esc_sub),
                u64::from(esc_st),
            );
        }
    }
    match res {
        Ok(_) => NtStatus::SUCCESS.raw(),
        Err(nv_err) => NtStatus::from_nv_status(nv_err).for_escape().raw(),
    }
}

unsafe extern "system" fn dxgk_ddi_interrupt_routine(
    _miniport_device_context: Pvoid,
    _message_number: u32,
) -> u8 {
    // The synchronous high pass owns record publication. A second
    // consumer here could notify the same record twice or deadlock a
    // DPC-level submitter. The interrupt routine never acquires state_lock.
    0
}

unsafe extern "system" fn dxgk_ddi_dpc_routine(miniport_device_context: Pvoid) {
    if miniport_device_context.is_null() {
        return;
    }
    // The single physical adapter links to itself (1418c1e73).
    // Keep field borrows disjoint across callbacks and use the state
    // lock only for adapter-owned data at DISPATCH_LEVEL.
    let adapter = miniport_device_context.cast::<WddmAdapterContext>();
    let (dpc, access, lock, iface) = unsafe {
        (
            &(*adapter).dpc,
            &(*adapter).access,
            &(*adapter).state_lock,
            &(*adapter).dxgk_interface,
        )
    };
    dpc.service(
        Some((access, dpc)),
        || {
            let _guard = unsafe { lock.lock_at_dpc() };
            if let Some(gsp) = unsafe { (*adapter).gsp_session.as_ref() } {
                if gsp.ready {
                    let _ = gsp.msgq_used(unsafe { &(*adapter).bar0_map });
                }
            }
        },
        || {
            if let Some(notify) = iface.dxgk_cb_notify_dpc {
                {
                    let _guard = unsafe { lock.lock_at_dpc() };
                    unsafe { (*adapter).wddm_state.record_dpc_completed() };
                }
                unsafe { notify(iface.device_handle) };
            }
        },
    );
}

/// PASSIVE_LEVEL. 1418878c0, 14196e950. Do not discard references
/// until the queue consumer and channel owners have been excluded.
unsafe extern "system" fn dxgk_ddi_reset_from_timeout(
    miniport_device_context: Pvoid,
) -> NtStatusRaw {
    if miniport_device_context.is_null() {
        return NtStatus::SUCCESS.raw();
    }
    let ctx = unsafe { &mut *miniport_device_context.cast::<WddmAdapterContext>() };
    if ctx.adapter.lifecycle == nv_win_core::gpu::AdapterLifecycle::Started {
        ctx.rm_server.recovery.begin_adapter_reset();
    }
    let Some(_dispatch) = (unsafe { ctx.dispatch_mutex.acquire() }) else {
        return NtStatus::UNSUCCESSFUL.raw();
    };
    let Some(_owner) = GspLockGuard::try_acquire(&ctx.gsp_lock) else {
        return NtStatus::UNSUCCESSFUL.raw();
    };
    // 140e41a30 intervenes before software retirement. A device that
    // still owns any work requires the physical recovery provider.
    if pending_channel_dma(unsafe { ctx.hw_exec.as_ref() }, None) {
        return NtStatus::UNSUCCESSFUL.raw();
    }
    let _guard = unsafe { ctx.state_lock.lock_raise_to_dpc() };
    if ctx.tracking.iter().any(scheduler::Tracking::unresolved_dma) {
        return NtStatus::UNSUCCESSFUL.raw();
    }
    // 14009fab0 consumes the entire deferred FIFO. No completion
    // interrupt and no advance to an unissued OS fence.
    ctx.d3d_q_head
        .store(ctx.d3d_q_tail.load(Ordering::Acquire), Ordering::Release);
    for (lane, records) in ctx.lanes.iter().zip(ctx.tracking.iter_mut()) {
        records.discard();
        lane.queued.store(0, Ordering::Release);
        lane.tracked.store(false, Ordering::Release);
        lane.submitted
            .store(records.cursors().issued_fence, Ordering::Release);
        lane.preemption.reset_engine();
    }
    NtStatus::from_nv_status(ctx.wddm_state.reset_from_timeout()).raw()
}

unsafe extern "system" fn dxgk_ddi_restart_from_timeout(
    miniport_device_context: Pvoid,
) -> NtStatusRaw {
    if miniport_device_context.is_null() {
        // Suppressed at the outer DDI. No command, reset or callback.
        return NtStatus::SUCCESS.raw();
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
    adapter: Pvoid,
    args: *const DxgkArgCollectDbgInfo,
) -> NtStatusRaw {
    if adapter.is_null() || args.is_null() {
        return NtStatus::UNSUCCESSFUL.raw();
    }
    // 140dfac78 samples before inner buffer validation. A time sample
    // alone is not a completed diagnostic record.
    let ticks = unsafe { crate::nt::KeQueryPerformanceCounter(core::ptr::null_mut()) };
    nv_win_core::rmapi::recovery::begin_diagnostic_collection(ticks as u64);
    // SAFETY: Dxgkrnl provides DXGKARG_COLLECTDBGINFO and owns the
    // writable output. Leave its size and optional extension alone.
    let request = unsafe { &*args };
    if !request.p_buffer.is_null() {
        if let Some(header) = nv_win_core::rmapi::recovery::diagnostic_header(request.buffer_size) {
            unsafe {
                request.p_buffer.cast::<[u8; 28]>().write(header);
            }
        }
    }
    // The required RM diagnostic serializer is not yet available.
    NtStatus::UNSUCCESSFUL.raw()
}

unsafe extern "system" fn dxgk_ddi_query_current_fence(
    adapter: Pvoid,
    args: *mut DxgkArgQueryCurrentFence,
) -> NtStatusRaw {
    if adapter.is_null() || args.is_null() {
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
    let ctx = unsafe { &*adapter.cast::<WddmAdapterContext>() };
    // 621.01 0x140e39572..0x140e3971e selects (node, engine). The
    // current topology exposes one physical adapter, hence engine 0.
    let Some(index) = scheduler_node(arg.node_ordinal, arg.engine_ordinal) else {
        return NtStatus::INVALID_PARAMETER.raw();
    };
    arg.current_fence = ctx.lanes[index * 8].completed.load(Ordering::Acquire);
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
    device: Pvoid,
    args: *const DxgkArgCloseAllocation,
) -> NtStatusRaw {
    // Null arguments are tolerated: the module's close() checks them
    // itself, and VidMm calls this with (NULL, NULL) during teardown.
    if !args.is_null() {
        klog::record(
            b"CloseAlloc",
            u64::from(unsafe { (*args).num_allocations }),
            0,
            0,
            0,
        );
    }
    unsafe { allocation::close(device.cast(), args.cast()) };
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
        (*cw).physical_adapter = 0;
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

/// PASSIVE_LEVEL. The WDDM 2.6 registration requires the hardware
/// scheduling provider at +148. See 140e56b7e..56c19.
unsafe extern "system" fn dxgk_ddi_reset_hw_engine(adapter: Pvoid, args: Pvoid) -> NtStatusRaw {
    if adapter.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &mut *adapter.cast::<WddmAdapterContext>() };
    let node_ordinal = unsafe { *args.cast::<u32>() };
    let engine_ordinal = unsafe { *args.cast::<u32>().add(1) };
    if let Err(st) = check_engine_reset(ctx, node_ordinal, engine_ordinal) {
        return st.raw();
    }
    NtStatus::UNSUCCESSFUL.raw()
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
    _adjusted_colorimetry: Pvoid,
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
    node_ordinal: u32,
    engine_ordinal: u32,
    clock_data: *mut DxgkGpuClockData,
) -> NtStatusRaw {
    if adapter.is_null() || clock_data.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let ctx = unsafe { &*adapter.cast::<WddmAdapterContext>() };
    unsafe { clock::calibrate(ctx, node_ordinal, engine_ordinal, clock_data.cast::<u8>()) }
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
unsafe extern "system" fn dxgk_ddi_notify_acpi_event(
    _adapter: Pvoid,
    _event_type: u32,
    _event: u32,
    _argument: Pvoid,
    out_flags: *mut u32,
) -> NtStatusRaw {
    // WDK dispmprt.h and 621.01 at 0x14198b924 pass AcpiFlags as
    // argument five. This driver still requests no ACPI actions.
    if !out_flags.is_null() {
        unsafe { *out_flags = 0 };
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_query_interface(
    _adapter: Pvoid,
    _query_interface: Pvoid,
) -> NtStatusRaw {
    NtStatus::NOT_SUPPORTED.raw()
}

unsafe extern "system" fn dxgk_ddi_control_etw_logging(_enable: u8, _flags: u32, _level: u8) {}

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

unsafe extern "system" fn dxgk_ddi_format_history_buffer(
    adapter: Pvoid,
    args: *const DxgkArgFormatHistoryBuffer,
) -> NtStatusRaw {
    if adapter.is_null() || args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let arg = unsafe { &mut *(args as *mut DxgkArgFormatHistoryBuffer) };
    if arg.p_history_buffer.is_null()
        || arg.p_formatted_buffer.is_null()
        || arg.formatted_buffer_size == 0
    {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    // VidSch supplies the two non-overlapping extents. The header and
    // private timestamp layout are untrusted and checked by the core.
    let src = unsafe {
        core::slice::from_raw_parts(
            arg.p_history_buffer.cast::<u8>(),
            arg.history_buffer_size as usize,
        )
    };
    let dst = unsafe {
        core::slice::from_raw_parts_mut(
            arg.p_formatted_buffer.cast::<u8>(),
            arg.formatted_buffer_size as usize,
        )
    };
    let Some((count, next)) = nv_win_core::wddm_state::format_history(src, dst, arg.offset) else {
        return NtStatus::INVALID_PARAMETER.raw();
    };
    arg.num_timestamps = count;
    arg.precision.precision_bits = nv_win_core::wddm_state::HISTORY_PRECISION_BITS;
    arg.offset = next;
    NtStatus::SUCCESS.raw()
}
unsafe extern "system" fn dxgk_ddi_set_video_protected_region(
    _adapter: Pvoid,
    _args: *const DxgkArgSetVideoProtectedRegion,
) -> NtStatusRaw {
    NtStatus::NOT_SUPPORTED.raw()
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

unsafe extern "system" fn dxgk_ddi_check_multi_plane_overlay_support3(
    _adapter: Pvoid,
    args: *const DxgkArgCheckMultiPlaneOverlaySupport3,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    // Report supported=0 (no MPO planes), return_info=0 (no failing plane).
    let out = unsafe { &mut *(args as *mut DxgkArgCheckMultiPlaneOverlaySupport3) };
    out.supported = 0;
    out.return_info.raw = 0;
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay(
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

unsafe extern "system" fn dxgk_ddi_set_vid_pn_source_address_with_multi_plane_overlay_2(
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

unsafe extern "system" fn dxgk_ddi_post_multi_plane_overlay_present(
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

unsafe extern "system" fn dxgk_ddi_validate_update_allocation_property(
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

unsafe extern "system" fn dxgk_ddi_collect_diagnostic_info(
    _physical_device: Pvoid,
    _args: Pvoid,
) -> NtStatusRaw {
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

unsafe extern "system" fn dxgk_ddi_get_multi_plane_overlay_caps(
    _adapter: Pvoid,
    args: Pvoid,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let w = args.cast::<u32>();
    unsafe {
        *w.add(1) = 1;
        *w.add(2) = 1;
        *w.add(3) = 0;
        // One primary plane, no overlay features or scaling. Encode 1.0f
        // as bits to avoid floating point instructions in the kernel.
        *w.add(4) = 0;
        *w.add(5) = 0x3f80_0000;
        *w.add(6) = 0x3f80_0000;
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_get_post_composition_caps(
    _adapter: Pvoid,
    args: Pvoid,
) -> NtStatusRaw {
    if args.is_null() {
        return NtStatus::INVALID_PARAMETER.raw();
    }
    let w = args.cast::<u32>();
    unsafe {
        *w.add(1) = 0x3f80_0000;
        *w.add(2) = 0x3f80_0000;
    }
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_power_p_state(
    _adapter: Pvoid,
    component_index: u32,
    requested_p_state: u32,
) -> NtStatusRaw {
    klog::record(
        b"PPS",
        component_index as u64,
        requested_p_state as u64,
        0,
        0,
    );
    NtStatus::SUCCESS.raw()
}

unsafe extern "system" fn dxgk_ddi_set_power_component_f_state(
    _adapter: Pvoid,
    component_index: u32,
    f_state: u32,
) -> NtStatusRaw {
    klog::record(b"PCFS", component_index as u64, f_state as u64, 0, 0);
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

#[cfg(test)]
#[path = "../../tests/miniport/contracts.rs"]
mod contracts;
