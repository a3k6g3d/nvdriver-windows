//! NonPagedPool live GSP-RM DMA session (`shm` cmdq/msgq, Radix3, WPR2, LibOS3, FSP CoT,
//! CPU sequencer, and clean teardown) for `DxgkDdiStartDevice` and `DxgkDdiStopDevice`.

use crate::dma::{DmaAllocation, DEFAULT_DMA_MAX_PHYS};
use crate::firmware::{
    load_driver_store_bootloader_gb202, load_driver_store_fmc_gb202, load_driver_store_gsp,
    load_driver_store_ucodes_ga10x,
};
use crate::klog;
use crate::nt::{
    ExAllocatePool2, ExFreePoolWithTag, KeDelayExecutionThread, KeQueryUnbiasedInterruptTime,
    NVWIN_POOL_TAG, POOL_FLAG_NON_PAGED,
};
use crate::pci::MappedBar0;
use core::mem::size_of;
use core::ptr;
use nv_win_abi::wddm::PciResourceBar;
use nv_win_abi::NvStatus;
use nv_win_core::gpu::chip_arch::ArchFamily;
use nv_win_core::gpu::fsp::{self, COT_PACKET_BYTES, FRTS_BYTES};
use nv_win_core::gpu::ga10x_gsp::{
    align_up, parse_riscv_bootloader, write_libos3_rmargs_r620_full, LibosR620InitArgs, Queues,
    GSP_PAGE, LIBOS_LOG_BYTES,
};
use nv_win_core::gpu::gsp_boot::{
    init_wpr_meta_gh100, is_wpr2_up, poll_gh100_bcr_boot_done, Gh100WprInputs, GspRadix3Layout,
    PageRun, GB20X_NON_WPR_HEAP_SIZE, GB20X_PMU_RESERVED, GB20X_WPR_HEAP_SIZE,
    NV_PFB_PRI_MMU_WPR2_ADDR_HI, NV_PFB_PRI_MMU_WPR2_ADDR_LO, NV_PGSP_FALCON_HWCFG2,
    NV_PGSP_FALCON_MAILBOX0, NV_PGSP_FALCON_MAILBOX1, NV_PGSP_FALCON_OS, NV_PGSP_RISCV_CPUCTL,
    RISCV_CPUCTL_ACTIVE, RISCV_CPUCTL_HALTED,
};
use nv_win_core::gpu::gsp_image::GspElfImage;
use nv_win_core::gpu::gsp_live::{ConfidentialComputeState, LibosLogCursor, NV_PFB_PRI_MMU_CC_CTL};
use nv_win_core::gpu::gsp_rpc::{
    event, func, gmcapi_cmd, pack_gmcapi_620, pack_message_620, pack_rpc_chunk_620, unpack_raw_620,
    BootPhase, GmcApiHeader, GspStaticConfigInfo, GspSystemInfo, RpcHeader, GMCAPI_HEADER_BYTES,
    MCTP_MAGIC_SEEN, MSG_ELEM_HDR_620_NO_ENC, MSG_PAGE_BYTES, NVDM_TYPE_GMCAPI, NVDM_TYPE_RM_RPC,
    NV_PGSP_CMDQ_TAIL_0, NV_PGSP_MSGQ_TAIL_0, NV_PGSP_QUEUE_HEAD_0, NV_PGSP_QUEUE_TAIL_0,
    RPC_HEADER_BYTES,
};
use nv_win_core::gpu::gsp_sequencer::{self, SequencerHost, REG_SAVE_AREA_LEN};
use nv_win_core::gpu::{MmioAccess, ProbedIdentity};
use nv_win_core::rmapi::{dispatch_escape_with_gsp, RmServer};

/// Per-queue shared memory size (`256 KiB` = 1 header page + 63 ring pages of 4 KiB).
const GSP_QUEUE_BYTES: u64 = 0x4_0000;
/// Maximum coherent DMA chunks for `.fwimage` (`24 * 1 MiB = 24 MiB` > 18 MiB `gsp_ga10x.bin`).
const MAX_IMAGE_RUNS: usize = 24;
/// Maximum coherent DMA chunks for `ucodes_ga10x.bin` (`64 * 1 MiB = 64 MiB` > 53.5 MiB).
const MAX_UCODES_RUNS: usize = 64;
const IMAGE_RUN_BYTES: usize = 0x10_0000;
/// Maximum single R620 RPC element size staged in NonPagedPool scratch (64 KiB = 16 pages).
const SCRATCH_BYTES: usize = 16 * MSG_PAGE_BYTES;
/// `NV_USABLE_FB_SIZE_IN_MB` register (`kmemsysReadUsableFbSize_GA102`).
const NV_USABLE_FB_SIZE_IN_MB: u32 = 0x0011_83a4;

/// IRQL-safe microsecond delay: uses `ntoskrnl.exe!KeDelayExecutionThread` at `PASSIVE_LEVEL`
/// and a bounded timestamp spin-wait at `>= DISPATCH_LEVEL`.
#[inline(never)]
fn sleep_us(us: u64) {
    if crate::sync::SpinLock::at_or_above_dpc() {
        let dl = now_us().saturating_add(us.min(100));
        while now_us() < dl {
            core::hint::spin_loop();
        }
        return;
    }
    let ticks_100ns = -((us.max(1) as i64).saturating_mul(10));
    unsafe {
        let _ = KeDelayExecutionThread(0, 0, &ticks_100ns);
    }
}

/// Returns current kernel interrupt time in microseconds (`ntoskrnl.exe!KeQueryUnbiasedInterruptTime`).
#[inline]
fn now_us() -> u64 {
    unsafe { KeQueryUnbiasedInterruptTime() / 10 }
}

/// Volatile byte copy to coherent DMA memory (avoids SIMD/CRT memcpy).
#[inline(never)]
unsafe fn copy_to_dma(dst: *mut u8, src: &[u8]) {
    let mut i = 0usize;
    while i < src.len() {
        unsafe { ptr::write_volatile(dst.add(i), src[i]) };
        i += 1;
    }
}

/// Volatile zero-fill (avoids SIMD/CRT memset).
#[inline(never)]
fn zero_bytes(buf: &mut [u8]) {
    let mut i = 0usize;
    while i < buf.len() {
        buf[i] = 0;
        i += 1;
    }
}

/// Sequencer host for `EVENT_RUN_CPU_SEQUENCER (0x1002)` over live BAR0 MMIO.
struct LiveSequencerHost<'a> {
    bar0: &'a mut MappedBar0,
    saved: [u32; REG_SAVE_AREA_LEN],
}

impl MmioAccess for LiveSequencerHost<'_> {
    fn read32(&self, offset: u32) -> u32 {
        self.bar0.read32(offset)
    }
    fn write32(&mut self, offset: u32, value: u32) {
        self.bar0.write32(offset, value);
    }
}

impl SequencerHost for LiveSequencerHost<'_> {
    fn delay_us(&mut self, us: u32) {
        sleep_us(u64::from(us.min(10_000)));
    }
    fn store_reg(&mut self, index: u32, value: u32) -> Result<(), NvStatus> {
        if (index as usize) >= self.saved.len() {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        self.saved[index as usize] = value;
        Ok(())
    }
    fn core_op(&mut self, op: u32) -> Result<(), NvStatus> {
        klog::record(b"GspSeqOp", u64::from(op), 0, 0, 0);
        Ok(())
    }
}

/// Decoded R620 incoming `msgq` element (either RM RPC `0x25` or GMCAPI `0x26`).
enum Msg620 {
    Rpc(RpcHeader, usize),
    GmcApi(GmcApiHeader, usize),
}

/// NonPagedPool-allocated coherent DMA state for an active live `GB202` GSP-RM session.
/// Kept strictly off the kernel stack to preserve `largest_stack <= 1024`.
pub struct GspRuntimeSession {
    pub ready: bool,
    pub fsp_sent: bool,
    pub phase: BootPhase,
    pub queues: Queues,
    /// Monotonic R620 V2 `cmdq` write pointer mirrored to `BAR0[NV_PGSP_QUEUE_HEAD_0]` (`0x110c00`).
    pub cmdq_write_ptr: u32,
    /// Monotonic R620 V2 `msgq` read pointer mirrored to `BAR0[NV_PGSP_MSGQ_TAIL_0]` (`0x110c84`).
    pub msgq_read_ptr: u32,
    pub rpc_seq: u32,
    pub log_cursor: LibosLogCursor,
    pub cc_state: ConfidentialComputeState,
    pub static_info: GspStaticConfigInfo,
    pub internal_subdevice: u32,
    pub shm_dma: Option<DmaAllocation>,
    pub rmargs_dma: Option<DmaAllocation>,
    pub rmargs_shared_page_dma: Option<DmaAllocation>,
    pub libos_args_dma: Option<DmaAllocation>,
    pub log_init_dma: Option<DmaAllocation>,
    pub log_intr_dma: Option<DmaAllocation>,
    pub log_rm_dma: Option<DmaAllocation>,
    pub log_mnoc_dma: Option<DmaAllocation>,
    pub log_dbg_dma: Option<DmaAllocation>,
    pub log_root_dma: Option<DmaAllocation>,
    pub log_rmon_dma: Option<DmaAllocation>,
    pub log_krnl_dma: Option<DmaAllocation>,
    pub radix3_dma: Option<DmaAllocation>,
    pub signature_dma: Option<DmaAllocation>,
    pub bootloader_dma: Option<DmaAllocation>,
    pub wpr_meta_dma: Option<DmaAllocation>,
    pub fmc_dma: Option<DmaAllocation>,
    pub fmc_args_dma: Option<DmaAllocation>,
    pub sysmem_flush_dma: Option<DmaAllocation>,
    pub oom_report_dma: Option<DmaAllocation>,
    pub crash_report_dma: Option<DmaAllocation>,
    pub frts_sysmem_dma: Option<DmaAllocation>,
    pub ucodes_radix3_dma: Option<DmaAllocation>,
    pub ucodes_runs: [Option<DmaAllocation>; MAX_UCODES_RUNS],
    pub ucodes_run_count: usize,
    pub ucodes_page_runs: [PageRun; MAX_UCODES_RUNS],
    pub image_runs: [Option<DmaAllocation>; MAX_IMAGE_RUNS],
    pub image_run_count: usize,
    pub page_runs: [PageRun; MAX_IMAGE_RUNS],
    pub scratch: [u8; SCRATCH_BYTES],
    pub wire_buf: [u8; 131_072],
}

impl GspRuntimeSession {
    /// Allocates and zero-initializes a `GspRuntimeSession` in NonPagedPool.
    #[inline(never)]
    pub unsafe fn alloc_uninit() -> *mut Self {
        let raw =
            unsafe { ExAllocatePool2(POOL_FLAG_NON_PAGED, size_of::<Self>(), NVWIN_POOL_TAG) };
        if raw.is_null() {
            return ptr::null_mut();
        }
        let ptr = raw.cast::<Self>();
        unsafe {
            ptr::write_bytes(ptr, 0, 1);
            (*ptr).phase = BootPhase::Reset;
            (*ptr).queues = Queues::new(GSP_QUEUE_BYTES);
            (*ptr).log_cursor = LibosLogCursor::new();
            (*ptr).cc_state = ConfidentialComputeState::new();
            (*ptr).static_info = GspStaticConfigInfo::default();
        }
        ptr
    }

    /// Writes a 32-bit word into `shm_dma` at byte offset `off` with a volatile store.
    #[inline]
    fn shm_wr32(&mut self, off: u64, val: u32) {
        let Some(shm) = self.shm_dma.as_mut() else {
            return;
        };
        if (off as usize) + 4 > shm.size() {
            return;
        }
        unsafe { ptr::write_volatile(shm.as_mut_ptr().add(off as usize).cast::<u32>(), val) };
    }

    /// Number of occupied 4 KiB pages waiting in `msgq` (R620 V2 monotonic BAR0 `0x110c80`).
    /// Guards against PRI fault / reset values (`used > count` treated as 0, matching `621.01` `0x14095bce4`).
    #[inline]
    pub fn msgq_used(&self, bar0: &MappedBar0) -> u32 {
        let cnt = self.queues.count;
        if cnt == 0 {
            return 0;
        }
        let wr = bar0.read32(NV_PGSP_QUEUE_TAIL_0);
        let used = wr.wrapping_sub(self.msgq_read_ptr);
        if used > cnt {
            0
        } else {
            used
        }
    }

    /// Writes packed `self.scratch[..total]` (`pages` 4 KiB slots) into `cmdq` using R620 V2
    /// monotonic BAR0 indexing (`cmdq_write_ptr` -> `0x110c00`, `cmdq_read_ptr` <- `0x110c04`).
    #[inline(never)]
    fn enqueue_scratch_cmdq(
        &mut self,
        bar0: Option<&mut MappedBar0>,
        total: usize,
        pages: u32,
    ) -> Result<(), NvStatus> {
        let q = self.queues;
        let cnt = q.count;
        if cnt == 0 || pages == 0 || pages >= cnt {
            return Err(NvStatus::INVALID_ARGUMENT);
        }

        let deadline = now_us().saturating_add(2_000_000);
        loop {
            let used = match bar0.as_deref() {
                Some(b0) => {
                    let rd = b0.read32(NV_PGSP_CMDQ_TAIL_0);
                    let u = self.cmdq_write_ptr.wrapping_sub(rd);
                    if u > cnt {
                        0
                    } else {
                        u
                    }
                }
                None => self.cmdq_write_ptr,
            };
            let free = cnt.saturating_sub(1).saturating_sub(used);
            if free >= pages {
                break;
            }
            if now_us() >= deadline {
                return Err(NvStatus::TIMEOUT);
            }
            sleep_us(500);
        }

        let Some(shm) = self.shm_dma.as_mut() else {
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };
        let shm_ptr = shm.as_mut_ptr();
        let mut src_off = 0usize;
        let base_w = self.cmdq_write_ptr;
        for p in 0..pages {
            let slot = base_w.wrapping_add(p) % cnt;
            let dst_off = q.cmdq_entry(slot) as usize;
            let chunk = (total - src_off).min(MSG_PAGE_BYTES);
            unsafe {
                copy_to_dma(
                    shm_ptr.add(dst_off),
                    &self.scratch[src_off..src_off + chunk],
                );
                let mut z = chunk;
                while z < MSG_PAGE_BYTES {
                    ptr::write_volatile(shm_ptr.add(dst_off + z), 0);
                    z += 1;
                }
            }
            src_off += chunk;
        }
        self.cmdq_write_ptr = base_w.wrapping_add(pages);
        core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
        if let Some(b0) = bar0 {
            b0.write32(NV_PGSP_QUEUE_HEAD_0, self.cmdq_write_ptr);
        }
        Ok(())
    }

    /// Enqueues one R620 MCTP+NVDM RM RPC into `shm` `cmdq` and optionally advances `NV_PGSP_QUEUE_HEAD_0`.
    #[inline(never)]
    fn push_rpc(
        &mut self,
        bar0: Option<&mut MappedBar0>,
        function: u32,
        payload: &[u8],
    ) -> Result<u32, NvStatus> {
        let seq = self.rpc_seq;
        let rpc = RpcHeader::request(function, payload.len() as u32, seq, 0);
        let (total, pages) = pack_message_620(
            &mut self.scratch,
            NVDM_TYPE_RM_RPC,
            &rpc,
            payload,
            false,
            None,
        )
        .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        self.enqueue_scratch_cmdq(bar0, total, pages)?;
        // Linux nvdriver PR #791: advance rpc_seq only after publication succeeds.
        self.rpc_seq = self.rpc_seq.wrapping_add(1);
        Ok(seq)
    }

    /// Receives one R620 MCTP+NVDM message (`NVDM_TYPE_RM_RPC` or `NVDM_TYPE_GMCAPI`) from `shm`
    /// `msgq` into `self.scratch`.
    #[inline(never)]
    fn recv_msg_620(
        &mut self,
        bar0: &mut MappedBar0,
        timeout_us: u64,
    ) -> Result<Option<Msg620>, NvStatus> {
        let deadline = now_us().saturating_add(timeout_us);
        while self.msgq_used(bar0) == 0 {
            if now_us() >= deadline {
                return Ok(None);
            }
            sleep_us(1000);
        }

        let q = self.queues;
        let cnt = q.count;
        let base_r = self.msgq_read_ptr;
        let first_slot = base_r % cnt;
        let Some(shm) = self.shm_dma.as_ref() else {
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };
        let shm_ptr = shm.as_ptr();

        // Copy first page to inspect MCTP frame length.
        let first_off = q.msgq_entry(first_slot) as usize;
        let mut i = 0usize;
        while i < MSG_PAGE_BYTES {
            self.scratch[i] = unsafe { ptr::read_volatile(shm_ptr.add(first_off + i)) };
            i += 1;
        }

        let mctp_sz = u32::from_le_bytes([
            self.scratch[4],
            self.scratch[5],
            self.scratch[6],
            self.scratch[7],
        ]) as usize;
        let pages = mctp_sz
            .max(MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES)
            .div_ceil(MSG_PAGE_BYTES) as u32;
        if pages == 0 || (pages as usize) * MSG_PAGE_BYTES > SCRATCH_BYTES {
            klog::record(
                b"GspBadMsg",
                u64::from(base_r),
                mctp_sz as u64,
                u64::from(u32::from_le_bytes([
                    self.scratch[0],
                    self.scratch[1],
                    self.scratch[2],
                    self.scratch[3],
                ])),
                u64::from(pages),
            );
            return Err(NvStatus::INVALID_DATA);
        }

        // Wait until all pages of a multi-page message are published.
        let page_deadline = now_us().saturating_add(1_000_000);
        while self.msgq_used(bar0) < pages {
            if now_us() >= page_deadline {
                return Err(NvStatus::TIMEOUT);
            }
            sleep_us(500);
        }

        for p in 1..pages {
            let slot = base_r.wrapping_add(p) % cnt;
            let src_off = q.msgq_entry(slot) as usize;
            let dst_off = (p as usize) * MSG_PAGE_BYTES;
            let mut j = 0usize;
            while j < MSG_PAGE_BYTES {
                self.scratch[dst_off + j] = unsafe { ptr::read_volatile(shm_ptr.add(src_off + j)) };
                j += 1;
            }
        }

        let total_bytes = (pages as usize) * MSG_PAGE_BYTES;
        let msg = match unpack_raw_620(&self.scratch[..total_bytes], false) {
            Ok((NVDM_TYPE_RM_RPC, body)) => match RpcHeader::decode(body) {
                Ok(rpc) => {
                    let plen = (rpc.length as usize)
                        .saturating_sub(RPC_HEADER_BYTES)
                        .min(body.len().saturating_sub(RPC_HEADER_BYTES));
                    Msg620::Rpc(rpc, plen)
                }
                Err(_) => {
                    klog::record(b"GspRpcEr", body.len() as u64, 0, 0, 0);
                    return Err(NvStatus::INVALID_DATA);
                }
            },
            Ok((NVDM_TYPE_GMCAPI, body)) => match GmcApiHeader::decode(body) {
                Ok(hdr) => {
                    let plen =
                        (hdr.size as usize).min(body.len().saturating_sub(GMCAPI_HEADER_BYTES));
                    Msg620::GmcApi(hdr, plen)
                }
                Err(_) => {
                    klog::record(b"GspGmcBad", body.len() as u64, 0, 0, 0);
                    return Err(NvStatus::INVALID_DATA);
                }
            },
            Ok((other_nvdm, body)) => {
                klog::record(b"GspNvdmUk", u64::from(other_nvdm), body.len() as u64, 0, 0);
                return Err(NvStatus::INVALID_DATA);
            }
            Err(_) => {
                let d = |o: usize| {
                    u32::from_le_bytes([
                        self.scratch[o],
                        self.scratch[o + 1],
                        self.scratch[o + 2],
                        self.scratch[o + 3],
                    ])
                };
                klog::record(
                    b"GspUnpErr",
                    u64::from(d(0)),
                    u64::from(d(4)),
                    u64::from(d(8)),
                    u64::from(d(12)),
                );
                klog::record(
                    b"GspUnpE2",
                    u64::from(d(16)),
                    u64::from(d(24)),
                    u64::from(d(28)),
                    u64::from(d(32)),
                );
                // Advance past corrupted or already-SEEN slot so the msgq never wedges permanently.
                self.shm_wr32(first_off as u64, MCTP_MAGIC_SEEN);
                self.msgq_read_ptr = base_r.wrapping_add(pages.max(1));
                core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
                bar0.write32(NV_PGSP_MSGQ_TAIL_0, self.msgq_read_ptr);
                return Err(NvStatus::INVALID_DATA);
            }
        };
        // Mark consumed msgq entry with "SEEN" (`621.01` `0x140647e8d`) before advancing BAR0 tail.
        self.shm_wr32(first_off as u64, MCTP_MAGIC_SEEN);
        self.msgq_read_ptr = base_r.wrapping_add(pages);
        core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
        bar0.write32(NV_PGSP_MSGQ_TAIL_0, self.msgq_read_ptr);
        Ok(Some(msg))
    }

    /// Dumps key FSP / GSP / WPR2 / queue / log diagnostic registers to `klog`.
    #[inline(never)]
    fn log_hw_state(&self, tag: &[u8], bar0: &mut MappedBar0) {
        let cmd_w = u64::from(bar0.read32(NV_PGSP_QUEUE_HEAD_0));
        let cmd_r = u64::from(bar0.read32(NV_PGSP_CMDQ_TAIL_0));
        let msg_w = u64::from(bar0.read32(NV_PGSP_QUEUE_TAIL_0));
        let msg_r = u64::from(bar0.read32(NV_PGSP_MSGQ_TAIL_0));
        klog::record(
            tag,
            u64::from(bar0.read32(NV_PGSP_RISCV_CPUCTL)),
            u64::from(bar0.read32(NV_PGSP_FALCON_HWCFG2)),
            u64::from(bar0.read32(NV_PGSP_FALCON_MAILBOX0)),
            u64::from(bar0.read32(NV_PGSP_FALCON_MAILBOX1)),
        );
        klog::record(
            b"GspWprQ",
            u64::from(bar0.read32(NV_PFB_PRI_MMU_WPR2_ADDR_LO)),
            u64::from(bar0.read32(NV_PFB_PRI_MMU_WPR2_ADDR_HI)),
            (cmd_r << 16) | cmd_w,
            (msg_r << 16) | msg_w,
        );
        // Log LibOS LOGINIT / LOGRM put pointers (first u64 of each log buffer).
        let log_init_put = self.log_init_dma.as_ref().map_or(0u64, |d| unsafe {
            ptr::read_volatile(d.as_ptr().cast::<u64>())
        });
        let log_rm_put = self.log_rm_dma.as_ref().map_or(0u64, |d| unsafe {
            ptr::read_volatile(d.as_ptr().cast::<u64>())
        });
        klog::record(
            b"GspLogPut",
            log_init_put,
            log_rm_put,
            u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2)),
            u64::from(bar0.read32(0x0011_0804)),
        );
        if log_init_put > 0 {
            if let Some(d) = self.log_init_dma.as_ref() {
                let p = d.as_ptr();
                // Contiguous LOGINIT ring starts at +0x0008 right after the put pointer (+0x0000).
                let w0 = unsafe { ptr::read_volatile(p.add(0x0008).cast::<u64>()) };
                let w1 = unsafe { ptr::read_volatile(p.add(0x0010).cast::<u64>()) };
                let w2 = unsafe { ptr::read_volatile(p.add(0x0018).cast::<u64>()) };
                let w3 = unsafe { ptr::read_volatile(p.add(0x0020).cast::<u64>()) };
                klog::record_u64x2(b"GspLogI0", w0, w1);
                klog::record_u64x2(b"GspLogI1", w2, w3);
            }
        }
        if let Some(wm) = self.wpr_meta_dma.as_ref() {
            let p = wm.as_ptr();
            let wpr_start = unsafe { ptr::read_volatile(p.add(0x70).cast::<u64>()) };
            let wpr_end = unsafe { ptr::read_volatile(p.add(0xa8).cast::<u64>()) };
            let fb_sz = unsafe { ptr::read_volatile(p.add(0xb0).cast::<u64>()) };
            let verified = unsafe { ptr::read_volatile(p.add(0xf8).cast::<u64>()) };
            let frts_off_out = unsafe { ptr::read_volatile(p.add(0x98).cast::<u64>()) };
            let gsp_off_out = unsafe { ptr::read_volatile(p.add(0x88).cast::<u64>()) };
            klog::record_u64x2(b"GspWm0", wpr_start, wpr_end);
            klog::record_u64x2(b"GspWm1", fb_sz, verified);
            klog::record_u64x2(b"GspWm2", gsp_off_out, frts_off_out);
        }
        if let Some(fs) = self.frts_sysmem_dma.as_ref() {
            let p = fs.as_ptr();
            let q0 = unsafe { ptr::read_volatile(p.cast::<u64>()) };
            let q1 = unsafe { ptr::read_volatile(p.add(8).cast::<u64>()) };
            let mut nz = 0u64;
            let mut off = 0usize;
            while off < fs.size() {
                if unsafe { ptr::read_volatile(p.add(off).cast::<u64>()) } != 0 {
                    nz += 1;
                }
                off += 8;
            }
            klog::record_u64x2(b"GspFrts0", q0, q1);
            klog::record_u64x2(b"GspFrts1", fs.phys_addr(), nz);
        }
        klog::record(
            b"GspDbg0",
            u64::from(bar0.read32(0x0011_165c)), // NV_PGSP_RISCV_BR_RETCODE
            u64::from(bar0.read32(0x0011_0094)), // NV_PGSP_FALCON_DEBUGINFO
            u64::from(bar0.read32(0x0011_00d0)), // NV_PGSP_FALCON_EXCI
            u64::from(bar0.read32(0x0011_0240)), // NV_PGSP_FALCON_SCTL
        );
        klog::record(
            b"GspFspSc",
            u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2)),
            u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2 + 4)),
            u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2 + 8)),
            u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2 + 12)),
        );
        klog::record(
            b"GspScr0",
            u64::from(bar0.read32(0x0011_0804)),
            u64::from(bar0.read32(0x0011_0808)),
            u64::from(bar0.read32(0x0011_080c)),
            u64::from(bar0.read32(0x0011_0810)),
        );
        klog::record(
            b"GspErr0",
            u64::from(bar0.read32(0x0000_14dc)), // NV_PBUS_VBIOS_SCRATCH (kfspDumpDebugState)
            u64::from(bar0.read32(0x0000_14fc)), // NV_PBUS_VBIOS_SCRATCH
            u64::from(bar0.read32(0x0011_0040)),
            u64::from(bar0.read32(0x0011_0044)),
        );
        // Dump first 4 telemetry words from 0x8aa374/0x8aa378 (`kfspDumpDebugState_GB202` 0x140bb5e83).
        let mut t = [0u32; 4];
        for (i, slot) in t.iter_mut().enumerate() {
            bar0.write32(0x008a_a374, 0x50 + (i as u32));
            *slot = bar0.read32(0x008a_a378);
        }
        klog::record(
            b"GspTel0",
            u64::from(t[0]),
            u64::from(t[1]),
            u64::from(t[2]),
            u64::from(t[3]),
        );
        klog::record(
            b"GspPmc0",
            u64::from(bar0.read32(0x0000_0600)),
            u64::from(bar0.read32(0x0000_0604)),
            u64::from(bar0.read32(0x0011_0080)), // NV_PGSP_FALCON_OS
            u64::from(bar0.read32(0x0011_1660)),
        );
        if let Some(bl) = self.bootloader_dma.as_ref() {
            let b0 = unsafe { ptr::read_volatile(bl.as_ptr().cast::<u64>()) };
            let s0 = self.signature_dma.as_ref().map_or(0, |s| unsafe {
                ptr::read_volatile(s.as_ptr().cast::<u64>())
            });
            klog::record_u64x2(b"GspBlSig", b0, s0);
        }
        klog::record(
            b"GspCcatQ",
            u64::from(bar0.read32(0x0011_0c38)),
            u64::from(bar0.read32(0x0011_0c3c)),
            u64::from(bar0.read32(0x0011_0108)), // NV_PGSP_FALCON_HWCFG
            u64::from(bar0.read32(0x0011_012c)), // NV_PGSP_FALCON_HWCFG1
        );
        if let Some(cr) = self.crash_report_dma.as_ref() {
            let p = cr.as_ptr();
            let c0 = unsafe { ptr::read_volatile(p.cast::<u64>()) };
            let c1 = unsafe { ptr::read_volatile(p.add(8).cast::<u64>()) };
            let c2 = unsafe { ptr::read_volatile(p.add(16).cast::<u64>()) };
            let c3 = unsafe { ptr::read_volatile(p.add(24).cast::<u64>()) };
            klog::record_u64x2(b"GspCr0", c0, c1);
            klog::record_u64x2(b"GspCr1", c2, c3);
        }
    }

    /// Cleanly tears down a live `GB202` GSP-RM session (`UNLOADING_GUEST_DRIVER` -> wait HALTED)
    /// and frees DMA only once GSP RISC-V is confirmed halted (preventing DMA-after-free).
    #[inline(never)]
    pub unsafe fn stop_live(&mut self, bar0: &mut MappedBar0) {
        if !self.fsp_sent && !self.ready {
            self.release_dma();
            return;
        }
        if bar0.read32(0) == u32::MAX {
            self.ready = false;
            self.fsp_sent = false;
            self.release_dma();
            return;
        }
        let gsp_active = (bar0.read32(NV_PGSP_RISCV_CPUCTL) & RISCV_CPUCTL_ACTIVE) != 0;
        if self.ready || (self.fsp_sent && self.shm_dma.is_some() && gsp_active) {
            // R620 (`621.01` `0x1401ba4eb`): `GMCAPI_CMD_GSP_UNLOAD (0x0001_0004)` with 8-byte
            // `0u64` flags payload cleanly shuts down GSP-RM, tears down WPR2, and halts RISC-V.
            zero_bytes(&mut self.wire_buf[..8]);
            let _ = self.push_wire_gmcapi(Some(bar0), gmcapi_cmd::GSP_UNLOAD, 8, 0);
            let dl = now_us().saturating_add(5_000_000);
            while now_us() < dl {
                // Pump any unload-time CPU sequencer (`0x1002`), NOCAT, or `GSP_UNLOAD` reply.
                if let Ok(Some(msg)) = self.recv_msg_620(bar0, 5_000) {
                    match msg {
                        Msg620::Rpc(rpc, plen) if rpc.function == event::GSP_RUN_CPU_SEQUENCER => {
                            let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                            let mut seq_host = LiveSequencerHost {
                                bar0,
                                saved: [0; REG_SAVE_AREA_LEN],
                            };
                            let _ = gsp_sequencer::execute_rpc_sequencer(
                                &mut seq_host,
                                &self.scratch[pstart..pstart + plen],
                            );
                        }
                        Msg620::GmcApi(hdr, _)
                            if hdr.is_response() && hdr.command_id() == gmcapi_cmd::GSP_UNLOAD =>
                        {
                            klog::record(
                                b"GspUnlRx",
                                u64::from(hdr.command),
                                u64::from(hdr.param),
                                hdr.sequence,
                                0,
                            );
                        }
                        _ => {}
                    }
                }
                let cpuctl = bar0.read32(NV_PGSP_RISCV_CPUCTL);
                if cpuctl != u32::MAX && (cpuctl & RISCV_CPUCTL_HALTED) != 0 {
                    break;
                }
                sleep_us(2_000);
            }
            self.ready = false;
        }
        let mut halted = false;
        let dl = now_us().saturating_add(2_000_000);
        while now_us() < dl {
            let cpuctl = bar0.read32(NV_PGSP_RISCV_CPUCTL);
            if cpuctl != u32::MAX && (cpuctl & RISCV_CPUCTL_HALTED) != 0 {
                halted = true;
                break;
            }
            sleep_us(2_000);
        }
        klog::record(
            b"GspUnload",
            u64::from(halted),
            u64::from(bar0.read32(NV_PGSP_RISCV_CPUCTL)),
            u64::from(bar0.read32(NV_PFB_PRI_MMU_WPR2_ADDR_LO)),
            u64::from(bar0.read32(NV_PFB_PRI_MMU_WPR2_ADDR_HI)),
        );
        if halted {
            fsp::program_sysmem_flush(bar0, 0);
            self.fsp_sent = false;
            self.release_dma();
        } else {
            // Keep DMA pinned rather than freeing memory while GSP could still touch it.
            klog::record(b"GspLeakDm", 1, 0, 0, 0);
            self.phase = BootPhase::Reset;
        }
    }

    /// Releases the temporary `ucodes_ga10x.bin` Radix3 DMA buffers (freed right after
    /// `EVENT_GSP_INIT_DONE` matching `621.01` `0x1401b9e39`, or on full session teardown).
    #[inline(never)]
    fn release_ucodes_dma(&mut self) {
        let mut i = 0usize;
        while i < MAX_UCODES_RUNS {
            if let Some(mut d) = self.ucodes_runs[i].take() {
                d.free();
            }
            self.ucodes_page_runs[i] = PageRun::new(0, 0);
            i += 1;
        }
        self.ucodes_run_count = 0;
        if let Some(mut d) = self.ucodes_radix3_dma.take() {
            d.free();
        }
    }

    /// Releases all coherent DMA buffers owned by this session.
    #[inline(never)]
    pub fn release_dma(&mut self) {
        self.ready = false;
        self.fsp_sent = false;
        self.phase = BootPhase::Reset;
        self.cmdq_write_ptr = 0;
        self.msgq_read_ptr = 0;
        self.release_ucodes_dma();
        let mut i = 0usize;
        while i < MAX_IMAGE_RUNS {
            if let Some(mut d) = self.image_runs[i].take() {
                d.free();
            }
            self.page_runs[i] = PageRun::new(0, 0);
            i += 1;
        }
        self.image_run_count = 0;
        if let Some(mut d) = self.shm_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.rmargs_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.rmargs_shared_page_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.libos_args_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.log_init_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.log_intr_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.log_rm_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.log_mnoc_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.log_dbg_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.log_root_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.log_rmon_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.log_krnl_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.radix3_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.signature_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.bootloader_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.wpr_meta_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.fmc_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.fmc_args_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.sysmem_flush_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.oom_report_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.crash_report_dma.take() {
            d.free();
        }
        if let Some(mut d) = self.frts_sysmem_dma.take() {
            d.free();
        }
    }

    /// Destroys a NonPagedPool `GspRuntimeSession` pointer safely.
    #[inline(never)]
    pub unsafe fn destroy(ptr: *mut Self) {
        if !ptr.is_null() {
            unsafe {
                // Only free DMA if `stop_live` already cleared `fsp_sent`.
                if !(*ptr).fsp_sent {
                    (*ptr).release_dma();
                }
                ExFreePoolWithTag(ptr.cast(), NVWIN_POOL_TAG);
            }
        }
    }

    /// Live `GB202` (RTX 5090) FSP CoT -> WPR2 -> LibOS3 -> R620 MCTP -> GSP-RM bring-up.
    #[inline(never)]
    pub unsafe fn try_start_live(
        &mut self,
        bar0: &mut MappedBar0,
        identity: ProbedIdentity,
        bar0_info: PciResourceBar,
        bar1_info: PciResourceBar,
        bar2_info: PciResourceBar,
        pci_bus: u32,
    ) -> Result<(), NvStatus> {
        self.release_dma();

        // Pre-flight WPR2 guard (`kgspIsWpr2Up_GH100`, `621.01` `0x140955850`): if WPR2 is
        // already locked from an abnormal prior shutdown, FSP will refuse a second CoT.
        let usable_fb_mb = bar0.read32(NV_USABLE_FB_SIZE_IN_MB);
        if identity.gsp_firmware.is_none() || identity.arch_family != ArchFamily::Blackwell2 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        if is_wpr2_up(bar0) {
            klog::record(
                b"GspWprUp",
                u64::from(bar0.read32(NV_PFB_PRI_MMU_WPR2_ADDR_LO)),
                u64::from(bar0.read32(NV_PFB_PRI_MMU_WPR2_ADDR_HI)),
                u64::from(bar0.read32(NV_PGSP_RISCV_CPUCTL)),
                u64::from(bar0.read32(NV_PGSP_FALCON_HWCFG2)),
            );
            return Err(NvStatus::STATE_IN_USE);
        }

        // Consumer/workstation `GB202` (`ArchFamily::Blackwell2`) does not run Hopper/Blackwell1
        // hardware Confidential Compute mode; select `.fwsignature_gb20x` (non-CC).
        let _ = bar0.read32(NV_PFB_PRI_MMU_CC_CTL);
        self.cc_state.hw_cc_enabled = false;

        // 1. Load staged DriverStore firmware blobs (gsp_ga10x.bin, bootloader_gb202.bin, fmc_gb202.bin).
        let fw_buf = match unsafe { load_driver_store_gsp(identity.arch_family) } {
            Ok(b) => b,
            Err(nt) => {
                klog::record(b"GspNoFw", u64::from(nt.raw() as u32), 1, 0, 0);
                return Err(NvStatus::OBJECT_NOT_FOUND);
            }
        };
        let bl_buf = match unsafe { load_driver_store_bootloader_gb202() } {
            Ok(b) => b,
            Err(nt) => {
                klog::record(b"GspNoFw", u64::from(nt.raw() as u32), 2, 0, 0);
                return Err(NvStatus::OBJECT_NOT_FOUND);
            }
        };
        let fmc_buf = match unsafe { load_driver_store_fmc_gb202() } {
            Ok(b) => b,
            Err(nt) => {
                klog::record(b"GspNoFw", u64::from(nt.raw() as u32), 3, 0, 0);
                return Err(NvStatus::OBJECT_NOT_FOUND);
            }
        };

        let img = GspElfImage::parse(
            fw_buf.as_slice(),
            ArchFamily::Blackwell2,
            self.cc_state.hw_cc_enabled,
        )
        .map_err(|_| NvStatus::INVALID_DATA)?;
        let (bl_img, bl_code_off, bl_data_off, bl_manifest_off) =
            parse_riscv_bootloader(bl_buf.as_slice()).map_err(|_| NvStatus::INVALID_DATA)?;
        let fmc = fsp::parse_fmc(fmc_buf.as_slice()).map_err(|_| NvStatus::INVALID_DATA)?;

        klog::record(
            b"GspFwOk",
            img.fw_image.len() as u64,
            img.signature.len() as u64,
            bl_img.len() as u64,
            fmc.image.len() as u64,
        );

        // 2. Allocate & program sysmem flush page (`FBHUB0_FLUSH_SYSMEM_HI/LO`).
        let boot_max_phys = 0xffff_ffffu64;
        self.sysmem_flush_dma = unsafe {
            DmaAllocation::alloc_coherent(GSP_PAGE as usize, boot_max_phys)
                .or_else(|| DmaAllocation::alloc_coherent(GSP_PAGE as usize, DEFAULT_DMA_MAX_PHYS))
        };
        let Some(flush_dma) = self.sysmem_flush_dma.as_ref().map(|d| d.phys_addr()) else {
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };
        fsp::program_sysmem_flush(bar0, flush_dma);

        // 3. Stage RISC-V bootloader into coherent DMA.
        let bl_alloc_len = align_up(bl_img.len() as u64, GSP_PAGE) as usize;
        self.bootloader_dma = unsafe {
            DmaAllocation::alloc_coherent(bl_alloc_len, boot_max_phys)
                .or_else(|| DmaAllocation::alloc_coherent(bl_alloc_len, DEFAULT_DMA_MAX_PHYS))
        };
        let Some(bl_dma_addr) = self.bootloader_dma.as_mut().map(|d| {
            unsafe { copy_to_dma(d.as_mut_ptr(), bl_img) };
            d.phys_addr()
        }) else {
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };

        // 4. Stage `.fwimage` (~18 MiB) in 1 MiB coherent runs + build 3-level Radix3 page tables.
        let radix3 =
            GspRadix3Layout::compute(img.fw_image.len() as u64).ok_or(NvStatus::INVALID_DATA)?;
        let runs = img.fw_image.len().div_ceil(IMAGE_RUN_BYTES);
        if runs == 0 || runs > MAX_IMAGE_RUNS {
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        }
        for run in 0..runs {
            let off = run * IMAGE_RUN_BYTES;
            let raw_len = (img.fw_image.len() - off).min(IMAGE_RUN_BYTES);
            let alloc_len = align_up(raw_len as u64, GSP_PAGE) as usize;
            let Some(mut d) = (unsafe {
                DmaAllocation::alloc_coherent(alloc_len, boot_max_phys)
                    .or_else(|| DmaAllocation::alloc_coherent(alloc_len, DEFAULT_DMA_MAX_PHYS))
            }) else {
                klog::record(b"GspImgOom", run as u64, alloc_len as u64, 0, 0);
                self.release_dma();
                return Err(NvStatus::INSUFFICIENT_RESOURCES);
            };
            unsafe { copy_to_dma(d.as_mut_ptr(), &img.fw_image[off..off + raw_len]) };
            self.page_runs[run] = PageRun::new(d.phys_addr(), alloc_len as u64);
            self.image_runs[run] = Some(d);
            self.image_run_count = run + 1;
        }
        self.radix3_dma = unsafe {
            DmaAllocation::alloc_coherent(radix3.pt_bytes as usize, boot_max_phys).or_else(|| {
                DmaAllocation::alloc_coherent(radix3.pt_bytes as usize, DEFAULT_DMA_MAX_PHYS)
            })
        };
        let Some(radix3_addr) = self.radix3_dma.as_mut().and_then(|d| {
            let phys = d.phys_addr();
            radix3
                .build_page_tables(
                    unsafe { d.as_bytes_mut() },
                    phys,
                    &self.page_runs[..self.image_run_count],
                )
                .map(|()| phys)
        }) else {
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };

        // 5. Stage `.fwsignature_gb20x` (4 KiB) into coherent DMA.
        let sig_len = align_up(img.signature.len() as u64, 256);
        let sig_alloc_len = align_up(sig_len, GSP_PAGE) as usize;
        self.signature_dma = unsafe {
            DmaAllocation::alloc_coherent(sig_alloc_len, boot_max_phys)
                .or_else(|| DmaAllocation::alloc_coherent(sig_alloc_len, DEFAULT_DMA_MAX_PHYS))
        };
        let Some(sig_addr) = self.signature_dma.as_mut().map(|d| {
            unsafe { copy_to_dma(d.as_mut_ptr(), img.signature) };
            d.phys_addr()
        }) else {
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };

        // 5b. Stage optional R620 `ucodes_ga10x.bin` (~53.5 MiB) into 1 MiB coherent runs + Radix3
        // (`RMARGS + 0x98/+0xa0`, matching `621.01` `0x1401b1335`, freed right after `GSP_INIT_DONE`).
        let (ucodes_radix3_addr, ucodes_size) = self.stage_ucodes_radix3();

        let real_fb_size = if usable_fb_mb != 0 && usable_fb_mb != u32::MAX {
            u64::from(usable_fb_mb) << 20
        } else {
            bar1_info.size.max(0x1_0000_0000)
        };
        let (wpr_meta_addr, libos_pa) = self.stage_libos_and_wpr_meta(
            img.fw_image.len() as u64,
            radix3_addr,
            bl_dma_addr,
            bl_alloc_len as u64,
            bl_code_off,
            bl_data_off,
            bl_manifest_off,
            sig_addr,
            sig_len,
            real_fb_size,
            ucodes_radix3_addr,
            ucodes_size,
        )?;

        // 8. Stage GSP-FMC image + `GSP_FMC_BOOT_PARAMS` (`88` B) into coherent DMA.
        let fmc_alloc_len = align_up(fmc.image.len() as u64, GSP_PAGE) as usize;
        self.fmc_dma =
            unsafe { DmaAllocation::alloc_coherent(fmc_alloc_len, DEFAULT_DMA_MAX_PHYS) };
        self.fmc_args_dma =
            unsafe { DmaAllocation::alloc_coherent(GSP_PAGE as usize, DEFAULT_DMA_MAX_PHYS) };
        let (Some(fmc_addr), Some(fmc_args_addr)) = (
            self.fmc_dma.as_mut().map(|d| {
                unsafe { copy_to_dma(d.as_mut_ptr(), fmc.image) };
                d.phys_addr()
            }),
            self.fmc_args_dma.as_mut().and_then(|d| {
                let phys = d.phys_addr();
                let b = unsafe { d.as_bytes_mut() };
                fsp::write_fmc_args_r620(b, wpr_meta_addr, libos_pa)
                    .ok()
                    .map(|()| phys)
            }),
        ) else {
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };

        // 9. Pre-queue R620 `GMCAPI_CMD_GSP_INIT` (`0x0001_0001`) into `shm` `cmdq`.
        self.queue_boot_sysinfo_and_registry(bar0, bar0_info, bar1_info, bar2_info, pci_bus)?;

        // 10-14. Execute FSP CoT -> GSP release -> BCR done -> GSP_INIT_DONE -> STATIC_INFO -> POST_OBJGPU.
        let res = self.execute_fsp_and_gsp_handshake(bar0, &fmc, fmc_addr, fmc_args_addr);
        if res.is_err() && self.fsp_sent {
            // Immediately attempt clean GSP-RM unload (`UNLOADING_GUEST_DRIVER`) so a partial
            // boot never leaves WPR2 locked on the GPU.
            unsafe { self.stop_live(bar0) };
        }
        res
    }

    /// Stages `\SystemRoot\System32\drivers\ucodes_ga10x.bin` into 1 MiB coherent DMA runs and a
    /// 3-level Radix3 page table (`RMARGS + 0x98/+0xa0`), returning `(radix3_pa, bytes)` or `(0, 0)`.
    #[inline(never)]
    fn stage_ucodes_radix3(&mut self) -> (u64, u64) {
        let Ok(uc_buf) = (unsafe { load_driver_store_ucodes_ga10x() }) else {
            klog::record(b"GspUcNo", 0, 0, 0, 0);
            return (0, 0);
        };
        let bytes = uc_buf.as_slice();
        let Some(r3) = GspRadix3Layout::compute(bytes.len() as u64) else {
            return (0, 0);
        };
        let runs = bytes.len().div_ceil(IMAGE_RUN_BYTES);
        if runs == 0 || runs > MAX_UCODES_RUNS {
            return (0, 0);
        }
        for run in 0..runs {
            let off = run * IMAGE_RUN_BYTES;
            let raw_len = (bytes.len() - off).min(IMAGE_RUN_BYTES);
            let alloc_len = align_up(raw_len as u64, GSP_PAGE) as usize;
            let Some(mut d) =
                (unsafe { DmaAllocation::alloc_coherent(alloc_len, DEFAULT_DMA_MAX_PHYS) })
            else {
                klog::record(b"GspUcOom", run as u64, alloc_len as u64, 0, 0);
                self.release_ucodes_dma();
                return (0, 0);
            };
            unsafe { copy_to_dma(d.as_mut_ptr(), &bytes[off..off + raw_len]) };
            self.ucodes_page_runs[run] = PageRun::new(d.phys_addr(), alloc_len as u64);
            self.ucodes_runs[run] = Some(d);
            self.ucodes_run_count = run + 1;
        }
        self.ucodes_radix3_dma =
            unsafe { DmaAllocation::alloc_coherent(r3.pt_bytes as usize, DEFAULT_DMA_MAX_PHYS) };
        let Some(r3_pa) = self.ucodes_radix3_dma.as_mut().and_then(|d| {
            let phys = d.phys_addr();
            r3.build_page_tables(
                unsafe { d.as_bytes_mut() },
                phys,
                &self.ucodes_page_runs[..self.ucodes_run_count],
            )
            .map(|()| phys)
        }) else {
            self.release_ucodes_dma();
            return (0, 0);
        };
        klog::record_u64x2(b"GspUcOk", r3_pa, bytes.len() as u64);
        (r3_pa, bytes.len() as u64)
    }

    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    fn stage_libos_and_wpr_meta(
        &mut self,
        fw_image_len: u64,
        radix3_addr: u64,
        bl_dma_addr: u64,
        bl_alloc_len: u64,
        bl_code_off: u32,
        bl_data_off: u32,
        bl_manifest_off: u32,
        sig_addr: u64,
        sig_len: u64,
        real_fb_size: u64,
        ucodes_radix3_addr: u64,
        ucodes_size: u64,
    ) -> Result<(u64, u64), NvStatus> {
        // 6. Allocate & populate all 8 R620 LibOS3 contiguous log rings (`LOGINIT`/`LOGINTR`/
        // `LOGRM`/`LOGMNOC`/`LOGDBG`/`LOGROOT`/`LOGRMON`/`LOGKRNL`), `shm` queues, `RMARGS`,
        // `OOMRPT`, and `libos_args` (exact 10-entry table matching live `621.01`).
        self.log_init_dma = unsafe {
            DmaAllocation::alloc_coherent(LIBOS_LOG_BYTES as usize, DEFAULT_DMA_MAX_PHYS)
        };
        self.log_intr_dma = unsafe {
            DmaAllocation::alloc_coherent(LIBOS_LOG_BYTES as usize, DEFAULT_DMA_MAX_PHYS)
        };
        self.log_rm_dma = unsafe {
            DmaAllocation::alloc_coherent(LIBOS_LOG_BYTES as usize, DEFAULT_DMA_MAX_PHYS)
        };
        self.log_mnoc_dma = unsafe {
            DmaAllocation::alloc_coherent(LIBOS_LOG_BYTES as usize, DEFAULT_DMA_MAX_PHYS)
        };
        self.log_dbg_dma = unsafe {
            DmaAllocation::alloc_coherent(LIBOS_LOG_BYTES as usize, DEFAULT_DMA_MAX_PHYS)
        };
        self.log_root_dma =
            unsafe { DmaAllocation::alloc_coherent(GSP_PAGE as usize, DEFAULT_DMA_MAX_PHYS) };
        self.log_rmon_dma =
            unsafe { DmaAllocation::alloc_coherent(GSP_PAGE as usize, DEFAULT_DMA_MAX_PHYS) };
        self.log_krnl_dma = unsafe {
            DmaAllocation::alloc_coherent(LIBOS_LOG_BYTES as usize, DEFAULT_DMA_MAX_PHYS)
        };
        self.queues = Queues::new(GSP_QUEUE_BYTES);
        self.shm_dma = unsafe {
            DmaAllocation::alloc_coherent(self.queues.total_bytes() as usize, DEFAULT_DMA_MAX_PHYS)
        };
        self.rmargs_dma =
            unsafe { DmaAllocation::alloc_coherent(GSP_PAGE as usize, DEFAULT_DMA_MAX_PHYS) };
        self.rmargs_shared_page_dma =
            unsafe { DmaAllocation::alloc_coherent(GSP_PAGE as usize, DEFAULT_DMA_MAX_PHYS) };
        self.libos_args_dma =
            unsafe { DmaAllocation::alloc_uncached(GSP_PAGE as usize, DEFAULT_DMA_MAX_PHYS) };
        self.oom_report_dma =
            unsafe { DmaAllocation::alloc_coherent(0x4000, DEFAULT_DMA_MAX_PHYS) };
        self.crash_report_dma =
            unsafe { DmaAllocation::alloc_coherent(GSP_PAGE as usize, DEFAULT_DMA_MAX_PHYS) };

        let (
            Some(log_init),
            Some(log_intr),
            Some(log_rm),
            Some(log_mnoc),
            Some(log_dbg),
            Some(log_root),
            Some(log_rmon),
            Some(log_krnl),
        ) = (
            self.log_init_dma.as_ref(),
            self.log_intr_dma.as_ref(),
            self.log_rm_dma.as_ref(),
            self.log_mnoc_dma.as_ref(),
            self.log_dbg_dma.as_ref(),
            self.log_root_dma.as_ref(),
            self.log_rmon_dma.as_ref(),
            self.log_krnl_dma.as_ref(),
        )
        else {
            klog::record(b"GspShmOom", LIBOS_LOG_BYTES, 1, 0, 0);
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };
        let (
            Some(shm),
            Some(rmargs),
            Some(rmargs_shared_page),
            Some(libos_args),
            Some(oom_report),
            Some(crash_report),
        ) = (
            self.shm_dma.as_mut(),
            self.rmargs_dma.as_mut(),
            self.rmargs_shared_page_dma.as_ref(),
            self.libos_args_dma.as_mut(),
            self.oom_report_dma.as_ref(),
            self.crash_report_dma.as_ref(),
        )
        else {
            klog::record(b"GspShmOom", self.queues.total_bytes(), 0, 0, 0);
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };

        let log_init_pa = log_init.phys_addr();
        let log_intr_pa = log_intr.phys_addr();
        let log_rm_pa = log_rm.phys_addr();
        let log_mnoc_pa = log_mnoc.phys_addr();
        let log_dbg_pa = log_dbg.phys_addr();
        let log_root_pa = log_root.phys_addr();
        let log_rmon_pa = log_rmon.phys_addr();
        let log_krnl_pa = log_krnl.phys_addr();
        let shm_pa = shm.phys_addr();
        let rmargs_pa = rmargs.phys_addr();
        let rmargs_shared_pa = rmargs_shared_page.phys_addr();
        let libos_pa = libos_args.phys_addr();
        let oom_pa = oom_report.phys_addr();
        let crash_pa = crash_report.phys_addr();

        if self
            .queues
            .write_headers_r620(unsafe { shm.as_bytes_mut() }, shm_pa)
            .is_err()
            || self
                .queues
                .write_rm_args_r620_ext(
                    unsafe { rmargs.as_bytes_mut() },
                    shm_pa,
                    rmargs_shared_pa,
                    GSP_PAGE,
                    ucodes_radix3_addr,
                    ucodes_size,
                )
                .is_err()
        {
            self.release_dma();
            return Err(NvStatus::INVALID_ARGUMENT);
        }

        let r620_libos = LibosR620InitArgs {
            log_init_pa,
            log_intr_pa,
            log_rm_pa,
            log_mnoc_pa,
            log_dbg_pa,
            log_root_pa,
            log_rmon_pa,
            log_krnl_pa,
            rmargs_pa,
            oom_report_pa: oom_pa,
            log_size: LIBOS_LOG_BYTES,
            small_log_size: GSP_PAGE,
            oom_report_size: 0x4000,
        };
        if write_libos3_rmargs_r620_full(unsafe { libos_args.as_bytes_mut() }, &r620_libos).is_err()
        {
            self.release_dma();
            return Err(NvStatus::INVALID_ARGUMENT);
        }

        // 7. Build & stage `GspFwWprMeta` (256 B) for GB202 (`init_wpr_meta_gh100`),
        // matching live-captured `621.01` RTX 5090 GSP-RM values (`nonWprHeap = 0x01350000`,
        // `gspFwHeap = 0x03200000`, `pmuReserved = 0x00900000`, `WPR2_LO = 0x07f11200`).
        let _ = real_fb_size;
        let wpr_heap_size: u64 = GB20X_WPR_HEAP_SIZE;
        let non_wpr_heap_size: u64 = GB20X_NON_WPR_HEAP_SIZE;
        klog::record(
            b"GspBlOff",
            u64::from(bl_code_off),
            u64::from(bl_data_off),
            u64::from(bl_manifest_off),
            bl_alloc_len,
        );
        let wpr_meta = init_wpr_meta_gh100(&Gh100WprInputs {
            pmu_reserved_size: GB20X_PMU_RESERVED as u32,
            sysmem_addr_of_radix3_elf: radix3_addr,
            size_of_radix3_elf: fw_image_len,
            sysmem_addr_of_bootloader: bl_dma_addr,
            size_of_bootloader: bl_alloc_len,
            bootloader_code_offset: u64::from(bl_code_off),
            bootloader_data_offset: u64::from(bl_data_off),
            bootloader_manifest_offset: u64::from(bl_manifest_off),
            sysmem_addr_of_signature: sig_addr,
            size_of_signature: sig_len,
            non_wpr_heap_size,
            gsp_fw_heap_size: wpr_heap_size,
            frts_size: u64::from(FRTS_BYTES),
            vf_partition_count: 0,
            sysmem_addr_of_crash_report: crash_pa,
            size_of_crash_report: GSP_PAGE as u32,
            sriov_enabled: false,
        });
        self.wpr_meta_dma =
            unsafe { DmaAllocation::alloc_coherent(GSP_PAGE as usize, DEFAULT_DMA_MAX_PHYS) };
        let Some(wpr_meta_addr) = self.wpr_meta_dma.as_mut().and_then(|d| {
            wpr_meta
                .write_le_bytes(unsafe { d.as_bytes_mut() })
                .map(|_| d.phys_addr())
        }) else {
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };
        Ok((wpr_meta_addr, libos_pa))
    }

    #[inline(never)]
    fn queue_boot_sysinfo_and_registry(
        &mut self,
        bar0: &MappedBar0,
        bar0_info: PciResourceBar,
        bar1_info: PciResourceBar,
        bar2_info: PciResourceBar,
        pci_bus: u32,
    ) -> Result<(), NvStatus> {
        // Probe BAR0 PCI config mirror (`NV_EP_PCFGM_BASE`): Hopper/Blackwell (`GB202`) uses
        // `0x0009_2000` (`621.01` `0x1409b5880`); legacy pre-Hopper uses `0x0008_8000` (`0x140616780`).
        // On GB202 `0x8802c` PRI-faults (`0xbadf1100`) while `0x92000..0x92fff` mirrors full 4 KiB
        // PCIe config space, so prefer `0x0009_2000` whenever it carries vendor ID `0x10de`.
        let pcfg_92 = bar0.read32(0x0009_2000);
        let pcfg_92_sub = bar0.read32(0x0009_202c);
        let pcfg_88 = bar0.read32(0x0008_8000);
        let pci_cfg_base = if (pcfg_92 & 0xffff) == 0x10de {
            0x0009_2000
        } else if (pcfg_88 & 0xffff) == 0x10de {
            0x0008_8000
        } else {
            0x0009_2000
        };
        klog::record(
            b"GspPcfg",
            u64::from(pcfg_92),
            u64::from(pcfg_92_sub),
            u64::from(pcfg_88),
            u64::from(pci_cfg_base),
        );
        self.rpc_seq = 0;
        // Read the actual PCI identity from the config mirror instead of hardcoding the
        // RTX 5090's IDs, so the GSP-RM boot TLV describes whichever NVIDIA GPU the driver
        // bound to. Config space: +0x00 = vendor(lo16)|device(hi16), +0x08 = revision,
        // +0x2c = subsystem_vendor(lo16)|subsystem_device(hi16).
        let cfg_vnd_dev = bar0.read32(pci_cfg_base);
        let cfg_rev = bar0.read32(pci_cfg_base + 0x08) & 0xff;
        let cfg_subsys = bar0.read32(pci_cfg_base + 0x2c);
        klog::record(
            b"GspPciId",
            u64::from(cfg_vnd_dev),
            u64::from(cfg_rev),
            u64::from(cfg_subsys),
            0,
        );
        let sys_info = GspSystemInfo {
            gpu_phys_addr: bar0_info.physical_address,
            gpu_phys_fb_addr: bar1_info.physical_address,
            gpu_phys_inst_addr: bar2_info.physical_address,
            gpu_phys_io_addr: 0,
            nv_domain_bus_device_func: u64::from((pci_bus & 0xff) << 8),
            max_user_va: 0x0000_7fff_ffff_0000,
            // Linux nvdriver PR #776: GB202..GB207 uses (0x92000, 0x1000); keep Rubin (arch 0x1c) at (0, 0).
            pci_config_mirror_base: if ((bar0.read32(0) >> 24) & 0x1f) == 0x1c {
                0
            } else {
                pci_cfg_base
            },
            pci_config_mirror_size: if ((bar0.read32(0) >> 24) & 0x1f) == 0x1c {
                0
            } else {
                0x1000
            },
            pci_vendor_device_id: cfg_vnd_dev,
            pci_sub_id: cfg_subsys,
            pci_rev_id: cfg_rev,
            cl_pdb_properties: 1,
            behind_bridge: true,
            flr_supported: true,
            bar0_64b: true,
            is_passthru: true,
            link_cap: 0,
            host_page_size: 0x1000,
        };
        // R620 (`621.01` `0x1401b9d66` -> `0x1401272e6`) boots GSP-RM with `NVDM_TYPE_GMCAPI`
        // (`0x26`) `GMCAPI_CMD_GSP_INIT` (`0x0001_0001`, `max_response_size = 0xc000`) carrying
        // the 64-bit TLV stream built at `0x1401adba0`.
        let tlv_len = sys_info
            .encode_r620_gsp_init_tlv(&mut self.wire_buf)
            .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        self.push_wire_gmcapi(None, gmcapi_cmd::GSP_INIT, tlv_len, 0xc000)?;
        self.phase = BootPhase::RegistrySent;
        Ok(())
    }

    #[inline(never)]
    fn execute_fsp_and_gsp_handshake(
        &mut self,
        bar0: &mut MappedBar0,
        fmc: &fsp::Fmc<'_>,
        fmc_addr: u64,
        fmc_args_addr: u64,
    ) -> Result<(), NvStatus> {
        // 10. Wait for FSP secure boot complete & queue idle, then submit 868B `NVDM_TYPE_COT`.
        let dl_fsp = now_us().saturating_add(5_000_000);
        while !fsp::boot_complete(bar0) {
            if now_us() >= dl_fsp {
                klog::record(
                    b"GspFspTo",
                    u64::from(bar0.read32(fsp::THERM_FSP_BOOT_COMPLETE)),
                    0,
                    0,
                    0,
                );
                self.release_dma();
                return Err(NvStatus::TIMEOUT);
            }
            sleep_us(2_000);
        }
        let dl_can = now_us().saturating_add(1_000_000);
        while !fsp::can_send(bar0) {
            if now_us() >= dl_can {
                klog::record(
                    b"GspFspBsy",
                    u64::from(bar0.read32(fsp::FSP_QUEUE_HEAD)),
                    u64::from(bar0.read32(fsp::FSP_QUEUE_TAIL)),
                    u64::from(bar0.read32(fsp::FSP_MSGQ_HEAD)),
                    u64::from(bar0.read32(fsp::FSP_MSGQ_TAIL)),
                );
                self.release_dma();
                return Err(NvStatus::STATE_IN_USE);
            }
            sleep_us(1_000);
        }

        // 621.01 `kfspCreateAndPopulateCotPayload_GB202` (`0x140bb4218` + `0x140bb426f`):
        // Probe FSP capability for NVDM type 0x20 via 0x16([0x20]), then send 0x20([0x01]).
        if let Ok(len16) = fsp::write_nvdm_byte_packet(
            &mut self.wire_buf[..16],
            fsp::NVDM_TYPE_FSP_QUERY_CAPS,
            fsp::NVDM_TYPE_FSP_R620_INIT,
        ) {
            if fsp::send(bar0, &self.wire_buf[..len16]).is_ok() {
                let mut rep16 = None;
                let dl16 = now_us().saturating_add(1_000_000);
                while now_us() < dl16 {
                    match fsp::take_reply(bar0) {
                        Ok(Some(r)) => {
                            rep16 = Some(r);
                            break;
                        }
                        Ok(None) => sleep_us(1_000),
                        Err(_) => break,
                    }
                }
                if let Some(r16) = rep16 {
                    klog::record(
                        b"GspFsp16",
                        u64::from(r16.task_id),
                        u64::from(r16.command),
                        u64::from(r16.error),
                        0,
                    );
                    if r16.error == 0 {
                        let dl_c2 = now_us().saturating_add(1_000_000);
                        while !fsp::can_send(bar0) && now_us() < dl_c2 {
                            sleep_us(1_000);
                        }
                        if let Ok(len20) = fsp::write_nvdm_byte_packet(
                            &mut self.wire_buf[..16],
                            fsp::NVDM_TYPE_FSP_R620_INIT,
                            1,
                        ) {
                            if fsp::send(bar0, &self.wire_buf[..len20]).is_ok() {
                                let dl20 = now_us().saturating_add(1_000_000);
                                while now_us() < dl20 {
                                    match fsp::take_reply(bar0) {
                                        Ok(Some(r20)) => {
                                            klog::record(
                                                b"GspFsp20",
                                                u64::from(r20.task_id),
                                                u64::from(r20.command),
                                                u64::from(r20.error),
                                                0,
                                            );
                                            break;
                                        }
                                        Ok(None) => sleep_us(1_000),
                                        Err(_) => break,
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        let dl_can_cot = now_us().saturating_add(1_000_000);
        while !fsp::can_send(bar0) && now_us() < dl_can_cot {
            sleep_us(1_000);
        }

        // 621.01 `kfspCreateAndPopulateCotPayload_GB202` (`0x140bb43f7..0x140bb4607`):
        // Allocate 1 MiB zeroed FRTS sysmem buffer, program `NV_PBUS_SW_SCRATCH(61..63)`
        // (`0x14f4`/`0x14f8`/`0x14fc = 0x0001_0100`), and populate both `frtsSysmemOffset`
        // and `frtsVidmemOffset`: on `GB202`, `KernelFsp + 0x1c0` (`0x14181c7b6` -> `0x140006210`)
        // returns `0`, so `frtsVidmemOffset = align_up(vgaWorkspaceSize(0x20000) + pmuReserved(0x900000), 0x20000) = 0x00920000`.
        self.frts_sysmem_dma =
            unsafe { DmaAllocation::alloc_coherent(FRTS_BYTES as usize, DEFAULT_DMA_MAX_PHYS) };
        let Some(frts_sysmem_pa) = self.frts_sysmem_dma.as_ref().map(|d| d.phys_addr()) else {
            self.release_dma();
            return Err(NvStatus::INSUFFICIENT_RESOURCES);
        };
        fsp::program_frts_sysmem_scratch(bar0, frts_sysmem_pa, FRTS_BYTES);
        let frts_off = (0x02_0000u64 + GB20X_PMU_RESERVED + 0x1_ffff) & !0x1_ffff;
        fsp::write_cot_packet_with_frts_sysmem(
            &mut self.wire_buf[..COT_PACKET_BYTES],
            fmc,
            fmc_addr,
            fmc_args_addr,
            frts_off,
            frts_sysmem_pa,
        )
        .map_err(|_| NvStatus::INVALID_ARGUMENT)?;

        // Clear `NV_PBUS_SW_SCRATCH(55)` (`0x14dc`, matching `gpuClearGspFmcErrorCode_GH100`
        // `0x140687660`), CrashCat queue 7, and any stale MAILBOX0/1 before sending FSP CoT.
        bar0.write32(0x0000_14dc, 0);
        bar0.write32(0x0011_0c38, 0);
        bar0.write32(0x0011_0c3c, 0);
        bar0.write32(NV_PGSP_FALCON_MAILBOX0, 0);
        bar0.write32(NV_PGSP_FALCON_MAILBOX1, 0);
        let clr_mb0 = bar0.read32(NV_PGSP_FALCON_MAILBOX0);
        klog::record(
            b"GspClrMb",
            u64::from(clr_mb0),
            u64::from(bar0.read32(NV_PGSP_FALCON_HWCFG2)),
            u64::from(bar0.read32(NV_PGSP_RISCV_CPUCTL)),
            0,
        );

        core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
        self.fsp_sent = true;
        fsp::send(bar0, &self.wire_buf[..COT_PACKET_BYTES])?;

        // Poll FSP reply up to 5 seconds.
        let mut reply = None;
        let dl_rep = now_us().saturating_add(5_000_000);
        while now_us() < dl_rep {
            match fsp::take_reply(bar0) {
                Ok(Some(r)) => {
                    reply = Some(r);
                    break;
                }
                Ok(None) => sleep_us(1_000),
                Err(e) => {
                    klog::record(b"GspRepErr", u64::from(e.0), 0, 0, 0);
                    return Err(e);
                }
            }
        }
        let Some(r) = reply else {
            klog::record(
                b"GspRepTo",
                u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2)),
                u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2 + 4)),
                u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2 + 8)),
                u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2 + 12)),
            );
            return Err(NvStatus::TIMEOUT);
        };
        klog::record(
            b"GspFspRep",
            u64::from(r.task_id),
            u64::from(r.command),
            u64::from(r.error),
            u64::from(bar0.read32(fsp::FSP_SCRATCH_GROUP_2)),
        );
        if r.error != 0 {
            return Err(NvStatus::INVALID_DATA);
        }

        // 11. Wait for GSP target mask release & FMC BCR boot completion.
        let dl_rel = now_us().saturating_add(5_000_000);
        while !fsp::gsp_released(bar0) {
            if now_us() >= dl_rel {
                self.log_hw_state(b"GspRelTo", bar0);
                return Err(NvStatus::TIMEOUT);
            }
            sleep_us(1_000);
        }
        let t_rel = now_us();
        let rel_mb0 = bar0.read32(NV_PGSP_FALCON_MAILBOX0);
        // Wait for GSP-FMC to finish (only apply stale-mailbox grace if MAILBOX0 was still
        // non-zero at release time).
        let stale_grace_dl = now_us().saturating_add(200_000);
        let dl_bcr = now_us().saturating_add(5_000_000);
        let mut bcr_done = false;
        while now_us() < dl_bcr {
            match poll_gh100_bcr_boot_done(bar0, fmc_args_addr) {
                Ok(true) => {
                    bcr_done = true;
                    break;
                }
                Ok(false) => sleep_us(1_000),
                Err(mb0) => {
                    if rel_mb0 != 0 && mb0 == rel_mb0 && now_us() < stale_grace_dl {
                        sleep_us(2_000);
                        continue;
                    }
                    klog::record(
                        b"GspBcrErr",
                        u64::from(mb0),
                        now_us().saturating_sub(t_rel),
                        u64::from(bar0.read32(NV_PGSP_FALCON_HWCFG2)),
                        u64::from(bar0.read32(NV_PGSP_RISCV_CPUCTL)),
                    );
                    self.log_hw_state(b"GspBcrSt", bar0);
                    return Err(NvStatus::INVALID_DATA);
                }
            }
        }
        if !bcr_done {
            self.log_hw_state(b"GspBcrTo", bar0);
            return Err(NvStatus::TIMEOUT);
        }
        bar0.write32(NV_PGSP_FALCON_OS, 0);
        let cpuctl = bar0.read32(NV_PGSP_RISCV_CPUCTL);
        klog::record(
            b"GspRiscv",
            u64::from(cpuctl),
            u64::from(bar0.read32(NV_PFB_PRI_MMU_WPR2_ADDR_LO)),
            u64::from(bar0.read32(NV_PFB_PRI_MMU_WPR2_ADDR_HI)),
            u64::from(bar0.read32(NV_PGSP_FALCON_HWCFG2)),
        );
        if (cpuctl & RISCV_CPUCTL_ACTIVE) == 0 {
            return Err(NvStatus::INVALID_DATA);
        }

        // 12. Publish pre-staged `cmdq_write_ptr` (`GMCAPI_CMD_GSP_INIT`) to BAR0
        // `NV_PGSP_QUEUE_HEAD_0` (`0x110c00`) and wait up to 10s for the GMCAPI response
        // (pumping any `EVENT_GSP_RUN_CPU_SEQUENCER (0x1002)` events along the way).
        bar0.write32(NV_PGSP_MSGQ_TAIL_0, self.msgq_read_ptr);
        bar0.write32(NV_PGSP_QUEUE_HEAD_0, self.cmdq_write_ptr);
        let dl_init = now_us().saturating_add(10_000_000);
        let mut init_done = false;
        let mut nocat_count: u64 = 0;
        let mut gmc_resp_len: usize = 0;
        while now_us() < dl_init {
            let left = dl_init.saturating_sub(now_us());
            match self.recv_msg_620(bar0, left.min(250_000))? {
                None => {}
                Some(Msg620::Rpc(rpc, plen)) => {
                    if rpc.function == event::GSP_POST_NOCAT_RECORD {
                        nocat_count = nocat_count.saturating_add(1);
                        continue;
                    }
                    if rpc.function == event::GSP_RUN_CPU_SEQUENCER {
                        let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                        let mut seq_host = LiveSequencerHost {
                            bar0,
                            saved: [0; REG_SAVE_AREA_LEN],
                        };
                        let seq_res = gsp_sequencer::execute_rpc_sequencer(
                            &mut seq_host,
                            &self.scratch[pstart..pstart + plen],
                        );
                        klog::record(
                            b"GspSeqDn",
                            seq_res.as_ref().copied().unwrap_or(0) as u64,
                            seq_res.err().map_or(0, |e| u64::from(e.0)),
                            0,
                            0,
                        );
                    } else if rpc.function == event::GSP_INIT_DONE {
                        if rpc.rpc_result != 0 {
                            self.log_hw_state(b"GspInitEr", bar0);
                            return Err(NvStatus(rpc.rpc_result));
                        }
                        self.release_ucodes_dma();
                        self.phase = BootPhase::InitDoneReceived;
                        init_done = true;
                        break;
                    }
                }
                Some(Msg620::GmcApi(hdr, plen)) => {
                    klog::record(
                        b"GspGmcRx",
                        u64::from(hdr.command),
                        u64::from(hdr.param),
                        plen as u64,
                        nocat_count,
                    );
                    if hdr.is_response() && hdr.command_id() == gmcapi_cmd::GSP_INIT {
                        if hdr.param != 0 {
                            self.log_hw_state(b"GspGmcEr", bar0);
                            return Err(NvStatus(hdr.param));
                        }
                        gmc_resp_len = plen;
                        let pstart = MSG_ELEM_HDR_620_NO_ENC + GMCAPI_HEADER_BYTES;
                        if pstart + plen <= self.scratch.len() {
                            if let Ok(info) = GspStaticConfigInfo::decode_r620_gsp_init_tlv(
                                &self.scratch[pstart..pstart + plen],
                            ) {
                                self.static_info = info;
                            }
                        }
                        klog::record_u64x2(
                            b"GspStat0",
                            self.static_info.fb_length,
                            self.static_info.bar1_pde_base,
                        );
                        klog::record_u64x2(
                            b"GspStat1",
                            self.static_info.bar2_pde_base,
                            (u64::from(self.static_info.internal_client) << 32)
                                | u64::from(self.static_info.internal_device),
                        );
                        self.release_ucodes_dma();
                        self.phase = BootPhase::Ready;
                        self.ready = true;
                        init_done = true;
                        break;
                    }
                }
            }
        }
        let _ = gmc_resp_len;
        if !init_done {
            self.log_hw_state(b"GspInitTo", bar0);
            return Err(NvStatus::TIMEOUT);
        }

        // Under R620 (`621.01` `0x1401b9dad..0x1401b9e14`), `GMCAPI_CMD_GSP_INIT` (`0x0001_0001`)
        // returns `GspStaticConfigInfo` directly as its TLV response and transitions GSP-RM to
        // ready without legacy R580 `GET_GSP_STATIC_INFO (0x41)` / `GSP_INIT_POST_OBJGPU (0x4a)`.
        self.phase = BootPhase::Ready;
        self.ready = true;
        self.internal_subdevice = self.static_info.internal_subdevice;
        klog::record(
            b"GspReady",
            self.static_info.fb_length,
            u64::from(self.static_info.internal_client),
            u64::from(self.static_info.internal_device),
            u64::from(self.internal_subdevice),
        );
        Ok(())
    }

    /// Helper that encodes `self.wire_buf[..len]` as one or more R620 `NVDM_TYPE_RM_RPC` (`0x25`)
    /// frames (using `CONTINUATION_RECORD` `0x47` when `len > 60 KiB`) and enqueues them onto `cmdq`.
    #[inline(never)]
    fn push_wire_rpc(
        &mut self,
        bar0: Option<&mut MappedBar0>,
        function: u32,
        len: usize,
    ) -> Result<u32, NvStatus> {
        const MAX_CHUNK: usize = 60 * 1024;
        let start_seq = self.rpc_seq;
        let first_take = len.min(MAX_CHUNK);
        let first_seq = self.rpc_seq;
        let first_hdr = RpcHeader::request(function, first_take as u32, first_seq, 0);
        let (total, pages) = pack_rpc_chunk_620(
            &mut self.scratch,
            NVDM_TYPE_RM_RPC,
            &first_hdr,
            &self.wire_buf[..first_take],
        )
        .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        let mut bar0_opt = bar0;
        self.enqueue_scratch_cmdq(bar0_opt.as_deref_mut(), total, pages)?;
        self.rpc_seq = self.rpc_seq.wrapping_add(1);

        let mut off = first_take;
        while off < len {
            let take = (len - off).min(MAX_CHUNK);
            let cseq = self.rpc_seq;
            let chdr = RpcHeader::request(func::CONTINUATION_RECORD, take as u32, cseq, 0);
            let (ctotal, cpages) = pack_rpc_chunk_620(
                &mut self.scratch,
                NVDM_TYPE_RM_RPC,
                &chdr,
                &self.wire_buf[off..off + take],
            )
            .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
            self.enqueue_scratch_cmdq(bar0_opt.as_deref_mut(), ctotal, cpages)?;
            self.rpc_seq = self.rpc_seq.wrapping_add(1);
            off += take;
        }
        Ok(start_seq)
    }

    /// Helper that encodes `self.wire_buf[..len]` as an R620 `NVDM_TYPE_GMCAPI` (`0x26`) command
    /// into `self.scratch` and enqueues it onto `cmdq`.
    #[inline(never)]
    fn push_wire_gmcapi(
        &mut self,
        bar0: Option<&mut MappedBar0>,
        command: u32,
        len: usize,
        max_response_size: u32,
    ) -> Result<u64, NvStatus> {
        let seq = u64::from(self.rpc_seq);
        self.rpc_seq = self.rpc_seq.wrapping_add(1);
        let hdr = GmcApiHeader::request(command, len as u32, seq, max_response_size);
        let (total, pages) = pack_gmcapi_620(&mut self.scratch, &hdr, &self.wire_buf[..len])
            .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        self.enqueue_scratch_cmdq(bar0, total, pages)?;
        Ok(seq)
    }

    /// Sends one synchronous R620 RM RPC (`NVDM_TYPE_RM_RPC`) over the live `cmdq`/`msgq` ring,
    /// pumping async events until the matching sequence reply arrives or `timeout_us` expires.
    #[inline(never)]
    pub fn send_live_rpc(
        &mut self,
        bar0: &mut MappedBar0,
        function: u32,
        payload: &mut [u8],
        timeout_us: u64,
    ) -> Result<NvStatus, NvStatus> {
        if !self.ready || self.shm_dma.is_none() {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let seq = self.push_rpc(Some(bar0), function, payload)?;
        let dl = now_us().saturating_add(timeout_us);
        while now_us() < dl {
            let left = dl.saturating_sub(now_us());
            match self.recv_msg_620(bar0, left.min(25_000))? {
                None => {}
                Some(Msg620::Rpc(rpc, plen)) if rpc.function == function && rpc.sequence == seq => {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    let n = plen.min(payload.len());
                    if pstart + n <= self.scratch.len() {
                        payload[..n].copy_from_slice(&self.scratch[pstart..pstart + n]);
                    }
                    return Ok(NvStatus(rpc.rpc_result));
                }
                Some(Msg620::Rpc(rpc, plen)) if rpc.function == event::GSP_RUN_CPU_SEQUENCER => {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    let mut seq_host = LiveSequencerHost {
                        bar0,
                        saved: [0; REG_SAVE_AREA_LEN],
                    };
                    let _ = gsp_sequencer::execute_rpc_sequencer(
                        &mut seq_host,
                        &self.scratch[pstart..pstart + plen],
                    );
                }
                _ => {}
            }
        }
        Err(NvStatus::TIMEOUT)
    }

    /// Forwards one flat RM control live to RTX 5090 GSP-RM targeting an arbitrary `(client, object)`.
    #[inline(never)]
    pub fn forward_rm_control_obj_live(
        &mut self,
        bar0: &mut MappedBar0,
        client: u32,
        object: u32,
        cmd: u32,
        params: &mut [u8],
    ) -> Result<NvStatus, NvStatus> {
        use nv_win_core::gpu::gsp_rpc::{RmControlHeader, RM_CONTROL_HEADER_BYTES};
        if !self.ready || client == 0 || object == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let total = RM_CONTROL_HEADER_BYTES
            .checked_add(params.len())
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        if total > self.wire_buf.len() {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        let req_hdr = RmControlHeader {
            client,
            object,
            cmd,
            status: 0,
            params_size: params.len() as u32,
        };
        let encoded_len = {
            let mut hdr_bytes = [0u8; RM_CONTROL_HEADER_BYTES];
            hdr_bytes[0x00..0x04].copy_from_slice(&req_hdr.client.to_le_bytes());
            hdr_bytes[0x04..0x08].copy_from_slice(&req_hdr.object.to_le_bytes());
            hdr_bytes[0x08..0x0c].copy_from_slice(&req_hdr.cmd.to_le_bytes());
            hdr_bytes[0x0c..0x10].copy_from_slice(&0u32.to_le_bytes());
            hdr_bytes[0x10..0x14].copy_from_slice(&req_hdr.params_size.to_le_bytes());
            self.wire_buf[..RM_CONTROL_HEADER_BYTES].copy_from_slice(&hdr_bytes);
            self.wire_buf[RM_CONTROL_HEADER_BYTES..total].copy_from_slice(params);
            total
        };
        let seq = self.push_wire_rpc(Some(bar0), func::GSP_RM_CONTROL, encoded_len)?;
        let dl = now_us().saturating_add(500_000);
        let mut got_primary = false;
        let mut expected_total = 0usize;
        let mut received = 0usize;
        while now_us() < dl {
            let left = dl.saturating_sub(now_us());
            match self.recv_msg_620(bar0, left.min(25_000))? {
                None => {}
                Some(Msg620::Rpc(rpc, plen))
                    if !got_primary
                        && rpc.function == func::GSP_RM_CONTROL
                        && rpc.sequence == seq =>
                {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    if rpc.rpc_result != 0 {
                        return Ok(NvStatus(rpc.rpc_result));
                    }
                    if plen < RM_CONTROL_HEADER_BYTES || pstart + plen > self.scratch.len() {
                        return Err(NvStatus::INVALID_DATA);
                    }
                    let rep_psize = u32::from_le_bytes(
                        self.scratch[pstart + 0x10..pstart + 0x14]
                            .try_into()
                            .unwrap(),
                    ) as usize;
                    expected_total = RM_CONTROL_HEADER_BYTES
                        .checked_add(rep_psize)
                        .ok_or(NvStatus::INVALID_DATA)?;
                    if expected_total > self.wire_buf.len() {
                        return Err(NvStatus::INVALID_DATA);
                    }
                    let take = plen.min(expected_total);
                    self.wire_buf[..take].copy_from_slice(&self.scratch[pstart..pstart + take]);
                    received = take;
                    got_primary = true;
                    if received >= expected_total {
                        let (rep_hdr, rep_params) =
                            RmControlHeader::decode(&self.wire_buf[..received])
                                .map_err(|_| NvStatus::INVALID_DATA)?;
                        let copy_len = rep_params.len().min(params.len());
                        params[..copy_len].copy_from_slice(&rep_params[..copy_len]);
                        return Ok(NvStatus(rep_hdr.status));
                    }
                }
                Some(Msg620::Rpc(rpc, plen))
                    if got_primary && rpc.function == func::CONTINUATION_RECORD =>
                {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    if pstart + plen > self.scratch.len() {
                        return Err(NvStatus::INVALID_DATA);
                    }
                    let rem = expected_total.saturating_sub(received);
                    let take = plen.min(rem);
                    self.wire_buf[received..received + take]
                        .copy_from_slice(&self.scratch[pstart..pstart + take]);
                    received += take;
                    if received >= expected_total {
                        let (rep_hdr, rep_params) =
                            RmControlHeader::decode(&self.wire_buf[..received])
                                .map_err(|_| NvStatus::INVALID_DATA)?;
                        let copy_len = rep_params.len().min(params.len());
                        params[..copy_len].copy_from_slice(&rep_params[..copy_len]);
                        return Ok(NvStatus(rep_hdr.status));
                    }
                }
                Some(Msg620::Rpc(rpc, plen)) if rpc.function == event::GSP_RUN_CPU_SEQUENCER => {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    let mut seq_host = LiveSequencerHost {
                        bar0,
                        saved: [0; REG_SAVE_AREA_LEN],
                    };
                    let _ = gsp_sequencer::execute_rpc_sequencer(
                        &mut seq_host,
                        &self.scratch[pstart..pstart + plen],
                    );
                }
                _ => {}
            }
        }
        Err(NvStatus::TIMEOUT)
    }

    /// Forwards one flat `NV0080` or `NV2080` RM control live to RTX 5090 GSP-RM using the
    /// internal GSP shadow handles `(internal_client, internal_device / internal_subdevice)`.
    #[inline(never)]
    pub fn forward_rm_control_live(
        &mut self,
        bar0: &mut MappedBar0,
        cmd: u32,
        params: &mut [u8],
    ) -> Result<NvStatus, NvStatus> {
        let target_obj = match cmd >> 16 {
            0x0080 => self.static_info.internal_device,
            0x2080 => self.internal_subdevice,
            _ => return Err(NvStatus::NOT_SUPPORTED),
        };
        self.forward_rm_control_obj_live(
            bar0,
            self.static_info.internal_client,
            target_obj,
            cmd,
            params,
        )
    }

    /// Allocates an RM object live on RTX 5090 GSP-RM (`func::GSP_RM_ALLOC = 0x67`, `RmAllocHeader`).
    #[inline(never)]
    pub fn forward_rm_alloc_live(
        &mut self,
        bar0: &mut MappedBar0,
        client: u32,
        parent: u32,
        object: u32,
        class: u32,
        params: &mut [u8],
    ) -> Result<NvStatus, NvStatus> {
        use nv_win_core::gpu::gsp_rpc::{RmAllocHeader, RM_ALLOC_HEADER_BYTES};
        if !self.ready || client == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let total = RM_ALLOC_HEADER_BYTES
            .checked_add(params.len())
            .ok_or(NvStatus::INVALID_ARGUMENT)?;
        if total > self.wire_buf.len() {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        let req_hdr = RmAllocHeader {
            client,
            parent,
            object,
            class,
            status: 0,
            params_size: params.len() as u32,
        };
        let encoded_len = req_hdr
            .encode(params, &mut self.wire_buf)
            .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        let seq = self.push_wire_rpc(Some(bar0), func::GSP_RM_ALLOC, encoded_len)?;
        let dl = now_us().saturating_add(500_000);
        while now_us() < dl {
            let left = dl.saturating_sub(now_us());
            match self.recv_msg_620(bar0, left.min(25_000))? {
                None => {}
                Some(Msg620::Rpc(rpc, plen))
                    if rpc.function == func::GSP_RM_ALLOC && rpc.sequence == seq =>
                {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    if rpc.rpc_result != 0 {
                        return Ok(NvStatus(rpc.rpc_result));
                    }
                    if plen < RM_ALLOC_HEADER_BYTES || pstart + plen > self.scratch.len() {
                        return Err(NvStatus::INVALID_DATA);
                    }
                    let (rep_hdr, rep_params) =
                        RmAllocHeader::decode(&self.scratch[pstart..pstart + plen])
                            .map_err(|_| NvStatus::INVALID_DATA)?;
                    let copy_len = rep_params.len().min(params.len());
                    params[..copy_len].copy_from_slice(&rep_params[..copy_len]);
                    return Ok(NvStatus(rep_hdr.status));
                }
                Some(Msg620::Rpc(rpc, plen)) if rpc.function == event::GSP_RUN_CPU_SEQUENCER => {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    let mut seq_host = LiveSequencerHost {
                        bar0,
                        saved: [0; REG_SAVE_AREA_LEN],
                    };
                    let _ = gsp_sequencer::execute_rpc_sequencer(
                        &mut seq_host,
                        &self.scratch[pstart..pstart + plen],
                    );
                }
                _ => {}
            }
        }
        Err(NvStatus::TIMEOUT)
    }

    /// Frees an RM object live on RTX 5090 GSP-RM (`func::FREE = 0x0a`, `FreePayload`).
    #[inline(never)]
    pub fn forward_rm_free_live(
        &mut self,
        bar0: &mut MappedBar0,
        client: u32,
        parent: u32,
        object: u32,
    ) -> Result<NvStatus, NvStatus> {
        use nv_win_core::gpu::gsp_rpc::{FreePayload, FREE_PAYLOAD_BYTES};
        if !self.ready || client == 0 || object == 0 {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let req = FreePayload {
            client,
            parent,
            object,
            status: 0,
        };
        let encoded_len = req
            .encode(&mut self.wire_buf[..FREE_PAYLOAD_BYTES])
            .map_err(|_| NvStatus::INVALID_ARGUMENT)?;
        let seq = self.push_wire_rpc(Some(bar0), func::FREE, encoded_len)?;
        let dl = now_us().saturating_add(500_000);
        while now_us() < dl {
            let left = dl.saturating_sub(now_us());
            match self.recv_msg_620(bar0, left.min(25_000))? {
                None => {}
                Some(Msg620::Rpc(rpc, plen))
                    if rpc.function == func::FREE && rpc.sequence == seq =>
                {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    if rpc.rpc_result != 0 {
                        return Ok(NvStatus(rpc.rpc_result));
                    }
                    if plen >= FREE_PAYLOAD_BYTES
                        && pstart + FREE_PAYLOAD_BYTES <= self.scratch.len()
                    {
                        let st = u32::from_le_bytes(
                            self.scratch[pstart + 0x0c..pstart + 0x10]
                                .try_into()
                                .unwrap(),
                        );
                        return Ok(NvStatus(st));
                    }
                    return Ok(NvStatus::OK);
                }
                Some(Msg620::Rpc(rpc, plen)) if rpc.function == event::GSP_RUN_CPU_SEQUENCER => {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    let mut seq_host = LiveSequencerHost {
                        bar0,
                        saved: [0; REG_SAVE_AREA_LEN],
                    };
                    let _ = gsp_sequencer::execute_rpc_sequencer(
                        &mut seq_host,
                        &self.scratch[pstart..pstart + plen],
                    );
                }
                _ => {}
            }
        }
        Err(NvStatus::TIMEOUT)
    }

    /// Queries live GPU temperature in deci-Celsius (`1 = 0.1 C`, matching `DXGK_ADAPTER_PERFDATA`)
    /// from the live RTX 5090 GSP-RM via `NV2080_CTRL_CMD_THERM_POLICY_GET_STATUS` (`0x2080_852b`,
    /// `0xcfc` B). Uses caller-provided NonPagedPool `params_buf` to keep stack usage minimal.
    #[inline(never)]
    pub unsafe fn query_live_temp_deci_c(
        &mut self,
        bar0: &mut MappedBar0,
        params_buf: &mut [u8],
    ) -> Option<u32> {
        const THERM_POLICY_STATUS_CMD: u32 = 0x2080_852b;
        const THERM_POLICY_STATUS_LEN: usize = 0xcfc;
        const TJMAX_24_8: i32 = 90 * 256; // 90.0 C GB202 TjMax (T.Limit reference)

        if !self.ready || params_buf.len() < THERM_POLICY_STATUS_LEN {
            return None;
        }
        let buf = &mut params_buf[..THERM_POLICY_STATUS_LEN];
        zero_bytes(buf);
        buf[0..4].copy_from_slice(&0x3u32.to_le_bytes());
        match self.forward_rm_control_live(bar0, THERM_POLICY_STATUS_CMD, buf) {
            Ok(NvStatus::OK) => {
                let t_limit_24_8 = i32::from_le_bytes(buf[0x2e0..0x2e4].try_into().unwrap());
                if t_limit_24_8 <= 0 || t_limit_24_8 > 100 * 256 {
                    return None;
                }
                let temp_24_8 = TJMAX_24_8.saturating_sub(t_limit_24_8);
                let deci_c = ((i64::from(temp_24_8) * 10 + 128) / 256).clamp(0, 1250) as u32;
                Some(deci_c)
            }
            _ => None,
        }
    }

    /// Drains any pending asynchronous GSP-RM events from `msgq` and logs them to `klog`
    /// (exposes `MMU_FAULT_QUEUED 0x1005`, `RC_TRIGGERED 0x1004`, `OS_ERROR_LOG 0x1006`).
    #[inline(never)]
    pub fn drain_events_to_klog(&mut self, bar0: &mut MappedBar0) {
        if !self.ready {
            return;
        }
        let mut n = 0u32;
        while n < 128 && self.msgq_used(bar0) > 0 {
            match self.recv_msg_620(bar0, 1_000) {
                Ok(Some(Msg620::Rpc(rpc, plen))) => {
                    let pstart = MSG_ELEM_HDR_620_NO_ENC + RPC_HEADER_BYTES;
                    let rd = |off: usize| -> u32 {
                        if plen >= off + 4 && pstart + off + 4 <= self.scratch.len() {
                            u32::from_le_bytes(
                                self.scratch[pstart + off..pstart + off + 4]
                                    .try_into()
                                    .unwrap(),
                            )
                        } else {
                            0
                        }
                    };
                    if rpc.function != event::GSP_POST_NOCAT_RECORD {
                        klog::record(
                            b"GspEvt",
                            u64::from(rpc.function),
                            u64::from(rd(0)),
                            u64::from(rd(4)),
                            u64::from(rd(8)),
                        );
                    }
                    if rpc.function == event::OS_ERROR_LOG
                        && plen > 0x10
                        && pstart + plen <= self.scratch.len()
                    {
                        klog::record_str(b"GspErr", &self.scratch[pstart + 0x10..pstart + plen]);
                    }
                    if rpc.function == event::RC_TRIGGERED
                        || rpc.function == event::MMU_FAULT_QUEUED
                    {
                        klog::record(
                            b"GspEvt2",
                            u64::from(rd(12)),
                            u64::from(rd(16)),
                            u64::from(rd(20)),
                            u64::from(rd(24)),
                        );
                        klog::record(
                            b"GspFlt",
                            u64::from(rd(28)),
                            u64::from(rd(32)),
                            u64::from(rd(36)),
                            u64::from(rd(48)),
                        );
                        klog::record(
                            b"GspFlt2",
                            u64::from(rd(52)),
                            u64::from(rd(56)),
                            u64::from(rd(40)),
                            u64::from(rd(44)),
                        );
                    }
                }
                Ok(Some(Msg620::GmcApi(hdr, plen))) => {
                    klog::record(
                        b"GspGmc",
                        u64::from(hdr.command),
                        plen as u64,
                        u64::from(hdr.param),
                        0,
                    );
                }
                _ => break,
            }
            n += 1;
        }
    }

    /// Dispatches a WDDM escape through `RmServer`, forwarding flat `NV0080`/`NV2080`
    /// `RM_CONTROL_INLINE` (`0x0500_002b`) controls directly over the live `GB202` GSP-RM ring
    /// using GSP's pre-allocated shadow handles and multi-record `CONTINUATION_RECORD` framing.
    #[inline(never)]
    pub unsafe fn dispatch_escape(
        &mut self,
        bar0: &mut MappedBar0,
        rm_server: &mut RmServer,
        identity: Option<ProbedIdentity>,
        buf: &mut [u8],
    ) -> Result<usize, NvStatus> {
        use nv_win_abi::wddm::{
            esc_id, NvlEscapeHeader, RmControlInlineHeader, NVL_ESC_HEADER_BYTES,
            NVL_ESC_STATUS_SUCCESS,
        };
        use nv_win_abi::Wire;
        use nv_win_core::gpu::gsp_pointer_controls;
        use nv_win_core::gpu::gsp_rpc::GspAbiVersion;

        if self.ready && buf.len() >= NVL_ESC_HEADER_BYTES {
            if let Ok(hdr) = NvlEscapeHeader::decode(&buf[..NVL_ESC_HEADER_BYTES]) {
                let total_size = hdr.size as usize;
                if hdr.is_valid_signature()
                    && hdr.escape_id == esc_id::RM_CONTROL_INLINE
                    && total_size >= NVL_ESC_HEADER_BYTES + RmControlInlineHeader::SIZE
                    && total_size <= buf.len()
                {
                    let payload = &mut buf[NVL_ESC_HEADER_BYTES..total_size];
                    if let Ok(mut ch) =
                        RmControlInlineHeader::decode(&payload[..RmControlInlineHeader::SIZE])
                    {
                        let abi = identity.map_or(GspAbiVersion::R620, |id| id.gsp_abi);
                        let is_cpu_local = matches!(
                            ch.cmd,
                            0x0080_0289 // unlock caps
                                | 0x2080_0142 // CPU-side timer/OS info
                                | 0x2080_0406 // TIMER_GET_GPU_CPU_TIME_CORRELATION_INFO
                        );
                        let need = RmControlInlineHeader::SIZE
                            .checked_add(ch.params_size as usize)
                            .unwrap_or(usize::MAX);
                        if !is_cpu_local
                            && need <= payload.len()
                            && gsp_pointer_controls::forwards_flat(abi, ch.cmd)
                        {
                            let params = &mut payload[RmControlInlineHeader::SIZE..need];
                            match self.forward_rm_control_live(bar0, ch.cmd, params) {
                                Ok(st) => {
                                    // GSP-RM does not own the host OS GART/aperture size; patch
                                    // `NV2080_CTRL_BUS_INFO_INDEX_GPU_GART_SIZE` (0x0d) when 0.
                                    if ch.cmd == 0x2080_1823
                                        && st == NvStatus::OK
                                        && params.len() >= 12
                                    {
                                        let cnt =
                                            u32::from_le_bytes(params[0..4].try_into().unwrap())
                                                as usize;
                                        let max_items = (params.len() - 4) / 8;
                                        for i in 0..cnt.min(max_items) {
                                            let base = 4 + i * 8;
                                            let idx = u32::from_le_bytes(
                                                params[base..base + 4].try_into().unwrap(),
                                            );
                                            let val = u32::from_le_bytes(
                                                params[base + 4..base + 8].try_into().unwrap(),
                                            );
                                            if idx == 0x0d && val == 0 {
                                                params[base + 4..base + 8]
                                                    .copy_from_slice(&0x0001_0000u32.to_le_bytes());
                                            } else if idx == 0x0f && val == 0 {
                                                let pci_bus = (rm_server.gpu_id() >> 8) & 0xff;
                                                params[base + 4..base + 8]
                                                    .copy_from_slice(&pci_bus.to_le_bytes());
                                            }
                                        }
                                    }
                                    ch.status = st.0;
                                    let _ = ch.encode(&mut payload[..RmControlInlineHeader::SIZE]);
                                    buf[0x2c..0x30]
                                        .copy_from_slice(&NVL_ESC_STATUS_SUCCESS.to_le_bytes());
                                    return Ok(total_size);
                                }
                                Err(NvStatus::NOT_SUPPORTED) => {}
                                Err(e) => {
                                    ch.status = e.0;
                                    let _ = ch.encode(&mut payload[..RmControlInlineHeader::SIZE]);
                                    buf[0x2c..0x30]
                                        .copy_from_slice(&NVL_ESC_STATUS_SUCCESS.to_le_bytes());
                                    return Ok(total_size);
                                }
                            }
                        }
                    }
                }
            }
        }
        dispatch_escape_with_gsp(rm_server, identity, None, buf)
    }
}
