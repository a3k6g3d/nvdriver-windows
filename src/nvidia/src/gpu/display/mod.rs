//! Pure `#![no_std]`, `#![forbid(unsafe_code)]` WDDM VidPn Display Engine:
//! DCB output enumeration, EDID read, multi-monitor mode commit, primary surface & MPO3 flip,
//! scanline tracking, VSync/CRTC interrupts, DP-AUX, VRR/G-SYNC, and HDCP.

pub mod dcb;
pub mod dp_aux;
pub mod edid_rm;
pub mod hdcp;
pub mod vrr_gsync;

use crate::gpu::MmioAccess;
use dcb::{
    build_default_4k_edid, parse_edid_detailed_timings, DcbDeviceType, DcbOutputEntry, EdidTiming,
    MAX_DCB_OUTPUTS,
};
use hdcp::HdcpController;
use nv_win_abi::NvStatus;
use vrr_gsync::VrrHeadState;

/// Maximum simultaneous WDDM VidPn heads/sources (`NVDisplay` 4 heads).
pub const MAX_DISPLAY_HEADS: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DisplayMode {
    pub width: u32,
    pub height: u32,
    pub refresh_hz: u32,
    pub bits_per_pixel: u32,
}

impl DisplayMode {
    pub const UHD_4K_60: Self = Self {
        width: 3840,
        height: 2160,
        refresh_hz: 60,
        bits_per_pixel: 32,
    };

    pub const ZERO: Self = Self {
        width: 0,
        height: 0,
        refresh_hz: 0,
        bits_per_pixel: 0,
    };

    /// Builds a mode from a decoded EDID detailed timing (pixel clock in 10 kHz units).
    pub const fn from_timing(t: EdidTiming) -> Self {
        Self {
            width: t.h_active as u32,
            height: t.v_active as u32,
            refresh_hz: t.refresh_hz(),
            bits_per_pixel: 32,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VidPnHeadState {
    pub connected: bool,
    pub active: bool,
    pub visible: bool,
    pub target_uid: u32,
    pub mode: DisplayMode,
    pub primary_segment: u32,
    pub primary_address: u64,
    pub mpo_planes: u32,
    pub flip_count: u64,
    pub scanline: u32,
    interrupt_reasons: u32,
    pub vrr: VrrHeadState,
}

impl VidPnHeadState {
    pub const fn vsync_enabled(&self) -> bool {
        self.interrupt_reasons & 1 != 0
    }

    pub const fn new(uid: u32) -> Self {
        Self {
            connected: false,
            active: false,
            visible: false,
            target_uid: uid,
            mode: DisplayMode::UHD_4K_60,
            primary_segment: 0,
            primary_address: 0,
            mpo_planes: 0,
            flip_count: 0,
            scanline: 0,
            interrupt_reasons: 0,
            vrr: VrrHeadState::new(),
        }
    }
}

/// Core per-adapter WDDM VidPn display controller (zero heap, zero unsafe).
pub struct DisplayEngine {
    pub heads: [VidPnHeadState; MAX_DISPLAY_HEADS],
    // Track requests separately from the destination head masks. A VidPn
    // source may fan out to more than one head.
    source_heads: [u8; MAX_DISPLAY_HEADS],
    vsync_requests: u8,
    pub dcb_outputs: [DcbOutputEntry; MAX_DCB_OUTPUTS],
    pub dcb_count: usize,
    pub edid_block0: [u8; 128],
    pub hdcp: HdcpController,
    pub vidpn_commits: u64,
}

impl DisplayEngine {
    pub const fn new() -> Self {
        Self {
            source_heads: [0; MAX_DISPLAY_HEADS],
            vsync_requests: 0,
            heads: [
                VidPnHeadState::new(0x100),
                VidPnHeadState::new(0x101),
                VidPnHeadState::new(0x102),
                VidPnHeadState::new(0x103),
            ],
            dcb_outputs: [DcbOutputEntry::empty(); MAX_DCB_OUTPUTS],
            dcb_count: 0,
            edid_block0: [0u8; 128],
            hdcp: HdcpController::new(),
            vidpn_commits: 0,
        }
    }

    /// Initializes a zero-filled `DisplayEngine` in-place (zero stack allocation).
    pub fn init_zeroed(&mut self) {
        for (i, h) in self.heads.iter_mut().enumerate() {
            *h = VidPnHeadState::new(0x100 + i as u32);
        }
        self.heads[0].connected = true;
        self.source_heads = [0; MAX_DISPLAY_HEADS];
        self.source_heads[0] = 1;
        self.vsync_requests = 0;
        build_default_4k_edid(&mut self.edid_block0);
        self.hdcp = HdcpController::new();
        self.dcb_count = 1;
        self.dcb_outputs[0] = DcbOutputEntry {
            valid: true,
            device_type: DcbDeviceType::Dp,
            head_mask: 0x0f,
            or_mask: 0x01,
            connector_index: 0,
            i2c_port: 0,
        };
    }

    pub const fn is_mode_supported(mode: DisplayMode) -> bool {
        mode.width >= 640
            && mode.width <= 7680
            && mode.height >= 480
            && mode.height <= 4320
            && mode.refresh_hz >= 24
            && mode.refresh_hz <= 540
    }

    /// Decodes the stored EDID block-0 detailed timing descriptors into supported
    /// `DisplayMode`s, writing at most four into `out` and returning their count.
    /// Modes outside [`DisplayEngine::is_mode_supported`] are skipped.
    #[inline(never)]
    pub fn modes_from_edid(&self, out: &mut [DisplayMode; 4]) -> usize {
        let mut timings = [EdidTiming::ZERO; 4];
        let parsed = parse_edid_detailed_timings(&self.edid_block0, &mut timings);
        let mut n = 0usize;
        for t in timings.iter().take(parsed) {
            let mode = DisplayMode::from_timing(*t);
            if mode.width != 0 && mode.height != 0 && Self::is_mode_supported(mode) && n < out.len()
            {
                out[n] = mode;
                n += 1;
            }
        }
        n
    }

    /// The highest-resolution, highest-refresh mode advertised by the EDID,
    /// falling back to [`DisplayMode::UHD_4K_60`] when nothing valid decodes.
    #[inline(never)]
    pub fn preferred_mode(&self) -> DisplayMode {
        let mut modes = [DisplayMode::ZERO; 4];
        let n = self.modes_from_edid(&mut modes);
        let mut best = 0usize;
        for i in 1..n {
            let cur = &modes[i];
            let win = &modes[best];
            let cur_score = cur.width as u64 * cur.height as u64 * cur.refresh_hz as u64;
            let win_score = win.width as u64 * win.height as u64 * win.refresh_hz as u64;
            if cur_score > win_score {
                best = i;
            }
        }
        if n > 0 {
            modes[best]
        } else {
            DisplayMode::UHD_4K_60
        }
    }

    #[inline(never)]
    pub fn read_edid(&self, offset: usize, out: &mut [u8]) -> Result<usize, NvStatus> {
        if offset >= self.edid_block0.len() {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        let n = out.len().min(self.edid_block0.len() - offset);
        out[..n].copy_from_slice(&self.edid_block0[offset..offset + n]);
        Ok(n)
    }

    /// Replace block 0 with a monitor EDID read live over RM
    /// (`NV0073_CTRL_CMD_SPECIFIC_GET_EDID_V2`). The block must pass
    /// [`dcb::validate_edid_block`]; on success the first head is marked
    /// connected so the VidPn DDIs can offer its modes.
    #[inline(never)]
    pub fn set_edid_block0(&mut self, block: [u8; 128]) -> Result<(), NvStatus> {
        if !dcb::validate_edid_block(&block) {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        self.edid_block0 = block;
        self.heads[0].connected = true;
        Ok(())
    }

    #[inline(never)]
    pub fn commit_mode(&mut self, source_id: u32, mode: DisplayMode) -> NvStatus {
        let idx = source_id as usize;
        if idx >= MAX_DISPLAY_HEADS || !Self::is_mode_supported(mode) {
            return NvStatus::INVALID_ARGUMENT;
        }
        let h = &mut self.heads[idx];
        h.connected = true;
        h.active = true;
        h.visible = true;
        h.mode = mode;
        // The current mode commit binds each source to its matching head.
        self.source_heads[idx] = 1 << idx;
        self.vidpn_commits = self.vidpn_commits.saturating_add(1);
        NvStatus::OK
    }

    #[inline(never)]
    pub fn flip_primary(
        &mut self,
        source_id: u32,
        segment: u32,
        address: u64,
        planes: u32,
        mmio: Option<&mut impl MmioAccess>,
    ) -> NvStatus {
        let idx = source_id as usize;
        if idx >= MAX_DISPLAY_HEADS {
            return NvStatus::INVALID_ARGUMENT;
        }
        let h = &mut self.heads[idx];
        h.primary_segment = segment;
        h.primary_address = address;
        h.mpo_planes = planes.max(1);
        h.flip_count = h.flip_count.saturating_add(1);
        if h.vrr.enabled {
            if let Some(io) = mmio {
                let _ = h.vrr.release_frame(io, source_id as u8);
            }
        }
        NvStatus::OK
    }

    #[inline(never)]
    pub fn set_visibility(&mut self, source_id: u32, visible: bool) -> NvStatus {
        let idx = source_id as usize;
        if idx >= MAX_DISPLAY_HEADS {
            return NvStatus::INVALID_ARGUMENT;
        }
        self.heads[idx].visible = visible;
        NvStatus::OK
    }

    pub const ALL_SOURCES: u32 = 0xffff_fffd;

    /// Normal CRTC control path (621.01 14170e160). The all-source
    /// operation updates logical requests and head reasons independently.
    /// This records software state. Hardware registration is separate.
    #[inline(never)]
    pub fn control_vsync(&mut self, source_id: u32, enable: bool) -> NvStatus {
        let (sources, targets) = if source_id == Self::ALL_SOURCES {
            let mut sources = 0;
            let mut targets = 0;
            for (i, head) in self.heads.iter().enumerate() {
                if self.source_heads[i] != 0 {
                    sources |= 1 << i;
                }
                if head.connected {
                    targets |= 1 << i;
                }
            }
            (sources, targets)
        } else {
            let Some(&targets) = self.source_heads.get(source_id as usize) else {
                return NvStatus::INVALID_ARGUMENT;
            };
            if targets == 0 {
                return NvStatus::INVALID_ARGUMENT;
            }
            (1 << source_id, targets)
        };
        if enable {
            self.vsync_requests |= sources;
        } else {
            self.vsync_requests &= !sources;
        }
        for (i, head) in self.heads.iter_mut().enumerate() {
            if targets & (1 << i) != 0 {
                if enable {
                    head.interrupt_reasons |= 1;
                } else {
                    head.interrupt_reasons &= !1;
                }
            }
        }
        NvStatus::OK
    }

    pub fn any_vsync_enabled(&self) -> bool {
        self.heads.iter().any(VidPnHeadState::vsync_enabled)
    }

    /// Advances and returns `(scanline, in_vblank)` for `DxgkDdiGetScanLine`.
    #[inline(never)]
    pub fn get_scanline(&mut self, target_id: u32) -> Result<(u32, bool), NvStatus> {
        let idx = (target_id & 0x3) as usize;
        let h = &mut self.heads[idx];
        let vtotal = h.mode.height.max(1080) + 45;
        h.scanline = (h.scanline + 64) % vtotal;
        let in_vblank = h.scanline >= h.mode.height;
        Ok((h.scanline, in_vblank))
    }
}

impl Default for DisplayEngine {
    fn default() -> Self {
        Self::new()
    }
}

/// Wave 27 (Linux nvdriver PR #772): returns `true` for headless / display-fused-off SKUs
/// (e.g. CMP 40HX `0x1f0b`, CMP 70HX `0x248a`) that must skip GSP-RM display instance setup.
pub const fn is_display_fused_off(pci_device_id: u16) -> bool {
    matches!(pci_device_id, 0x1f0b | 0x248a)
}

/// Wave 27 (Linux nvdriver PR #820): patches a 128-byte virtual EDID base block so the
/// monitor range descriptor advertises range limits only (`[0x52] = 0x01`, no default GTF)
/// and updates the EDID checksum at `[0x7f]`.
pub fn normalize_virtual_edid_range_limits(edid: &mut [u8; 128]) {
    edid[0x52] = 0x01;
    let sum: u8 = edid[..127].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    edid[0x7f] = 0u8.wrapping_sub(sum);
}

#[cfg(test)]
mod tests {
    use super::*;
    use dcb::{parse_dcb4x, validate_edid_block, DCB_SIGNATURE};
    use dp_aux::{
        dp_aux_read, is_link_trained, DpcdCaps, DP_AUX_CTRL, DP_AUX_DATA_IN_0, DP_AUX_STAT,
        DP_AUX_STAT_REPLY_ACK, NV_PMGR_DP_AUX_BASE,
    };
    use vrr_gsync::{NV_PDISP_RG_VRR_RELEASE_BASE, VRR_RELEASE_TRIGGER_BIT};

    struct MockDispMmio {
        last_vrr_reg: u32,
        last_vrr_val: u32,
    }
    impl MmioAccess for MockDispMmio {
        fn read32(&self, offset: u32) -> u32 {
            if offset == NV_PMGR_DP_AUX_BASE + DP_AUX_CTRL {
                0
            } else if offset == NV_PMGR_DP_AUX_BASE + DP_AUX_STAT {
                DP_AUX_STAT_REPLY_ACK
            } else if offset == NV_PMGR_DP_AUX_BASE + DP_AUX_DATA_IN_0 {
                u32::from_le_bytes([0x14, 0x1e, 0x84, 0x01]) // DPCD 1.4, HBR3, 4 lanes
            } else {
                0
            }
        }
        fn write32(&mut self, offset: u32, value: u32) {
            if offset >= NV_PDISP_RG_VRR_RELEASE_BASE {
                self.last_vrr_reg = offset;
                self.last_vrr_val = value;
            }
        }
    }

    #[test]
    fn vsync_preserves_other_head_reasons_and_fans_out() {
        let mut disp = DisplayEngine::new();
        disp.init_zeroed();
        disp.heads[2].connected = true;
        disp.heads[2].interrupt_reasons = 4;
        disp.source_heads[0] = 0b0101;
        assert_eq!(disp.control_vsync(0, true), NvStatus::OK);
        assert_eq!(disp.vsync_requests, 1);
        assert!(disp.heads[0].vsync_enabled());
        assert_eq!(disp.heads[2].interrupt_reasons, 5);
        // A head index is not automatically a valid source.
        assert_eq!(disp.control_vsync(2, false), NvStatus::INVALID_ARGUMENT);
        assert_eq!(disp.heads[2].interrupt_reasons, 5);
        assert_eq!(
            disp.control_vsync(DisplayEngine::ALL_SOURCES, false),
            NvStatus::OK
        );
        assert_eq!(disp.heads[2].interrupt_reasons, 4);
        assert_eq!(disp.vsync_requests, 0);
        assert!(!disp.any_vsync_enabled());
    }

    #[test]
    fn wave11_multi_monitor_4k_vrr_modeset_flip_edid_dcb_and_dp_aux() {
        let mut mmio = MockDispMmio {
            last_vrr_reg: 0,
            last_vrr_val: 0,
        };
        let mut disp = DisplayEngine::new();
        disp.init_zeroed();

        // 1. EDID 1.4 checksum valid & readable
        let mut edid = [0u8; 128];
        assert_eq!(disp.read_edid(0, &mut edid), Ok(128));
        assert!(validate_edid_block(&edid));

        // 2. DP-AUX DPCD 1.4 HBR3 x4 read + CR/EQ training check
        let mut dpcd = [0u8; 4];
        assert_eq!(dp_aux_read(&mut mmio, 0, 0x0000, &mut dpcd), Ok(4));
        let caps = DpcdCaps::parse(&dpcd);
        assert_eq!(caps.dpcd_rev, 0x14);
        assert_eq!(caps.max_lane_count, 4);
        assert!(caps.enhanced_framing);
        assert!(is_link_trained(4, 0x77, 0x77, 0x01));

        // 3. Synthetic VBIOS DCB 4.x parse (DP + TMDS)
        let mut vbios = [0u8; 64];
        vbios[0] = 0x41; // DCB 4.1
        vbios[1] = 24; // header len
        vbios[2] = 2; // 2 entries
        vbios[3] = 8; // entry size
        vbios[6..10].copy_from_slice(&DCB_SIGNATURE.to_le_bytes());
        vbios[24..28].copy_from_slice(&(0x0100_0f06u32).to_le_bytes()); // DP
        vbios[32..36].copy_from_slice(&(0x0200_1f12u32).to_le_bytes()); // TMDS
        let mut outputs = [DcbOutputEntry::empty(); MAX_DCB_OUTPUTS];
        assert_eq!(parse_dcb4x(&vbios, 0, &mut outputs), Ok(2));
        assert_eq!(outputs[0].device_type, DcbDeviceType::Dp);
        assert_eq!(outputs[1].device_type, DcbDeviceType::Tmds);

        // 4. Multi-monitor 4K 240Hz VRR + 4K 60Hz commit + MPO3 flip + VRR trigger + scanline
        let mode_vrr = DisplayMode {
            width: 3840,
            height: 2160,
            refresh_hz: 240,
            bits_per_pixel: 32,
        };
        assert_eq!(disp.commit_mode(0, mode_vrr), NvStatus::OK);
        assert_eq!(disp.commit_mode(1, DisplayMode::UHD_4K_60), NvStatus::OK);
        assert_eq!(disp.heads[0].vrr.configure(48, 240, None), NvStatus::OK);
        assert_eq!(
            disp.flip_primary(0, 2, 0x0010_0000, 3, Some(&mut mmio)),
            NvStatus::OK
        );
        assert_eq!(mmio.last_vrr_reg, NV_PDISP_RG_VRR_RELEASE_BASE);
        assert_eq!(mmio.last_vrr_val, VRR_RELEASE_TRIGGER_BIT);
        assert_eq!(disp.heads[0].flip_count, 1);
        assert_eq!(disp.heads[0].mpo_planes, 3);
        assert_eq!(disp.control_vsync(0, true), NvStatus::OK);
        assert!(disp.heads[0].vsync_enabled());
        let (sl, _) = disp.get_scanline(0).unwrap();
        assert_eq!(sl, 64);

        // 5. HDCP 2.2 head authentication
        assert_eq!(disp.hdcp.load_decrypted_keys(true), NvStatus::OK);
        assert_eq!(
            disp.hdcp
                .authenticate_head(0, hdcp::HdcpVersion::Hdcp22, [0; 5]),
            NvStatus::OK
        );
    }

    #[test]
    fn wave27_pr772_and_pr820_display_helpers() {
        assert!(is_display_fused_off(0x1f0b)); // CMP 40HX
        assert!(is_display_fused_off(0x248a)); // CMP 70HX
        assert!(!is_display_fused_off(0x2b85)); // RTX 5090
        let mut edid = [0u8; 128];
        edid[0] = 0x00;
        edid[1] = 0xff;
        edid[0x52] = 0x00;
        normalize_virtual_edid_range_limits(&mut edid);
        assert_eq!(edid[0x52], 0x01);
        let sum: u8 = edid.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        assert_eq!(sum, 0);
    }

    #[test]
    fn wave28_pr828_edid12_standard_timing_aspect_ratio() {
        // 0x81 = (129 + 31) * 8 = 1280px wide, aspect=0, refresh=0 -> 60 Hz
        assert_eq!(
            dcb::decode_edid_standard_timing(0x81, 0x00, 1, 2),
            Some((1280, 1280, 60))
        );
        assert_eq!(
            dcb::decode_edid_standard_timing(0x81, 0x00, 1, 3),
            Some((1280, 800, 60))
        );
        assert_eq!(
            dcb::decode_edid_standard_timing(0x81, 0x40, 1, 3),
            Some((1280, 960, 60))
        );
        assert_eq!(
            dcb::decode_edid_standard_timing(0x81, 0x80, 1, 3),
            Some((1280, 1024, 60))
        );
        assert_eq!(
            dcb::decode_edid_standard_timing(0x81, 0xc0, 1, 4),
            Some((1280, 720, 60))
        );
        assert_eq!(dcb::decode_edid_standard_timing(0x01, 0x01, 1, 3), None);
    }
}
