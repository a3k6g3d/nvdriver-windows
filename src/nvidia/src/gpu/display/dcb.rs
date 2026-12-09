//! VBIOS DCB 4.x display output parser and EDID 1.4 validator/builder.
//!
//! Ported from `nvdriver/src/nvidia/src/gpu/{rom_dcb.rs,display_outputs.rs}` (`#![no_std]`, `#![forbid(unsafe_code)]`).

use nv_win_abi::NvStatus;

pub const DCB_SIGNATURE: u32 = 0x4edc_bdcb;
pub const MAX_DCB_OUTPUTS: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum DcbDeviceType {
    Crt = 0,
    Tv = 1,
    Tmds = 2,
    Lvds = 3,
    Sdi = 5,
    Dp = 6,
    Eol = 0xe,
    Skip = 0xf,
}

impl DcbDeviceType {
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v & 0xf {
            0 => Some(Self::Crt),
            1 => Some(Self::Tv),
            2 => Some(Self::Tmds),
            3 => Some(Self::Lvds),
            5 => Some(Self::Sdi),
            6 => Some(Self::Dp),
            0xe => Some(Self::Eol),
            0xf => Some(Self::Skip),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DcbOutputEntry {
    pub valid: bool,
    pub device_type: DcbDeviceType,
    pub head_mask: u8,
    pub or_mask: u8,
    pub connector_index: u8,
    pub i2c_port: u8,
}

impl DcbOutputEntry {
    pub const fn empty() -> Self {
        Self {
            valid: false,
            device_type: DcbDeviceType::Eol,
            head_mask: 0,
            or_mask: 0,
            connector_index: 0,
            i2c_port: 0,
        }
    }
}

/// Parses a VBIOS DCB 4.x table at `dcb_offset` into up to `MAX_DCB_OUTPUTS` entries.
pub fn parse_dcb4x(
    vbios: &[u8],
    dcb_offset: usize,
    out: &mut [DcbOutputEntry; MAX_DCB_OUTPUTS],
) -> Result<usize, NvStatus> {
    if dcb_offset + 23 > vbios.len() {
        return Err(NvStatus::INVALID_DATA);
    }
    let version = vbios[dcb_offset];
    if !(0x40..=0x43).contains(&version) {
        return Err(NvStatus::INVALID_DATA);
    }
    let hdr_len = usize::from(vbios[dcb_offset + 1]);
    let entry_count = usize::from(vbios[dcb_offset + 2]);
    let entry_size = usize::from(vbios[dcb_offset + 3]);
    let sig = u32::from_le_bytes([
        vbios[dcb_offset + 6],
        vbios[dcb_offset + 7],
        vbios[dcb_offset + 8],
        vbios[dcb_offset + 9],
    ]);
    if sig != DCB_SIGNATURE || (entry_count > 0 && entry_size != 8) {
        return Err(NvStatus::INVALID_DATA);
    }

    let entries_start = dcb_offset
        .checked_add(hdr_len)
        .ok_or(NvStatus::INVALID_DATA)?;
    let mut found = 0usize;
    for i in 0..entry_count {
        let off = entries_start + i * 8;
        if off + 8 > vbios.len() {
            break;
        }
        let w0 = u32::from_le_bytes([vbios[off], vbios[off + 1], vbios[off + 2], vbios[off + 3]]);
        if w0 == 0 {
            break;
        }
        let Some(dev_type) = DcbDeviceType::from_u8((w0 & 0xf) as u8) else {
            continue;
        };
        if dev_type == DcbDeviceType::Eol {
            break;
        }
        if dev_type == DcbDeviceType::Skip {
            continue;
        }
        if found < MAX_DCB_OUTPUTS {
            out[found] = DcbOutputEntry {
                valid: true,
                device_type: dev_type,
                i2c_port: ((w0 >> 4) & 0xf) as u8,
                head_mask: ((w0 >> 8) & 0xf) as u8,
                connector_index: ((w0 >> 12) & 0xf) as u8,
                or_mask: ((w0 >> 24) & 0xf) as u8,
            };
            found += 1;
        }
    }
    Ok(found)
}

/// Validates a 128-byte EDID 1.x base block (header magic + byte sum == 0 mod 256).
pub fn validate_edid_block(edid: &[u8]) -> bool {
    if edid.len() < 128 {
        return false;
    }
    const MAGIC: [u8; 8] = [0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00];
    if edid[0..8] != MAGIC {
        return false;
    }
    let sum: u8 = edid[..128].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    sum == 0
}

/// Builds a valid checksummed 128-byte EDID 1.4 block for a 3840x2160 virtual/DP monitor.
pub fn build_default_4k_edid(out: &mut [u8; 128]) {
    out.fill(0);
    out[0..8].copy_from_slice(&[0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00]);
    // Manufacturer ID "NVD", product 0x5090, EDID 1.4
    out[8] = 0x3a;
    out[9] = 0xc4;
    out[10] = 0x90;
    out[11] = 0x50;
    out[18] = 1;
    out[19] = 4;
    // Digital input, 10-bit color, DisplayPort
    out[20] = 0xa5;
    out[21] = 70; // 70 cm
    out[22] = 39; // 39 cm
    out[23] = 120; // gamma 2.2
    out[24] = 0x06; // RGB444 + preferred timing
                    // Preferred DTD at byte 54: 3840x2160 @ 60Hz (pixel clock 533.25 MHz -> 53325 / 10kHz)
    let pclk: u16 = 53325;
    out[54..56].copy_from_slice(&pclk.to_le_bytes());
    out[56] = (3840 & 0xff) as u8;
    out[57] = 160; // hblank low
    out[58] = 0xf0; // hactive high nibble (3840 >> 8 == 0xf)
    out[59] = (2160 & 0xff) as u8;
    out[60] = 62; // vblank low
    out[61] = 0x80; // vactive high nibble (2160 >> 8 == 0x8)
    let partial: u8 = out[..127].iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
    out[127] = 0u8.wrapping_sub(partial);
}

/// Decodes an EDID 2-byte Standard Timing Descriptor `(byte0, byte1)` into `(width, height, refresh_hz)`.
///
/// Mirrors Linux `nvdriver` PR #828 (`847c73e6`): in EDID 1.2 and earlier (`version == 1 && revision < 3`),
/// aspect ratio code `0` means `1:1` (historical VESA EDID 1.0–1.2), whereas EDID 1.3+ uses `16:10`.
pub const fn decode_edid_standard_timing(
    byte0: u8,
    byte1: u8,
    edid_version: u8,
    edid_revision: u8,
) -> Option<(u32, u32, u32)> {
    if (byte0 == 0x01 && byte1 == 0x01) || (byte0 == 0x00 && byte1 == 0x00) {
        return None;
    }
    let width = ((byte0 as u32) + 31) * 8;
    let aspect = (byte1 >> 6) & 0x3;
    let height = match aspect {
        0 => {
            if edid_version == 1 && edid_revision < 3 {
                width // EDID 1.0..1.2 historical 1:1 aspect ratio
            } else {
                (width * 10) / 16 // EDID 1.3+ 16:10
            }
        }
        1 => (width * 3) / 4,  // 4:3
        2 => (width * 4) / 5,  // 5:4
        _ => (width * 9) / 16, // 16:9
    };
    let refresh_hz = ((byte1 & 0x3f) as u32) + 60;
    Some((width, height, refresh_hz))
}

/// A CTA-861 detailed timing descriptor decoded from an EDID 1.x base block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdidTiming {
    /// Pixel clock as stored in the descriptor: units of 10 kHz.
    pub pixel_clock_10khz: u16,
    pub h_active: u16,
    pub h_blank: u16,
    pub v_active: u16,
    pub v_blank: u16,
}

impl EdidTiming {
    pub const ZERO: Self = Self {
        pixel_clock_10khz: 0,
        h_active: 0,
        h_blank: 0,
        v_active: 0,
        v_blank: 0,
    };

    /// Integer refresh rate in Hz, rounded to nearest: `pclk / (h_total * v_total)`
    /// with pclk in 10 kHz units. Real-world DMT timings (e.g. 4K@60 at 533.25 MHz
    /// = 59.995 Hz) round to the nominal rate the monitor advertises.
    pub const fn refresh_hz(&self) -> u32 {
        let htotal = (self.h_active as u32) + (self.h_blank as u32);
        let vtotal = (self.v_active as u32) + (self.v_blank as u32);
        if htotal == 0 || vtotal == 0 {
            return 0;
        }
        let pclk_hz = (self.pixel_clock_10khz as u64) * 10_000;
        let denom = (htotal as u64) * (vtotal as u64);
        let hz = (pclk_hz + denom / 2) / denom;
        if hz > u32::MAX as u64 {
            u32::MAX
        } else {
            hz as u32
        }
    }
}

/// Parses up to four detailed timing descriptors from a checksummed EDID 1.x base
/// block (descriptors live at bytes 54, 72, 90 and 108, 18 bytes each). A descriptor
/// with a zero pixel clock is a monitor name / range limit / text block, not a mode.
/// Returns how many usable timings were decoded into `out`.
pub fn parse_edid_detailed_timings(edid: &[u8], out: &mut [EdidTiming; 4]) -> usize {
    if edid.len() < 128 || !validate_edid_block(edid) {
        return 0;
    }
    let mut n = 0usize;
    for i in 0..4usize {
        let d = &edid[54 + i * 18..72 + i * 18];
        let pclk = u16::from_le_bytes([d[0], d[1]]);
        if pclk == 0 {
            continue;
        }
        let t = EdidTiming {
            pixel_clock_10khz: pclk,
            // Byte 4/7 hold the high 4 bits: the high nibble is the active value,
            // the low nibble the blanking value (CEA-861/EDID 1.x descriptor layout).
            h_active: u16::from(d[2]) | (u16::from(d[4] >> 4) << 8),
            h_blank: u16::from(d[3]) | (u16::from(d[4] & 0xf) << 8),
            v_active: u16::from(d[5]) | (u16::from(d[7] >> 4) << 8),
            v_blank: u16::from(d[6]) | (u16::from(d[7] & 0xf) << 8),
        };
        if t.h_active != 0 && t.v_active != 0 && n < out.len() {
            out[n] = t;
            n += 1;
        }
    }
    n
}

#[cfg(test)]
mod edid_tests {
    use super::*;

    #[test]
    fn default_edid_decodes_to_4k60() {
        let mut edid = [0u8; 128];
        build_default_4k_edid(&mut edid);
        assert!(validate_edid_block(&edid));
        let mut timings = [EdidTiming::ZERO; 4];
        let n = parse_edid_detailed_timings(&edid, &mut timings);
        assert_eq!(n, 1, "only the preferred DTD carries a pixel clock");
        assert_eq!(timings[0].h_active, 3840);
        assert_eq!(timings[0].v_active, 2160);
        assert_eq!(timings[0].refresh_hz(), 60);
        assert_eq!(timings[0].pixel_clock_10khz, 53325);
    }

    #[test]
    fn rejects_bad_checksum_and_name_descriptors() {
        let mut edid = [0u8; 128];
        build_default_4k_edid(&mut edid);
        edid[127] ^= 0xff; // break the checksum
        let mut timings = [EdidTiming::ZERO; 4];
        assert_eq!(parse_edid_detailed_timings(&edid, &mut timings), 0);
    }
}
