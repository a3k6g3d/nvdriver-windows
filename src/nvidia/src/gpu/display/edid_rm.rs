//! RM display-class (`NV04_DISPLAY_COMMON`) EDID-over-RM parameter packing.
//!
//! Pure `#![no_std]`, zero-allocation codec for the two RM calls the kernel
//! miniport uses to read the real monitor EDID through GSP-RM:
//!
//! * `RM_ALLOC` of class [`NV04_DISPLAY_COMMON_CLASS`] (no parameter struct:
//!   the OGKM `Nv04DisplayCommon` PIO image is reserved space only), and
//! * [`NV0073_CTRL_CMD_SPECIFIC_GET_EDID_V2`] whose parameter block layout is
//!   taken verbatim from `ctrl0073specific.h`
//!   (`NV0073_CTRL_SPECIFIC_GET_EDID_V2_PARAMS`).
//!
//! The kernel side lives in `kernel-wddm` (no unit-test harness there), so
//! the byte-level encode/decode round-trips are exercised offline here.

use super::dcb::validate_edid_block;

/// RM class `NV04_DISPLAY_COMMON` (display common object, allocated under a
/// subdevice handle). Verified from NVIDIA `open-gpu-kernel-modules`:
/// `src/common/sdk/nvidia/inc/class/cl0073.h`.
pub const NV04_DISPLAY_COMMON_CLASS: u32 = 0x0073;

/// `NV0073_CTRL_CMD_SPECIFIC_GET_EDID_V2` — verified from
/// `src/common/sdk/nvidia/inc/ctrl/ctrl0073/ctrl0073specific.h`.
pub const NV0073_CTRL_CMD_SPECIFIC_GET_EDID_V2: u32 = 0x730245;

/// `NV0073_CTRL_SPECIFIC_GET_EDID_MAX_EDID_BYTES` — the fixed size of the
/// `edidBuffer` member inside the params struct.
pub const GET_EDID_MAX_EDID_BYTES: usize = 2048;

/// Total size of `NV0073_CTRL_SPECIFIC_GET_EDID_V2_PARAMS`
/// (`u32 x4` header + `NvU8 edidBuffer[2048]`).
pub const GET_EDID_PARAMS_BYTES: usize = 16 + GET_EDID_MAX_EDID_BYTES;

/// `NV0073_CTRL_SPECIFIC_GET_EDID_V2_FLAGS_COPY_CACHE` is bit 0; `NO` (0)
/// forces GSP-RM to read the EDID from the connector, not its cache.
pub const GET_EDID_FLAG_COPY_CACHE_NO: u32 = 0x0;

/// `NV0073_CTRL_SPECIFIC_DISPLAY_ID_INVALID` from `ctrl0073common.h`:
/// sentinel meaning "no specific displayId" (all heads/connectors).
pub const DISPLAY_ID_INVALID: u32 = 0x1f;

/// Typed codec over the raw 2064-byte GET_EDID_V2 parameter block.
/// Field offsets are little-endian, exactly as declared by the C struct:
/// `subDeviceInstance` @0, `displayId` @4, `bufferSize` @8, `flags` @12,
/// `edidBuffer` @16..2064.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdidGetParams {
    pub sub_device_instance: u32,
    pub display_id: u32,
    /// Bytes the caller wants read back (must be <= 2048).
    pub buffer_size: u32,
    pub flags: u32,
    /// The fixed inline buffer; GSP-RM writes the EDID here and updates
    /// `buffer_size` with the number of bytes actually returned.
    pub edid_buffer: [u8; GET_EDID_MAX_EDID_BYTES],
}

impl EdidGetParams {
    /// A zeroed request for subdevice 0, displayId 0, uncached, full buffer.
    pub const fn new(sub_device_instance: u32, display_id: u32) -> Self {
        Self {
            sub_device_instance,
            display_id,
            buffer_size: GET_EDID_MAX_EDID_BYTES as u32,
            flags: GET_EDID_FLAG_COPY_CACHE_NO,
            edid_buffer: [0u8; GET_EDID_MAX_EDID_BYTES],
        }
    }

    /// Serializes into a caller-provided 2064-byte wire buffer.
    /// Returns `false` (and writes nothing) if `wire` is too short or
    /// `buffer_size` exceeds the inline 2048-byte member.
    #[inline(never)]
    pub fn encode(&self, wire: &mut [u8]) -> bool {
        if wire.len() < GET_EDID_PARAMS_BYTES || self.buffer_size as usize > GET_EDID_MAX_EDID_BYTES
        {
            return false;
        }
        wire[0..4].copy_from_slice(&self.sub_device_instance.to_le_bytes());
        wire[4..8].copy_from_slice(&self.display_id.to_le_bytes());
        wire[8..12].copy_from_slice(&self.buffer_size.to_le_bytes());
        wire[12..16].copy_from_slice(&self.flags.to_le_bytes());
        wire[16..GET_EDID_PARAMS_BYTES].copy_from_slice(&self.edid_buffer);
        true
    }

    /// Deserializes a GSP-RM reply from a 2064-byte wire buffer.
    /// Returns `None` if `wire` is too short or `buffer_size` is out of
    /// range for the inline member.
    #[inline(never)]
    pub fn decode(wire: &[u8]) -> Option<Self> {
        if wire.len() < GET_EDID_PARAMS_BYTES {
            return None;
        }
        let buffer_size = u32::from_le_bytes([wire[8], wire[9], wire[10], wire[11]]);
        if buffer_size as usize > GET_EDID_MAX_EDID_BYTES {
            return None;
        }
        let mut edid_buffer = [0u8; GET_EDID_MAX_EDID_BYTES];
        edid_buffer.copy_from_slice(&wire[16..GET_EDID_PARAMS_BYTES]);
        Some(Self {
            sub_device_instance: u32::from_le_bytes([wire[0], wire[1], wire[2], wire[3]]),
            display_id: u32::from_le_bytes([wire[4], wire[5], wire[6], wire[7]]),
            buffer_size,
            flags: u32::from_le_bytes([wire[12], wire[13], wire[14], wire[15]]),
            edid_buffer,
        })
    }

    /// The returned EDID length clamped to the inline buffer, as usize.
    pub fn returned_len(&self) -> usize {
        (self.buffer_size as usize).min(GET_EDID_MAX_EDID_BYTES)
    }
}

/// Extracts and validates EDID block 0 (first 128 bytes) from a decoded
/// GET_EDID_V2 reply: checks the CEA magic header and the 128-byte checksum
/// via [`validate_edid_block`]. Returns the block bytes on success.
#[inline(never)]
pub fn edid_block0_from_reply(reply: &EdidGetParams) -> Option<&[u8; 128]> {
    if reply.returned_len() < 128 {
        return None;
    }
    let block = &reply.edid_buffer[..128];
    if !validate_edid_block(block) {
        return None;
    }
    // Safe: block is exactly 128 bytes long.
    let arr: &[u8; 128] = block.try_into().ok()?;
    Some(arr)
}

/// Kernel-safe GET_EDID_V2 request packing: writes the 16-byte header into
/// `wire` (subDeviceInstance, displayId, bufferSize=2048, flags=0) and zeroes
/// the 2048-byte EDID buffer area. Never materializes the full 2064-byte
/// parameter struct, so no stack probe (`__chkstk`) is emitted — required for
/// kernel callers where frames must stay under 1024 bytes. Returns false if
/// `wire` is shorter than [`GET_EDID_PARAMS_BYTES`].
pub fn encode_get_edid_request(wire: &mut [u8], sub_device_instance: u32, display_id: u32) -> bool {
    if wire.len() < GET_EDID_PARAMS_BYTES {
        return false;
    }
    wire[0..4].copy_from_slice(&sub_device_instance.to_le_bytes());
    wire[4..8].copy_from_slice(&display_id.to_le_bytes());
    wire[8..12].copy_from_slice(&(GET_EDID_MAX_EDID_BYTES as u32).to_le_bytes());
    wire[12..16].copy_from_slice(&GET_EDID_FLAG_COPY_CACHE_NO.to_le_bytes());
    for b in &mut wire[16..GET_EDID_PARAMS_BYTES] {
        *b = 0;
    }
    true
}

/// Returned EDID length from a raw GET_EDID_V2 reply buffer (the GSP may have
/// rewritten the bufferSize field in place), clamped to the inline buffer.
pub fn get_edid_returned_len(wire: &[u8]) -> Option<usize> {
    if wire.len() < GET_EDID_PARAMS_BYTES {
        return None;
    }
    let len = u32::from_le_bytes([wire[8], wire[9], wire[10], wire[11]]) as usize;
    Some(len.min(GET_EDID_MAX_EDID_BYTES))
}

/// Extracts and validates EDID block 0 from a raw GET_EDID_V2 reply buffer
/// without materializing the 2064-byte parameter struct (kernel-safe).
pub fn edid_block0_from_wire(wire: &[u8]) -> Option<&[u8; 128]> {
    let len = get_edid_returned_len(wire)?;
    if len < 128 {
        return None;
    }
    let block: &[u8; 128] = wire[16..144].try_into().ok()?;
    if !validate_edid_block(block) {
        return None;
    }
    Some(block)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gpu::display::dcb::build_default_4k_edid;

    #[test]
    fn get_edid_params_wire_layout_exact() {
        let mut p = EdidGetParams::new(3, 7);
        p.edid_buffer[0] = 0x00;
        p.edid_buffer[1] = 0xff;
        let mut wire = [0u8; GET_EDID_PARAMS_BYTES];
        assert!(p.encode(&mut wire));
        assert_eq!(&wire[0..4], &3u32.to_le_bytes());
        assert_eq!(&wire[4..8], &7u32.to_le_bytes());
        assert_eq!(&wire[8..12], &2048u32.to_le_bytes());
        assert_eq!(&wire[12..16], &0u32.to_le_bytes());
        assert_eq!(wire[16], 0x00);
        assert_eq!(wire[17], 0xff);
        // Inline member occupies the tail of the struct.
        assert_eq!(GET_EDID_PARAMS_BYTES, 2064);
    }

    #[test]
    fn encode_rejects_short_buffer_and_bad_size() {
        let p = EdidGetParams::new(0, 0);
        let mut short = [0u8; 2063];
        assert!(!p.encode(&mut short));
        let mut big = p;
        big.buffer_size = 2049;
        let mut wire = [0u8; GET_EDID_PARAMS_BYTES];
        assert!(!big.encode(&mut wire));
    }

    #[test]
    fn decode_rejects_oversized_buffer_size() {
        let mut wire = [0u8; GET_EDID_PARAMS_BYTES];
        wire[8..12].copy_from_slice(&4096u32.to_le_bytes());
        assert!(EdidGetParams::decode(&wire).is_none());
        wire[8..12].copy_from_slice(&2048u32.to_le_bytes());
        assert!(EdidGetParams::decode(&wire).is_some());
    }

    #[test]
    fn encode_decode_round_trip() {
        let mut p = EdidGetParams::new(1, DISPLAY_ID_INVALID);
        for (i, b) in p.edid_buffer.iter_mut().take(128).enumerate() {
            *b = (i % 251) as u8;
        }
        let mut wire = [0u8; GET_EDID_PARAMS_BYTES];
        assert!(p.encode(&mut wire));
        let back = EdidGetParams::decode(&wire).unwrap();
        assert_eq!(back.sub_device_instance, 1);
        assert_eq!(back.display_id, DISPLAY_ID_INVALID);
        assert_eq!(back.edid_buffer[..128], p.edid_buffer[..128]);
    }

    #[test]
    fn reply_with_default_edid_extracts_valid_block0() {
        let mut reply = EdidGetParams::new(0, 0);
        reply.buffer_size = 128;
        build_default_4k_edid((&mut reply.edid_buffer[..128]).try_into().unwrap());
        let block = edid_block0_from_reply(&reply).expect("valid block0");
        assert_eq!(block[0], 0x00);
        assert_eq!(block[1], 0xff);
    }

    #[test]
    fn reply_rejects_short_or_corrupt_edid() {
        let mut reply = EdidGetParams::new(0, 0);
        reply.buffer_size = 64;
        assert!(edid_block0_from_reply(&reply).is_none());
        reply.buffer_size = 128;
        build_default_4k_edid((&mut reply.edid_buffer[..128]).try_into().unwrap());
        reply.edid_buffer[127] ^= 0xff;
        assert!(edid_block0_from_reply(&reply).is_none());
    }

    #[test]
    fn kernel_safe_request_matches_struct_encode() {
        let mut wire = [0u8; GET_EDID_PARAMS_BYTES];
        assert!(encode_get_edid_request(&mut wire, 2, DISPLAY_ID_INVALID));
        let p = EdidGetParams::new(2, DISPLAY_ID_INVALID);
        let mut ref_wire = [0u8; GET_EDID_PARAMS_BYTES];
        assert!(p.encode(&mut ref_wire));
        assert_eq!(wire, ref_wire);
        let mut short = [0u8; GET_EDID_PARAMS_BYTES - 1];
        assert!(!encode_get_edid_request(&mut short, 0, 0));
    }

    #[test]
    fn kernel_safe_wire_reply_extracts_block0() {
        let mut wire = [0u8; GET_EDID_PARAMS_BYTES];
        assert!(encode_get_edid_request(&mut wire, 0, 0x1f));
        // Simulate the GSP replying: length + block 0 bytes in place.
        wire[8..12].copy_from_slice(&128u32.to_le_bytes());
        build_default_4k_edid((&mut wire[16..144]).try_into().unwrap());
        assert_eq!(get_edid_returned_len(&wire), Some(128));
        let block = edid_block0_from_wire(&wire).expect("valid block0");
        assert_eq!(block[0], 0x00);
        assert_eq!(block[1], 0xff);
        // Corrupt checksum and short length both reject.
        wire[143] ^= 0xff;
        assert!(edid_block0_from_wire(&wire).is_none());
        wire[143] ^= 0xff;
        wire[8..12].copy_from_slice(&64u32.to_le_bytes());
        assert!(edid_block0_from_wire(&wire).is_none());
        // An oversized length is clamped to the inline buffer.
        wire[8..12].copy_from_slice(&4096u32.to_le_bytes());
        assert_eq!(get_edid_returned_len(&wire), Some(2048));
    }
}
