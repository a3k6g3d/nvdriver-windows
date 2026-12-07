//! Minimal raw DEFLATE (RFC 1925) inflater — used by the firmware stager to
//! expand the bindata storage blobs inside nvlddmkm.sys (those carry no zlib
//! header: `inflate_raw` starts directly at the first deflate block).

const MAX_DIST: usize = 32768;

/// Inflate a raw DEFLATE stream (no zlib/gzip wrapper) into `out`, capped at
/// `max_out` bytes. Returns the number of bytes produced.
pub fn inflate_raw(data: &[u8], max_out: usize) -> Result<Vec<u8>, String> {
    Inflater::new(data)?.run(max_out)
}

struct Inflater<'a> {
    data: &'a [u8],
    bitpos: usize,
    out: Vec<u8>,
}

impl<'a> Inflater<'a> {
    fn new(data: &'a [u8]) -> Result<Self, String> {
        Ok(Self {
            data,
            bitpos: 0,
            out: Vec::new(),
        })
    }

    fn bit(&mut self) -> Result<bool, String> {
        let idx = self.bitpos >> 3;
        if idx >= self.data.len() {
            return Err("unexpected end of inflate stream".into());
        }
        let b = (self.data[idx] >> (self.bitpos & 7)) & 1;
        self.bitpos += 1;
        Ok(b == 1)
    }

    fn bits(&mut self, n: usize) -> Result<usize, String> {
        let mut v = 0usize;
        for i in 0..n {
            if self.bit()? {
                v |= 1 << i;
            }
        }
        Ok(v)
    }

    fn align(&mut self) {
        self.bitpos = (self.bitpos + 7) & !7;
    }

    fn huffman_table(lens: &[u8]) -> ([i16; 32768], [u8; 32768]) {
        let mut counts = [0u16; 16];
        for &l in lens {
            if l != 0 {
                counts[l as usize] += 1;
            }
        }
        let mut offs = [0u16; 16];
        // canonical code assignment: next_code[l+1] = (next_code[l] + count[l]) << 1
        for i in 1..15 {
            offs[i + 1] = (offs[i] + counts[i]) << 1;
        }
        let mut table = [-1i16; 32768];
        let mut sizes = [0u8; 32768];
        for (sym, &l) in lens.iter().enumerate() {
            if l == 0 {
                continue;
            }
            let code = offs[l as usize];
            offs[l as usize] += 1;
            // MSB-first indexing: fill every 15-bit extension of this code.
            let base = (code as usize) << (15 - l as usize);
            let ext = 1usize << (15 - l as usize);
            for k in 0..ext {
                table[base + k] = sym as i16;
                sizes[base + k] = l;
            }
        }
        (table, sizes)
    }

    fn decode(&mut self, table: &[i16; 32768], sizes: &[u8; 32768]) -> Result<usize, String> {
        let mut code = 0usize;
        let mut len = 0usize;
        loop {
            code = (code << 1) | self.bit()? as usize;
            len += 1;
            if len > 15 {
                return Err("bad huffman code in inflate stream".into());
            }
            let idx = code << (15 - len);
            let sym = table[idx];
            if sym >= 0 && sizes[idx] as usize == len {
                return Ok(sym as usize);
            }
        }
    }

    fn run(mut self, max_out: usize) -> Result<Vec<u8>, String> {
        let fixed_lit = Self::fixed_literal_table();
        let fixed_dist = Self::fixed_distance_table();
        loop {
            let final_block = self.bit()?;
            let kind = self.bits(2)?;
            match kind {
                0 => {
                    self.align();
                    let idx = self.bitpos >> 3;
                    if idx + 4 > self.data.len() {
                        return Err("truncated stored block header".into());
                    }
                    let len =
                        u16::from_le_bytes(self.data[idx..idx + 2].try_into().unwrap()) as usize;
                    let nlen = u16::from_le_bytes(self.data[idx + 2..idx + 4].try_into().unwrap())
                        as usize;
                    if nlen != (!len & 0xffff) {
                        return Err("corrupt stored block length".into());
                    }
                    self.bitpos += 32;
                    let start = self.bitpos >> 3;
                    if start + len > self.data.len() {
                        return Err("truncated stored block data".into());
                    }
                    self.copy_out(&self.data[start..start + len], max_out)?;
                    self.bitpos += len * 8;
                }
                1 => {
                    self.inflate_block(
                        &fixed_lit.0,
                        &fixed_lit.1,
                        &fixed_dist.0,
                        &fixed_dist.1,
                        max_out,
                    )?;
                }
                2 => {
                    let hlit = self.bits(5)? + 257;
                    let hdist = self.bits(5)? + 1;
                    let hclen = self.bits(4)? + 4;
                    const ORDER: [usize; 19] = [
                        16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
                    ];
                    let mut clens = [0u8; 19];
                    for i in 0..hclen {
                        clens[ORDER[i]] = self.bits(3)? as u8;
                    }
                    let (ct, cs) = Self::huffman_table(&clens);
                    let mut lens = vec![0u8; hlit + hdist];
                    let mut i = 0;
                    while i < hlit + hdist {
                        let sym = self.decode(&ct, &cs)?;
                        match sym {
                            0..=15 => {
                                lens[i] = sym as u8;
                                i += 1;
                            }
                            16 => {
                                if i == 0 {
                                    return Err("inflate repeat with no previous length".into());
                                }
                                let prev = lens[i - 1];
                                let rep = 3 + self.bits(2)?;
                                for k in 0..rep {
                                    if i + k >= lens.len() {
                                        return Err("inflate repeat overrun".into());
                                    }
                                    lens[i + k] = prev;
                                }
                                i += rep;
                            }
                            17 => {
                                let rep = 3 + self.bits(3)?;
                                i += rep;
                            }
                            18 => {
                                let rep = 11 + self.bits(7)?;
                                i += rep;
                            }
                            _ => return Err("bad code-length symbol in inflate".into()),
                        }
                    }
                    let (lt, ls) = Self::huffman_table(&lens[..hlit]);
                    let (dt, ds) = Self::huffman_table(&lens[hlit..]);
                    self.inflate_block(&lt, &ls, &dt, &ds, max_out)?;
                }
                _ => return Err("bad inflate block type".into()),
            }
            if final_block {
                return Ok(self.out);
            }
        }
    }

    fn copy_out(&mut self, src: &[u8], max_out: usize) -> Result<(), String> {
        if self.out.len() + src.len() > max_out {
            return Err(format!(
                "inflate output would exceed cap of {max_out} bytes"
            ));
        }
        self.out.extend_from_slice(src);
        Ok(())
    }

    fn inflate_block(
        &mut self,
        lt: &[i16; 32768],
        ls: &[u8; 32768],
        dt: &[i16; 32768],
        ds: &[u8; 32768],
        max_out: usize,
    ) -> Result<(), String> {
        loop {
            let sym = self.decode(lt, ls)?;
            if sym < 256 {
                if self.out.len() >= max_out {
                    return Err(format!(
                        "inflate output would exceed cap of {max_out} bytes"
                    ));
                }
                self.out.push(sym as u8);
                continue;
            }
            if sym == 256 {
                return Ok(());
            }
            let (base, extra) = length_code(sym - 257);
            let len = base + self.bits(extra)?;
            let dsym = self.decode(dt, ds)?;
            let (dbase, dextra) = distance_code(dsym);
            let dist = dbase + self.bits(dextra)?;
            if dist > self.out.len() || dist > MAX_DIST {
                return Err(format!("inflate distance {dist} before window start"));
            }
            let start = self.out.len() - dist;
            for k in 0..len {
                if self.out.len() >= max_out {
                    return Err(format!(
                        "inflate output would exceed cap of {max_out} bytes"
                    ));
                }
                let b = self.out[start + k];
                self.out.push(b);
            }
        }
    }

    fn fixed_literal_table() -> ([i16; 32768], [u8; 32768]) {
        let mut lens = [0u8; 288];
        for (i, l) in lens.iter_mut().enumerate() {
            *l = match i {
                0..=143 => 8,
                144..=255 => 9,
                256..=279 => 7,
                _ => 8,
            };
        }
        Self::huffman_table(&lens)
    }

    fn fixed_distance_table() -> ([i16; 32768], [u8; 32768]) {
        let lens = [5u8; 30];
        Self::huffman_table(&lens)
    }
}

fn length_code(sym: usize) -> (usize, usize) {
    const BASE: [usize; 29] = [
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115,
        131, 163, 195, 227, 258,
    ];
    const EXTRA: [usize; 29] = [
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
    ];
    (BASE[sym], EXTRA[sym])
}

fn distance_code(sym: usize) -> (usize, usize) {
    const BASE: [usize; 30] = [
        1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
        2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
    ];
    const EXTRA: [usize; 30] = [
        0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12,
        13, 13,
    ];
    (BASE[sym], EXTRA[sym])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A raw-deflate encoder good enough to produce test vectors: fixed
    /// Huffman blocks with literals only (matches Python's zlib.compress
    /// output for the tiny synthetic payloads used in the stager tests).
    fn deflate_raw_fixed(data: &[u8]) -> Vec<u8> {
        let mut bits: Vec<u8> = Vec::new();
        let mut bitpos = 0usize;
        let put = |bits: &mut Vec<u8>, bitpos: &mut usize, value: usize, n: usize| {
            for i in 0..n {
                let b = (value >> i) & 1;
                let idx = *bitpos >> 3;
                if idx >= bits.len() {
                    bits.push(0);
                }
                bits[idx] |= (b as u8) << (*bitpos & 7);
                *bitpos += 1;
            }
        };
        // Huffman codes are packed most-significant bit first.
        let put_code = |bits: &mut Vec<u8>, bitpos: &mut usize, value: usize, n: usize| {
            for i in (0..n).rev() {
                let b = (value >> i) & 1;
                let idx = *bitpos >> 3;
                if idx >= bits.len() {
                    bits.push(0);
                }
                bits[idx] |= (b as u8) << (*bitpos & 7);
                *bitpos += 1;
            }
        };
        // BFINAL=1, BTYPE=01 (fixed Huffman)
        put(&mut bits, &mut bitpos, 1, 1);
        put(&mut bits, &mut bitpos, 1, 2);
        for &b in data {
            if b < 144 {
                put_code(&mut bits, &mut bitpos, b as usize + 48, 8);
            } else {
                put_code(&mut bits, &mut bitpos, 0x190 + (b as usize - 144), 9);
            }
        }
        put_code(&mut bits, &mut bitpos, 0, 7); // end-of-block (7 zero bits)
                                                // pad to byte boundary
        let pad = (8 - (bitpos & 7)) & 7;
        for _ in 0..pad {
            put(&mut bits, &mut bitpos, 0, 1);
        }
        bits
    }

    #[test]
    fn roundtrip_literals() {
        let msg = b"the quick brown fox jumps over the lazy dog 0123456789";
        let comp = deflate_raw_fixed(msg);
        let out = inflate_raw(&comp, 4096).unwrap();
        assert_eq!(out, msg);
    }

    #[test]
    fn rejects_truncated_stream() {
        let comp = deflate_raw_fixed(b"hello world, a longer message for sure");
        assert!(inflate_raw(&comp[..comp.len() / 2], 4096).is_err());
    }

    #[test]
    fn output_cap_enforced() {
        let comp = deflate_raw_fixed(b"hello world, a longer message for sure");
        assert!(inflate_raw(&comp, 4).is_err());
    }
}
