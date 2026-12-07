//! PE64 reader — the Rust port of `tools/_pe64_reader.py`.
//!
//! Parses enough of the PE/COFF image to run the kernel-module gate: headers,
//! sections, and the import directory (DLL names + imported symbol counts).

use std::fmt;

#[derive(Debug)]
pub struct PeError(String);

impl fmt::Display for PeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

impl std::error::Error for PeError {}

fn err<T>(msg: impl Into<String>) -> Result<T, PeError> {
    Err(PeError(msg.into()))
}

#[derive(Clone)]
pub struct Section {
    // Parser fidelity: the PE directory walk keeps every field the Python
    // parser kept; the stager/gate read them through the accessors below.
    #[allow(dead_code)]
    pub name: String,
    pub virtual_size: u32,
    pub virtual_address: u32,
    pub raw_size: u32,
    pub raw_offset: u32,
}

pub struct PeImage {
    pub bytes: Vec<u8>,
    pub machine: u16,
    // Parser fidelity: kept because the Python parser exposed them and the
    // firmware stager's PE scans (read_at_rva/section) use them.
    #[allow(dead_code)]
    pub num_sections: u16,
    pub entry_rva: u32,
    #[allow(dead_code)]
    pub image_base: u64,
    pub subsystem: u16,
    pub dll_characteristics: u16,
    #[allow(dead_code)]
    pub sections: Vec<Section>,
    /// (dll name lowercase, imported symbol count) in file order.
    pub imports: Vec<(String, usize)>,
}

fn u16_at(b: &[u8], off: usize) -> Option<u16> {
    Some(u16::from_le_bytes(b.get(off..off + 2)?.try_into().unwrap()))
}

fn u32_at(b: &[u8], off: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(off..off + 4)?.try_into().unwrap()))
}

fn u64_at(b: &[u8], off: usize) -> Option<u64> {
    Some(u64::from_le_bytes(b.get(off..off + 8)?.try_into().unwrap()))
}

fn cstr_at(b: &[u8], off: usize) -> Option<&str> {
    let end = b[off..].iter().position(|&c| c == 0)? + off;
    std::str::from_utf8(&b[off..end]).ok()
}

impl PeImage {
    pub fn parse(bytes: Vec<u8>) -> Result<Self, PeError> {
        if bytes.len() < 0x40 || &bytes[0..2] != b"MZ" {
            return err("not a PE file (missing MZ header)");
        }
        let pe = u32_at(&bytes, 0x3c).ok_or_else(|| PeError("truncated e_lfanew".into()))? as usize;
        if pe + 24 > bytes.len() || &bytes[pe..pe + 4] != b"PE\0\0" {
            return err("not a PE file (missing PE signature)");
        }
        let coff = pe + 4;
        let machine =
            u16_at(&bytes, coff).ok_or_else(|| PeError("truncated COFF header".into()))?;
        let num_sections = u16_at(&bytes, coff + 2).unwrap_or(0);
        let opt_sz = u16_at(&bytes, coff + 16).unwrap_or(0);
        let opt = coff + 20;
        if opt + opt_sz as usize > bytes.len() {
            return err("truncated optional header");
        }
        if u16_at(&bytes, opt) != Some(0x20b) {
            return err("not a PE32+ image");
        }
        let entry_rva = u32_at(&bytes, opt + 16).unwrap_or(0);
        let image_base = u64_at(&bytes, opt + 24).unwrap_or(0);
        let subsystem = u16_at(&bytes, opt + 68).unwrap_or(0);
        let dll_characteristics = u16_at(&bytes, opt + 70).unwrap_or(0);
        let _num_rva_sizes = u32_at(&bytes, opt + 108).unwrap_or(0);

        let mut sections = Vec::new();
        let sec_off = opt + opt_sz as usize;
        for i in 0..num_sections as usize {
            let s = sec_off + i * 40;
            if s + 40 > bytes.len() {
                return err("truncated section table");
            }
            let name_raw = &bytes[s..s + 8];
            let name = match std::str::from_utf8(name_raw) {
                Ok(n) => n.trim_end_matches('\0').to_string(),
                Err(_) => String::new(),
            };
            sections.push(Section {
                name,
                virtual_size: u32_at(&bytes, s + 8).unwrap_or(0),
                virtual_address: u32_at(&bytes, s + 12).unwrap_or(0),
                raw_size: u32_at(&bytes, s + 16).unwrap_or(0),
                raw_offset: u32_at(&bytes, s + 20).unwrap_or(0),
            });
        }

        // Data directory index 1 = import table.
        let imp_dir_rva = u32_at(&bytes, opt + 112 + 8).unwrap_or(0);
        let mut imports = Vec::new();
        if imp_dir_rva != 0 {
            let mut desc = match Self::rva_to_offset(&sections, imp_dir_rva) {
                Some(o) => o,
                None => return err("import directory RVA outside any section"),
            };
            loop {
                if desc + 20 > bytes.len() {
                    return err("truncated import descriptor");
                }
                let ilt_rva = u32_at(&bytes, desc).unwrap_or(0);
                let name_rva = u32_at(&bytes, desc + 12).unwrap_or(0);
                let iat_rva = u32_at(&bytes, desc + 16).unwrap_or(0);
                if ilt_rva == 0 && name_rva == 0 && iat_rva == 0 {
                    break;
                }
                let dll = match cstr_at(
                    &bytes,
                    Self::rva_to_offset(&sections, name_rva)
                        .ok_or_else(|| PeError("import DLL name RVA outside any section".into()))?,
                ) {
                    // Keep the original casing (like the Python reader): the
                    // gate lowercases only when matching the allow-list, and
                    // the report shows the DLL names as stored in the image.
                    Some(n) => n.to_string(),
                    None => return err("bad import DLL name"),
                };
                let mut thunk_rva = if ilt_rva != 0 { ilt_rva } else { iat_rva };
                let mut count = 0usize;
                loop {
                    let toff = match Self::rva_to_offset(&sections, thunk_rva) {
                        Some(o) => o,
                        None => return err("import thunk RVA outside any section"),
                    };
                    if toff + 8 > bytes.len() {
                        return err("truncated import thunk");
                    }
                    let thunk = u64_at(&bytes, toff).unwrap_or(0);
                    if thunk == 0 {
                        break;
                    }
                    count += 1;
                    thunk_rva += 8;
                }
                imports.push((dll, count));
                desc += 20;
            }
        }

        Ok(Self {
            bytes,
            machine,
            num_sections,
            entry_rva,
            image_base,
            subsystem,
            dll_characteristics,
            sections,
            imports,
        })
    }

    /// Map an RVA to a file offset (span = max(virtual_size, raw_size)).
    pub fn rva_to_offset(sections: &[Section], rva: u32) -> Option<usize> {
        for s in sections {
            let span = s.virtual_size.max(s.raw_size);
            if rva >= s.virtual_address && rva < s.virtual_address + span {
                let off = s.raw_offset as usize + (rva - s.virtual_address) as usize;
                return Some(off);
            }
        }
        None
    }

    /// Read bytes at an RVA (used by the firmware stager for .text scans).
    #[allow(dead_code)]
    pub fn read_at_rva(&self, rva: u32, len: usize) -> Option<&[u8]> {
        let off = Self::rva_to_offset(&self.sections, rva)?;
        self.bytes.get(off..off + len)
    }

    /// Find a section by (case-insensitive) name.
    #[allow(dead_code)]
    pub fn section(&self, name: &str) -> Option<&Section> {
        self.sections
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case(name))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_non_pe() {
        assert!(PeImage::parse(vec![0u8; 64]).is_err());
    }

    #[test]
    fn rva_maps_through_section_span() {
        let s = Section {
            name: ".text".into(),
            virtual_size: 0x100,
            virtual_address: 0x1000,
            raw_size: 0x200,
            raw_offset: 0x400,
        };
        // span = max(virtual_size, raw_size) = 0x200 (Python _pe64_reader parity)
        assert_eq!(
            PeImage::rva_to_offset(std::slice::from_ref(&s), 0x1100),
            Some(0x500)
        );
        assert_eq!(PeImage::rva_to_offset(&[s], 0x1200), None);
    }
}
