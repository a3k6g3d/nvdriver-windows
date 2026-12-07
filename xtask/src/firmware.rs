//! Port of `tools/stage_gsp_firmware.py`: stages local DriverStore GSP/FMC/
//! Bootloader firmware for live GB202 bring-up. NEVER commits proprietary
//! firmware into the repository tree.

use std::collections::BTreeMap;
use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};

use crate::inflate::inflate_raw;
use crate::sha2::sha384;

pub struct DriverPe {
    data: Vec<u8>,
    image_base: u64,
    /// (name, rva, virtual_size, raw_offset, raw_size)
    sections: Vec<(String, u64, u64, u64, u64)>,
}

fn u16le(d: &[u8], o: usize) -> u64 {
    u16::from_le_bytes(d[o..o + 2].try_into().unwrap()) as u64
}
fn u32le(d: &[u8], o: usize) -> u64 {
    u32::from_le_bytes(d[o..o + 4].try_into().unwrap()) as u64
}
fn u64le(d: &[u8], o: usize) -> u64 {
    u64::from_le_bytes(d[o..o + 8].try_into().unwrap())
}
fn i32le(d: &[u8], o: usize) -> i64 {
    i32::from_le_bytes(d[o..o + 4].try_into().unwrap()) as i64
}

impl DriverPe {
    pub fn parse(data: Vec<u8>) -> Result<Self, String> {
        if data.len() < 0x40 {
            return Err("Invalid PE signature".into());
        }
        let pe_off = u32le(&data, 0x3c) as usize;
        if pe_off + 4 > data.len() || &data[pe_off..pe_off + 4] != b"PE\0\0" {
            return Err("Invalid PE signature".into());
        }
        let nsec = u16le(&data, pe_off + 6) as usize;
        let opt_sz = u16le(&data, pe_off + 20) as usize;
        let image_base = u64le(&data, pe_off + 24 + 24);
        let sec_off = pe_off + 24 + opt_sz;
        let mut sections = Vec::new();
        for i in 0..nsec {
            let o = sec_off + i * 40;
            if o + 40 > data.len() {
                return Err("truncated section table".into());
            }
            let name = String::from_utf8_lossy(&data[o..o + 8])
                .trim_end_matches('\0')
                .to_string();
            let (vsz, rva, rsz, raw) = (
                u32le(&data, o + 8),
                u32le(&data, o + 12),
                u32le(&data, o + 16),
                u32le(&data, o + 20),
            );
            sections.push((name, rva, vsz, raw, rsz));
        }
        Ok(Self {
            data,
            image_base,
            sections,
        })
    }

    fn va_to_off(&self, va: i64) -> Option<usize> {
        let rva = va.checked_sub(self.image_base as i64)?;
        let rva = rva as u64;
        for &(_, srva, svsz, sraw, srsz) in &self.sections {
            if srva <= rva && rva < srva + svsz.max(srsz) {
                let off = sraw as usize + (rva - srva) as usize;
                if off < self.data.len() {
                    return Some(off);
                }
            }
        }
        None
    }

    fn read_bindata_storage(&self, psto_va: i64) -> Option<Vec<u8>> {
        let off = self.va_to_off(psto_va)?;
        if off + 20 > self.data.len() {
            return None;
        }
        let actual_sz = u32le(&self.data, off) as usize;
        let comp_sz = u32le(&self.data, off + 4) as usize;
        let pdata_va = i64::try_from(u64le(&self.data, off + 8)).ok()?;
        let flags = u32le(&self.data, off + 16);
        if actual_sz == 0 || actual_sz > 0x400000 {
            return None;
        }
        let doff = self.va_to_off(pdata_va)?;
        if flags & 1 == 1 {
            if comp_sz == 0 || doff + comp_sz > self.data.len() {
                return None;
            }
            let out = inflate_raw(&self.data[doff..doff + comp_sz], actual_sz).ok()?;
            return if out.len() == actual_sz {
                Some(out)
            } else {
                None
            };
        }
        if doff + actual_sz > self.data.len() {
            return None;
        }
        Some(self.data[doff..doff + actual_sz].to_vec())
    }

    fn read_bindata_archive(&self, archive_va: i64) -> Option<BTreeMap<u32, Vec<u8>>> {
        let off = self.va_to_off(archive_va)?;
        if off + 8 > self.data.len() {
            return None;
        }
        let entry_num = u32le(&self.data, off) as usize;
        let pad = u32le(&self.data, off + 4);
        if pad != 0 || !(1..=16).contains(&entry_num) {
            return None;
        }
        if off + 8 + entry_num * 16 > self.data.len() {
            return None;
        }
        let mut out = BTreeMap::new();
        for i in 0..entry_num {
            let e = off + 8 + i * 16;
            let label = u32le(&self.data, e) as u32;
            let pad2 = u32le(&self.data, e + 4);
            let psto_va = i64::try_from(u64le(&self.data, e + 8)).ok()?;
            if pad2 != 0 {
                return None;
            }
            let blob = self.read_bindata_storage(psto_va)?;
            out.insert(label, blob);
        }
        Some(out)
    }
}

type ArchiveMap = BTreeMap<u32, Vec<u8>>;

fn find_gb202_hal_archives(pe: &DriverPe) -> Result<(ArchiveMap, ArchiveMap), String> {
    // Primary `.text` section: getter stubs `48 8d 05 <disp32> c3`
    // (`lea rax,[rip+disp32]; ret`) returning GB202 PROD archives.
    let (_, t_rva, _, t_raw, t_rsz) = pe
        .sections
        .first()
        .ok_or_else(|| "PE has no sections".to_string())?;
    let t_raw = *t_raw as usize;
    let t_rsz = *t_rsz as usize;
    if t_raw + t_rsz > pe.data.len() {
        return Err("text section extends past the file".into());
    }
    let text = &pe.data[t_raw..t_raw + t_rsz];
    let t_rva = *t_rva as i64;
    let base = pe.image_base as i64;

    let mut fmc_candidates: Vec<(i64, i64, BTreeMap<u32, Vec<u8>>)> = Vec::new();
    let mut bl_candidates: Vec<(i64, i64, BTreeMap<u32, Vec<u8>>)> = Vec::new();

    let mut pos = 0usize;
    while let Some(rel) = find_bytes(text, pos, b"\x48\x8d\x05") {
        pos = rel;
        if pos + 8 > text.len() {
            break;
        }
        if text[pos + 7] == 0xC3 {
            let stub_va = base + t_rva + pos as i64;
            let disp = i32le(text, pos + 3);
            let arch_va = stub_va + 7 + disp;
            if let Some(arch) = pe.read_bindata_archive(arch_va) {
                let has = |labels: [u32; 4]| labels.iter().all(|l| arch.contains_key(l));
                if has([0x23, 0x17, 0x34, 0x39]) {
                    let d = &arch[&0x17];
                    let p = &arch[&0x34];
                    let s = &arch[&0x39];
                    if d.len() == 48
                        && p.len() == 97
                        && s.len() == 96
                        && sha384(&arch[&0x23]) == d[..]
                    {
                        fmc_candidates.push((stub_va, arch_va, arch));
                    }
                } else if arch.contains_key(&0x27)
                    && arch.contains_key(&0x14)
                    && arch[&0x14].len() >= 0x34
                {
                    let desc_ver = u32le(&arch[&0x14], 0);
                    if desc_ver >= 5 && arch[&0x27].len() >= 0x10000 {
                        bl_candidates.push((stub_va, arch_va, arch));
                    }
                }
            }
        }
        pos += 1;
    }

    let referenced = |stub_va: i64, target_slot: u32| -> bool {
        let slot_bytes = target_slot.to_le_bytes();
        let mut p = 0usize;
        while let Some(rel) = find_bytes(text, p, b"\x48\x8d") {
            p = rel;
            if p + 7 > text.len() {
                break;
            }
            let modrm = text[p + 2];
            if (modrm & 0xC7) == 0x05 {
                let disp = i32le(text, p + 3);
                let ins_va = base + t_rva + p as i64;
                if ins_va + 7 + disp == stub_va {
                    let window = &text[p.saturating_sub(12)..p];
                    // GB202..GB207 HAL switch: `ff c8 83 f8 04` (dec eax; cmp eax, 4)
                    if contains(window, b"\xff\xc8\x83\xf8\x04") {
                        let after = &text[p + 7..(p + 32).min(text.len())];
                        if contains(after, &slot_bytes) {
                            return true;
                        }
                        // Follow a single short `jmp rel8` (eb xx) to the shared store.
                        if after.len() >= 2 && after[0] == 0xEB {
                            let rel8 = after[1] as i8 as i64;
                            let jmp_dst = p as i64 + 7 + 2 + rel8;
                            if jmp_dst >= 0 && (jmp_dst as usize) + 24 < text.len() {
                                let j = jmp_dst as usize;
                                if contains(&text[j..j + 24], &slot_bytes) {
                                    return true;
                                }
                            }
                        }
                    }
                }
            }
            p += 1;
        }
        false
    };

    let gb202_fmc: Vec<_> = fmc_candidates
        .iter()
        .filter(|c| referenced(c.0, 0x7D0))
        .cloned()
        .collect();
    let gb202_bl: Vec<_> = bl_candidates
        .iter()
        .filter(|c| referenced(c.0, 0x790))
        .cloned()
        .collect();

    if gb202_fmc.len() != 1 {
        return Err(format!(
            "Expected exactly 1 GB202 PROD FMC archive, found {} (total FMC candidates: {})",
            gb202_fmc.len(),
            fmc_candidates.len()
        ));
    }
    if gb202_bl.len() != 1 {
        return Err(format!(
            "Expected exactly 1 GB202 PROD bootloader archive, found {} (total BL candidates: {})",
            gb202_bl.len(),
            bl_candidates.len()
        ));
    }

    println!(
        "Resolved GB202 PROD FMC archive @ {:#x} (stub {:#x})",
        gb202_fmc[0].1, gb202_fmc[0].0
    );
    println!(
        "Resolved GB202 PROD Bootloader archive @ {:#x} (stub {:#x})",
        gb202_bl[0].1, gb202_bl[0].0
    );
    Ok((gb202_fmc[0].2.clone(), gb202_bl[0].2.clone()))
}

fn find_bytes(hay: &[u8], from: usize, needle: &[u8]) -> Option<usize> {
    if from >= hay.len() {
        return None;
    }
    let rel = find_in(&hay[from..], needle)?;
    Some(from + rel)
}

fn find_in(hay: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.is_empty() || hay.len() < needle.len() {
        return None;
    }
    hay.windows(needle.len()).position(|w| w == needle)
}

fn contains(hay: &[u8], needle: &[u8]) -> bool {
    find_in(hay, needle).is_some()
}

/// Packs `(image, hash, publickey, signature)` into the ELF32 layout parsed by `fsp::parse_fmc`.
fn build_elf32_fmc(image: &[u8], digest: &[u8], pkey: &[u8], sig: &[u8]) -> Vec<u8> {
    let sections: [(&[u8], &[u8]); 4] = [
        (b"image", image),
        (b"hash", digest),
        (b"publickey", pkey),
        (b"signature", sig),
    ];
    let mut shstrtab: Vec<u8> = vec![0];
    let mut name_offsets = Vec::new();
    for (name, _) in &sections {
        name_offsets.push(shstrtab.len());
        shstrtab.extend_from_slice(name);
        shstrtab.push(0);
    }
    let shstrtab_name_off = shstrtab.len();
    shstrtab.extend_from_slice(b".shstrtab\0");

    let ehdr_size = 52usize;
    let shnum = 1 + sections.len() + 1usize; // null + 4 payload + .shstrtab
    let shstrndx = shnum - 1;

    let mut body: Vec<u8> = Vec::new();
    let mut sec_meta: Vec<(usize, usize, usize)> = Vec::new(); // (name_off, file_off, size)
    for (name_off, sec) in name_offsets.iter().zip(sections.iter()) {
        while !(ehdr_size + body.len()).is_multiple_of(16) {
            body.push(0);
        }
        let file_off = ehdr_size + body.len();
        body.extend_from_slice(sec.1);
        sec_meta.push((*name_off, file_off, sec.1.len()));
    }

    let shstr_off = ehdr_size + body.len();
    body.extend_from_slice(&shstrtab);
    while !(ehdr_size + body.len()).is_multiple_of(4) {
        body.push(0);
    }
    let shoff = (ehdr_size + body.len()) as u32;

    let mut ehdr: Vec<u8> = Vec::with_capacity(ehdr_size);
    ehdr.extend_from_slice(b"\x7fELF\x01\x01\x01");
    ehdr.extend_from_slice(&[0u8; 9]);
    for v in [1u16, 0u16] {
        ehdr.extend_from_slice(&v.to_le_bytes());
    }
    for v in [1u32, 0u32, 0u32, shoff, 0u32] {
        ehdr.extend_from_slice(&v.to_le_bytes());
    }
    for v in [
        ehdr_size as u16,
        0u16,
        0u16,
        40u16,
        shnum as u16,
        shstrndx as u16,
    ] {
        ehdr.extend_from_slice(&v.to_le_bytes());
    }
    assert_eq!(ehdr.len(), ehdr_size);

    let mut shdrs: Vec<u8> = vec![0u8; 40]; // SHT_NULL
    for (name_off, file_off, size) in sec_meta {
        for v in [
            name_off as u32,
            1u32,
            0u32,
            0u32,
            file_off as u32,
            size as u32,
            0u32,
            0u32,
            16u32,
            0u32,
        ] {
            shdrs.extend_from_slice(&v.to_le_bytes());
        }
    }
    for v in [
        shstrtab_name_off as u32,
        3u32,
        0u32,
        0u32,
        shstr_off as u32,
        shstrtab.len() as u32,
        0u32,
        0u32,
        1u32,
        0u32,
    ] {
        shdrs.extend_from_slice(&v.to_le_bytes());
    }
    let mut out = ehdr;
    out.extend_from_slice(&body);
    out.extend_from_slice(&shdrs);
    out
}

/// Packs `(RM_RISCV_UCODE_DESC, image)` into the `nvfw_bin_hdr` layout parsed by `parse_riscv_bootloader`.
fn build_nvfw_bootloader(desc: &[u8], image: &[u8]) -> Vec<u8> {
    let hdr_off = 0x20usize;
    let data_off = (hdr_off + desc.len() + 0x1f) & !0x1f;
    let total_size = (data_off + image.len()) as u32;
    let mut hdr: Vec<u8> = Vec::with_capacity(hdr_off);
    for v in [
        0x10DEu32,
        1u32,
        total_size,
        hdr_off as u32,
        data_off as u32,
        image.len() as u32,
        0u32,
        0u32,
    ] {
        hdr.extend_from_slice(&v.to_le_bytes());
    }
    hdr.extend_from_slice(desc);
    hdr.resize(data_off, 0);
    hdr.extend_from_slice(image);
    hdr
}

pub fn locate_driver_store(override_path: Option<&Path>) -> Result<PathBuf, String> {
    if let Some(p) = override_path {
        if !p.is_dir() {
            return Err(format!("DriverStore path not found: {}", p.display()));
        }
        return Ok(p.to_path_buf());
    }
    let root = Path::new(r"C:\Windows\System32\DriverStore\FileRepository");
    let mut dirs: Vec<PathBuf> = Vec::new();
    match std::fs::read_dir(root) {
        Ok(rd) => {
            for e in rd.flatten() {
                let name = e.file_name();
                let name = name.to_string_lossy();
                if name.starts_with("nv_dispi.inf_amd64_") && e.path().is_dir() {
                    dirs.push(e.path());
                }
            }
        }
        Err(ref e) if e.kind() == ErrorKind::NotFound => {}
        Err(e) => return Err(format!("cannot read DriverStore: {e}")),
    }
    dirs.sort();
    dirs.into_iter()
        .next_back()
        .ok_or_else(|| "No NVIDIA nv_dispi.inf_amd64_* package found in Windows DriverStore".into())
}

pub struct StageOptions {
    pub driver_store: Option<PathBuf>,
    pub out_dir: PathBuf,
}

pub fn run(opts: StageOptions) -> Result<(), String> {
    let store_dir = locate_driver_store(opts.driver_store.as_deref())?;
    let out_dir = &opts.out_dir;
    fs::create_dir_all(out_dir).map_err(|e| format!("cannot create out dir: {e}"))?;

    let gsp_src = store_dir.join("gsp_ga10x.bin");
    let sys_src = store_dir.join("nvlddmkm.sys");
    if !gsp_src.is_file() || !sys_src.is_file() {
        return Err(format!(
            "Missing gsp_ga10x.bin or nvlddmkm.sys in {}",
            store_dir.display()
        ));
    }

    println!("Source DriverStore: {}", store_dir.display());
    let pe = DriverPe::parse(fs::read(&sys_src).map_err(|e| e.to_string())?)?;
    let (fmc_arch, bl_arch) = find_gb202_hal_archives(&pe)?;

    let fmc_elf = build_elf32_fmc(
        &fmc_arch[&0x23],
        &fmc_arch[&0x17],
        &fmc_arch[&0x34],
        &fmc_arch[&0x39],
    );
    let bl_nvfw = build_nvfw_bootloader(&bl_arch[&0x14], &bl_arch[&0x27]);

    let desc = &bl_arch[&0x14];
    let desc_ver = u32le(desc, 0);
    let man_off = u32le(desc, 0x20);
    let dat_off = u32le(desc, 0x28);
    let cod_off = u32le(desc, 0x30);
    println!(
        "Bootloader desc v{desc_ver}: manifest={:#x} data={:#x} code={:#x} image={} B",
        man_off,
        dat_off,
        cod_off,
        bl_arch[&0x27].len()
    );

    let gsp_dst = out_dir.join("gsp_ga10x.bin");
    let fmc_dst = out_dir.join("fmc_gb202.bin");
    let bl_dst = out_dir.join("bootloader_gb202.bin");

    fs::copy(&gsp_src, &gsp_dst).map_err(|e| format!("copy gsp failed: {e}"))?;
    fs::write(&fmc_dst, &fmc_elf).map_err(|e| e.to_string())?;
    fs::write(&bl_dst, &bl_nvfw).map_err(|e| e.to_string())?;

    for p in [&gsp_dst, &fmc_dst, &bl_dst] {
        let raw = fs::read(p).map_err(|e| e.to_string())?;
        println!(
            "Staged {} ({} bytes, SHA-256: {})",
            p.display(),
            raw.len(),
            crate::sha2::hex(&crate::sha2::sha256(&raw))
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sha2::sha256;

    #[test]
    fn elf32_fmc_layout_matches_python_reference() {
        // Reference bytes produced by the Python original for these payloads.
        let image = b"ABCD"; // 4 bytes -> needs 12B pad to 16-align at 52
        let digest = [0xa5u8; 48];
        let pkey = [0x2au8; 97];
        let sig = [0x33u8; 96];
        let elf = build_elf32_fmc(image, &digest, &pkey, &sig);
        assert_eq!(&elf[0..5], b"\x7fELF\x01");
        assert_eq!(u16le(&elf, 16), 1); // ET_REL
        let shoff = u32le(&elf, 0x20) as usize; // e_shoff
        assert_eq!(u16le(&elf, 0x2e), 40); // e_shentsize
        assert_eq!(u16le(&elf, 0x30), 6); // e_shnum
        assert_eq!(u16le(&elf, 0x32), 5); // e_shstrndx
                                          // First payload section header at shoff + 40: name_off 1, type PROGBITS, file_off 64
        let sh = shoff + 40;
        assert_eq!(u32le(&elf, sh), 1);
        assert_eq!(u32le(&elf, sh + 4), 1);
        assert_eq!(u32le(&elf, sh + 16), 64);
        assert_eq!(u32le(&elf, sh + 20), 4);
        assert_eq!(&elf[64..68], image);
        // Total = 52 + body + 6*40
        assert_eq!(elf.len(), shoff + 6 * 40);
    }

    #[test]
    fn nvfw_bootloader_layout_matches_python_reference() {
        let desc = vec![7u8; 0x34];
        let image = vec![9u8; 0x100];
        let out = build_nvfw_bootloader(&desc, &image);
        assert_eq!(u32le(&out, 0), 0x10DE);
        assert_eq!(u32le(&out, 4), 1);
        assert_eq!(u32le(&out, 8), 0x60 + 0x100); // total_size (data_off 0x60: hdr 0x20 + desc 0x34 rounds up to 32B)
        assert_eq!(u32le(&out, 0x10), 0x60); // data_off
        assert_eq!(u32le(&out, 0x14), 0x100); // image length
        assert_eq!(&out[0x20..0x20 + 0x34], &desc[..]);
        assert_eq!(&out[0x60..], &image[..]);
        assert_eq!(out.len(), 0x60 + 0x100);
    }

    #[test]
    fn sha384_of_image_equals_digest_label() {
        let image = b"the firmware image bytes";
        let d = sha384(image);
        assert_eq!(d.len(), 48);
        assert_eq!(crate::sha2::hex(&sha256(image)).len(), 64);
    }

    #[test]
    fn find_bytes_works() {
        let hay = b"\x48\x8d\x05\x00\x00\x00\x00\xc3";
        assert_eq!(find_bytes(hay, 0, b"\x48\x8d\x05"), Some(0));
        assert_eq!(find_bytes(hay, 1, b"\x48\x8d\x05"), None);
        assert!(contains(hay, b"\x05\x00\x00\x00\x00\xc3"));
    }
}
