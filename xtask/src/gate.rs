//! Kernel-module gate — the Rust port of `tools/check_kernel_module.py`
//! (PE checks + disassembly audit + JSON report) using `pe64` and a
//! subprocess `llvm-objdump -d --no-show-raw-insn`.

use crate::json;
use crate::pe64::PeImage;

pub const MAX_STACK: u64 = 1024;

pub const ALLOWED_KERNEL_DLLS: [&str; 8] = [
    "cng.sys",
    "dxgkrnl.sys",
    "fltmgr.sys",
    "hal.dll",
    "ksecdd.sys",
    "netio.sys",
    "ntoskrnl.exe",
    "wdmsec.sys",
];

pub const IMAGE_FILE_DYNAMIC_BASE: u16 = 0x0040;
pub const IMAGE_FILE_HIGH_ENTROPY_VA: u16 = 0x0020;
pub const IMAGE_FILE_NX_COMPAT: u16 = 0x0100;
pub const IMAGE_FILE_FORCE_INTEGRITY: u16 = 0x0080;

pub struct GateResult {
    pub report_json: String,
    pub passed: bool,
}

fn is_hex_digit(c: u8) -> bool {
    c.is_ascii_hexdigit()
}

fn parse_int(s: &str) -> Option<u64> {
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        let mut v: u64 = 0;
        for c in hex.bytes() {
            match c {
                b'0'..=b'9' => v = v * 16 + (c - b'0') as u64,
                b'a'..=b'f' => v = v * 16 + (c - b'a' + 10) as u64,
                b'A'..=b'F' => v = v * 16 + (c - b'A' + 10) as u64,
                _ => return None,
            }
        }
        Some(v)
    } else {
        s.parse::<u64>().ok()
    }
}

/// `subq $0x410,%rsp` / `sub rsp, 0x410` style frame allocations.
/// Faithful port of Python `STACK_SUB_RE` (case-sensitive):
/// `\bsubq?\s+(?:\$(0x[0-9a-fA-F]+|\d+),\s*%rsp|rsp,\s*(0x[0-9a-fA-F]+|\d+))\b`
/// — first (leftmost) match only, like `re.search`.
fn stack_sub_amount(line: &str) -> Option<u64> {
    let bytes = line.as_bytes();
    let len = bytes.len();
    let mut pos = 0usize;
    loop {
        let found = line[pos..]
            .find("subq")
            .or_else(|| line[pos..].find("sub"))
            .map(|rel| pos + rel)?;
        // word boundary before: previous char must not be [0-9A-Za-z_]
        if found > 0 && is_word_byte(bytes[found - 1]) {
            pos = found + 1;
            continue;
        }
        let kw_end = if bytes[found + 3] == b'q' {
            found + 4
        } else {
            found + 3
        };
        // word boundary after the keyword: next char must not be [0-9A-Za-z_]
        if kw_end < len && is_word_byte(bytes[kw_end]) {
            pos = found + 1;
            continue;
        }
        // one-or-more whitespace after the keyword (\s+)
        let mut i = kw_end;
        let ws_start = i;
        while i < len && (bytes[i] as char).is_whitespace() {
            i += 1;
        }
        if i == ws_start {
            pos = found + 1;
            continue;
        }
        // AT&T form: $(0xhex|dec) , \s* %rsp
        if bytes[i] == b'$' {
            let imm_start = i + 1;
            if let Some(imm_end) = scan_number(bytes, imm_start) {
                let mut j = imm_end;
                if j < len && bytes[j] == b',' {
                    j += 1;
                    while j < len && (bytes[j] as char).is_whitespace() {
                        j += 1;
                    }
                    if line[j..].starts_with("%rsp") {
                        j += 4;
                        // trailing \b: next char must not be [0-9A-Za-z_]
                        if j >= len || !is_word_byte(bytes[j]) {
                            return parse_int(&line[imm_start..imm_end]);
                        }
                    }
                }
            }
        } else if line[i..].starts_with("rsp") {
            // Intel form: rsp , \s* (0xhex|dec)
            let mut j = i + 3;
            if j < len && is_word_byte(bytes[j]) {
                pos = found + 1;
                continue;
            }
            if bytes[j] == b',' {
                j += 1;
                while j < len && (bytes[j] as char).is_whitespace() {
                    j += 1;
                }
                if let Some(imm_end) = scan_number(bytes, j) {
                    // trailing \b
                    if imm_end >= len || !is_word_byte(bytes[imm_end]) {
                        return parse_int(&line[j..imm_end]);
                    }
                }
            }
        }
        pos = found + 1;
    }
}

/// Scan `0x` + hex digits, or plain decimal digits; returns the end index.
fn scan_number(bytes: &[u8], start: usize) -> Option<usize> {
    if bytes[start..].starts_with(b"0x") || bytes[start..].starts_with(b"0X") {
        let mut i = start + 2;
        let digits_start = i;
        while i < bytes.len() && is_hex_digit(bytes[i]) {
            i += 1;
        }
        if i > digits_start {
            return Some(i);
        }
        return None;
    }
    let mut i = start;
    let digits_start = i;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        i += 1;
    }
    if i > digits_start {
        Some(i)
    } else {
        None
    }
}

fn is_word_byte(b: u8) -> bool {
    matches!(b, b'0'..=b'9' | b'a'..=b'z' | b'A'..=b'Z' | b'_')
}

/// Faithful port of Python `FORBIDDEN_FP_EXT_RE` (case-insensitive):
/// `\b(?:ymm\d+|zmm\d+|mm[0-7]|st\(\d+\)|fld|fstp?|fadd|fsub|fmul|fdiv|fxsave|fxrstor|xsave|xrstor`
/// `\b|vmov\w+|vpxor\w*|vxor\w+|addss|addsd|subss|subsd|mulss|mulsd|divss|divsd|cvtsi2ss|cvtsi2sd|_fltused)\b`
/// — bare `xmm` and `movaps`/`movdqa` are NOT forbidden (the Python pattern
/// matches no such form), and `vmov\w+`/`vxor\w+` accept trailing word
/// characters (`vmovdqu`, `vxorps`...) while `vpxor\w*` allows zero.
fn simd_mention(line: &str) -> bool {
    let lower = line.to_lowercase();
    let bytes = lower.as_bytes();
    let len = bytes.len();
    let mut hit = false;
    // Digit-register forms with a trailing \b: ymm\d+, zmm\d+
    for kw in ["ymm", "zmm"] {
        let mut from = 0;
        while let Some(rel) = lower[from..].find(kw) {
            let at = from + rel;
            if at == 0 || !is_word_byte(bytes[at - 1]) {
                let mut i = at + kw.len();
                let digits = i;
                while i < len && bytes[i].is_ascii_digit() {
                    i += 1;
                }
                if i > digits && (i >= len || !is_word_byte(bytes[i])) {
                    hit = true;
                }
            }
            from = at + 1;
        }
    }
    // mm[0-7] with trailing \b
    {
        let mut from = 0;
        while let Some(rel) = lower[from..].find("mm") {
            let at = from + rel;
            if at == 0 || !is_word_byte(bytes[at - 1]) {
                if at + 2 < len && matches!(bytes[at + 2], b'0'..=b'7') {
                    let i = at + 3;
                    if i >= len || !is_word_byte(bytes[i]) {
                        hit = true;
                    }
                }
            }
            from = at + 1;
        }
    }
    // st\(\d+\) with trailing \b
    {
        let mut from = 0;
        while let Some(rel) = lower[from..].find("st(") {
            let at = from + rel;
            if at == 0 || !is_word_byte(bytes[at - 1]) {
                let mut i = at + 3;
                let digits = i;
                while i < len && bytes[i].is_ascii_digit() {
                    i += 1;
                }
                if i > digits && i < len && bytes[i] == b')' {
                    i += 1;
                    if i >= len || !is_word_byte(bytes[i]) {
                        hit = true;
                    }
                }
            }
            from = at + 1;
        }
    }
    // Fixed keywords with trailing \b. Longer-first so `fstp` beats `fst`
    // (`fstp?`): `fst` inside `fstp` fails its own \b check anyway.
    const FIXED: [&str; 22] = [
        "fxsave", "fxrstor", "cvtsi2ss", "cvtsi2sd", "_fltused", "xrstor", "xsave", "addss",
        "addsd", "subss", "subsd", "mulss", "mulsd", "divss", "divsd", "fstp", "fld", "fst",
        "fadd", "fsub", "fmul", "fdiv",
    ];
    for kw in FIXED {
        let mut from = 0;
        while let Some(rel) = lower[from..].find(kw) {
            let at = from + rel;
            if at == 0 || !is_word_byte(bytes[at - 1]) {
                let i = at + kw.len();
                if i >= len || !is_word_byte(bytes[i]) {
                    hit = true;
                }
            }
            from = at + 1;
        }
    }
    // Word-suffix forms: vmov\w+ (at least 1), vxor\w+ (at least 1),
    // vpxor\w* (zero or more); \w consumes to the word end so the
    // trailing \b is automatic.
    for (kw, min_extra) in [("vmov", 1usize), ("vxor", 1usize), ("vpxor", 0usize)] {
        let mut from = 0;
        while let Some(rel) = lower[from..].find(kw) {
            let at = from + rel;
            if at == 0 || !is_word_byte(bytes[at - 1]) {
                let mut i = at + kw.len();
                let extra = i;
                while i < len && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                    i += 1;
                }
                if i - extra >= min_extra {
                    hit = true;
                }
            }
            from = at + 1;
        }
    }
    hit
}

/// Audit of llvm-objdump output for the kernel hygiene rules (faithful
/// port of Python `audit_disassembly`): returns
/// `(errors, largest_stack, simd_hits)` — errors are ordered `__chkstk`
/// first, then stack frames, then the one SIMD summary at the end,
/// exactly as the Python gate builds them.
pub fn audit_disasm(text: &str) -> (Vec<String>, u64, Vec<String>) {
    let mut errors: Vec<String> = Vec::new();
    let mut largest_stack: u64 = 0;
    let mut simd_hits: Vec<String> = Vec::new();
    let mut current_fn = "<entry>".to_string();
    for raw in text.lines() {
        let line = raw.trim();
        // function header lines like `0000000140001000 <DriverEntry>:`
        // (Python keeps the WHOLE header line as current_fn)
        if line.ends_with(':') && line.contains('<') && line.contains('>') {
            current_fn = line.to_string();
            continue;
        }
        if line.is_empty() {
            continue;
        }
        // __chkstk anywhere in the disassembly is forbidden (checked first)
        if contains_ci(line, "__chkstk") {
            errors.push(format!(
                "forbidden __chkstk reference in {current_fn}: {line}"
            ));
        }
        if simd_mention(line) {
            simd_hits.push(format!("{current_fn}: {line}"));
        }
        if let Some(v) = stack_sub_amount(line) {
            if v > largest_stack {
                largest_stack = v;
            }
            if v > MAX_STACK {
                errors.push(format!(
                    "stack frame {v} bytes exceeds {MAX_STACK}-byte limit in {current_fn}: {line}"
                ));
            }
        }
    }
    if !simd_hits.is_empty() {
        errors.push(format!(
            "found {} unintended SIMD/x87 instruction(s); first: {}",
            simd_hits.len(),
            simd_hits[0]
        ));
    }
    (errors, largest_stack, simd_hits)
}

/// Case-insensitive ASCII `needle` present in `hay` (port of `CHKSTK_RE`).
fn contains_ci(hay: &str, needle: &str) -> bool {
    hay.to_lowercase().contains(needle)
}

pub fn find_llvm_objdump() -> Option<std::path::PathBuf> {
    if let Ok(dir) = std::env::var("NVDRIVER_LLVM_BIN") {
        let p = std::path::Path::new(&dir).join("llvm-objdump.exe");
        if p.is_file() {
            return Some(p);
        }
    }
    if let Some(path) = std::env::var_os("PATH") {
        for dir in std::env::split_paths(&path) {
            let p = dir.join("llvm-objdump.exe");
            if p.is_file() {
                return Some(p);
            }
        }
    }
    // rustup sysroot fallback: %USERPROFILE%\.rustup\toolchains\1.100.1-...\lib\rustlib\x86_64-pc-windows-msvc\bin
    if let Some(home) = std::env::var_os("USERPROFILE") {
        let tc = std::path::Path::new(&home)
            .join(".rustup/toolchains/1.100.1-x86_64-pc-windows-msvc/lib/rustlib/x86_64-pc-windows-msvc/bin/llvm-objdump.exe");
        if tc.is_file() {
            return Some(tc);
        }
    }
    None
}

pub fn disassemble(sys_path: &std::path::Path) -> Result<String, String> {
    let tool = find_llvm_objdump().ok_or_else(|| {
        "llvm-objdump not found on PATH, NVDRIVER_LLVM_BIN, or the pinned rustup toolchain"
            .to_string()
    })?;
    let out = std::process::Command::new(&tool)
        .args(["-d", "--no-show-raw-insn"])
        .arg(sys_path)
        .output()
        .map_err(|e| format!("failed to run {}: {e}", tool.display()))?;
    if !out.status.success() {
        return Err(format!(
            "llvm-objdump exited with {:?}: {}",
            out.status.code(),
            String::from_utf8_lossy(&out.stderr)
        ));
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

/// The pure audit half of the gate: PE checks + optional disassembly text.
/// Mirrors Python `audit_pe_image(img, disasm=None)` so the unit tests need
/// no real file; `path` is the report's `path` key (Python `str(img.path)`).
pub fn audit_pe_image(img: &PeImage, disasm: Option<&str>, path: Option<&str>) -> GateResult {
    let mut errors: Vec<String> = Vec::new();

    if img.machine != 0x8664 {
        errors.push(format!(
            "expected AMD64 machine 0x8664, got 0x{:x}",
            img.machine
        ));
    }
    if img.subsystem != 1 {
        errors.push(format!(
            "expected IMAGE_SUBSYSTEM_NATIVE (1), got {}",
            img.subsystem
        ));
    }
    if img.entry_rva == 0 {
        errors.push("entry point RVA is 0".into());
    }
    let dc = img.dll_characteristics;
    for (flag, name) in [
        (IMAGE_FILE_DYNAMIC_BASE, "DYNAMIC_BASE"),
        (IMAGE_FILE_HIGH_ENTROPY_VA, "HIGH_ENTROPY_VA"),
        (IMAGE_FILE_NX_COMPAT, "NX_COMPAT"),
        (IMAGE_FILE_FORCE_INTEGRITY, "FORCE_INTEGRITY"),
    ] {
        if dc & flag == 0 {
            errors.push(format!(
                "missing required kernel DllCharacteristics flag: {name}"
            ));
        }
    }
    // import map keyed by ORIGINAL casing (Python keeps img.imports names);
    // the allowlist test is done on the lowercased name
    let mut import_map: std::collections::BTreeMap<String, usize> =
        std::collections::BTreeMap::new();
    for (dll, count) in &img.imports {
        import_map.insert(dll.clone(), *count);
    }
    let mut forbidden: Vec<&String> = import_map
        .keys()
        .filter(|d| !ALLOWED_KERNEL_DLLS.contains(&d.to_lowercase().as_str()))
        .collect();
    forbidden.sort();
    if !forbidden.is_empty() {
        let joined = forbidden
            .iter()
            .map(|s| s.as_str())
            .collect::<Vec<_>>()
            .join(", ");
        errors.push(format!("forbidden non-kernel PE import DLL(s): {joined}"));
    }

    let (disasm_errors, largest_stack, simd_hits) = match disasm {
        Some(text) => audit_disasm(text),
        None => (Vec::new(), 0, Vec::new()),
    };
    errors.extend(disasm_errors);

    let passed = errors.is_empty();
    let mut map = json::Map::new();
    if let Some(p) = path {
        map.insert("path".into(), json::Value::Str(p.to_string()));
    }
    map.insert("bytes".into(), json::Value::Num(img.bytes.len() as i64));
    map.insert(
        "machine".into(),
        json::Value::Str(format!("0x{:04x}", img.machine)),
    );
    map.insert("subsystem".into(), json::Value::Num(img.subsystem as i64));
    map.insert(
        "entry_rva".into(),
        json::Value::Str(format!("0x{:x}", img.entry_rva)),
    );
    map.insert(
        "dll_characteristics".into(),
        json::Value::Str(format!("0x{:04x}", dc)),
    );
    let mut dlls = json::Map::new();
    for (k, v) in &import_map {
        dlls.insert(k.clone(), json::Value::Num(*v as i64));
    }
    map.insert("import_dlls".into(), json::Value::Dict(dlls));
    map.insert(
        "largest_stack".into(),
        json::Value::Num(largest_stack as i64),
    );
    map.insert(
        "simd_instructions".into(),
        json::Value::Num(simd_hits.len() as i64),
    );
    map.insert("passed".into(), json::Value::Bool(passed));
    map.insert(
        "errors".into(),
        json::Value::List(errors.iter().map(|e| json::Value::Str(e.clone())).collect()),
    );
    let report_json = json::dump(&json::Value::Dict(map), 2);

    GateResult {
        report_json,
        passed,
    }
}

pub fn run(sys_path: &std::path::Path) -> Result<GateResult, String> {
    let bytes =
        std::fs::read(sys_path).map_err(|e| format!("cannot read {}: {e}", sys_path.display()))?;
    let img = PeImage::parse(bytes).map_err(|e| e.to_string())?;
    let text = disassemble(sys_path)?;
    // Python str(Path) on Windows keeps backslashes; display() does too
    Ok(audit_pe_image(
        &img,
        Some(&text),
        Some(&sys_path.display().to_string()),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stack_frame_parsing() {
        assert_eq!(stack_sub_amount("subq $0x48,%rsp"), Some(0x48));
        assert_eq!(stack_sub_amount("sub $0x410,%rsp"), Some(0x410));
        assert_eq!(stack_sub_amount("sub rsp, 1040"), Some(1040));
        assert_eq!(stack_sub_amount("addq $0x48,%rsp"), None);
        assert_eq!(stack_sub_amount("subq $0x20,%rbx"), None);
    }

    #[test]
    fn simd_detection() {
        assert!(simd_mention("vmovdqu ymm0,[rcx]"));
        assert!(simd_mention("addsd xmm0,xmm1"));
        // bare xmm and movaps/movdqa are NOT forbidden (Python parity)
        assert!(!simd_mention("movaps xmm0,xmm1"));
        assert!(!simd_mention("mov rax,[rcx+0x10]"));
        assert!(!simd_mention("call qword ptr [rdx+0x10]"));
        assert!(simd_mention("fldl st(0)"));
        // MMX registers mm0-mm7 are forbidden (regression: mm0 was missed)
        assert!(simd_mention("movq mm0,[rcx]"));
        assert!(simd_mention("paddb mm7,mm1"));
        assert!(!simd_mention("mov mm0x,rax"));
    }

    #[test]
    fn audit_counts_clean_disasm() {
        let text = "Disassembly of section .text:\n\n0000000140001000 <nvdrv_entry>:\nsubq $0x48,%rsp\ncall ntoskrnl.exe+0x1234\nret\n";
        let (errors, stack, hits) = audit_disasm(text);
        assert_eq!(stack, 0x48);
        assert_eq!(hits.len(), 0);
        assert!(errors.is_empty());
    }

    #[test]
    fn audit_flags_big_stack_and_chkstk() {
        let text = "subq $0x410,%rsp\ncallq __chkstk\n";
        let (errors, stack, _hits) = audit_disasm(text);
        assert_eq!(stack, 0x410);
        assert_eq!(errors.len(), 2);
        assert!(errors[0].contains("exceeds 1024-byte limit"));
        assert!(errors[1].contains("__chkstk"));
    }

    // ---- ports of tests/kernel-module-gate/test_pe_gate_cases.py ----

    const ALL_FLAGS: u16 = IMAGE_FILE_DYNAMIC_BASE
        | IMAGE_FILE_HIGH_ENTROPY_VA
        | IMAGE_FILE_NX_COMPAT
        | IMAGE_FILE_FORCE_INTEGRITY;

    /// Port of `make_clean_image`: a synthetic 16384-byte image with the
    /// clean-kernel defaults, overridable fields.
    fn clean_image(subsystem: u16, dll_chars: u16, imports: &[(&str, usize)]) -> PeImage {
        PeImage {
            bytes: vec![0u8; 16384],
            machine: 0x8664,
            num_sections: 1,
            entry_rva: 0x1000,
            image_base: 0x140000000,
            subsystem,
            dll_characteristics: dll_chars,
            sections: Vec::new(),
            imports: imports.iter().map(|(d, c)| (d.to_string(), *c)).collect(),
        }
    }

    fn clean_imports() -> Vec<(&'static str, usize)> {
        vec![("ntoskrnl.exe", 42), ("HAL.dll", 1)]
    }

    const CLEAN_DISASM: &str = "Disassembly of section .text:\n\n0000000140001000 <DriverEntry>:\n  subq $0x48, %rsp\n  xorl %eax, %eax\n  addq $0x48, %rsp\n  retq\n";

    #[test]
    fn accepts_clean_kernel_image() {
        let img = clean_image(1, ALL_FLAGS, &clean_imports());
        let res = audit_pe_image(&img, Some(CLEAN_DISASM), Some("synthetic.sys"));
        assert!(res.passed, "report: {}", res.report_json);
        assert!(res.report_json.contains("\"largest_stack\": 72"));
        assert!(res.report_json.contains("\"simd_instructions\": 0"));
    }

    #[test]
    fn rejects_windows_subsystem() {
        let img = clean_image(3, ALL_FLAGS, &clean_imports());
        let res = audit_pe_image(&img, Some(CLEAN_DISASM), Some("synthetic.sys"));
        assert!(!res.passed);
        assert!(res.report_json.contains("IMAGE_SUBSYSTEM_NATIVE"));
    }

    #[test]
    fn rejects_missing_force_integrity() {
        let img = clean_image(1, ALL_FLAGS & !IMAGE_FILE_FORCE_INTEGRITY, &clean_imports());
        let res = audit_pe_image(&img, Some(CLEAN_DISASM), Some("synthetic.sys"));
        assert!(!res.passed);
        assert!(res.report_json.contains("FORCE_INTEGRITY"));
    }

    #[test]
    fn rejects_usermode_import_dll() {
        let img = clean_image(1, ALL_FLAGS, &[("ntoskrnl.exe", 42), ("KERNEL32.dll", 3)]);
        let res = audit_pe_image(&img, Some(CLEAN_DISASM), Some("synthetic.sys"));
        assert!(!res.passed);
        assert!(res.report_json.contains("KERNEL32.dll"));
    }

    #[test]
    fn rejects_oversized_stack_frame() {
        let img = clean_image(1, ALL_FLAGS, &clean_imports());
        let res = audit_pe_image(&img, Some("subq $0x410, %rsp\n"), Some("synthetic.sys"));
        assert!(!res.passed);
        assert!(res.report_json.contains("\"largest_stack\": 1040"));
        assert!(res.report_json.contains("exceeds 1024-byte limit"));
    }

    #[test]
    fn rejects_avx_and_sse_fp_intrinsics() {
        let img = clean_image(1, ALL_FLAGS, &clean_imports());
        let res = audit_pe_image(&img, Some("vmovdqu %ymm0, (%rsp)\n"), Some("synthetic.sys"));
        assert!(!res.passed);
        assert!(res.report_json.contains("\"simd_instructions\": 1"));
        let res = audit_pe_image(&img, Some("addsd %xmm1, %xmm0\n"), Some("synthetic.sys"));
        assert!(!res.passed);
        assert!(res.report_json.contains("\"simd_instructions\": 1"));
    }

    #[test]
    fn rejects_chkstk_call() {
        let img = clean_image(1, ALL_FLAGS, &clean_imports());
        let res = audit_pe_image(
            &img,
            Some("callq 0x140002000 <__chkstk>\n"),
            Some("synthetic.sys"),
        );
        assert!(!res.passed);
        assert!(res.report_json.contains("__chkstk"));
    }
}
