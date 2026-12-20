// SPDX-License-Identifier: MIT
// Copyright (c) 2026 nvdriver-windows contributors
//
// Port of tools/package_driver.ps1: stages the kernel module plus the INF
// into an output directory, optionally stages host UMD data (nvcubins.bin)
// with the INF patches the PowerShell script applied, runs inf2cat, and
// optionally signs with the test certificate in the computer's "My" store.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use crate::build;
use crate::sha2;
use crate::sign;
use crate::util;

const CERT_SUBJECT: &str = "CN=nvdriver-windows Test Signing";

pub struct PackageOptions {
    pub out_dir: PathBuf,
    pub sign: bool,
    pub stage_host_umd_data: bool,
}

fn exists(p: &Path) -> bool {
    p.try_exists().unwrap_or(false)
}

/// Embed a path in a PowerShell single-quoted literal string: the only
/// escape needed is doubling every apostrophe (' -> '').
fn ps_single_quoted(p: &Path) -> String {
    format!("'{}'", p.display().to_string().replace('\'', "''"))
}

/// Depth-capped recursive first-match walk (mirrors Get-ChildItem -Recurse
/// -Filter | Select-Object -First 1: enumeration is alphabetical, the same
/// order .NET uses, so the same file is picked).
fn find_file(dir: &Path, name: &str, depth: u32) -> Option<PathBuf> {
    if depth == 0 || !exists(dir) {
        return None;
    }
    let mut entries: Vec<_> = fs::read_dir(dir).ok()?.filter_map(|e| e.ok()).collect();
    entries.sort_by_key(|e| e.file_name());
    for e in &entries {
        let p = e.path();
        if p.is_file() && e.file_name() == name {
            return Some(p);
        }
    }
    for e in &entries {
        let p = e.path();
        if p.is_dir() {
            if let Some(hit) = find_file(&p, name, depth - 1) {
                return Some(hit);
            }
        }
    }
    None
}

fn find_inf2cat() -> Option<PathBuf> {
    find_file(
        Path::new(r"C:\Program Files (x86)\Windows Kits\10\bin"),
        "inf2cat.exe",
        6,
    )
}

fn find_signtool() -> Option<PathBuf> {
    find_file(
        Path::new(r"C:\Program Files (x86)\Windows Kits\10\bin"),
        "signtool.exe",
        6,
    )
}

/// The nvcubins.bin INF patches from package_driver.ps1, one-for-one with
/// the PowerShell `-replace` operators (single-line semantics: `$1` stops at
/// the line end, `r`n` is a literal CRLF, the tail is dropped).
fn patch_inf_for_umd(content: &str, host_umd_dir: &Path) -> String {
    // The INF is LF in the git index and CRLF in working copies with
    // autocrlf: match whichever line endings the checked-out file uses.
    let eol = if content.contains("\r\n") {
        "\r\n"
    } else {
        "\n"
    };
    let mut txt = content.replace(
        "nvdriver_wddm.sys = 1",
        &format!("nvdriver_wddm.sys = 1{eol}nvcubins.bin = 1"),
    );
    txt = txt.replace(
        &format!("nvdriver_wddm.sys{eol}"),
        &format!("nvdriver_wddm.sys{eol}nvcubins.bin{eol}"),
    );

    let nvldumdx = host_umd_dir.join("nvldumdx.dll");
    if exists(&nvldumdx) {
        let rep = format!("\"{p}\",\"{p}\",\"{p}\",\"{p}\"", p = nvldumdx.display());
        txt = txt.replace(
            "\"nvwgf2umx.dll\",\"nvwgf2umx.dll\",\"nvwgf2umx.dll\",\"nvwgf2umx.dll\"",
            &rep,
        );
        txt = txt.replace(
            "\"nvwgf2umx\",\"nvwgf2umx\",\"nvwgf2umx\",\"nvwgf2umx\"",
            &rep,
        );
    }
    let nvoglv64 = host_umd_dir.join("nvoglv64.dll");
    if exists(&nvoglv64) {
        txt = txt.replace("\"nvoglv64.dll\"", &format!("\"{}\"", nvoglv64.display()));
    }
    let nvd3d12scx = host_umd_dir.join("nvd3d12scx.dll");
    if exists(&nvd3d12scx) {
        let marker = "HKR,, OpenGLVersion,";
        if let Some(pos) = txt.find(marker) {
            let eol_len = eol.len();
            let eol_pos = txt[pos..].find(eol).map(|i| pos + i).unwrap_or(txt.len());
            let rest = txt[eol_pos + eol_len..].to_string();
            txt = format!(
                "{head}{eol}HKR,, UserModeDriverCompiler,            0x00000000, \"{dll}\"{eol}{rest}",
                head = &txt[..eol_pos],
                dll = nvd3d12scx.display(),
            );
        }
    }
    txt
}

pub fn run(opts: &PackageOptions) -> Result<(), String> {
    let root = util::repo_root()?;
    let sys = root.join("target/wddm/nvdriver_wddm.sys");
    let inf_src = root.join("packaging/inf/nvdriver_wddm.inf");
    if !exists(&sys) {
        return Err(format!(
            "missing kernel module: {} (run cargo xtask build first)",
            sys.display()
        ));
    }
    if !exists(&inf_src) {
        return Err(format!("missing INF: {}", inf_src.display()));
    }
    fs::create_dir_all(&opts.out_dir).map_err(|e| e.to_string())?;
    let out_sys = opts.out_dir.join("nvdriver_wddm.sys");
    let out_inf = opts.out_dir.join("nvdriver_wddm.inf");
    fs::copy(&sys, &out_sys).map_err(|e| e.to_string())?;
    fs::copy(&inf_src, &out_inf).map_err(|e| e.to_string())?;
    println!("Staged {} and {}", out_sys.display(), out_inf.display());

    if opts.stage_host_umd_data {
        let store = crate::firmware::locate_driver_store(None)?;
        let host_cubins = store.join("nvcubins.bin");
        if exists(&host_cubins) {
            let host_umd_dir = host_cubins.parent().unwrap();
            fs::copy(&host_cubins, opts.out_dir.join("nvcubins.bin")).map_err(|e| e.to_string())?;
            let content = fs::read_to_string(&out_inf).map_err(|e| e.to_string())?;
            let patched = patch_inf_for_umd(&content, host_umd_dir);
            fs::write(&out_inf, patched).map_err(|e| e.to_string())?;
            println!(
                "Staged host UMD companion data & DriverStore loader paths from {} (gitignored target/package only)",
                host_umd_dir.display()
            );
        }
    } else {
        let stale = opts.out_dir.join("nvcubins.bin");
        if exists(&stale) {
            fs::remove_file(&stale).map_err(|e| e.to_string())?;
        }
    }

    println!("Staged clean-room package in {}", opts.out_dir.display());
    let bytes = fs::read(&out_sys).map_err(|e| e.to_string())?;
    println!(
        "Staged nvdriver_wddm.sys: {} bytes, SHA-256 {}",
        bytes.len(),
        sha2::hex(&sha2::sha256(&bytes))
    );

    if let Some(inf2cat) = find_inf2cat() {
        println!("Running inf2cat: {}", inf2cat.display());
        // inf2cat wants "/driver:<dir>" as ONE argument: two separate args
        // make it parse an empty /driver: and the path as a stray option.
        let driver_arg = format!("/driver:{}", opts.out_dir.display());
        let status = Command::new(&inf2cat)
            .arg(&driver_arg)
            .arg("/os:10_VB_X64")
            .arg("/verbose")
            .status()
            .map_err(|e| format!("inf2cat failed to start: {e}"))?;
        if !status.success() {
            return Err(format!(
                "inf2cat failed (exit {:?}) for {}",
                status.code(),
                opts.out_dir.display()
            ));
        }
    } else {
        println!("inf2cat.exe not found under Windows Kits; skipping catalog generation");
    }

    if opts.sign {
        let signtool =
            find_signtool().ok_or("signtool.exe not found under Windows Kits\\10\\bin")?;
        let cat = opts.out_dir.join("nvdriver_wddm.cat");
        let ps = format!(
            "$ErrorActionPreference='Stop';
$c=Get-ChildItem Cert:\\LocalMachine\\My |
  Where-Object {{ $_.Subject -eq '{CERT_SUBJECT}' }} | Select-Object -First 1;
if(-not $c){{
  Write-Output 'CERTCREATED';
  $c=New-SelfSignedCertificate -Type CodeSigningCert -Subject '{CERT_SUBJECT}' `
    -CertStoreLocation Cert:\\LocalMachine\\My -KeyExportPolicy Exportable
}}
$cer=Join-Path {out_q} 'nvdriver_wddm_test.cer';
Export-Certificate -Cert $c -FilePath $cer | Out-Null;
$st={st_q};
$s={s_q};
$cat={cat_q};
& $st sign /v /fd SHA256 /sm /s My /sha1 $c.Thumbprint $s | Out-Null;
if(-not $? -and $LASTEXITCODE -ne 0){{throw 'signtool failed for '+$s}}
if(Test-Path $cat){{
  & $st sign /v /fd SHA256 /sm /s My /sha1 $c.Thumbprint $cat | Out-Null;
  if(-not $? -and $LASTEXITCODE -ne 0){{throw 'signtool failed for '+$cat}}
}}
Write-Output ('THUMB '+$c.Thumbprint)
",
            out_q = ps_single_quoted(&opts.out_dir),
            st_q = ps_single_quoted(&signtool),
            s_q = ps_single_quoted(&out_sys),
            cat_q = ps_single_quoted(&cat)
        );
        let out = sign::run_ps(&ps)?;
        for line in out.lines() {
            if line.trim() == "CERTCREATED" {
                println!("Created self-signed test certificate: {CERT_SUBJECT}");
            } else if let Some(thumb) = line.strip_prefix("THUMB ") {
                let trimmed = thumb.trim();
                println!("Signed with certificate: {CERT_SUBJECT} ({trimmed})");
            }
        }
        println!(
            "Exported test certificate: {}",
            opts.out_dir.join("nvdriver_wddm_test.cer").display()
        );
        build::report(&out_sys)?;
    }

    println!("Package output: {}", opts.out_dir.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_host_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("nvdrv_pkg_test_{tag}"));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// P1-4 regression: the nvcubins.bin CopyFiles patch must apply on both
    /// CRLF working copies and LF checkouts (the INF is LF in the git index).
    #[test]
    fn patch_inf_crlf_and_lf() {
        for (eol, tag) in [("\r\n", "crlf"), ("\n", "lf")] {
            let host = temp_host_dir(tag);
            let inf = format!(
                "[SourceDisksFiles]{eol}nvdriver_wddm.sys = 1{eol}\n\
                 [NvDriver_KMD_CopyFiles]{eol}nvdriver_wddm.sys{eol}\n\
                 HKR,, OpenGLVersion,                     0x00010001, 0x00001000{eol}",
            );
            let patched = patch_inf_for_umd(&inf, &host);
            assert!(
                patched.contains(&format!("nvdriver_wddm.sys = 1{eol}nvcubins.bin = 1")),
                "SourceDisksFiles patch missing for {tag}"
            );
            assert!(
                patched.contains(&format!("nvdriver_wddm.sys{eol}nvcubins.bin{eol}")),
                "CopyFiles patch missing for {tag}"
            );
            fs::remove_dir_all(&host).unwrap();
        }
    }

    /// P2-7 regression: the UserModeDriverCompiler marker must match the
    /// real INF line (no opening paren) and insert the compiler line after it.
    #[test]
    fn patch_inf_compiler_marker_with_real_inf_line() {
        let host = temp_host_dir("marker");
        fs::write(host.join("nvd3d12scx.dll"), b"x").unwrap();
        let inf = "HKR,, OpenGLVersion,                     0x00010001, 0x00001000\n";
        let patched = patch_inf_for_umd(inf, &host);
        assert!(patched.contains("UserModeDriverCompiler"));
        assert!(patched.contains("nvd3d12scx.dll"));
        assert!(patched.starts_with("HKR,, OpenGLVersion,"));
        fs::remove_dir_all(&host).unwrap();
    }

    /// P2-8 regression: apostrophes doubled for PowerShell single-quoted strings.
    #[test]
    fn ps_quoting_apostrophe() {
        let p = PathBuf::from(r"C:\tmp\it's dir");
        assert_eq!(ps_single_quoted(&p), r"'C:\tmp\it''s dir'");
    }
}
