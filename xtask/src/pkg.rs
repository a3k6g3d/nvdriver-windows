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
    let mut txt = content.replace(
        "nvdriver_wddm.sys = 1",
        "nvdriver_wddm.sys = 1\r\nnvcubins.bin = 1",
    );
    txt = txt.replace(
        "nvdriver_wddm.sys\r\n",
        "nvdriver_wddm.sys\r\nnvcubins.bin\r\n",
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
        let marker = "(HKR,, OpenGLVersion,";
        if let Some(pos) = txt.find(marker) {
            let eol = txt[pos..]
                .find("\r\n")
                .map(|i| pos + i)
                .unwrap_or(txt.len());
            let rest = txt[eol + 2..].to_string();
            txt = format!(
                "{}\r\nHKR,, UserModeDriverCompiler,            0x00000000, \"{}\"\r\n{}",
                &txt[..eol],
                nvd3d12scx.display(),
                rest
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
        let status = Command::new(&inf2cat)
            .arg("/driver:")
            .arg(&opts.out_dir)
            .arg("/os:10_VB_X64")
            .arg("/verbose")
            .status()
            .map_err(|e| format!("inf2cat failed to start: {e}"))?;
        if !status.success() {
            println!(
                "inf2cat exited with success: false (code {:?})",
                status.code()
            );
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
$c=Get-Certificate -CertStoreLocation Cert:\\LocalMachine\\My |
  Where-Object {{ $_.Subject -eq '{CERT_SUBJECT}' }} | Select-Object -First 1;
if(-not $c){{
  Write-Output 'CERTCREATED';
  $c=New-SelfSignedCertificate -Type CodeSigningCert -Subject '{CERT_SUBJECT}' `
    -CertStoreLocation Cert:\\LocalMachine\\My -KeyExportPolicy Exportable
}}
$cer=Join-Path '{out}' 'nvdriver_wddm_test.cer';
Export-Certificate -Cert $c -FilePath $cer | Out-Null;
$st='{st}';
$s='{s}';
$cat='{cat}';
& $st sign /v /fd SHA256 /sm /s My /sha1 $c.Thumbprint $s | Out-Null;
if(-not $? -and $LASTEXITCODE -ne 0){{throw 'signtool failed for '+$s}}
if(Test-Path $cat){{
  & $st sign /v /fd SHA256 /sm /s My /sha1 $c.Thumbprint $cat | Out-Null;
  if(-not $? -and $LASTEXITCODE -ne 0){{throw 'signtool failed for '+$cat}}
}}
Write-Output ('THUMB '+$c.Thumbprint)
",
            out = opts.out_dir.display(),
            st = signtool.display(),
            s = out_sys.display(),
            cat = cat.display()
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
