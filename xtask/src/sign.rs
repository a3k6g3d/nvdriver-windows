// SPDX-License-Identifier: MIT
// Copyright (c) 2026 nvdriver-windows contributors
//
// Port of tools/test_sign.ps1: sign one file with a code-signing
// certificate in the current user's "My" store, creating it when absent.

use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Command;

const LOCAL_SUBJECT: &str = "CN=nvdriver-windows Local Test Signing";

/// Run a PowerShell script and return its stdout.
pub fn run_ps(script: &str) -> Result<String, String> {
    // Write to a temp .ps1 (avoid quoting hell on the command line). The
    // file must be unique per invocation: concurrent xtask runs sharing one
    // fixed name would overwrite each other's script mid-flight. create_new
    // fails if the name exists, so retry with a distinct suffix.
    let dir = std::env::temp_dir();
    let stamp = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.subsec_nanos())
        .unwrap_or(0);
    let pid = std::process::id();
    let mut tmp = dir.join(format!("nvdriver_xtask_sign_{pid}_{stamp}.ps1"));
    for attempt in 0..16u32 {
        match fs::File::options().create_new(true).write(true).open(&tmp) {
            Ok(mut f) => {
                f.write_all(script.as_bytes())
                    .and_then(|_| f.flush())
                    .map_err(|e| format!("cannot write temp script: {e}"))?;
                break;
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists && attempt < 15 => {
                tmp = dir.join(format!("nvdriver_xtask_sign_{pid}_{stamp}{attempt}.ps1"));
            }
            Err(e) => return Err(format!("cannot write temp script: {e}")),
        }
    }
    let out = Command::new("powershell.exe")
        .args(["-NoProfile", "-ExecutionPolicy", "Bypass", "-File"])
        .arg(&tmp)
        .output()
        .map_err(|e| {
            let _ = fs::remove_file(&tmp);
            format!("powershell failed to start: {e}")
        })?;
    let _ = fs::remove_file(&tmp);
    let stdout = String::from_utf8_lossy(&out.stdout).to_string();
    let stderr = String::from_utf8_lossy(&out.stderr).to_string();
    if !out.status.success() {
        return Err(format!(
            "powershell script exited with {:?}: {}",
            out.status.code(),
            stderr.trim()
        ));
    }
    Ok(stdout)
}
/// Recursive first-match under a directory tree, alphabetical order (same
/// enumeration order as .NET); `pick_last` mirrors Sort-Object | Select -Last.
fn walk_files(dir: &Path, depth: u32, out: &mut Vec<PathBuf>) {
    if depth == 0 || !dir.try_exists().unwrap_or(false) {
        return;
    }
    let mut entries: Vec<_> = fs::read_dir(dir)
        .ok()
        .map(|rd| rd.filter_map(|e| e.ok()).collect())
        .unwrap_or_default();
    entries.sort_by_key(|e| e.file_name());
    for e in &entries {
        let p = e.path();
        if p.is_file() {
            out.push(p);
        }
    }
    for e in &entries {
        let p = e.path();
        if p.is_dir() {
            walk_files(&p, depth - 1, out);
        }
    }
}

/// signtool.exe under C:\Program Files (x86)\Windows Kits\10\bin\*\x64,
/// sorted, last (newest) first — mirrors test_sign.ps1's selection.
pub fn find_signtool() -> Option<PathBuf> {
    let root = Path::new(r"C:\Program Files (x86)\Windows Kits\10\bin");
    let mut all = Vec::new();
    walk_files(root, 6, &mut all);
    let mut hits: Vec<PathBuf> = all
        .into_iter()
        .filter(|p| {
            p.file_name().map(|n| n == "signtool.exe").unwrap_or(false)
                && p.parent()
                    .and_then(|x| x.file_name())
                    .map(|x| x.to_string_lossy().eq_ignore_ascii_case("x64"))
                    .unwrap_or(false)
        })
        .collect();
    hits.sort();
    hits.pop()
}

/// Find-or-create the CurrentUser code-signing cert; returns its thumbprint.
fn ensure_local_cert() -> Result<String, String> {
    let script = format!(
        "$ErrorActionPreference='Stop';
$c=Get-ChildItem Cert:\\CurrentUser\\My |
  Where-Object {{ $_.Subject -eq '{LOCAL_SUBJECT}' }} | Select-Object -First 1;
if(-not $c){{
  $c=New-SelfSignedCertificate -Type CodeSigningCert -Subject '{LOCAL_SUBJECT}' `
    -NotAfter (Get-Date).AddYears(2) -CertStoreLocation Cert:\\CurrentUser\\My
}}
Write-Output $c.Thumbprint
"
    );
    let out = run_ps(&script)?;
    out.lines()
        .rev()
        .find(|l| l.len() >= 8 && l.chars().all(|c| c.is_ascii_hexdigit()))
        .map(|l| l.trim().to_string())
        .ok_or_else(|| "could not determine certificate thumbprint".to_string())
}

pub fn run(sys_path: &Path) -> Result<(), String> {
    if !sys_path.try_exists().map_err(|e| e.to_string())? {
        return Err(format!("missing kernel module: {}", sys_path.display()));
    }
    let signtool = find_signtool().ok_or(
        "signtool.exe not found under C:\\Program Files (x86)\\Windows Kits\\10\\bin\\*\\x64",
    )?;
    let thumb = ensure_local_cert()?;
    println!("Signing {sys_path:?} with {LOCAL_SUBJECT} ({thumb})");
    let status = Command::new(&signtool)
        .args(["sign", "/v", "/fd", "SHA256", "/sha1", &thumb])
        .arg(sys_path)
        .status()
        .map_err(|e| format!("signtool failed to start: {e}"))?;
    if !status.success() {
        return Err(format!("signtool exited with {:?}", status.code()));
    }
    println!("Signed: {}", sys_path.display());
    Ok(())
}
