//! Port of `tools/build_sys.ps1`: builds the WDDM kernel binary with the
//! hygiene RUSTFLAGS, copies the cdylib to `.sys`, prints bytes + SHA-256.

use std::path::Path;
use std::process::Command;

use crate::sha2::{hex, sha256};
use crate::util;

const RUSTFLAGS: &str = "-C target-feature=-avx,-avx2,-fma -C link-arg=/DEBUG:NONE";

fn run_cargo_build() -> Result<(), String> {
    let root = util::repo_root()?;
    let mut cmd = Command::new("cargo");
    cmd.current_dir(&root)
        .args(["build", "--release", "--manifest-path"])
        .arg(root.join("kernel-wddm/Cargo.toml"));
    if let Some(extra) = std::env::var_os("RUSTFLAGS") {
        let extra = extra.to_string_lossy().into_owned();
        cmd.env("RUSTFLAGS", format!("{RUSTFLAGS} {extra}"));
    } else {
        cmd.env("RUSTFLAGS", RUSTFLAGS);
    }
    let status = cmd
        .status()
        .map_err(|e| format!("failed to run cargo: {e}"))?;
    if !status.success() {
        return Err(format!(
            "cargo build of the kernel binary failed (exit {:?})",
            status.code()
        ));
    }
    Ok(())
}

/// Build + copy + report. Returns the path of the staged `.sys`.
pub fn run() -> Result<std::path::PathBuf, String> {
    let root = util::repo_root()?;
    run_cargo_build()?;
    let dll = root.join("kernel-wddm/target/release/nvdriver_wddm.dll");
    let out_dir = root.join("target/wddm");
    std::fs::create_dir_all(&out_dir).map_err(|e| e.to_string())?;
    let sys = out_dir.join("nvdriver_wddm.sys");
    std::fs::copy(&dll, &sys).map_err(|e| {
        format!(
            "missing {} — run the kernel build first ({e})",
            dll.display()
        )
    })?;
    report(&sys)
}

pub fn report(sys: &Path) -> Result<std::path::PathBuf, String> {
    let bytes = std::fs::read(sys).map_err(|e| format!("cannot read {}: {e}", sys.display()))?;
    println!(
        "Staged {} ({} bytes, SHA-256: {})",
        sys.display(),
        bytes.len(),
        hex(&sha256(&bytes))
    );
    Ok(sys.to_path_buf())
}
