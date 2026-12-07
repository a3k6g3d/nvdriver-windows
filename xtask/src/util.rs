//! Small shared helpers.

use std::path::PathBuf;

/// The repository root: the directory containing the top-level `Cargo.toml`
/// and the `kernel-wddm` crate. Walk up from the current directory (cargo
/// runs xtask from the workspace root).
pub fn repo_root() -> Result<PathBuf, String> {
    let mut dir = std::env::current_dir().map_err(|e| e.to_string())?;
    loop {
        if dir.join("Cargo.toml").is_file() && dir.join("kernel-wddm").is_dir() {
            return Ok(dir);
        }
        if !dir.pop() {
            return Err("not inside the nvdriver-windows repository".to_string());
        }
    }
}
