use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

fn find_wdk_km_x64_dir() -> Option<PathBuf> {
    if let Ok(explicit) = env::var("WDK_KM_LIB_DIR") {
        let p = PathBuf::from(explicit);
        if p.join("ntoskrnl.lib").is_file() {
            return Some(p);
        }
    }
    let kits_lib = Path::new(r"C:\Program Files (x86)\Windows Kits\10\Lib");
    let entries = std::fs::read_dir(kits_lib).ok()?;
    let mut versions: Vec<PathBuf> = entries
        .filter_map(|e| e.ok().map(|d| d.path()))
        .filter(|p| p.join("km").join("x64").join("ntoskrnl.lib").is_file())
        .collect();
    versions.sort();
    versions.pop().map(|v| v.join("km").join("x64"))
}

fn generate_import_lib(def_path: &Path, out_lib: &Path) {
    let dlltool_status = Command::new("llvm-dlltool")
        .args(["-m", "i386:x86-64", "-d"])
        .arg(def_path)
        .arg("-l")
        .arg(out_lib)
        .status();

    if matches!(dlltool_status, Ok(s) if s.success()) {
        return;
    }

    let lib_status = Command::new("lib.exe")
        .arg("/NOLOGO")
        .arg("/MACHINE:X64")
        .arg(format!("/DEF:{}", def_path.display()))
        .arg(format!("/OUT:{}", out_lib.display()))
        .status()
        .expect(
            "neither llvm-dlltool nor MSVC lib.exe succeeded for kernel import library generation",
        );

    assert!(
        lib_status.success(),
        "lib.exe failed to generate {}",
        out_lib.display()
    );
}

fn find_windows_kit_rc() -> Option<PathBuf> {
    let kits_bin = Path::new(r"C:\Program Files (x86)\Windows Kits\10\bin");
    let entries = std::fs::read_dir(kits_bin).ok()?;
    let mut versions: Vec<PathBuf> = entries
        .filter_map(|e| e.ok().map(|d| d.path()))
        .filter(|p| p.join("x64").join("rc.exe").is_file())
        .collect();
    versions.sort();
    versions.pop().map(|v| v.join("x64").join("rc.exe"))
}

fn compile_version_resource(out_dir: &Path) -> Option<PathBuf> {
    let rc_exe = find_windows_kit_rc()?;
    let rc_path = out_dir.join("nvdriver_wddm_ver.rc");
    let res_path = out_dir.join("nvdriver_wddm_ver.res");
    // Embed VS_VERSION_INFO so dxgkrnl KMTQAITYPE_KMD_DRIVER_VERSION (0x31)
    // reports 20.0.16.2171 -> NVML formats KMD Version as 621.49.
    let rc_src = "1 VERSIONINFO\r\nFILEVERSION 20,0,16,2171\r\nPRODUCTVERSION 20,0,16,2171\r\nFILEFLAGSMASK 0x3fL\r\nFILEFLAGS 0x0L\r\nFILEOS 0x40004L\r\nFILETYPE 0x3L\r\nFILESUBTYPE 0x7L\r\nBEGIN\r\n    BLOCK \"StringFileInfo\"\r\n    BEGIN\r\n        BLOCK \"040904b0\"\r\n        BEGIN\r\n            VALUE \"CompanyName\", \"nvdriver\"\r\n            VALUE \"FileDescription\", \"nvdriver-windows WDDM Kernel Mode Driver\"\r\n            VALUE \"FileVersion\", \"20.0.16.2171\"\r\n            VALUE \"InternalName\", \"nvdriver_wddm.sys\"\r\n            VALUE \"OriginalFilename\", \"nvdriver_wddm.sys\"\r\n            VALUE \"ProductName\", \"nvdriver-windows\"\r\n            VALUE \"ProductVersion\", \"20.0.16.2171\"\r\n        END\r\n    END\r\n    BLOCK \"VarFileInfo\"\r\n    BEGIN\r\n        VALUE \"Translation\", 0x0409, 1200\r\n    END\r\nEND\r\n";
    std::fs::write(&rc_path, rc_src).ok()?;
    let st = Command::new(rc_exe)
        .arg("/nologo")
        .arg("/fo")
        .arg(&res_path)
        .arg(&rc_path)
        .status()
        .ok()?;
    if st.success() && res_path.is_file() {
        Some(res_path)
    } else {
        None
    }
}

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());

    println!("cargo:rerun-if-changed=defs/ntoskrnl.def");
    println!("cargo:rerun-if-changed=defs/hal.def");
    println!("cargo:rerun-if-env-changed=WDK_KM_LIB_DIR");
    let mut watched_kit_paths = Vec::new();
    for target in [
        Path::new(r"C:\Program Files (x86)\Windows Kits\10\Lib"),
        Path::new(r"C:\Program Files (x86)\Windows Kits\10\bin"),
    ] {
        if let Some(existing) = target.ancestors().find(|p| p.exists()) {
            if !watched_kit_paths.contains(&existing) {
                println!("cargo:rerun-if-changed={}", existing.display());
                watched_kit_paths.push(existing);
            }
        }
    }
    if let Some(wdk_dir) = find_wdk_km_x64_dir() {
        println!("cargo:rustc-link-search=native={}", wdk_dir.display());
    } else {
        let defs_dir = manifest_dir.join("defs");
        generate_import_lib(
            &defs_dir.join("ntoskrnl.def"),
            &out_dir.join("ntoskrnl.lib"),
        );
        generate_import_lib(&defs_dir.join("hal.def"), &out_dir.join("hal.lib"));
        println!("cargo:rustc-link-search=native={}", out_dir.display());
    }

    if let Some(res_path) = compile_version_resource(&out_dir) {
        println!("cargo:rustc-cdylib-link-arg={}", res_path.display());
    }

    // Native Windows x64 kernel-mode driver PE32+ link flags (matching nvlddmkm.sys hardening).
    for arg in [
        "/NODEFAULTLIB",
        "/SUBSYSTEM:NATIVE",
        "/DRIVER",
        "/ENTRY:DriverEntry",
        "/INTEGRITYCHECK",
        "/DYNAMICBASE",
        "/HIGHENTROPYVA",
        "/NXCOMPAT",
        "/OPT:REF",
        "/OPT:ICF",
        "/MERGE:.edata=.rdata",
        // LNK4216: the cdylib's no_mangle DriverEntry symbol lands in the export
        // table, so the linker warns that the entry point is also exported. A
        // kernel driver is loaded via AddressOfEntryPoint, never the export
        // table, so the export is harmless and the warning is noise.
        "/IGNORE:4216",
    ] {
        println!("cargo:rustc-cdylib-link-arg={arg}");
    }
}
