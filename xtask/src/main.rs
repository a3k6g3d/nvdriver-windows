// SPDX-License-Identifier: MIT
// Copyright (c) 2026 nvdriver-windows contributors
//
// cargo xtask: the whole tooling chain in Rust. Replaces the Python PE
// hygiene gate + GSP firmware stager and the PowerShell build/package/sign
// scripts as subcommands:
//
//   cargo xtask build             build_sys.ps1 equivalent
//   cargo xtask gate <sys>        check_kernel_module.py equivalent
//   cargo xtask stage-firmware    stage_gsp_firmware.py equivalent
//   cargo xtask package           package_driver.ps1 equivalent
//   cargo xtask sign <sys>        test_sign.ps1 equivalent
//   cargo xtask validate          validate_all.ps1 equivalent

mod build;
mod firmware;
mod gate;
mod inflate;
mod json;
mod pe64;
mod pkg;
mod sha2;
mod sign;
mod util;

use std::path::PathBuf;
use std::process::ExitCode;

fn usage() -> ! {
    eprintln!(
        "usage: cargo xtask <command>\n\
         \n\
         commands:\n\
         \x20 build              build the kernel module and stage target/wddm/nvdriver_wddm.sys\n\
         \x20 gate [sys]         run the kernel PE hygiene gate on the staged module\n\
         \x20 stage-firmware     extract GB202 FMC + bootloader from the host DriverStore\n\
         \x20 package            stage driver package (out dir default target/package)\n\
         \x20 sign [sys]         sign with the local test certificate\n\
         \x20 validate           run every repository gate (fmt, clippy, tests, build, PE gate)"
    );
    std::process::exit(2)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cmd = match args.first().map(String::as_str) {
        Some(c) => c,
        None => usage(),
    };
    match dispatch(cmd, &args[1..]) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn dispatch(cmd: &str, args: &[String]) -> Result<(), String> {
    match cmd {
        "build" => {
            build::run()?;
            Ok(())
        }
        "gate" => {
            let sys = match args.first() {
                Some(p) => PathBuf::from(p),
                None => util::repo_root()?.join("target/wddm/nvdriver_wddm.sys"),
            };
            let result = gate::run(&sys)?;
            println!("{}", result.report_json);
            if !result.passed {
                return Err(format!("kernel module gate FAILED for {}", sys.display()));
            }
            Ok(())
        }
        "stage-firmware" => {
            let mut opts = firmware::StageOptions {
                driver_store: None,
                out_dir: PathBuf::from("C:\\Windows\\System32\\drivers"),
            };
            let mut i = 0;
            while i < args.len() {
                match args[i].as_str() {
                    "--driver-store" => {
                        i += 1;
                        opts.driver_store = Some(PathBuf::from(
                            args.get(i).ok_or("--driver-store needs a path")?,
                        ));
                    }
                    "--out-dir" => {
                        i += 1;
                        opts.out_dir = PathBuf::from(args.get(i).ok_or("--out-dir needs a path")?);
                    }
                    other => return Err(format!("unknown stage-firmware flag: {other}")),
                }
                i += 1;
            }
            firmware::run(opts)
        }
        "package" => {
            let mut opts = pkg::PackageOptions {
                out_dir: PathBuf::from("target/package"),
                sign: false,
                stage_host_umd_data: false,
            };
            let mut i = 0;
            while i < args.len() {
                match args[i].as_str() {
                    "--out-dir" => {
                        i += 1;
                        opts.out_dir = PathBuf::from(args.get(i).ok_or("--out-dir needs a path")?);
                    }
                    "--sign" => opts.sign = true,
                    "--stage-host-umd-data" => opts.stage_host_umd_data = true,
                    other => return Err(format!("unknown package flag: {other}")),
                }
                i += 1;
            }
            pkg::run(&opts)
        }
        "sign" => {
            let sys = match args.first() {
                Some(p) => PathBuf::from(p),
                None => util::repo_root()?.join("target/wddm/nvdriver_wddm.sys"),
            };
            sign::run(&sys)
        }
        "validate" => validate(),
        _ => usage(),
    }
}

fn validate() -> Result<(), String> {
    let root = util::repo_root()?;
    let step = |name: &str, cmd: &mut std::process::Command| -> Result<(), String> {
        println!("==> {name}");
        let status = cmd
            .current_dir(&root)
            .status()
            .map_err(|e| format!("{name} failed to start: {e}"))?;
        if !status.success() {
            return Err(format!("{name} failed (exit {:?})", status.code()));
        }
        Ok(())
    };
    step(
        "cargo fmt --all --check",
        std::process::Command::new("cargo").args(["fmt", "--all", "--check"]),
    )?;
    step(
        "cargo fmt (kernel-wddm) --check",
        std::process::Command::new("cargo").args([
            "fmt",
            "--manifest-path",
            "kernel-wddm/Cargo.toml",
            "--check",
        ]),
    )?;
    step(
        "cargo clippy --workspace --all-targets -- -D warnings",
        std::process::Command::new("cargo").args([
            "clippy",
            "--workspace",
            "--all-targets",
            "--",
            "-D",
            "warnings",
        ]),
    )?;
    step(
        "cargo test --workspace",
        std::process::Command::new("cargo").args(["test", "--workspace"]),
    )?;
    build::run()?;
    let sys = root.join("target/wddm/nvdriver_wddm.sys");
    let result = gate::run(&sys)?;
    println!("{}", result.report_json);
    if !result.passed {
        return Err(format!("kernel module gate FAILED for {}", sys.display()));
    }
    println!("all gates passed");
    Ok(())
}
