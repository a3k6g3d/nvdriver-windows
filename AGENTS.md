# nvdriver-windows: agent rules

These rules apply to every agent and subagent working in this directory. Put them in every subagent brief that could touch hardware, the original NVIDIA Windows driver, or driver logic. They mirror [`nvdriver/nvdriver`](https://github.com/nvdriver/nvdriver) so `nvdriver` contributors can move seamlessly between Linux and Windows driver development.

## Repository Layout Map (Aligned 1:1 with `nvdriver`)

- `src/common/abi/` (`nv-win-abi`) — `#![no_std]`, `#![forbid(unsafe_code)]` wire/WDDM/D3DKMTEscape ABI codecs and exact `size_of`/`offset_of` layout tests.
- `src/nvidia/` (`nv-win-core`) — `#![no_std]`, `#![forbid(unsafe_code)]` OS-agnostic GPU hardware, architecture, GSP-RM, and RM escape core aligned with `nvdriver`'s `nv-rs-core`.
- `kernel-wddm/` (`nvdriver_wddm.sys`) — **100% pure `#![no_std]` Rust** Windows WDDM kernel-mode miniport driver (Windows counterpart to `nvdriver/kernel-open/`, with zero C/C++ driver code).
- `abi/` — Clean-room provenance JSONs and verified ABI specifications (`abi/hardware/`, `abi/wddm/`).
- `analysis/` — REA reverse-engineering notes (`analysis/closed-driver-621/`, `analysis/closed-driver-582/`). Zero proprietary binaries or firmware blobs.
- `captures/` — Golden stock captures (`captures/golden/`).
- `docs/` — Architecture, Windows WDK/kernel compatibility, bring-up, testing, and parity/unlock tracking.
- `packaging/` — Clean-room Windows INF and signing templates (`packaging/inf/nvdriver_wddm.inf`).
- `reports/` — Milestone, incident, and audit reports.
- `xtask/` — Rust tooling crate: kernel-module PE hygiene gate, firmware stager, build, package and test-sign (`cargo xtask validate|gate|build|package|sign|stage-firmware`).
- `tools/` — PowerShell wrappers for build and one-command validation (`tools/validate_all.ps1`, `tools/build_sys.ps1`).

## Docs pointer map

- `docs/WINDOWS_WDDM_ARCHITECTURE.md` — WDDM KMD/UMD boundary and `nvdriver` core reuse plan.
- `docs/WDK_COMPAT.md` & `docs/KERNEL_COMPAT.md` — Windows 10/11 WDDM 2.x–3.3, `displib`/`\Device\DxgKrnl`, WDK compatibility rules, and IRQL constraints (read before adding OS-version checks or kernel DDI bindings).
- `docs/PARITY_AND_UNLOCKS.md` — target architecture coverage, Windows verification status, and unlocked hardware capabilities (read before claiming any parity).
- `docs/GPU_BRINGUP_GUIDE.md` — disposable VFIO Windows VM testing, WinDbg/KDNET kernel debugging, and hardware safety procedures.

---

## 1. Exact-logic parity with stock NVIDIA drivers (7-step REA-first loop)

We are building a **100% pure-Rust (`#![no_std]`), clean-room** Windows WDDM driver (`nvdriver_wddm.sys`) that shares the OS-independent Rust hardware core with [`nvdriver/nvdriver`](https://github.com/nvdriver/nvdriver) and matches the **exact hardware and WDDM behavior** of stock NVIDIA Windows drivers (`621.47 WHQL` R620 WDDM on RTX 5090 `GB202`, `621.14` R620 TCC, `582.78` R580 WDDM, and `582.99` R580 TCC) across Maxwell through Blackwell and Rubin — not approximations, guesses, or placeholder stubs.

### Mandatory 7-step development loop (never "guess -> try -> watch it BSOD -> patch symptom")

1. **REA to map the architecture first:** Understand the subsystem's full call graph, WDDM DDI contract (`dxgkrnl.sys`), object ownership, IRQL boundaries, and lock hierarchy before writing any code (inspecting reference binaries stored outside this repo, e.g. `C:\Users\Eric\nvdriver-ref\`).
2. **REA the exact algorithm step-by-step for each function:** Decompile/disassemble the target hardware/RM/GSP-RM/WDDM sequence completely (struct layouts, field offsets, bitmasks, `NTSTATUS` / `NV_STATUS` error ordering, hardware register sequences). Cross-reference against `nvdriver/nvdriver`'s verified hardware core where shared.
3. **Implement the full algorithm faithfully in pure `#![no_std]` Rust and verify offline first:** Match the derived algorithm exactly — **zero C/C++ driver code** — and verify against `tools/validate_all.ps1` (host unit tests, layout proofs, Fake GSP / hardware-core oracles, `clippy -D warnings`, `.sys` build, and PE hygiene gate) before touching a Windows VM or real hardware.
4. **Record canonical actions on a real card + stock NVIDIA Windows driver:** Capture baseline `DxgkDdiEscape` / RM / WDDM / CUDA / graphics transcripts and output digests in a test environment.
5. **Replay those exact recorded actions against `nvdriver_wddm.sys`:** Run side-by-side inside disposable VFIO QEMU/KVM or Hyper-V DDA Windows VMs before any bare-metal run.
6. **For every failed or diverging scenario, REA what the stock driver does differently:** Fix the root algorithm/architecture, never a one-off symptom.
7. **Keep hardware testing isolated in disposable Windows VMs:** Always prefer VFIO passthrough Windows VMs with WinDbg over KDNET so a bugcheck (BSOD) or GPU hang costs a fast VM restart + crash dump analysis instead of a bare-metal host power cycle. Never silently rebind a GPU back to stock `nvlddmkm.sys` after an unclean crash without verifying hardware state.

### Rules for REA and verification

1. **Plan with REA before implementing.**
   - Before writing or changing any WDDM DDI handler (`DxgkDdi*`), `DxgkDdiEscape` / RM control, class constructor/destructor, VidMm/VidSch paging or scheduling path, VidPn display/modesetting path, MMU/page-table format, FIFO/runlist sequence, or Pre-GSP/GSP-RM firmware protocol, inspect the corresponding Windows WDK contract (`dxgkrnl.sys`) and stock driver behavior (`nvlddmkm.sys` / `nvdriver/nvdriver` REA notes) first.
   - Do **not** guess struct layouts, field offsets, bitfields, IRQL levels, `NTSTATUS`/`NV_STATUS` codes, error ordering, or hardware register sequences.
   - Treat any shared Ghidra / reverse-engineering project as **read-only**: never call project-mutating or destructive tools.
   - **Strict clean-room boundary:** Never copy proprietary NVIDIA binaries (`.exe`, `.sys`, `.dll`, `.bin`, `.fw`), firmware blobs, SDK headers, or decompiled code into this repository. Any required signed firmware (such as GSP firmware) is loaded from the user's own system at runtime.

2. **100% Pure Rust (`#![no_std]`) End-to-End.**
   - Do **not** introduce C/C++ driver code. Both the shared GPU hardware core (`src/nvidia`) and the Windows WDDM kernel miniport (`kernel-wddm` -> `nvdriver_wddm.sys`) must be written in `#![no_std]` Rust with `panic = "abort"`.
   - Keep `unsafe` confined strictly to thin WDK FFI, MMIO/DMA, and interrupt boundaries; keep hardware and driver logic safe and `#![forbid(unsafe_code)]` wherever possible (`src/common/abi` and `src/nvidia`).

3. **Verify exact logic after implementing.**
   - Cross-check every implemented handler, bit encoding, error status, IRQL requirement, and register write sequence directly against REA / WDK documentation and offline oracle tests.
   - Whenever a live VM or hardware probe diverges, bugchecks, or returns a non-zero `NTSTATUS`/`NV_STATUS`, capture the WinDbg stack/dump and inspect the failing path via REA before patching.
   - Keep evidence categories strictly separate in commits, PRs, notes, and reports:
     - `[T]` / `[O]` — observed stock NVIDIA Windows driver behavior
     - `[A]` / `[D]` / `[E]` — static analysis, disassembly, or offline emulation
     - `[V]` — offline unit / mock / oracle tests & PE hygiene gate
     - Disposable VFIO Windows VM execution
     - `[H]` — bare-metal physical silicon execution
   - Never claim physical-silicon or Windows-VM verification that was not actually run.

4. **Windows kernel-driver hygiene & validation gate.**
   - Every commit/PR must pass `powershell -NoProfile -ExecutionPolicy Bypass -File tools\validate_all.ps1` (`cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace`, `tools/build_sys.ps1`, and the `xtask` kernel-module gate `cargo xtask gate` with its `cargo test -p xtask` self-tests):
     - `#![no_std]` with `panic = "abort"`, PE32+ AMD64 (`0x8664`), `Subsystem = IMAGE_SUBSYSTEM_NATIVE (1)`
     - `DllCharacteristics` includes `DYNAMIC_BASE`, `HIGH_ENTROPY_VA`, `NX_COMPAT`, `FORCE_INTEGRITY`
     - Zero user-mode or CRT DLL imports (`kernel32.dll`, `msvcrt.dll`, `vcruntime*.dll`, `api-ms-win-crt*`, `ntdll.dll`)
     - Stack frames `<= 1,024` bytes per function (Windows kernel stacks are tiny — 24 KiB on x64)
     - Strict IRQL compliance: never allocate paged pool, acquire pageable locks (`FAST_MUTEX`/`ERESOURCE`), or touch pageable code/data at `>= DISPATCH_LEVEL` or `DIRQL`
     - No unintended x87/SIMD floating-point or AVX/FMA instructions in kernel paths (any necessary extended state must be guarded with `KeSaveExtendedProcessorState` / `KeRestoreExtendedProcessorState`)
     - Explicit DMA / MDL / MMIO lifetimes and full cleanup on every error and `DxgkDdiRemoveDevice` / `DriverUnload` path
     - No artificial NVIDIA software locks reintroduced (see `docs/PARITY_AND_UNLOCKS.md`)

---

## 2. Machine & Windows test safety rules

A kernel bug in a WDDM miniport causes an immediate Windows bugcheck (BSOD) or a wedged GPU that requires a full power cycle. Treat bare-metal hosts as high-risk.

### Never do these

- Never run `shutdown`, `Restart-Computer`, `reboot`, or force-restart a host machine yourself. Rebooting a host is always the user's decision.
- Never modify host Secure Boot, BitLocker, or `bcdedit` (`testsigning`, `debug`) on a bare-metal machine without explicit user confirmation for that specific change. Test-signing and kernel debugging belong inside disposable test VMs.
- Never force a PCI bus reset on a GPU shared with or bound to stock `nvlddmkm.sys` (or Linux `nvidia.ko` on a VFIO host). Many boards cannot recover without a cold power cycle.
- Never bypass Windows driver signing, HVCI, or OS security boundaries using undocumented hacks or exploits. Use Microsoft's documented test-signing mode inside a dedicated test VM (or properly signed builds).
- Never run a bare-metal hardware experiment whose failure mode could leave the GPU unrecoverable without first warning the user and getting explicit approval.

### Before any action that touches a GPU or loads `nvdriver_wddm.sys`

1. **Prefer a disposable VFIO Windows VM** (QEMU/KVM on Linux host or Hyper-V DDA) with KDNET WinDbg attached and automatic memory dump collection enabled.
2. **Verify the offline gate passes first** (`tools/validate_all.ps1`) on a clean tree before loading any `.sys` binary.
3. **Bound every test command with an explicit timeout** and treat a timeout, TDR hang (`VIDEO_TDR_FAILURE`), or bugcheck as a stop signal — inspect the WinDbg trace / minidump (`%SystemRoot%\Minidump` or `MEMORY.DMP`) before retrying.
4. **Update `HANDOFF.md` before each hardware run** so progress and exact commit SHAs are persisted on disk before any possible BSOD.

---

## 3. PR review and merge gate

- **Automated review approval is required before merging code changes.** Agents are only allowed to merge PRs containing code changes after an approved automated review on the latest head commit with no unresolved actionable findings.
- **Primary reviewer (CodeRabbit):** Wait for CodeRabbit to complete its review (never merge while CodeRabbit is `Review in progress`, unreviewed, or has unresolved actionable findings).
- **Rate-limit fallback (Greptile):** When CodeRabbit is `Review rate limited`, do not merge unreviewed — either wait for CodeRabbit quota to refill (`@coderabbitai review`) **or** trigger `@greptileai` and confirm a completed Greptile review on the latest head commit with all actionable findings resolved before merging.
