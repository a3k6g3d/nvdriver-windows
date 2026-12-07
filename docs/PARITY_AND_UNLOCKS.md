# GPU Architecture Support, Parity Targets & Unlocked Restrictions (`nvdriver-windows`)

This document tracks the target NVIDIA discrete GPU architectures, Windows verification status, and artificial software restrictions targeted for removal in `nvdriver-windows` (`nvdriver_wddm.sys`).

Reference baselines:
- **R620 WDDM:** NVIDIA `621.47 WHQL` (RTX 5090 `GB202` primary test GPU)
- **R620 TCC:** NVIDIA `621.14` (Hopper / Blackwell DC / Rubin)
- **R580 WDDM/TCC:** NVIDIA `582.78` & `582.99` (Maxwell / Pascal / Volta V100)

For the series-level matrix and roadmap, see [README.md](../README.md). For the Waves 8–13 offline parity audit, see [reports/rea-waves-8-13-offline-parity.md](../reports/rea-waves-8-13-offline-parity.md). For the live RTX 5090 silicon bring-up reports, see [reports/wave15-live-rtx5090-bringup.md](../reports/wave15-live-rtx5090-bringup.md) and [reports/wave16-live-umd-bringup.md](../reports/wave16-live-umd-bringup.md).

---

## GPU Architecture Support Matrix

Target coverage across all **43 discrete GPU chip tuples** (Maxwell 1 through Blackwell 2) plus **Rubin (`GR100`)**:

| Architecture Family | `PMC_BOOT_42` Arch | Representative GPUs | Boot Path | MMU Format | `nvdriver_wddm.sys` Status (Windows) |
|---|---|---|---|---|---|
| **Maxwell 1** | `0x11` | GM107, GM108 (GTX 750/750 Ti, Quadro K620/K2200) | Pre-GSP | V1 | *Offline Pre-GSP engine pipeline + GMMU V1 `[V]`; live silicon pending* |
| **Maxwell 2** | `0x12` | GM200, GM204, GM206 (GTX 960–980 Ti, Titan X, Tesla M40/M60) | Pre-GSP | V1 | *Offline Pre-GSP boot (`GM200` Devinit/MC/ACR/PMU/GR) `[V]`; live silicon pending* |
| **Pascal** | `0x13` | GP100, GP102, GP104, GP106, GP107, GP108 (Tesla P100/P40/P4, GTX 1050–1080 Ti) | Pre-GSP | V2 | *Offline Pre-GSP boot (`GP102` SEC2 ACR/PMU/GR) `[V]`; live silicon pending* |
| **Volta** | `0x14` | GV100 (Tesla V100 PCIe / SXM2 16GB & 32GB, Quadro GV100, Titan V) | Pre-GSP | V2 | *Offline Pre-GSP cold-POST + R580 `0xC115` UMD + RM unlocks `[V]`; live silicon pending* |
| **Turing** | `0x16` | TU102, TU104, TU106, TU116, TU117 (Tesla T4, RTX 2060–2080 Ti, GTX 1650–1660 Ti) | GSP-RM (`gsp_tu10x.bin`) | V2 | *Offline `gsp_split_turing` + GMMU V2 + multi-gen matrix `[V]`; live silicon pending* |
| **Ampere** | `0x17` | GA100 (`gsp_tu10x.bin`), GA102–GA107 (`gsp_ga10x.bin`) (A100, A10/A30/A40, RTX 3050–3090 Ti) | GSP-RM | V2 | *Offline `ga10x_gsp` + GMMU V2 + Ada/Ampere unlock `[V]`; live silicon pending* |
| **Hopper** | `0x18` | GH100 (H100, H200) | GSP-RM (`gsp_ga10x.bin`) | V3 | *Offline WPR2 + GMMU V3 + NVLink `[V]`; live silicon pending* |
| **Ada Lovelace** | `0x19` | AD102–AD107 (L4, L40/L40S, RTX 4060–4090, RTX 6000 Ada) | GSP-RM (`gsp_ga10x.bin`) | V2 | *Offline `ga10x_gsp` + `ada_tensor_unlock` `[V]`; live silicon pending* |
| **Blackwell 1** | `0x1a` | GB100, GB102, GB10B (B100, B200, GB200) | GSP-RM (`gsp_ga10x.bin`) | V3 | *Offline WPR2 + FSP CoT + GMMU V3 `[V]`; live silicon pending* |
| **Blackwell 2** | `0x1b` | GB202, GB203, GB205, GB206, GB207, GB20B (RTX 5050–5090, RTX PRO Blackwell) | GSP-RM (`620.x` / `580` compat) | V3 | **Wave 16 Live Silicon Verified `[H]` (`0x2b85` RTX 5090):** WDDM 2.4 (`v0.5.1.5`), full R620 GSP-RM boot & clean unload, live `nvidia-smi` (`rc=0`, zero `ERR!`, `28–29 C`, `41–43W / 575W`, `0MiB / 32607MiB`), live CUDA 13.5 discovery (`cuInit=0`, `CC 12.0`, `170` SMs live from GSP-RM), and Vulkan `nvoglv64.dll` ICD init; CUDA context/kernel launch & Vulkan device enum are Wave 17 |
| **Rubin** | `0x1c` | GR100 | GSP-RM (`620.x`) | V3 | *Offline chip decode + `.fwsignature_gr10x` + GMMU V3 `[V]`; live silicon pending* |

---

## Subsystem Status (Waves 1–16)

| Subsystem | Status | Evidence | Notes |
|---|---|---|---|
| Repo layout & clean-room policy | **Done** | `[V]` | 1:1 mirror of `nvdriver` layout; zero proprietary artifacts in git |
| PE32+ `.sys` build & kernel hygiene gate | **Done** | `[V][H]` | `tools/validate_all.ps1` + `cargo xtask gate` (xtask kernel-module gate) (`111,616` B, `largest_stack: 552`, `simd_instructions: 0`, `ntoskrnl.exe` only: 39 imports, `46/46` Rust tests) |
| `nv-win-abi` wire/WDDM/Escape codecs | **Wave 16** | `[A][O][V][H]` | WDDM 2.4/3.3 `DRIVER_INITIALIZATION_DATA`, `0x30` B `NvlEscapeHeader` (`"NV**"`/`"NVDX"`/`"NVGL"`), `NvAdminEnumAdapters` (`0x08DE0004`) + `NvAdminIoctlHeader` (`0x08DE0008`), live-verified CUDA/Vulkan/NVML escapes & `UMDRIVERPRIVATE` (`0xCDF8`/`0x040D`) |
| `nv-win-core` GSP-RM (`GB202`) & Pre-GSP (`GM200`/`GP102`/`GV100`) | **Wave 16** | `[A][V][H]` | Live RTX 5090 R620 GSP-RM boot -> `GspReady`, live `GSP_RM_CONTROL` + `CONTINUATION_RECORD (0x47)` TX/RX up to 96 KiB, live `0x2080_852b` thermal & `0x2080_121b` SM query, clean `GMCAPI_CMD_GSP_UNLOAD` `[H]`; offline Pre-GSP `[V]` |
| `nv-win-core` VidMm/GMMU/VidSch/Display/Video | **Wave 12** | `[A][V]` | GMMU Ver1/2/3, HwQueue, GPFIFO, `SyncTimeline`, RC/TDR, 4-head Display/DCB/EDID/DP-AUX/VRR/HDCP/MPO3, NVDEC/NVENC (unlimited sessions)/OFA/NVJPG (offline `[V]`; live UMD submission is Wave 17) |
| `nv-win-core` RM server & CUDA/NVML/NVAPI controls | **Wave 16** | `[A][V][H]` | Live `nvidia-smi` (`rc=0`, zero `ERR!`) + live CUDA 13.5 `cuInit`/`cuDevice*` (`170` SMs, `32,607` MiB, `PCI_BUS=6`) + `nvoglv64.dll` ICD init `[H]` |
| `kernel-wddm` WDDM 2.4/3.3 miniport (`nvdriver_wddm.sys`) | **Wave 16** | `[A][V][H]` | **64** compile-time `offset_of!`-proven WDDM DDIs, WDDM 2.4 (`0x9006`/`0x2400`), `DXGKQAITYPE_ADAPTERPERFDATA` live GSP-RM temp, `MmCopyVirtualMemory` NVOS54 marshaling, `pci.sys` V2 SBR recovery, `\Device\NvAdminDevice` live verified `[H]` |
| Live RTX 5090 UMD Bring-Up (`nvidia-smi` / CUDA / Vulkan) | **Wave 16** | `[O][V][H]` | Live verified on `nvdriver_wddm.sys` `v0.5.1.5` (`[H]`, `reports/wave16-live-umd-bringup.md`) |

---

## Verified Windows Workloads & Subsystem Parity

*(Waves 17–20 live silicon verification `[H]` verified `nvdriver_wddm.sys` `v0.5.7.155` (`oem188.inf`) on VFIO RTX 5090 across CUDA 13.5 compute, `llama.cpp` + `Qwen4-35B-A3B` (`62.06 tok/s`, FlashAttention + 87 CUDA Graphs), Windows ML / DirectML / Inbox `Windows.AI.MachineLearning.dll` / ORT-CUDA (4/4 PASS x2 back-to-back, `1.43e-06`–`1.67e-06` accuracy), and `strata` + `Qwen4-35B-A3B` + Direct NVMe Engrams + MTP + OpenAI HTTP API (`75.2 tok/s`). See `reports/wave17-20-cuda-winml-strata-qwen4.md`.)*

| Subsystem / Workload | Verification Scope | Result vs. Stock NVIDIA Windows Driver |
|---|---|---|
| **WDDM 2.4 Miniport & GSP-RM Bring-Up (`nvdriver_wddm.sys`)** | `DriverEntry`, `DxgkInitialize (0x9006)`, BAR0/1/2, FSP CoT, WPR2, R620 `GMCAPI_CMD_GSP_INIT` -> `GspReady`, `ADAPTERPERFDATA` live temp, clean `GMCAPI_CMD_GSP_UNLOAD`, `pci.sys` V2 SBR fallback | **Live Verified `[H]`** on RTX 5090 (`v0.5.1.5`, `oem21.inf`, `Status: OK`, `0` BSODs) |
| **Wire Surface (`\\.\NvAdminDevice` & `D3DKMTEscape`)** | `0x08DE0004`, `0x08DE0008`, live `GSP_RM_CONTROL` (`NVOS54` + inline `0x0500_002b`) + `0x47` continuations, CUDA/Vulkan KMD escapes, `UMDRIVERPRIVATE (0xCDF8)` | **Live Verified `[H]`** on RTX 5090 |
| **NVML / `nvidia-smi` & Telemetry** | `nvidia-smi` & `nvidia-smi -q`: live GPU temp (`28–29 C`), `T.Limit`, power (`41–43W / 575W`), `P0`, VRAM (`0MiB / 32607MiB`), UUID, Part Number, GSP `620.67.01` | **Live Verified `[H]`** (`rc = 0`, **zero `ERR!` cells**; minor `Bus-Id` `00:00.0` polish pending) |
| **CUDA & AI Compute (`nvcuda64.dll`, CUDA 13.5)** | `live-wire-probe`, `llama.cpp` + `Qwen4-35B-A3B` (`62.06 tok/s`, FlashAttention, 87 CUDA Graphs), `strata` + `Qwen4-35B-A3B` (`75.2 tok/s`, `--ple-io direct`, MTP), ORT CUDA EP (`546/546` nodes, `2.92 ms`, `max_abs_err=1.67e-06`) | **Live Verified E2E `[H]`** (`v0.5.7.155`, `oem188.inf`) |
| **Windows Desktop (WDDM VidPn / DWM)** | WDDM 2.4 display DDIs, DCB connector enumeration, EDID, multi-monitor modesetting, HDR, VRR/G-Sync | *WDDM 2.4 display DDIs live started `[H]`; offline 4K VRR/MPO3 `[V]`; live monitor scanout is Wave 17* |
| **D3D12 / DirectML / Windows ML & Vulkan** | DXGI RTX 5090 (`30720 MiB`), ORT DirectML EP (`31.59 ms`, `max_abs_err=1.43e-06`, `cos_sim=1.00000000`), Inbox `Windows.AI.MachineLearning.dll` (`47.35 ms`, `max_abs_err=1.43e-06`), GB202 `SM_120` ISA (`0x9004`), 4 MiB Node 3 local memory, `nvoglv64.dll` ICD init | **D3D12 / DirectML / Inbox WinML Live Verified E2E `[H]`** (`v0.5.7.155`, 4/4 PASS x2) |

---

## Target Artificial Restrictions to Leave Unlocked

Following [`nvdriver/nvdriver`](https://github.com/nvdriver/nvdriver), `nvdriver-windows` does **not** reproduce NVIDIA's software-only product-tier, brand, or virtualization lockouts where the underlying silicon supports the feature:

| Artificial Restriction in Stock NVIDIA Drivers | `nvdriver-windows` Policy |
|---|---|
| **PCIe P2P & BAR1 P2P Brand/Chipset/VFIO Gating** | Report hardware-supported PCIe & BAR1 P2P without GeForce/Titan brand denylists or VFIO VM blocks. |
| **Resizable BAR1 Gating** | Enable full Resizable BAR1 aperture support where firmware/platform exposes it. |
| **Pre-GSP / GSP-RM Generation Cutoffs** | Support Maxwell, Pascal, and Volta alongside Turing through Blackwell and Rubin in one shared `#![no_std]` Rust hardware core. |
| **vGPU / Hypervisor CPUID & Unlicensed GRID Timers** | No hypervisor CPUID penalties, no guest PCI ID allowlists, and no artificial throttling timers. |
| **Brand-Based NVENC Session & Telemetry Throttling** | No `bIsGeForce`/`bIsQuadro`/`bIsTesla` feature stripping, no consumer NVENC session cap, and full encoder telemetry. |
| **Workstation / Perf-Mode Brand Downgrades** | Enforce only genuine physical silicon limits, never artificial SKU masks. |
| **Opt-in Memory / Clock Tuning (e.g., GV100 HBM2)** | Keep safe stock clocks by default, with explicit opt-in controls and automatic rollback/restore where verified on silicon. |

## Waves 21-27 (2026-12-07 — `v20.0.16.2147`)
- Full 4-driver REA parity inventory (`docs/REA_4DRIVER_PARITY_MATRIX.md`) across `582.78`, `582.99`, `621.14`, `621.47`.
- Live RTX 5090 silicon parity verified for Vulkan 1.4, OpenGL 4.6, D3D12 3D Graphics, D3D11 Compute + 3D Graphics, CUDA 13.5 (`llama.cpp` + `strata`), Windows ML / DirectML, and `nvidia-smi -q` (0 `ERR!`).
- Blackwell video engine classes (`NVDEC`/`NVENC`/`OFA`/`NVJPG`) advertised with `NVENC_SESSIONS_UNLIMITED = 0xFFFF`, `P2P_CAPS_UNLOCKED_MASK`, and unprivileged profiling preserved.
- Ported applicable last-7-days Linux `nvdriver` PRs (#791, #795, #796, #772, #820) with unit test coverage.
