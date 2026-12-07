# Windows WDDM Pure-Rust Driver Architecture

## Design Alignment with `nvdriver`

`nvdriver-windows` mirrors [`nvdriver`](../../nvdriver) so developers familiar with the Linux driver immediately know where every layer lives:

| Layer | `nvdriver` (Linux) | `nvdriver-windows` (Windows) | Unsafe Policy |
|---|---|---|---|
| Wire & OS-interface ABI | `src/common/abi/` (`nv-rs-abi`) | `src/common/abi/` (`nv-win-abi`) | `#![no_std]` `#![forbid(unsafe_code)]` |
| Hardware / RM / GSP-RM Core | `src/nvidia/` (`nv-rs-core`) | `src/nvidia/` (`nv-win-core`) | `#![no_std]` `#![forbid(unsafe_code)]` |
| Kernel Driver Binding | `kernel-open/` (C shim + Rust `.o`) | `kernel-wddm/` (**100% pure Rust `.sys`**) | `#![no_std]`, unsafe isolated to NT/MMIO/DDI FFI |
| Kernel Hygiene Gate | `tools/check_kernel_module.py` (ELF `.ko`) | `cargo xtask gate` (xtask, PE32+ `.sys`) | Automated in `tools/validate_all.ps1` |

## Windows KMD ↔ UMD Data Flow

```text
Unmodified CUDA / NVML / Direct3D / Vulkan UMD
  (nvcuda64.dll, nvml.dll, future open UMD)
        │  D3DKMTQueryAdapterInfo / D3DKMTEscape / D3DKMTCreateAllocation2 / D3DKMTRender
        ▼
  dxgkrnl.sys (Windows DirectX Graphics Kernel — WDDM 3.2)
        │  DxgkDdiAddDevice / StartDevice / QueryAdapterInfo / Escape / ISR / DPC
        ▼
  kernel-wddm (nvdriver_wddm.sys — 100% #![no_std] Rust)
        │  Safe trait calls (MmioBus, DmaAllocator, FirmwareLoader, IrqSink)
        ▼
  src/nvidia (nv-win-core — #![no_std], #![forbid(unsafe_code)])
        │  BootId::decode, ArchFamily::Blackwell2 (GB202), GSP-RM R620/R580, RMAPI
        ▼
  NVIDIA GPU Hardware (Primary bootstrap target: RTX 5090, PCI\VEN_10DE&DEV_2B85)
```

## Key Windows-Specific Architectural Points (`[A]` Verified via REA on `621.47`)

1. **`DriverEntry` -> `DxgkInitialize`:** `nvlddmkm.sys` has zero static imports from `dxgkrnl.sys`. It populates `DRIVER_INITIALIZATION_DATA` and hands it to `dxgkrnl.sys` via `\Device\DxgKrnl` (statically linked `displib.lib` or direct `IoGetDeviceObjectPointer` + internal DDI init IOCTL).
2. **BAR0/BAR1 & MSI-X:** Windows PnP hands translated `CM_PARTIAL_RESOURCE_LIST` descriptors to `DxgkDdiStartDevice`. `kernel-wddm` maps BAR0 via `MmMapIoSpaceEx`, probes `PMC_BOOT_0` (`0x0`) and `PMC_BOOT_42` (`0xa00`), and passes the decoded `BootId` into `nv-win-core`.
3. **Runtime GSP Firmware Loading:** Unlike Linux `request_firmware("/lib/firmware/nvidia/...")`, Windows deploys `gsp_ga10x.bin` and `gsp_tu10x.bin` into the DriverStore (`%13%`) alongside the `.sys`, opened at runtime via `ZwCreateFile` using the service `RegistryPath` / image directory.
4. **CUDA RM Transport:** `nvcuda64.dll` resolves 25 `D3DKMT*` thunks dynamically and uses `D3DKMTEscape` as its primary RM control/alloc/free transport to `DxgkDdiEscape` (the Windows counterpart of Linux `/dev/nvidiactl` `ioctl`).
