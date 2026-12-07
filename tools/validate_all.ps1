# One-command offline validation gate for nvdriver-windows.
# Mirrors `nvdriver/tools/validate_all.sh`.
$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot

function Invoke-Step {
    param(
        [string]$Name,
        [scriptblock]$Action
    )
    Write-Output "=== [GATE] $Name ==="
    & $Action
    if ($LASTEXITCODE -ne 0) {
        throw "Validation step '$Name' failed with exit code $LASTEXITCODE"
    }
}

Push-Location $RepoRoot
try {
    Invoke-Step "1/6 cargo fmt --check (workspace)" {
        cargo fmt --all -- --check
    }

    Invoke-Step "2/6 cargo fmt --check (kernel-wddm)" {
        cargo fmt --manifest-path (Join-Path $RepoRoot "kernel-wddm\Cargo.toml") --all -- --check
    }

    Invoke-Step "3/6 cargo clippy -D warnings (workspace)" {
        cargo clippy --workspace --all-targets -- -D warnings
    }

    Invoke-Step "4/6 cargo test (workspace and offline miniport callbacks)" {
        cargo test --workspace
        if ($LASTEXITCODE -ne 0) { return }
        cargo test --locked -p nv-win-core --example compare_paging
        if ($LASTEXITCODE -ne 0) { return }
        cargo test --release --locked --manifest-path (Join-Path $RepoRoot "tests\miniport\Cargo.toml")
        if ($LASTEXITCODE -ne 0) { return }
        python (Join-Path $RepoRoot "tools\test_compare_dxgkrnl.py")
        if ($LASTEXITCODE -ne 0) { return }
        python (Join-Path $RepoRoot "tools\test_compare_gpu_messages.py")
        if ($LASTEXITCODE -ne 0) { return }
        python (Join-Path $RepoRoot "tools\test_stage_gsp_firmware.py")
    }

    Invoke-Step "5/6 build pure-Rust WDDM .sys (kernel-wddm)" {
        python (Join-Path $RepoRoot "tools\check_wddm_callbacks.py")
        if ($LASTEXITCODE -ne 0) { return }
        powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $RepoRoot "tools\build_sys.ps1")
    }

    Invoke-Step "6/6 PE32+ kernel hygiene gate + gate self-tests (Rust xtask)" {
        cargo run -q -p xtask -- gate (Join-Path $RepoRoot "target\wddm\nvdriver_wddm.sys")
        if ($LASTEXITCODE -ne 0) { return }
        cargo test -q -p xtask
    }

    Write-Output "=== ALL 6/6 VALIDATION GATES PASSED ==="
} finally {
    Pop-Location
}
