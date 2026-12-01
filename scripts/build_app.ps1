# Build the ARC3D desktop app: front end, tests, then a single windowed Soo.exe in dist\.
# Run from the repo root:  powershell -ExecutionPolicy Bypass -File scripts\build_app.ps1
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

if (-not (Test-Path .venv)) { python -m venv .venv }
.\.venv\Scripts\python -m pip install -q -e ".[dev,app]" pyinstaller
if ($LASTEXITCODE -ne 0) { throw "pip install failed" }

# The Rust kernel (rust\arc3d_kernel): the posture planner's hot loops, several times faster with
# the same results (docs\ARCHITECTURE.md, "The Rust kernel"). Soo works without it, so a computer
# without Rust still builds the app; with cargo on the PATH the kernel must build and be in the exe.
if (Get-Command cargo -ErrorAction SilentlyContinue) {
    .\.venv\Scripts\python -m pip install -q .\rust\arc3d_kernel
    if ($LASTEXITCODE -ne 0) { throw "building the Rust kernel failed" }
    $env:SOO_REQUIRE_KERNEL = "1"
} else {
    Write-Warning "cargo not found: building Soo.exe without the Rust kernel (posture planning is slower, results are the same). Install Rust from https://rustup.rs to include it."
    $env:SOO_REQUIRE_KERNEL = ""
}

Push-Location frontend
npm ci
if ($LASTEXITCODE -ne 0) { throw "npm ci failed" }
npm run build
if ($LASTEXITCODE -ne 0) { throw "front-end build failed" }
Pop-Location

.\.venv\Scripts\python -m pytest -q
if ($LASTEXITCODE -ne 0) { throw "tests failed; not packaging" }

.\.venv\Scripts\pyinstaller --noconfirm --clean --distpath dist --workpath build packaging\arc3d.spec
if ($LASTEXITCODE -ne 0) { throw "pyinstaller failed" }
Write-Host "Built dist\Soo.exe"
