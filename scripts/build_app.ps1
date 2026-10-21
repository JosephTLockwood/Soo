# Build the ARC3D desktop app: front end, tests, then a single windowed Soo.exe in dist\.
# Run from the repo root:  powershell -ExecutionPolicy Bypass -File scripts\build_app.ps1
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

if (-not (Test-Path .venv)) { python -m venv .venv }
.\.venv\Scripts\python -m pip install -q -e ".[dev,app]" pyinstaller
if ($LASTEXITCODE -ne 0) { throw "pip install failed" }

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
Write-Host "Built dist\ARC3D.exe"
