# PyInstaller spec for the ARC3D desktop app: one windowed .exe.
# Build with scripts/build_app.ps1 (builds the front end first).
from pathlib import Path

import importlib.util
import os

from PyInstaller.utils.hooks import collect_submodules

ROOT = Path(SPECPATH).parent
dist = ROOT / "frontend" / "dist"
# Robot library (tools/import_kuka_robots.py): catalog, KUKA's Apache-2.0 LICENSE, ~10 MB of .glb meshes;
# plus the cell robot's and the torch's meshes from the cell CAD (tools/import_cell_cad.py, ~0.3 MB).
robots = ROOT / "src" / "arc3d_krl" / "robots"
if not (dist / "index.html").is_file():
    raise SystemExit("frontend/dist is missing: run `npm run build` in frontend/ first")
# The Rust kernel (rust/arc3d_kernel, used through arc3d_krl/kernel.py) goes into the exe when it
# is installed in the building Python; Soo works without it, only slower. SOO_REQUIRE_KERNEL=1
# (scripts/build_app.ps1 with cargo present, CI) makes a build without it fail instead.
has_kernel = importlib.util.find_spec("arc3d_kernel") is not None
if not has_kernel and os.environ.get("SOO_REQUIRE_KERNEL") == "1":
    raise SystemExit("arc3d_kernel is not installed: pip install ./rust/arc3d_kernel (needs Rust)")
if has_kernel:
    # The exe has no rust/ tree, so kernel.py trusts the module as built (SOURCE_CHECKED False). Check
    # here, once, that it was built from this checkout's source with this API version: a stale
    # build would otherwise ship. This checkout's kernel.py, not whichever arc3d_krl is installed.
    import sys

    sys.path.insert(0, str(ROOT / "src"))
    import arc3d_kernel
    from arc3d_krl.kernel import check_module, source_hash

    source = source_hash(ROOT / "rust" / "arc3d_kernel")
    if source is None:
        raise SystemExit("rust/arc3d_kernel is missing or incomplete: cannot check the installed arc3d_kernel against it")
    why = check_module(arc3d_kernel, source)
    if why:
        raise SystemExit(why)
    print(f"Rust kernel: included, API {arc3d_kernel.API_VERSION}, source {source[:12]} (matches rust/arc3d_kernel)")
else:
    print("Rust kernel: NOT included (pip install ./rust/arc3d_kernel)")


a = Analysis(
    [str(ROOT / "packaging" / "launch.py")],
    pathex=[str(ROOT / "src")],
    datas=[
        (str(dist), "frontend_dist"),
        (str(ROOT / "config" / "mock_cell.toml"), "config"),
        (str(ROOT / "config" / "cell.template.toml"), "config"),
        (str(ROOT / "examples"), "examples"),
        (str(robots / "catalog.json"), "arc3d_krl/robots"),
        (str(robots / "torches.json"), "arc3d_krl/robots"),  # torch library (tools/import_cell_cad.py)
        (str(robots / "LICENSE"), "arc3d_krl/robots"),
        (str(robots / "meshes"), "arc3d_krl/robots/meshes"),
    ],
    # STEP import (arc3d_krl/slicer.py): cascadio (OpenCASCADE, one extension module), imported
    # only in the STEP reader's child process, so PyInstaller cannot see it on its own.
    hiddenimports=collect_submodules("uvicorn") + ["arc3d_krl.app.server", "arc3d_krl.app.desktop", "cascadio"],
    excludes=["tkinter", "matplotlib", "PySide6", "PyQt5", "PyQt6", "OCC", "OCP",
              "mcp", "arc3d_krl.mcp_server"],  # the MCP server (docs/MCP.md) is not part of Soo.exe
)
# PyInstaller finds the kernel through arc3d_krl/kernel.py's import; make sure it did.
if has_kernel and not any("arc3d_kernel" in str(b[0]) for b in a.binaries):
    raise SystemExit("arc3d_kernel is installed but its extension module was not collected")
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    name="Soo",
    icon=str(ROOT / "branding" / "soo.ico"),
    console=False,
    upx=False,
)
