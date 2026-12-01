# PyInstaller spec for the ARC3D desktop app: one windowed .exe.
# Build with scripts/build_app.ps1 (builds the front end first).
from pathlib import Path

from PyInstaller.utils.hooks import collect_submodules

ROOT = Path(SPECPATH).parent
dist = ROOT / "frontend" / "dist"
# Robot library (tools/import_kuka_robots.py): catalog, KUKA's Apache-2.0 LICENSE, ~10 MB of .glb meshes;
# plus the cell robot's and the torch's meshes from the cell CAD (tools/import_cell_cad.py, ~0.3 MB).
robots = ROOT / "src" / "arc3d_krl" / "robots"
if not (dist / "index.html").is_file():
    raise SystemExit("frontend/dist is missing: run `npm run build` in frontend/ first")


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
