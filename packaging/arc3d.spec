# PyInstaller spec for the ARC3D desktop app: one windowed .exe.
# Build with scripts/build_app.ps1 (builds the front end first).
from pathlib import Path

from PyInstaller.utils.hooks import collect_submodules

ROOT = Path(SPECPATH).parent
dist = ROOT / "frontend" / "dist"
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
    ],
    hiddenimports=collect_submodules("uvicorn") + ["arc3d_krl.app.server", "arc3d_krl.app.desktop"],
    excludes=["tkinter", "matplotlib", "PySide6", "PyQt5", "PyQt6"],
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
