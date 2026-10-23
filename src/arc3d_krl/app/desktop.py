"""Desktop shell: a native window (pywebview / WebView2) around the local server."""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

_GCODE_TYPES = (
    "Toolpath and part files (*.gcode;*.nc;*.ngc;*.tap;*.txt;*.step;*.stp;*.stl)",
    "Toolpath files (*.gcode;*.nc;*.ngc;*.tap;*.txt)",
    "Part models (*.step;*.stp;*.stl)",
    "All files (*.*)",
)
_CONFIG_TYPES = ("Soo cell config (*.toml)", "All files (*.*)")
_PACK_TYPES = ("Soo pack (*.soopack)", "All files (*.*)")
# pywebview only accepts letters, digits and spaces in a filter description (no "G-code").
FILE_FILTERS = {"open_gcode": _GCODE_TYPES, "open_config": _CONFIG_TYPES, "save_config": _CONFIG_TYPES, "open_pack": _PACK_TYPES}


class WebviewDesktop:
    def __init__(self) -> None:
        self.window = None  # set once the window exists

    def dialog(self, kind: str, start_dir: str | None) -> str | None:
        import webview

        if self.window is None:
            return None
        directory = start_dir if start_dir and Path(start_dir).is_dir() else ""
        if kind == "open_gcode":
            result = self.window.create_file_dialog(webview.FileDialog.OPEN, directory=directory, file_types=_GCODE_TYPES)
        elif kind == "open_config":
            result = self.window.create_file_dialog(webview.FileDialog.OPEN, directory=directory, file_types=_CONFIG_TYPES)
        elif kind == "open_pack":
            result = self.window.create_file_dialog(webview.FileDialog.OPEN, directory=directory, file_types=_PACK_TYPES)
        elif kind == "save_config":
            result = self.window.create_file_dialog(
                webview.FileDialog.SAVE, directory=directory, save_filename="cell.toml", file_types=_CONFIG_TYPES
            )
        else:  # choose_folder
            result = self.window.create_file_dialog(webview.FileDialog.FOLDER, directory=directory)
        if not result:
            return None
        return str(result[0] if isinstance(result, (list, tuple)) else result)

    def reveal(self, path: Path) -> None:
        if path.is_dir():
            os.startfile(path)  # type: ignore[attr-defined]  # Windows only
        else:
            subprocess.Popen(["explorer", "/select,", str(path)])
