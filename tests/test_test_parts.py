"""The generated thin-wall test parts (tools/make_test_parts.py) stay valid end to end."""

import subprocess
import sys
from pathlib import Path

import pytest

from arc3d_krl.analysis import analyze

from conftest import ROOT


@pytest.mark.parametrize("name", ["round_tube", "square_tube", "cone", "cone_point"])
def test_test_part_passes_every_stage(name, mock_cfg):
    v = analyze((ROOT / "examples" / f"{name}.gcode").read_text(encoding="utf-8"), mock_cfg, None, name, None)
    assert v["ok"], [d for d in v["diagnostics"] if d["severity"] == "error"][:3]
    assert v["stats"]["layers"] == 25 and v["stats"]["beads"] == 25
    top = max(m["end"][2] for m in v["moves"] if m["deposit"])
    assert top == pytest.approx(50.8)  # the welded part is 2 in tall (the final retract goes higher)
    assert v["robot"]["status"] == "checked"


def test_generator_reproduces_the_committed_files(tmp_path):
    subprocess.run([sys.executable, str(ROOT / "tools" / "make_test_parts.py"), str(tmp_path)], check=True, capture_output=True)
    for name in ("round_tube", "square_tube", "cone", "cone_point"):
        assert (tmp_path / f"{name}.gcode").read_bytes() == (ROOT / "examples" / f"{name}.gcode").read_bytes()
