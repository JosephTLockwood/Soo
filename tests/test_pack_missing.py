"""A config that names a custom robot/torch pack not imported on this computer still loads and
checks, and says what is missing (it used to drop the 3D model silently)."""

import re

from arc3d_krl.analysis import analyze
from arc3d_krl.config import parse_config

from conftest import MOCK_CONFIG, SQUARE


def test_missing_robot_and_torch_packs_warn_but_still_check():
    text = MOCK_CONFIG.read_text(encoding="utf-8")
    text = re.sub(r'catalog_id = "[^"]+"', 'catalog_id = "someones_custom_robot"', text, count=1)
    text = re.sub(r'torch_model = "[^"]+"', 'torch_model = "someones_custom_torch"', text, count=1)
    v = analyze(SQUARE.read_text(encoding="utf-8"), parse_config(text), None, "square.gcode", None)
    codes = {d["code"]: d for d in v["diagnostics"]}
    assert codes["ROBOT_PACK_MISSING"]["severity"] == "warning" and "someones_custom_robot" in codes["ROBOT_PACK_MISSING"]["message"]
    assert codes["TORCH_PACK_MISSING"]["severity"] == "warning"
    assert v["ok"] and v["robot"]["status"] == "checked"  # the numbers in the config still work
    assert v["robot"]["model"]["mesh_base_url"] is None


def test_installed_packs_do_not_warn(mock_cfg):
    v = analyze(SQUARE.read_text(encoding="utf-8"), mock_cfg, None, "square.gcode", None)
    assert not {"ROBOT_PACK_MISSING", "TORCH_PACK_MISSING"} & {d["code"] for d in v["diagnostics"]}
