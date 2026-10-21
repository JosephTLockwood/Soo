import tomllib

import pytest

from arc3d_krl.config import load_config, parse_config
from arc3d_krl.diagnostics import ConversionError

from conftest import MOCK_CONFIG, TEMPLATE_CONFIG


def test_settings_defaults_when_absent():
    cfg = parse_config("")
    assert cfg.assume_mm_if_no_units is False
    assert cfg.arc_chord_tolerance_mm == 0.05
    assert cfg.dwell_p_units == "unknown"
    assert cfg.max_motions_per_module == 5000


@pytest.mark.parametrize("path", [MOCK_CONFIG, TEMPLATE_CONFIG])
def test_shipped_configs_have_the_new_keys(path):
    cfg = load_config(path)
    assert cfg.data["gcode"]["arc_chord_tolerance_mm"] == cfg.arc_chord_tolerance_mm == 0.05
    assert cfg.data["gcode"]["dwell_p_units"] == cfg.dwell_p_units == "unknown"


def test_data_is_the_parsed_toml():
    cfg = load_config(MOCK_CONFIG)
    assert cfg.data == tomllib.loads(MOCK_CONFIG.read_text(encoding="utf-8"))
    assert cfg.data["base"]["frame"]["x"] == 874.8


def test_settings_values_are_read():
    cfg = parse_config('[gcode]\narc_chord_tolerance_mm = 0.2\ndwell_p_units = "ms"\n[krl]\nmax_motions_per_module = 10\n')
    assert (cfg.arc_chord_tolerance_mm, cfg.dwell_p_units, cfg.max_motions_per_module) == (0.2, "ms", 10)


@pytest.mark.parametrize(
    "text, code",
    [
        ("[gcode]\narc_chord_tolerance_mm = 0\n", "CFG_VALUE"),
        ("[gcode]\narc_chord_tolerance_mm = -1\n", "CFG_VALUE"),
        ('[gcode]\narc_chord_tolerance_mm = "fine"\n', "CFG_VALUE"),
        ("[gcode]\narc_chord_tolerance_mm = nan\n", "CFG_VALUE"),
        ('[gcode]\ndwell_p_units = "seconds"\n', "CFG_VALUE"),
        ('[gcode]\nassume_mm_if_no_units = "yes"\n', "CFG_VALUE"),
        ("[krl]\nmax_motions_per_module = 0\n", "CFG_VALUE"),
        ("[krl]\nmax_motions_per_module = 10.5\n", "CFG_VALUE"),
        ("[gcode]\ndwell_units = \"s\"\n", "CFG_UNKNOWN_KEY"),
        ('gcode = "x"\n', "CFG_VALUE"),
        ('markers = "M100"\n', "CFG_VALUE"),
        ('[markers]\nstatus = "mock"\ndeposit_on = 100\ndeposit_off = "M101"\n', "CFG_MARKERS"),
    ],
)
def test_bad_settings_are_config_errors(text, code):
    with pytest.raises(ConversionError) as e:
        parse_config(text)
    assert e.value.stage == "config"
    assert e.value.errors[0].code == code
