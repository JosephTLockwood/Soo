"""[process] weld parameters (recorded in the KRL header, wire checked against the bead size) and
[krl] part_halt (the HALT at the start of each part module)."""

import math

import pytest

from arc3d_krl.analysis import analyze
from arc3d_krl.config import parse_config
from arc3d_krl.diagnostics import ConversionError
from arc3d_krl.plan import plan
from arc3d_krl.toolpath import build_toolpath_for

import krl_check
from conftest import ARCS, MOCK_CONFIG, SQUARE

BEAD = "bead_height_mm = 2.0\n"


def _cfg(extra: str = "", *replace: tuple[str, str]):
    text = MOCK_CONFIG.read_text(encoding="utf-8").replace(BEAD, BEAD + extra)
    for old, new in replace:
        assert old in text
        text = text.replace(old, new)
    return parse_config(text)


def test_no_weld_parameters_by_default():
    wp = _cfg().weld_parameters()
    assert wp.summary() == "" and wp.wire_mm3_per_min() is None


def test_weld_parameters_are_read():
    cfg = _cfg('wire_diameter_mm = 1.2\nwire_feed_m_min = 5\ncurrent_a = 150\nvoltage_v = 20.5\n'
               'job_number = 12\nshielding_gas = "example gas"\ngas_flow_l_min = 15\n')
    wp = cfg.weld_parameters()
    assert (wp.wire_diameter_mm, wp.wire_feed_m_min, wp.current_a, wp.voltage_v) == (1.2, 5.0, 150.0, 20.5)
    assert (wp.job_number, wp.shielding_gas, wp.gas_flow_l_min) == (12, "example gas", 15.0)
    assert wp.wire_mm3_per_min() == pytest.approx(math.pi * 0.6**2 * 5000)
    assert wp.summary() == "wire 1.2 mm, wire feed 5 m/min, 150 A, 20.5 V, job 12, gas example gas, gas flow 15 l/min"


@pytest.mark.parametrize(
    "line, code",
    [
        ("wire_diameter_mm = 0\n", "CFG_VALUE"),
        ("wire_feed_m_min = 5000\n", "CFG_VALUE"),  # mm/min typed for m/min
        ('current_a = "150"\n', "CFG_VALUE"),
        ("voltage_v = nan\n", "CFG_VALUE"),
        ("job_number = 1.5\n", "CFG_VALUE"),
        ("job_number = true\n", "CFG_VALUE"),
        ('shielding_gas = ""\n', "CFG_VALUE"),
        ("gas_flow_l_min = -1\n", "CFG_VALUE"),
        ("wire_speed = 5\n", "CFG_UNKNOWN_KEY"),
    ],
)
def test_bad_weld_parameters_are_config_errors(line, code):
    with pytest.raises(ConversionError) as e:
        _cfg(line)
    assert e.value.errors[0].code == code


def _overfill(cfg):
    text = SQUARE.read_text(encoding="utf-8")
    return [d for d in plan(build_toolpath_for(text, cfg), cfg).diagnostics if d.code == "PLAN_BEAD_OVERFILL"]


def test_wire_fed_is_checked_against_the_bead():
    """The square welds at F600 and the mock bead is 6 x 2 mm = 12 mm2, so it holds at most
    12 * 600 = 7200 mm3 of wire a minute: 1.2 mm wire (1.131 mm2) up to 6.37 m/min."""
    assert _overfill(_cfg()) == []  # nothing given, nothing checked
    assert _overfill(_cfg("wire_diameter_mm = 1.2\n")) == []  # needs the feed too
    assert _overfill(_cfg("wire_diameter_mm = 1.2\nwire_feed_m_min = 6.3\n")) == []
    (w,) = _overfill(_cfg("wire_diameter_mm = 1.2\nwire_feed_m_min = 6.4\n"))
    assert w.severity.value == "warning" and "12.1 mm2" in w.message and "at most 12.0 mm2" in w.message
    assert "F600" in w.message


def test_weld_parameters_are_in_the_krl_header():
    text = SQUARE.read_text(encoding="utf-8")
    plain = analyze(text, _cfg(), None, SQUARE.name)["krl"]["modules"][0]["src"]
    assert "Weld parameters" not in plain
    cfg = _cfg('wire_diameter_mm = 1.2\nwire_feed_m_min = 5\njob_number = 12\n')
    v = analyze(text, cfg, None, SQUARE.name)
    src = v["krl"]["modules"][0]["src"]
    assert "; Weld parameters ([process], MOCK):\r\n;   wire 1.2 mm, wire feed 5 m/min, job 12\r\n" in src
    assert "none of them is sent to the power source" in src
    krl_check.simulate(v["krl"]["modules"])  # still only comments and known statements


def test_part_halt_is_on_by_default_and_can_be_switched_off():
    text = ARCS.read_text(encoding="utf-8")
    small = ("max_motions_per_module = 5000", "max_motions_per_module = 50")
    on = _cfg("", small)
    assert on.part_halt is True
    v = analyze(text, on, None, ARCS.name)
    main, *parts = v["krl"]["modules"]
    assert parts and all("\r\nHALT\r\n" in p["src"] for p in parts)

    off = _cfg("", (small[0], small[1] + "\npart_halt = false"))
    assert off.part_halt is False
    v = analyze(text, off, None, ARCS.name)
    main, *parts = v["krl"]["modules"]
    assert "\r\nHALT\r\n" in main["src"]  # the main module still stops before anything moves
    assert parts and not any("\r\nHALT\r\n" in p["src"] for p in parts)
    assert all("it has NO HALT" in p["src"] for p in parts)
    with pytest.raises(AssertionError):
        krl_check.simulate(v["krl"]["modules"])  # the default reader expects the HALTs
    off_sim = krl_check.simulate(v["krl"]["modules"], part_halt=False)
    on_sim = krl_check.simulate(analyze(text, on, None, ARCS.name)["krl"]["modules"])
    assert [l["pose"] for l in off_sim["lins"]] == [l["pose"] for l in on_sim["lins"]]

    with pytest.raises(ConversionError):
        _cfg("", (small[0], small[0] + '\npart_halt = "no"'))
