from pathlib import Path

import pytest

from arc3d_krl.config import Markers, load_config

ROOT = Path(__file__).resolve().parents[1]
MOCK_CONFIG = ROOT / "config" / "mock_cell.toml"
TEMPLATE_CONFIG = ROOT / "config" / "cell.template.toml"
SQUARE = ROOT / "examples" / "square.gcode"
ARCS = ROOT / "examples" / "two_layer_arcs.gcode"
ERRORS = ROOT / "examples" / "errors.gcode"
GOLDEN = Path(__file__).resolve().parent / "golden"

MARKERS = Markers(("M", 100.0), ("M", 101.0))

# Wraps a body in the minimum header/footer so error tests stay short.
HEADER = "G21\nG90\nG0 X10 Y10 Z5\n"

# SYNTHETIC robot model for tests: plausible KUKA-like numbers, not the real arm.
SYNTH_DIMS = {"d1": 520.0, "a1": 160.0, "a2": 780.0, "a3": -150.0, "d4": 820.0, "d6": 150.0}
LIMITS = [[-170, 170], [-195, 40], [-115, 150], [-185, 185], [-120, 120], [-350, 350]]


def robot_toml(status="mock", extra=""):
    signed = 'verified_by = "test"\nverified_on = 2026-01-01\n' if status == "verified" else ""
    dims = ", ".join(f"{k} = {v}" for k, v in SYNTH_DIMS.items())
    return (
        f'[robot]\nstatus = "{status}"\n{signed}name = "synthetic test arm"\nsource = "tests (synthetic)"\n'
        f"dims = {{ {dims} }}\njoint_limits_deg = {LIMITS}\n{extra}"
    )


def process_toml(status="mock", width=6.0, height=2.0, clearance=2.0):
    signed = 'verified_by = "test"\nverified_on = 2026-01-01\n' if status == "verified" else ""
    return (
        f'[process]\nstatus = "{status}"\n{signed}bead_width_mm = {width}\nbead_height_mm = {height}\n'
        f"clearance_mm = {clearance}\n"
    )


def cell_toml(status="mock", boxes='{ name = "table", min = [400.0, -400.0, 0.0], max = [1200.0, 400.0, 400.0] }'):
    signed = 'verified_by = "test"\nverified_on = 2026-01-01\n' if status == "verified" else ""
    return f'[cell]\nstatus = "{status}"\n{signed}boxes = [ {boxes} ]\n'


@pytest.fixture
def mock_cfg():
    return load_config(MOCK_CONFIG)


@pytest.fixture
def square_text():
    return SQUARE.read_text(encoding="utf-8")
