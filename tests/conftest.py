import re
from pathlib import Path

import pytest

from arc3d_krl.config import Markers, load_config, parse_config

ROOT = Path(__file__).resolve().parents[1]
MOCK_CONFIG = ROOT / "config" / "mock_cell.toml"
TEMPLATE_CONFIG = ROOT / "config" / "cell.template.toml"
SQUARE = ROOT / "examples" / "square.gcode"
ARCS = ROOT / "examples" / "two_layer_arcs.gcode"
ERRORS = ROOT / "examples" / "errors.gcode"
GOLDEN = Path(__file__).resolve().parent / "golden"

MARKERS = Markers(("M", 100.0), ("M", 101.0))


def api_view(client, response, headers):
    """The session of an API response as Session.view() made it: its tables (moves, robot samples,
    KRL trace, overhang) and long texts read back from /api/buffers (docs/API.md "Binary view data")."""
    from arc3d_krl.app.buffers import unpack_view

    assert response.status_code == 200, response.text
    return unpack_view(response.json(), lambda digest: client.get(f"/api/buffers/{digest}", headers=headers).content)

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


@pytest.fixture(scope="session")
def _user_data(tmp_path_factory):
    return tmp_path_factory.mktemp("appdata")


@pytest.fixture(autouse=True)
def _isolated_user_data(monkeypatch, _user_data):
    """Tests never read or write the real %APPDATA% (settings, imported packs): the CLI and the
    app register the user's pack library globally."""
    from arc3d_krl import robots

    monkeypatch.setenv("APPDATA", str(_user_data))
    monkeypatch.setattr(robots, "_custom", None)


@pytest.fixture(autouse=True)
def _fresh_toolpath_cache():
    """analysis reuses the last toolpath; tests that patch the G-code stage must not get another
    test's cached one."""
    from arc3d_krl import analysis

    analysis._TOOLPATH_CACHE.clear()
    yield
    analysis._TOOLPATH_CACHE.clear()


@pytest.fixture
def mock_cfg():
    """The mock cell as most tests were written for it: straight placeholder torch, A = 0.
    Tests about the SHIPPED tool and orientation read MOCK_CONFIG directly."""
    return parse_config(legacy_tool(MOCK_CONFIG.read_text(encoding="utf-8")), MOCK_CONFIG)


@pytest.fixture
def shipped_cfg():
    return load_config(MOCK_CONFIG)


@pytest.fixture
def square_text():
    return SQUARE.read_text(encoding="utf-8")


# The shipped mock puts G-code 0,0 at the table centre. Geometry tests written for the
# earlier corner origin use this variant so their positions keep their meaning.
WORK_CENTRE = "frame = { x = 304.8, y = 457.2, z = 0.0, a = 0.0, b = 0.0, c = 0.0 }"
LIMITS_CENTRE = ("work_volume_min = [-304.8, -457.2, 0.0]", "work_volume_max = [304.8, 457.2, 600.0]")
LIMITS_CORNER = ("work_volume_min = [0.0, 0.0, 0.0]", "work_volume_max = [609.6, 914.4, 600.0]")


def corner_origin(text: str) -> str:
    assert WORK_CENTRE in text and all(line in text for line in LIMITS_CENTRE)
    text = text.replace(WORK_CENTRE, "frame = { x = 0.0, y = 0.0, z = 0.0, a = 0.0, b = 0.0, c = 0.0 }")
    for centre, corner in zip(LIMITS_CENTRE, LIMITS_CORNER):
        text = text.replace(centre, corner)
    return text


# [tool] torch geometry (cell CAD, docs/cell_cad_findings.md section 10). The shipped mock has the
# CAD-nominal TCP and torch capsules in KUKA's $FLANGE convention (Z out of the flange). Geometry
# tests written for the earlier straight 400 mm placeholder, in Soo's internal flange frame (X out)
# and with orientation A = 0, use legacy_tool(); capsule tests use with_nominal_tcp().
PLACEHOLDER_TCP = "frame = { x = 400.0, y = 0.0, z = 0.0, a = 0.0, b = 0.0, c = 0.0 }"
NOMINAL_TCP = "frame = { x = 306.6, y = 0.0, z = -107.0, a = 0.0, b = 45.0, c = 0.0 }"  # internal frame
NOMINAL_TCP_KUKA = "frame = { x = 107.0, y = 0.0, z = 306.6, a = 0.0, b = -45.0, c = 0.0 }"
NL = chr(10)
CAPSULES_INTERNAL = (
    "torch_capsules = [" + NL
    + '  { name = "body", a = [0.0, 0.0, 0.0], b = [100.0, 0.0, 0.0], radius = 58.0 },' + NL
    + '  { name = "neck", a = [100.0, 0.0, 0.0], b = [251.45, 0.0, -51.85], radius = 36.0 },' + NL
    + '  { name = "nozzle", a = [251.45, 0.0, -51.85], b = [294.58, 0.0, -94.98], radius = 13.0 },' + NL
    + "]" + NL
)
ORIENT_LEGACY = "a = 0.0" + NL + "b = 90.0"
_CAPSULES_BLOCK = re.compile(r"^torch_capsules = \[\n(?:  .*\n)*\]\n", re.M)
_ORIENT_A = re.compile(r"(?m)^(\[orientation\][\s\S]*?^)a = [-0-9.]+")


def without_torch(text: str) -> str:
    """Config text without [tool] torch_model / torch_capsules: the torch is its centre line."""
    out = re.sub(r"^torch_model = .*\n", "", text, flags=re.M)
    return _CAPSULES_BLOCK.sub("", out)


def legacy_tool(text: str) -> str:
    """The [tool] the older geometry tests were written for: straight 400 mm placeholder TCP and
    capsules in the internal flange frame (flange_convention = "x_out"), orientation A = 0."""
    if 'flange_convention = "x_out"' in text:
        return text
    assert NOMINAL_TCP_KUKA in text
    text = text.replace(NOMINAL_TCP_KUKA, PLACEHOLDER_TCP + NL + 'flange_convention = "x_out"')
    text = _CAPSULES_BLOCK.sub(lambda m: CAPSULES_INTERNAL, text, count=1)
    return _ORIENT_A.sub(lambda m: m.group(1) + "a = 0.0", text, count=1)


def with_nominal_tcp(text: str) -> str:
    """Legacy (internal frame, A = 0) with the TCP at the CAD wire tip."""
    return legacy_tool(text).replace(PLACEHOLDER_TCP, NOMINAL_TCP)


@pytest.fixture
def centreline_cfg():
    """The mock cell with the torch as its centre line (no torch_capsules)."""
    return parse_config(without_torch(legacy_tool(MOCK_CONFIG.read_text(encoding="utf-8"))))


@pytest.fixture
def nominal_torch_cfg():
    """The mock cell with the torch capsules AND the TCP at their wire tip (CAD nominal)."""
    return parse_config(with_nominal_tcp(MOCK_CONFIG.read_text(encoding="utf-8")))
