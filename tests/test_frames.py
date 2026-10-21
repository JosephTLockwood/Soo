import itertools

import pytest

from arc3d_krl.frames import Frame, abc_to_matrix, matrix_to_abc, matvec


def test_b90_points_tool_x_down():
    assert matvec(abc_to_matrix(0, 90, 0), (1, 0, 0)) == pytest.approx((0, 0, -1), abs=1e-12)


@pytest.mark.parametrize("a, b, c", list(itertools.product([-170, -45, 0, 30, 179], [-80, -10, 0, 45, 85], [-120, 0, 60])))
def test_abc_roundtrip(a, b, c):
    m1 = abc_to_matrix(a, b, c)
    m2 = abc_to_matrix(*matrix_to_abc(m1))
    for r1, r2 in zip(m1, m2):
        assert r1 == pytest.approx(r2, abs=1e-9)


def test_compose_translation_and_rotation():
    work = Frame(100, 0, 0, 90, 0, 0)  # rotated 90 deg about Z
    p = work.compose(Frame(10, 0, 0, 0, 90, 0))
    assert (p.x, p.y, p.z) == pytest.approx((100, 10, 0))
    # Tool X still points straight down after composing.
    assert matvec(abc_to_matrix(p.a, p.b, p.c), (1, 0, 0)) == pytest.approx((0, 0, -1), abs=1e-9)


@pytest.mark.parametrize("f", [Frame(874.8, -863.6, 419.1), Frame(100, -20, 5, 90, 0, 0), Frame(1, 2, 3, -30, 40, 120)])
def test_inverse_undoes_apply(f):
    p = (12.5, -7.0, 33.0)
    assert f.inverse().apply(f.apply(p)) == pytest.approx(p, abs=1e-9)
    assert f.apply(f.inverse().apply(p)) == pytest.approx(p, abs=1e-9)
    ident = f.compose(f.inverse())
    assert (ident.x, ident.y, ident.z, ident.a, ident.b, ident.c) == pytest.approx((0, 0, 0, 0, 0, 0), abs=1e-9)


def test_inverse_of_translation_and_yaw():
    inv = Frame(100, 0, 0, 90, 0, 0).inverse()
    # Parent origin seen from a frame 100 mm along X and turned 90 deg about Z.
    assert inv.apply((0, 0, 0)) == pytest.approx((0, 100, 0), abs=1e-9)
    assert inv.a == pytest.approx(-90)
