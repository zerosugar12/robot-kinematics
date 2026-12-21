import math

import pytest

from diffdrive.kinematics import (
    forward,
    integrate_pose,
    inverse,
    odometry_from_ticks,
    saturate,
)

L = 0.30  # jarak antar-roda (m)


def test_maju_lurus():
    v, w = forward(0.5, 0.5, L)
    assert v == pytest.approx(0.5)
    assert w == pytest.approx(0.0)


def test_putar_di_tempat():
    v, w = forward(-0.15, 0.15, L)
    assert v == pytest.approx(0.0)
    assert w == pytest.approx(1.0)


def test_integrasi_seperempat_lingkaran():
    x = y = th = 0.0
    for _ in range(1000):  # w = pi/2 rad/s selama 1 s
        x, y, th = integrate_pose(x, y, th, 0.0, math.pi / 2, 0.001)
    assert th == pytest.approx(math.pi / 2, abs=1e-6)


def test_saturasi_menjaga_rasio():
    vl, vr = saturate(0.5, 1.0, 0.8)
    assert vr == pytest.approx(0.8)
    assert vl / vr == pytest.approx(0.5)


def test_inverse_kebalikan_forward():
    vl, vr = inverse(0.4, 0.8, L)
    v, w = forward(vl, vr, L)
    assert (v, w) == (pytest.approx(0.4), pytest.approx(0.8))


def test_odometri_maju_lurus_satu_putaran():
    d, dtheta = odometry_from_ticks(1000, 1000, 1000, 0.05, L)
    assert d == pytest.approx(2 * math.pi * 0.05)
    assert dtheta == pytest.approx(0.0)


def test_odometri_berbelok():
    ticks_l, ticks_r = 100, 300
    ticks_per_rev, wheel_radius = 1000, 0.05
    d_left = ticks_l * 2 * math.pi * wheel_radius / ticks_per_rev
    d_right = ticks_r * 2 * math.pi * wheel_radius / ticks_per_rev
    d, dtheta = odometry_from_ticks(
        ticks_l, ticks_r, ticks_per_rev, wheel_radius, L
    )
    assert d == pytest.approx((d_left + d_right) / 2.0)
    assert dtheta == pytest.approx((d_right - d_left) / L)


def test_odometri_tanpa_pergerakan():
    d, dtheta = odometry_from_ticks(0, 0, 1000, 0.05, L)
    assert (d, dtheta) == (pytest.approx(0.0), pytest.approx(0.0))


def test_inverse_wheel_base_tidak_valid():
    with pytest.raises(ValueError):
        inverse(0.4, 0.8, 0.0)


def test_saturasi_tidak_mengubah_jika_di_bawah_batas():
    vl, vr = saturate(0.3, 0.6, 0.8)
    assert (vl, vr) == (pytest.approx(0.3), pytest.approx(0.6))


def test_saturasi_arah_negatif():
    vl, vr = saturate(-0.5, -1.0, 0.8)
    assert vr == pytest.approx(-0.8)
    assert vl / vr == pytest.approx(0.5)
