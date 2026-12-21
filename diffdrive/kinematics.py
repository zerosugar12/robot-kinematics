import os

"""Kinematika robot differential drive."""
import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan roda kiri/kanan (m/s) -> kecepatan linier v (m/s) dan sudut w (rad/s)."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(x: float, y: float, theta: float, v: float, w: float, dt: float):
    """Perbarui pose (x, y, theta) dengan integrasi Euler selama dt detik."""
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(math.sin(theta + w * dt), math.cos(theta + w * dt))
    return x, y, theta


def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Skalakan kedua roda secara proporsional agar tidak melebihi v_max.

    Rasio kiri/kanan dipertahankan sehingga arah belok robot tidak berubah.
    """
    peak = max(abs(v_left), abs(v_right))
    if peak <= v_max:
        return v_left, v_right
    k = v_max / peak
    return v_left * k, v_right * k


def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    if wheel_base <= 0:
        raise ValueError("wheel_base harus lebih besar dari 0")
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right


def odometry_from_ticks(
    ticks_l: float,
    ticks_r: float,
    ticks_per_rev: float,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Perubahan tick encoder kiri/kanan -> jarak tempuh (m) dan perubahan sudut (rad).

    Jarak tempuh adalah panjang lintasan titik tengah robot dan perubahan sudut
    bernilai positif untuk putaran berlawanan arah jarum jam.
    """
    meters_per_tick = 2.0 * math.pi * wheel_radius / ticks_per_rev
    d_left = ticks_l * meters_per_tick
    d_right = ticks_r * meters_per_tick
    d = (d_right + d_left) / 2.0
    dtheta = (d_right - d_left) / wheel_base
    return d, dtheta
