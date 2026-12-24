"""Kinematika robot differential drive."""

import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan roda kiri/kanan (m/s) -> kecepatan linier v (m/s) dan sudut w (rad/s)"""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w

def integrate_pose(x: float, y: float, theta: float, v: float, w: float, dt:float):
    """Perbaharui pose (x,y, theta) dengan integrasi Euler selama dt detik."""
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
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right

def odometry_from_ticks(
    ticks_l: int,
    ticks_r: int,
    ticks_per_rev: int,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Hitung perpindahan linear dan perubahan orientasi dari tick encoder."""

    if ticks_per_rev <= 0:
        raise ValueError("ticks_per_rev harus lebih besar dari nol")

    if wheel_radius <= 0:
        raise ValueError("wheel_radius harus lebih besar dari nol")

    if wheel_base <= 0:
        raise ValueError("wheel_base harus lebih besar dari nol")

    distance_per_tick = 2.0 * math.pi * wheel_radius / ticks_per_rev

    d_left = ticks_l * distance_per_tick
    d_right = ticks_r * distance_per_tick

    delta_s = (d_left + d_right) / 2.0
    delta_theta = (d_right - d_left) / wheel_base

    return delta_s, delta_theta
