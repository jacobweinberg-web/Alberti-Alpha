import json
import math

import pytest

from tcad.structures import analyze


BEAM = dict(schema="tcad.cantilever/1", length_mm=200, width_mm=20, height_mm=10, tip_force_n=100,
            young_modulus_mpa=200000, yield_strength_mpa=250, tangent_modulus_mpa=2000, density_kg_m3=7850)


def solve(**changes):
    return analyze({**BEAM, **changes})


def test_linear_tip_force_and_unloaded_mode_in_si_units():
    r = solve()
    assert r["engineering_verification"] is False
    assert not r["yielded"]
    assert r["root_stress_mpa"] == pytest.approx(60)
    assert r["yield_safety_factor"] == pytest.approx(250/60)
    assert r["tip_deflection_mm"] == pytest.approx(0.8)
    assert r["tip_rotation_rad"] == pytest.approx(0.006)
    assert r["residual_tip_deflection_mm"] == 0
    assert r["first_bending_hz"] == pytest.approx(203.84518)
    assert solve(length_mm=400)["first_bending_hz"] == pytest.approx(r["first_bending_hz"]/4)
    assert solve(density_kg_m3=31400)["first_bending_hz"] == pytest.approx(r["first_bending_hz"]/2)
    unloaded = solve(tip_force_n=0)
    assert unloaded["first_bending_hz"] == r["first_bending_hz"]
    assert unloaded["yield_safety_factor"] is None
    json.dumps(unloaded, allow_nan=False)


def test_perfect_plastic_rectangle_with_half_depth_elastic_core():
    # At twice the yield curvature the elastic core carries one quarter
    # of My and the two yielded strips carry 9/8 My.
    r = solve(yield_strength_mpa=240, tangent_modulus_mpa=0, tip_force_n=550)
    assert r["yielded"]
    assert r["root_curvature_per_mm"] == pytest.approx(0.00048)
    assert r["root_stress_mpa"] == pytest.approx(240)
    assert r["residual_root_stress_mpa"] == pytest.approx(-90)
    assert r["residual_root_curvature_per_mm"] == pytest.approx(0.00015)
    # Virtual work using the ideal-plastic core depth along the beam.
    n = 20000
    def curvature(t):
        m = 1.375*t
        return 0.00024 * (m if m <= 1 else 1/math.sqrt(3 - 2*m))
    offsets = [(i + 0.5)/n for i in range(n)]
    expected = 200**2 * sum(t*curvature(t) for t in offsets)/n
    assert r["tip_deflection_mm"] == pytest.approx(expected, rel=1e-7)
    assert r["residual_tip_deflection_mm"] == pytest.approx(expected - 4.4, rel=1e-6)


def test_hardened_section_recovers_applied_moment_and_retains_permanent_set():
    r = solve(tip_force_n=500)
    k = r["root_curvature_per_mm"]
    n = 10000
    dy = 5/n
    moment = 0
    for i in range(n):
        y = (i + 0.5)*dy
        strain = k*y
        stress = min(200000*strain, 250 + 2000*(strain - 0.00125))
        moment += 2*20*dy*y*stress
    assert moment == pytest.approx(500*200, rel=1e-7)
    assert 250 < r["root_stress_mpa"] < r["linear_root_stress_mpa"]
    assert 0 < r["residual_tip_deflection_mm"] < solve(tip_force_n=500, tangent_modulus_mpa=0)["residual_tip_deflection_mm"]


@pytest.mark.parametrize("changes", [
    {"length_mm": 90}, {"height_mm": 0}, {"tangent_modulus_mpa": 200000},
    {"density_kg_m3": float("inf")}, {"yield_strength_mpa": float("nan")},
    {"tip_force_n": True}, {"width_mm": "20"}, {"tip_mass_g": 50},
    {"tip_force_n": -1}, {"schema": "tcad.cantilever/2"}, {"length_mm": 1e300},
])
def test_refuse_invalid_inputs(changes):
    with pytest.raises(ValueError):
        solve(**changes)


def test_refuse_collapse_large_strain_and_large_rotation():
    with pytest.raises(ValueError, match="collapse"):
        solve(tip_force_n=600, yield_strength_mpa=240, tangent_modulus_mpa=0)
    with pytest.raises(ValueError, match="strain"):
        solve(tip_force_n=800)
    with pytest.raises(ValueError, match="rotation"):
        solve(length_mm=1500, tip_force_n=40)
