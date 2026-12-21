import math

import pytest

from alberti_physics.contact_calibration import Measurements, fit
from alberti_physics.dynamic_rocking import Edge, simulate
from alberti_physics.support import Support


def test_symmetric_edge_compression_matches_vertical_oscillator():
    body = Support(2., -.02, .02, .08, .006)
    edge = Edge(20_000., 0., 0.)
    result = simulate(body, 0., negative_edge=edge, positive_edge=edge, duration_s=.035)
    for row in result["trace"]:
        compression = body.mass_kg*9.81/(2*edge.stiffness_n_m) * (
            1 - math.cos(math.sqrt(2*edge.stiffness_n_m/body.mass_kg)*row["time_s"]))
        assert row["com_z_m"] == pytest.approx(body.height_m - compression, abs=2e-10)
        assert [load["normal_n"] for load in row["edges"]] == pytest.approx(
            [edge.stiffness_n_m*compression]*2, abs=4e-6)
        assert row["angle_rad"] == pytest.approx(0., abs=1e-12)


def test_slide_deformation_and_energy_balance_under_step_refinement():
    body = Support(2., -.03, .02, .08, .006)
    left, right = Edge(20_000., 12., .1), Edge(35_000., 20., .05)
    results = [simulate(body, .06, negative_edge=left, positive_edge=right, duration_s=.24,
                        max_step_s=step) for step in (.001, .0005)]
    coarse, fine = [result["summary"] for result in results]
    assert coarse["displacement_m"] == pytest.approx(fine["displacement_m"], abs=1e-7)
    assert abs(fine["displacement_m"]) > 1e-4
    assert fine["max_sampled_energy_residual_j"] < 1e-7
    assert fine["dissipated_energy_j"] > 0
    assert min(fine["peak_sampled_compression_m"]) > 0
    assert all(load["tangent_n"]*load["slip_speed_m_s"] <= 0
               for row in results[1]["trace"] for load in row["edges"])
    frictionless = simulate(body, .06, negative_edge=Edge(20_000., 12., 0.),
                            positive_edge=Edge(35_000., 20., 0.), duration_s=.24)
    assert frictionless["summary"]["displacement_m"] == pytest.approx(0., abs=1e-12)


def _contact_fit(*trials):
    return fit(Measurements(
        protocol="alberti.contact/1", interface="test edge", conditions="dry",
        source=dict(synthetic=True, description="force balance", instrument="analytic", recorded="fixture"),
        friction_speed_m_s=.002, traces=list(trials)))


def _compression(rows, *, role="fit", preload_n=0.):
    return dict(id=role, kind="compression", role=role, preload_n=preload_n,
                samples=[dict(indentation_mm=d, rate_mm_s=u, normal_n=n) for d, u, n in rows])


def test_calibrated_edges_reproduce_critical_settling_under_gravity():
    def trial(role, rows):
        return dict(id=role, kind="paired", role=role, samples=[
            dict(indentation_mm=d, rate_mm_s=u, normal_n=n, speed_mm_s=200, tangent_n=-n/5)
            for d, u, n in rows])

    fit_result = _contact_fit(trial("fit", [(1, 0, 10), (1, 50, 20), (1, -25, 5)]),
                              trial("held_out", [(2, -50, 10)]))
    edge = Edge(**fit_result["dynamic_edge"])
    body = Support(2., -.02, .02, .08, .006)
    result = simulate(body, 0., negative_edge=edge, positive_edge=edge,
                      friction_speed_m_s=fit_result["friction_speed_m_s"], duration_s=.08)
    # Two identical contacts on 2 kg give (D + 100)^2 x = g, initially at rest.
    for row in result["trace"]:
        t = row["time_s"]
        depth = 9.81e-4*(1 - (1 + 100*t)*math.exp(-100*t))
        reaction = 9.81*(1 + (100*t - 1)*math.exp(-100*t))
        assert body.height_m - row["com_z_m"] == pytest.approx(depth, abs=2e-10)
        assert [e["normal_n"] for e in row["edges"]] == pytest.approx([reaction]*2, abs=4e-6)


def test_separate_contact_fits_predict_paired_forces_without_held_out_leakage():
    # At zero indentation a closing dashpot carries 6 N. Across a gap it carries none.
    compression = _compression([(1, 0, 20), (1, 500, 26), (1, -500, 14),
                                (0, 500, 6), (-.1, 500, 0), (.1, -500, 0)])
    speed = 2*math.atanh(.5)  # mm/s for half of the sliding limit
    sliding = dict(id="slide", kind="sliding", role="fit", samples=[
        dict(normal_n=10, speed_mm_s=speed, tangent_n=-1.5),
        dict(normal_n=5, speed_mm_s=-speed, tangent_n=.75)])
    onset = dict(id="pull", kind="breakaway", role="fit", samples=[dict(normal_n=10, threshold_n=5)])
    paired = dict(id="both", kind="paired", role="held_out", samples=[
        dict(indentation_mm=1, rate_mm_s=0, normal_n=100, speed_mm_s=speed, tangent_n=-15)])
    repeat = dict(id="repeat", kind="breakaway", role="held_out", samples=[dict(normal_n=20, threshold_n=9)])
    result = _contact_fit(compression, sliding, onset, paired, repeat)
    params = result["parameters"]
    assert (params["stiffness_n_m"], params["damping_ns_m"], params["friction"],
            params["static_friction"]) == pytest.approx((20_000, 12, .3, .5))
    assert Edge(**result["dynamic_edge"]).friction == params["friction"]
    normal, slide, _, both, pull = result["traces"]
    assert normal["normal"]["max_abs_n"] < 1e-10
    assert slide["tangent_given_normal"]["max_abs_n"] < 1e-10
    assert both["normal"]["bias_n"] == pytest.approx(-80)
    assert both["tangent_given_normal"]["max_abs_n"] < 1e-10
    assert both["tangent"]["bias_n"] == pytest.approx(12)
    assert pull["breakaway"]["bias_n"] == pytest.approx(1)

    paired["samples"][0].update(indentation_mm=2, normal_n=5, speed_mm_s=20, tangent_n=-1)
    repeat["samples"][0].update(normal_n=40, threshold_n=8)
    changed = _contact_fit(compression, sliding, onset, paired, repeat)
    assert changed["parameters"] == params
    assert changed["fit_ranges"] == result["fit_ranges"]


def test_preloaded_unloading_identifies_damping_even_when_a_spring_alone_cannot_fit():
    unload = _compression([(.1, -500, 6), (.2, -500, 8), (.3, -500, 10)], preload_n=10)
    check = _compression([(1, 500, 36)], preload_n=10, role="held_out")
    result = _contact_fit(unload, check)
    assert result["parameters"]["spring_only_n_m"] == 0
    assert result["traces"][1]["normal"]["max_abs_n"] < 1e-10


def test_preload_cancellation_at_touch_preserves_dashpot_force_only_until_a_gap_opens():
    rows = [(-.7, 500, 6), (.2, 0, 18), (.3, -500, 14), (.3, 100, 21.2)]
    check = _compression([(-.7, 500, 6), (-.701, 500, 0)], preload_n=14, role="held_out")
    result = _contact_fit(_compression(rows, preload_n=14), check)
    assert result["traces"][1]["normal"]["max_abs_n"] < 1e-10


def test_clipped_or_held_out_samples_cannot_supply_missing_fit_information():
    proportional = _compression([(1, 500, 26), (2, 1000, 52), (3, 1500, 78), (.1, -500, 0)])
    with pytest.raises(ValueError, match="cannot be distinguished"):
        _contact_fit(proportional, _compression([(1, 0, 20)], role="held_out"))
    moving = dict(id="both", kind="paired", role="held_out", samples=[
        dict(indentation_mm=1, rate_mm_s=0, normal_n=20, speed_mm_s=20, tangent_n=-6)])
    normal = _compression([(1, 0, 20), (1, 500, 26), (1, -500, 14)])
    with pytest.raises(ValueError, match="sliding"):
        _contact_fit(normal, moving)
    stationary = dict(id="rest", kind="sliding", role="fit",
                      samples=[dict(normal_n=10, speed_mm_s=0, tangent_n=0)])
    with pytest.raises(ValueError, match="load or motion"):
        _contact_fit(normal, stationary, moving)


def test_a_spring_curve_does_not_establish_damping_or_permit_a_split_run():
    curve = _compression([(1, 0, 10), (2, 0, 20), (3, 0, 30)])
    for row in curve["samples"]:
        del row["rate_mm_s"]
    check = _compression([(4, 0, 41)], role="held_out")
    data = dict(protocol="alberti.contact/1", interface="plate", conditions="quasistatic",
                source=dict(synthetic=True, description="spring only", instrument="analytic", recorded="fixture"),
                traces=[curve, check])
    with pytest.raises(ValueError, match="rate_mm_s"):
        Measurements(**data)
    result = fit(Measurements(**data, normal_model="spring"))
    assert result["parameters"]["stiffness_n_m"] == pytest.approx(10_000)
    assert "damping_ns_m" not in result["parameters"]
    assert "rate_m_s" not in result["fit_ranges"]
    assert result["traces"][1]["normal"]["bias_n"] == pytest.approx(-1)
    curve["run_id"] = check["run_id"] = "same"
    with pytest.raises(ValueError, match="same side"):
        Measurements(**data, normal_model="spring")
