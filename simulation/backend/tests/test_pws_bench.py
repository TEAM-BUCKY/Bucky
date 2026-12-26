"""The four PWS experiments: known answers and repeatability."""
from __future__ import annotations

from bucky.lab import registry
from bucky.lab.experiments import get_experiment
from bucky.lab.runner import build_executor, run_sweep


def episode(fw, module, kind, experiment, grid, params=None, index=0, seed=0):
    registry.discover()
    exp = get_experiment(experiment)(**grid)
    scenario = exp.scenarios()[index]
    ex = build_executor(kind, module, params, None, seed + scenario["id"])
    return exp.run_episode(ex, scenario)["metrics"]


def test_matching_minimum_pwm_drives_straight(fw):
    grid = {"angle_step_deg": 45.0, "speeds": [0.6]}
    good = episode(fw, "wheel_formula", "pws_direction", "wheel_direction", grid,
                   {"min_pwm": 0.382}, index=1)
    robot = episode(fw, "wheel_formula", "pws_direction", "wheel_direction", grid, index=1)
    assert good["direction_error_deg"] < 0.1 < 3.0 < robot["direction_error_deg"]


def test_fit_beats_the_strongest_sensor(fw):
    grid = {"angles": 4, "frames": 3, "distances_cm": [40.0]}
    runs = {name: [episode(fw, "ir_ball", "pws_ir", "ir_fit", grid, params, index=i)
                   for i in range(4)]
            for name, params in (("fit", {"sigma_deg": 12.8}), ("strongest", {"method": "strongest"}))}
    assert all(m["valid"] == 1.0 for group in runs.values() for m in group)
    for key in ("angle_error_deg", "distance_error_cm"):
        fit, strongest = (sum(m[key] for m in runs[n]) / 4 for n in ("fit", "strongest"))
        assert fit < 0.5 * strongest


def test_exact_sonars_give_the_exact_position(fw):
    grid = {"step_cm": 60.0, "headings_deg": [0.0], "noise_cm": 0.0, "scale_error": 0.0}
    m = episode(fw, "sonar_formulas", "pws_sonar", "sonar_position", grid, index=3)
    assert m["position_error_cm"] < 0.05 and m["accepted"]


def test_position_filter_beats_the_raw_sonars(fw):
    grid = {"starts": 1, "duration_s": 2.5, "motion": "circle"}
    m = episode(fw, "pws_filters", "pws_filters", "filter_tracking", grid)
    assert m["position_pws_cm"] < m["position_raw_cm"] < m["position_average_cm"]
    again = episode(fw, "pws_filters", "pws_filters", "filter_tracking", grid)
    assert m == again


def test_sweep_does_not_depend_on_the_number_of_workers(fw):
    one, three = (run_sweep("sonar_formulas", kind="pws_sonar", experiment="sonar_position",
                            grid={"step_cm": 60.0, "headings_deg": [0.0, 20.0]}, workers=n)
                  for n in (1, 3))
    assert one["variants"][0]["records"] == three["variants"][0]["records"]
