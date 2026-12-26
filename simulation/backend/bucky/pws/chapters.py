"""One function per PWS chapter: run the measurement, then write the tables and graphs."""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from bucky.lab.optimize import run_optimize
from bucky.lab.runner import replay, run_sweep
from bucky.pws.report import Report

VERIFY_SEED = 1000
PWS_LOBE, SIM_LOBE = 15.3, 12.8


@dataclass
class Options:
    out: Path
    quick: bool = False
    seed: int = 0
    workers: int = 12
    measured: dict = field(default_factory=dict)
    log: object = print

    def settings(self, **extra) -> dict:
        d = asdict(self)
        d.pop("log")
        d.pop("out")
        return {**d, **extra}


def _records(variant: dict, key: str) -> dict:
    groups: dict = {}
    for r in variant["records"]:
        groups.setdefault(r["scenario"][key], []).append(r["metrics"])
    return dict(sorted(groups.items()))


def _mean(metrics: list[dict], key: str) -> float | None:
    values = [m[key] for m in metrics if m.get(key) is not None]
    return float(np.mean(values)) if values else None


def _max(metrics: list[dict], key: str) -> float | None:
    values = [m[key] for m in metrics if m.get(key) is not None]
    return float(np.max(values)) if values else None


def _pct(value: float | None) -> float | None:
    return None if value is None else 100.0 * value


def _dump(report: Report, name: str, sweeps: dict[str, dict]) -> None:
    """Every single episode, so the numbers in the tables can be recomputed."""
    rows, header = [], None
    for label, variant in sweeps.items():
        for r in variant["records"]:
            flat = {"variant": label}
            flat |= {k: v for k, v in r["scenario"].items() if isinstance(v, (int, float, str))}
            flat |= r["metrics"]
            header = header or list(flat)
            rows.append([flat.get(k) for k in header])
    report.csv(name, header or [], rows)


def h4(o: Options) -> Report:
    speeds = [0.3, 0.6, 1.0]
    step = 45.0 if o.quick else 5.0
    r = Report(o.out / "h4_rijrichting", 4, "Rijden in richting", o.settings(step=step))
    cases = [
        ("Ideaal: snelheid evenredig met PWM", 0.0, 0.0, 0.0),
        ("Dode zone 38 %, niet gecompenseerd", 0.0, 0.382, 0.0),
        ("Dode zone 38 %, minimum-PWM 38 %", 0.382, 0.382, 0.0),
        ("Dode zone 38 %, minimum-PWM 50 % (robotcode nu)", 0.5, 0.382, 0.0),
        ("Goed gecompenseerd, motoren 5 % verschillend", 0.382, 0.382, 0.05),
        ("Goed gecompenseerd, motoren 10 % verschillend", 0.382, 0.382, 0.10),
    ]
    results = {}
    for label, min_pwm, dead, spread in cases:
        o.log(f"h4: {label}")
        results[label] = run_sweep(
            "wheel_formula", kind="pws_direction", experiment="wheel_direction", seed=o.seed,
            workers=o.workers, params={"min_pwm": min_pwm},
            grid={"angle_step_deg": step, "speeds": speeds, "dead_pwm": dead,
                  "motor_spread": spread, "repeats": (4 if o.quick else 20) if spread else 1},
        )["variants"][0]
    r.text("Gemeten in de simulatie met de echte robotcode (`Motors`): de PWM op de pinnen wordt "
           "omgerekend naar wielsnelheden en daarna naar de beweging van de robot. Slip zit niet "
           "in dit model. De dode zone van 38 % is een aanname van de simulatie.")
    rows = []
    for label, v in results.items():
        by = _records(v, "speed")
        rows.append([label, *[_mean(by[s], "direction_error_deg") for s in speeds],
                     _max([m for g in by.values() for m in g], "direction_error_deg"),
                     _mean([m for g in by.values() for m in g], "speed_ratio")])
    r.table("tabel_richtingsfout", "Gemiddelde richtingsfout (°) per ingestelde snelheid.",
            ["Situatie", *[f"s = {int(100 * s)} %" for s in speeds], "Grootste fout",
             "Snelheid t.o.v. gewenst"], rows, [0, 2, 2, 2, 1, 2])
    chart = {}
    for short, label in (("niet gecompenseerd", cases[1][0]), ("minimum-PWM 38 %", cases[2][0]),
                         ("minimum-PWM 50 %", cases[3][0])):
        by = _records({"records": [x for x in results[label]["records"]
                                   if x["scenario"]["speed"] == 0.6]}, "direction_deg")
        chart[short] = (list(by), [_mean(m, "signed_error_deg") for m in by.values()])
    r.lines_chart("figuur_richtingsfout", "Richtingsfout per ingestelde richting bij s = 60 %.",
                  chart, "Ingestelde richting (°)", "Richtingsfout (°)", zero_line=True,
                  x_ticks=list(range(0, 361, 60)))
    _dump(r, "ruwe_data", results)
    return r


_H5_COLUMNS = [("score", 1, False), ("success", 1, True), ("time_s", 2, False),
               ("wrong_touch", 1, True), ("ball_push_wrong_cm", 2, False),
               ("out_of_bounds", 1, True), ("ball_out", 1, True)]
_H5_HEADER = ["Algoritme", "Cijfer", "Geslaagd (%)", "Tijd (s)", "Verkeerd geraakt (%)",
              "Bal terug (cm)", "Robot uit (%)", "Bal uit (%)"]


def h5(o: Options) -> Report:
    grid = {"ball_step_cm": 60.0, "ring_angles": 8} if o.quick else \
        {"ball_step_cm": 20.0, "ring_angles": 16}
    check = {**grid, "ring_radii_cm": [25.0, 45.0, 80.0], "ring_angles": grid["ring_angles"] - 1}
    noise = {"ball": {"noise_cm": 2.0}, "compass": {"noise_deg": 1.0}}
    points, rounds = (3, 2) if o.quick else (5, 4)
    r = Report(o.out / "h5_naar_de_bal", 5, "Rijden naar een punt",
               o.settings(grid=grid, controle=check, sensorruis=noise))

    def sweep(module, variants, seed=o.seed, g=grid, sensors=noise):
        return run_sweep(module, variants=variants, grid=g, sensor_params=sensors, seed=seed,
                         workers=o.workers)["variants"]

    def optimise(module, params):
        o.log(f"h5: {module} optimaliseren (§3.3)")
        return run_optimize(module, params=params, grid=grid, sensor_params=noise, seed=o.seed,
                            workers=o.workers, points=points, rounds=rounds)["optimize"]["best"]

    o.log("h5: C van 6 tot 24 cm")
    cs = [6, 12, 18, 24] if o.quick else list(range(6, 25, 2))
    cases = [{"label": f"{c}", "params": {"behind_dist": float(c)}} for c in cs]
    curve, curve_ideal = sweep("bisector", cases), sweep("bisector", cases, sensors={})
    best_c = optimise("bisector", {"behind_dist": "*5..40"})
    best_pn = optimise("proportional_navigation", {"gain": "*", "fake_speed": "*"})

    entries = [
        ("Bissectrice, C = 20 cm", "bisector", {"behind_dist": 20.0}),
        ("Bissectrice, C = 12 cm", "bisector", {"behind_dist": 12.0}),
        (f"Bissectrice, C = {best_c['behind_dist']:g} cm (beste)", "bisector", best_c),
        ("Proportional navigation, standaard", "proportional_navigation", {}),
        (f"Proportional navigation, N = {best_pn['gain']:g}, nepsnelheid "
         f"{best_pn['fake_speed']:g} (beste)".replace(".", ","), "proportional_navigation", best_pn),
    ]
    main, ideal, verify = {}, {}, {}
    for label, module, params in entries:
        o.log(f"h5: {label}")
        v = [{"label": label, "params": params}]
        main[label] = sweep(module, v)[0]
        ideal[label] = sweep(module, v, sensors={})[0]
        verify[label] = sweep(module, v, o.seed + VERIFY_SEED, check)[0]

    def row(label, v):
        m = v["overall"]
        return [label, *[_pct(m.get(k)) if pct else m.get(k) for k, _, pct in _H5_COLUMNS]]

    n = len(next(iter(main.values()))["records"])
    r.text(f"{n} scenario's per algoritme. De topsnelheid is bij alle algoritmes 50 %. Met ruis "
           "betekent: de plek van de bal heeft σ = 2 cm ruis en het kompas 1°. De beste waarden "
           "zijn gezocht met ruis.")
    decimals = [0, *[d for _, d, _ in _H5_COLUMNS]]
    r.table("tabel_zonder_ruis", "Algoritmes vergeleken met het cijfer uit §5.2.2, zonder ruis.",
            _H5_HEADER, [row(k, v) for k, v in ideal.items()], decimals)
    r.table("tabel_met_ruis", "Dezelfde vergelijking, met ruis op de sensoren.",
            _H5_HEADER, [row(k, v) for k, v in main.items()], decimals)
    r.table("tabel_controle", "Controle met ruis, een andere seed en andere startposities (§3.3).",
            _H5_HEADER, [row(k, v) for k, v in verify.items()], decimals)
    r.table("tabel_c", "Invloed van de afstand C, met en zonder ruis.",
            ["C (cm)", "Cijfer zonder ruis", "Verkeerd geraakt zonder ruis (%)",
             "Cijfer met ruis", "Verkeerd geraakt met ruis (%)"],
            [[f"{c}", *[x for v in (a, b) for x in (v["overall"]["score"],
                                                    _pct(v["overall"]["wrong_touch"]))]]
             for c, a, b in zip(cs, curve_ideal, curve)])
    r.lines_chart("figuur_c", "Gemiddeld cijfer per afstand van C achter de bal.",
                  {"zonder ruis": (cs, [v["overall"]["score"] for v in curve_ideal]),
                   "met ruis": (cs, [v["overall"]["score"] for v in curve])},
                  "C (cm)", "Cijfer", fit_y=True, x_ticks=cs)
    labels = list(main)
    shown = {"C = 20 cm": main[labels[0]], "C = 12 cm": main[labels[1]],
             "prop. navigation (beste)": main[labels[4]]}
    r.lines_chart("figuur_hoek", "Cijfer per startplek van de robot. 0° = achter de bal "
                  "(goed), 180° = voor de bal.",
                  {k: ([a["angle_deg"] for a in v["by_angle"]],
                       [a["score"] for a in v["by_angle"]]) for k, v in shown.items()},
                  "Startrichting rond de bal (°)", "Cijfer", zero_line=True,
                  x_ticks=list(range(0, 361, 45)))
    _dump(r, "ruwe_data", main | {f"zonder ruis: {k}": v for k, v in ideal.items()}
          | {f"controle: {k}": v for k, v in verify.items()})
    return r


def h6(o: Options) -> Report:
    grid = {"angles": 8 if o.quick else 36, "frames": 5 if o.quick else 20}
    if "ir_ruis" in o.measured:
        grid["noise"] = o.measured["ir_ruis"]
    r = Report(o.out / "h6_bal_vinden", 6, "Bal vinden met IR", o.settings(grid=grid))

    def sweep(variants):
        return {v["label"]: v for v in run_sweep(
            "ir_ball", kind="pws_ir", experiment="ir_fit", grid=grid, seed=o.seed,
            workers=o.workers, variants=[{"label": a, "params": b} for a, b in variants]
        )["variants"]}

    strongest, fit, matched = "Hoogste sensor (§6.1)", "Fit, σ = 15,3° (§6.2)", \
        "Fit, σ = 12,8°"
    predicted, existing = "Fit, σ = 12,8° + voorspelling", "Bestaande IRRing"
    o.log("h6: methodes")
    main = sweep([(strongest, {"method": "strongest"}), (fit, {}), (matched, {"sigma_deg": SIM_LOBE}),
                  (predicted, {"sigma_deg": SIM_LOBE, "prediction": True}),
                  (existing, {"method": "irring"})])
    o.log("h6: iteraties")
    counts = [0, 1, 2, 3, 4, 6, 10, 20]
    steps = sweep([(f"{n}", {"max_iterations": n, "sigma_deg": SIM_LOBE}) for n in counts])
    o.log("h6: instellingen")
    settings = sweep([
        ("Zoals in de PWS", {"saturation_code": 4013.0, "mount_radius_cm": 8.5}),
        ("Verzadigingsgrens 2300 in plaats van 4013", {"mount_radius_cm": 8.5}),
        ("Ook straal 87 mm in plaats van 85 mm", {}),
        ("Ook σ = 12,8° in plaats van 15,3°", {"sigma_deg": SIM_LOBE}),
    ])
    r.text("De simulatie berekent het licht van de 42 losse LED's op elke sensor, met ruis. Daarna "
           "rekent de echte robotcode de plek van de bal uit. In de simulatie hoort bij de sensoren "
           "een σ van ongeveer 12,8° (halfwaardehoek 15°). De PWS gebruikt 15,3°. Welke waarde bij de "
           "echte sensoren hoort, moet gemeten worden.")
    distances = list(_records(main[fit], "distance_cm"))
    for key, name, what, unit, decimals in (
            ("angle_error_deg", "hoek", "hoekfout", "°", 2),
            ("distance_error_cm", "afstand", "afstandsfout", "cm", 1)):
        rows = [[f"{d:g}", *[_mean(_records(v, "distance_cm")[d], key) for v in main.values()]]
                for d in distances]
        rows.append(["**Gemiddeld**", *[v["overall"].get(key) for v in main.values()]])
        r.table(f"tabel_{name}", f"Gemiddelde {what} ({unit}) per afstand van de bal.",
                ["Afstand (cm)", *main], rows, decimals)
        r.lines_chart(f"figuur_{name}", f"Gemiddelde {what} per afstand van de bal.",
                      {k: (distances, [_mean(m, key) for m in _records(v, "distance_cm").values()])
                       for k, v in main.items()},
                      "Afstand van de bal tot het midden van de robot (cm)",
                      f"{what.capitalize()} ({unit})")
    r.table("tabel_betrouwbaar", "Hoe vaak is er een antwoord en hoe vaak is dat de verkeerde "
            "oplossing (meer dan 30 % naast de echte afstand)?",
            ["Methode", "Antwoord (%)", "Verkeerde oplossing (%)"],
            [[k, _pct(v["overall"]["valid"]), _pct(v["overall"].get("wrong_solution"))]
             for k, v in main.items()])
    r.table("tabel_iteraties", "Fout per aantal iteraties (σ = 12,8°).",
            ["Iteraties", "Hoekfout (°)", "Afstandsfout (cm)", "Verkeerde oplossing (%)"],
            [[k, v["overall"]["angle_error_deg"], v["overall"]["distance_error_cm"],
              _pct(v["overall"]["wrong_solution"])] for k, v in steps.items()], [0, 2, 1, 1])
    r.table("tabel_instellingen", "Invloed van de constanten; elke regel past er één extra aan.",
            ["Instelling", "Hoekfout (°)", "Afstandsfout (cm)", "Sensoren gebruikt"],
            [[k, v["overall"]["angle_error_deg"], v["overall"]["distance_error_cm"],
              v["overall"]["sensors_used"]] for k, v in settings.items()], [0, 2, 1, 1])
    by = _records(main[matched], "distance_cm")
    r.table("tabel_covariantie", "Klopt de covariantie C? Wat de fit (σ = 12,8°) zelf opgeeft, "
            "tegenover de gemeten spreiding tussen frames en de echte fout.",
            ["Afstand (cm)", "σ volgens C (cm)", "Gemeten spreiding (cm)", "Echte fout (cm)"],
            [[f"{d:g}", _mean(m, "claimed_distance_cm"), _mean(m, "distance_noise_cm"),
              _mean(m, "distance_error_cm")] for d, m in by.items()], 2)
    _dump(r, "ruwe_data", main)
    return r


def _accelerometer_drift(o: Options, bias_mg: float, noise_mg: float, robots: int) -> dict:
    """Integrate a still accelerometer for 10 s in the robot's PositionFilter (no sonars)."""
    from bucky.firmware.process import run_isolated

    return run_isolated(_drift_job, bias_mg, noise_mg, robots, o.seed)


def _drift_job(bias_mg: float, noise_mg: float, robots: int, seed: int) -> dict:
    from bucky.firmware.loader import load_firmware
    from bucky.firmware.sensors import AccelModel, accel_raw

    fw = load_firmware()
    out = []
    for k in range(robots):
        rng = np.random.default_rng([seed, k])
        a = rng.uniform(0.0, math.tau)
        model = AccelModel(noise_mg=noise_mg,
                           bias_mg=(bias_mg * math.cos(a), bias_mg * math.sin(a), 0.0))
        f = fw.PositionFilter()
        f.init(91.0, 121.5)
        for i in range(1, 2001):
            raw = accel_raw((0.0, 0.0), model, rng)
            g = [float(v) / 16 * model.mg_per_lsb / 1000.0 for v in raw[:2]]
            f.predict(981.0 * g[0], 981.0 * g[1], 0.0, 0.005)
            if i % 200 == 0:
                s = f.getState()
                out.append((i // 200, math.hypot(s[0] - 91.0, s[1] - 121.5) / 100.0,
                            math.hypot(s[2], s[3]) / 100.0))
    t = sorted({x[0] for x in out})
    return {"t": t, "position": [float(np.mean([x[1] for x in out if x[0] == s])) for s in t],
            "speed": [float(np.mean([x[2] for x in out if x[0] == s])) for s in t]}


def h7(o: Options) -> Report:
    grid = {"step_cm": 40.0 if o.quick else 10.0,
            "headings_deg": [0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 45.0]}
    if "sonar_ruis_cm" in o.measured:
        grid["noise_cm"] = o.measured["sonar_ruis_cm"]
    r = Report(o.out / "h7_positie", 7, "Positie", o.settings(grid=grid))

    def sweep(params, **extra):
        return run_sweep("sonar_formulas", kind="pws_sonar", experiment="sonar_position",
                         grid={**grid, **extra}, params=params, seed=o.seed,
                         workers=o.workers)["variants"][0]

    o.log("h7: positie per kijkrichting")
    plain, corrected = sweep({"correct_heading": False}), sweep({})
    o.log("h7: tegenstander")
    blocked = sweep({}, opponent=True, headings_deg=[0.0, 5.0, 10.0])
    free = sweep({}, headings_deg=[0.0, 5.0, 10.0])
    o.log("h7: versnellingsmeter")
    noise = o.measured.get("versnelling_ruis_mg", 4.0)
    drift = {f"afwijking {b:g} mg": _accelerometer_drift(
        o, b, noise, 4 if o.quick else 30) for b in (0.0, 5.0, 10.0)}

    n = len(corrected["records"]) // len(grid["headings_deg"])
    r.text(f"{n} plekken verspreid over het veld, één meting per plek en kijkrichting. Elke meting "
           "krijgt ruis en een vaste fout van de geluidssnelheid (σ = 1 %). De straal van robot tot "
           "sonar (rs) is in de simulatie 11 cm.")
    a, b = _records(corrected, "heading_deg"), _records(plain, "heading_deg")
    r.table("tabel_positie", "Gemiddelde fout van de positie uit de formules van §7.2.",
            ["Afwijking kijkrichting (°)", "Zonder cos ψ (cm)", "Met cos ψ (cm)",
             "Som klopt (%)", "Fout als de som klopt (cm)"],
            [[f"{h:g}", _mean(b[h], "position_error_cm"), _mean(a[h], "position_error_cm"),
              _pct(_mean(a[h], "accepted")), _mean(a[h], "accepted_error_cm")] for h in a])
    r.lines_chart("figuur_kijkrichting", "Fout van de positie als de robot scheef staat.",
                  {"zonder cos ψ": (list(b), [_mean(m, "position_error_cm") for m in b.values()]),
                   "met cos ψ": (list(a), [_mean(m, "position_error_cm") for m in a.values()]),
                   "met cos ψ, som klopt":
                       (list(a), [_mean(m, "accepted_error_cm") for m in a.values()])},
                  "Afwijking van de kijkrichting (°)", "Fout van de positie (cm)")
    m, f = blocked["overall"], free["overall"]
    r.table("tabel_tegenstander", "Herkennen van een tegenstander voor een sonar "
            "(kijkrichting tot 10° scheef).", ["Controle", "Uitkomst"],
            [["Som van twee sonars: tegenstander gevonden (%)", _pct(m["sum_detected"])],
             ["Som van twee sonars: vals alarm zonder tegenstander (%)",
              _pct(1.0 - f["accepted"])],
             ["Filter (d² > 9): tegenstander gevonden (%)", _pct(m["gate_detected"])],
             ["Filter (d² > 9): vals alarm zonder tegenstander (%)", _pct(f["gate_false_alarm"])],
             ["Plek tegenstander volgens §7 (d + rs): fout (cm)", m["opponent_error_cm"]],
             ["Idem, met de straal van de tegenstander erbij (d + 2·rs): fout (cm)",
              m["opponent_centre_error_cm"]]])
    t = next(iter(drift.values()))["t"]
    r.table("tabel_versnelling", "Een stilstaande robot die alleen op de versnellingsmeter rekent.",
            ["Tijd (s)", *[f"Positie, {k} (m)" for k in drift],
             *[f"Snelheid, {k} (m/s)" for k in drift]],
            [[f"{s}", *[d["position"][i] for d in drift.values()],
              *[d["speed"][i] for d in drift.values()]] for i, s in enumerate(t)], 2)
    r.lines_chart("figuur_versnelling", "Fout van de positie met alleen de versnellingsmeter.",
                  {k: (d["t"], d["position"]) for k, d in drift.items()}, "Tijd (s)",
                  "Fout van de positie (m)")
    _dump(r, "ruwe_data", {"met cos": corrected, "zonder cos": plain, "tegenstander": blocked})
    return r


_POSITION_NAMES = {"raw": "Ruwe meting (§7)", "average": "Gemiddelde van 5 metingen",
                   "pws": "Positiefilter (§8.2.2)", "ekf": "Oude EKF, zonder encoders",
                   "ekf_encoders": "Oude EKF, met encoders"}
_BALL_NAMES = {"strongest": "Hoogste sensor (§6.1)", "raw": "Ruwe fit (§6.2)",
               "average5": "Gemiddelde van 5 fits", "average50": "Gemiddelde van 50 fits",
               "pws": "Balfilter (§8.2.3)", "ekf": "Oude EKF met IRRing"}


def h8(o: Options) -> Report:
    grid: dict = {"starts": 2, "duration_s": 3.0} if o.quick else {"starts": 12}
    for key, name in (("sonar_ruis_cm", "sonar_noise_cm"), ("kompas_ruis_lsb", "compass_noise_lsb"),
                      ("versnelling_ruis_mg", "accel_noise_mg"), ("ir_ruis", "ir_noise")):
        if key in o.measured:
            grid[name] = o.measured[key]
    search = {**grid, "starts": 1 if o.quick else 4, "duration_s": 3.0 if o.quick else 4.0}
    points, rounds = (3, 1) if o.quick else (5, 4)
    sonar_noise = grid.get("sonar_noise_cm", 0.5)
    base = {"sonar_std": max(0.1, round(sonar_noise, 1)), "ir_sigma_deg": SIM_LOBE,
            "compass_std_deg": o.measured.get("kompas_ruis_graden", 1.146)}
    r = Report(o.out / "h8_filters", 8, "Signaal met ruis", o.settings(grid=grid, zoeken=search))

    def sweep(variants, seed=o.seed, **extra):
        return {v["label"]: v for v in run_sweep(
            "pws_filters", kind="pws_filters", experiment="filter_tracking", seed=seed,
            workers=o.workers, grid={**grid, **extra},
            variants=[{"label": a, "params": b} for a, b in variants])["variants"]}

    def optimise(objective, name, span, fixed, **extra):
        o.log(f"h8: {name} optimaliseren (§3.3)")
        res = run_optimize("pws_filters", kind="pws_filters", experiment="filter_tracking",
                           params={**fixed, name: f"*{span}"}, seed=o.seed, workers=o.workers,
                           grid={**search, "objective": objective, **extra}, points=points,
                           rounds=rounds)["optimize"]
        return res["best"][name]

    q = optimise("heading", "heading_process", "0.001..0.5", base)
    tuned = {**base, "heading_process": q}
    tuned["accel_std"] = optimise("position", "accel_std", "5..305", tuned)
    extra = {"model_angle_deg": 2.0, "model_distance": 0.05, "ball_restart": 10}
    stds = [100, 1000, 10000] if o.quick else [100, 300, 1000, 2000, 5000, 10000, 20000, 30000]
    curves = {}

    def tune_ball(fixed, cycle):
        """The best σb over all episodes: the landscape is too rough for the search of §3.3."""
        o.log(f"h8: σb zoeken (IR-cyclus {cycle}, {'met' if 'ball_restart' in fixed else 'zonder'} "
              "modelfout)")
        found = sweep([(f"{v}", {**fixed, "ball_accel_std": float(v)}) for v in stds],
                      ir_cycle=cycle)
        errors = [found[f"{v}"]["overall"]["ball_pws_cm"] for v in stds]
        curves["ball_restart" in fixed, cycle] = errors
        return {**fixed, "ball_accel_std": float(stds[int(np.argmin(errors))])}

    plain = tuned
    tuned, improved = (tune_ball({**plain, **x}, "firmware") for x in ({}, extra))
    fast, fast_improved = (tune_ball({**plain, **x}, "pws") for x in ({}, extra))
    r.settings["gevonden"] = {"geoptimaliseerd": tuned, "verbeterd": improved,
                              "geoptimaliseerd_833us": fast, "verbeterd_833us": fast_improved}

    start = "Startwaarden"
    best, better = "Geoptimaliseerd", "Met modelfout en herstart"
    variants = [(start, base), (best, tuned), (better, improved)]
    o.log("h8: vergelijking")
    main = sweep(variants)
    o.log("h8: controle met andere seed")
    verify = sweep(variants, o.seed + VERIFY_SEED)
    o.log("h8: tegenstander")
    blocked = sweep(variants, opponent=True)
    o.log("h8: IR-cyclus van 833 µs")
    quick_ir = sweep([(best, fast), (better, fast_improved)], ir_cycle="pws")
    o.log("h8: draaiende robot")
    swings = [0.0, 5.0, 15.0, 30.0, 60.0]
    turning = {s: sweep([(better, improved)], swing_deg=s)[better]["overall"] for s in swings}

    n = len(main[best]["records"])
    r.text(f"{n} ritten van {grid.get('duration_s', 6.0):g} s met een rollende bal. Alle methodes "
           "krijgen precies dezelfde metingen van de gesimuleerde sensoren. Elke rit heeft naast "
           "ruis ook een vaste afwijking: versnellingsmeter σ = 10 mg, geluidssnelheid σ = 1 %, "
           "helderheid van de bal σ = 10 %. Een fout die groter is dan de diagonaal van het veld "
           "(304 cm) telt als 304 cm. Een rit is ontspoord als het balfilter gemiddeld meer dan "
           "50 cm fout zit.")
    r.text("De encoders in de simulatie slippen niet. De oude EKF met encoders is daardoor te goed.")
    r.text("De constanten van de oude EKF zijn niet geoptimaliseerd.")
    r.table("tabel_parameters", "Gevonden parameters: qψ en σa met de methode uit §3.3, σb als de "
            "beste waarde uit de volgende tabel.",
            ["Parameter", "Startwaarde", "Gevonden"],
            [[name, f"{start_value:g}".replace(".", ","), f"{found:g}".replace(".", ",")]
             for name, start_value, found in (
                 ("qψ (rad²/s)", 0.5, tuned["heading_process"]),
                 ("σa (cm/s²)", 60, tuned["accel_std"]),
                 ("σb, R = C (cm/s²)", 300, tuned["ball_accel_std"]),
                 ("σb, met modelfout en herstart (cm/s²)", 300, improved["ball_accel_std"]),
                 ("σb, R = C, IR-cyclus 833 µs (cm/s²)", 300, fast["ball_accel_std"]),
                 ("σb, met modelfout en herstart, 833 µs (cm/s²)", 300,
                  fast_improved["ball_accel_std"]))])

    names = {(False, "firmware"): "R = C, 26,7 ms", (True, "firmware"): "met modelfout, 26,7 ms",
             (False, "pws"): "R = C, 833 µs", (True, "pws"): "met modelfout, 833 µs"}
    r.table("tabel_sigma_b", "Gemiddelde fout van het balfilter (cm) per waarde van σb.",
            ["σb (cm/s²)", *names.values()],
            [[f"{v}", *[curves[k][i] for k in names]] for i, v in enumerate(stds)], 2)
    r.lines_chart("figuur_sigma_b", "Gemiddelde fout van het balfilter per waarde van σb.",
                  {n: (stds, curves[k]) for k, n in names.items()}, "σb (cm/s²)", "Fout (cm)",
                  log_x=True, log_y=True)

    def both(key, seedless=main, variant=best):
        return [seedless[variant]["overall"].get(key), verify[variant]["overall"].get(key),
                blocked[variant]["overall"].get(key)]

    header = ["Methode", "Zonder tegenstander", "Andere seed", "Met tegenstander"]
    r.table("tabel_positie", "Gemiddelde fout van de positie van de robot (cm).", header,
            [[name, *both(f"position_{k}_cm")] for k, name in _POSITION_NAMES.items()], 2)
    r.bars("figuur_positie", "Gemiddelde fout van de positie van de robot.",
           list(_POSITION_NAMES.values()),
           [main[best]["overall"][f"position_{k}_cm"] for k in _POSITION_NAMES], "Fout (cm)", 2)
    ball_rows = [[name, *both(f"ball_{k}_cm")] for k, name in _BALL_NAMES.items() if k != "pws"]
    ball_rows += [
        [f"Balfilter (§8.2.3), {v.lower()}", main[v]["overall"]["ball_pws_cm"],
         verify[v]["overall"]["ball_pws_cm"],
         blocked[v]["overall"]["ball_pws_cm"]] for v in main]
    r.table("tabel_bal", "Gemiddelde fout van de positie van de bal (cm), IR-cyclus 26,7 ms zoals "
            "in de robotcode. De fit gebruikt σ = 12,8°, passend bij de simulatie.", header,
            ball_rows, 2)
    r.bars("figuur_bal", "Gemiddelde fout van de positie van de bal (IR-cyclus 26,7 ms).",
           [x[0] for x in ball_rows], [x[1] for x in ball_rows], "Fout (cm)", 2)
    fo, fi = quick_ir[best]["overall"], quick_ir[better]["overall"]
    r.table("tabel_bal_833", "Hetzelfde als de IR-ring elke 833 µs een meting zou geven, zoals de "
            "PWS aanneemt (cm).", ["Methode", "Fout (cm)"],
            [[name, fo[f"ball_{k}_cm"]] for k, name in _BALL_NAMES.items() if k != "pws"]
            + [["Balfilter (§8.2.3), geoptimaliseerd", fo["ball_pws_cm"]],
               ["Balfilter (§8.2.3), met modelfout en herstart", fi["ball_pws_cm"]]], 2)
    r.table("tabel_kijkrichting", "Gemiddelde fout van de kijkrichting (°).",
            ["Methode", "Fout", "Andere seed"],
            [[name, main[best]["overall"][f"heading_{k}_deg"],
              verify[best]["overall"][f"heading_{k}_deg"]]
             for k, name in (("raw", "Ruw kompas"), ("pws", "Kijkrichtingsfilter (§8.2.1)"),
                             ("ekf", "Oude EKF"))], 2)
    sets = {**{f"{k}": v for k, v in main.items()},
            **{f"{k}, 833 µs": v for k, v in quick_ir.items()}}
    r.table("tabel_d2", "Controle van R en Q: gemiddelde d² van de goedgekeurde metingen "
            "(doel: 1 voor een sonar, 2 voor de bal) en het deel dat is afgekeurd.",
            ["Instelling", "d² sonar", "Sonar afgekeurd (%)", "d² bal", "Bal afgekeurd (%)",
             "Herstarts bal per rit", "Ritten ontspoord (%)"],
            [[k, v["overall"]["d2_sonar"], _pct(v["overall"]["sonar_refused"]),
              v["overall"]["d2_ball"], _pct(v["overall"]["ball_refused"]),
              v["overall"]["ball_restarts"], _pct(v["overall"]["ball_derailed"])]
             for k, v in sets.items()], [0, 2, 1, 2, 1, 2, 1])
    r.table("tabel_draaien", "Wat gebeurt er als de robot niet recht blijft staan?",
            ["Robot zwaait tot (°)", "Ruwe meting (cm)", "Positiefilter (cm)",
             "Oude EKF, met encoders (cm)"],
            [[f"{s:g}", m["position_raw_cm"], m["position_pws_cm"], m["position_ekf_encoders_cm"]]
             for s, m in turning.items()], 2)

    o.log("h8: voorbeeldrit")
    chosen = next(x for x in main[best]["records"] if x["scenario"]["motion"] == "figure8")
    trace = replay("pws_filters", chosen["scenario"], kind="pws_filters",
                   experiment="filter_tracking", params=improved, grid=grid, seed=o.seed)["trace"]
    t = [p["t"] for p in trace]

    def errors(group, key):
        return [None if p[group][key] is None else
                math.dist(p[group][key], p[f"{group}_truth"]) for p in trace]

    r.lines_chart("figuur_rit_positie", "Fout van de positie tijdens één rit (figuur acht).",
                  {_POSITION_NAMES[k]: (t, errors("position", k)) for k in ("raw", "average", "pws")},
                  "Tijd (s)", "Fout (cm)", markers=False)
    r.lines_chart("figuur_rit_bal", "Fout van de positie van de bal tijdens dezelfde rit "
                  "(balfilter met modelfout en herstart).",
                  {_BALL_NAMES[k]: (t, errors("ball", k)) for k in ("raw", "average5", "pws")},
                  "Tijd (s)", "Fout (cm)", markers=False)
    r.csv("voorbeeldrit", ["t (s)", *[f"positie {k}" for k in _POSITION_NAMES],
                           *[f"bal {k}" for k in _BALL_NAMES]],
          [list(row) for row in zip(t, *[errors("position", k) for k in _POSITION_NAMES],
                                    *[errors("ball", k) for k in _BALL_NAMES])])
    _dump(r, "ruwe_data", main | {f"controle: {k}": v for k, v in verify.items()}
          | {f"met tegenstander: {k}": v for k, v in blocked.items()} | {f"833 µs: {k}": v for k, v in quick_ir.items()})
    return r


H9_MODELS = {
    "Finite state machine": "fsm", "Potentiaalveld (APF)": "apf", "Behaviour tree": "bt",
    "PPO": "RCJ-PWS-FULL-V5-ppo_v1", "SAC": "RCJ-PWS-FULL-V5-sac_v12",
    "DSAC": "RCJ-PWS-FULL-V5-dsac_v12", "C51": "RCJ-PWS-FULL-V5-c51_v12",
    "FSM + PPO": "RCJ-PWS-FULL-V5-fsm_ppo_v1", "FSM + SAC": "RCJ-PWS-FULL-V5-fsm_sac_v1",
}


def h9(o: Options) -> Report:
    from bucky.eval.tournament import run_round_robin
    from bucky.policies import PolicyRef

    root = Path(__file__).resolve().parents[2] / "checkpoints"
    entrants, missing = [], []
    for label, run in H9_MODELS.items():
        path = run if run in ("fsm", "apf", "bt") else str(root / run / "best_model.zip")
        if path == run or Path(path).is_file():
            entrants.append((label, PolicyRef(path=path, label=label)))
        else:
            missing.append(label)
    matches, max_steps = (2, 1500) if o.quick else (10, 200_000)
    r = Report(o.out / "h9_tactieken", 9, "Tactieken",
               o.settings(wedstrijden_per_paar=matches, max_stappen=max_steps, modellen=H9_MODELS,
                          ontbreekt=missing))

    def progress(_live, p):
        if p["match"] % max(1, p["total"] // 20) == 0:
            o.log(f"h9: wedstrijd {p['match']}/{p['total']}")

    data = run_round_robin(entrants, matches_per_pairing=matches, seed=o.seed, max_steps=max_steps,
                           workers=o.workers, on_update=progress).to_dict()
    table = data["standings"]
    r.text(f"Elk paar speelt {matches} wedstrijden"
           + (" van 30 s." if o.quick else " van 2 × 7 minuten.")
           + " De getrainde modellen zijn de V5-versies (`best_model`), elk één keer getraind met "
           "20 miljoen stappen; gebruikt is de versie met de beste evaluatie, na 12 tot 17 miljoen "
           "stappen. Een andere training van hetzelfde algoritme kan een andere uitslag "
           "geven.")
    if missing:
        r.text("Niet gevonden en dus niet meegedaan: " + ", ".join(missing) + ".")
    r.table("tabel_stand", "Eindstand van het toernooi.",
            ["Tactiek", "Gespeeld", "Winst", "Gelijk", "Verlies", "Voor", "Tegen", "Saldo",
             "Punten", "Elo"],
            [[s["label"], s["played"], s["wins"], s["draws"], s["losses"], s["goals_for"],
              s["goals_against"], s["goal_diff"], s["points"], round(s["elo"])] for s in table], 0)
    r.bars("figuur_punten", "Punten per tactiek.", [s["label"] for s in table],
           [s["points"] for s in table], "Punten", 0)
    r.table("tabel_gedrag", "Gedrag per wedstrijd.",
            ["Tactiek", "Balbezit (%)", "Schoten", "Op doel", "Uit het veld", "Snelheid (m/s)",
             "Doelpunten", "Tegendoelpunten"],
            [[s["label"], 100 * b["possession_pct"], s["kicks_per_match"], b["on_target_per_match"],
              b["oob_per_match"], b["mean_speed"], b["goals_per_match"], b["conceded_per_match"]]
             for s in table for b in [s["behaviour"]]], [0, 1, 1, 1, 1, 2, 1, 1])
    names = [s["label"] for s in table]
    cells = {}
    for p in data["pairings"]:
        cells[p["a"], p["b"]] = f"{p['wins_a']}-{p['draws']}-{p['wins_b']}"
        cells[p["b"], p["a"]] = f"{p['wins_b']}-{p['draws']}-{p['wins_a']}"
    r.table("tabel_onderling", "Onderlinge uitslagen: winst-gelijk-verlies van de tactiek links.",
            ["Tactiek", *names], [[a, *[cells.get((a, b), "") for b in names]] for a in names], 0)
    return r


CHAPTERS = {"h4": h4, "h5": h5, "h6": h6, "h7": h7, "h8": h8, "h9": h9}
