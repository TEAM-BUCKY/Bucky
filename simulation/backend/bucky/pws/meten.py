"""Measurements on the real robot: read the MEET lines and turn them into constants."""
from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Iterable, Iterator

import numpy as np

from bucky.pws.report import Report

PROGRAMS = {"sonar": "testMeasureSonar", "kompas": "testMeasureCompass", "ir": "testMeasureIR",
            "versnelling": "testMeasureAccel", "richting": "testMeasureDirection",
            "rekentijd": "testMeasureTiming"}
ROWS = {"sonar": 100, "kompas": 200, "ir": 100, "versnelling": 1000, "richting": 8, "rekentijd": 5}
SIDES = ("voor", "rechts", "achter", "links")
TAGS = {"kompas": ("kompas_uit", "kompas_aan")}
RING_CM, HEIGHT_CM, TILT = 8.7, 3.85, math.radians(8.0)
SATURATION = 2300.0


def parse_line(line: str) -> tuple[str, list[str]] | None:
    """``MEET;<type>;<values>`` anywhere in a line; None for other output."""
    at = line.find("MEET;")
    if at < 0:
        return None
    parts = line[at:].strip().split(";")
    return (parts[1], parts[2:]) if len(parts) >= 3 else None


def _numbers(values: list[str]) -> list | None:
    out: list = []
    for v in values:
        try:
            out.append(float(v))
        except ValueError:
            if not out and v:
                out.append(v)
                continue
            return None
    return out


def read_series(lines: Iterable[str], kind: str, live: bool = False) -> dict[str, list[list]]:
    """A complete series for every tag of ``kind``: the first one live, the last one in a log.

    A series of which the start was missed has too few rows and does not count."""
    wanted = TAGS.get(kind, (kind,))
    done: dict[str, list[list]] = {}
    running: dict[str, list[list]] = {t: [] for t in wanted}
    for line in lines:
        parsed = parse_line(line)
        if parsed is None or parsed[0] not in wanted:
            continue
        tag, values = parsed
        if values[0] != "einde":
            if row := _numbers(values):
                running[tag].append(row)
            continue
        rows, running[tag] = running[tag], []
        if len(rows) >= 0.9 * ROWS[kind]:
            done[tag] = rows
        if live and len(done) == len(wanted):
            break
    missing = [t for t in wanted if t not in done]
    if missing:
        raise ValueError(f"geen volledige meting gevonden voor: {', '.join(missing)}")
    return done


def serial_lines(port: str, baud: int = 115200, log=print) -> Iterator[str]:
    """Lines from the robot; everything that is not a measurement is shown to the user."""
    try:
        import serial
    except ImportError:
        raise SystemExit("pyserial ontbreekt: start met "
                         "'uv run --extra pws python scripts/pws.py ...'") from None
    with serial.Serial(port, baud, timeout=1.0) as s:
        while True:
            raw = s.readline()
            if not raw:
                continue
            line = raw.decode(errors="replace")
            if parse_line(line) is None:
                log(f"  robot: {line.rstrip()}")
            yield line


def _angles(values) -> tuple[float, float]:
    """Circular mean and spread in degrees."""
    a = np.radians(np.asarray(values, float))
    mean = math.atan2(np.mean(np.sin(a)), np.mean(np.cos(a)))
    off = np.degrees(np.arctan2(np.sin(a - mean), np.cos(a - mean)))
    return math.degrees(mean) % 360.0, float(np.std(off, ddof=1))


def analyse(kind: str, series: dict[str, list[list]], afstand: float | None = None,
            hoek: float = 0.0, zijde: str = "voor", rs: float = 11.0) -> dict:
    """The numbers of one measurement, JSON-able."""
    out: dict = {"type": kind}
    if kind == "sonar":
        if afstand is None:
            raise ValueError("geef de echte afstand van sonar tot wand op: --afstand <cm>")
        d = np.array([r[SIDES.index(zijde)] for r in series["sonar"]], float)
        good = d[d >= 0]
        if len(good) < 2:
            raise ValueError(f"sonar {zijde} gaf geen echo's")
        out |= {"zijde": zijde, "afstand_cm": afstand, "n": len(d), "gemist": len(d) - len(good),
                "gemiddelde_cm": float(good.mean()), "sigma_cm": float(good.std(ddof=1)),
                "afwijking_cm": float(good.mean() - afstand)}
    elif kind == "kompas":
        for tag, rows in series.items():
            mean, sigma = _angles([r[0] for r in rows])
            raw = np.array([[r[1], r[2]] for r in rows], float)
            out[tag] = {"n": len(rows), "gemiddelde_graden": mean, "sigma_graden": sigma,
                        "sigma_lsb": float(np.sqrt(raw.var(axis=0, ddof=1).mean()))}
        a, b = (out[t]["gemiddelde_graden"] for t in TAGS["kompas"])
        out["verschuiving_graden"] = math.degrees(math.remainder(math.radians(b - a), math.tau))
    elif kind == "ir":
        rows = np.array(series["ir"], float)
        codes = rows[:, 1:]
        dt = np.diff(rows[:, 0])
        out |= {"afstand_cm": afstand or 0.0, "hoek_graden": hoek, "n": len(codes),
                "gemiddelde": codes.mean(axis=0).tolist(),
                "sigma": codes.std(axis=0, ddof=1).tolist(),
                "cyclus_ms": float(np.median(dt[dt > 0])) / 1000.0 if np.any(dt > 0) else None}
    elif kind == "versnelling":
        a = np.array(series["versnelling"], float)
        out |= {"n": len(a), "offset_mg": a[:, :2].mean(axis=0).tolist(),
                "sigma_mg": a[:, :2].std(axis=0, ddof=1).tolist()}
    elif kind == "richting":
        out["ritten"] = [_drive(r, rs) for r in series["richting"]]
    elif kind == "rekentijd":
        out["stappen"] = [{"naam": r[0], "gemiddeld_us": r[1], "maximum_us": r[2]}
                          for r in series["rekentijd"]]
    else:
        raise ValueError(f"onbekende meting {kind!r}")
    return out


def _drive(row: list[float], rs: float) -> dict:
    """Commanded against driven direction, from the change of every pair of sonars."""
    wanted, before, after = row[0], row[1:5], row[6:10]
    front, right, back, left = (None if min(b, a) < 0 else a - b for b, a in zip(before, after))

    def axis(plus, minus):
        values = [v for v in (plus, None if minus is None else -minus) if v is not None]
        return sum(values) / len(values) if values else None

    x, y = axis(left, right), axis(back, front)
    out = {"ingesteld_graden": wanted, "kompas_voor": row[5], "kompas_na": row[10]}
    if x is None or y is None or math.hypot(x, y) < 3.0:
        return {**out, "gereden_graden": None, "fout_graden": None, "afstand_cm": None}
    driven = math.degrees(math.atan2(x, y)) + row[5]
    return {**out, "gereden_graden": driven % 360.0, "afstand_cm": math.hypot(x, y),
            "fout_graden": math.degrees(math.remainder(math.radians(driven - wanted), math.tau))}


def _sensor_model(theta, d, k, sigma):
    i = np.arange(12) * math.pi / 6
    dx = d * math.sin(theta) - RING_CM * np.sin(i)
    dy = d * math.cos(theta) - RING_CM * np.cos(i)
    h2 = dx**2 + dy**2
    off = np.arctan2(dx, dy) - i
    off = np.arctan2(np.sin(off), np.cos(off))
    up = np.arctan2(HEIGHT_CM, np.sqrt(h2)) - TILT
    return k / (h2 + HEIGHT_CM**2) * np.exp(-(off**2 + up**2) / (2 * sigma**2))


def fit_ir_constants(measurements: list[dict]) -> dict:
    """Baseline and noise without a ball, then K and σ over every known ball position (§6.2)."""
    from scipy.optimize import least_squares

    empty = [m for m in measurements if m["type"] == "ir" and not m["afstand_cm"]]
    balls = [m for m in measurements if m["type"] == "ir" and m["afstand_cm"]]
    out: dict = {}
    if empty:
        out["ir_baseline"] = float(np.mean([m["gemiddelde"] for m in empty]))
        out["ir_ruis"] = float(np.sqrt(np.mean(np.square([m["sigma"] for m in empty]))))
    if not empty or len(balls) < 3:
        return out
    base = np.mean([m["gemiddelde"] for m in empty], axis=0)

    def residuals(p):
        parts = []
        for m in balls:
            codes = np.array(m["gemiddelde"])
            use = codes < SATURATION
            want = _sensor_model(math.radians(m["hoek_graden"]), m["afstand_cm"],
                                 math.exp(p[0]), math.exp(p[1]))
            parts.append(((codes - base - want) / (10.0 + 0.05 * want))[use])
        return np.concatenate(parts)

    fit = least_squares(residuals, [math.log(5.0e5), math.log(math.radians(15.3))], loss="soft_l1")
    out |= {"ir_k": math.exp(fit.x[0]), "ir_sigma_graden": math.degrees(math.exp(fit.x[1])),
            "ir_posities": len(balls)}
    return out


def constants(measurements: list[dict]) -> dict:
    """Constants for `run --gemeten`, from everything measured so far."""
    def of(kind):
        return [m for m in measurements if m["type"] == kind]

    out: dict = {}
    if sonar := of("sonar"):
        out["sonar_ruis_cm"] = float(np.sqrt(np.mean([m["sigma_cm"] ** 2 for m in sonar])))
    if compass := of("kompas"):
        out["kompas_ruis_graden"] = compass[-1]["kompas_aan"]["sigma_graden"]
        out["kompas_ruis_lsb"] = compass[-1]["kompas_aan"]["sigma_lsb"]
    if accel := of("versnelling"):
        out["versnelling_ruis_mg"] = float(np.mean(accel[-1]["sigma_mg"]))
    return out | fit_ir_constants(measurements)


def _same_place(a: dict, b: dict) -> bool:
    keys = ("type", "zijde", "afstand_cm", "hoek_graden")
    return all(a.get(k) == b.get(k) for k in keys)


def store(path: Path, measurement: dict) -> dict:
    """Add a measurement; one at the same place replaces the old one."""
    data = json.loads(path.read_text()) if path.is_file() else {"metingen": []}
    data["metingen"] = [m for m in data["metingen"] if not _same_place(m, measurement)]
    data["metingen"].append({**measurement, "tijd": time.strftime("%Y-%m-%d %H:%M")})
    data["constanten"] = constants(data["metingen"])
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return data


_CONSTANT_NAMES = {
    "sonar_ruis_cm": "Ruis sonar, σ0 (cm)", "kompas_ruis_graden": "Ruis kompas, √rψ (°)",
    "kompas_ruis_lsb": "Ruis kompas per as (LSB)",
    "versnelling_ruis_mg": "Ruis versnellingsmeter (mg)",
    "ir_baseline": "IR zonder bal (code)", "ir_ruis": "Ruis IR zonder bal (code)",
    "ir_k": "K van de IR-ring (code·cm²)", "ir_sigma_graden": "σ van een IR-sensor (°)",
    "ir_posities": "Aantal balposities voor K en σ",
}


def write_report(folder: Path, data: dict) -> Path:
    """Dutch tables of everything measured on the robot."""
    all_of = lambda kind: [m for m in data["metingen"] if m["type"] == kind]   # noqa: E731
    r = Report(folder, 0, "Metingen op de echte robot", {"bron": "gemeten.json"})
    if rows := all_of("sonar"):
        r.table("sonar", "Sonar op een bekende afstand.",
                ["Sonar", "Echt (cm)", "Gemiddeld (cm)", "Afwijking (cm)", "σ (cm)", "Gemist", "n"],
                [[m["zijde"], m["afstand_cm"], m["gemiddelde_cm"], m["afwijking_cm"], m["sigma_cm"],
                  m["gemist"], m["n"]] for m in sorted(rows, key=lambda m: m["afstand_cm"])],
                [0, 1, 2, 2, 2, 0, 0])
    if rows := all_of("kompas"):
        m = rows[-1]
        r.table("kompas", "Kompas bij een stilstaande robot.",
                ["Motoren", "Gemiddeld (°)", "σ (°)", "n"],
                [[n, m[t]["gemiddelde_graden"], m[t]["sigma_graden"], m[t]["n"]]
                 for n, t in (("uit", "kompas_uit"), ("aan", "kompas_aan"))], [0, 2, 2, 0])
    if rows := all_of("ir"):
        r.table("ir", "IR-ring per plek van de bal (afstand 0 = geen bal).",
                ["Afstand (cm)", "Hoek (°)", "Cyclus (ms)", *[f"S{i}" for i in range(12)]],
                [[m["afstand_cm"], m["hoek_graden"], m["cyclus_ms"], *m["gemiddelde"]]
                 for m in sorted(rows, key=lambda m: (m["afstand_cm"], m["hoek_graden"]))],
                [1, 1, 2, *[0] * 12])
    if rows := all_of("versnelling"):
        m = rows[-1]
        r.table("versnelling", "Versnellingsmeter bij een stilstaande robot.",
                ["As", "Offset (mg)", "σ (mg)"],
                [[n, m["offset_mg"][i], m["sigma_mg"][i]] for i, n in enumerate(("rechts", "voor"))])
    if rows := all_of("richting"):
        r.table("richting", "Ingestelde en gereden richting.",
                ["Ingesteld (°)", "Gereden (°)", "Fout (°)", "Afstand (cm)", "Gedraaid (°)"],
                [[d["ingesteld_graden"], d["gereden_graden"], d["fout_graden"], d["afstand_cm"],
                  d["kompas_na"] - d["kompas_voor"]] for d in rows[-1]["ritten"]])
    if rows := all_of("rekentijd"):
        r.table("rekentijd", "Rekentijd op de STM32H562 (er is 833 µs tussen twee IR-cycli, §8.3).",
                ["Stap", "Gemiddeld (µs)", "Maximum (µs)"],
                [[s["naam"], s["gemiddeld_us"], s["maximum_us"]] for s in rows[-1]["stappen"]])
    if data["constanten"]:
        r.table("constanten", "Constanten uit de metingen.", ["Constante", "Waarde"],
                [[_CONSTANT_NAMES[k], float(v)] for k, v in data["constanten"].items()], 2)
    return r.write()
