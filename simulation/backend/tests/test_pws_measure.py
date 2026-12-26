"""The measuring programs, the reading of their output and the Dutch reports."""
from __future__ import annotations

import json
import math
from dataclasses import replace

import numpy as np
import pytest

from bucky.pws import meten
from bucky.pws.report import Report, nl

BOOT_S = 5.6


def lines_of(tag, rows):
    return [f"MEET;{tag};" + ";".join(f"{v}" for v in row) for row in rows] + [f"MEET;{tag};einde"]


def test_dutch_numbers():
    assert nl(1234.56, 1) == "1234,6"
    assert nl(-0.5, 2) == "−0,50"
    assert nl(None) == nl(float("nan")) == "–"
    assert nl(True) == "ja" and nl(7) == "7" and nl(-32) == "−32"


def test_report_writes_table_csv_and_settings(tmp_path):
    r = Report(tmp_path, 6, "Proef", {"seed": 3})
    r.table("t", "Een tabel.", ["Naam", "Fout (cm)"], [["a", 1.25], ["b", None]], 2)
    text = r.write().read_text()
    assert "**Tabel 6.1** Een tabel." in text and "| a | 1,25 |" in text and "| b | – |" in text
    assert (tmp_path / "t.csv").read_text("utf-8-sig").splitlines()[1] == "a;1,25"
    assert json.loads((tmp_path / "instellingen.json").read_text())["seed"] == 3


def test_parser_ignores_other_output_and_a_half_series():
    rows = [[50.0 + 0.1 * (i % 3), -1.0, 20.0, 30.0] for i in range(100)]
    log = ["Accel WHO_AM_I: 0x33", *lines_of("sonar", rows[:40]), "ruis", *lines_of("sonar", rows)]
    for live in (False, True):
        assert len(meten.read_series(log, "sonar", live=live)["sonar"]) == 100
    with pytest.raises(ValueError, match="geen volledige"):
        meten.read_series(log[:30], "sonar")


def test_sonar_analysis():
    rng = np.random.default_rng(0)
    rows = [[v, -1.0, 20.0, 30.0] for v in rng.normal(51.0, 0.4, 100)]
    out = meten.analyse("sonar", {"sonar": rows}, afstand=50.0)
    assert out["afwijking_cm"] == pytest.approx(1.0, abs=0.15)
    assert out["sigma_cm"] == pytest.approx(0.4, rel=0.2)
    with pytest.raises(ValueError, match="geen echo"):
        meten.analyse("sonar", {"sonar": rows}, afstand=50.0, zijde="rechts")
    with pytest.raises(ValueError, match="--afstand"):
        meten.analyse("sonar", {"sonar": rows})


def test_compass_spread_around_north():
    rows = [[359.0 if i % 2 else 1.0, 100, 0] for i in range(200)]
    out = meten.analyse("kompas", {"kompas_uit": rows, "kompas_aan": rows})
    assert out["kompas_aan"]["sigma_graden"] == pytest.approx(1.0, abs=0.01)
    assert out["verschuiving_graden"] == pytest.approx(0.0, abs=1e-6)


def test_driven_direction_from_the_sonars():
    row = [45.0, 100.0, 80.0, 100.0, 80.0, 0.0, 80.0, 60.0, 120.0, 100.0, 0.0]
    d = meten.analyse("richting", {"richting": [row]})["ritten"][0]
    assert d["gereden_graden"] == pytest.approx(45.0)
    assert d["fout_graden"] == pytest.approx(0.0, abs=1e-9)


def test_ir_constants_are_recovered_from_known_positions():
    k, sigma = 4.2e5, math.radians(13.5)
    made = [{"type": "ir", "afstand_cm": 0.0, "hoek_graden": 0.0, "gemiddelde": [4.0] * 12,
             "sigma": [1.2] * 12}]
    for d in (25.0, 40.0, 60.0):
        for a in (0.0, 10.0, 15.0):
            codes = meten._sensor_model(math.radians(a), d, k, sigma) + 4.0
            made.append({"type": "ir", "afstand_cm": d, "hoek_graden": a,
                         "gemiddelde": codes.tolist(), "sigma": [1.2] * 12})
    got = meten.constants(made)
    assert got["ir_k"] == pytest.approx(k, rel=0.01)
    assert got["ir_sigma_graden"] == pytest.approx(13.5, abs=0.05)
    assert got["ir_ruis"] == pytest.approx(1.2)


def test_a_repeated_measurement_replaces_the_old_one(tmp_path):
    path = tmp_path / "gemeten.json"
    m = {"type": "sonar", "zijde": "voor", "afstand_cm": 50.0, "sigma_cm": 0.4}
    meten.store(path, m)
    data = meten.store(path, {**m, "sigma_cm": 0.6})
    assert len(data["metingen"]) == 1 and data["constanten"]["sonar_ruis_cm"] == pytest.approx(0.6)


class Robot:
    """Runs a measuring program on the simulated board with fresh noise every few ms."""

    def __init__(self, fw, **noise):
        from bucky.firmware.hardware import RobotHardwareConfig, SimHardware

        base = RobotHardwareConfig()
        cfg = replace(base,
                      compass=replace(base.compass, noise_lsb=noise.get("compass", 0.0)),
                      accel=replace(base.accel, noise_mg=noise.get("accel", 0.0),
                                    bias_mg=noise.get("bias", (0.0, 0.0, 0.0))),
                      ir=replace(base.ir, noise=noise.get("ir", 0.0)))
        self.fw, self.rng = fw, np.random.default_rng(5)
        self.hw = SimHardware(fw, cfg, self.rng)
        self.sonar = np.array([100.0, 50.0, 80.0, 60.0])
        self.sonar_noise = noise.get("sonar", 0.0)

    def run(self, program, seconds, step_ms=5, buttons=()):
        s = self.fw.sim
        s.start(program)
        out = b""
        for at in buttons:
            self.hw.press_button(1, at_us=at * 1e6)
        for k in range(int(seconds * 1000 / step_ms)):
            self.hw.set_heading(0.0)
            self.hw.set_accel((0.0, 0.0))
            self.hw.set_sonar_cm(self.sonar + self.rng.normal(0, self.sonar_noise, 4))
            status = s.run_until_ns(int((k + 1) * step_ms * 1e6), 30.0)
            assert status in ("parked", "finished"), (status, s.error())
            out += s.usb_read()
        return out.decode(errors="replace").splitlines()


def test_sonar_program_recovers_the_noise(sim):
    lines = Robot(sim, sonar=0.8).run("testMeasureSonar", BOOT_S + 8)
    out = meten.analyse("sonar", meten.read_series(lines, "sonar"), afstand=100.0)
    assert out["n"] == 100 and out["gemist"] == 0
    assert out["sigma_cm"] == pytest.approx(0.8, rel=0.25)
    assert out["afwijking_cm"] == pytest.approx(0.0, abs=0.3)


def test_accelerometer_program_recovers_offset_and_noise(sim):
    lines = Robot(sim, accel=6.0, bias=(12.0, -7.0, 0.0)).run("testMeasureAccel", BOOT_S + 8)
    out = meten.analyse("versnelling", meten.read_series(lines, "versnelling"))
    assert out["offset_mg"] == pytest.approx([12.0, -7.0], abs=1.0)
    assert out["sigma_mg"] == pytest.approx([6.0, 6.0], rel=0.15)


def test_compass_program_waits_for_the_button(sim):
    robot = Robot(sim, compass=2.0)
    lines = robot.run("testMeasureCompass", BOOT_S + 13, buttons=(BOOT_S + 5.5,))
    out = meten.analyse("kompas", meten.read_series(lines, "kompas"))
    for tag in ("kompas_uit", "kompas_aan"):
        assert out[tag]["sigma_lsb"] == pytest.approx(2.0, rel=0.2)


def test_compass_program_keeps_the_motors_off_until_the_button(sim):
    lines = Robot(sim).run("testMeasureCompass", BOOT_S + 8)
    assert not any("kompas_aan" in x for x in lines)
    assert all(sim.sim.pad_duty(p) == 0.0 for pair in sim.board.MOTOR_PINS for p in pair)


def test_ir_program_reports_every_sensor_and_the_cycle(sim):
    robot = Robot(sim, ir=1.5)
    robot.hw.set_ir(0.0, 40.0)
    lines = robot.run("testMeasureIR", BOOT_S + 4)
    out = meten.analyse("ir", meten.read_series(lines, "ir"), afstand=40.0)
    assert len(out["gemiddelde"]) == 12 and int(np.argmax(out["gemiddelde"])) == 0
    assert out["cyclus_ms"] == pytest.approx(26.7, abs=1.5)


def test_direction_program_waits_then_drives(sim):
    robot = Robot(sim)
    presses = [BOOT_S + 1 + 5 * i for i in range(8)]
    lines = robot.run("testMeasureDirection", BOOT_S + 41, buttons=presses)
    rows = meten.read_series(lines, "richting")["richting"]
    assert [r[0] for r in rows] == [45.0 * i for i in range(8)]
    assert all(len(r) == 11 for r in rows)


def test_timing_program_reports_every_step(sim):
    lines = Robot(sim).run("testMeasureTiming", BOOT_S + 1)
    steps = meten.analyse("rekentijd", meten.read_series(lines, "rekentijd"))["stappen"]
    assert [s["naam"] for s in steps] == ["fit", "fit_en_balfilter", "positie_voorspellen",
                                          "positie_sonar", "kompas"]
