"""Experiments that measure the PWS algorithms (§4, §6, §7, §8) in the robot's own C++ code.

Positions are in the PWS field frame: cm, origin in the rear left corner of the arena, x right,
y towards the opponent's goal, angles clockwise from the front.
"""
from __future__ import annotations

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

from bucky.firmware import ekf_bench, frames, glue, ir_ball, sensors
from bucky.firmware import kinematics as kin
from bucky.firmware.hardware import RobotHardwareConfig, RobotTruth, SimHardware
from bucky.firmware.loader import load_firmware
from bucky.firmware.rig import SensorRig
from bucky.game.field import BALL_RADIUS, HALF_H, HALF_W, ROBOT_RADIUS
from bucky.lab.experiments.base import Experiment, register_experiment
from bucky.lab.modules import LabModule
from bucky.lab.params import Param
from bucky.lab.registry import register
from bucky.physics.python_backend import TwoRobotPhysics

ARENA_CM = np.array([182.0, 243.0])
ROBOT_RADIUS_CM = ROBOT_RADIUS * 100.0
MAX_ERROR_CM = float(np.hypot(*ARENA_CM))
DERAILED_CM = 50.0
DT = 0.005
IR_SUBSTEPS = 6
SONAR_PERIOD_S = 0.06
COMPASS_PERIOD_S = 0.02
_PARKED_B = np.zeros(4)


def to_corner(pos_m) -> np.ndarray:
    return frames.sim_to_fw_pos(pos_m) + ARENA_CM / 2.0


def from_corner(pos_cm) -> np.ndarray:
    return frames.fw_to_sim_pos(np.asarray(pos_cm, float) - ARENA_CM / 2.0)


def angle_diff(a: float, b: float) -> float:
    return math.remainder(a - b, math.tau)


def bearing(rel) -> float:
    return math.atan2(rel[0], rel[1])


class _PwsModule(LabModule):
    sensors = ()

    def step(self, ctx, cmd):
        raise NotImplementedError("PWS modules run through PwsBench")


@register
class WheelFormula(_PwsModule):
    """PWS §4: v_wheel = s·sin(d − α), through Motors and the PWM pins."""

    kind = "pws_direction"
    name = "wheel_formula"
    params = {
        "min_pwm": Param(0.5, 0.0, 0.9, 0.01, "Motors::init minimum duty (main.cpp: 0.5)"),
    }


@register
class IrBallFit(_PwsModule):
    """PWS §6: where is the ball, from one frame of the 12 IR sensors."""

    kind = "pws_ir"
    name = "ir_ball"
    params = {
        "method": Param("fit", options=("strongest", "fit", "irring"),
                        help="§6.1 strongest sensor, §6.2 least squares, or the existing IRRing"),
        "max_iterations": Param(4, 0, 20, 1, "Levenberg-Marquardt iterations"),
        "saturation_code": Param(2300.0, 500.0, 4095.0, 1.0, "Readings from here on are dropped"),
        "sigma_deg": Param(15.3, 5.0, 40.0, 0.1, "Width of the Gaussian lobe, both directions"),
        "mount_radius_cm": Param(8.7, 5.0, 12.0, 0.1, "Ring radius the fit assumes"),
        "prediction": Param(False, help="Start from a prediction 10 % and 3° off the truth"),
    }


@register
class SonarFormulas(_PwsModule):
    """PWS §7: x and y from the four sonars, with the sum check."""

    kind = "pws_sonar"
    name = "sonar_formulas"
    params = {
        "correct_heading": Param(True, help="Multiply by cos ψ above 7.5°"),
        "tolerance_cm": Param(10.0, 1.0, 50.0, 1.0, "Sum check tolerance"),
    }


@register
class PwsFilters(_PwsModule):
    """PWS §8: heading, position and ball filter (StateEstimator)."""

    kind = "pws_filters"
    name = "pws_filters"
    params = {
        "heading_process": Param(0.5, 0.001, 2.0, 0.001, "qψ: heading variance per second (rad²/s)"),
        "compass_std_deg": Param(1.146, 0.1, 20.0, 0.01, "√rψ: compass noise (°)"),
        "accel_std": Param(60.0, 5.0, 1000.0, 5.0, "σa: unexpected robot acceleration (cm/s²)"),
        "sonar_std": Param(1.0, 0.1, 10.0, 0.1, "σ0: sonar noise (cm)"),
        "ball_accel_std": Param(300.0, 10.0, 30000.0, 10.0,
                                "σb: unexpected ball acceleration (cm/s²)"),
        "sees_goals": Param(False, help="The sonars are lower than the goals"),
        "ir_sigma_deg": Param(15.3, 5.0, 40.0, 0.1, "Lobe width the IR fit assumes"),
        "model_angle_deg": Param(0.0, 0.0, 20.0, 0.1, "Model error added to R = C: direction"),
        "model_distance": Param(0.0, 0.0, 0.5, 0.01, "Model error added to R = C: distance, rel."),
        "ball_restart": Param(0, 0, 1000, 1, "Restart the ball filter after n refused fits (0: never)"),
    }


class PwsBench:
    def __init__(self, module: LabModule, seed: int = 0) -> None:
        self.fw = load_firmware()
        self.module = module
        self.seed = seed
        self.physics = SimpleNamespace(dt=DT)

    def boot(self, cfg: RobotHardwareConfig) -> SimHardware:
        fw = self.fw
        fw.sim.stop()
        fw.sim.reboot()
        self.rng = np.random.default_rng(self.seed)
        return SimHardware(fw, cfg, self.rng)


def pws_ir_config(fw, model: ir_ball.IRRingModel, p=None):
    """IRFitConfig with the PWS' constants and this board's baseline and K."""
    cfg = fw.IRFitConfig()
    cfg.baselineCode = float(model.baseline)
    cfg.k = float(model.range_k) ** 2
    if p is not None:
        cfg.maxIterations = p.max_iterations
        cfg.saturationCode = p.saturation_code
        cfg.sigmaHorizontalRad = cfg.sigmaVerticalRad = math.radians(p.sigma_deg)
        cfg.mountRadiusCm = p.mount_radius_cm
    return cfg


def _spec(key: str, label: str, unit: str = "", higher: bool = False, summary: bool = True) -> dict:
    return {"key": key, "label": label, "higher_is_better": higher, "unit": unit,
            "summary": summary}


@register_experiment
class WheelDirection(Experiment):
    """Command every direction and compare it with where the wheels really push the robot."""

    name = "wheel_direction"
    module_kind = "pws_direction"
    params = {
        "angle_step_deg": Param(15.0, 1.0, 90.0, 1.0, "Spacing of the commanded directions"),
        "speeds": Param([0.3, 0.6, 1.0], help="Commanded speeds (0..1)"),
        "dead_pwm": Param(0.382, 0.0, 0.9, 0.001, "Duty below which a real motor stands still"),
        "motor_spread": Param(0.0, 0.0, 0.5, 0.01, "Speed difference between motors (σ, fraction)"),
        "repeats": Param(1, 1, 100, 1, "Robots with different motors per direction"),
    }
    metric_specs = [
        _spec("score", "Score", higher=True), _spec("direction_error_deg", "Direction error", "deg"),
        _spec("rotation_rad_s", "Unwanted turning", "rad/s"), _spec("speed_ratio", "Speed ratio"),
    ]

    def scenarios(self) -> list[dict]:
        p, out = self.p, []
        for speed in p.speeds:
            for direction in np.arange(0.0, 360.0, p.angle_step_deg):
                for robot in range(p.repeats):
                    out.append({"id": len(out), "direction_deg": float(direction),
                                "speed": float(speed), "robot": robot})
        return out

    def run_episode(self, ex: PwsBench, scenario: dict, record: bool = False) -> dict:
        fw, p = ex.fw, self.p
        ex.boot(RobotHardwareConfig())
        motors = fw.Motors(fw.board.MOTOR1, fw.board.MOTOR2, fw.board.MOTOR3)
        motors.init(ex.module.p.min_pwm, 1.0, False)
        direction, speed = math.radians(scenario["direction_deg"]), scenario["speed"]
        motors.driveDegrees(scenario["direction_deg"], speed, 0.0)
        fw.sim.advance_ns(4_000_000_000)
        motors.updateAllMotors()
        fw.sim.usb_read()
        duty = [[fw.sim.pad_duty(a), fw.sim.pad_duty(b)] for a, b in fw.board.MOTOR_PINS]
        model = kin.MotorModel(deadband_duty=p.dead_pwm, polarity=(1.0, 1.0, 1.0))
        gains = np.random.default_rng([ex.seed - scenario["id"], scenario["robot"]]).normal(
            1.0, p.motor_spread, 3) if p.motor_spread > 0 else 1.0
        vx, vy, omega = kin.body_twist_from_wheels(model.rim_speeds(duty) * gains)
        signed = math.degrees(angle_diff(math.atan2(vx, vy), direction))
        metrics = {
            "direction_error_deg": abs(signed), "signed_error_deg": signed,
            "rotation_rad_s": abs(omega),
            "speed_ratio": math.hypot(vx, vy) / (speed * model.max_rim_mps),
            "score": -abs(signed),
        }
        return {"metrics": metrics, **({"trace": []} if record else {})}


@register_experiment
class IrFit(Experiment):
    """Put the ball around a still robot and compare the estimate with the real place."""

    name = "ir_fit"
    module_kind = "pws_ir"
    params = {
        "distances_cm": Param([14.0, 17.0, 20.0, 25.0, 30.0, 40.0, 50.0, 70.0, 90.0, 120.0],
                              help="Ball distances from the robot's centre"),
        "angles": Param(24, 4, 360, 1, "Ball directions per distance"),
        "frames": Param(20, 1, 200, 1, "IR frames per ball position"),
        "ball": Param("leds", options=("leds", "isotropic"),
                      help="42 separate LEDs, or one ideal point source"),
        "noise": Param(1.0, 0.0, 50.0, 0.5, "ADC noise (σ, codes)"),
    }
    metric_specs = [
        _spec("score", "Score", higher=True), _spec("angle_error_deg", "Direction error", "deg"),
        _spec("distance_error_cm", "Distance error", "cm"),
        _spec("valid", "Frames with an answer", "pct", higher=True),
        _spec("wrong_solution", "Distance > 30 % off", "pct"),
        _spec("d2", "Normalised error d² (target 2)"),
        _spec("sensors_used", "Sensors used", summary=False),
    ]

    def scenarios(self) -> list[dict]:
        p, out = self.p, []
        step = 360.0 / p.angles
        for distance in p.distances_cm:
            for i in range(p.angles):
                jitter = np.random.default_rng([41, len(out)]).uniform(0.0, step)
                out.append({"id": len(out), "distance_cm": float(distance),
                            "angle_deg": float(i * step + jitter)})
        return out

    def run_episode(self, ex: PwsBench, scenario: dict, record: bool = False) -> dict:
        p, m, fw = self.p, ex.module.p, ex.fw
        base = RobotHardwareConfig()
        model = replace(base.ir, noise=p.noise, ball=replace(base.ir.ball, mode=p.ball))
        hw = ex.boot(replace(base, ir=model))
        angle, distance = math.radians(scenario["angle_deg"]), scenario["distance_cm"]
        hw.set_ir(angle, distance)
        port = fw.GPort()
        ir = int(fw.GSensorKind.IR)
        port.begin(fw.board.G_PORT1 if fw.board.G_PORT1_KIND == ir else fw.board.G_PORT2,
                   fw.GSensorKind.IR)
        fw.sim.advance_ns(60_000_000)
        seq = port.frameSequence()
        cfg = pws_ir_config(fw, model, m)
        old = model.firmware_config(fw)
        guess = fw.BallGuess(angle + math.radians(3.0), distance * 1.1)

        errors, d2, used, iterations, spread = [], [], [], [], []
        seen = 0
        while seen < p.frames:
            fw.sim.advance_ns(100_000)
            if not port.hasNewFrame(seq):
                continue
            seq = port.frameSequence()
            frame = port.readIR()
            seen += 1
            if m.method == "strongest":
                fit = fw.estimate_strongest_sensor(frame, cfg)
            elif m.method == "fit":
                fit = fw.fit_ball(frame, cfg, guess if m.prediction else None)
            else:
                fit = fw.IRRing.estimate(frame, old)
            if not (fit.seen if m.method == "irring" else fit.valid):
                continue
            e = np.array([angle_diff(fit.angle, angle), fit.distanceCm - distance])
            errors.append(e)
            if m.method == "fit":
                used.append(fit.sensorsUsed)
                iterations.append(fit.iterations)
                spread.append([fit.varAngle, fit.varDistance])
            if m.method != "strongest":
                cov = np.array([[fit.varAngle, fit.covAngleDistance],
                                [fit.covAngleDistance, fit.varDistance]], float)
                if np.linalg.det(cov) > 0:
                    d2.append(float(e @ np.linalg.solve(cov, e)))
        fw.sim.usb_read()

        E = np.array(errors) if errors else None
        mean = lambda a: float(np.mean(a)) if len(a) else None   # noqa: E731
        metrics = {
            "angle_error_deg": math.degrees(mean(np.abs(E[:, 0]))) if errors else None,
            "distance_error_cm": mean(np.abs(E[:, 1])) if errors else None,
            "distance_bias_cm": mean(E[:, 1]) if errors else None,
            "valid": len(errors) / p.frames,
            "wrong_solution": mean(np.abs(E[:, 1]) > 0.3 * distance) if errors else None,
            "d2": mean(d2), "sensors_used": mean(used), "iterations": mean(iterations),
            "angle_noise_deg": math.degrees(float(np.std(E[:, 0]))) if errors else None,
            "distance_noise_cm": float(np.std(E[:, 1])) if errors else None,
            "claimed_angle_deg": math.degrees(math.sqrt(mean([s[0] for s in spread])))
            if spread else None,
            "claimed_distance_cm": math.sqrt(mean([s[1] for s in spread])) if spread else None,
        }
        metrics["score"] = -(metrics["distance_error_cm"] + metrics["angle_error_deg"]) \
            if errors else -distance
        return {"metrics": metrics, **({"trace": []} if record else {})}


def _sonar_truth(pos_cm, psi: float, model: sensors.SonarModel, rng, robots=()) -> np.ndarray:
    return sensors.sonar_distances_cm(from_corner(pos_cm), -psi, model, robots=robots, rng=rng)


def _is_inside(pos_cm, margin: float) -> bool:
    return bool(np.all(pos_cm >= margin) and np.all(pos_cm <= ARENA_CM - margin))


@register_experiment
class SonarPositionCheck(Experiment):
    """Stand still all over the field and compute the position from one ping of the sonars."""

    name = "sonar_position"
    module_kind = "pws_sonar"
    params = {
        "step_cm": Param(20.0, 5.0, 60.0, 5.0, "Grid spacing of the robot positions"),
        "headings_deg": Param([0.0, 5.0, 10.0, 20.0, 30.0, 45.0], help="Heading errors ψ"),
        "opponent": Param(False, help="An opponent stands in front of one sonar"),
        "noise_cm": Param(0.5, 0.0, 20.0, 0.1, "Sonar noise (σ)"),
        "scale_error": Param(0.01, 0.0, 0.1, 0.001, "Speed of sound error per episode (σ)"),
        "start_error_cm": Param(2.0, 0.0, 30.0, 0.5, "Error of the filter's prediction (σ)"),
    }
    metric_specs = [
        _spec("score", "Score", higher=True), _spec("position_error_cm", "Position error", "cm"),
        _spec("accepted", "Passes the sum check", "pct", higher=True),
        _spec("gate_detected", "Opponent found by the gate", "pct", higher=True),
        _spec("sum_detected", "Opponent found by the sum check", "pct", higher=True),
        _spec("gate_false_alarm", "Good readings refused", "pct"),
        _spec("opponent_error_cm", "Opponent position error", "cm"),
    ]

    def scenarios(self) -> list[dict]:
        p, out = self.p, []
        margin = ROBOT_RADIUS_CM + 4.0
        for x in np.arange(margin, ARENA_CM[0] - margin + 1e-6, p.step_cm):
            for y in np.arange(margin, ARENA_CM[1] - margin + 1e-6, p.step_cm):
                for heading in p.headings_deg:
                    rng = np.random.default_rng([43, len(out)])
                    psi = math.radians(heading) * rng.choice([-1.0, 1.0])
                    sc = {"id": len(out), "robot_cm": [float(x), float(y)], "psi": float(psi),
                          "heading_deg": float(heading), "opponent_cm": None, "side": None}
                    if p.opponent and not self._place_opponent(sc, rng):
                        continue
                    sc["id"] = len(out)
                    out.append(sc)
        return out

    @staticmethod
    def _place_opponent(sc: dict, rng) -> bool:
        for _ in range(20):
            side = int(rng.integers(4))
            direction = sc["psi"] + side * math.pi / 2 + rng.uniform(-0.1, 0.1)
            pos = np.array(sc["robot_cm"]) + rng.uniform(30.0, 100.0) * np.array(
                [math.sin(direction), math.cos(direction)])
            if _is_inside(pos, ROBOT_RADIUS_CM):
                sc["opponent_cm"], sc["side"] = pos.tolist(), side
                return True
        return False

    def run_episode(self, ex: PwsBench, scenario: dict, record: bool = False) -> dict:
        p, m, fw = self.p, ex.module.p, ex.fw
        base = RobotHardwareConfig()
        hw = ex.boot(base)
        rng = ex.rng
        model = replace(base.sonar, noise_cm=p.noise_cm,
                        cm_per_us=base.sonar.cm_per_us * (1.0 + rng.normal(0.0, p.scale_error)))
        hw.cfg = replace(base, sonar=model)
        pos, psi = np.array(scenario["robot_cm"]), scenario["psi"]
        robots = (from_corner(scenario["opponent_cm"]),) if scenario["opponent_cm"] else ()
        hw.set_sonar_cm(_sonar_truth(pos, psi, model, rng, robots))
        sonar = fw.Sonar()
        sonar.begin(fw.board.SONAR)
        sonar.startRead()
        while not sonar.isReadComplete():
            fw.sim.advance_ns(200_000)
        reading = sonar.processRead()
        fw.sim.usb_read()

        geometry = fw.SonarGeometry()
        geometry.mountRadiusCm = model.mount_radius_cm
        geometry.sumToleranceCm = m.tolerance_cm
        got = fw.compute_sonar_position(reading.distance, reading.valid,
                                        psi if m.correct_heading else 0.0, geometry)
        accepted = got.xValid and got.yValid
        error = math.hypot(got.x - pos[0], got.y - pos[1])

        config = fw.PositionFilterConfig()
        config.geometry = geometry
        filt = fw.PositionFilter(config)
        start = pos + rng.normal(0.0, p.start_error_cm, 2)
        filt.init(float(start[0]), float(start[1]))
        sides = (fw.SonarSide.FRONT, fw.SonarSide.RIGHT, fw.SonarSide.BACK, fw.SonarSide.LEFT)
        refused, opponent_error, surface_error = [], None, None
        skipped = False
        for side in range(4):
            if not reading.valid[side]:
                continue
            result = filt.update(sides[side], reading.distance[side], psi)
            skipped |= result == fw.SonarResult.Skipped
            if result != fw.SonarResult.Opponent:
                continue
            refused.append(side)
            if side == scenario["side"]:
                found = np.array(filt.getOpponent())
                truth = np.array(scenario["opponent_cm"])
                direction = psi + side * math.pi / 2
                centre = found + ROBOT_RADIUS_CM * np.array(
                    [math.sin(direction), math.cos(direction)])
                surface_error = float(np.hypot(*(found - truth)))
                opponent_error = float(np.hypot(*(centre - truth)))
        blocked = scenario["side"]
        clear = [s for s in range(4) if s != blocked and reading.valid[s]]
        metrics = {
            "position_error_cm": error, "accepted": accepted,
            "accepted_error_cm": error if accepted else None,
            "sum_detected": (not accepted) if blocked is not None else None,
            "gate_detected": (blocked in refused) if blocked is not None and not skipped else None,
            "gate_false_alarm": float(np.mean([s in refused for s in clear]))
            if clear and not skipped else None,
            "opponent_error_cm": surface_error, "opponent_centre_error_cm": opponent_error,
            "score": -error,
        }
        return {"metrics": metrics, **({"trace": []} if record else {})}


class _Methods:
    """Every estimator of the comparison, fed with one and the same sensor stream."""

    POSITION = ("raw", "average", "pws", "ekf", "ekf_encoders")
    BALL = ("strongest", "raw", "average5", "average50", "pws", "ekf")

    def __init__(self, fw, p, cfg: RobotHardwareConfig, nominal: RobotHardwareConfig) -> None:
        self.fw = fw
        geometry = fw.SonarGeometry()
        geometry.mountRadiusCm = nominal.sonar.mount_radius_cm
        geometry.seesGoals = p.sees_goals
        self.geometry = geometry
        c = fw.StateEstimatorConfig()
        c.heading.processVariance = p.heading_process
        c.heading.compassVariance = math.radians(p.compass_std_deg) ** 2
        c.position.accelStd = p.accel_std
        c.position.sonarStd = p.sonar_std
        c.position.geometry = geometry
        c.ball.ballAccelStd = p.ball_accel_std
        c.ball.modelAngleStd = math.radians(p.model_angle_deg)
        c.ball.modelDistanceRel = p.model_distance
        c.ball.restartRejects = p.ball_restart
        self.ir = pws_ir_config(fw, nominal.ir)
        self.ir.sigmaHorizontalRad = self.ir.sigmaVerticalRad = math.radians(p.ir_sigma_deg)
        c.ir = self.ir
        self.pws = fw.StateEstimator(c)
        self.ekf, self.ekf_encoders = fw.EKF(), fw.EKF()
        self.old_ir = nominal.ir.firmware_config(fw)
        self.sonar_model = nominal.sonar
        self.sonar_average = (fw.MovingAverage5(), fw.MovingAverage5())
        self.ball_averages = {"average5": (fw.MovingAverage5(), fw.MovingAverage5()),
                              "average50": (fw.MovingAverage50(), fw.MovingAverage50())}
        self.heading_raw = 0.0
        self.position_raw = None
        self.ball_raw = self.ball_strongest = None
        self.d2_sonar, self.d2_ball = [], []
        self.sonar_results = {"accepted": 0, "opponent": 0, "missed": 0, "skipped": 0}
        self.ball_fits = self.ball_rejects = 0

    def start(self, distance, valid, truth) -> None:
        if not self.pws.initFromSonars(distance, valid, 0.0):
            self.pws.init(float(truth[0]), float(truth[1]), 0.0)
        s = self.pws.position().getState()
        x, y = (np.array(s[:2], float) - ARENA_CM / 2.0).tolist()
        for ekf in (self.ekf, self.ekf_encoders):
            ekf.init(x, y, 0.0, 5.0, 0.05)

    def compass(self, psi: float, dt: float) -> None:
        self.heading_raw = psi
        self.pws.updateCompass(psi, dt)
        self.ekf.updateHeading(psi)
        self.ekf_encoders.updateHeading(psi)

    def accelerometer(self, right: float, front: float, dt: float) -> None:
        self.pws.updateAccelerometer(right, front, dt)
        self.ekf.predict(right, front, dt)
        self.ekf_encoders.predict(right, front, dt)

    def echo(self, side: int, distance: float) -> None:
        sides = (self.fw.SonarSide.FRONT, self.fw.SonarSide.RIGHT, self.fw.SonarSide.BACK,
                 self.fw.SonarSide.LEFT)
        result = self.pws.updateSonar(sides[side], distance)
        R = self.fw.SonarResult
        key = {R.Accepted: "accepted", R.Opponent: "opponent", R.MissedEcho: "missed",
               R.Skipped: "skipped"}[result]
        self.sonar_results[key] += 1
        if result != R.Skipped:
            self.d2_sonar.append((self.pws.position().getLastD2(), result == R.Accepted))

    def sonar_position(self, distance, valid) -> None:
        got = self.fw.compute_sonar_position(distance, valid, self.heading_raw, self.geometry)
        if got.xValid and got.yValid:
            self.position_raw = np.array([got.x, got.y])
            self.sonar_average[0].add(got.x)
            self.sonar_average[1].add(got.y)
        for ekf in (self.ekf, self.ekf_encoders):
            s = ekf.getState()
            fix = glue.sonar_localize(distance, valid, s.robotTheta, (s.robotX, s.robotY),
                                      self.sonar_model)
            if fix is not None:
                ekf.updatePosition(*fix)

    def encoders(self, twist) -> None:
        self.ekf_encoders.updateSpeed(*twist)

    def ir_frame(self, frame, dt: float) -> None:
        fw = self.fw
        was_lost = self.pws.ball().isLost()
        used = self.pws.updateIR(frame, dt)
        fit = self.pws.fit()
        if fit.valid and not was_lost:
            self.ball_fits += 1
            self.ball_rejects += not used
            self.d2_ball.append((self.pws.ball().getLastD2(), used))
        psi = self.heading_raw
        raw = fw.fit_ball(frame, self.ir)
        if raw.valid:
            self.ball_raw = self._to_field(raw, psi)
            for average in self.ball_averages.values():
                average[0].add(float(self.ball_raw[0]))
                average[1].add(float(self.ball_raw[1]))
        strongest = fw.estimate_strongest_sensor(frame, self.ir)
        if strongest.valid:
            self.ball_strongest = self._to_field(strongest, psi)
        old = fw.IRRing.estimate(frame, self.old_ir)
        if old.seen:
            self.ekf.updateBall(old.angle, old.distanceCm)

    @staticmethod
    def _to_field(fit, psi: float) -> np.ndarray:
        return fit.distanceCm * np.array([math.sin(fit.angle + psi), math.cos(fit.angle + psi)])

    def positions(self) -> dict:
        ekf = {k: np.array([e.getState().robotX, e.getState().robotY], float) + ARENA_CM / 2.0
               for k, e in (("ekf", self.ekf), ("ekf_encoders", self.ekf_encoders))}
        average = np.array([a.average() for a in self.sonar_average]) \
            if self.position_raw is not None else None
        return {"raw": self.position_raw, "average": average,
                "pws": np.array(self.pws.position().getState()[:2], float), **ekf}

    def speeds(self) -> dict:
        out = {k: np.array([e.getState().speedX, e.getState().speedY], float)
               for k, e in (("ekf", self.ekf), ("ekf_encoders", self.ekf_encoders))}
        return {"pws": np.array(self.pws.position().getState()[2:], float), **out}

    def headings(self) -> dict:
        return {"raw": self.heading_raw, "pws": self.pws.heading().getHeading(),
                "ekf": self.ekf.getState().robotTheta}

    def balls(self) -> dict:
        s = self.ekf.getState()
        averages = {k: np.array([a.average() for a in v]) if self.ball_raw is not None else None
                    for k, v in self.ball_averages.items()}
        return {"strongest": self.ball_strongest, "raw": self.ball_raw, **averages,
                "pws": np.array(self.pws.ball().getState()[:2], float),
                "ekf": np.array([s.ballX - s.robotX, s.ballY - s.robotY], float)}


MOTIONS = ("still", "line", "circle", "figure8")


def _path(motion: str, t: float, centre, speed: float, swing: float):
    heading = swing * math.sin(math.tau * 0.4 * t)
    omega = swing * math.tau * 0.4 * math.cos(math.tau * 0.4 * t)
    ease = min(1.0, t)
    centre = np.asarray(centre, float)
    if motion == "still" or speed <= 0:
        return centre, np.zeros(2), heading, omega
    radius = {"line": 0.35, "circle": 0.3, "figure8": 0.35}[motion]
    w = speed / radius
    a = w * (t - 0.5 if t > 1.0 else 0.5 * t * t)
    rate = w * ease
    if motion == "line":
        return centre + [radius * math.sin(a), 0.0], \
            np.array([radius * rate * math.cos(a), 0.0]), heading, omega
    if motion == "circle":
        return centre + radius * np.array([math.cos(a) - 1.0, math.sin(a)]), \
            radius * rate * np.array([-math.sin(a), math.cos(a)]), heading, omega
    return centre + radius * np.array([math.sin(a), 0.5 * math.sin(2 * a)]), \
        radius * rate * np.array([math.cos(a), math.cos(2 * a)]), heading, omega


@register_experiment
class FilterTracking(Experiment):
    """Drive paths with a rolling ball and compare raw readings, averages, the PWS filters and
    the old EKF, all fed with the same noisy sensor stream."""

    name = "filter_tracking"
    module_kind = "pws_filters"
    params = {
        "objective": Param("position", options=("position", "ball", "heading"),
                           help="Which mean error is the score"),
        "motion": Param("mixed", options=("mixed", *MOTIONS), help="Robot path"),
        "starts": Param(6, 1, 50, 1, "Different starts per path"),
        "speed_cm_s": Param(50.0, 0.0, 200.0, 5.0, "Path speed"),
        "swing_deg": Param(5.0, 0.0, 180.0, 1.0, "The heading swings this far to both sides"),
        "ball_speed_cm_s": Param(40.0, 0.0, 200.0, 5.0, "Ball start speed"),
        "duration_s": Param(6.0, 1.5, 60.0, 1.0, "Episode length"),
        "settle_s": Param(1.0, 0.0, 5.0, 0.5, "Errors count after this"),
        "opponent": Param(False, help="An opponent circles the robot and blocks sonars"),
        "compass_noise_lsb": Param(2.0, 0.0, 30.0, 0.5, "Magnetometer noise (σ, LSB)"),
        "accel_noise_mg": Param(4.0, 0.0, 200.0, 1.0, "Accelerometer noise (σ, mg)"),
        "accel_bias_mg": Param(10.0, 0.0, 100.0, 1.0, "Accelerometer offset per episode (σ, mg)"),
        "sonar_noise_cm": Param(0.5, 0.0, 20.0, 0.1, "Sonar noise (σ)"),
        "sonar_scale_error": Param(0.01, 0.0, 0.1, 0.005, "Speed of sound error per episode (σ)"),
        "sonar_dropout": Param(0.02, 0.0, 1.0, 0.01, "Chance that an echo is lost"),
        "ir_cycle": Param("firmware", options=("firmware", "pws"),
                          help="IR frames as GPort reads them (26.7 ms), or every 833 µs"),
        "ir_noise": Param(1.0, 0.0, 50.0, 0.5, "IR ADC noise (σ, codes)"),
        "ir_power_error": Param(0.1, 0.0, 0.5, 0.05, "Ball brightness error per episode (σ)"),
    }
    metric_specs = [
        _spec("score", "Score", higher=True),
        *[_spec(f"position_{k}_cm", f"Position error, {k}", "cm") for k in _Methods.POSITION],
        *[_spec(f"ball_{k}_cm", f"Ball error, {k}", "cm") for k in _Methods.BALL],
        *[_spec(f"heading_{k}_deg", f"Heading error, {k}", "deg") for k in ("raw", "pws", "ekf")],
        _spec("d2_sonar", "Mean d² sonar (target 1)"), _spec("d2_ball", "Mean d² ball (target 2)"),
        _spec("ball_lost", "Ball lost", "pct"),
        _spec("ball_derailed", "Ball filter > 50 cm off", "pct"),
    ]

    def scenarios(self) -> list[dict]:
        p, out = self.p, []
        for motion in MOTIONS if p.motion == "mixed" else (p.motion,):
            for start in range(p.starts):
                rng = np.random.default_rng([47, MOTIONS.index(motion), start])
                centre = rng.uniform([-HALF_W + 0.45, -HALF_H + 0.3], [HALF_W - 0.45, HALF_H - 0.3])
                a, d = rng.uniform(-math.pi, math.pi), rng.uniform(0.3, 0.6)
                ball = np.clip(centre + d * np.array([math.cos(a), math.sin(a)]),
                               [-HALF_W + BALL_RADIUS, -HALF_H + BALL_RADIUS],
                               [HALF_W - BALL_RADIUS, HALF_H - BALL_RADIUS])
                b = rng.uniform(-math.pi, math.pi)
                velocity = p.ball_speed_cm_s / 100.0 * np.array([math.cos(b), math.sin(b)])
                out.append({"id": len(out), "robot": centre.tolist(), "ball": ball.tolist(),
                            "ball_vel": velocity.tolist(), "motion": motion})
        return out

    def _config(self, nominal: RobotHardwareConfig, rng) -> RobotHardwareConfig:
        p = self.p
        gain = max(0.3, 1.0 + rng.normal(0.0, p.ir_power_error))
        led = nominal.ir.ball.led_i0_w_sr * gain
        return replace(
            nominal,
            compass=replace(nominal.compass, noise_lsb=p.compass_noise_lsb),
            accel=replace(nominal.accel, noise_mg=p.accel_noise_mg,
                          bias_mg=(*rng.normal(0.0, p.accel_bias_mg, 2).tolist(), 0.0)),
            sonar=replace(nominal.sonar, noise_cm=p.sonar_noise_cm, dropout=p.sonar_dropout,
                          cm_per_us=nominal.sonar.cm_per_us
                          * (1.0 + rng.normal(0.0, p.sonar_scale_error))),
            ir=replace(nominal.ir, noise=p.ir_noise,
                       ball=replace(nominal.ir.ball, mode="leds", led_i0_w_sr=led)),
        )

    def run_episode(self, ex: PwsBench, scenario: dict, record: bool = False) -> dict:
        p, fw = self.p, ex.fw
        nominal = RobotHardwareConfig()
        cfg = self._config(nominal, np.random.default_rng([ex.seed, 53]))
        hw = ex.boot(cfg)
        rng = ex.rng
        physics = TwoRobotPhysics(DT)
        physics.set_removed("b", True)
        physics.place_ball(np.array(scenario["ball"]), np.array(scenario["ball_vel"]) * 0.0)
        physics.place_robot("a", np.array(scenario["robot"]), 0.0)
        state = physics.state_a()
        hw.apply_truth(RobotTruth(pos_m=state.robot_pos, heading=0.0, ball_m=state.ball_pos))
        rig = SensorRig(fw)
        methods = _Methods(fw, ex.module.p, cfg, nominal)

        def ping(robots=()):
            s = physics.state_a()
            hw.set_sonar_cm(sensors.sonar_distances_cm(s.robot_pos, float(s.robot_heading),
                                                       cfg.sonar, robots=robots, rng=rng))
            rig.sonar.startRead()

        ping()
        while not rig.sonar.isReadComplete():
            fw.sim.advance_ns(200_000)
        first = rig.sonar.processRead()
        methods.start(first.distance, first.valid, to_corner(state.robot_pos))
        physics.place_ball(np.array(scenario["ball"]), np.array(scenario["ball_vel"]))
        rig.new_ir_frame()

        phase, spin = rng.uniform(0.0, math.tau), rng.choice([-1.0, 1.0]) * rng.uniform(0.5, 1.2)
        spacing = rng.uniform(0.28, 0.45)
        t0 = last_ir = fw.sim.now_ns()
        clock, pinging = t0, False
        previous = np.zeros(2)
        errors: dict[str, list] = {}
        trace: list[dict] = []
        lost = visible = counted = 0

        def note(key: str, value: float) -> None:
            errors.setdefault(key, []).append(value)

        ir_range = cfg.ir.max_range_cm()
        steps = int(round(p.duration_s / DT))
        for k in range(steps):
            t = (k + 1) * DT
            before = physics.state_a()
            physics.step(ekf_bench.follow(before, *_path(scenario["motion"], t, scenario["robot"],
                                               p.speed_cm_s / 100.0, math.radians(p.swing_deg))),
                         _PARKED_B)
            now = physics.state_a()
            accel = (now.robot_vel - previous) / DT
            previous = now.robot_vel.copy()
            robots = ()
            if p.opponent:
                a = phase + spin * t
                spot = now.robot_pos + spacing * np.array([math.cos(a), math.sin(a)])
                if _is_inside(to_corner(spot), ROBOT_RADIUS_CM):
                    robots = (spot,)
            heading = float(now.robot_heading)
            truth = RobotTruth(pos_m=now.robot_pos, heading=heading, vel_mps=now.robot_vel,
                               omega=float(now.robot_omega), accel_mps2=accel)
            hw.set_heading(heading)
            hw.set_accel(frames.world_to_fw_body(accel, heading) / 9.81)
            rim = kin.wheel_rim_speeds(frames.world_to_fw_body(now.robot_vel, heading),
                                       -truth.omega)
            hw.set_encoder_rates(sensors.encoder_rates(rim, cfg.encoders))

            if k % round(SONAR_PERIOD_S / DT) == 0:
                ping(robots)
                pinging = True
            for i in range(1, IR_SUBSTEPS + 1):
                f = i / IR_SUBSTEPS
                codes = hw.set_ir_scene(before.robot_pos + f * (now.robot_pos - before.robot_pos),
                                        heading,
                                        before.ball_pos + f * (now.ball_pos - before.ball_pos),
                                        now.ball_vel, robots=robots, dt=DT / IR_SUBSTEPS)
                clock = t0 + int((k + f) * DT * 1e9)
                wait = clock - fw.sim.now_ns()
                if wait > 0:
                    fw.sim.advance_ns(wait)
                if pinging:
                    for side in range(4):
                        distance = rig.sonar.takeEcho(side)
                        if distance is not None:
                            methods.echo(side, distance)
                    if rig.sonar.isReadComplete():
                        r = rig.sonar.processRead()
                        methods.sonar_position(r.distance, r.valid)
                        pinging = False
                frame = rig.new_ir_frame()
                if p.ir_cycle == "pws":
                    noisy = codes[:12] + rng.normal(0.0, p.ir_noise, 12)
                    frame = [int(v) for v in np.clip(np.round(noisy), 0, 4095)] + [0] * 4
                if frame:
                    stamp = fw.sim.now_ns()
                    methods.ir_frame(frame, (stamp - last_ir) * 1e-9)
                    last_ir = stamp

            if k % round(COMPASS_PERIOD_S / DT) == 0 and rig.compass.update():
                methods.compass(math.remainder(math.radians(rig.compass.getOffset()), math.tau),
                                COMPASS_PERIOD_S)
            reading = rig.accel.read()
            if reading is not None:
                methods.accelerometer(reading[0], reading[1], DT)
            for i in range(3):
                fw.encoder_update_speed(i)
            if k % round(COMPASS_PERIOD_S / DT) == 0:
                methods.encoders(glue.encoder_body_twist(
                    [fw.encoder_get_speed(i) for i in range(3)], cfg.encoders))
            fw.sim.usb_read()

            position, ball = to_corner(now.robot_pos), to_corner(now.ball_pos)
            relative = ball - position
            estimates, balls = methods.positions(), methods.balls()
            is_lost = methods.pws.ball().isLost()
            if t >= p.settle_s:
                for name, value in estimates.items():
                    if value is not None:
                        note(f"position_{name}_cm", float(np.hypot(*(value - position))))
                velocity = frames.sim_to_fw_pos(now.robot_vel)
                for name, value in methods.speeds().items():
                    note(f"speed_{name}_cm_s", float(np.hypot(*(value - velocity))))
                for name, value in methods.headings().items():
                    note(f"heading_{name}_deg",
                         abs(math.degrees(angle_diff(value, frames.sim_to_fw_heading(heading)))))
                counted += 1
                lost += is_lost
                if float(np.hypot(*relative)) <= ir_range:
                    visible += 1
                    if not is_lost:
                        for name, value in balls.items():
                            if value is not None:
                                note(f"ball_{name}_cm", min(MAX_ERROR_CM, float(
                                    np.hypot(*(value - relative)))))
            if record and k % 4 == 0:
                est = estimates["pws"]
                marks = {"E": from_corner(est).tolist()}
                if not is_lost:
                    marks["EB"] = from_corner(est + balls["pws"]).tolist()
                trace.append({
                    "t": round(t, 3),
                    "r": [float(now.robot_pos[0]), float(now.robot_pos[1]), heading],
                    "b": [float(now.ball_pos[0]), float(now.ball_pos[1])], "m": marks,
                    "position": {n: None if v is None else [float(x) for x in v]
                                 for n, v in estimates.items()},
                    "position_truth": position.tolist(),
                    "ball": {n: None if v is None else [float(x) for x in v]
                             for n, v in balls.items()},
                    "ball_truth": relative.tolist()})

        metrics: dict = {}
        for group, names, unit in (("position", _Methods.POSITION, "cm"),
                                   ("ball", _Methods.BALL, "cm"),
                                   ("heading", ("raw", "pws", "ekf"), "deg"),
                                   ("speed", ("pws", "ekf", "ekf_encoders"), "cm_s")):
            for name in names:
                key = f"{group}_{name}_{unit}"
                metrics[key] = float(np.mean(errors[key])) if errors.get(key) else None
        total = sum(methods.sonar_results.values()) or 1

        def mean_d2(values, accepted_only: bool):
            chosen = [d for d, ok in values if ok or not accepted_only]
            return float(np.mean(chosen)) if chosen else None

        metrics |= {
            "d2_sonar": mean_d2(methods.d2_sonar, True),
            "d2_sonar_all": mean_d2(methods.d2_sonar, False),
            "d2_ball": mean_d2(methods.d2_ball, True),
            "d2_ball_all": mean_d2(methods.d2_ball, False),
            "sonar_refused": 1.0 - methods.sonar_results["accepted"] / total,
            "ball_refused": methods.ball_rejects / methods.ball_fits if methods.ball_fits else None,
            "restarts": methods.pws.position().getRestarts(),
            "ball_restarts": methods.pws.ball().getRestarts(),
            "ball_lost": lost / counted if counted else None,
            "ball_derailed": (metrics["ball_pws_cm"] > DERAILED_CM)
            if metrics["ball_pws_cm"] is not None else None,
            "ball_in_range": visible / counted if counted else None,
        }
        key = {"position": "position_pws_cm", "ball": "ball_pws_cm",
               "heading": "heading_pws_deg"}[p.objective]
        worst = 100.0
        metrics["score"] = -(metrics[key] if metrics[key] is not None else worst)
        if p.objective == "ball" and metrics["ball_in_range"]:
            metrics["score"] -= 30.0 * (metrics["ball_lost"] or 0.0)
        return {"metrics": metrics, **({"trace": trace} if record else {})}
