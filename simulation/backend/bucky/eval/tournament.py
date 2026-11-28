"""Headless round-robin tournament: play every pair of policies and roll out a league table.

This is the single source of truth for standings, shared by the CLI (``scripts/tournament.py``)
and the frontend competition bracket (the backend tournament service drives ``run_round_robin``
directly and streams the standings).

Each pairing plays ``matches_per_pairing`` full matches with alternating sides + kickoff (so
home/away is balanced). Results roll up into a football-style table: 3 points a win, 1 a draw,
ranked by points → goal difference → goals for. An Elo rating is tracked as a secondary signal.

Besides the score, every match records a per-side **behaviour profile** (:class:`MatchStats`:
possession, territory, shots on target, kicked goals, rule violations, movement). These
aggregate into each :class:`Standing` and feed :mod:`bucky.eval.scouting`, which turns the
league into a strengths/weaknesses report per entrant.

Matches run headless with no real-time throttle so a full round-robin completes in
minutes rather than hours; ``workers > 1`` spreads matches across processes (entrants are then
passed as :class:`~bucky.policies.PolicyRef`/paths and loaded once per worker). Results are
always folded in schedule order, so the table and Elo are identical to a serial run.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any, Callable, Sequence

# Any object satisfying ``predict(obs, deterministic=True) -> (action, _)``, or (for the
# parallel path) a PolicyRef / artifact path string that ``load_policy`` resolves.
Policy = Any
# (label, policy) — the label names the entrant in the standings.
Entrant = tuple[str, Policy]

# ── behaviour profile ───────────────────────────────────────────────────────────────────────
# Raw per-side counters for one match (all additive, so they sum across matches).
STAT_KEYS = (
    "steps",              # sim steps played
    "active_steps",       # steps the robot was on the field (not suspended/defective)
    "possession_steps",   # robot is the nearer one AND within reach of the ball
    "attack_steps",       # ball in the half this side attacks
    "danger_steps",       # ball in this side's own defensive third
    "kicks_on_target",    # kick whose ball trajectory heads into the opponent goal mouth
    "kicked_goals",       # goals scored within KICK_GOAL_WINDOW of this side's own kick
    "out_of_bounds",      # suspensions for leaving the field
    "defective",          # defective removals (stall / camping in own goal area)
    "goals_disallowed",   # goals voided because this side was suspended
    "lack_of_progress",   # ball relocations for a stalled contest (shared by both sides)
    "distance_m",         # metres driven while on the field
    "idle_steps",         # on-field steps with ~zero motion
    "ball_dist_sum",      # Σ distance robot→ball (on-field steps), for the mean
    "clean_sheets",       # matches without conceding
)

_DT = 0.02                      # sim step (s) — bucky.physics.python_backend.DT
_REACH = 0.11 + 0.021 + 0.04    # robot radius + ball radius + margin → "has the ball"
_HALF_W = 0.915                 # goal-line x
_GOAL_HALF = 0.225              # goal mouth half-width
_SHOT_LOOKAHEAD = 5             # steps after a kick to read the ball's heading
_SHOT_MIN_SPEED = 0.3           # m/s — slower than this isn't a shot
_KICK_GOAL_WINDOW = int(3.0 / _DT)   # a goal ≤ 3 s after your kick counts as a kicked goal
_JUMP = 0.2                     # m/step — anything bigger is a teleport (kickoff/relocation)
_IDLE = 0.01 * _DT              # m/step — below 1 cm/s counts as idle
# A suspended/defective robot is parked off-field (python_backend._OFF_FIELD, y ≈ −2.4); any
# |y| past the arena wall band means "not on the field". Read from position, not events: a
# kickoff after a goal restores both robots without emitting ``reenter_*``.
_OFF_FIELD_Y = 1.0


def _empty_stats() -> dict:
    return {k: 0.0 for k in STAT_KEYS}


class _SideTracker:
    """Accumulates one side's :data:`STAT_KEYS` from successive match frames."""

    def __init__(self, side: str) -> None:
        self.side = side
        self.sign = 1.0 if side == "a" else -1.0      # A attacks +x, B attacks −x
        self.s = _empty_stats()
        self.removed = False
        self.prev_pos = None
        self.pending: list[list] = []                  # [steps_left, start_pos, last_pos]
        self.last_kick_step = -10**9

    def _judge_shot(self, start, end) -> bool:
        vx, vy = (end[0] - start[0]) * self.sign, end[1] - start[1]
        speed = math.hypot(vx, vy) / (_SHOT_LOOKAHEAD * _DT)
        if vx <= 0 or speed < _SHOT_MIN_SPEED:
            return False
        x0 = start[0] * self.sign
        y_at_line = start[1] + vy * (_HALF_W - x0) / vx
        return abs(y_at_line) < _GOAL_HALF

    def update(self, step: int, pos, opp_pos, ball, kicked: bool, events: list,
               scored: bool) -> None:
        s = self.s
        s["steps"] += 1
        tag = self.side
        if f"out_of_bounds_{tag}" in events:
            s["out_of_bounds"] += 1
        if any(e.startswith(f"defective_{tag}_") for e in events):
            s["defective"] += 1
        self.removed = abs(pos[1]) > _OFF_FIELD_Y
        if f"goal_{tag}_disallowed" in events:
            s["goals_disallowed"] += 1
        if "lack_of_progress" in events:
            s["lack_of_progress"] += 1

        bx = ball[0] * self.sign
        if bx > 0:
            s["attack_steps"] += 1
        if bx < -_HALF_W / 3:
            s["danger_steps"] += 1

        # Shots: read the ball heading a few steps after each kick. A goal in the window is
        # on target by definition; a teleport (relocation/kickoff) ends the window early.
        teleported = any(math.hypot(ball[0] - p[2][0], ball[1] - p[2][1]) > _JUMP
                         for p in self.pending)
        still = []
        for p in self.pending:
            if scored:
                s["kicks_on_target"] += 1
                continue
            if teleported:
                s["kicks_on_target"] += float(self._judge_shot(p[1], p[2]))
                continue
            p[0] -= 1
            p[2] = (ball[0], ball[1])
            if p[0] <= 0:
                s["kicks_on_target"] += float(self._judge_shot(p[1], p[2]))
            else:
                still.append(p)
        self.pending = still
        if kicked:
            self.pending.append([_SHOT_LOOKAHEAD, (ball[0], ball[1]), (ball[0], ball[1])])
            self.last_kick_step = step
        if scored and step - self.last_kick_step <= _KICK_GOAL_WINDOW:
            s["kicked_goals"] += 1

        if self.removed:
            self.prev_pos = None
            return
        s["active_steps"] += 1
        d_ball = math.hypot(pos[0] - ball[0], pos[1] - ball[1])
        d_opp = math.hypot(opp_pos[0] - ball[0], opp_pos[1] - ball[1])
        s["ball_dist_sum"] += d_ball
        if d_ball < _REACH and d_ball <= d_opp:
            s["possession_steps"] += 1
        if self.prev_pos is not None:
            moved = math.hypot(pos[0] - self.prev_pos[0], pos[1] - self.prev_pos[1])
            if moved < _JUMP:
                s["distance_m"] += moved
                if moved < _IDLE:
                    s["idle_steps"] += 1
        self.prev_pos = (pos[0], pos[1])


def behaviour_rates(stats: dict, played: int, goals_for: int, goals_against: int,
                    kicks: int) -> dict:
    """Per-match / per-time rates derived from summed :data:`STAT_KEYS` counters."""
    def ratio(n, d):
        return round(n / d, 4) if d else 0.0
    steps, active = stats.get("steps", 0), stats.get("active_steps", 0)
    m = played or 1
    return {
        "possession_pct": ratio(stats.get("possession_steps", 0), steps),
        "attack_pct": ratio(stats.get("attack_steps", 0), steps),
        "danger_pct": ratio(stats.get("danger_steps", 0), steps),
        "on_target_per_match": round(stats.get("kicks_on_target", 0) / m, 2),
        "on_target_pct": ratio(stats.get("kicks_on_target", 0), kicks),
        "kicked_goal_pct": ratio(stats.get("kicked_goals", 0), goals_for),
        "goals_per_match": round(goals_for / m, 2),
        "conceded_per_match": round(goals_against / m, 2),
        "clean_sheet_pct": ratio(stats.get("clean_sheets", 0), played),
        "oob_per_match": round(stats.get("out_of_bounds", 0) / m, 2),
        "defective_per_match": round(stats.get("defective", 0) / m, 2),
        "disallowed_per_match": round(stats.get("goals_disallowed", 0) / m, 2),
        "lop_per_match": round(stats.get("lack_of_progress", 0) / m, 2),
        "off_field_pct": ratio(steps - active, steps),
        "mean_speed": ratio(stats.get("distance_m", 0), active * _DT),
        "idle_pct": ratio(stats.get("idle_steps", 0), active),
        "mean_ball_dist": ratio(stats.get("ball_dist_sum", 0), active),
    }


@dataclass
class Standing:
    label: str
    played: int = 0
    wins: int = 0
    draws: int = 0
    losses: int = 0
    goals_for: int = 0
    goals_against: int = 0
    kicks: int = 0
    elo: float = 1000.0
    stats: dict = field(default_factory=_empty_stats)

    @property
    def points(self) -> int:
        return 3 * self.wins + self.draws

    @property
    def goal_diff(self) -> int:
        return self.goals_for - self.goals_against

    def to_dict(self) -> dict:
        d = asdict(self)
        d.pop("stats")
        d.update(points=self.points, goal_diff=self.goal_diff,
                 elo=round(self.elo, 1),
                 kicks_per_match=round(self.kicks / self.played, 2) if self.played else 0.0,
                 behaviour=behaviour_rates(self.stats, self.played, self.goals_for,
                                           self.goals_against, self.kicks))
        return d


@dataclass
class PairResult:
    """Aggregate of one pairing (``a`` vs ``b``) over all its matches."""
    a: str
    b: str
    goals_a: int = 0
    goals_b: int = 0
    wins_a: int = 0
    wins_b: int = 0
    draws: int = 0
    matches: int = 0

    def to_dict(self) -> dict:
        return asdict(self)


def play_match(policy_a: Policy, policy_b: Policy, *, seed: int = 0,
               first_kickoff: str = "a", max_steps: int = 200_000
               ) -> tuple[dict, int, int, dict]:
    """Play one full headless match.

    Returns ``(score{'a','b'}, kicks_a, kicks_b, stats{'a','b'})`` where each ``stats`` side is
    a :data:`STAT_KEYS` counter dict. ``max_steps`` is a safety cap — the referee ends a match
    well before it (2×7 min of sim); a smaller value gives a shorter match decided at the cap.
    """
    from bucky.match import MatchEngine

    eng = MatchEngine(policy_a, policy_b, seed=seed, domain_rand=False,
                      match_mode=True, first_kickoff=first_kickoff)
    ta, tb = _SideTracker("a"), _SideTracker("b")
    kicks_a = kicks_b = 0
    frame = None
    for step in range(max_steps):
        frame = eng.tick()
        ka, kb = bool(frame["kicked_a"]), bool(frame["kicked_b"])
        kicks_a += int(ka)
        kicks_b += int(kb)
        ev = frame["events"]
        pa, pb, ball = frame["robot_pos"], frame["robot2_pos"], frame["ball_pos"]
        ta.update(step, pa, pb, ball, ka, ev, "goal_a" in ev)
        tb.update(step, pb, pa, ball, kb, ev, "goal_b" in ev)
        if frame["match_over"]:
            break
    score = frame["score"] if frame else {"a": 0, "b": 0}
    score = {"a": int(score["a"]), "b": int(score["b"])}
    ta.s["clean_sheets"] = float(score["b"] == 0)
    tb.s["clean_sheets"] = float(score["a"] == 0)
    return score, kicks_a, kicks_b, {"a": ta.s, "b": tb.s}


def _elo_update(ra: float, rb: float, score_a: float, k: float = 32.0) -> tuple[float, float]:
    expected_a = 1.0 / (1.0 + 10.0 ** ((rb - ra) / 400.0))
    ra_new = ra + k * (score_a - expected_a)
    rb_new = rb + k * ((1.0 - score_a) - (1.0 - expected_a))
    return ra_new, rb_new


def _record(sa: Standing, sb: Standing, gf: int, ga: int, kicks_a: int, kicks_b: int,
            stats_a: dict | None = None, stats_b: dict | None = None) -> None:
    """Fold one match (``gf`` = sa's goals, ``ga`` = sb's goals) into both standings."""
    sa.played += 1
    sb.played += 1
    sa.goals_for += gf
    sa.goals_against += ga
    sb.goals_for += ga
    sb.goals_against += gf
    sa.kicks += kicks_a
    sb.kicks += kicks_b
    for st, extra in ((sa, stats_a), (sb, stats_b)):
        for k, v in (extra or {}).items():
            st.stats[k] = st.stats.get(k, 0.0) + v
    if gf > ga:
        sa.wins += 1
        sb.losses += 1
        result_a = 1.0
    elif gf < ga:
        sa.losses += 1
        sb.wins += 1
        result_a = 0.0
    else:
        sa.draws += 1
        sb.draws += 1
        result_a = 0.5
    sa.elo, sb.elo = _elo_update(sa.elo, sb.elo, result_a)


def _sorted_table(standings: dict[str, Standing]) -> list[Standing]:
    return sorted(standings.values(),
                  key=lambda s: (s.points, s.goal_diff, s.goals_for, s.elo), reverse=True)


@dataclass
class Tournament:
    table: list[Standing]
    pairings: list[PairResult]
    complete: bool = True

    def to_dict(self) -> dict:
        from bucky.eval.scouting import scout

        d = {
            "standings": [s.to_dict() for s in self.table],
            "pairings": [p.to_dict() for p in self.pairings],
            "complete": self.complete,
        }
        d["scouting"] = scout(d)
        return d


# ── match scheduling ─────────────────────────────────────────────────────────────────────────
@dataclass(frozen=True)
class _Task:
    match_no: int
    i: int              # entrant index of the pairing's first entrant (label ``la``)
    j: int
    cand_home: bool     # True → entrant i plays side A
    seed: int
    kickoff: str


def _schedule(n: int, matches_per_pairing: int, seed: int) -> list[_Task]:
    tasks, match_no = [], 0
    for i in range(n):
        for j in range(i + 1, n):
            for m in range(matches_per_pairing):
                cand_home = (m % 2 == 0)                 # alternate which entrant is side A
                tasks.append(_Task(match_no, i, j, cand_home, seed + match_no,
                                   "a" if cand_home else "b"))
                match_no += 1
    return tasks


def _play_task(task: _Task, pi: Policy, pj: Policy, max_steps: int) -> tuple:
    """Run one task; return (gf, ga, kicks_i, kicks_j, stats_i, stats_j) from entrant i's view.

    Stateful controllers (FSM / APF / the FSM+RL hybrid) are reset first, so a match's outcome
    depends only on its seed — not on which matches the same policy object played before. That
    is what makes ``workers > 1`` reproduce the serial table exactly."""
    for p in (pi, pj):
        reset = getattr(p, "reset", None)
        if callable(reset) and not hasattr(p, "policy"):   # skip SB3 models (no-arg reset ≠ ours)
            reset()
    if task.cand_home:
        res = play_match(pi, pj, seed=task.seed, first_kickoff=task.kickoff, max_steps=max_steps)
    else:
        res = play_match(pj, pi, seed=task.seed, first_kickoff=task.kickoff, max_steps=max_steps)
    score, ka, kb = res[0], res[1], res[2]
    stats = res[3] if len(res) > 3 else {"a": None, "b": None}   # 3-tuple fakes in tests
    if task.cand_home:
        return score["a"], score["b"], ka, kb, stats["a"], stats["b"]
    return score["b"], score["a"], kb, ka, stats["b"], stats["a"]


def _is_ref(p: Policy) -> bool:
    from bucky.policies import PolicyRef
    return isinstance(p, (str, PolicyRef))


def _load(p: Policy) -> Policy:
    if _is_ref(p):
        from bucky.policies import load_policy
        return load_policy(p)
    return p


# Per-worker-process state: the entrant refs and their lazily loaded policies.
_W_REFS: list = []
_W_CACHE: dict[int, Policy] = {}


def _worker_init(refs: list) -> None:
    global _W_REFS
    _W_REFS = list(refs)
    _W_CACHE.clear()
    try:                                     # one BLAS/torch thread per worker process
        import torch
        torch.set_num_threads(1)
    except Exception:  # noqa: BLE001 — torch-free entrants (scripted/npz) are fine
        pass


def _worker_play(task: _Task, max_steps: int) -> tuple:
    for k in (task.i, task.j):
        if k not in _W_CACHE:
            _W_CACHE[k] = _load(_W_REFS[k])
    return _play_task(task, _W_CACHE[task.i], _W_CACHE[task.j], max_steps)


def run_round_robin(
    entrants: Sequence[Entrant],
    *,
    matches_per_pairing: int = 5,
    seed: int = 0,
    max_steps: int = 200_000,
    workers: int = 1,
    on_update: Callable[[Tournament, dict], None] | None = None,
    should_stop: Callable[[], bool] | None = None,
) -> Tournament:
    """Play a full round-robin and return the final :class:`Tournament`.

    ``max_steps`` caps each match's length; the default lets the referee run a full 2×7-min
    match, while a smaller value yields faster (noisier) matches decided on the score at the cap
    — the frontend's "quick tournament" knob.
    ``workers`` > 1 runs matches in that many processes; every entrant must then be given as a
    :class:`~bucky.policies.PolicyRef` or artifact path (policies are loaded inside workers).
    ``on_update`` (optional) is called after every match with the live tournament state and a
    small progress dict — used by the backend service to stream standings to the bracket page.
    ``should_stop`` (optional) is polled before each match; when it returns True the round-robin
    ends early and the returned tournament is marked ``complete=False``.
    """
    labels = [label for label, _ in entrants]
    if len(set(labels)) != len(labels):
        raise ValueError(f"entrant labels must be unique: {labels}")
    policies = [p for _, p in entrants]
    workers = max(1, int(workers))
    if workers > 1 and not all(_is_ref(p) for p in policies):
        raise ValueError("workers > 1 needs entrants given as PolicyRef / artifact paths")

    standings = {label: Standing(label) for label in labels}
    pairings: list[PairResult] = []
    tasks = _schedule(len(entrants), matches_per_pairing, seed)
    total = len(tasks)
    current: PairResult | None = None

    def fold(task: _Task, result: tuple) -> None:
        nonlocal current
        la, lb = labels[task.i], labels[task.j]
        gf, ga, kf, kg, st_f, st_g = result
        if current is None or (current.a, current.b) != (la, lb):
            current = PairResult(a=la, b=lb)
            pairings.append(current)
        _record(standings[la], standings[lb], gf, ga, kf, kg, st_f, st_g)
        current.matches += 1
        current.goals_a += gf
        current.goals_b += ga
        if gf > ga:
            current.wins_a += 1
        elif gf < ga:
            current.wins_b += 1
        else:
            current.draws += 1
        if on_update is not None:
            live = Tournament(_sorted_table(standings), list(pairings), complete=False)
            on_update(live, {"match": task.match_no + 1, "total": total,
                             "pairing": f"{la} vs {lb}"})

    def stopped() -> bool:
        return should_stop is not None and should_stop()

    if workers == 1:
        loaded: dict[int, Policy] = {}
        for task in tasks:
            if task.cand_home and task.match_no == _first_of_pair(tasks, task) and stopped():
                return Tournament(_sorted_table(standings), pairings, complete=False)
            for k in (task.i, task.j):
                if k not in loaded:
                    loaded[k] = _load(policies[k])
            fold(task, _play_task(task, loaded[task.i], loaded[task.j], max_steps))
        return Tournament(_sorted_table(standings), pairings, complete=True)

    import multiprocessing as mp
    from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait

    ctx = mp.get_context("spawn")       # never fork a process that may hold torch threads
    done: dict[int, tuple] = {}
    next_fold = 0
    with ProcessPoolExecutor(max_workers=workers, mp_context=ctx, initializer=_worker_init,
                             initargs=(policies,)) as pool:
        pending = {pool.submit(_worker_play, t, max_steps): t for t in tasks}
        while pending:
            if stopped():
                pool.shutdown(wait=False, cancel_futures=True)
                return Tournament(_sorted_table(standings), pairings, complete=False)
            finished, _ = wait(list(pending), timeout=1.0, return_when=FIRST_COMPLETED)
            for fut in finished:
                task = pending.pop(fut)
                done[task.match_no] = fut.result()
            while next_fold in done:          # fold strictly in schedule order
                fold(tasks[next_fold], done.pop(next_fold))
                next_fold += 1
    return Tournament(_sorted_table(standings), pairings, complete=True)


def _first_of_pair(tasks: list[_Task], task: _Task) -> int:
    """match_no of the first match of ``task``'s pairing (stop checks happen per pairing)."""
    k = task.match_no
    while k > 0 and (tasks[k - 1].i, tasks[k - 1].j) == (task.i, task.j):
        k -= 1
    return k


def format_table(t: Tournament) -> str:
    """Pretty-print the league table (with a behaviour summary) for the CLI."""
    hdr = (f"{'#':>2}  {'model':<24} {'P':>3} {'W':>3} {'D':>3} {'L':>3} "
           f"{'GF':>4} {'GA':>4} {'GD':>4} {'Pts':>4} {'Elo':>6} {'K/m':>6} "
           f"{'Poss':>5} {'Att':>5} {'OnT/m':>6} {'KG%':>5} {'OOB/m':>6} {'Spd':>5}")
    lines = [hdr, "-" * len(hdr)]
    for rank, s in enumerate(t.table, 1):
        d = s.to_dict()
        b = d["behaviour"]
        lines.append(
            f"{rank:>2}  {s.label[:24]:<24} {s.played:>3} {s.wins:>3} {s.draws:>3} {s.losses:>3} "
            f"{s.goals_for:>4} {s.goals_against:>4} {s.goal_diff:>4} {d['points']:>4} "
            f"{d['elo']:>6} {d['kicks_per_match']:>6} "
            f"{b['possession_pct']:>5.0%} {b['attack_pct']:>5.0%} "
            f"{b['on_target_per_match']:>6} {b['kicked_goal_pct']:>5.0%} "
            f"{b['oob_per_match']:>6} {b['mean_speed']:>5.2f}")
    return "\n".join(lines)
