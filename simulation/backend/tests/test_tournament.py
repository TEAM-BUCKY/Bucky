"""Round-robin standings math: points, goal difference, tiebreaks, Elo, and streaming.

The full match (MatchEngine) is slow (~30 s headless), so these tests monkeypatch
``play_match`` with scripted scores and assert the league table the trainer/frontend rely on.
"""
import numpy as np

from bucky.eval import tournament as T


def _fake_scores(script):
    """Return a play_match stand-in driven by a {(side_a_label, side_b_label): (ga, gb)} script.

    run_round_robin passes the actual policy objects; we key the script by object identity via a
    label attached to each fake policy.
    """
    def _play(policy_a, policy_b, *, seed=0, first_kickoff="a", max_steps=0):
        ga, gb = script[(policy_a.label, policy_b.label)]
        return {"a": ga, "b": gb}, ga, gb   # kicks == goals, arbitrary but deterministic
    return _play


class _Fake:
    def __init__(self, label):
        self.label = label

    def predict(self, obs, deterministic=True):
        return np.zeros(4, np.float32), None


def test_league_table_orders_by_points_then_gd(monkeypatch):
    A, B, C = _Fake("A"), _Fake("B"), _Fake("C")
    # A beats everyone 2-0; B beats C 1-0; sides alternate so script both orientations.
    script = {
        ("A", "B"): (2, 0), ("B", "A"): (0, 2),
        ("A", "C"): (2, 0), ("C", "A"): (0, 2),
        ("B", "C"): (1, 0), ("C", "B"): (0, 1),
    }
    monkeypatch.setattr(T, "play_match", _fake_scores(script))
    res = T.run_round_robin([("A", A), ("B", B), ("C", C)], matches_per_pairing=2, seed=0)

    labels = [s.label for s in res.table]
    assert labels == ["A", "B", "C"]           # A: 4 wins, B: 2 wins, C: 0 wins
    top = res.table[0]
    assert top.wins == 4 and top.losses == 0 and top.points == 12
    assert top.goals_for == 8 and top.goals_against == 0 and top.goal_diff == 8
    assert res.table[0].elo > res.table[1].elo > res.table[2].elo
    assert res.complete and len(res.pairings) == 3


def test_all_draws_equal_points_and_elo(monkeypatch):
    A, B = _Fake("A"), _Fake("B")
    script = {("A", "B"): (1, 1), ("B", "A"): (1, 1)}
    monkeypatch.setattr(T, "play_match", _fake_scores(script))
    res = T.run_round_robin([("A", A), ("B", B)], matches_per_pairing=2, seed=0)
    for s in res.table:
        assert s.wins == 0 and s.draws == 2 and s.points == 2
    assert abs(res.table[0].elo - res.table[1].elo) < 1e-9   # equal records → Elo unchanged


def test_on_update_streams_each_match(monkeypatch):
    A, B = _Fake("A"), _Fake("B")
    script = {("A", "B"): (3, 0), ("B", "A"): (0, 3)}
    monkeypatch.setattr(T, "play_match", _fake_scores(script))
    seen = []
    T.run_round_robin([("A", A), ("B", B)], matches_per_pairing=4, seed=0,
                      on_update=lambda live, p: seen.append(p["match"]))
    assert seen == [1, 2, 3, 4]                # one callback per match, in order


def test_duplicate_labels_rejected():
    A, B = _Fake("A"), _Fake("A")
    try:
        T.run_round_robin([("A", A), ("A", B)])
    except ValueError as e:
        assert "unique" in str(e)
    else:
        raise AssertionError("expected ValueError on duplicate labels")


# ── behaviour profile + scouting ─────────────────────────────────────────────────────────────
def test_behaviour_stats_aggregate_into_standings(monkeypatch):
    A, B = _Fake("A"), _Fake("B")

    def _play(policy_a, policy_b, *, seed=0, first_kickoff="a", max_steps=0):
        sa, sb = T._empty_stats(), T._empty_stats()
        for s in (sa, sb):
            s["steps"] = s["active_steps"] = 100
        # whoever is "A" in this pairing owns the ball 60% of the time
        (sa if policy_a.label == "A" else sb)["possession_steps"] = 60
        (sa if policy_a.label == "A" else sb)["kicks_on_target"] = 3
        ga, gb = (1, 0) if policy_a.label == "A" else (0, 1)
        ka, kb = (4, 0) if policy_a.label == "A" else (0, 4)   # A always kicks 4
        return {"a": ga, "b": gb}, ka, kb, {"a": sa, "b": sb}

    monkeypatch.setattr(T, "play_match", _play)
    res = T.run_round_robin([("A", A), ("B", B)], matches_per_pairing=2, seed=0)
    d = res.to_dict()
    a = next(s for s in d["standings"] if s["label"] == "A")
    assert a["behaviour"]["possession_pct"] == 0.6
    assert a["behaviour"]["on_target_per_match"] == 3.0
    assert a["behaviour"]["on_target_pct"] == 0.75          # 6 on target / 8 kicks
    assert d["scouting"]["A"]["beats"] and d["scouting"]["B"]["loses_to"]


def test_scouting_ranks_top_and_bottom_thirds():
    from bucky.eval.scouting import scout

    def row(label, poss, kpm):
        return {"label": label, "played": 2, "goals_for": 1, "kicks_per_match": kpm,
                "behaviour": {"possession_pct": poss}}

    rep = scout({"standings": [row("hi", 0.5, 10), row("mid", 0.3, 5), row("lo", 0.1, 0.2)],
                 "pairings": []})
    assert any("possession" in x for x in rep["hi"]["strengths"])
    assert any("possession" in x for x in rep["lo"]["weaknesses"])
    assert any("never kicks" in x for x in rep["lo"]["flags"])


def test_shot_on_target_detection():
    tr = T._SideTracker("a")
    # A kick at x=0.5 heading straight at the +x goal at 1 m/s is on target …
    pos = (0.0, 0.0)
    ball = [0.5, 0.0]
    tr.update(0, pos, (-0.5, 0.0), tuple(ball), True, [], False)
    for k in range(1, T._SHOT_LOOKAHEAD + 1):
        ball[0] += 1.0 * T._DT
        tr.update(k, pos, (-0.5, 0.0), tuple(ball), False, [], False)
    assert tr.s["kicks_on_target"] == 1
    # … and one going sideways isn't.
    tr2 = T._SideTracker("a")
    ball = [0.5, 0.0]
    tr2.update(0, pos, (-0.5, 0.0), tuple(ball), True, [], False)
    for k in range(1, T._SHOT_LOOKAHEAD + 1):
        ball[1] += 1.0 * T._DT
        tr2.update(k, pos, (-0.5, 0.0), tuple(ball), False, [], False)
    assert tr2.s["kicks_on_target"] == 0


def test_real_match_returns_behaviour_stats():
    from bucky.policies import load_policy
    score, ka, kb, stats = T.play_match(load_policy("apf"), load_policy("fsm"), max_steps=300)
    assert set(stats) == {"a", "b"}
    assert stats["a"]["steps"] == 300 and set(T.STAT_KEYS) <= set(stats["a"])


def test_parallel_matches_serial():
    ents = [("apf", "apf"), ("fsm", "fsm"), ("classical", "classical")]
    kw = dict(matches_per_pairing=2, seed=3, max_steps=200)
    serial = T.run_round_robin(ents, **kw).to_dict()
    parallel = T.run_round_robin(ents, workers=3, **kw).to_dict()
    assert serial["standings"] == parallel["standings"]
    assert serial["pairings"] == parallel["pairings"]


def test_parallel_requires_refs():
    try:
        T.run_round_robin([("A", _Fake("A")), ("B", _Fake("B"))], workers=2)
    except ValueError as e:
        assert "PolicyRef" in str(e)
    else:
        raise AssertionError("expected ValueError")


def test_off_field_read_from_position():
    tr = T._SideTracker("a")
    tr.update(0, (0.0, -2.4), (0.5, 0.0), (0.0, 0.0), False, ["out_of_bounds_a"], False)
    tr.update(1, (-0.3, 0.0), (0.5, 0.0), (0.0, 0.0), False, ["goal_b"], False)  # kickoff restore
    assert tr.s["out_of_bounds"] == 1
    assert tr.s["steps"] == 2 and tr.s["active_steps"] == 1
