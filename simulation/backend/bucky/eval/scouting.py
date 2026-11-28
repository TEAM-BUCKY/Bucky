"""Scouting report: turn a league's behaviour profiles into strengths & weaknesses per entrant.

Input is :meth:`bucky.eval.tournament.Tournament.to_dict` output (standings carry a
``behaviour`` rate dict, see :func:`bucky.eval.tournament.behaviour_rates`). Each metric is
ranked across the field; an entrant's top-third metrics become *strengths*, its bottom-third
ones *weaknesses*. A few absolute red flags (never kicks, sprays shots, keeps leaving the field,
stands still) are added regardless of rank, because a whole field can share a flaw. Head-to-head
records come from the pairings.
"""
from __future__ import annotations

# (key, human name, higher_is_better, formatter)
_PCT = "{:.0%}".format


def _num(v):
    return f"{v:.2f}"


METRICS = (
    ("goals_per_match", "scoring", True, _num),
    ("conceded_per_match", "defence (goals conceded/match)", False, _num),
    ("clean_sheet_pct", "clean sheets", True, _PCT),
    ("possession_pct", "ball possession", True, _PCT),
    ("attack_pct", "territory (ball in attacking half)", True, _PCT),
    ("danger_pct", "pressure absorbed (ball in own third)", False, _PCT),
    ("kicks_per_match", "kicking volume", True, _num),
    ("on_target_per_match", "shots on target/match", True, _num),
    ("on_target_pct", "shot accuracy", True, _PCT),
    ("kicked_goal_pct", "goals from kicks (vs dribbled in)", True, _PCT),
    ("mean_ball_dist", "staying close to the ball (mean dist m)", False, _num),
    ("oob_per_match", "out-of-bounds/match", False, _num),
    ("defective_per_match", "defective removals/match", False, _num),
    ("off_field_pct", "time off the field (suspended)", False, _PCT),
    ("idle_pct", "time standing still", False, _PCT),
)


def _flags(row: dict) -> list[str]:
    """Absolute problems worth naming even when the whole field shares them."""
    b, out = row.get("behaviour", {}), []
    kpm = row.get("kicks_per_match", 0.0)
    if kpm < 1.0:
        out.append(f"almost never kicks ({kpm:.1f}/match) — dribbles or pushes only")
    elif b.get("on_target_pct", 0) < 0.1 and kpm >= 5:
        out.append(f"kick-spams: {kpm:.0f} kicks/match but only "
                   f"{b.get('on_target_pct', 0):.0%} on target")
    if b.get("oob_per_match", 0) >= 1.0:
        out.append(f"leaves the field {b['oob_per_match']:.1f}×/match (suspensions)")
    if b.get("defective_per_match", 0) >= 1.0:
        out.append(f"called defective {b['defective_per_match']:.1f}×/match (stalls / camps)")
    if b.get("idle_pct", 0) >= 0.3:
        out.append(f"stands still {b['idle_pct']:.0%} of the time")
    if b.get("possession_pct", 0) >= 0.15 and b.get("goals_per_match", 0) < 0.5:
        out.append("wins the ball but rarely converts it")
    if row.get("goals_for", 0) == 0 and row.get("played", 0) > 0:
        out.append("never scored")
    return out


def scout(tournament: dict) -> dict:
    """Return ``{label: {rank, strengths, weaknesses, flags, beats, loses_to, draws_with}}``."""
    rows = tournament.get("standings") or []
    n = len(rows)
    if n == 0:
        return {}

    def value(row, key):
        if key == "kicks_per_match":
            return float(row.get(key, 0.0))
        return float(row.get("behaviour", {}).get(key, 0.0))

    report = {r["label"]: {"rank": i + 1, "strengths": [], "weaknesses": [],
                           "flags": _flags(r), "beats": [], "loses_to": [], "draws_with": []}
              for i, r in enumerate(rows)}
    third = max(1, n // 3)
    if n >= 3:
        for key, name, higher, fmt in METRICS:
            vals = [value(r, key) for r in rows]
            if max(vals) - min(vals) < 1e-9:
                continue                               # no spread → nothing distinguishes
            order = sorted(range(n), key=lambda k: vals[k], reverse=higher)
            med = sorted(vals)[n // 2]
            # Only call it out when it's clearly different from the field's median.
            tol = max(0.02 if fmt is _PCT else 0.05, 0.15 * abs(med))
            for pos, k in enumerate(order):
                if abs(vals[k] - med) <= tol:
                    continue
                text = f"{name}: {fmt(vals[k])} (#{pos + 1}/{n})"
                if pos < third:
                    report[rows[k]["label"]]["strengths"].append(text)
                elif pos >= n - third:
                    report[rows[k]["label"]]["weaknesses"].append(text)

    for p in tournament.get("pairings") or []:
        a, b = p["a"], p["b"]
        if a not in report or b not in report:
            continue
        rec = f"{p['wins_a']}-{p['draws']}-{p['wins_b']}, {p['goals_a']}:{p['goals_b']}"
        if p["wins_a"] > p["wins_b"]:
            report[a]["beats"].append(f"{b} ({rec})")
            report[b]["loses_to"].append(f"{a} ({rec})")
        elif p["wins_b"] > p["wins_a"]:
            report[b]["beats"].append(f"{a} ({rec})")
            report[a]["loses_to"].append(f"{b} ({rec})")
        else:
            report[a]["draws_with"].append(b)
            report[b]["draws_with"].append(a)
    return report


def format_scouting(tournament: dict) -> str:
    rep = tournament.get("scouting") or scout(tournament)
    lines = []
    for label, r in sorted(rep.items(), key=lambda kv: kv[1]["rank"]):
        lines.append(f"\n#{r['rank']} {label}")
        for head, key in (("+", "strengths"), ("-", "weaknesses"), ("!", "flags")):
            for item in r[key]:
                lines.append(f"   {head} {item}")
        if r["beats"]:
            lines.append(f"   beats:    {', '.join(x.split(' (')[0] for x in r['beats'])}")
        if r["loses_to"]:
            lines.append(f"   loses to: {', '.join(x.split(' (')[0] for x in r['loses_to'])}")
    return "\n".join(lines)
