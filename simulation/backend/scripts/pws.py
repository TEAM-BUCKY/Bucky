#!/usr/bin/env python
"""Metingen voor de PWS.

Simulatie (schrijft tabellen, grafieken en CSV in pws_resultaten/):
    uv run --extra pws python scripts/pws.py run all --quick     # snelle proef
    uv run --extra pws python scripts/pws.py run all
    uv run --extra pws python scripts/pws.py run h6 h8 --gemeten pws_resultaten/gemeten.json

Echte robot (zie pws_resultaten/MEETPROTOCOL.md):
    uv run --extra pws python scripts/pws.py meet sonar --port /dev/ttyACM0 --afstand 50
    uv run --extra pws python scripts/pws.py meet ir --log ir_30cm.txt --afstand 30 --hoek 0
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from bucky.pws import meten  # noqa: E402
from bucky.pws.chapters import CHAPTERS, Options  # noqa: E402

OUT = ROOT / "pws_resultaten"


def run(args: argparse.Namespace) -> None:
    import matplotlib  # noqa: F401  (fail now, not after an hour of measuring)

    names = list(CHAPTERS) if "all" in args.hoofdstuk else args.hoofdstuk
    measured = json.loads(Path(args.gemeten).read_text())["constanten"] if args.gemeten else {}
    out = Path(args.out) if args.out else (OUT / "proef" if args.quick else OUT)
    for name in names:
        start = time.time()
        options = Options(out=out, quick=args.quick, seed=args.seed, workers=args.workers,
                          measured=measured, log=lambda m: print(f"  {m}", flush=True))
        print(f"== {name}", flush=True)
        path = CHAPTERS[name](options).write()
        print(f"   {path}  ({time.time() - start:.0f} s)", flush=True)


def meet(args: argparse.Namespace) -> None:
    if args.log:
        lines = Path(args.log).read_text(errors="replace").splitlines()
    else:
        print(f"Wacht op {meten.PROGRAMS[args.type]} op {args.port} ... (stoppen: Ctrl+C)")
        lines = meten.serial_lines(args.port)
    try:
        result = meten.analyse(args.type, meten.read_series(lines, args.type, live=not args.log),
                               afstand=args.afstand, hoek=args.hoek, zijde=args.zijde, rs=args.rs)
    except ValueError as e:
        raise SystemExit(f"Meting mislukt: {e}") from None
    out = Path(args.out) if args.out else OUT
    data = meten.store(out / "gemeten.json", result)
    path = meten.write_report(out / "robot", data)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print(f"\nOpgeslagen in {out / 'gemeten.json'}\nTabellen: {path}")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="metingen in de simulatie")
    r.add_argument("hoofdstuk", nargs="+", choices=[*CHAPTERS, "all"])
    r.add_argument("--quick", action="store_true", help="snelle proef, niet als resultaat")
    r.add_argument("--seed", type=int, default=0)
    r.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    r.add_argument("--gemeten", help="gemeten.json: gebruik de ruis van de echte robot")
    r.add_argument("--out", help="andere map dan pws_resultaten/")
    r.set_defaults(func=run)
    m = sub.add_parser("meet", help="metingen op de echte robot")
    m.add_argument("type", choices=list(meten.PROGRAMS))
    source = m.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="seriële poort, bijvoorbeeld /dev/ttyACM0")
    source.add_argument("--log", help="bestand met de uitvoer van de robot")
    m.add_argument("--afstand", type=float, help="echte afstand in cm (sonar-wand of bal-midden robot)")
    m.add_argument("--hoek", type=float, default=0.0, help="richting van de bal, met de klok mee")
    m.add_argument("--zijde", choices=meten.SIDES, default="voor", help="welke sonar")
    m.add_argument("--rs", type=float, default=11.0, help="afstand midden robot tot sonar (cm)")
    m.add_argument("--out", help="andere map dan pws_resultaten/")
    m.set_defaults(func=meet)
    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
