"""Dutch tables (Markdown), CSV files that open in a Dutch Excel, and graphs."""
from __future__ import annotations

import csv
import json
import math
import subprocess
from pathlib import Path

SURFACE, INK, MUTED, GRID = "#ffffff", "#191919", "#666666", "#e4e4e4"
SERIES = ("#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17")
MARKERS = ("o", "s", "^", "D", "v", "P")


def nl(value, decimals: int = 1) -> str:
    """A value as Dutch text: decimal comma, yes/no, and a dash when there is none."""
    if value is None or (isinstance(value, float) and not math.isfinite(value)):
        return "–"
    if isinstance(value, bool):
        return "ja" if value else "nee"
    if isinstance(value, str):
        return value
    if isinstance(value, int):
        decimals = 0
    return f"{float(value):.{decimals}f}".replace(".", ",").replace("-", "−")


def _commit() -> str | None:
    try:
        out = subprocess.run(["git", "describe", "--always", "--dirty"], capture_output=True,
                             text=True, timeout=10, cwd=Path(__file__).parent)
        return out.stdout.strip() or None
    except OSError:
        return None


class Report:
    """One chapter's folder: tabellen.md, *.png, *.csv and instellingen.json."""

    def __init__(self, folder: Path, chapter: int, title: str, settings: dict) -> None:
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.chapter = chapter
        self.settings = settings
        self.tables = self.figures = 0
        self.lines = [f"# §{chapter} {title}", ""]
        if settings.get("quick"):
            self.lines += ["> **Snelle proef** met weinig scenario's: niet geschikt als resultaat.",
                           ""]

    def text(self, text: str) -> None:
        self.lines += [text, ""]

    def table(self, name: str, caption: str, header: list[str], rows: list[list],
              decimals: int | list[int] = 1) -> None:
        self.tables += 1
        places = decimals if isinstance(decimals, list) else [decimals] * len(header)
        self.lines += [f"**Tabel {self.chapter}.{self.tables}** {caption}", "",
                       "| " + " | ".join(header) + " |",
                       "|" + "|".join(["---"] + ["---:"] * (len(header) - 1)) + "|"]
        self.lines += ["| " + " | ".join(nl(v, d) for v, d in zip(row, places)) + " |"
                       for row in rows]
        self.lines += [""]
        self.csv(name, header, rows)

    def csv(self, name: str, header: list[str], rows: list[list]) -> None:
        with open(self.folder / f"{name}.csv", "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f, delimiter=";")
            w.writerow(header)
            w.writerows([["" if v is None else f"{v:.6g}".replace(".", ",")
                          if isinstance(v, float) else v for v in row] for row in rows])

    def _save(self, fig, name: str, caption: str) -> None:
        import matplotlib.pyplot as plt

        self.figures += 1
        fig.savefig(self.folder / f"{name}.png", dpi=200, facecolor=SURFACE, bbox_inches="tight",
                    metadata={"Software": None})
        plt.close(fig)
        self.lines += [f"![{caption}]({name}.png)", "",
                       f"*Figuur {self.chapter}.{self.figures}: {caption}*", ""]

    def lines_chart(self, name: str, caption: str, series: dict[str, tuple[list, list]],
                    x_label: str, y_label: str, *, markers: bool = True,
                    log_x: bool = False, log_y: bool = False, y_max: float | None = None,
                    zero_line: bool = False, fit_y: bool = False, x_ticks: list | None = None) -> None:
        fig, ax = _axes(x_label, y_label)
        for i, (label, (x, y)) in enumerate(series.items()):
            y = [math.nan if v is None else v for v in y]
            ax.plot(x, y, color=SERIES[i], lw=2, label=label, marker=MARKERS[i] if markers else None,
                    ms=6, markeredgecolor=SURFACE, markeredgewidth=1, zorder=3)
        if log_x:
            ax.set_xscale("log")
            ax.xaxis.set_major_formatter(_plain)
        if log_y:
            _log_axis(ax, [v for _, y in series.values() for v in y if v])
        elif not zero_line and not fit_y:
            ax.set_ylim(0, y_max)
        if zero_line:
            ax.axhline(0, color=MUTED, lw=1, zorder=2)
        if x_ticks is not None:
            ax.set_xticks(x_ticks)
        if len(series) > 1:
            ax.legend(frameon=False, labelcolor=INK, loc="lower center",
                      bbox_to_anchor=(0.5, 1.0), ncols=min(3, len(series)))
        self._save(fig, name, caption)

    def bars(self, name: str, caption: str, labels: list[str], values: list[float | None],
             x_label: str, decimals: int = 1) -> None:
        fig, ax = _axes(x_label, "", height=0.9 + 0.42 * len(labels), grid="x")
        shown = [0.0 if v is None else v for v in values]
        ax.barh(range(len(labels)), shown, height=0.6, color=SERIES[0], zorder=3)
        span = max(shown) - min(0.0, min(shown)) or 1.0
        for i, v in enumerate(values):
            ax.text(shown[i] + 0.01 * span, i, nl(v, decimals), va="center", color=INK, fontsize=9)
        ax.set_yticks(range(len(labels)), labels, color=INK)
        ax.invert_yaxis()
        ax.set_xlim(min(0.0, min(shown)), max(shown) + 0.12 * span)
        self._save(fig, name, caption)

    def write(self) -> Path:
        path = self.folder / "tabellen.md"
        path.write_text("\n".join(self.lines), encoding="utf-8")
        (self.folder / "instellingen.json").write_text(
            json.dumps({**self.settings, "commit": _commit()}, indent=2, ensure_ascii=False,
                       default=str) + "\n", encoding="utf-8")
        return path


def _plain(value, _=None) -> str:
    return f"{value:g}".replace(".", ",").replace("-", "−")


def _log_axis(ax, values: list[float]) -> None:
    from matplotlib.ticker import FixedLocator, NullLocator

    ax.set_yscale("log")
    ticks = [m * 10.0**e for e in range(-3, 6) for m in (1, 2, 5)]
    ax.set_ylim(0.8 * min(values), 1.25 * max(values))
    ax.yaxis.set_major_locator(FixedLocator(ticks))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.yaxis.set_major_formatter(_plain)


def _axes(x_label: str, y_label: str, height: float = 3.8, grid: str = "y"):
    try:
        import matplotlib
    except ImportError:
        raise SystemExit("matplotlib ontbreekt: start met "
                         "'uv run --extra pws python scripts/pws.py ...'") from None
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(6.6, height), facecolor=SURFACE)
    ax.set_facecolor(SURFACE)
    ax.grid(axis=grid, color=GRID, lw=0.8, zorder=0)
    for side in ("top", "right", *(("left",) if grid == "y" else ("bottom",))):
        ax.spines[side].set_visible(False)
    for spine in ax.spines.values():
        spine.set_color(GRID)
    ax.tick_params(colors=MUTED, length=0)
    ax.xaxis.set_major_formatter(_plain)
    ax.yaxis.set_major_formatter(_plain)
    ax.set_xlabel(x_label, color=INK)
    ax.set_ylabel(y_label, color=INK)
    return fig, ax
