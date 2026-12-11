"""Generate presentation plots from src/av/results/*.csv."""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def _law_label(r: dict[str, str]) -> str:
    kind = r["kind"]
    if kind == "mpc" and float(r.get("comp_delay") or 0.0) > 0.0:
        return "mpc + comp_delay"
    return kind


def plot_delay_sweep(results_dir: Path, out_dir: Path) -> Path:
    rows = _read_csv(results_dir / "delay_sweep.csv")
    laws = sorted({_law_label(r) for r in rows})
    speeds = sorted({float(r["v_set"]) for r in rows})
    delays = sorted({float(r["delay"]) for r in rows})

    fig, axes = plt.subplots(1, len(speeds), figsize=(4.2 * len(speeds), 3.6), sharey=True)
    if len(speeds) == 1:
        axes = [axes]

    for ax, v in zip(axes, speeds):
        for law in laws:
            xs, ys = [], []
            for d in delays:
                match = [r for r in rows if _law_label(r) == law and float(r["v_set"]) == v and float(r["delay"]) == d]
                if match:
                    xs.append(d)
                    ys.append(float(match[0]["cte_rms"]))
            ax.plot(xs, ys, marker="o", label=law)
        ax.set_title(f"v_set = {v:g} m/s")
        ax.set_xlabel("Actuator delay τ (s)")
        ax.grid(True, alpha=0.3)
    axes[0].set_ylabel("CTE RMS (m)")
    axes[-1].legend(fontsize=8)
    fig.suptitle("Experiment A: CTE RMS vs. Actuator Delay")
    fig.tight_layout()

    out = out_dir / "delay_sweep_cte.png"
    fig.savefig(out, dpi=140)
    plt.close(fig)
    return out


def plot_eval_summary(results_dir: Path, out_dir: Path) -> Path:
    rows = _read_csv(results_dir / "eval.csv")
    variants = sorted({r.get("safety", "False") for r in rows})
    delays = sorted({float(r["delay"]) for r in rows})

    fig, ax = plt.subplots(figsize=(5.6, 3.8))
    for var in variants:
        ys = []
        for d in delays:
            vals = [float(r["cte_rms"]) for r in rows if r.get("safety", "False") == var and float(r["delay"]) == d]
            ys.append(float(np.median(vals)) if vals else np.nan)
        label = "Controller + safety" if var.lower() in ("true", "1") else "Controller"
        ax.plot(delays, ys, marker="s", label=label)
    ax.set_xlabel("Actuator delay τ (s)")
    ax.set_ylabel("Median CTE RMS (m)")
    ax.set_title("Experiment B: Controller Eval Median CTE RMS vs. Delay")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()

    out = out_dir / "eval_cte_vs_delay.png"
    fig.savefig(out, dpi=140)
    plt.close(fig)
    return out


def main() -> None:
    av_dir = Path(__file__).resolve().parent.parent
    results_dir = av_dir / "results"
    out_dir = Path(__file__).resolve().parent
    out_dir.mkdir(parents=True, exist_ok=True)
    for p in (plot_delay_sweep(results_dir, out_dir), plot_eval_summary(results_dir, out_dir)):
        print(f"Saved {p.name} ({p.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    main()
