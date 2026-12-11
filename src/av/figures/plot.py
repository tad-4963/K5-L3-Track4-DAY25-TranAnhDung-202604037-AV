"""Generate presentation figures from AV lab CSV results."""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def load_csv(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def _as_bool(v) -> bool:
    return str(v).strip().lower() in ("1", "true")


def main():
    av_dir = Path(__file__).resolve().parent.parent
    fig_dir = Path(__file__).resolve().parent
    delay_rows = load_csv(av_dir / "results" / "delay_sweep.csv")
    eval_rows = load_csv(av_dir / "results" / "eval.csv")

    # Figure 1: CTE rms vs Actuator Delay by Steering Law and Speed (Exp A)
    speeds = [15.0, 23.0, 30.0]
    series_spec = [
        ("pure_pursuit", False, "Pure Pursuit", "#2e548a", "o", "-"),
        ("stanley", False, "Stanley", "#c83538", "s", "-"),
        ("mpc", False, "MPC (không bù trễ)", "#d97706", "^", "--"),
        ("mpc", True, "MPC (+bù trễ)", "#2f8f5b", "D", "-"),
    ]

    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.2), sharey=True)
    for ax, v in zip(axes, speeds):
        for kind, comp, label, color, marker, ls in series_spec:
            sub = []
            for r in delay_rows:
                r_comp = float(r.get("comp_delay") or 0.0) > 0.0
                if r["kind"] == kind and r_comp == comp and abs(float(r["v_set"]) - v) < 1e-6:
                    sub.append((float(r["delay"]), float(r["cte_rms"]), _as_bool(r["completed"])))
            sub.sort(key=lambda x: x[0])
            if not sub:
                continue
            ds = [x[0] for x in sub]
            ctes = [x[1] for x in sub]
            oks = [x[2] for x in sub]
            ax.plot(ds, ctes, label=label, color=color, linestyle=ls, linewidth=1.8, alpha=0.9)
            for d_val, cte_val, ok in zip(ds, ctes, oks):
                if ok:
                    ax.scatter([d_val], [cte_val], color=color, marker=marker, s=46, zorder=5)
                else:
                    ax.scatter([d_val], [cte_val], facecolors="white", edgecolors=color,
                               marker="X", s=70, linewidths=1.6, zorder=6)
        ax.set_title(f"v_set = {v:.0f} m/s", fontsize=11, fontweight="bold")
        ax.set_xlabel("Trễ actuator τ (s)")
        ax.set_xticks([0.0, 0.1, 0.2, 0.3])
        ax.grid(True, linestyle=":", alpha=0.6)
    axes[0].set_ylabel("CTE rms (m)")
    handles, labels = axes[0].get_legend_handles_labels()
    # Add marker meaning for failed runs
    fail_proxy = plt.Line2D([0], [0], marker="X", color="gray", markerfacecolor="white",
                            markersize=7, linestyle="None", label="Không hoàn thành (off_road)")
    fig.legend(handles + [fail_proxy], labels + ["Không hoàn thành (off_road)"],
               loc="lower center", ncol=5, frameon=False, bbox_to_anchor=(0.5, -0.02))
    fig.suptitle("TN A: Sai số bám đường (CTE rms) theo trễ actuator và luật lái (đường trống)",
                 fontsize=12, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0.08, 1, 0.93])
    out1 = fig_dir / "delay_sweep_cte.png"
    fig.savefig(out1, dpi=150, bbox_inches="tight")
    plt.close(fig)

    # Figure 2: Controller with vs without Safety Filter across delays (Exp B)
    delays = [0.0, 0.1, 0.2, 0.3]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 4.0))
    for saf, label, color, marker in [
        (False, "Controller (không filter)", "#c83538", "s"),
        (True, "Controller (+safety filter)", "#2f8f5b", "o"),
    ]:
        cte_meds, jerk_meds, comp_rates = [], [], []
        for d in delays:
            sub = [r for r in eval_rows
                   if _as_bool(r["safety"]) == saf and abs(float(r["delay"]) - d) < 1e-6]
            cte_meds.append(float(np.median([float(r["cte_rms"]) for r in sub])))
            jerk_meds.append(float(np.median([float(r["jerk_max_settled"]) for r in sub])))
            comp_rates.append(sum(_as_bool(r["completed"]) for r in sub))
        ax1.plot(delays, cte_meds, label=label, color=color, marker=marker, linewidth=2.0)
        for d, y, c in zip(delays, cte_meds, comp_rates):
            ax1.annotate(f"{c}/4", (d, y), textcoords="offset points", xytext=(0, 7),
                         ha="center", fontsize=8.5, color=color, fontweight="bold")
        ax2.plot(delays, jerk_meds, label=label, color=color, marker=marker, linewidth=2.0)

    ax1.axhline(0.30, color="#667085", linestyle="--", linewidth=1.1, label="Ngưỡng CTE (0.30 m)")
    ax1.set_title("Trung vị CTE rms và tỉ lệ hoàn thành (4 seed eval)")
    ax1.set_xlabel("Trễ actuator τ (s)")
    ax1.set_ylabel("CTE rms trung vị (m)")
    ax1.set_xticks(delays)
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(frameon=False, fontsize=8.5)

    ax2.axhline(8.0, color="#667085", linestyle="--", linewidth=1.1, label="Ngưỡng jerk (8 m/s³)")
    ax2.set_title("Trung vị jerk_max_settled (4 seed eval)")
    ax2.set_xlabel("Trễ actuator τ (s)")
    ax2.set_ylabel("jerk_max_settled trung vị (m/s³)")
    ax2.set_xticks(delays)
    ax2.set_yscale("log")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(frameon=False, fontsize=8.5)

    fig.suptitle("TN B: Ảnh hưởng của Safety Filter theo mức trễ actuator (k_lat=2.5, k_soft=1.0)",
                 fontsize=11.5, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out2 = fig_dir / "eval_safety_comparison.png"
    fig.savefig(out2, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out1} ({out1.stat().st_size // 1024} KB) and {out2} ({out2.stat().st_size // 1024} KB)")


if __name__ == "__main__":
    main()
