"""
Plot and summarise the open-loop speed tests in data/.

    python scripts/analyse_open_loop.py

Each CSV holds the encoder speed (rpm) logged once per second while a fixed
PWM duty was applied to the motor. The script prints the 10-90% rise time
and steady-state speed for each test and saves two plots to images/.
"""

import os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "..", "data")
IMAGES = os.path.join(HERE, "..", "images")

TESTS = [(60, "open_loop_pwm_60.csv"), (100, "open_loop_pwm_100.csv"),
         (150, "open_loop_pwm_150.csv"), (255, "open_loop_pwm_255.csv")]
COLOURS = ["#257de0", "#f47230", "#00b894", "#8e5bd8"]

plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": "#e6e6e6", "legend.frameon": False})


def metrics(t, rpm):
    """10-90% rise time and steady-state speed (mean of the last 5 samples)."""
    final = rpm[-5:].mean()
    t10 = t[np.argmax(rpm >= 0.1 * final)]
    t90 = t[np.argmax(rpm >= 0.9 * final)]
    return {"rise_time_10_90_s": float(t90 - t10), "steady_speed_rpm": float(final)}


def main():
    rows = []
    fig, ax = plt.subplots(figsize=(9, 4.5))
    for (pwm, fname), c in zip(TESTS, COLOURS):
        d = pd.read_csv(os.path.join(DATA, fname))
        m = metrics(d["time_s"].values, d["speed_rpm"].values)
        rows.append({"pwm_duty": pwm, "duty_percent": round(100 * pwm / 255, 1), **m})
        ax.plot(d["time_s"], d["speed_rpm"], color=c, linewidth=2)
        ax.text(d["time_s"].iloc[-1] + 1, m["steady_speed_rpm"], f"PWM {pwm}  ({m['steady_speed_rpm']:.0f} rpm)",
                va="center", fontsize=9, color="#191919")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Motor speed (rpm)")
    ax.set_title("Open-loop speed response at four PWM duty values (measured)", loc="left", fontweight="bold")
    ax.set_xlim(0, 140)
    fig.tight_layout()
    fig.savefig(os.path.join(IMAGES, "08_open_loop_pwm_tests.png"), dpi=150)

    summary = pd.DataFrame(rows)
    print(summary.round(1).to_string(index=False))
    summary.round(2).to_csv(os.path.join(DATA, "open_loop_summary.csv"), index=False)

    # Steady speed against PWM duty, with a straight-line fit
    fig, ax = plt.subplots(figsize=(6.5, 4.2))
    x, y = summary["pwm_duty"].values, summary["steady_speed_rpm"].values
    k, b = np.polyfit(x, y, 1)
    r2 = 1 - np.sum((y - (k * x + b)) ** 2) / np.sum((y - y.mean()) ** 2)
    xs = np.linspace(0, 255, 50)
    ax.plot(xs, k * xs + b, color="#b8b8b8", linewidth=1.5, linestyle="--",
            label=f"Linear fit: {k:.1f} rpm per PWM step (R² = {r2:.3f})")
    ax.plot(x, y, "o", color="#257de0", markersize=8, label="Measured steady speed")
    ax.set_xlabel("PWM duty (0-255)")
    ax.set_ylabel("Steady-state speed (rpm)")
    ax.set_title("Speed vs PWM duty (measured)", loc="left", fontweight="bold")
    ax.set_xlim(0, 270)
    ax.set_ylim(0, 8500)
    ax.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(os.path.join(IMAGES, "09_speed_vs_pwm.png"), dpi=150)
    print(f"\nLinear fit: speed = {k:.2f} x PWM + {b:.0f} rpm, R^2 = {r2:.4f}")

    # Step test used for tuning
    d = pd.read_csv(os.path.join(DATA, "open_loop_step_test.csv"))
    m = metrics(d["time_s"].values, d["speed_rpm"].values)
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(d["time_s"], d["speed_rpm"], color="#257de0", linewidth=2, marker="o", markersize=3.5)
    ax.axhline(m["steady_speed_rpm"], color="#666666", linestyle=":", linewidth=1)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Motor speed (rpm)")
    ax.set_title("Open-loop step test (measured)", loc="left", fontweight="bold")
    fig.tight_layout()
    fig.savefig(os.path.join(IMAGES, "10_open_loop_step_test.png"), dpi=150)
    print(f"Step test: {m}")


if __name__ == "__main__":
    main()
