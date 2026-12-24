"""Test the spoon firmware in simulation, print the README's tables and redraw its charts.

Needs Python 3 with NumPy and Matplotlib, and the g++ compiler. From the project folder:

    python experiments/simulation/run.py

It compiles simulator.cpp together with the real sketch, runs every case with three different
random hands, and takes well under a minute.
"""
import os
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

HERE = Path(__file__).resolve().parent
RESULTS = HERE.parent / "results"
SEEDS = (1, 2, 3)

# Each setting is a command sent to the sketch 5 seconds after power-up.
SETTINGS = {"Cancelling off": "T 0", "Copying the hand": "L 0", "Look-ahead": "L 35"}

TREMORS = {
    "5 Hz, steady hand": {},
    "5 Hz, eating movement": {"eating": 15},
    "4 Hz": {"hz": 4, "eating": 10},
    "6 Hz": {"hz": 6, "eating": 10},
    "5 Hz, small (2°)": {"inside": 2, "outer": 1.5, "yaw": 1, "push": 0.8, "eating": 10},
    "5 Hz, strong (9°)": {"inside": 9, "outer": 7, "yaw": 3, "push": 3, "eating": 10},
    "Irregular": {"irregular": 0.8, "eating": 10},
}

# Every fault runs with a 5 Hz tremor and eating movement. The number is when scoring starts, in
# seconds: after the sketch has had time to recover.
FAULTS = {
    "No fault": ({}, 12),
    "One bad sensor reading every 0.5 s": ({"glitch": 0.5}, 12),
    "Sensor unplugged for 3 s": ({"unplug": 15}, 24),
    "Power dip that resets the sensor": ({"dip": 15}, 22),
    "Sensor mounted 10° crooked": ({"twist": 10}, 12),
    "Hand already shaking at power-up": ({"always": 1}, 12),
}

SERVOS = {"fast": "Fast servo (600°/s)", "typical": "Typical (500°/s)", "slow": "Slow servo (380°/s)"}
DELAYS = range(0, 75, 5)
NO_TREMOR = {"eating": 15, "inside": 0, "outer": 0, "yaw": 0, "push": 0}


def build(folder):
    program = Path(folder) / "simulator.exe"
    subprocess.run(["g++", "-std=c++17", "-O2", "-DESP8266", f"-I{HERE / 'arduino'}",
                    str(HERE / "simulator.cpp"), str(HERE / "sketch.cpp"), "-o", str(program)], check=True)
    return program


def simulate(program, **options):
    """Columns: time, handle tilt (inside, outer axis), spoon tilt (inside, outer axis)."""
    words = [str(program)] + [f"{name}={value}" for name, value in options.items()]
    output = subprocess.run(words, check=True, capture_output=True, text=True).stdout
    return np.array(output.split(), dtype=float).reshape(-1, 5)


def shake(tilt, rate=200):
    """RMS of the part of the movement between 2.5 and 12 Hz, in degrees."""
    window = np.hanning(len(tilt))
    power = np.abs(np.fft.rfft((tilt - tilt.mean()) * window)) ** 2
    hz = np.fft.rfftfreq(len(tilt), 1 / rate)
    band = (hz >= 2.5) & (hz <= 12)
    return np.sqrt(2 * power[band].sum() / len(tilt) / (window ** 2).sum())


def shake_left(run, start=12):
    """Shake that reaches the spoon, as a percentage of the shake of the handle."""
    run = run[run[:, 0] >= start]
    handle, spoon = np.hypot(shake(run[:, 1]), shake(run[:, 2])), np.hypot(shake(run[:, 3]), shake(run[:, 4]))
    return 100 * spoon / handle


def off_level(run, start=12):
    """RMS angle between the spoon and level, in degrees."""
    run = run[run[:, 0] >= start]
    return np.sqrt(np.mean(run[:, 3] ** 2 + run[:, 4] ** 2))


# ---------------------------------------------------------------------- charts
INK, MUTED, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
BLUE, ORANGE, AQUA, GREY = "#257de0", "#f47230", "#00b894", "#a3a3a3"
INSTALLED = {font.name for font in font_manager.fontManager.ttflist}
FONT = next(name for name in ("Segoe UI", "Arial", "DejaVu Sans") if name in INSTALLED)   # the last ships with Matplotlib
plt.rcParams.update({"font.family": FONT, "font.size": 10.5, "text.color": INK, "svg.hashsalt": "tremor"})


def new_chart(title, subtitle):
    figure, axes = plt.subplots(figsize=(8.4, 3.7))
    figure.subplots_adjust(left=0.075, right=0.975, top=0.80, bottom=0.145)
    figure.text(0.012, 0.935, title, fontsize=13, fontweight="bold")
    figure.text(0.012, 0.865, subtitle, color=MUTED)
    axes.spines[["top", "right", "left"]].set_visible(False)
    axes.spines["bottom"].set(color=AXIS, linewidth=0.8)
    axes.grid(axis="y", color=GRID, linewidth=0.8)
    axes.set_axisbelow(True)
    axes.tick_params(colors=MUTED, length=0, pad=6)
    return figure, axes


def tilt_chart(run, switched_at):
    figure, axes = new_chart("Switching tremor cancelling on",
                             "Tilt about the handle's long axis in degrees. Simulated 5 Hz tremor.")
    part = run[abs(run[:, 0] - switched_at) <= 3]
    seconds = part[:, 0] - switched_at
    axes.plot(seconds, part[:, 1], color=GREY, linewidth=2, solid_joinstyle="round", label="Handle")
    axes.plot(seconds, part[:, 3], color=BLUE, linewidth=2, solid_joinstyle="round", label="Spoon")
    top = 1.35 * abs(part[:, 1]).max()
    axes.set(xlim=(-3, 3), ylim=(-top, top), yticks=(-5, 0, 5))
    axes.set_xlabel("Seconds after sending T 100", color=MUTED)
    axes.axvline(0, color=MUTED, linewidth=1.5, linestyle=(0, (6, 4)))
    axes.text(-0.08, 0.97 * top, "Cancelling off", ha="right", va="top", color=MUTED)
    axes.text(0.08, 0.97 * top, "Cancelling on", ha="left", va="top", color=MUTED)
    figure.legend(loc="upper right", bbox_to_anchor=(0.985, 0.985), ncols=2, frameon=False, handlelength=1.4, labelcolor=INK)
    return figure


def delay_chart(sweep):
    figure, axes = new_chart("The look-ahead has to match the servo",
                             "Shake that reaches the spoon, in % of the hand's. Simulated 5 Hz tremor. Dots mark each servo's best L.")
    figure.subplots_adjust(right=0.80)
    axes.axhline(100, color=MUTED, linewidth=1.5, linestyle=(0, (6, 4)), zorder=1)
    axes.text(37, 103, "100%: no better than a plain spoon", ha="center", va="bottom", color=MUTED)
    for (servo, name), color in zip(SERVOS.items(), (BLUE, ORANGE, AQUA)):
        values = [sweep[servo, delay] for delay in DELAYS]
        best = int(np.argmin(values))
        axes.plot(DELAYS, values, color=color, linewidth=2, solid_joinstyle="round", zorder=3)
        axes.plot(DELAYS[best], values[best], "o", color=color, markersize=9, markeredgecolor="white", markeredgewidth=2, zorder=4)
        axes.text(DELAYS[best], values[best] - 7, f"{DELAYS[best]} ms", ha="center", va="top")
        axes.text(DELAYS[-1] + 1, values[-1], name, va="center")
    axes.set(xlim=(0, DELAYS[-1]), ylim=(0, 160), yticks=range(0, 151, 50))
    axes.set_xlabel("Look-ahead L in milliseconds", color=MUTED)
    return figure


def main():
    with tempfile.TemporaryDirectory() as folder, ThreadPoolExecutor(max(1, (os.cpu_count() or 2) // 2)) as pool:
        program = build(folder)

        def average(score, *start, **options):
            """Starts the runs at once; calling the result waits for them and returns the mean score."""
            jobs = [pool.submit(lambda seed: score(simulate(program, seed=seed, **options), *start), seed) for seed in SEEDS]
            return lambda: np.mean([job.result() for job in jobs])

        table = {(tremor, setting): average(shake_left, send=f"5:{command}", **options)
                 for tremor, options in TREMORS.items() for setting, command in SETTINGS.items()}
        faults = {name: average(shake_left, start, eating=10, **options) for name, (options, start) in FAULTS.items()}
        sweep = {(servo, delay): average(shake_left, servo=servo, eating=10, send=f"5:L {delay}")
                 for servo in SERVOS for delay in DELAYS}
        level = average(off_level, **NO_TREMOR)
        switched = pool.submit(simulate, program, send="5:T 0;20:T 100")

        print("Shake that reaches the spoon, as a percentage of the hand's\n")
        print("| Simulated tremor | " + " | ".join(SETTINGS) + " |\n|---|" + "---:|" * len(SETTINGS))
        for tremor in TREMORS:
            print(f"| {tremor} | " + " | ".join(f"{table[tremor, setting]():.0f}%" for setting in SETTINGS) + " |")
        print("\n| Fault | Look-ahead |\n|---|---:|")
        for name, value in faults.items():
            print(f"| {name} | {value():.0f}% |")
        sweep = {key: value() for key, value in sweep.items()}
        print("\n| Servo | Best L | Shake left | With L 35 |\n|---|---:|---:|---:|")
        for servo, name in SERVOS.items():
            best = min(DELAYS, key=lambda delay: sweep[servo, delay])
            print(f"| {name} | {best} ms | {sweep[servo, best]:.0f}% | {sweep[servo, 35]:.0f}% |")
        print(f"\nEating movement without tremor: {level():.1f} degrees off level (RMS)")

        RESULTS.mkdir(exist_ok=True)
        for name, chart in (("tilt_over_time", tilt_chart(switched.result(), 20)), ("look_ahead", delay_chart(sweep))):
            chart.savefig(RESULTS / f"{name}.svg", metadata={"Date": None})


if __name__ == "__main__":
    main()
