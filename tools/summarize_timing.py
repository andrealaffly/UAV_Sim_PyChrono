#!/usr/bin/env python3
"""
summarize_timing.py  --  MIL vs SIL vs HIL computational cost comparison.

  python3 tools/summarize_timing.py ~/projects/acsl_sil_ws/runs

Reads every runs/<MODE>_<CTRL>_<stamp>/timing.json (+ manifest.json), groups by mode,
drops runs that did not complete, and reports per mode:
  loop_wall_s         wall time of the physics/control loop only (excludes docker start,
                      ROS discovery, controller rebuild)
  loop_cpu_s          CPU time of the simulator process during the loop
  cpu_utilization     loop_cpu_s / loop_wall_s
  peak_rss_mb         peak memory of the simulator process
  real_time_factor    sim seconds per wall second (>1 = faster than real time)
  mean_step_wall_ms   wall time per physics step
as n, mean, std, 95% CI of the mean, median, min and max.
For SIL/HIL it also reports the wall interval between consecutive bridge calls from
bridge_diagnostics.csv (2 physics steps plus the C++ call, not the round trip alone).
Each pair of modes is compared on loop_wall_s and loop_cpu_s with Welch's t-test and
the Mann-Whitney U test.
Outputs: timing_summary.md, timing_summary.csv, timing_tests.csv, timing_box.png
"""
import glob
import json
import os
import sys
from itertools import combinations

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import stats

ORDER = ["MIL", "SIL", "HIL"]

METRICS = [
  ("loop_wall_s",       "loop wall [s]",     3),
  ("loop_cpu_s",        "loop CPU [s]",      3),
  ("cpu_utilization",   "CPU utilization",   2),
  ("peak_rss_mb",       "peak memory [MB]",  1),
  ("real_time_factor",  "RTF",               3),
  ("mean_step_wall_ms", "ms / physics step", 3),
]

TESTED = ["loop_wall_s", "loop_cpu_s"]


def describe(values):
  """Return n, mean, std, 95% CI half-width, median, min and max for a list of floats."""
  x  = np.asarray(values, dtype=float)
  n  = len(x)
  sd = float(np.std(x, ddof=1)) if n > 1 else 0.0
  ci = float(stats.t.ppf(0.975, n - 1) * sd / np.sqrt(n)) if n > 1 else 0.0
  return {
    "n":      n,
    "mean":   float(np.mean(x)),
    "std":    sd,
    "ci95":   ci,
    "median": float(np.median(x)),
    "min":    float(np.min(x)),
    "max":    float(np.max(x)),
  }


def load_runs(root):
  """Return {mode: [record, ...]} for every archived run folder under root."""
  by_mode = {}
  for d in sorted(glob.glob(os.path.join(root, "*_*_*"))):
    tj = os.path.join(d, "timing.json")
    mj = os.path.join(d, "manifest.json")
    if not (os.path.isfile(tj) and os.path.isfile(mj)):
      continue
    with open(tj) as f:
      t = json.load(f)
    with open(mj) as f:
      m = json.load(f)
    rec = {"dir": os.path.basename(d), **t}

    bc = os.path.join(d, "bridge_diagnostics.csv")
    if os.path.isfile(bc):
      b   = np.genfromtxt(bc, delimiter=",", names=True)
      wdt = b["wall_dt"][1:]   # first row is 0 by construction
      rec["bridge_interval_ms_mean"] = 1e3 * float(np.mean(wdt))
      rec["bridge_interval_ms_p95"]  = 1e3 * float(np.percentile(wdt, 95))

    if t.get("visualization"):
      print(f"[WARNING] {rec['dir']}: visualization was ON — rendering cost dominates timing")

    by_mode.setdefault(m["mode"], []).append(rec)
  return by_mode


def main():
  root = os.path.expanduser(
    sys.argv[1] if len(sys.argv) > 1 else "~/projects/acsl_sil_ws/runs")

  by_mode = load_runs(root)
  if not by_mode:
    sys.exit(f"[ERROR] no archived runs with timing.json found under {root}")

  modes = [m for m in ORDER if m in by_mode] + [m for m in by_mode if m not in ORDER]
  ok    = {}
  for mode in modes:
    bad = [r["dir"] for r in by_mode[mode] if not r.get("completed")]
    if bad:
      print(f"[WARNING] {mode}: excluded incomplete runs: {bad}")
    good = [r for r in by_mode[mode] if r.get("completed")]
    if good:
      ok[mode] = good
  modes = [m for m in modes if m in ok]

  # Per-mode descriptive statistics
  summary = {}
  for mode in modes:
    summary[mode] = {}
    for key, _, _ in METRICS:
      vals = [r[key] for r in ok[mode] if r.get(key) is not None]
      if vals:
        summary[mode][key] = describe(vals)
    for key in ("bridge_interval_ms_mean", "bridge_interval_ms_p95"):
      vals = [r[key] for r in ok[mode] if key in r]
      if vals:
        summary[mode][key] = describe(vals)

  # Pairwise tests between modes
  tests = []
  for a, b in combinations(modes, 2):
    for key in TESTED:
      xa = [r[key] for r in ok[a] if r.get(key) is not None]
      xb = [r[key] for r in ok[b] if r.get(key) is not None]
      if len(xa) < 2 or len(xb) < 2:
        continue
      welch = stats.ttest_ind(xa, xb, equal_var=False)
      mwu   = stats.mannwhitneyu(xa, xb, alternative="two-sided")
      tests.append({
        "metric":         key,
        "mode_a":         a,
        "mode_b":         b,
        "mean_a":         float(np.mean(xa)),
        "mean_b":         float(np.mean(xb)),
        "diff_mean":      float(np.mean(xa) - np.mean(xb)),
        "welch_t":        float(welch.statistic),
        "welch_p":        float(welch.pvalue),
        "mannwhitney_u":  float(mwu.statistic),
        "mannwhitney_p":  float(mwu.pvalue),
      })

  # Markdown report
  lines = ["## Per-mode statistics (completed runs only)", ""]
  for key, label, dec in METRICS:
    lines += [f"### {label}", "",
              "| Mode | n | mean ± std | 95% CI of mean | median | min | max |",
              "|---|---|---|---|---|---|---|"]
    for mode in modes:
      s = summary[mode].get(key)
      if not s:
        continue
      lines.append(
        f"| {mode} | {s['n']} | {s['mean']:.{dec}f} ± {s['std']:.{dec}f} | "
        f"[{s['mean'] - s['ci95']:.{dec}f}, {s['mean'] + s['ci95']:.{dec}f}] | "
        f"{s['median']:.{dec}f} | {s['min']:.{dec}f} | {s['max']:.{dec}f} |")
    lines.append("")

  lines += ["### Bridge call interval [ms] (2 physics steps + C++ call)", "",
            "| Mode | n | per-run mean (avg over runs) | per-run p95 (avg over runs) |",
            "|---|---|---|---|"]
  for mode in modes:
    sm = summary[mode].get("bridge_interval_ms_mean")
    sp = summary[mode].get("bridge_interval_ms_p95")
    if sm:
      lines.append(f"| {mode} | {sm['n']} | {sm['mean']:.2f} ± {sm['std']:.2f} | "
                   f"{sp['mean']:.2f} ± {sp['std']:.2f} |")
    else:
      lines.append(f"| {mode} | - | n/a (in-process) | n/a |")
  lines.append("")

  lines += ["## Pairwise tests", "",
            "| Metric | A vs B | mean A | mean B | A − B | Welch t | Welch p | Mann-Whitney U | Mann-Whitney p |",
            "|---|---|---|---|---|---|---|---|---|"]
  for t in tests:
    lines.append(
      f"| {t['metric']} | {t['mode_a']} vs {t['mode_b']} | {t['mean_a']:.3f} | {t['mean_b']:.3f} | "
      f"{t['diff_mean']:+.3f} | {t['welch_t']:.2f} | {t['welch_p']:.2e} | "
      f"{t['mannwhitney_u']:.0f} | {t['mannwhitney_p']:.2e} |")

  md = "\n".join(lines)
  print(md)
  with open(os.path.join(root, "timing_summary.md"), "w") as f:
    f.write(md + "\n")

  # CSV of descriptive statistics
  with open(os.path.join(root, "timing_summary.csv"), "w") as f:
    f.write("mode,metric,n,mean,std,ci95,median,min,max\n")
    for mode in modes:
      for key, s in summary[mode].items():
        f.write(f"{mode},{key},{s['n']},{s['mean']},{s['std']},{s['ci95']},"
                f"{s['median']},{s['min']},{s['max']}\n")

  # CSV of pairwise tests
  with open(os.path.join(root, "timing_tests.csv"), "w") as f:
    keys = ["metric", "mode_a", "mode_b", "mean_a", "mean_b", "diff_mean",
            "welch_t", "welch_p", "mannwhitney_u", "mannwhitney_p"]
    f.write(",".join(keys) + "\n")
    for t in tests:
      f.write(",".join(str(t[k]) for k in keys) + "\n")

  # Box plots: loop wall time and loop CPU time per mode
  fig, axes = plt.subplots(1, 2, figsize=(10, 4))
  for ax, (key, label) in zip(axes, [("loop_wall_s", "loop wall-clock time [s]"),
                                     ("loop_cpu_s",  "simulator CPU time [s]")]):
    data = [[r[key] for r in ok[m] if r.get(key) is not None] for m in modes]
    ax.boxplot(data, showmeans=True)
    ax.set_xticks(range(1, len(modes) + 1), [f"{m}\n(n={len(d)})" for m, d in zip(modes, data)])
    for i, d in enumerate(data, start=1):
      ax.scatter(np.full(len(d), i) + np.random.uniform(-0.08, 0.08, len(d)), d,
                 s=10, alpha=0.5, zorder=3)
    ax.set_ylabel(label)
    ax.grid(alpha=0.3, axis="y")
  fig.suptitle("MIL vs SIL vs HIL: 20 s MRAC flight (box = quartiles, triangle = mean)")
  fig.tight_layout()
  fig.savefig(os.path.join(root, "timing_box.png"), dpi=150)

  print(f"\n[INFO] Wrote timing_summary.md/.csv, timing_tests.csv and timing_box.png to {root}")


if __name__ == "__main__":
  main()
