#!/usr/bin/env python3
"""
summarize_timing.py  --  MIL vs SIL vs HIL wall-clock comparison (L'Afflitto deliverable 2).

  python3 tools/summarize_timing.py ~/projects/acsl_sil_ws/runs

Reads every runs/<MODE>_<CTRL>_<stamp>/timing.json (+ manifest.json), groups by mode,
and reports mean +/- std over repeats of:
  loop_wall_s         wall time of the physics/control loop only (excludes docker start,
                      ROS discovery, controller rebuild) -> the fair apples-to-apples number
  real_time_factor    sim seconds per wall second (>1 = faster than real time)
  mean_step_wall_ms   wall time per physics step
  e2e_wall_s          whole command wall time, if --e2e-wall-s was passed to archive_run.py
plus, for SIL/HIL, the wall interval between consecutive bridge calls from
bridge_diagnostics.csv. That interval spans 2 physics steps plus the C++ call, so it is
the loop period per call, NOT the isolated ROS 2 round-trip cost.
Runs that did not complete (crash / window closed) are listed but excluded.
Outputs: timing_summary.csv, timing_summary.md, timing_bar.png
"""
import glob
import json
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ORDER = ["MIL", "SIL", "HIL"]  # preferred column order in the output table


def mean_std(values):
  """Return (mean, std) for a list of floats (std=0 if only one sample)."""
  return (float(np.mean(values)),
          float(np.std(values, ddof=1)) if len(values) > 1 else 0.0)


def main():
  root = os.path.expanduser(
    sys.argv[1] if len(sys.argv) > 1 else "~/projects/acsl_sil_ws/runs")

  # Collect one record per archived run
  by_mode = {}
  for d in sorted(glob.glob(os.path.join(root, "*_*_*"))):
    tj = os.path.join(d, "timing.json")
    mj = os.path.join(d, "manifest.json")
    if not (os.path.isfile(tj) and os.path.isfile(mj)):
      continue
    t = json.load(open(tj))
    m = json.load(open(mj))
    rec = {"dir": os.path.basename(d), **t, "e2e_wall_s": m.get("e2e_wall_s")}

    # Wall interval between consecutive bridge calls (SIL/HIL only).
    # wall_dt spans 2 physics steps plus the C++ call, so it is not the round trip alone.
    bc = os.path.join(d, "bridge_diagnostics.csv")
    if os.path.isfile(bc):
      b   = np.genfromtxt(bc, delimiter=",", names=True)
      wdt = b["wall_dt"][1:]   # first row is 0 by construction
      rec["bridge_interval_ms_mean"] = 1e3 * float(np.mean(wdt))
      rec["bridge_interval_ms_p95"]  = 1e3 * float(np.percentile(wdt, 95))

    if t.get("visualization"):
      print(f"[WARNING] {rec['dir']}: visualization was ON — rendering cost dominates timing")

    by_mode.setdefault(m["mode"], []).append(rec)

  if not by_mode:
    sys.exit(f"[ERROR] no archived runs with timing.json found under {root}")

  # Build table in MIL -> SIL -> HIL order, then any extra modes
  lines = [
    "| Mode | N | loop wall [s] | RTF | ms / physics step | "
    "bridge interval ms, 2 steps + call (mean / p95) | end-to-end [s] |",
    "|---|---|---|---|---|---|---|"
  ]
  csv_rows = []
  bars     = []

  for mode in [m for m in ORDER if m in by_mode] + [m for m in by_mode if m not in ORDER]:
    runs = by_mode[mode]
    ok   = [r for r in runs if r.get("completed")]
    bad  = [r["dir"] for r in runs if not r.get("completed")]
    if bad:
      print(f"[WARNING] {mode}: excluded incomplete runs: {bad}")
    if not ok:
      continue

    lw,  rtf, st = (mean_std([r[k] for r in ok])
                    for k in ("loop_wall_s", "real_time_factor", "mean_step_wall_ms"))
    e2e = [r["e2e_wall_s"]              for r in ok if r.get("e2e_wall_s")]
    bm  = [r["bridge_interval_ms_mean"] for r in ok if "bridge_interval_ms_mean" in r]
    bp  = [r["bridge_interval_ms_p95"]  for r in ok if "bridge_interval_ms_p95"  in r]

    e2e_s = f"{mean_std(e2e)[0]:.2f} ± {mean_std(e2e)[1]:.2f}" if e2e else "-"
    br_s  = f"{np.mean(bm):.2f} / {np.mean(bp):.2f}" if bm else "n/a (in-process)"

    lines.append(
      f"| {mode} | {len(ok)} | {lw[0]:.2f} ± {lw[1]:.2f} | "
      f"{rtf[0]:.3f} ± {rtf[1]:.3f} | {st[0]:.3f} ± {st[1]:.3f} | "
      f"{br_s} | {e2e_s} |")

    csv_rows.append([
      mode, len(ok), *lw, *rtf, *st,
      np.mean(bm) if bm else "",
      np.mean(bp) if bp else "",
      mean_std(e2e)[0] if e2e else "",
      mean_std(e2e)[1] if e2e else ""
    ])
    bars.append((mode, lw[0], lw[1], ok[0].get("sim_time_reached_s")))

  # Print and write markdown table
  md = "\n".join(lines)
  print(md)
  with open(os.path.join(root, "timing_summary.md"), "w") as f:
    f.write(md + "\n")

  # Write CSV
  with open(os.path.join(root, "timing_summary.csv"), "w") as f:
    f.write("mode,n,loop_wall_mean_s,loop_wall_std_s,rtf_mean,rtf_std,"
            "step_ms_mean,step_ms_std,bridge_interval_ms_mean,bridge_interval_ms_p95,"
            "e2e_mean_s,e2e_std_s\n")
    for r in csv_rows:
      f.write(",".join(str(x) for x in r) + "\n")

  # Bar chart: loop wall time per mode
  fig, ax = plt.subplots(figsize=(6, 4))
  ax.bar([b[0] for b in bars], [b[1] for b in bars],
         yerr=[b[2] for b in bars], capsize=6)
  if bars and bars[0][3]:
    # Dashed line marks where real-time would be
    ax.axhline(bars[0][3], ls="--", color="k", lw=0.8,
               label=f"real time ({bars[0][3]:.0f} s sim)")
    ax.legend()
  ax.set_ylabel("loop wall-clock time [s]")
  ax.set_title("MIL vs SIL vs HIL wall-clock time (mean ± std)")
  ax.grid(alpha=0.3, axis="y")
  fig.tight_layout()
  fig.savefig(os.path.join(root, "timing_bar.png"), dpi=150)

  print(f"\n[INFO] Wrote timing_summary.md/.csv and timing_bar.png to {root}")


if __name__ == "__main__":
  main()