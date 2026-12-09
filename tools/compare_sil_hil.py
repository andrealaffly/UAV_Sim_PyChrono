#!/usr/bin/env python3
"""
compare_sil_hil.py  --  SIL vs HIL difference plots + numbers (L'Afflitto deliverable 3).

  python3 tools/compare_sil_hil.py runs/SIL_MRAC_<stamp> runs/HIL_MRAC_<stamp>

For every signal: e(t) = HIL(t) - SIL(t), plotted vs time, with
  max|e|, RMS(e), mean(e), and RMS(e) as % of the SIL signal's range.
Outputs go to <out>/ :  diff_<group>.png, summary_nrms.png, metrics.csv, metrics.md

Both runs are lock-step with the same timestep, so sim-time samples should match
one-to-one. If they don't (e.g. one run stopped early), HIL is interpolated onto the
SIL time grid over the overlapping interval and a warning is printed.
"""
import argparse
import csv
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.io import loadmat

R2D = 180.0 / np.pi

# (group title, file tag, unit, scale, [(label, path-in-log-dict), ...])
GROUPS = [
  ("Position",         "position", "m",     1.0,
   [(c, ("position",        c)) for c in "xyz"]),
  ("Velocity",         "velocity", "m/s",   1.0,
   [(c, ("velocity",        c)) for c in "xyz"]),
  ("Euler angles",     "euler",    "deg",   R2D,
   [(c, ("euler_angles",    c)) for c in ("roll", "pitch", "yaw")]),
  ("Angular velocity", "angvel",   "deg/s", R2D,
   [(c, ("angular_velocity",c)) for c in "xyz"]),
  ("Motor thrusts (applied in sim)", "thrust", "N", 1.0,
   [(f"T{i}", ("thrust_motors_N", f"T{i}")) for i in range(1, 9)]),
  # Sanity check: reference trajectory must be bit-for-bit identical
  ("Reference trajectory (sanity: must be exactly 0)", "reference", "m", 1.0,
   [(c, ("user_defined_position", c)) for c in "xyz"]),
]


def get_signal(d, path):
  """Walk a nested dict by path tuple and return a 1-D float array, or None."""
  for k in path:
    if not isinstance(d, dict) or k not in d:
      return None
    d = d[k]
  return np.asarray(d, dtype=float).ravel()


def load_log(run_dir):
  """Load sim_workspace.mat from run_dir and return the 'log' struct as a dict."""
  p = os.path.join(run_dir, "sim_workspace.mat")
  if not os.path.isfile(p):
    sys.exit(f"[ERROR] missing {p}")
  return loadmat(p, simplify_cells=True)["log"]


def align_signals(tS, yS, tH, yH):
  """Return (t_common, y_sil, y_hil, was_interpolated).
  If both time vectors match exactly, no interpolation is done."""
  if len(tS) == len(tH) and np.allclose(tS, tH, rtol=0, atol=1e-9):
    return tS, yS, yH, False
  # Clip to the overlapping time window and interpolate HIL onto SIL grid
  lo, hi = max(tS[0], tH[0]), min(tS[-1], tH[-1])
  k = (tS >= lo) & (tS <= hi)
  return tS[k], yS[k], np.interp(tS[k], tH, yH), True


def compute_metrics(t, s, h):
  """Return (error_array, metrics_dict) for one signal pair."""
  e   = h - s
  idx = int(np.argmax(np.abs(e)))
  rng = float(np.ptp(s))
  rms = float(np.sqrt(np.mean(e ** 2)))
  return e, {
    "max_abs":      float(np.abs(e[idx])),
    "t_at_max_s":   float(t[idx]),
    "rms":          rms,
    "mean":         float(np.mean(e)),
    "final":        float(e[-1]),
    "signal_range": rng,
    "nrms_pct":     (100.0 * rms / rng) if rng > 0 else float("nan"),
  }


def load_bridge(run_dir):
  """Load bridge_diagnostics.csv from run_dir, or return None if absent."""
  p = os.path.join(run_dir, "bridge_diagnostics.csv")
  if not os.path.isfile(p):
    return None
  return np.genfromtxt(p, delimiter=",", names=True)


def main():
  ap = argparse.ArgumentParser(
    description="Plot and quantify HIL - SIL differences for every logged signal.")
  ap.add_argument("sil_dir")
  ap.add_argument("hil_dir")
  ap.add_argument("--out",     default=None,
                  help="output directory (default: compare_<SIL>__vs__<HIL> beside hil_dir)")
  ap.add_argument("--t-start", type=float, default=None,
                  help="ignore samples before this sim time [s]")
  a = ap.parse_args()

  out = a.out or os.path.join(
    os.path.dirname(os.path.abspath(a.hil_dir)),
    f"compare_{os.path.basename(a.sil_dir)}__vs__{os.path.basename(a.hil_dir)}")
  os.makedirs(out, exist_ok=True)

  S = load_log(a.sil_dir)
  H = load_log(a.hil_dir)
  tS = get_signal(S, ("time",))
  tH = get_signal(H, ("time",))
  print(f"[INFO] SIL: {len(tS)} samples, t=[{tS[0]:.3f}, {tS[-1]:.3f}] s")
  print(f"[INFO] HIL: {len(tH)} samples, t=[{tH[0]:.3f}, {tH[-1]:.3f}] s")

  rows        = []
  interp_warn = False

  # --- per-group difference plots ---
  for title, tag, unit, scale, sigs in GROUPS:
    fig, axes = plt.subplots(len(sigs), 1,
                             figsize=(10, 1.9 * len(sigs) + 0.8),
                             sharex=True, squeeze=False)
    any_signal = False
    for ax, (lab, path) in zip(axes[:, 0], sigs):
      yS_raw = get_signal(S, path)
      yH_raw = get_signal(H, path)
      if yS_raw is None or yH_raw is None:
        ax.text(0.5, 0.5, f"{'/'.join(path)} not in log",
                ha="center", transform=ax.transAxes)
        continue
      any_signal = True
      t, s, h, interp = align_signals(tS, yS_raw * scale, tH, yH_raw * scale)
      if interp and not interp_warn:
        print("[WARNING] time vectors differ; HIL interpolated onto SIL grid (overlap only).")
        interp_warn = True
      if a.t_start is not None:
        k = t >= a.t_start
        t, s, h = t[k], s[k], h[k]
      e, mtr = compute_metrics(t, s, h)
      rows.append({"group": title, "signal": lab, "unit": unit, **mtr})
      ax.plot(t, e, lw=0.9)
      ax.axhline(0, color="k", lw=0.5)
      ax.set_ylabel(f"e_{lab} [{unit}]")
      ax.set_title(
        f"{lab}:  max|e| = {mtr['max_abs']:.3g} {unit}   "
        f"RMS = {mtr['rms']:.3g} {unit}   ({mtr['nrms_pct']:.3g}% of range)",
        fontsize=9, loc="left")
      ax.grid(alpha=0.3)
    axes[-1, 0].set_xlabel("simulation time [s]")
    fig.suptitle(f"HIL − SIL difference: {title}")
    fig.tight_layout()
    if any_signal:
      fig.savefig(os.path.join(out, f"diff_{tag}.png"), dpi=150)
    plt.close(fig)

  # --- raw flightstack commands from the bridge CSV ---
  bS = load_bridge(a.sil_dir)
  bH = load_bridge(a.hil_dir)
  if bS is not None and bH is not None:
    fig, axes = plt.subplots(8, 1, figsize=(10, 16), sharex=True)
    for i, ax in enumerate(axes, start=1):
      col     = f"T{i}_sent"
      t, s, h, _ = align_signals(bS["time"], bS[col], bH["time"], bH[col])
      e, mtr  = compute_metrics(t, s, h)
      rows.append({"group": "Flightstack motor commands (raw, bridge CSV)",
                   "signal": col, "unit": "N", **mtr})
      ax.plot(t, e, lw=0.9)
      ax.axhline(0, color="k", lw=0.5)
      ax.set_ylabel(f"e_{col} [N]")
      ax.set_title(f"{col}: max|e| = {mtr['max_abs']:.3g} N  RMS = {mtr['rms']:.3g} N",
                   fontsize=9, loc="left")
      ax.grid(alpha=0.3)
    axes[-1].set_xlabel("simulation time [s]")
    fig.suptitle("HIL − SIL difference: raw flightstack motor commands")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "diff_fs_commands.png"), dpi=150)
    plt.close(fig)
  else:
    print("[WARNING] bridge_diagnostics.csv missing in one or both runs; skipping raw-command diff")

  # --- summary bar chart: normalized RMS per signal (log scale) ---
  labels = [f"{r['group'].split(' (')[0][:14]}:{r['signal']}" for r in rows]
  vals   = [max(r["nrms_pct"], 1e-16) if np.isfinite(r["nrms_pct"]) else 1e-16 for r in rows]
  fig, ax = plt.subplots(figsize=(10, 0.28 * len(rows) + 1.2))
  ax.barh(range(len(rows)), vals)
  ax.set_yticks(range(len(rows)), labels, fontsize=7)
  ax.invert_yaxis()
  ax.set_xscale("log")
  ax.set_xlabel("RMS(HIL − SIL) as % of SIL signal range  (log scale)")
  ax.set_title("SIL vs HIL: normalized RMS difference per signal")
  ax.grid(alpha=0.3, axis="x")
  fig.tight_layout()
  fig.savefig(os.path.join(out, "summary_nrms.png"), dpi=150)
  plt.close(fig)

  # --- metrics.csv and metrics.md ---
  keys = ["group", "signal", "unit", "max_abs", "t_at_max_s",
          "rms", "mean", "final", "signal_range", "nrms_pct"]
  with open(os.path.join(out, "metrics.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    w.writerows(rows)
  with open(os.path.join(out, "metrics.md"), "w") as f:
    f.write(f"SIL: `{a.sil_dir}`  \nHIL: `{a.hil_dir}`\n\n")
    f.write("| Group | Signal | max abs error | RMS error | RMS % of range |\n"
            "|---|---|---|---|---|\n")
    for r in rows:
      f.write(f"| {r['group']} | {r['signal']} | {r['max_abs']:.3e} {r['unit']} | "
              f"{r['rms']:.3e} {r['unit']} | {r['nrms_pct']:.3e} % |\n")

  worst = max(rows, key=lambda r: r["nrms_pct"] if np.isfinite(r["nrms_pct"]) else -1)
  print(f"\n[INFO] Wrote {len(rows)} signals to {out}")
  print(f"[INFO] Worst normalized RMS: {worst['group']} / {worst['signal']} = "
        f"{worst['nrms_pct']:.3e}%  (max|e| = {worst['max_abs']:.3e} {worst['unit']})")


if __name__ == "__main__":
  main()
