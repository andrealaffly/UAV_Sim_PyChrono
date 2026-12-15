#!/usr/bin/env python3
"""
archive_run.py  --  copy the logs of the run that JUST finished into its own folder,
so SIL, HIL, and MIL runs never get mixed up or overwritten.

Why this exists:
  * logs/sil_bridge_diagnostics.csv is opened with "w" by flighstack_client.py,
    so every SIL or HIL run OVERWRITES the previous one.
  * The sim .mat and flightstack .log files are timestamped (not overwritten), but
    SIL and HIL runs on the same day land in the SAME date/controller folders,
    and nothing in the file says which mode produced it.
  * HIL flightstack logs live on the ODroid, not the PC.

Run this on the PC (WSL Ubuntu-24.04) right after each run finishes:

  python3 tools/archive_run.py --mode SIL --controller MRAC
  python3 tools/archive_run.py --mode HIL --controller MRAC --odroid odroid@192.168.1.193
  python3 tools/archive_run.py --mode MIL --controller MRAC

Result: runs/<MODE>_<CTRL>_<YYYYmmdd_HHMMSS>/ containing
  sim_workspace.mat, timing.json, bridge_diagnostics.csv (SIL/HIL),
  flightstack_log.log + flightstack_gains.json (SIL/HIL), manifest.json

A failed ODroid fetch never aborts the archive: the local artifacts are kept and
manifest.json is still written, because summarize_timing.py skips any run folder
that has no manifest.json.
"""
import argparse
import datetime as dt
import glob
import json
import os
import shutil
import subprocess
import sys
import time

HOME     = os.path.expanduser("~")
DEF_WS   = os.path.join(HOME, "projects", "acsl_sil_ws")
SSH_OPTS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]


def newest(pattern, since_ts):
  """Return the most-recently modified file matching pattern, or (None, None)."""
  files = [f for f in glob.glob(pattern, recursive=True) if os.path.isfile(f)]
  if not files:
    return None, None
  f       = max(files, key=os.path.getmtime)
  age_min = (time.time() - os.path.getmtime(f)) / 60.0
  stale   = os.path.getmtime(f) < since_ts
  return f, (age_min, stale)


def git_info(path):
  """Return a dict with commit, branch and dirty flag for the repo at path."""
  def run(*a):
    try:
      return subprocess.check_output(["git", "-C", path, *a],
                                     stderr=subprocess.DEVNULL).decode().strip()
    except Exception:
      return ""
  return {
    "path":   path,
    "commit": run("rev-parse", "HEAD"),
    "branch": run("rev-parse", "--abbrev-ref", "HEAD"),
    "dirty":  bool(run("status", "--porcelain"))
  }


def ssh_capture(host, command):
  """Run command on host over ssh; return (stdout, error) with error empty on success."""
  try:
    out = subprocess.check_output(["ssh", *SSH_OPTS, host, command],
                                  stderr=subprocess.PIPE, timeout=60)
    return out.decode().strip(), ""
  except subprocess.CalledProcessError as e:
    return "", (e.stderr.decode().strip() or f"ssh exited {e.returncode}")
  except Exception as e:
    return "", f"{type(e).__name__}: {e}"


def copy_file(src, info, dst_dir, name, manifest, key):
  """Copy src into dst_dir/name and record the entry in manifest['files']."""
  if src is None:
    print(f"  [MISSING] {key}")
    manifest["files"][key] = None
    return
  age, stale = info
  flag = "  <-- STALE? older than --since window" if stale else ""
  print(f"  [INFO] {key:22s} {src}  ({age:.1f} min old){flag}")
  shutil.copy2(src, os.path.join(dst_dir, name))
  manifest["files"][key] = {
    "source":           src,
    "archived_as":      name,
    "age_min_at_archive": round(age, 2),
    "stale_warning":    stale
  }


def copy_from_odroid(host, remote_glob, dst_dir, name, manifest, key, since_min):
  """Fetch the newest remote file matching remote_glob, aged on the ODroid's own clock."""
  probe = (f'f=$(ls -t {remote_glob} 2>/dev/null | head -1); '
           'if [ -n "$f" ]; then echo "$f"; stat -c %Y "$f"; date +%s; fi')
  out, err = ssh_capture(host, probe)
  if err:
    print(f"  [WARNING] {key:22s} ODroid not reachable: {err}")
    manifest["files"][key] = {"error": err}
    return
  lines = out.splitlines()
  if len(lines) < 3:
    print(f"  [MISSING] {key} on ODroid ({remote_glob})")
    manifest["files"][key] = None
    return

  rpath   = lines[0]
  age_min = (int(lines[2]) - int(lines[1])) / 60.0
  stale   = age_min > since_min
  try:
    subprocess.check_call(["scp", "-q", *SSH_OPTS,
                           f"{host}:{rpath}", os.path.join(dst_dir, name)], timeout=120)
  except Exception as e:
    print(f"  [WARNING] {key:22s} scp failed: {type(e).__name__}: {e}")
    manifest["files"][key] = {"source": f"{host}:{rpath}", "error": str(e)}
    return

  flag = "  <-- STALE? older than --since window" if stale else ""
  print(f"  [INFO] {key:22s} {host}:{rpath}  ({age_min:.1f} min old){flag}")
  manifest["files"][key] = {
    "source":           f"{host}:{rpath}",
    "archived_as":      name,
    "age_min_at_archive": round(age_min, 2),
    "stale_warning":    stale
  }


def main():
  ap = argparse.ArgumentParser(
    description="Archive one SIL/HIL/MIL run into a self-contained folder.")
  ap.add_argument("--mode",        required=True,  choices=["MIL", "SIL", "HIL"])
  ap.add_argument("--controller",  default="MRAC")
  ap.add_argument("--sim-repo",    default=os.path.join(DEF_WS, "src", "simulator"))
  ap.add_argument("--fs-repo",     default=os.path.join(DEF_WS, "src", "flightstack"))
  ap.add_argument("--odroid",      default=None,
                  help="user@ip for HIL, e.g. odroid@192.168.1.193")
  ap.add_argument("--odroid-fs-log", default="~/hil_ws/src/flightstack/log")
  ap.add_argument("--since-min",   type=float, default=30.0,
                  help="warn if a file is older than this many minutes")
  ap.add_argument("--out",         default=os.path.join(DEF_WS, "runs"))
  ap.add_argument("--e2e-wall-s",  type=float, default=None,
                  help="optional end-to-end wall time measured with /usr/bin/time")
  ap.add_argument("--note",        default="")
  a = ap.parse_args()

  # Checked before anything is copied, so a missing flag cannot leave a half-archived folder
  if a.mode == "HIL" and not a.odroid:
    sys.exit("[ERROR] HIL requires --odroid user@ip")

  since_ts = time.time() - 60.0 * a.since_min
  stamp    = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
  dst      = os.path.join(a.out, f"{a.mode}_{a.controller}_{stamp}")
  os.makedirs(dst, exist_ok=False)

  manifest = {
    "mode":             a.mode,
    "controller":       a.controller,
    "archived_at_local": stamp,
    "note":             a.note,
    "e2e_wall_s":       a.e2e_wall_s,
    "sim_git":          git_info(a.sim_repo),
    "files":            {}
  }
  print(f"[INFO] Archiving {a.mode} run -> {dst}")

  sim_logs = os.path.join(a.sim_repo, "logs")

  # Sim .mat workspace log
  copy_file(
    *newest(os.path.join(sim_logs, "**", a.controller, "workspaces", "workspace_log_*.mat"), since_ts),
    dst, "sim_workspace.mat", manifest, "sim_mat")

  # Timing JSON written by the patched simulation loop
  copy_file(
    *newest(os.path.join(sim_logs, "timing", "timing_*.json"), since_ts),
    dst, "timing.json", manifest, "timing_json")

  # Bridge CSV (SIL/HIL only); overwritten on every run so must be archived immediately
  if a.mode in ("SIL", "HIL"):
    copy_file(
      *newest(os.path.join(sim_logs, "sil_bridge_diagnostics.csv"), since_ts),
      dst, "bridge_diagnostics.csv", manifest, "bridge_csv")

  # Flightstack logs — local for SIL
  if a.mode == "SIL":
    manifest["fs_git"] = git_info(a.fs_repo)
    fs_log = os.path.join(a.fs_repo, "log", "*", a.controller)
    copy_file(
      *newest(os.path.join(fs_log, "logs", "log_*.log"), since_ts),
      dst, "flightstack_log.log", manifest, "fs_log")
    copy_file(
      *newest(os.path.join(fs_log, "gains", "*.json"), since_ts),
      dst, "flightstack_gains.json", manifest, "fs_gains")

  # Flightstack logs — fetched from the ODroid for HIL
  if a.mode == "HIL":
    manifest["odroid"] = a.odroid
    for key, sub, pat, name in [
        ("fs_log",   "logs",  "log_*.log", "flightstack_log.log"),
        ("fs_gains", "gains", "*.json",    "flightstack_gains.json")
    ]:
      copy_from_odroid(a.odroid, f"{a.odroid_fs_log}/*/{a.controller}/{sub}/{pat}",
                       dst, name, manifest, key, a.since_min)
    # Record the flightstack commit on the ODroid for reproducibility
    manifest["odroid_fs_commit"] = ssh_capture(
      a.odroid, "git -C ~/hil_ws/src/flightstack rev-parse HEAD")[0]

  with open(os.path.join(dst, "manifest.json"), "w") as f:
    json.dump(manifest, f, indent=2)
  print("[INFO] Done. manifest.json written.")


if __name__ == "__main__":
  main()