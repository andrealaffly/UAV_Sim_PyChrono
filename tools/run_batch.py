#!/usr/bin/env python3
"""
Run N simulations in one mode (MIL, SIL or HIL) and archive each run.

Run from anywhere; commands are executed from the acsl_sil_ws root.
  python3 src/simulator/tools/run_batch.py --mode SIL --n 20
  python3 src/simulator/tools/run_batch.py --mode HIL --n 20 --odroid odroid@192.168.12.1
"""
import argparse
import datetime
import json
import subprocess
import sys
import time
from pathlib import Path

WS_ROOT     = Path(__file__).resolve().parents[3]
SIM_ROOT    = WS_ROOT / "src" / "simulator"
TIMING_DIR  = SIM_ROOT / "logs" / "timing"
ARCHIVE     = SIM_ROOT / "tools" / "archive_run.py"
BATCH_DIR   = WS_ROOT / "runs" / "batches"

SIM_ARGS = [
  "--uav", "X8",
  "--simulation_duration", "20.0",
  "--visualize", "false",
  "--add_payload", "false",
  "--drop_two_steel_balls", "false",
  "--sequential_drop", "false",
  "--apply_motor_failure", "false",
  "--trajectory_type", "piecewise_polynomial_trajectory",
]

FS_PROCESS   = "flightstack/lib/flightstack/flightstack"
FS_LOG       = "/tmp/flightstack_batch.log"
FS_READY_MSG = "advertising /sil/compute_control"

ODROID_ROS_SETUP = "/opt/ros/galactic/setup.bash"

def parse_args():
  parser = argparse.ArgumentParser(description="Run a batch of MIL/SIL/HIL simulations.")
  parser.add_argument("--mode", required=True, choices=["MIL", "SIL", "HIL"])
  parser.add_argument("--n", type=int, default=20, help="number of completed runs wanted")
  parser.add_argument("--controller", default="MRAC")
  parser.add_argument("--trajectory_file", default="stadium.json")
  parser.add_argument("--odroid", default="odroid@192.168.12.1", help="ssh target for HIL")
  parser.add_argument("--cooldown_s", type=float, default=5.0, help="pause between runs")
  parser.add_argument("--max_attempts", type=int, default=0, help="stop after this many attempts (default 2*n)")
  return parser.parse_args()

def run(cmd: list, check: bool = False) -> int:
  print(f"[INFO] $ {' '.join(cmd)}")
  result = subprocess.run(cmd, cwd=WS_ROOT)
  if check and result.returncode != 0:
    sys.exit(f"[ERROR] Command failed with code {result.returncode}: {' '.join(cmd)}")
  return result.returncode

def ssh(target: str, remote_cmd: str, timeout_s: float = 60.0) -> subprocess.CompletedProcess:
  return subprocess.run(["ssh", "-n", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", target, remote_cmd],
                        capture_output=True, text=True, timeout=timeout_s)

def newest_timing_after(start_epoch: float):
  """Return (path, report) of the newest timing JSON written after start_epoch, or (None, None)."""
  if not TIMING_DIR.is_dir():
    return None, None
  candidates = [p for p in TIMING_DIR.glob("timing_*.json") if p.stat().st_mtime >= start_epoch]
  if not candidates:
    return None, None
  path = max(candidates, key=lambda p: p.stat().st_mtime)
  with open(path) as timing_file:
    return path, json.load(timing_file)

def run_mil(args) -> int:
  return run(["docker", "compose", "run", "--rm", "--no-deps", "-e", "UAV_SIL_MODE=false",
              "simulator", "python", "/ros2_ws/src/simulator/main.py",
              *SIM_ARGS, "--trajectory_file", args.trajectory_file])

def wait_for_local_flightstack(timeout_s: float = 300.0, settle_s: float = 30.0):
  """Wait until the flightstack container logs that /sil/compute_control is advertised."""
  deadline = time.time() + timeout_s
  while time.time() < deadline:
    logs = subprocess.run(["docker", "compose", "logs", "flightstack"],
                          cwd=WS_ROOT, capture_output=True, text=True).stdout
    if FS_READY_MSG in logs:
      print("[INFO] Flightstack container ready")
      time.sleep(settle_s)
      return
    time.sleep(2.0)
  sys.exit(f"[ERROR] Flightstack container did not advertise /sil/compute_control within {timeout_s:.0f} s.")

def run_sil(args) -> int:
  """Start the flightstack detached, wait until it advertises the service, then start the simulator."""
  run(["docker", "compose", "up", "-d", "flightstack"], check=True)
  try:
    wait_for_local_flightstack()
    return run(["docker", "compose", "up", "--no-deps",
                "--abort-on-container-exit", "--exit-code-from", "simulator", "simulator"])
  finally:
    run(["docker", "compose", "down"])

def start_odroid_flightstack(target: str, timeout_s: float = 90.0):
  stop_odroid_flightstack(target)
  remote_cmd = (
    f"cd ~/hil_ws && setsid nohup bash -c '"
    f"source {ODROID_ROS_SETUP}; "
    f"export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; "
    f"source install/setup.bash; exec ros2 run flightstack flightstack"
    f"' > {FS_LOG} 2>&1 < /dev/null & echo started"
  )
  try:
    result = ssh(target, remote_cmd, timeout_s=20.0)
    if result.returncode != 0:
      sys.exit(f"[ERROR] Could not start flightstack on {target}: {result.stderr.strip()}")
  except subprocess.TimeoutExpired:
    print("[WARNING] ssh did not return after starting the flightstack; checking its log instead")

  deadline = time.time() + timeout_s
  while time.time() < deadline:
    if ssh(target, f"grep -q '{FS_READY_MSG}' {FS_LOG}").returncode == 0:
      print(f"[INFO] Flightstack ready on {target}")
      time.sleep(30.0)
      return
    time.sleep(2.0)
  log_tail = ssh(target, f"tail -n 20 {FS_LOG}").stdout
  sys.exit(f"[ERROR] Flightstack did not advertise /sil/compute_control within {timeout_s:.0f} s.\n{log_tail}")

def stop_odroid_flightstack(target: str):
  ssh(target, f"pkill -INT -f '{FS_PROCESS}'; sleep 2; pkill -KILL -f '{FS_PROCESS}'; true")

def run_hil(args) -> int:
  start_odroid_flightstack(args.odroid)
  try:
    return run(["docker", "compose", "up", "--no-deps",
                "--abort-on-container-exit", "--exit-code-from", "simulator", "simulator"])
  finally:
    stop_odroid_flightstack(args.odroid)
    run(["docker", "compose", "down"])

def archive(args) -> int:
  cmd = [sys.executable, str(ARCHIVE), "--mode", args.mode, "--controller", args.controller]
  if args.mode == "HIL":
    cmd += ["--odroid", args.odroid]
  return run(cmd)

def main():
  args = parse_args()
  if not ARCHIVE.is_file():
    sys.exit(f"[ERROR] archive_run.py not found at {ARCHIVE}")
  if args.mode == "HIL" and ssh(args.odroid, "true").returncode != 0:
    sys.exit(f"[ERROR] Cannot ssh to {args.odroid} without a password. Check the hotspot and ssh key.")

  runners      = {"MIL": run_mil, "SIL": run_sil, "HIL": run_hil}
  max_attempts = args.max_attempts if args.max_attempts > 0 else 2 * args.n
  batch_stamp  = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
  results      = []
  completed    = 0
  attempt      = 0

  print(f"[INFO] Batch {args.mode} {args.controller}: {args.n} completed runs wanted (max {max_attempts} attempts)")

  while completed < args.n and attempt < max_attempts:
    attempt += 1
    print(f"\n[INFO] ===== {args.mode} attempt {attempt} (completed {completed}/{args.n}) =====")

    start_epoch = time.time()
    exit_code   = runners[args.mode](args)
    timing_path, report = newest_timing_after(start_epoch)
    run_ok = exit_code == 0 and report is not None and report.get("completed", False)

    if report is None:
      print("[WARNING] No timing report was written for this run.")
    elif not run_ok:
      print(f"[WARNING] Run did not complete (exit {exit_code}, sim time {report.get('sim_time_reached_s', 0.0):.2f} s).")

    archive_code = archive(args) if report is not None else None
    if run_ok:
      completed += 1

    results.append({
      "attempt":        attempt,
      "exit_code":      exit_code,
      "completed":      run_ok,
      "timing_file":    timing_path.name if timing_path else None,
      "loop_wall_s":    report.get("loop_wall_s") if report else None,
      "archive_code":   archive_code,
    })

    if completed < args.n and attempt < max_attempts:
      time.sleep(args.cooldown_s)

  BATCH_DIR.mkdir(parents=True, exist_ok=True)
  batch_path = BATCH_DIR / f"batch_{args.mode}_{args.controller}_{batch_stamp}.json"
  with open(batch_path, "w") as batch_file:
    json.dump({"mode": args.mode, "controller": args.controller, "n_wanted": args.n,
               "n_completed": completed, "n_attempts": attempt, "runs": results},
              batch_file, indent=2)

  print(f"\n[INFO] Batch finished: {completed}/{args.n} completed in {attempt} attempts")
  print(f"[INFO] Batch log written to: {batch_path}")
  if completed < args.n:
    sys.exit(f"[ERROR] Only {completed} of {args.n} runs completed. Check the warnings above.")

if __name__ == "__main__":
  main()
