"""Run an excitation trajectory on an RS02 motor and record to data/raw/.

The motor model is required (sets the MIT CAN encode ranges): pass --model/-m or
set RS_MODEL in the environment.

Usage:
    python experiments/record.py sin_time_square -m RS03
    python experiments/record.py sin_sin -m RS03 --id 1 --kp 30 --kd 2
    python experiments/record.py lift_and_drop -m RS03 --id 1
    python experiments/record.py up_and_down -m RS03 --id 1 --duration 12
    python experiments/record.py nothing -m RS03 --id 1
    python experiments/record.py sin_time_square -m RS02 --port /dev/ttyCH341USB1 --id 2 --amp 0.8

Output:
    data/raw/<traj_name>/<YYYYMMDD_HHMMSS>_<model>_id<N>_kp<kp>_kd<kd>.csv

Columns:
    t_s, cmd_rad, act_rad, err_rad, vel_rads, torque_nm, temp_c
"""
import argparse
import csv
import os
import time
from datetime import datetime
from pathlib import Path

from soccer_sysid.drivers.rs_can import MODELS
from soccer_sysid.drivers.rs_motor import RSMotor, DEFAULT_PORT, DEFAULT_BAUD
from soccer_sysid.trajectories import traj_list

REPO_ROOT = Path(__file__).resolve().parents[1]

DEFAULT_KP = 30.0
DEFAULT_KD = 2.0
DEFAULT_HZ = 100.0


def _print_header() -> None:
    print(f"{'t (s)':>7}  {'cmd (rad)':>10}  {'act (rad)':>10}  {'err (rad)':>10}  "
          f"{'vel (r/s)':>10}  {'torq (Nm)':>10}  {'temp (°C)':>9}")
    print("-" * 82)


def run(
    traj_name: str,
    model: str,
    port: str,
    motor_id: int,
    kp: float,
    kd: float,
    hz: float,
    duration: float | None,
    out_dir: str,
    traj_kwargs: dict,
) -> None:
    traj = traj_list[traj_name](**traj_kwargs)
    total = duration if duration is not None else traj.duration
    dt = 1.0 / hz

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = (Path(out_dir) / traj_name
                / f"{stamp}_{model.lower()}_id{motor_id}_kp{kp:.0f}_kd{kd:.0f}.csv")
    out_path.parent.mkdir(parents=True, exist_ok=True)

    print(f"\nTrajectory : {traj_name}  ({total:.1f} s)")
    print(f"Motor      : {model} ID {motor_id} on {port}")
    print(f"Gains      : kp={kp}  kd={kd}  hz={hz:.0f}")
    print(f"Output     : {out_path}")
    print()

    rows: list[dict] = []

    with RSMotor(port=port, motor_id=motor_id, baud=DEFAULT_BAUD, model=model) as m:
        print("Initializing motor (MIT mode + enable)...")
        fb = m.init_mit()
        if fb is None:
            print("ERROR: no feedback — check motor power and CAN ID")
            return
        print(f"Ready: {fb}\n")

        _print_header()

        start = time.monotonic()
        torque_was_on = True
        missed = 0
        print_interval = max(1, int(hz))  # print ~1 Hz

        try:
            while True:
                loop_start = time.monotonic()
                t = loop_start - start
                if t >= total:
                    break

                cmd_rad, torque_enable = traj(t)

                if torque_enable:
                    if not torque_was_on:
                        m.enable()
                        torque_was_on = True
                    fb = m.mit_control(pos=cmd_rad, vel=0.0, kp=kp, kd=kd, torque=0.0)
                else:
                    if torque_was_on:
                        m.disable()
                        torque_was_on = False
                    fb = m.read()

                if fb is not None:
                    err = cmd_rad - fb.pos
                    rows.append({
                        "t_s":      f"{t:.4f}",
                        "cmd_rad":  f"{cmd_rad:.6f}",
                        "act_rad":  f"{fb.pos:.6f}",
                        "err_rad":  f"{err:.6f}",
                        "vel_rads": f"{fb.vel:.6f}",
                        "torque_nm": f"{fb.torque:.6f}",
                        "temp_c":   f"{fb.temp:.1f}",
                    })
                    if len(rows) % print_interval == 1:
                        print(f"{t:7.2f}  {cmd_rad:+10.4f}  {fb.pos:+10.4f}  {err:+10.4f}  "
                              f"{fb.vel:+10.4f}  {fb.torque:+10.4f}  {fb.temp:9.1f}")
                else:
                    missed += 1

                elapsed = time.monotonic() - loop_start
                if elapsed < dt:
                    time.sleep(dt - elapsed)

        except KeyboardInterrupt:
            print("\n[interrupted — saving data]")

        print("\nReturning to zero...")
        if not torque_was_on:
            m.enable()
        m.goto(pos=0.0, rate=0.5, kp=kp, kd=kd)
        m.disable()

    if rows:
        cols = ["t_s", "cmd_rad", "act_rad", "err_rad", "vel_rads", "torque_nm", "temp_c"]
        with open(out_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            w.writerows(rows)
        print(f"\nSaved {len(rows)} rows  ({missed} missed)  →  {out_path}")
    else:
        print("No data recorded.")


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Run a BAM trajectory and record motor data to CSV",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("trajectory", choices=list(traj_list), help="trajectory to run")
    ap.add_argument("--model", "-m", choices=list(MODELS),
                    type=lambda s: s.upper(),
                    default=os.environ.get("RS_MODEL"),
                    help="motor model on the bus (sets MIT CAN encode ranges). Env: RS_MODEL")
    ap.add_argument("--port", default=os.environ.get("RS_PORT",
                    os.environ.get("RS02_PORT", DEFAULT_PORT)))
    ap.add_argument("--id", type=int, default=1, dest="motor_id", metavar="MOTOR_ID")
    ap.add_argument("--kp", type=float, default=DEFAULT_KP, help="position gain")
    ap.add_argument("--kd", type=float, default=DEFAULT_KD, help="damping gain")
    ap.add_argument("--hz", type=float, default=DEFAULT_HZ, help="control loop rate")
    ap.add_argument("--duration", type=float, default=None, help="override trajectory duration (s)")
    ap.add_argument("--out", default=str(REPO_ROOT / "data" / "raw"), metavar="DIR",
                    help="output root directory")
    # sin_time_square options
    ap.add_argument("--amp", type=float, default=1.0, help="[sin_time_square] amplitude in rad")
    ap.add_argument("--k", type=float, default=0.1, help="[sin_time_square] sweep rate constant")
    args = ap.parse_args()
    if not args.model:
        ap.error("--model is required (or set RS_MODEL in the environment)")

    traj_kwargs: dict = {}
    if args.trajectory == "sin_time_square":
        traj_kwargs = {"amplitude": args.amp, "k": args.k}

    run(
        traj_name=args.trajectory,
        model=args.model,
        port=args.port,
        motor_id=args.motor_id,
        kp=args.kp,
        kd=args.kd,
        hz=args.hz,
        duration=args.duration,
        out_dir=args.out,
        traj_kwargs=traj_kwargs,
    )


if __name__ == "__main__":
    main()
