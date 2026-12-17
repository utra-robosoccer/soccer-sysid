"""Run an excitation trajectory on an RS02 motor and record to data/raw/.

The motor model is required (sets the MIT CAN encode ranges): pass --model/-m or
set RS_MODEL in the environment.

Usage:
    python experiments/record.py sin_time_square -m RS03
    python experiments/record.py sin_sin -m RS03 --id 1 --kp 30 --kd 2
    python experiments/record.py lift_and_drop -m RS03 --id 1 --angle 45
    python experiments/record.py up_and_down -m RS03 --id 1 --duration 12
    python experiments/record.py nothing -m RS03 --id 1
    python experiments/record.py sin_time_square -m RS02 --port /dev/ttyCH341USB1 --id 2 --amp 0.8

Output:
    data/raw/<traj_name>/<YYYYMMDD_HHMMSS>_<model>_id<N>_kp<kp>_kd<kd>.csv

Columns — sent values are decoded back from the bytes of the MIT frame, so
they show what the motor received, quantisation included:
    t_s,
    cmd_pos, cmd_vel, cmd_kp, cmd_kd, cmd_tff   (sent),
    rs_pos, rs_vel, rs_torque, rs_temp          (received)
"""
import argparse
import csv
import os
import time
from datetime import datetime
from pathlib import Path

from soccer_sysid.drivers.rs_can import MODELS, decode_mit_command, encode_mit, get_model
from soccer_sysid.drivers.rs_motor import RSMotor, DEFAULT_PORT, DEFAULT_BAUD
from soccer_sysid.trajectories import traj_list

REPO_ROOT = Path(__file__).resolve().parents[1]

DEFAULT_KP = 30.0
DEFAULT_KD = 2.0
DEFAULT_HZ = 100.0
LIFT_AND_DROP_HZ = 500.0


def _print_header() -> None:
    print(f"{'t (s)':>7}  {'cmd_pos':>10}  {'cmd_kp':>8}  {'rs_pos':>10}  "
          f"{'rs_vel':>10}  {'rs_torq':>10}  {'temp':>6}")
    print("-" * 72)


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
    model_obj = get_model(model)
    total = duration if duration is not None else traj.duration
    dt = 1.0 / hz

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    tag = f"_ang{traj_kwargs['angle_deg']:g}" if "angle_deg" in traj_kwargs else ""
    out_path = (Path(out_dir) / traj_name
                / f"{stamp}_{model.lower()}_id{motor_id}_kp{kp:.0f}_kd{kd:.0f}{tag}.csv")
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
                    send = (cmd_rad, 0.0, kp, kd, 0.0)
                else:
                    # motor stays enabled: all-zero MIT frame commands zero
                    # gains/torque and returns feedback
                    send = (0.0, 0.0, 0.0, 0.0, 0.0)

                # Log the command as the motor sees it: encode to frame bytes,
                # decode back, so quantisation and clamping are included.
                arb_id, payload = encode_mit(motor_id, *send, model_obj)
                cmd_pos, cmd_vel, cmd_kp, cmd_kd, cmd_tff = decode_mit_command(
                    arb_id, payload, model_obj)

                fb = m.mit_control(pos=send[0], vel=send[1], kp=send[2],
                                   kd=send[3], torque=send[4])

                if fb is not None:
                    rows.append({
                        "t_s":       f"{t:.4f}",
                        "cmd_pos":   f"{cmd_pos:.6f}",
                        "cmd_vel":   f"{cmd_vel:.6f}",
                        "cmd_kp":    f"{cmd_kp:.4f}",
                        "cmd_kd":    f"{cmd_kd:.4f}",
                        "cmd_tff":   f"{cmd_tff:.6f}",
                        "rs_pos":    f"{fb.pos:.6f}",
                        "rs_vel":    f"{fb.vel:.6f}",
                        "rs_torque": f"{fb.torque:.6f}",
                        "rs_temp":   f"{fb.temp:.1f}",
                    })
                    if len(rows) % print_interval == 1:
                        print(f"{t:7.2f}  {cmd_pos:+10.4f}  {cmd_kp:8.2f}  {fb.pos:+10.4f}  "
                              f"{fb.vel:+10.4f}  {fb.torque:+10.4f}  {fb.temp:6.1f}")
                else:
                    missed += 1

                elapsed = time.monotonic() - loop_start
                if elapsed < dt:
                    time.sleep(dt - elapsed)

        except KeyboardInterrupt:
            print("\n[interrupted — saving data]")

        if rows:
            cols = ["t_s", "cmd_pos", "cmd_vel", "cmd_kp", "cmd_kd", "cmd_tff",
                    "rs_pos", "rs_vel", "rs_torque", "rs_temp"]
            with open(out_path, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=cols)
                w.writeheader()
                w.writerows(rows)
            print(f"\nSaved {len(rows)} rows  ({missed} missed)  →  {out_path}")
        else:
            print("No data recorded.")

        print("\nReturning to zero...")
        m.goto(pos=0.0, rate=0.5, kp=kp, kd=kd)
        m.disable()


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
    ap.add_argument("--hz", type=float, default=None,
                    help=f"control loop rate (default: {LIFT_AND_DROP_HZ:.0f} for "
                         f"lift_and_drop, else {DEFAULT_HZ:.0f})")
    ap.add_argument("--duration", type=float, default=None, help="override trajectory duration (s)")
    ap.add_argument("--out", default=str(REPO_ROOT / "data" / "raw"), metavar="DIR",
                    help="output root directory")
    # sin_time_square options
    ap.add_argument("--amp", type=float, default=1.0, help="[sin_time_square] amplitude in rad")
    ap.add_argument("--k", type=float, default=0.1, help="[sin_time_square] sweep rate constant")
    # lift_and_drop options
    ap.add_argument("--angle", type=float, default=-90.0,
                    help="[lift_and_drop] lift target in degrees (sign sets direction)")
    ap.add_argument("--lift-time", type=float, default=2.0,
                    help="[lift_and_drop] seconds to ramp up to the lift target")
    ap.add_argument("--hold-time", type=float, default=2.0,
                    help="[lift_and_drop] seconds to hold at the target before releasing")
    args = ap.parse_args()
    if not args.model:
        ap.error("--model is required (or set RS_MODEL in the environment)")

    traj_kwargs: dict = {}
    if args.trajectory == "sin_time_square":
        traj_kwargs = {"amplitude": args.amp, "k": args.k}
    elif args.trajectory == "lift_and_drop":
        traj_kwargs = {"angle_deg": args.angle, "lift_time": args.lift_time,
                       "hold_time": args.hold_time}

    if args.hz is None:
        args.hz = LIFT_AND_DROP_HZ if args.trajectory == "lift_and_drop" else DEFAULT_HZ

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
