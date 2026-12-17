"""Fit pendulum free-swing dynamics from lift_and_drop logs (new log format).

The arm is lifted, held, then Kp/Kd drop to zero and it swings freely. The
load side (mass, COM, inertia) comes from config.py; the fit recovers the
motor-side terms: reflected rotor inertia (armature), Coulomb friction
(frictionloss), viscous friction (damping) — shared across all rigs because
they belong to the motor — plus one encoder zero offset per config folder,
because the encoder is re-zeroed whenever the rig is rebuilt.

Optimised with CMA-ES in normalised [0, 1] coordinates, three seeds per fit.
"""
import csv
import glob
import json
import multiprocessing
import os
import re
import subprocess
from datetime import datetime

import matplotlib
matplotlib.use("Agg")
import cma
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from scipy.optimize import minimize_scalar

from config import G, load_properties

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_GLOB = os.path.join(HERE, "..", "data", "raw", "lift_and_drop", "*", "*.csv")
RESULTS_ROOT = os.path.join(HERE, "..", "results")

TIMESTEP = 0.0005
FIT_START = 0.05      # s after release: skip the electrical transient
FIT_LEN = 4.0         # s of swing to fit
HOLD_WINDOW = 0.5     # s before release used for the static torque check

# Physical bounds; CMA-ES works in [0, 1] and is mapped onto these.
BOUNDS = {"armature": (0.0, 0.2), "frictionloss": (0.0, 1.5),
          "damping": (0.0, 0.5), "offset": (-0.15, 0.15)}
SEEDS = (1, 2, 3)
CMA_X0, CMA_SIGMA0, CMA_MAXITER = 0.3, 0.3, 150

# Globals filled in main() before the worker pool forks, so every worker
# process inherits the loaded runs and compiled models.
RUNS: list = []
CONFIGS: list = []
MODELS: dict = {}
DATAS: dict = {}


# ---------------------------------------------------------------- data

def load_run(path):
    """Parse one CSV, find the release, return the fit window (or None)."""
    d = np.genfromtxt(path, delimiter=",", names=True)
    t, q, kp_cmd, torque = d["t_s"], d["rs_pos"], d["cmd_kp"], d["rs_torque"]

    # Release: gains in the sent MIT frame drop to exactly zero.
    passive = np.nonzero(kp_cmd == 0.0)[0]
    if len(passive) == 0 or passive[0] == 0:
        return None
    i_rel = passive[0]
    t_rel = t[i_rel]

    window = (t >= t_rel + FIT_START) & (t <= t_rel + FIT_LEN)
    if window.sum() < 100:
        return None
    i0 = np.nonzero(window)[0][0]

    # Initial velocity from a short line fit on the angle; the reported
    # velocity signal is too noisy to trust at a single sample.
    sl = slice(max(i0 - 5, 0), i0 + 6)
    v0 = np.polyfit(t[sl], q[sl], 1)[0]

    # Static reference: the last part of the hold, where the motor carries
    # the full gravity torque.
    hold = (t >= t_rel - HOLD_WINDOW) & (t < t_rel)
    config = os.path.basename(os.path.dirname(path))
    return dict(name=os.path.basename(path), config=config,
                angle=int(re.search(r"ang(-?\d+)", path).group(1)),
                t=t[window] - t_rel,          # zero at release
                q=q[window], q0=q[i0], v0=v0,
                hold_torque=float(np.median(torque[hold])),
                hold_angle=float(np.median(q[hold])))


# ---------------------------------------------------------------- model

def make_model(config):
    """One hinge, one body matching the rig's mass, COM and axis inertia.

    MuJoCo wants the inertia about the body COM, so subtract the parallel-
    axis term: J_com = J_load - M * l_com^2.
    """
    M, l_com, J_load = load_properties(config)
    J_com = J_load - M * l_com**2
    assert J_com > 0.0, config
    xml = f"""
    <mujoco>
      <option timestep="{TIMESTEP}" gravity="0 0 {-G}"/>
      <worldbody>
        <body>
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <inertial pos="0 0 {-l_com}" mass="{M}"
                    diaginertia="{J_com} {J_com} {J_com}"/>
        </body>
      </worldbody>
    </mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


def simulate(config, armature, frictionloss, damping, q0, v0, t_eval):
    """Roll out the passive swing, return the angle at the given times
    (t_eval is relative to its own first sample)."""
    model, data = MODELS[config], DATAS[config]
    model.dof_armature[0] = armature
    model.dof_frictionloss[0] = frictionloss
    model.dof_damping[0] = damping
    mujoco.mj_resetData(model, data)
    data.qpos[0] = q0
    data.qvel[0] = v0

    t_end = t_eval[-1] - t_eval[0]
    n = int(np.ceil(t_end / TIMESTEP)) + 1
    qs = np.empty(n)
    for i in range(n):
        qs[i] = data.qpos[0]
        mujoco.mj_step(model, data)
    return np.interp(t_eval - t_eval[0], np.arange(n) * TIMESTEP, qs)


# ---------------------------------------------------------------- fitting

def denorm(x_norm, names):
    """Map [0, 1] optimiser coordinates onto the physical bounds."""
    out = []
    for xi, name in zip(x_norm, names):
        lo, hi = BOUNDS[name.split(":")[0]]
        out.append(lo + float(xi) * (hi - lo))
    return out


def unpack(free, fixed, x_norm):
    """-> (armature, frictionloss, damping, {config: offset})."""
    vals = dict(fixed)
    vals.update(zip(free, denorm(x_norm, free)))
    offsets = {c: vals.get("offset:" + c, 0.0) for c in CONFIGS}
    return (vals.get("armature", 0.0), vals.get("frictionloss", 0.0),
            vals.get("damping", 0.0), offsets)


def run_residual(run, armature, frictionloss, damping, offset):
    """Simulated minus measured angle. The offset shifts the measurement
    into the model's frame: true angle = logged angle - offset."""
    sim = simulate(run["config"], armature, frictionloss, damping,
                   run["q0"] - offset, run["v0"], run["t"])
    return sim - (run["q"] - offset)


def cost(x_norm, free, fixed, idx):
    """RMS over all samples of the given runs together (rad)."""
    a, fl, dmp, offs = unpack(free, fixed, x_norm)
    sq, n = 0.0, 0
    for i in idx:
        r = RUNS[i]
        res = run_residual(r, a, fl, dmp, offs[r["config"]])
        sq += float(np.sum(res**2))
        n += len(res)
    return np.sqrt(sq / n)


def run_rms_deg(run, armature, frictionloss, damping, offset):
    res = run_residual(run, armature, frictionloss, damping, offset)
    return float(np.degrees(np.sqrt(np.mean(res**2))))


def fit_cma(free, fixed, train_idx, pool, seeds=SEEDS):
    """CMA-ES in [0, 1]^n, one restart per seed; population evaluated in
    parallel. Returns [(loss, x_norm, seed), ...] sorted best first."""
    results = []
    for seed in seeds:
        es = cma.CMAEvolutionStrategy(
            [CMA_X0] * len(free), CMA_SIGMA0,
            {"bounds": [0, 1], "seed": seed, "maxiter": CMA_MAXITER,
             "verbose": -9})
        while not es.stop():
            xs = es.ask()
            fs = pool.starmap(cost, [(x, free, fixed, train_idx) for x in xs])
            es.tell(xs, fs)
        results.append((float(es.result.fbest),
                        np.clip(es.result.xbest, 0.0, 1.0), seed))
    return sorted(results, key=lambda r: r[0])


def set_rms_deg(idx, armature, frictionloss, damping, offsets):
    x = []
    for i in idx:
        r = RUNS[i]
        res = run_residual(r, armature, frictionloss, damping,
                           offsets[r["config"]])
        x.append(res)
    return float(np.degrees(np.sqrt(np.mean(np.concatenate(x) ** 2))))


# ---------------------------------------------------------------- main

def main():
    paths = sorted(glob.glob(DATA_GLOB))
    RUNS[:] = [r for r in (load_run(p) for p in paths) if r]
    if not RUNS:
        raise SystemExit("no usable runs found")
    CONFIGS[:] = sorted({r["config"] for r in RUNS})
    MODELS.update({c: make_model(c) for c in CONFIGS})
    DATAS.update({c: mujoco.MjData(MODELS[c]) for c in CONFIGS})
    # Fork AFTER the globals above exist so workers inherit them.
    pool = multiprocessing.get_context("fork").Pool(os.cpu_count())

    off_names = ["offset:" + c for c in CONFIGS]
    all_idx = list(range(len(RUNS)))
    train_idx = [i for i in all_idx if abs(RUNS[i]["angle"]) != 60]
    test_idx = [i for i in all_idx if abs(RUNS[i]["angle"]) == 60]
    print(f"{len(RUNS)} runs ({len(train_idx)} train, {len(test_idx)} test) "
          f"across {CONFIGS}")

    # Variants. (a) is what a CAD-derived robot model contains by default:
    # no armature, no friction — simulated, not fitted.
    variants = {
        "a_baseline": dict(free=[], fixed={"armature": 0.0, "frictionloss": 0.0,
                                           "damping": 0.0}),
        "b_no_armature": dict(free=["frictionloss", "damping"] + off_names,
                              fixed={"armature": 0.0}),
        "c_all_fitted": dict(free=["armature", "frictionloss", "damping"] + off_names,
                             fixed={}),
        "d_armature_0.021": dict(free=["frictionloss", "damping"] + off_names,
                                 fixed={"armature": 0.021}),
    }

    fitted = {}          # name -> (armature, frictionloss, damping, offsets)
    seed_tables = {}     # name -> per-seed results for params.json
    for name, v in variants.items():
        if not v["free"]:
            fitted[name] = unpack(v["free"], v["fixed"], [])
            continue
        print(f"\nfitting {name} ({len(v['free'])} params, seeds {SEEDS})...")
        results = fit_cma(v["free"], v["fixed"], train_idx, pool)
        for loss, x, seed in results:
            vals = dict(zip(v["free"], denorm(x, v["free"])))
            txt = "  ".join(f"{k}={val:+.4f}" for k, val in vals.items())
            print(f"  seed {seed}: train RMS {np.degrees(loss):6.3f}°  {txt}")
        best_loss, best_x, best_seed = results[0]
        print(f"  -> best: seed {best_seed}")
        fitted[name] = unpack(v["free"], v["fixed"], best_x)
        seed_tables[name] = [
            dict(seed=s, train_rms_deg=float(np.degrees(l)),
                 params=dict(zip(v["free"], denorm(x, v["free"]))))
            for l, x, s in results]

    # ------------------------------------------------ variant table
    print(f"\n{'variant':<18} {'armature':>9} {'friction':>9} {'damping':>9} "
          + " ".join(f"{'off:' + c:>12}" for c in CONFIGS)
          + f" {'train RMS°':>10} {'test RMS°':>9}")
    table_rms = {}
    for name, (a, fl, dmp, offs) in fitted.items():
        tr = set_rms_deg(train_idx, a, fl, dmp, offs)
        te = set_rms_deg(test_idx, a, fl, dmp, offs)
        table_rms[name] = dict(train=tr, test=te)
        print(f"{name:<18} {a:9.4f} {fl:9.4f} {dmp:9.4f} "
              + " ".join(f"{offs[c]:12.4f}" for c in CONFIGS)
              + f" {tr:10.3f} {te:9.3f}")

    # ------------------------------------------------ check 1: sign split
    pos_idx = [i for i in all_idx if RUNS[i]["angle"] > 0]
    neg_idx = [i for i in all_idx if RUNS[i]["angle"] < 0]
    v = variants["c_all_fitted"]
    loss, x, _ = fit_cma(v["free"], v["fixed"], pos_idx, pool, seeds=(SEEDS[0],))[0]
    a, fl, dmp, offs = unpack(v["free"], v["fixed"], x)
    print(f"\ncheck 1 — train on positive angles, test on negative:")
    print(f"  armature={a:.4f} friction={fl:.4f} damping={dmp:.4f}  "
          f"train RMS {np.degrees(loss):.3f}°  "
          f"test RMS {set_rms_deg(neg_idx, a, fl, dmp, offs):.3f}°")
    check1 = dict(armature=a, frictionloss=fl, damping=dmp,
                  test_rms_deg=set_rms_deg(neg_idx, a, fl, dmp, offs))

    # ------------------------------------------------ check 2: leave one config out
    print("\ncheck 2 — leave one config out (held-out offset refitted alone, "
          "dynamics frozen):")
    check2 = {}
    for held in CONFIGS:
        tr_idx = [i for i in all_idx if RUNS[i]["config"] != held]
        te_idx = [i for i in all_idx if RUNS[i]["config"] == held]
        free = ["armature", "frictionloss", "damping"] \
            + ["offset:" + c for c in CONFIGS if c != held]
        loss, x, _ = fit_cma(free, {}, tr_idx, pool, seeds=(SEEDS[0],))[0]
        a, fl, dmp, offs = unpack(free, {}, x)
        # The offset is calibration, not dynamics, so the held-out config
        # gets its own offset fitted with everything else frozen.
        res = minimize_scalar(
            lambda off: set_rms_deg(te_idx, a, fl, dmp, {**offs, held: off}),
            bounds=BOUNDS["offset"], method="bounded")
        offs[held] = float(res.x)
        te = set_rms_deg(te_idx, a, fl, dmp, offs)
        print(f"  held out {held:<12} armature={a:.4f} friction={fl:.4f} "
              f"damping={dmp:.4f}  test RMS {te:.3f}°")
        check2[held] = dict(armature=a, frictionloss=fl, damping=dmp,
                            test_rms_deg=te)

    # ------------------------------------------------ check 3: noise floor
    grid = np.arange(FIT_START, FIT_LEN - 0.05, 0.002)
    diffs = []
    for key in sorted({(r["config"], r["angle"]) for r in RUNS}):
        group = [r for r in RUNS if (r["config"], r["angle"]) == key]
        qs = [np.interp(grid, r["t"], r["q"]) for r in group]
        for i in range(len(qs)):
            for j in range(i + 1, len(qs)):
                diffs.append(np.sqrt(np.mean((qs[i] - qs[j]) ** 2)))
    noise = np.degrees(np.array(diffs))
    print(f"\ncheck 3 — repeatability noise floor over {len(diffs)} repeat "
          f"pairs: median {np.median(noise):.3f}°, "
          f"mean {np.mean(noise):.3f}°, max {np.max(noise):.3f}°")

    # ------------------------------------------------ hold torque sanity
    offs_c = fitted["c_all_fitted"][3]
    print("\nhold torque vs gravity torque (Nm, last "
          f"{HOLD_WINDOW} s of hold):")
    for r in RUNS:
        M, l_com, _ = load_properties(r["config"])
        expect = M * G * l_com * np.sin(r["hold_angle"] - offs_c[r["config"]])
        print(f"  {r['config']:<12} {r['name']:<45} "
              f"measured={r['hold_torque']:+7.3f}  gravity={expect:+7.3f}")

    # ------------------------------------------------ output folder
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = os.path.join(RESULTS_ROOT, stamp)
    os.makedirs(out, exist_ok=True)

    try:
        commit = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=HERE, text=True).strip()
    except Exception:
        commit = "unknown"

    with open(os.path.join(out, "params.json"), "w") as f:
        json.dump(dict(
            fitted={name: dict(armature=a, frictionloss=fl, damping=dmp,
                               offsets=offs, **table_rms[name])
                    for name, (a, fl, dmp, offs) in fitted.items()},
            seeds_detail=seed_tables,
            check1_sign_split=check1,
            check2_leave_one_config_out=check2,
            check3_noise_floor_deg=dict(median=float(np.median(noise)),
                                        mean=float(np.mean(noise)),
                                        max=float(np.max(noise))),
            bounds=BOUNDS,
            optimizer=dict(algo="CMA-ES", x0=CMA_X0, sigma0=CMA_SIGMA0,
                           maxiter=CMA_MAXITER, popsize="default",
                           seeds=list(SEEDS), normalised=True),
            train_files=[RUNS[i]["name"] for i in train_idx],
            test_files=[RUNS[i]["name"] for i in test_idx],
            git_commit=commit, timestep=TIMESTEP,
            fit_window=[FIT_START, FIT_LEN]), f, indent=2)

    # summary.csv: per-run RMS for every variant, plus trajectory CSVs in
    # the logged coordinate frame (sim shifted back by the offset).
    with open(os.path.join(out, "summary.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["config", "run", "angle", "split",
                    "rms_a_deg", "rms_b_deg", "rms_c_deg", "rms_d_deg"])
        for i, r in enumerate(RUNS):
            split = "test" if i in test_idx else "train"
            rms_v = [run_rms_deg(r, a, fl, dmp, offs[r["config"]])
                     for a, fl, dmp, offs in fitted.values()]
            w.writerow([r["config"], r["name"], r["angle"], split]
                       + [f"{v:.4f}" for v in rms_v])

    a0, fl0, dmp0, offs0 = fitted["a_baseline"]
    ac, flc, dmpc, offsc = fitted["c_all_fitted"]
    for r in RUNS:
        d = os.path.join(out, "traj", r["config"])
        os.makedirs(d, exist_ok=True)
        base = simulate(r["config"], a0, fl0, dmp0, r["q0"], r["v0"], r["t"])
        off = offsc[r["config"]]
        fit_sim = simulate(r["config"], ac, flc, dmpc,
                           r["q0"] - off, r["v0"], r["t"]) + off
        with open(os.path.join(d, r["name"]), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "measured", "sim_baseline", "sim_fitted"])
            w.writerows(zip((f"{v:.4f}" for v in r["t"]),
                            (f"{v:.6f}" for v in r["q"]),
                            (f"{v:.6f}" for v in base),
                            (f"{v:.6f}" for v in fit_sim)))

    # Plots: one held-out run per config, and the variant bar chart.
    deg = np.degrees
    for cfg in CONFIGS:
        r = next(RUNS[i] for i in test_idx if RUNS[i]["config"] == cfg)
        base = simulate(cfg, a0, fl0, dmp0, r["q0"], r["v0"], r["t"])
        off = offsc[cfg]
        fit_sim = simulate(cfg, ac, flc, dmpc,
                           r["q0"] - off, r["v0"], r["t"]) + off
        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6),
                                       height_ratios=[3, 1])
        ax1.plot(r["t"], deg(r["q"]), label="measured")
        ax1.plot(r["t"], deg(base), ":", label="baseline (a)")
        ax1.plot(r["t"], deg(fit_sim), "--", label="fitted (c)")
        ax1.set_ylabel("angle (deg)")
        ax1.set_title(f"held-out run {r['name']} ({cfg})")
        ax1.legend()
        ax2.plot(r["t"], deg(fit_sim - r["q"]))
        ax2.set_ylabel("residual (deg)")
        ax2.set_xlabel("time since release (s)")
        fig.tight_layout()
        fig.savefig(os.path.join(out, f"fit_{cfg}.png"), dpi=150)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(6, 4))
    ax.bar(list(table_rms), [v["test"] for v in table_rms.values()])
    ax.set_ylabel("test RMS (deg)")
    ax.tick_params(axis="x", rotation=15)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "test_rms.png"), dpi=150)
    plt.close(fig)

    pool.close()
    print(f"\nresults written to {os.path.abspath(out)}")


if __name__ == "__main__":
    main()
