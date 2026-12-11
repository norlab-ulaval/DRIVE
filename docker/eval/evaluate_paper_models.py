#!/usr/bin/env python3
"""Offline re-evaluation of the DRIVE paper (ICRA 2024) motion models on the published DRIVE datasets.

Replication helper (not upstream). Uses the authors' slip-based Bayesian linear regression (BLR) code from the
`DRIVE-article` tag (model_training/model_trainers/blr_slip_trainer.py, models/learning/blr_slip.py) and the six
post-processed dataframes linked from the Norlab wiki (DRIVE-datasets page).

Protocol (paper Sec. IV): each dataset is split into two halves (training / evaluation). Models predict the
2-s (40 x 20 Hz) motion of every evaluation window from its initial ICP pose; the error is the multi-step RMSE
of Eq. (8): translational (Sigma = diag(1,1,0)) and rotational (Sigma = diag(0,0,1)).
Models compared (paper Fig. 6, without the acceleration BLR which is not in the repository):
  naive       manufacturer ideal diff-drive on the commanded wheel speeds (r, b from the article configs)
  powertrain  ideal diff-drive on the powertrain-model wheel speeds (columns idd_vel_* of the dataframe)
  slip_blr    powertrain body velocity minus the slip predicted by the slip-based BLR trained on the training half
Convergence (paper Fig. 7): slip BLR trained on the first t seconds of DRIVE driving (6-s calibration steps).
"""
import argparse
import sys

import numpy as np
import pandas as pd

from model_training.model_trainers.blr_slip_trainer import SlipBLRTrainer

RATE = 20.0
DT = 1.0 / RATE
H = 40
# Manufacturer / config wheel radius and track width from the DRIVE-article config/*.yaml
ROBOTS = {
    "husky": (0.165, 0.55),  # config/husky.config.yaml
    "hd2": (0.1115, 0.52),  # config/marmotte_validate.config.yaml (Norlab's HD2 "marmotte")
    "warthog": (0.3, 1.08),  # config/_warthog.config.yaml
}
DATASETS = ["husky_tile", "husky_snow", "hd2_tile", "hd2_snow", "warthog_gravel", "warthog_ice"]


def cols(df, prefix):
    return df[[f"{prefix}_{i}" for i in range(H)]].to_numpy(dtype=float)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def integrate(vx, vy, w, x0, y0, yaw0):
    """Integrate body velocities (n, H) from the initial pose; returns x, y, yaw (n, H)."""
    n = vx.shape[0]
    x = np.zeros((n, H))
    y = np.zeros((n, H))
    yaw = np.zeros((n, H))
    x[:, 0], y[:, 0], yaw[:, 0] = x0, y0, yaw0
    for j in range(H - 1):
        c, s = np.cos(yaw[:, j]), np.sin(yaw[:, j])
        x[:, j + 1] = x[:, j] + (c * vx[:, j] - s * vy[:, j]) * DT
        y[:, j + 1] = y[:, j] + (s * vx[:, j] + c * vy[:, j]) * DT
        yaw[:, j + 1] = yaw[:, j] + w[:, j] * DT
    return x, y, yaw


def mrmse(pred, gt):
    x, y, yaw = pred
    gx, gy, gyaw = gt
    trans = np.mean(np.sqrt((x - gx) ** 2 + (y - gy) ** 2), axis=1)
    rot = np.mean(np.abs(wrap(yaw - gyaw)), axis=1)
    return trans, rot


def train_blr(train_df, r, b):
    trainer = SlipBLRTrainer(train_df, r, b, RATE)
    return trainer.train_blr_model()


def predict_blr(model, ev):
    ix, iy, iw = cols(ev, "idd_vel_x"), cols(ev, "idd_vel_y"), cols(ev, "idd_vel_yaw")
    sx, sy, sw = np.zeros_like(ix), np.zeros_like(ix), np.zeros_like(ix)
    for k in range(ix.shape[0]):
        body = np.column_stack((ix[k], iy[k], iw[k]))
        mx, _, my, _, mw, _ = model.predict_slip_from_body_vels(body)
        sx[k], sy[k], sw[k] = np.ravel(mx), np.ravel(my), np.ravel(mw)
    return ix - sx, iy - sy, iw - sw


def evaluate(name, df):
    robot = name.split("_")[0]
    r, b = ROBOTS[robot]
    df = df.dropna(subset=[f"icp_x_{H-1}", f"idd_vel_x_{H-1}"]).reset_index(drop=True)
    half = len(df) // 2
    train, ev = df.iloc[:half].reset_index(drop=True), df.iloc[half:].reset_index(drop=True)
    gt = (cols(ev, "icp_x"), cols(ev, "icp_y"), np.unwrap(cols(ev, "icp_yaw"), axis=1))
    x0, y0, yaw0 = gt[0][:, 0], gt[1][:, 0], gt[2][:, 0]

    res = {}
    # naive: manufacturer IDD on commanded wheel speeds
    L, R = cols(ev, "cmd_left"), cols(ev, "cmd_right")
    res["naive"] = mrmse(integrate(r * (L + R) / 2, 0 * L, r * (R - L) / b, x0, y0, yaw0), gt)
    # powertrain-aware IDD (dataframe idd_vel_*)
    res["powertrain"] = mrmse(
        integrate(cols(ev, "idd_vel_x"), cols(ev, "idd_vel_y"), cols(ev, "idd_vel_yaw"), x0, y0, yaw0), gt
    )
    # slip BLR trained on the whole training half
    model = train_blr(train, r, b)
    res["slip_blr"] = mrmse(integrate(*predict_blr(model, ev), x0, y0, yaw0), gt)

    print(f"\n=== {name}: {len(df)} windows of 2 s ({len(train)} train / {len(ev)} eval), r={r} b={b}")
    print(f"  {'model':<11} {'trans median [m]':>17} {'rot median [rad]':>17}")
    for k, (t, ro) in res.items():
        print(f"  {k:<11} {np.median(t):17.3f} {np.median(ro):17.3f}")
    w = model.body_yaw_slip_blr.weights.ravel()
    print(
        f"  slip BLR weights: x={model.body_x_slip_blr.weights.ravel()[0]:.3f} "
        f"y={model.body_y_slip_blr.weights.ravel()[0]:.3f} yaw=[{w[0]:.3f}, {w[1]:.3f}, {w[2]:.3f}]"
    )

    # convergence vs training driving time (6-s calibration steps = 3 windows of 2 s)
    steps = train["calib_step"].to_numpy()
    uniq = np.unique(steps)
    conv = []
    for n_steps in [1, 2, 3, 4, 5, 6, 8, 10, 13, 16, 20, 25, 30, 40, 50, 60, 80, 100]:
        if n_steps > len(uniq):
            break
        sub = train[np.isin(steps, uniq[:n_steps])]
        if sub["steady_state_mask"].astype(bool).sum() == 0:
            continue
        m = train_blr(sub.reset_index(drop=True), r, b)
        t, ro = mrmse(integrate(*predict_blr(m, ev), x0, y0, yaw0), gt)
        conv.append((n_steps * 6, np.median(t), np.median(ro)))
    if not conv or conv[-1][0] != len(uniq) * 6:
        conv.append((len(uniq) * 6, np.median(res["slip_blr"][0]), np.median(res["slip_blr"][1])))
    print("  convergence (training time [s]: trans / rot median):")
    print("   " + "  ".join(f"{s:.0f}s:{t:.3f}/{ro:.3f}" for s, t, ro in conv))
    full_t, full_r = conv[-1][1], conv[-1][2]
    conv_t = next((s for s, t, ro in conv if abs(t - full_t) <= 0.05 * full_t + 0.01 and abs(ro - full_r) <= 0.05 * full_r + 0.01), None)
    print(f"  converged (within 5% + 0.01 of the full-half model) after {conv_t} s of training driving")
    # paper criterion: error gradient w.r.t. training time below 0.01 m/s and 0.01 rad/s from then on
    grad_t = None
    for i in range(len(conv) - 1):
        ok = all(
            abs(conv[k + 1][1] - conv[k][1]) / max(conv[k + 1][0] - conv[k][0], 1e-9) < 0.01
            and abs(conv[k + 1][2] - conv[k][2]) / max(conv[k + 1][0] - conv[k][0], 1e-9) < 0.01
            for k in range(i, len(conv) - 1)
        )
        if ok:
            grad_t = conv[i][0]
            break
    print(f"  converged (paper criterion: |d error / d time| < 0.01 per s) after {grad_t} s of training driving")
    return res, (conv_t, grad_t)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="/data")
    args = ap.parse_args()
    all_res = {}
    conv_times = {}
    for name in DATASETS:
        df = pd.read_pickle(f"{args.data}/{name}_dataframe.pkl")
        all_res[name], conv_times[name] = evaluate(name, df)

    print("\n=== All datasets (medians over all evaluation windows)")
    agg = {k: (np.concatenate([all_res[n][k][0] for n in DATASETS]), np.concatenate([all_res[n][k][1] for n in DATASETS])) for k in ["naive", "powertrain", "slip_blr"]}
    for k, (t, ro) in agg.items():
        print(f"  {k:<11} trans {np.median(t):.3f} m  rot {np.median(ro):.3f} rad")
    nt, nr = np.median(agg["naive"][0]), np.median(agg["naive"][1])
    pt, pr = np.median(agg["powertrain"][0]), np.median(agg["powertrain"][1])
    st, sr = np.median(agg["slip_blr"][0]), np.median(agg["slip_blr"][1])
    print(f"  naive -> powertrain: trans {100*(nt-pt)/nt:+.0f}% decrease, rot {100*(nr-pr)/nr:+.0f}% decrease (paper: 34% / 38%)")
    print(f"  powertrain -> slip BLR: trans {100*(pt-st)/pt:+.0f}% decrease, rot {100*(pr-sr)/pr:+.0f}% decrease")
    print(f"  convergence times [s] (5% rule, gradient rule): {conv_times} (paper Fig. 7: <= 46 s, gradient rule)")
    better = sum(np.median(all_res[n]["slip_blr"][0]) <= np.median(all_res[n]["naive"][0]) and np.median(all_res[n]["slip_blr"][1]) <= np.median(all_res[n]["naive"][1]) for n in DATASETS)
    print(f"  slip BLR beats naive in both translation and rotation on {better}/{len(DATASETS)} datasets")
    ok = better >= 5 and st < nt and sr < nr
    print(f"[demo] Part A (eval) RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
