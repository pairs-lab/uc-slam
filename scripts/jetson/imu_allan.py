#!/usr/bin/env python3
"""IMU noise values from a still recording: Allan deviation of the united D455 IMU topic.

Record the IMU with the camera still for 15 to 24 h (runUAV.md 12.3), then on the Jetson

    source ~/ucslam_ws/ucslam_env.sh
    python3 scripts/jetson/imu_allan.py --bag ~/ucslam_bags/imu_allan/d455_stereo_<time> --out-dir ~/kalibr/allan

Method of IEEE Std 952 and the Kalibr wiki (IMU Noise Model). sigma(tau) is the overlapping Allan deviation of each
axis on log-spaced cluster times tau.

    white noise N    line of slope -1/2 through the short-tau part, read at tau = 1 s   (noise density)
    random walk K    line of slope +1/2 through the long-tau part, read at tau = 3 s    (bias random walk)
    bias instability minimum of sigma / 0.664 (printed only)

When the curve has no +1/2 part (short recording, or the bias wanders slower than the recording), K is given as an
upper bound, the smallest sigma(tau) * sqrt(3 / tau) over the reliable taus. The units are those of Kalibr imu.yaml
and of the UC-SLAM settings (IMU.NoiseGyro rad/s/sqrt(Hz), IMU.GyroWalk rad/s^2/sqrt(Hz), IMU.NoiseAcc
m/s^2/sqrt(Hz), IMU.AccWalk m/s^3/sqrt(Hz)). The printed make_d455_settings.py flags take the largest axis and
multiply the white noise by --flight-scale for propeller vibration.
"""

from __future__ import annotations

import argparse
import csv
import os
import sys

import numpy as np

AXES = ("x", "y", "z")
TAU_MIN = 0.05   # s, below this the low-pass filter of the IMU bends the curve


def read_bag(uri: str, topic: str):
    """Stamps [s], gyro [rad/s] and accel [m/s^2] arrays of the IMU topic."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id=""), rosbag2_py.ConverterOptions("", ""))
    n = 0
    for info in reader.get_metadata().topics_with_message_count:
        if info.topic_metadata.name == topic:
            n = info.message_count
    if n == 0:
        raise SystemExit(f"{uri} has no message on {topic}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    t = np.empty(n)
    g = np.empty((n, 3))
    a = np.empty((n, 3))
    i = 0
    while reader.has_next() and i < n:
        _, data, _ = reader.read_next()
        m = deserialize_message(data, Imu)
        t[i] = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        g[i] = (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
        a[i] = (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)
        i += 1
        if i % 2_000_000 == 0:
            print(f"  read {i} of {n} messages", flush=True)
    return t[:i], g[:i], a[:i]


def allan(x: np.ndarray, dt: float, n_tau: int = 120):
    """Overlapping Allan deviation of each column of x (rate samples at interval dt). Returns tau, sigma, clusters."""
    n = len(x)
    # The mean is removed first so that the cumulative sum stays small (the Allan variance ignores a constant).
    theta = np.vstack([np.zeros((1, x.shape[1])), np.cumsum(x - x.mean(axis=0), axis=0) * dt])
    ms = np.unique(np.round(np.logspace(0, np.log10(max(1, (n - 1) // 9)), n_tau)).astype(int))
    sig = np.empty((len(ms), x.shape[1]))
    for j, m in enumerate(ms):
        d = theta[2 * m:] - 2.0 * theta[m:-m] + theta[:-2 * m]
        sig[j] = np.sqrt(np.mean(d * d, axis=0)) / (np.sqrt(2.0) * m * dt)
    return ms * dt, sig, n // ms


def fit_axis(tau: np.ndarray, s: np.ndarray, clusters: np.ndarray):
    """N, K (fit or bound), bias instability and the tau ranges used, for one axis."""
    ok = (tau >= TAU_MIN) & (clusters >= 10)   # at least 10 independent clusters
    lt, ls = np.log10(tau[ok]), np.log10(s[ok])
    slope = np.gradient(ls, lt)
    white = (np.abs(slope + 0.5) < 0.15) & (tau[ok] <= 10.0)
    if white.sum() >= 3:
        n_val = float(np.median(s[ok][white] * np.sqrt(tau[ok][white])))
        n_rng = (float(tau[ok][white].min()), float(tau[ok][white].max()))
    else:   # no clear -1/2 part: sigma at tau = 1 s
        n_val = float(10 ** np.interp(0.0, lt, ls)) if lt.min() <= 0.0 <= lt.max() else float("nan")
        n_rng = None
    walk = (np.abs(slope - 0.5) < 0.15) & (tau[ok] >= 10.0)
    if walk.sum() >= 3:
        k_val = float(np.median(s[ok][walk] * np.sqrt(3.0 / tau[ok][walk])))
        k_rng, k_kind = (float(tau[ok][walk].min()), float(tau[ok][walk].max())), "fit"
    else:
        k_val, k_rng, k_kind = float(np.min(s[ok] * np.sqrt(3.0 / tau[ok]))), None, "upper bound"
    return {"N": n_val, "N_tau": n_rng, "K": k_val, "K_tau": k_rng, "K_kind": k_kind,
            "B": float(s[ok].min() / 0.664), "B_tau": float(tau[ok][np.argmin(s[ok])])}


def analyse(t: np.ndarray, g: np.ndarray, a: np.ndarray, skip_s: float, out_dir: str | None, flight_scale: float):
    d = np.diff(t)
    dt = float(np.median(d))
    print(f"{len(t)} samples over {(t[-1] - t[0]) / 3600:.2f} h, median interval {1e3 * dt:.3f} ms, "
          f"{int((d > 1.5 * dt).sum())} gaps (missing {np.clip(np.round(d / dt) - 1, 0, None).sum():.0f} samples), "
          f"{int((d <= 0).sum())} non-increasing stamps")
    keep = t - t[0] >= skip_s
    t, g, a = t[keep], g[keep], a[keep]
    print(f"used {len(t)} samples, {(t[-1] - t[0]) / 3600:.2f} h after skipping the first {skip_s / 60:.0f} min")
    print(f"mean gyro {np.array2string(g.mean(0), precision=6)} rad/s, mean accel "
          f"{np.array2string(a.mean(0), precision=4)} m/s^2 (norm {np.linalg.norm(a.mean(0)):.4f})")
    res = {}
    curves = {}
    for name, x, unit in (("gyro", g, "rad/s"), ("accel", a, "m/s^2")):
        tau, sig, cl = allan(x, dt)
        curves[name] = (tau, sig, cl)
        res[name] = [fit_axis(tau, sig[:, k], cl) for k in range(3)]
        for ax, r in zip(AXES, res[name]):
            nr = f"tau {r['N_tau'][0]:.2f}-{r['N_tau'][1]:.2f} s" if r["N_tau"] else "read at tau 1 s"
            kr = f"tau {r['K_tau'][0]:.0f}-{r['K_tau'][1]:.0f} s" if r["K_tau"] else "no +1/2 slope"
            print(f"{name} {ax}: N {r['N']:.3e} ({nr}), K {r['K']:.3e} {r['K_kind']} ({kr}), "
                  f"bias instability {r['B']:.3e} {unit} at tau {r['B_tau']:.0f} s")
    big = {k: max(r["N"] for r in res[k]) for k in res}
    walk = {k: max(r["K"] for r in res[k]) for k in res}
    bound = {k: any(r["K_kind"] != "fit" for r in res[k]) for k in res}
    print("\nKalibr imu.yaml (largest axis, measured on the bench, no inflation)")
    print(f"accelerometer_noise_density: {big['accel']:.3e}   # m/s^2/sqrt(Hz)")
    print(f"accelerometer_random_walk: {walk['accel']:.3e}     # m/s^3/sqrt(Hz){' upper bound' if bound['accel'] else ''}")
    print(f"gyroscope_noise_density: {big['gyro']:.3e}       # rad/s/sqrt(Hz)")
    print(f"gyroscope_random_walk: {walk['gyro']:.3e}         # rad/s^2/sqrt(Hz){' upper bound' if bound['gyro'] else ''}")
    print(f"\nmake_d455_settings.py flags, white noise x {flight_scale:g} for propeller vibration")
    print(f"--noise-gyro {flight_scale * big['gyro']:.3e} --noise-acc {flight_scale * big['accel']:.3e} "
          f"--gyro-walk {walk['gyro']:.3e} --acc-walk {walk['accel']:.3e}")
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        path = os.path.join(out_dir, "allan_deviation.csv")
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["tau_s", "clusters"] + [f"{n}_{ax}" for n in curves for ax in AXES])
            tau, _, cl = curves["gyro"]
            for j in range(len(tau)):
                w.writerow([f"{tau[j]:.6g}", int(cl[j])] + [f"{curves[n][1][j, k]:.6e}" for n in curves for k in range(3)])
        print(f"wrote {path}")
        plot(curves, res, os.path.join(out_dir, "allan_deviation.png"))
    return res


def plot(curves, res, path: str) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib missing, no plot")
        return
    fig, axs = plt.subplots(1, 2, figsize=(10, 4))
    for axp, name, unit in ((axs[0], "gyro", "rad/s"), (axs[1], "accel", "m/s$^2$")):
        tau, sig, _ = curves[name]
        for k, (ax, c) in enumerate(zip(AXES, ("#1b6ca8", "#e07b00", "#6a3d9a"))):
            axp.loglog(tau, sig[:, k], color=c, lw=1.5, label=ax)
            r = res[name][k]
            axp.loglog(tau, r["N"] / np.sqrt(tau), color=c, lw=0.8, ls="--")
            axp.loglog(tau, r["K"] * np.sqrt(tau / 3.0), color=c, lw=0.8, ls=":")
        axp.set_ylim(sig.min() / 3, sig.max() * 3)
        axp.set_xlabel("tau [s]")
        axp.set_ylabel(f"Allan deviation [{unit}]")
        axp.set_title(name)
        axp.grid(True, which="both", lw=0.3)
        axp.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"wrote {path}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, help="ROS 2 bag folder of the still recording")
    ap.add_argument("--topic", default="/camera/camera/imu")
    ap.add_argument("--skip-min", type=float, default=30.0, help="minutes dropped at the start (warm-up)")
    ap.add_argument("--out-dir", help="folder for allan_deviation.csv and .png")
    ap.add_argument("--flight-scale", type=float, default=3.0, help="factor on the white noise in the printed flags")
    a = ap.parse_args(argv)
    t, g, acc = read_bag(a.bag, a.topic)
    if (t[-1] - t[0]) <= a.skip_min * 60 + 60:
        raise SystemExit(f"the recording lasts {(t[-1] - t[0]) / 60:.1f} min, shorter than --skip-min + 1 min")
    analyse(t, g, acc, a.skip_min * 60, a.out_dir, a.flight_scale)
    return 0


if __name__ == "__main__":
    sys.exit(main())
