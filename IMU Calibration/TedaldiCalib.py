#!/usr/bin/env python3
"""Tedaldi IMU calibration. Static detector, accelerometer and gyro fits.

Usage:  python tedaldi_calib.py                 live from the serial port
        python tedaldi_calib.py calib_log.csv   analyse a saved log
CSV:    t_us, ax, ay, az, gx, gy, gz, temp_C   (raw counts, header optional)
"""
import json
import sys
import time
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.optimize import least_squares

T_INIT = 50.0        # s, initial static period (from Allan variance)
T_WIN = 2.0          # s, variance window (t_w in the paper)
PORT = "COM8"
BAUD = 115200
HOLD = 2.0           # s, extra hold after STATIC before a pose is recorded
MIN_ANGLE = 15.0     # deg, closer than this to a saved pose = duplicate
TARGET = 20          # unique poses wanted
K = 6                # threshold multiplier, to be tuned later (1..10)
MIN_STATIC = 1.0     # s, ignore shorter static intervals
G_LOCAL = 9.794      # m/s^2, local gravity
ACC_LSB_PER_G = 4096.0
GYRO_LSB_PER_DPS = 65.5
# gyro bias change, deg/s per deg C, x y z (from the overnight static run)
GYRO_TEMP_COEF = np.array([0.00756, -0.01897, 0.04059])
# per-sample accel noise std in counts, from the static runs
NOISE_STD = np.array([5.9, 5.9, 9.3])

COLS = ["t_us", "ax", "ay", "az", "gx", "gy", "gz", "temp"]


def load(path):
    df = pd.read_csv(path, header=None, names=COLS, on_bad_lines="skip", dtype=str)
    df = df.apply(pd.to_numeric, errors="coerce").dropna().reset_index(drop=True)
    dt = np.diff(df["t_us"].to_numpy(np.int64)) % (2 ** 32)   # micros() wrap
    t = np.r_[0, np.cumsum(dt)] / 1e6
    fs = (len(t) - 1) / t[-1]
    gaps = int((dt > 1.5 * np.median(dt)).sum())
    print(f"{len(t)} samples, {t[-1]:.1f} s, {fs:.2f} Hz, {gaps} gaps")
    return df, t, fs


def static_detector(acc, t, fs, k=K):
    """Return (static flag per sample, variance magnitude, threshold)."""
    init = acc[t <= T_INIT]
    if t[-1] <= T_INIT:
        sys.exit("Log is shorter than T_INIT")
    var_init = init.var(axis=0)
    ratio = np.sqrt(var_init) / NOISE_STD
    if (ratio > 1.5).any():
        print(f"WARNING: initial period looks disturbed, std/expected = {ratio.round(2)}")

    win = int(round(T_WIN * fs)) | 1                          # odd, centred
    var = pd.DataFrame(acc).rolling(win, center=True).var(ddof=0).to_numpy()
    varsigma = np.linalg.norm(var, axis=1)
    # paper: static if varsigma^2 < k * varsigma_init^2
    threshold = np.sqrt(k) * np.linalg.norm(var_init)
    return varsigma < threshold, varsigma, threshold     # NaN edges -> False


def intervals(flag, fs):
    """(start, end) sample indices of static runs, end exclusive."""
    edges = np.flatnonzero(np.diff(np.r_[0, flag.astype(np.int8), 0]))
    return [(s, e) for s, e in zip(edges[::2], edges[1::2])
            if (e - s) / fs >= MIN_STATIC]


def apply_acc(theta, raw):
    """Paper Eq. 9: a = T K (raw + b), raw in counts, result in m/s^2."""
    ayz, azy, azx = theta[:3]
    T = np.array([[1, -ayz, azy], [0, 1, -azx], [0, 0, 1]])
    return ((raw + theta[6:9]) * theta[3:6]) @ T.T


def acc_residual(theta, means):
    return G_LOCAL ** 2 - (apply_acc(theta, means) ** 2).sum(axis=1)


def merge_repeats(acc, found):
    """One mean per pose: join consecutive intervals within 1 deg of each other."""
    poses = []                              # [start, end, sum, count]
    for s, e in found:
        total, n = acc[s:e].sum(axis=0), e - s
        if poses:
            cos = unit([total / n]) @ unit([poses[-1][2] / poses[-1][3]])
            if cos > np.cos(np.radians(1.0)):
                poses[-1][1:] = [e, poses[-1][2] + total, poses[-1][3] + n]
                continue
        poses.append([s, e, total, n])
    means = np.array([p[2] / p[3] for p in poses])
    return [(p[0], p[1]) for p in poses], [p[3] for p in poses], means


def calibrate_acc(acc, t, fs):
    """Try k = 1..10. Lowest RMS residual wins, but only among k values that
    keep at least 90% of the largest pose count (a strict k drops good poses)."""
    nominal = G_LOCAL / ACC_LSB_PER_G
    x0 = np.r_[0, 0, 0, nominal, nominal, nominal, 0, 0, 0]
    x_scale = np.r_[0.01, 0.01, 0.01, [nominal * 0.01] * 3, 100, 100, 100]
    fits = []
    for k in range(1, 11):
        flag, _, _ = static_detector(acc, t, fs, k)
        found, sizes, means = merge_repeats(acc, intervals(flag, fs))
        if len(found) < 9:
            continue
        sol = least_squares(acc_residual, x0, args=(means,), method="lm",
                            x_scale=x_scale)
        # |a|^2 - g^2 ~ 2 g (|a| - g), so this is the RMS magnitude error
        rms = np.sqrt(np.mean(sol.fun ** 2)) / (2 * G_LOCAL)
        print(f"k = {k:2d}: {len(found):2d} poses, RMS error {rms * 1000:.2f} mm/s^2")
        fits.append(dict(k=k, rms=rms, sol=sol, means=means, found=found,
                         sizes=sizes))
    if not fits:
        sys.exit("Fewer than 9 static poses: cannot fit")
    most = max(len(f["found"]) for f in fits)
    return min((f for f in fits if len(f["found"]) >= 0.9 * most),
               key=lambda f: f["rms"])


def gyro_matrix(theta):
    """Paper Eq. 3 and 7: M = T K, rad/s per count."""
    yz, zy, xz, zx, xy, yx = theta[:6]
    T = np.array([[1, -yz, zy], [xz, 1, -zx], [-xy, yx, 1]])
    return T * theta[6:9]                    # scales multiply the columns


def qmul(a, b):
    w1, x1, y1, z1 = a.T
    w2, x2, y2, z2 = b.T
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], axis=1)


def rotation(w, dt):
    """RK4 (normalised) attitude change over one segment; w in rad/s."""
    h = dt[:, None]
    z = np.zeros((len(dt), 1))
    w0, w1 = np.hstack([z, w[:-1]]), np.hstack([z, w[1:]])
    wm = 0.5 * (w0 + w1)
    q0 = np.zeros((len(dt), 4))
    q0[:, 0] = 1
    k1 = 0.5 * qmul(q0, w0)
    k2 = 0.5 * qmul(q0 + 0.5 * h * k1, wm)
    k3 = 0.5 * qmul(q0 + 0.5 * h * k2, wm)
    k4 = 0.5 * qmul(q0 + h * k3, w1)
    q = q0 + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    # the ODE is linear, so the steps can be multiplied together pairwise
    while len(q) > 1:
        if len(q) % 2:
            q = np.vstack([q, [1, 0, 0, 0]])
        q = qmul(q[::2], q[1::2])
    qw, x, y, zz = q[0] / np.linalg.norm(q[0])
    return np.array([
        [1 - 2 * (y * y + zz * zz), 2 * (x * y - qw * zz), 2 * (x * zz + qw * y)],
        [2 * (x * y + qw * zz), 1 - 2 * (x * x + zz * zz), 2 * (y * zz - qw * x)],
        [2 * (x * zz - qw * y), 2 * (y * zz + qw * x), 1 - 2 * (x * x + y * y)]])


def gyro_residual(theta, segs):
    """u_a,k - u_g,k for every pair of consecutive static intervals (Eq. 13)."""
    M = gyro_matrix(theta)
    return np.concatenate([u1 - rotation(w @ M.T, dt).T @ u0
                           for w, dt, u0, u1 in segs])


def angle_errors(res):
    return np.degrees(2 * np.arcsin(np.linalg.norm(res.reshape(-1, 3), axis=1) / 2))


def calibrate_gyro(gyro, temp, acc, t, fs, k, theta_acc):
    bias = gyro[t <= T_INIT].mean(axis=0)            # counts
    t_ref = temp[t <= T_INIT].mean()
    drift = GYRO_TEMP_COEF * GYRO_LSB_PER_DPS * (temp[:, None] - t_ref)
    flag, _, _ = static_detector(acc, t, fs, k)
    found = intervals(flag, fs)
    u = [unit(apply_acc(theta_acc, acc[s:e])) for s, e in found]
    segs, clipped = [], []
    for i in range(1, len(found)):
        a, b = found[i - 1][1] - 1, found[i][0]      # end of one, start of next
        if np.abs(gyro[a:b + 1]).max() >= 32700:       # integration is wrong
            clipped.append(round(float(t[a]), 1))
            continue
        segs.append((gyro[a:b + 1] - bias - drift[a:b + 1], np.diff(t[a:b + 1]), u[i - 1], u[i]))

    nom = np.radians(1 / GYRO_LSB_PER_DPS)
    x0 = np.r_[np.zeros(6), nom, nom, nom]
    x_scale = np.r_[[0.01] * 6, [nom * 0.01] * 3]
    fit = lambda sg: least_squares(gyro_residual, x0, args=(sg,), method="lm",
                                   x_scale=x_scale)
    sol = fit(segs)

    before = angle_errors(gyro_residual(x0, segs))
    after = angle_errors(sol.fun)
    # held-out check: fit on every other rotation, test on the rest
    held = np.concatenate([
        angle_errors(gyro_residual(fit(segs[i::2]).x, segs[1 - i::2]))
        for i in (0, 1)])

    sd = np.sqrt(np.diag(np.linalg.pinv(sol.jac.T @ sol.jac))
                 * (sol.fun ** 2).sum() / max(len(sol.fun) - 9, 1))
    rms = lambda e: np.sqrt(np.mean(e ** 2))
    print(f"\nGYRO: {len(segs)} rotations")
    print(f"RMS angle error: {rms(before):.3f} -> {rms(after):.3f} deg "
          f"(held-out {rms(held):.3f}, worst {after.max():.2f})")
    print(f"bias (deg/s):             {(bias / GYRO_LSB_PER_DPS).round(4)}")
    print(f"scale vs nominal x, y, z: {(sol.x[6:] / nom).round(5)} +/- "
          f"{(sd[6:] / nom).round(5)}")
    print(f"gamma yz, zy, xz, zx, xy, yx (rad): {sol.x[:6].round(5)}")
    print(f"  +/- {sd[:6].round(5)}")
    print(f"rotations dropped for clipping (> 500 deg/s), at t = {clipped} s")
    return bias, t_ref, sol.x


def unit(v):
    v = np.mean(v, axis=0)
    return v / np.linalg.norm(v)


def live():
    """Read the Teensy, log raw lines, print STATIC / MOVING. Ctrl+C to stop."""
    import serial                                       # pip install pyserial

    name = time.strftime("calib_%Y%m%d_%H%M%S.csv")
    n_win = None
    window, init_t, init_acc = deque(), [], []
    limit = state = None
    dirs, since, checked = [], 0, True
    last_t, count, gaps = None, 0, 0
    with serial.Serial(PORT, BAUD, timeout=0.1) as ser, open(name, "w") as log:
        ser.reset_input_buffer()
        buf, first = b"", True
        print(f"Logging to {name}. Keep the IMU still for {T_INIT:.0f} s.")
        try:
            while True:
                buf += ser.read(max(1, ser.in_waiting))
                *lines, buf = buf.split(b"\n")
                for line in lines:
                    if first:                           # may be partial
                        first = False
                        continue
                    text = line.decode(errors="ignore").strip()
                    try:
                        v = [float(x) for x in text.split(",")]
                    except ValueError:
                        continue
                    if len(v) != 8:
                        continue
                    log.write(text + "\n")
                    t_us, acc = int(v[0]), v[1:4]
                    step = 0 if last_t is None else (t_us - last_t) % (2 ** 32)
                    last_t = t_us
                    gaps += step > 7500
                    count += 1

                    if limit is None:                   # initialisation
                        init_t.append(step / 1e6)
                        init_acc.append(acc)
                        elapsed = sum(init_t[1:]) if count % 200 == 0 else 0
                        if count % 2000 == 0:
                            print(f"  init {elapsed:.0f} s")
                        if elapsed >= T_INIT:
                            var = np.var(init_acc, axis=0)
                            ratio = np.sqrt(var) / NOISE_STD
                            if (ratio > 1.5).any():
                                print(f"Disturbed (std ratio {ratio.round(2)}), "
                                      "restarting init")
                                init_t, init_acc, count = [], [], 0
                                log.seek(0)
                                log.truncate()
                                continue
                            limit = np.sqrt(K) * np.linalg.norm(var)
                            n_win = int(round(T_WIN * (len(init_t) - 1) / sum(init_t[1:])))
                            window = deque(init_acc[-n_win:], maxlen=n_win)
                            dirs, state, checked = [unit(init_acc)], True, True
                            print(f"Init done. Pose 1/{TARGET} recorded. Start rotating.")
                        continue

                    window.append(acc)
                    if count % 20:                      # evaluate at 10 Hz
                        continue
                    static = np.linalg.norm(np.var(window, axis=0)) < limit
                    if static != state:
                        state, since, checked = static, count, False
                        print("STATIC, keep holding..." if static else "MOVING")
                    hold_samples = HOLD * n_win / T_WIN
                    if static and not checked and count - since >= hold_samples:
                        checked = True
                        d = unit(window)
                        ang = np.degrees(np.arccos(np.clip(np.array(dirs) @ d, -1, 1)))
                        j = int(ang.argmin())
                        if ang[j] < MIN_ANGLE:
                            print(f"  DUPLICATE of pose {j + 1} ({ang[j]:.0f} deg), "
                                  f"not counted. Unique: {len(dirs)}/{TARGET}")
                        else:
                            dirs.append(d)
                            print(f"  NEW pose recorded ({ang[j]:.0f} deg from nearest). "
                                  f"Unique: {len(dirs)}/{TARGET}. Move on.")
        except KeyboardInterrupt:
            print(f"\nStopped. {len(dirs)} unique poses, {gaps} gaps. Saved {name}")


def main():
    if len(sys.argv) < 2:
        live()
        return
    df, t, fs = load(sys.argv[1])
    acc = df[["ax", "ay", "az"]].to_numpy(float)

    best = calibrate_acc(acc, t, fs)
    flag, varsigma, threshold = static_detector(acc, t, fs, best["k"])
    found, theta, means = best["found"], best["sol"].x, best["means"]

    print(f"\nSelected k = {best['k']}, {len(found)} static poses")
    before = np.linalg.norm(means * G_LOCAL / ACC_LSB_PER_G, axis=1) - G_LOCAL
    after = np.linalg.norm(apply_acc(theta, means), axis=1) - G_LOCAL
    for i, (st, e) in enumerate(found):
        print(f"{i:3d}: {t[st]:7.1f} s  ({best["sizes"][i] / fs:5.1f} s)  error "
              f"before {before[i] * 1000:7.1f}  after {after[i] * 1000:6.1f} mm/s^2")

    # 1-sigma uncertainty of the fitted parameters
    J = best["sol"].jac
    dof = max(len(found) - len(theta), 1)
    cov = np.linalg.pinv(J.T @ J) * (best["sol"].fun ** 2).sum() / dof
    sd = np.sqrt(np.diag(cov))
    scale = theta[3:6] * ACC_LSB_PER_G / G_LOCAL
    mg = 1000 / ACC_LSB_PER_G
    print(f"\nRMS error: {np.sqrt(np.mean(before ** 2)) * 1000:.1f} -> "
          f"{np.sqrt(np.mean(after ** 2)) * 1000:.2f} mm/s^2")
    print(f"misalignment (rad) yz, zy, zx: {theta[:3].round(5)} +/- {sd[:3].round(5)}")
    print(f"scale vs nominal x, y, z:      {scale.round(5)} +/- "
          f"{(sd[3:6] * ACC_LSB_PER_G / G_LOCAL).round(5)}")
    print(f"b, added to raw (counts):      {theta[6:9].round(2)} +/- {sd[6:9].round(2)}")
    print(f"sensor bias = -b (mg):         {(-theta[6:9] * mg).round(2)}")
    temp = df["temp"]
    print(f"temperature {temp.min():.2f} to {temp.max():.2f} C")

    with open("imu_calib.json", "w") as f:
        gyro = df[["gx", "gy", "gz"]].to_numpy(float)
        bias, t_ref, tg = calibrate_gyro(gyro, df["temp"].to_numpy(float), acc, t, fs, best["k"], theta)
        json.dump({"gyro_bias_counts": bias.tolist(),
                   "gyro_bias_ref_temp_C": float(t_ref),
                   "gyro_temp_coef_dps_per_C": GYRO_TEMP_COEF.tolist(),
                   "gyro_M_rads_per_count": gyro_matrix(tg).tolist(),
                   "k": best["k"], "g": G_LOCAL, "alpha_yz_zy_zx": theta[:3].tolist(),
                   "K_ms2_per_count": theta[3:6].tolist(),
                   "b_counts": theta[6:9].tolist(),
                   "temp_mean_C": float(temp.mean())}, f, indent=2)

    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    axes[0].plot(t, acc, lw=0.7)
    axes[0].set_ylabel("accel (counts)")
    for s, e in found:
        axes[0].axvspan(t[s], t[e - 1], color="green", alpha=0.2)
    axes[1].semilogy(t, varsigma, lw=0.7)
    axes[1].axhline(threshold, color="red")
    axes[1].set_ylabel("variance magnitude")
    axes[1].set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig("static_detection.png", dpi=120)
    plt.show()


if __name__ == "__main__":
    main()