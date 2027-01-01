#!/usr/bin/env python3
"""Allan variance analysis of a static MPU6050 log.

Usage:  python allan_analysis.py imu_log.csv [output_folder]
Needs:  numpy, pandas, matplotlib
CSV:    t_us, ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw, temp_c
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ACC_LSB_PER_G = 4096.0      # +/-8 g
GYRO_LSB_PER_DPS = 65.5     # +/-500 deg/s
G0 = 9.80665
COLS = ["ax_raw", "ay_raw", "az_raw", "gx_raw", "gy_raw", "gz_raw", "temp_c"]
NAMES = ["ax", "ay", "az", "gx", "gy", "gz"]


def load(path):
    """Read in chunks to limit memory use."""
    times, data = [], []
    for ch in pd.read_csv(path, chunksize=1_000_000, on_bad_lines="skip"):
        ch = ch.apply(pd.to_numeric, errors="coerce").dropna()
        times.append(ch["t_us"].to_numpy(np.int64))
        data.append(ch[COLS].to_numpy(np.float32))
    return np.concatenate(times), np.concatenate(data)


def allan_dev(x, fs, ms):
    """Overlapping Allan deviation for cluster sizes ms."""
    theta = np.concatenate([[0.0], np.cumsum(x - x.mean())]) / fs
    out = np.empty(len(ms))
    for i, m in enumerate(ms):
        d = theta[2 * m:] - theta[m:-m]
        d -= theta[m:-m]
        d += theta[:-2 * m]
        out[i] = np.sqrt(np.dot(d, d) / len(d) / (2 * (m / fs) ** 2))
    return out


def random_walk(tau, adev):
    """K from the +1/2 slope region; otherwise an upper bound at the largest tau."""
    slope = np.gradient(np.log(adev), np.log(tau))
    sel = (slope > 0.3) & (slope < 0.7) & (tau > 200)
    if sel.any():
        return np.median(adev[sel] * np.sqrt(3 / tau[sel])), "fit"
    return adev[-1] * np.sqrt(3 / tau[-1]), "upper bound"


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    out = Path(sys.argv[2] if len(sys.argv) > 2 else "allan_results")
    out.mkdir(parents=True, exist_ok=True)

    t, raw = load(sys.argv[1])
    dt = np.diff(t) % (2 ** 32)              # handles micros() wrap
    fs = len(dt) / (dt.sum() / 1e6)
    hours = dt.sum() / 3.6e9
    gaps = int((dt > 1.5 * np.median(dt)).sum())
    temp = raw[:, 6].astype(float)
    print(f"{len(t)} samples, {hours:.2f} h, {fs:.3f} Hz, {gaps} gaps, "
          f"temp {temp.min():.2f} to {temp.max():.2f} C")
    if gaps:
        print("WARNING: gaps found, Allan results assume uniform sampling")

    ms = np.unique(np.logspace(0, np.log10(len(t) // 9), 80).astype(np.int64))
    tau = ms / fs

    win = int(round(60 * fs))                # 60 s block means
    nblk = len(t) // win
    if nblk < 2:
        sys.exit("Need at least 2 minutes of data")
    tblk = temp[:nblk * win].reshape(nblk, win).mean(1)
    tc = (temp - temp.mean()).astype(np.float32)

    raw_adev = np.empty((len(ms), 6))
    comp_adev = np.empty((len(ms), 6))
    blocks = np.empty((nblk, 6))
    rows = []

    for i, name in enumerate(NAMES):
        gyro = i >= 3
        x = raw[:, i].astype(float) / (GYRO_LSB_PER_DPS if gyro else ACC_LSB_PER_G)
        blocks[:, i] = x[:nblk * win].reshape(nblk, win).mean(1)
        coef = np.polyfit(tblk, blocks[:, i], 1)[0]
        corr = np.corrcoef(tblk, blocks[:, i])[0, 1]
        raw_adev[:, i] = allan_dev(x, fs, ms)
        comp_adev[:, i] = allan_dev(x - coef * tc, fs, ms)

        # gyro: temperature-compensated curve, accel: raw curve
        use = comp_adev[:, i] if gyro else raw_adev[:, i]
        n1 = np.interp(0.0, np.log(tau), np.log(raw_adev[:, i]))
        n1 = np.exp(n1)                      # Allan deviation at tau = 1 s
        short = np.flatnonzero(tau < 2000)
        j = short[np.argmin(use[short])]
        k, k_type = random_walk(tau, use)
        si = np.pi / 180 if gyro else G0

        rows.append({
            "axis": name,
            "noise_density_SI_per_rtHz": n1 * si,
            "random_walk_angle_or_velocity": n1 * 60 * (1 if gyro else G0),
            "bias_instability": use[j] / 0.664 * (3600 if gyro else 1e6),
            "tau_at_min_s": tau[j],
            "bias_random_walk_SI": k * si,
            "bias_random_walk_type": k_type,
            "temp_coeff_per_C": coef * (1 if gyro else 1000),
            "temp_correlation": corr,
            "mean_output": x.mean(),
        })
        print(f"{name} done")

    table = pd.DataFrame(rows).set_index("axis").T
    table.to_csv(out / "imu_values.csv")
    print("\n" + table.to_string())
    print("\nUnits (gyro | accel)\n"
          "  noise density     rad/s/rtHz | m/s^2/rtHz\n"
          "  angle/vel. RW     deg/rt-h | m/s/rt-h\n"
          "  bias instability  deg/h | ug\n"
          "  bias random walk  rad/s^2/rtHz | m/s^3/rtHz\n"
          "  temp coefficient  deg/s/C | mg/C\n"
          "  mean output       deg/s | g (accel includes gravity)")

    pd.DataFrame(
        np.column_stack([tau, raw_adev, comp_adev]),
        columns=["tau_s"] + NAMES + [n + "_tempcomp" for n in NAMES],
    ).to_csv(out / "allan_curves.csv", index=False)

    fig, axes = plt.subplots(2, 1, figsize=(9, 10))
    for i, name in enumerate(NAMES):
        ax, scale = axes[i // 3], 1000 if i < 3 else 1
        line, = ax.loglog(tau, raw_adev[:, i] * scale, label=name)
        ax.loglog(tau, comp_adev[:, i] * scale, "--", color=line.get_color(),
                  label=name + " temp-comp")
    for ax, title in zip(axes, ["Accelerometer (mg)", "Gyroscope (deg/s)"]):
        ax.set_title("Allan deviation: " + title)
        ax.set_xlabel("tau (s)")
        ax.grid(True, which="both")
        ax.legend(ncol=3, fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "allan_deviation.png", dpi=120)

    minutes = np.arange(nblk) * win / fs / 60
    fig, axes = plt.subplots(3, 1, figsize=(9, 10), sharex=True)
    for i, name in enumerate(NAMES):
        change = blocks[:, i] - blocks[:, i].mean()
        axes[i // 3].plot(minutes / 60, change * (1000 if i < 3 else 1),
                          label=name, lw=0.8)
    axes[2].plot(minutes / 60, tblk)
    for ax, title in zip(axes, ["Accel change (mg)", "Gyro change (deg/s)",
                                "Temperature (C)"]):
        ax.set_title(title)
        ax.grid(True)
    axes[0].legend()
    axes[1].legend()
    axes[2].set_xlabel("hours")
    fig.tight_layout()
    fig.savefig(out / "drift_temperature.png", dpi=110)
    print(f"\nSaved to {out.resolve()}")


if __name__ == "__main__":
    main()