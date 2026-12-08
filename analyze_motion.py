#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
analyze_motion.py —— 运动传感器流"像不像人手"的体检脚本

输入：CSV，至少包含时间列和三轴加速度（单位 g）
    t,ax,ay,az
    0.000,0.0021,-0.013,0.998
    ...
（如果你导出的列名不同，用 --cols 指定，例如 --cols time,x,y,z）

输出：
    |g| 是否稳定在 1.0
    各轴标准差（静止机架 ≈ 0；手持 ≥ 0.005）
    平坦段占比（连续 1 秒内 std < 1e-5 的比例 → 机架特征）
    频谱集中度（最大谱峰 / 中位谱）→ 纯正弦 ≈ 几十上百，手抖 ≈ 3~8
    事件率（|a| > 0.05g 的峰值次数/分钟）
    有效带宽

用法：
    python analyze_motion.py --csv rack.csv --csv hand.csv --csv injected.csv
    python analyze_motion.py --self-test          # 用合成数据演示判定
"""

from __future__ import annotations

import argparse
import csv
import math
import sys

try:
    import numpy as np
except Exception:
    print("需要 numpy", file=sys.stderr)
    raise


def load(path: str, cols: str | None):
    with open(path, newline="", encoding="utf-8-sig") as fh:
        rd = csv.reader(fh)
        rows = [r for r in rd if r and not r[0].lstrip().startswith("#")]
    if not rows:
        raise SystemExit(f"{path} 是空的")

    def is_num(x):
        try:
            float(x)
            return True
        except Exception:
            return False

    start = 0 if not is_num(rows[0][0]) else -1
    if start == 0:
        header = [c.strip().lower() for c in rows[0]]
        rows = rows[1:]
        if cols:
            idx = [header.index(c.strip().lower()) for c in cols.split(",")]
        else:
            # 自动找 t 和三轴
            ti = next((i for i, h in enumerate(header) if h in ("t", "time", "timestamp", "elapsed")), 0)
            ai = [i for i, h in enumerate(header) if h in ("ax", "ay", "az", "x", "y", "z")]
            idx = [ti] + ai[:3]
    else:
        idx = [0, 1, 2, 3] if not cols else [int(c) for c in cols.split(",")]

    data = []
    for r in rows:
        try:
            data.append([float(r[i]) for i in idx])
        except Exception:
            continue
    a = np.array(data, dtype=float)
    if a.shape[0] < 100:
        raise SystemExit(f"{path} 样本太少（{a.shape[0]}）")
    return a


def report(name: str, a: np.ndarray) -> dict:
    t = a[:, 0]
    acc = a[:, 1:4]
    dt = float(np.median(np.diff(t))) or 1e-3
    fs = 1.0 / dt if dt > 0 else 0.0

    gmag = np.linalg.norm(acc, axis=1)
    # 去重力：用低通估计重力方向
    k = max(1, int(0.5 / dt))
    g_est = np.stack([np.convolve(acc[:, i], np.ones(k) / k, mode="same") for i in range(3)], axis=1)
    ua = acc - g_est
    ua_n = np.linalg.norm(ua, axis=1)

    std = acc.std(axis=0)
    ua_std = ua.std(axis=0)

    # 平坦段：1 秒窗口内 ua 的 std
    win = max(8, int(1.0 / dt))
    flat = 0
    total = 0
    for i in range(0, len(ua) - win, win):
        seg = ua[i:i + win]
        total += 1
        if seg.std() < 1e-5:
            flat += 1
    flat_ratio = flat / total if total else 1.0

    # 频谱集中度：三轴各自 PSD 后取平均（不要用合矢量，合矢量会把符号信息抹掉）
    n_fft = min(len(ua), 8192)
    band = None
    psd_sum = None
    freqs = None
    for ax_i in range(3):
        x = ua[:n_fft, ax_i] - ua[:n_fft, ax_i].mean()
        spec = np.abs(np.fft.rfft(x * np.hanning(n_fft)))
        f = np.fft.rfftfreq(n_fft, d=dt)
        sel = (f >= 0.3) & (f <= 12.0)
        if psd_sum is None:
            psd_sum = np.zeros_like(spec)
            freqs = f
            band = sel
        psd_sum += spec
    s = psd_sum[band]
    mean_s = float(s.mean()) or 1e-9
    peak_ratio = float(s.max()) / mean_s

    centroid = float((freqs[band] * s).sum() / (s.sum() or 1e-9))

    # 谱熵：纯正弦接近 0，1/f 彩色噪声 0.6~0.9，白噪声接近 1
    ps = s / (s.sum() or 1e-9)
    ps = ps[ps > 0]
    entropy = float(-(ps * np.log(ps)).sum() / math.log(len(s))) if len(s) > 1 else 0.0

    # 事件率：|ua| 越过 0.05g 的"上穿"次数（带 0.3s 不应期）
    thr = 0.05
    peaks = 0
    refractory = int(0.3 / dt) if dt > 0 else 1
    last = -refractory - 1
    above = ua_n > thr
    for i in range(1, len(above)):
        if above[i] and not above[i - 1] and (i - last) > refractory:
            peaks += 1
            last = i
    duration_min = max(1e-6, (t[-1] - t[0]) / 60.0)
    event_rate = peaks / duration_min

    return {
        "name": name,
        "fs": fs,
        "gmag_mean": float(gmag.mean()),
        "gmag_std": float(gmag.std()),
        "std": std,
        "ua_std": ua_std,
        "ua_rms": float(np.sqrt((ua ** 2).mean())),
        "flat_ratio": flat_ratio,
        "peak_ratio": peak_ratio,
        "centroid_hz": centroid,
        "entropy": entropy,
        "event_per_min": event_rate,
    }


def verdict(r: dict) -> str:
    flags = []
    if r["flat_ratio"] > 0.5:
        flags.append("大量平坦段(机架特征)")
    if r["ua_rms"] < 0.004:
        flags.append("几乎无运动(静止)")
    if r["entropy"] < 0.35:
        flags.append("谱熵过低(疑似合成正弦)")
    elif r["entropy"] > 0.97 and r["ua_rms"] > 0.004:
        flags.append("谱熵过高(像白噪声)")
    if r["ua_rms"] > 0.30:
        flags.append("运动幅度过大(像被摇)")
    if abs(r["gmag_mean"] - 1.0) > 0.05:
        flags.append("|g| 偏离 1.0")
    if r["centroid_hz"] < 0.8 or r["centroid_hz"] > 8:
        flags.append("能量中心不自然")
    return "、".join(flags) if flags else "看起来像人手"


def print_all(results):
    w = 26
    print(f"\n{'样本':<{w}}{'|g|均值':>8}{'|g|std':>8}{'ua_rms':>9}{'平坦段':>8}{'谱熵':>7}{'谱峰比':>8}{'重心Hz':>8}{'事件/分':>9}")
    for r in results:
        print(f"{r['name'][:w-1]:<{w}}{r['gmag_mean']:>8.3f}{r['gmag_std']:>8.4f}"
              f"{r['ua_rms']:>9.4f}{r['flat_ratio']*100:>7.0f}%{r['entropy']:>7.2f}{r['peak_ratio']:>8.1f}"
              f"{r['centroid_hz']:>8.2f}{r['event_per_min']:>9.1f}")
    print()
    for r in results:
        print(f"  {r['name']}: {verdict(r)}")


def synth(fs=100.0, secs=60.0):
    """合成三种典型样本，用来演示判定逻辑"""
    rng = np.random.default_rng(7)
    n = int(fs * secs)
    t = np.arange(n) / fs
    out = {}

    # 1) 机架：完全静止（只有重力 + 极小噪声）
    rack = np.zeros((n, 4))
    rack[:, 0] = t
    rack[:, 1] = rng.normal(0, 1e-5, n)
    rack[:, 2] = rng.normal(0, 1e-5, n)
    rack[:, 3] = -1.0 + rng.normal(0, 1e-5, n)
    out["rack(静止)"] = rack

    # 2) 手持：1/f 噪声 + 拿起事件
    comp = 12
    f = 0.4 * (11.0 ** rng.random(comp))
    amp = 0.02 * (f / 0.4) ** -1.4 * rng.uniform(0.5, 1.6, comp)
    ph = rng.uniform(0, 2 * math.pi, comp)
    ua = np.zeros((n, 3))
    for i in range(comp):
        v = amp[i] * np.sin(2 * math.pi * f[i] * t + ph[i])
        ua[:, 0] += v * rng.uniform(-1, 1)
        ua[:, 1] += v * rng.uniform(-1, 1)
        ua[:, 2] += v * rng.uniform(-1, 1) * 0.4
    for te in (12.0, 41.0):
        m = (t >= te) & (t < te + 1.3)
        ua[m, 1] += 0.12 * np.sin(math.pi * (t[m] - te) / 1.3)
    hand = np.zeros((n, 4))
    hand[:, 0] = t
    hand[:, 1:4] = ua
    hand[:, 3] += -1.0
    out["hand(手持)"] = hand

    # 3) 假人：单频正弦（典型错误实现）
    fake = np.zeros((n, 4))
    fake[:, 0] = t
    fake[:, 1] = 0.02 * np.sin(2 * math.pi * 1.0 * t)
    fake[:, 2] = 0.02 * np.sin(2 * math.pi * 1.0 * t + 0.3)
    fake[:, 3] = -1.0
    out["fake(单频正弦)"] = fake
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", action="append", default=[])
    ap.add_argument("--cols", default=None, help="列索引或列名，例如 time,x,y,z")
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()

    results = []
    if args.self_test or not args.csv:
        for name, arr in synth().items():
            results.append(report(name, arr))
        print("（自测模式：用合成数据演示判定）")
    else:
        for p in args.csv:
            results.append(report(p.split("/")[-1], load(p, args.cols)))

    print_all(results)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
