#!/usr/bin/env python3
"""WT08 - ve hinh tu cac file CSV ma rrbot_cli.sh / diffbot_cli.sh ghi ra.

    python3 wt08/plot_wt08.py ~/wt08_logs  figures/

Sinh ra:
  wt08_rrbot_step.png   (a) RRBot: lenh 0.5 rad va trang thai khop theo thoi gian (R4)
                        (b) RRBot: sau khi phan cung duoc bat lai (R11)
  wt08_diffbot_vel.png  DiffBot: van toc banh xe (state interface) khi lai va sau khi ngung /cmd_vel (D2)

CSV la dau ra cua `ros2 topic echo /joint_states --csv`:
  sec, nanosec, frame_id, <ten khop...>, <position...>, <velocity...>, <effort...>
"""
import csv
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def load(path, n_joints):
    rows = []
    with open(path) as f:
        for r in csv.reader(f):
            if len(r) < 3 + 3 * n_joints:
                continue
            t = int(r[0]) + int(r[1]) * 1e-9
            pos = [float(x) for x in r[3 + n_joints: 3 + 2 * n_joints]]
            vel = [float(x) for x in r[3 + 2 * n_joints: 3 + 3 * n_joints]]
            rows.append((t, pos, vel))
    return rows


def first_change(rows, idx, eps=1e-4):
    p0 = rows[0][1][idx]
    for t, p, _ in rows:
        if abs(p[idx] - p0) > eps:
            return t
    return rows[0][0]


def main():
    logdir = Path(sys.argv[1] if len(sys.argv) > 1 else Path.home() / "wt08_logs")
    outdir = Path(sys.argv[2] if len(sys.argv) > 2 else "figures")
    outdir.mkdir(parents=True, exist_ok=True)
    rate = 10.0       # update_rate trong rrbot_controllers.yaml
    slowdown = 100.0  # example_param_hw_slowdown trong rrbot.ros2_control.xacro

    # ---------------- RRBot
    r4 = logdir / "rrbot_r4_joint_states.csv"
    r11 = logdir / "rrbot_r11_joint_states.csv"
    if r4.exists():
        fig, axes = plt.subplots(1, 2 if r11.exists() else 1, figsize=(10, 3.4), squeeze=False)
        rows = load(r4, 2)
        t0 = first_change(rows, 0)
        ts = [t - t0 for t, _, _ in rows]
        ax = axes[0][0]
        ax.step([min(ts), 0, max(ts)], [0, 0.5, 0.5], where="post", color="tab:red", lw=1.5,
                label="lệnh (command interface)")
        ax.plot(ts, [p[0] for _, p, _ in rows], ".", ms=3, color="tab:blue",
                label="joint1/position (state interface)")
        mt = [k / rate for k in range(int(max(ts) * rate) + 1)]
        ax.plot(mt, [0.5 * (1 - (1 - 1 / slowdown) ** (k + 1)) for k in range(len(mt))], "--",
                color="gray", lw=1, label=r"mô hình: $0{,}5\,(1-0{,}99^n)$")
        ax.set_xlabel("thời gian kể từ khi lệnh tới phần cứng (s)")
        ax.set_ylabel("rad")
        ax.set_title("(a) forward_position_controller: lệnh 0,5 rad")
        ax.set_xlim(min(ts), max(ts))
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="lower right")
        if r11.exists():
            rows = load(r11, 2)
            # moc thoi gian: luc trang thai bi dat lai ve 0 (on_configure)
            tz = next((t for t, p, _ in rows if abs(p[0]) < 1e-9 and abs(p[1]) < 1e-9), rows[0][0])
            ts = [t - tz for t, _, _ in rows]
            ax = axes[0][1]
            ax.plot(ts, [p[0] for _, p, _ in rows], ".", ms=3, color="tab:blue", label="joint1/position")
            ax.plot(ts, [p[1] for _, p, _ in rows], ".", ms=3, color="tab:green", label="joint2/position")
            ax.axhline(-0.5, color="tab:blue", ls=":", lw=1)
            ax.axhline(0.8, color="tab:green", ls=":", lw=1)
            ax.axvline(0, color="k", lw=0.8)
            ax.annotate("phần cứng configure lại:\ntrạng thái về 0", xy=(0, 0), xytext=(3.5, 0.05), fontsize=8,
                        va="center", arrowprops=dict(arrowstyle="->", lw=0.8))
            ax.set_xlabel("thời gian kể từ khi phần cứng bật lại (s)")
            ax.set_title("(b) JTC vẫn active, kéo khớp về đích cũ")
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8, loc="center right")
        fig.tight_layout()
        fig.savefig(outdir / "wt08_rrbot_step.png", dpi=200)
        print("->", outdir / "wt08_rrbot_step.png")

    # ---------------- DiffBot
    d2 = logdir / "diffbot_d2_joint_states.csv"
    if d2.exists():
        rows = load(d2, 2)
        t0 = next((t for t, _, v in rows if abs(v[0]) > 1e-6), rows[0][0])
        ts = [t - t0 for t, _, _ in rows]
        fig, ax = plt.subplots(figsize=(7, 3.2))
        ax.plot(ts, [v[0] for _, _, v in rows], "-", color="tab:blue", label="left_wheel_joint/velocity")
        ax.plot(ts, [v[1] for _, _, v in rows], "-", color="tab:orange", label="right_wheel_joint/velocity")
        wl = (0.7 - 1.0 * 0.10 / 2) / 0.015
        wr = (0.7 + 1.0 * 0.10 / 2) / 0.015
        ax.axhline(wl, color="tab:blue", ls=":", lw=1)
        ax.axhline(wr, color="tab:orange", ls=":", lw=1)
        ax.text(max(ts) * 0.5, (wl + wr) / 2, f"đường chấm: lý thuyết {wl:.2f} / {wr:.2f} rad/s", ha="center",
                va="center", fontsize=8)
        ax.set_xlabel("thời gian (s)")
        ax.set_ylabel("rad/s")
        ax.set_title("DiffBot: v = 0,7 m/s, ω = 1,0 rad/s rồi ngừng gửi /cmd_vel")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="center left")
        fig.tight_layout()
        fig.savefig(outdir / "wt08_diffbot_vel.png", dpi=200)
        print("->", outdir / "wt08_diffbot_vel.png")


if __name__ == "__main__":
    main()
