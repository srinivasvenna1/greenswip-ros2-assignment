#!/usr/bin/env python3
"""Regenerate the two Module B evidence plots from the recorded raw logs.

Reads:
    evidence/B_video_cmd_vel.txt   (time_s linear_x angular_z)
    evidence/B_manual_override.txt (CMD time lin ang / EVENT time ...)
Writes:
    evidence/B_video_cmd_vel.png
    evidence/B_manual_override_timeline.png

Usage:
    python3 scripts/plot_cmd_vel_evidence.py
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EVIDENCE = os.path.join(ROOT, 'evidence')


def load_video():
    t, lin, ang = [], [], []
    path = os.path.join(EVIDENCE, 'B_video_cmd_vel.txt')
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            p = line.split()
            if len(p) < 3:
                continue
            t.append(float(p[0]))
            lin.append(float(p[1]))
            ang.append(float(p[2]))
    return t, lin, ang


def plot_video(t, lin, ang):
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    ax1.plot(t, lin, color='tab:blue', lw=1.2)
    ax1.axhline(0.5, color='gray', ls='--', lw=0.8, label='max 0.5 m/s')
    ax1.set_ylabel('linear.x [m/s]')
    ax1.set_ylim(-0.05, 0.55)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc='lower right', fontsize=8)
    ax1.set_title('Module B - /cmd_vel while tracking sample_path.mp4')

    ax2.plot(t, ang, color='tab:orange', lw=1.2)
    ax2.axhline(0.416667, color='gray', ls='--', lw=0.8,
                label='+max 0.4167 rad/s')
    ax2.axhline(-0.416667, color='gray', ls='--', lw=0.8,
                label='-max 0.4167 rad/s')
    ax2.set_ylabel('angular.z [rad/s]')
    ax2.set_xlabel('time [s]')
    ax2.set_ylim(-0.5, 0.5)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc='lower right', fontsize=8)
    fig.tight_layout()
    out = os.path.join(EVIDENCE, 'B_video_cmd_vel.png')
    fig.savefig(out, dpi=130)
    plt.close(fig)
    return out


def load_override():
    ot, olin, oang, events = [], [], [], []
    path = os.path.join(EVIDENCE, 'B_manual_override.txt')
    with open(path) as f:
        for line in f:
            p = line.split()
            if not p:
                continue
            if p[0] == 'CMD' and len(p) >= 4:
                ot.append(float(p[1]))
                olin.append(float(p[2]))
                oang.append(float(p[3]))
            elif p[0] == 'EVENT' and len(p) >= 3:
                events.append((float(p[1]), p[2]))
    return ot, olin, oang, events


def plot_override(ot, olin, oang, events):
    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.plot(ot, olin, color='tab:blue', lw=1.2, label='linear.x')
    ax.plot(ot, oang, color='tab:orange', lw=1.2, label='angular.z')
    for et, name in events:
        ax.axvline(et, color='tab:red', ls='--', lw=1.0)
        ax.text(et, 0.46, name, color='tab:red', fontsize=8,
                rotation=90, va='top', ha='right')
    ax.axhline(0.0, color='black', lw=0.6)
    ax.set_xlabel('time [s]')
    ax.set_ylabel('command')
    ax.set_ylim(-0.1, 0.55)
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title('Module B - manual override publishes exact 0.0 immediately')
    fig.tight_layout()
    out = os.path.join(EVIDENCE, 'B_manual_override_timeline.png')
    fig.savefig(out, dpi=130)
    plt.close(fig)
    return out


def main():
    out1 = plot_video(*load_video())
    out2 = plot_override(*load_override())
    print('wrote', out1)
    print('wrote', out2)


if __name__ == '__main__':
    main()
