#!/usr/bin/env python3
"""
Renders a universally playable WebM (VP8) video of the Two-Car Overtaking
simulation on Track 1, showing Car 1 (Red) and Car 2 (Cyan), live speeds,
lap counts, fastest laps, and a real-time Overtake Log (which car overtook,
lap number, and speed of both cars).

Usage:
  python3 render_two_car_video.py <bag_dir> <summary_json> <out_webm> [speedup]
"""

import csv
import json
import os
import sqlite3
import struct
import subprocess
import sys
import yaml
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image


def load_ips(conn, tid):
    rows = conn.execute(
        'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp ASC', (tid,)
    ).fetchall()
    ts, xs, ys = [], [], []
    for t_ns, blob in rows:
        x, y, _ = struct.unpack('<ddd', blob[4:28])
        ts.append(t_ns * 1e-9)
        xs.append(x)
        ys.append(y)
    return np.array(ts), np.array(xs), np.array(ys)


def main():
    bag_dir = sys.argv[1]
    summary_json = sys.argv[2]
    out_webm = sys.argv[3]
    speedup = float(sys.argv[4]) if len(sys.argv) > 4 else 10.0

    base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(base, 'maps', 'Track1_Exact.yaml')) as f:
        meta = yaml.safe_load(f)
    img = np.flipud(np.array(Image.open(os.path.join(base, 'maps', meta['image'])).convert('L')))
    res = float(meta['resolution'])
    ox, oy = meta['origin'][0], meta['origin'][1]
    h, w = img.shape
    extent = [ox, ox + w * res, oy, oy + h * res]

    with open(os.path.join(base, 'waypoints', 'smoothed_path.csv')) as f:
        smooth = np.array([(float(r['x']), float(r['y'])) for r in csv.DictReader(f)])

    with open(summary_json) as f:
        summary = json.load(f)

    db_files = [f for f in os.listdir(bag_dir) if f.endswith('.db3')]
    conn = sqlite3.connect(os.path.join(bag_dir, db_files[0]))
    topics = {n: i for i, n in conn.execute('SELECT id, name FROM topics').fetchall()}
    t1, x1, y1 = load_ips(conn, topics['/autodrive/f1tenth_1/ips'])
    t2, x2, y2 = load_ips(conn, topics['/autodrive/f1tenth_2/ips'])
    conn.close()

    t0 = min(t1[0], t2[0])
    t1 -= t0
    t2 -= t0
    total_dur = float(max(t1[-1], t2[-1]))

    s1 = np.concatenate(([0.0], np.hypot(np.diff(x1), np.diff(y1)) / np.maximum(np.diff(t1), 1e-3)))
    s2 = np.concatenate(([0.0], np.hypot(np.diff(x2), np.diff(y2)) / np.maximum(np.diff(t2), 1e-3)))

    race = summary.get('race', summary)
    c1_laps = race.get('car1_lap_times', [])
    c2_laps = race.get('car2_lap_times', [])
    overtakes = summary.get('overtakes', [])
    race_t0 = race.get('start_unix', t0) - t0

    fps = 24
    video_dur = max(12.0, total_dur / speedup)
    n_frames = int(video_dur * fps)
    frame_times = np.linspace(0.0, total_dur, n_frames)

    fig, (ax, ax_hud) = plt.subplots(
        1, 2, figsize=(11.5, 6.4), dpi=120,
        gridspec_kw={'width_ratios': [1.35, 1.1]}
    )
    fig.patch.set_facecolor('#111827')
    ax.set_facecolor('#111827')
    ax.imshow(img, cmap='gray', origin='lower', extent=extent)
    ax.plot(smooth[:, 0], smooth[:, 1], color='#64748b', linewidth=1.4, linestyle='--', label='PCHIP Centerline')
    ax.plot(smooth[0, 0], smooth[0, 1], 'o', color='#22c55e', markersize=7, label='Start / Finish')
    c1_dot, = ax.plot([], [], 'o', color='#ef4444', markersize=9, markeredgecolor='white', markeredgewidth=1.2, label='Car 1 (f1tenth_1)')
    c2_dot, = ax.plot([], [], 'o', color='#38bdf8', markersize=9, markeredgecolor='white', markeredgewidth=1.2, label='Car 2 (f1tenth_2)')
    ax.set_title('Track 1: Two-Car Collision-Free Overtaking (10 Laps)', color='white', fontsize=11.5, fontweight='bold')
    ax.set_xlabel('X (m)', color='#d1d5db')
    ax.set_ylabel('Y (m)', color='#d1d5db')
    ax.tick_params(colors='#9ca3af')
    ax.legend(loc='upper right', facecolor='#1f2937', edgecolor='#374151', labelcolor='white', fontsize=8)
    ax.grid(True, alpha=0.2)

    ax_hud.set_facecolor('#1f2937')
    ax_hud.axis('off')
    hud_text = ax_hud.text(
        0.04, 0.96, '', transform=ax_hud.transAxes,
        va='top', ha='left', color='white', fontsize=9.2, family='monospace'
    )
    fig.tight_layout()
    fig.canvas.draw()
    width_px, height_px = fig.canvas.get_width_height()

    cmd = [
        'ffmpeg', '-y',
        '-f', 'rawvideo', '-vcodec', 'rawvideo',
        '-s', f'{width_px}x{height_px}', '-pix_fmt', 'rgb24',
        '-r', str(fps), '-i', '-',
        '-c:v', 'libvpx', '-crf', '24', '-b:v', '1M',
        out_webm
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)

    for t in frame_times:
        i1 = max(0, min(int(np.searchsorted(t1, t, side='right')) - 1, len(t1) - 1))
        i2 = max(0, min(int(np.searchsorted(t2, t, side='right')) - 1, len(t2) - 1))
        c1_dot.set_data([x1[i1]], [y1[i1]])
        c2_dot.set_data([x2[i2]], [y2[i2]])

        passed = [ov for ov in overtakes if (ov.get('t_race_s', 0) + race_t0) <= t]
        phase = 'PHASE 1: SOLO (Car 1)' if t < race_t0 else 'PHASE 3: TWO-CAR RACE'
        lines = [
            f'TRACK 1 — 1-CAR SOLO + 2-CAR RACE',
            f'=================================',
            f'{phase}',
            f'Sim Time : {t:6.1f} s ({speedup:.0f}x)',
            f'Car 1 Spd: {s1[i1]:5.2f} m/s | Best: {race.get("car1_fastest_lap")} s',
            f'Car 2 Spd: {s2[i2]:5.2f} m/s | Best: {race.get("car2_fastest_lap")} s',
            f'Solo Best: {summary.get("solo", {}).get("fastest_lap")} s (10 laps)',
            f'',
            f'OVERTAKE LOG ({len(passed)}/{len(overtakes)}):',
            f'---------------------------------',
        ]
        for ov in passed[-8:]:
            lines.append(
                f"#{ov['overtake_id']} L{ov['passer_lap']:2d} {ov['overtaking_car']} > {ov['overtaken_car']} "
                f"| {ov['overtaking_speed_mps']:.2f} vs {ov['overtaken_speed_mps']:.2f} m/s"
            )
        if not passed:
            lines.append('  (racing to first overtake...)')

        hud_text.set_text('\n'.join(lines))
        fig.canvas.draw()
        buf = np.frombuffer(fig.canvas.tostring_rgb(), dtype=np.uint8)
        proc.stdin.write(buf.tobytes())

    proc.stdin.close()
    proc.wait()
    plt.close(fig)
    print(f'Rendered two-car video -> {out_webm}')


if __name__ == '__main__':
    main()
