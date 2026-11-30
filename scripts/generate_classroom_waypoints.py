#!/usr/bin/env python3
import argparse
import math
import os
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.image as mpimg

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_MAP_YAML = os.path.join(PKG_DIR, 'maps', 'ramabot_map.yaml')
DEFAULT_WAYPOINT_YAML = os.path.expanduser('~/ramabot_waypoints/classrooms_waypoints.yaml')
DEFAULT_OUT_PNG = os.path.join(PKG_DIR, 'maps', 'ramabot_map_waypoints_preview.png')

CALIBRATED_WAYPOINTS = {
    'Home': {
        'label': 'Homing Position (Base)',
        'x': 0.908,
        'y': -2.923,
        'qz': 0.73379,
        'qw': 0.67938,
        'calibrated': True
    },
    'R_MST_3_03': {
        'label': 'R MST 3.03',
        'x': 12.180,
        'y': 1.346,
        'qz': 0.74064,
        'qw': 0.67190,
        'calibrated': True
    },
    'R_MST_3_04': {
        'label': 'R MST 3.04',
        'x': 15.560,
        'y': 1.360,
        'qz': 0.70711,
        'qw': 0.70711,
        'calibrated': True
    },
    'R_MST_3_05': {
        'label': 'R MST 3.05',
        'x': 15.438,
        'y': -1.180,
        'qz': -0.66077,
        'qw': 0.75059,
        'calibrated': True
    },
    'R_MST_3_06': {
        'label': 'R MST 3.06',
        'x': 12.373,
        'y': -1.314,
        'qz': -0.71808,
        'qw': 0.69596,
        'calibrated': True
    },
}


def load_waypoints(wp_path: str):
    if os.path.exists(wp_path):
        with open(wp_path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
            if isinstance(data.get('rooms'), dict) and len(data['rooms']) > 0:
                return data['rooms']
    return CALIBRATED_WAYPOINTS


def main():
    parser = argparse.ArgumentParser(
        description='Visualisasi Waypoint Semantik RAMABOT V3 (Lantai 3 Gedung MST Polines)'
    )
    parser.add_argument('--map-yaml', default=DEFAULT_MAP_YAML, help='Path ke ramabot_map.yaml')
    parser.add_argument('--waypoints', default=DEFAULT_WAYPOINT_YAML, help='Path ke classrooms_waypoints.yaml')
    parser.add_argument('--output', default=DEFAULT_OUT_PNG, help='Path file gambar output PNG')
    parser.add_argument('--write-yaml', action='store_true', help='Tulis ulang file YAML waypoint dari nilai default')
    args = parser.parse_args()

    if args.write_yaml:
        os.makedirs(os.path.dirname(args.waypoints), exist_ok=True)
        with open(args.waypoints, 'w', encoding='utf-8') as f:
            yaml.safe_dump({'map_reference': 'ramabot_map.yaml', 'rooms': CALIBRATED_WAYPOINTS}, f, sort_keys=False)
        print(f'[OK] Berkas waypoint ditulis ke: {args.waypoints}')

    with open(args.map_yaml, 'r', encoding='utf-8') as f:
        map_meta = yaml.safe_load(f)

    img_rel = map_meta['image']
    img_path = img_rel if os.path.isabs(img_rel) else os.path.join(os.path.dirname(args.map_yaml), img_rel)
    res = float(map_meta['resolution'])
    ox, oy = float(map_meta['origin'][0]), float(map_meta['origin'][1])

    img = mpimg.imread(img_path)
    h, w = img.shape[:2]
    extent = [ox, ox + w * res, oy, oy + h * res]

    rooms = load_waypoints(args.waypoints)

    fig, ax = plt.subplots(figsize=(10, 6.8), dpi=300)
    ax.imshow(img, cmap='gray', origin='upper', extent=extent)

    # Offset anotasi agar label tidak saling bertumpuk di koridor
    label_offsets = {
        'Home': (0.45, -0.55),
        'R_MST_3_03': (-1.45, 0.75),
        'R_MST_3_04': (0.35, 0.75),
        'R_MST_3_05': (0.35, -1.05),
        'R_MST_3_06': (-1.45, -1.05),
    }

    for room_id, info in rooms.items():
        x = float(info['x'])
        y = float(info['y'])
        qz = float(info['qz'])
        qw = float(info['qw'])
        label = info.get('label', room_id)
        yaw = math.atan2(2.0 * qw * qz, 1.0 - 2.0 * (qz ** 2))

        is_home = (room_id == 'Home')
        color = '#d97706' if is_home else '#0284c7'
        marker = 's' if is_home else 'o'

        ax.scatter(
            x, y, s=95, c=color, marker=marker, edgecolors='white', linewidths=1.3, zorder=5,
            label='Homing Base (Home)' if is_home else ('Titik Tujuan Ruang MST' if room_id == 'R_MST_3_03' else None)
        )

        # Panah orientasi pose robot (yaw)
        dx = 0.75 * math.cos(yaw)
        dy = 0.75 * math.sin(yaw)
        ax.annotate(
            '', xy=(x + dx, y + dy), xytext=(x, y),
            arrowprops=dict(arrowstyle='->', color='#dc2626', lw=1.8), zorder=6
        )

        ox_lbl, oy_lbl = label_offsets.get(room_id, (0.3, 0.4))
        ax.annotate(
            f"{label}\n({x:.2f}, {y:.2f})",
            xy=(x, y),
            xytext=(x + ox_lbl, y + oy_lbl),
            fontsize=8.2,
            fontweight='bold',
            color='#0f172a',
            bbox=dict(boxstyle='round,pad=0.25', facecolor='white', edgecolor=color, alpha=0.92, lw=1.0),
            arrowprops=dict(arrowstyle='-', color=color, lw=0.8, alpha=0.7),
            zorder=7
        )

    ax.set_title('Peta Hibrida Metrik–Semantik Lantai 3 Gedung MST Polines (ramabot_map)', fontsize=11, fontweight='bold', pad=10)
    ax.set_xlabel('Koordinat X [m]', fontsize=9.5)
    ax.set_ylabel('Koordinat Y [m]', fontsize=9.5)
    ax.grid(True, linestyle='--', linewidth=0.5, alpha=0.45, color='#64748b')
    ax.legend(loc='lower right', fontsize=8.5, framealpha=0.92)

    plt.tight_layout()
    os.makedirs(os.path.dirname(args.output), exist_ok=True)
    plt.savefig(args.output, dpi=300)
    plt.close(fig)
    print(f'[OK] Gambar pratinjau waypoint berhasil diperbarui: {args.output}')


if __name__ == '__main__':
    main()
