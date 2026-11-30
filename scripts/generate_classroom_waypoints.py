import os
import glob
import math
import yaml
import numpy as np
import matplotlib.pyplot as plt
from PIL import Image

matches = glob.glob('**/ramabot_map.yaml', recursive=True) + glob.glob(os.path.expanduser('~/ramabot_map.yaml'))
assert matches, 'Berkas ramabot_map.yaml tidak ditemukan di ~/rama_nav_ws!'
yaml_path = matches[0]

with open(yaml_path, 'r', encoding='utf-8') as f:
    meta = yaml.safe_load(f)

pgm_path = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(yaml_path), meta['image'])
res = float(meta['resolution'])
ox, oy, _ = meta['origin']
img = np.array(Image.open(pgm_path))
h, w = img.shape[:2]

def px_to_map(u_norm, v_norm):
    px = u_norm * w
    py = v_norm * h
    mx = ox + px * res
    my = oy + (h - py) * res
    return mx, my

# Posisi bukaan pintu pada peta (3A & 3B di sisi atas koridor; 3C & 3D di sisi bawah koridor)
door_3a_x, door_3a_y = px_to_map(0.605, 0.368)
door_3c_x, door_3c_y = px_to_map(0.605, 0.545)

# Jarak titik tengah antar-pintu = 1.90 m (lebar pintu) + 1.47 m (dinding pemisah) = 3.37 m
PITCH_X = 3.37
# Jarak henti aman tegak lurus dari garis dinding ke koridor = 0.75 m
WALL_OFFSET_Y = 0.75

rooms = {
    'Kelas_3A': {
        'label': 'Ruang Kelas 3A',
        'x': round(door_3a_x, 3),
        'y': round(door_3a_y - WALL_OFFSET_Y, 3),
        'qz': 0.70711,
        'qw': 0.70711,
        'calibrated': True
    },
    'Kelas_3B': {
        'label': 'Ruang Kelas 3B',
        'x': round(door_3a_x + PITCH_X, 3),
        'y': round(door_3a_y - WALL_OFFSET_Y, 3),
        'qz': 0.70711,
        'qw': 0.70711,
        'calibrated': True
    },
    'Kelas_3C': {
        'label': 'Ruang Kelas 3C',
        'x': round(door_3c_x, 3),
        'y': round(door_3c_y + WALL_OFFSET_Y, 3),
        'qz': -0.70711,
        'qw': 0.70711,
        'calibrated': True
    },
    'Kelas_3D': {
        'label': 'Ruang Kelas 3D',
        'x': round(door_3c_x + PITCH_X, 3),
        'y': round(door_3c_y + WALL_OFFSET_Y, 3),
        'qz': -0.70711,
        'qw': 0.70711,
        'calibrated': True
    }
}

out_dir = os.path.expanduser('~/ramabot_waypoints')
os.makedirs(out_dir, exist_ok=True)
out_yaml = os.path.join(out_dir, 'classrooms_waypoints.yaml')
with open(out_yaml, 'w', encoding='utf-8') as f:
    yaml.safe_dump({'map_reference': os.path.basename(yaml_path), 'rooms': rooms}, f, sort_keys=False)

print(f"Berhasil menyimpan waypoint ke: {out_yaml}")
for k, v in rooms.items():
    print(f"  {k}: x={v['x']} m, y={v['y']} m")

extent = [ox, ox + w * res, oy, oy + h * res]
fig, ax = plt.subplots(figsize=(10, 7), dpi=250)
ax.imshow(img, cmap='gray', origin='upper', extent=extent)

for k, v in rooms.items():
    yaw = 2.0 * math.atan2(v['qz'], v['qw'])
    dx, dy = 0.45 * math.cos(yaw), 0.45 * math.sin(yaw)
    ax.plot(v['x'], v['y'], 'ro', markersize=6)
    ax.arrow(v['x'], v['y'], dx, dy, head_width=0.18, head_length=0.18, fc='lime', ec='darkgreen', linewidth=1.5)
    offset_text = -0.35 if v['qz'] > 0 else 0.25
    ax.text(v['x'], v['y'] + offset_text, f"{k}\n({v['x']}, {v['y']})", color='blue',
            fontsize=8, fontweight='bold', ha='center', bbox=dict(boxstyle='round,pad=0.2', fc='white', alpha=0.85))

ax.set_xlabel('X [meter] (frame: map)')
ax.set_ylabel('Y [meter] (frame: map)')
ax.set_title('Verifikasi Waypoint Depan Pintu Kelas 3A - 3D (ramabot_map)')
ax.grid(True, color='cyan', linestyle='--', linewidth=0.5, alpha=0.6)
plt.tight_layout()
plt.savefig('ramabot_map_waypoints_preview.png', dpi=250)
print("Preview visual disimpan: ramabot_map_waypoints_preview.png")
