#!/usr/bin/env python3
import argparse
import getpass
import hashlib
import hmac
import json
import math
import os
import secrets
import subprocess
import threading
import time
from http.cookies import SimpleCookie
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Empty
import tf2_ros
import yaml

WAYPOINT_DIR = os.path.expanduser('~/ramabot_waypoints')
WAYPOINT_FILE = os.path.join(WAYPOINT_DIR, 'classrooms_waypoints.yaml')
AUTH_FILE = os.path.join(WAYPOINT_DIR, 'dashboard_auth.json')
SESSION_TTL_SEC = 8 * 3600

DEFAULT_ROOMS = {
    'Home': {'label': 'Homing Position (Base)', 'x': 0.0, 'y': 0.0, 'qz': 0.0, 'qw': 1.0, 'calibrated': False},
    'R_MST_3_03': {'label': 'R MST 3.03', 'x': 12.19, 'y': 1.36, 'qz': 0.70711, 'qw': 0.70711, 'calibrated': True},
    'R_MST_3_04': {'label': 'R MST 3.04', 'x': 15.56, 'y': 1.36, 'qz': 0.70711, 'qw': 0.70711, 'calibrated': True},
    'R_MST_3_05': {'label': 'R MST 3.05', 'x': 15.56, 'y': -1.176, 'qz': -0.70711, 'qw': 0.70711, 'calibrated': True},
    'R_MST_3_06': {'label': 'R MST 3.06', 'x': 12.19, 'y': -1.176, 'qz': -0.70711, 'qw': 0.70711, 'calibrated': True},
}


def _hash_password(password: str, salt_hex: str = None):
    salt = bytes.fromhex(salt_hex) if salt_hex else os.urandom(16)
    dk = hashlib.pbkdf2_hmac('sha256', password.encode('utf-8'), salt, 100_000)
    return salt.hex(), dk.hex()


def save_auth_credentials(username: str, password: str):
    os.makedirs(WAYPOINT_DIR, exist_ok=True)
    salt_hex, hash_hex = _hash_password(password)
    payload = {
        'username': username.strip(),
        'salt': salt_hex,
        'password_hash': hash_hex
    }
    with open(AUTH_FILE, 'w', encoding='utf-8') as f:
        json.dump(payload, f, indent=2)
    os.chmod(AUTH_FILE, 0o600)


class AuthManager:
    def __init__(self):
        self.lock = threading.Lock()
        self.sessions = {}        # token -> expiry_timestamp
        self.failed_attempts = {} # client_ip -> [count, lock_until]
        self._ensure_auth_file()

    def _ensure_auth_file(self):
        if not os.path.exists(AUTH_FILE):
            # Kredensial bawaan awal; segera ubah menggunakan flag --set-auth
            save_auth_credentials('admin', 'ramabot2026')

    def _load_auth(self):
        with open(AUTH_FILE, 'r', encoding='utf-8') as f:
            return json.load(f)

    def authenticate(self, username: str, password: str, client_ip: str):
        now = time.time()
        with self.lock:
            rec = self.failed_attempts.get(client_ip, [0, 0.0])
            if now < rec[1]:
                wait_s = int(rec[1] - now)
                return False, None, f"Terlalu banyak percobaan gagal. Coba lagi dalam {wait_s} detik."

        creds = self._load_auth()
        user_ok = hmac.compare_digest(username.strip(), creds.get('username', ''))
        _, candidate_hash = _hash_password(password, creds.get('salt', ''))
        pass_ok = hmac.compare_digest(candidate_hash, creds.get('password_hash', ''))

        with self.lock:
            if user_ok and pass_ok:
                self.failed_attempts.pop(client_ip, None)
                token = secrets.token_urlsafe(32)
                self.sessions[token] = now + SESSION_TTL_SEC
                return True, token, "Login berhasil."
            else:
                count = rec[0] + 1
                lock_until = (now + 30.0) if count >= 5 else 0.0
                if count >= 5:
                    count = 0
                self.failed_attempts[client_ip] = [count, lock_until]
                return False, None, "Username atau password salah."

    def is_valid_session(self, cookie_header: str) -> bool:
        if not cookie_header:
            return False
        cookie = SimpleCookie()
        try:
            cookie.load(cookie_header)
        except Exception:
            return False
        if 'rama_session' not in cookie:
            return False
        token = cookie['rama_session'].value
        now = time.time()
        with self.lock:
            exp = self.sessions.get(token)
            if exp is None:
                return False
            if now > exp:
                self.sessions.pop(token, None)
                return False
            return True

    def revoke_session(self, cookie_header: str):
        if not cookie_header:
            return
        cookie = SimpleCookie()
        try:
            cookie.load(cookie_header)
            if 'rama_session' in cookie:
                token = cookie['rama_session'].value
                with self.lock:
                    self.sessions.pop(token, None)
        except Exception:
            pass


class RoomNavNode(Node):
    def __init__(self):
        super().__init__('room_nav_dashboard')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.global_loc_client = self.create_client(Empty, 'reinitialize_global_localization')
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._amcl_cb, 10
        )

        self.lock = threading.Lock()
        self.waypoints = self._load_waypoints()
        self.active_goal_handle = None
        self.amcl_xy_cov = 999.0
        self.localizing_active = False
        self.nav_status = {
            'state': 'IDLE',
            'target_room': '-',
            'distance_remaining': 0.0,
            'message': 'Siap menerima perintah navigasi (Peta: ramabot_map.yaml)'
        }
        self.get_logger().info(f'Node RoomNavDashboard aktif (Mode Terproteksi). Waypoint: {WAYPOINT_FILE}')

    def _amcl_cb(self, msg):
        cov = msg.pose.covariance
        with self.lock:
            self.amcl_xy_cov = round(float(cov[0] + cov[7]), 4)

    def _load_waypoints(self):
        os.makedirs(WAYPOINT_DIR, exist_ok=True)
        if os.path.exists(WAYPOINT_FILE):
            with open(WAYPOINT_FILE, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
                if 'rooms' in data and isinstance(data['rooms'], dict):
                    rooms = data['rooms']
                    if 'Home' not in rooms:
                        ordered = {'Home': dict(DEFAULT_ROOMS['Home'])}
                        ordered.update(rooms)
                        self._save_waypoints_to_disk(ordered)
                        return ordered
                    return rooms
        self._save_waypoints_to_disk(DEFAULT_ROOMS)
        return json.loads(json.dumps(DEFAULT_ROOMS))

    def _save_waypoints_to_disk(self, data):
        os.makedirs(WAYPOINT_DIR, exist_ok=True)
        with open(WAYPOINT_FILE, 'w', encoding='utf-8') as f:
            yaml.safe_dump({'map_reference': 'ramabot_map.yaml', 'rooms': data}, f, sort_keys=False)

    def get_current_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            t = trans.transform.translation
            r = trans.transform.rotation
            siny_cosp = 2.0 * (r.w * r.z + r.x * r.y)
            cosy_cosp = 1.0 - 2.0 * (r.y * r.y + r.z * r.z)
            yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))
            with self.lock:
                cov_val = self.amcl_xy_cov
            return {
                'valid': True,
                'x': round(t.x, 3),
                'y': round(t.y, 3),
                'qz': round(r.z, 5),
                'qw': round(r.w, 5),
                'yaw_deg': round(yaw_deg, 1),
                'cov': cov_val
            }
        except Exception as e:
            return {'valid': False, 'error': str(e)}

    def record_room_waypoint(self, room_id, custom_label=None):
        pose = self.get_current_pose()
        if not pose['valid']:
            return False, f"TF map->base_link belum tersedia: {pose['error']}"

        with self.lock:
            if room_id not in self.waypoints:
                self.waypoints[room_id] = {'label': custom_label or room_id}
            if custom_label:
                self.waypoints[room_id]['label'] = custom_label
            self.waypoints[room_id].update({
                'x': pose['x'],
                'y': pose['y'],
                'qz': pose['qz'],
                'qw': pose['qw'],
                'calibrated': True
            })
            self._save_waypoints_to_disk(self.waypoints)

        msg = f"Koordinat {room_id} tersimpan: x={pose['x']}, y={pose['y']}, yaw={pose['yaw_deg']}°"
        self.get_logger().info(msg)
        return True, msg

    def start_auto_localize(self, go_home_after=True):
        with self.lock:
            if self.localizing_active:
                return False, "Proses auto-lokalisasi sedang berjalan."
            if self.active_goal_handle is not None:
                return False, "Hentikan navigasi aktif terlebih dahulu sebelum auto-lokalisasi."
            if go_home_after and not self.waypoints.get('Home', {}).get('calibrated', False):
                return False, "Titik Home belum dikalibrasi. Simpan posisi Home terlebih dahulu."

        if not self.global_loc_client.wait_for_service(timeout_sec=2.0):
            return False, "Layanan AMCL /reinitialize_global_localization belum aktif."

        self.global_loc_client.call_async(Empty.Request())
        with self.lock:
            self.localizing_active = True
            self.amcl_xy_cov = 999.0
            self.nav_status.update({
                'state': 'LOCALIZING',
                'target_room': 'Homing Position (Base)' if go_home_after else 'Self-Pose',
                'distance_remaining': 0.0,
                'message': 'Menyebar partikel AMCL & berputar pelan untuk mencari posisi di peta...'
            })

        threading.Thread(target=self._run_localization_spin, args=(go_home_after,), daemon=True).start()
        return True, "Auto-lokalisasi global dimulai. Pastikan area sekitar robot bebas hambatan 40 cm."

    def _run_localization_spin(self, go_home_after):
        twist = Twist()
        twist.angular.z = 0.35
        stop_twist = Twist()

        start_t = time.time()
        converged = False
        while rclpy.ok() and (time.time() - start_t) < 25.0:
            with self.lock:
                if not self.localizing_active:
                    self.cmd_vel_pub.publish(stop_twist)
                    return
                cov = self.amcl_xy_cov

            if (time.time() - start_t) > 5.0 and cov < 0.08:
                converged = True
                break

            self.cmd_vel_pub.publish(twist)
            time.sleep(0.2)

        for _ in range(5):
            self.cmd_vel_pub.publish(stop_twist)
            time.sleep(0.05)

        with self.lock:
            self.localizing_active = False
            final_cov = self.amcl_xy_cov

        if converged:
            self.get_logger().info(f'Auto-lokalisasi konvergen (cov={final_cov}).')
            if go_home_after:
                self.navigate_to_room('Home')
            else:
                with self.lock:
                    self.nav_status.update({
                        'state': 'IDLE',
                        'message': f'Posisi terkunci otomatis (kovariansi={final_cov} m²).'
                    })
        else:
            with self.lock:
                self.nav_status.update({
                    'state': 'ABORTED',
                    'message': f'Lokalisasi belum konvergen (cov={final_cov}). Coba di area dengan fitur pintu jelas.'
                })

    def navigate_to_room(self, room_id):
        with self.lock:
            if self.localizing_active:
                return False, "Tunggu proses auto-lokalisasi selesai."
            if room_id not in self.waypoints:
                return False, f"Titik {room_id} tidak ditemukan."
            room = self.waypoints[room_id]
            if not room.get('calibrated', False):
                return False, f"{room['label']} belum dikalibrasi posisinya."

        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            return False, "Nav2 Action Server (/navigate_to_pose) belum aktif."

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(room['x'])
        goal_msg.pose.pose.position.y = float(room['y'])
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.z = float(room['qz'])
        goal_msg.pose.pose.orientation.w = float(room['qw'])

        with self.lock:
            self.nav_status = {
                'state': 'SENDING',
                'target_room': room['label'],
                'distance_remaining': 0.0,
                'message': f"Mengirim perintah menuju {room['label']}..."
            }

        send_future = self.nav_client.send_goal_async(goal_msg, feedback_callback=self._feedback_cb)
        send_future.add_done_callback(lambda fut: self._goal_response_cb(fut, room['label']))
        return True, f"Navigasi menuju {room['label']} dimulai."

    def _goal_response_cb(self, future, room_label):
        goal_handle = future.result()
        if not goal_handle.accepted:
            with self.lock:
                self.nav_status.update({'state': 'REJECTED', 'message': f"Goal ke {room_label} ditolak oleh Nav2."})
            return

        with self.lock:
            self.active_goal_handle = goal_handle
            self.nav_status.update({'state': 'NAVIGATING', 'message': f"Robot bergerak menuju {room_label}..."})

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda fut: self._result_cb(fut, room_label))

    def _feedback_cb(self, feedback_msg):
        dist = feedback_msg.feedback.distance_remaining
        with self.lock:
            self.nav_status['distance_remaining'] = round(float(dist), 2)

    def _result_cb(self, future, room_label):
        status = future.result().status
        with self.lock:
            self.active_goal_handle = None
            if status == 4:
                self.nav_status.update({
                    'state': 'ARRIVED',
                    'distance_remaining': 0.0,
                    'message': f"Tiba di {room_label}."
                })
            elif status == 5:
                self.nav_status.update({'state': 'CANCELED', 'message': f"Navigasi ke {room_label} dibatalkan."})
            else:
                self.nav_status.update({'state': 'ABORTED', 'message': f"Navigasi ke {room_label} terhenti (kode {status})."})

    def cancel_navigation(self):
        with self.lock:
            was_loc = self.localizing_active
            self.localizing_active = False
            handle = self.active_goal_handle
        if was_loc:
            self.cmd_vel_pub.publish(Twist())
            with self.lock:
                self.nav_status.update({'state': 'CANCELED', 'message': 'Auto-lokalisasi dihentikan.'})
            return True, "Auto-lokalisasi dihentikan."
        if handle is not None:
            handle.cancel_goal_async()
            return True, "Perintah pembatalan dikirim ke Nav2."
        return False, "Tidak ada navigasi aktif."

    def shutdown_jetson(self):
        self.cancel_navigation()
        for _ in range(3):
            self.cmd_vel_pub.publish(Twist())
            time.sleep(0.05)

        with self.lock:
            self.nav_status.update({
                'state': 'SHUTTING_DOWN',
                'message': 'Mematikan NVIDIA Jetson Xavier NX... Tunggu LED mati total sebelum memutus baterai.'
            })

        def _do_poweroff():
            time.sleep(1.5)
            subprocess.Popen(['sudo', '/bin/systemctl', 'poweroff'])

        threading.Thread(target=_do_poweroff, daemon=True).start()
        return True, "Perintah shutdown diterima. Tunggu 10-15 detik hingga LED board Jetson padam total."


HTML_LOGIN_PAGE = """<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Login Operator - RAMA Nav2</title>
<style>
  body { font-family: system-ui, -apple-system, sans-serif; background: #0f172a; color: #f8fafc; margin: 0; display: flex; align-items: center; justify-content: center; min-height: 100vh; padding: 16px; }
  .login-card { background: #1e293b; border: 1px solid #334155; border-radius: 12px; padding: 24px; width: 100%; max-width: 360px; box-shadow: 0 10px 25px rgba(0,0,0,0.4); }
  h2 { margin: 0 0 6px 0; color: #38bdf8; font-size: 1.3rem; }
  p { margin: 0 0 18px 0; color: #94a3b8; font-size: 0.85rem; }
  label { display: block; font-size: 0.82rem; color: #cbd5e1; margin-bottom: 4px; }
  input { width: 100%; box-sizing: border-box; padding: 10px; margin-bottom: 14px; border-radius: 6px; border: 1px solid #475569; background: #0f172a; color: #fff; font-size: 0.95rem; }
  button { width: 100%; padding: 10px; border: none; border-radius: 6px; background: #0284c7; color: #fff; font-weight: 700; font-size: 0.95rem; cursor: pointer; }
  button:hover { background: #0369a1; }
  .err { color: #fca5a5; background: #7f1d1d; border: 1px solid #ef4444; padding: 8px 10px; border-radius: 6px; font-size: 0.83rem; margin-bottom: 12px; display: none; }
</style>
</head>
<body>
<div class="login-card">
  <h2>Akses Operator RAMABOT</h2>
  <p>Autentikasi diperlukan untuk kendali navigasi dan daya Jetson Xavier NX.</p>
  <div class="err" id="err-box"></div>
  <form onsubmit="doLogin(event)">
    <label for="user">Username</label>
    <input type="text" id="user" autocomplete="username" required>
    <label for="pass">Password</label>
    <input type="password" id="pass" autocomplete="current-password" required>
    <button type="submit">Masuk ke Dashboard</button>
  </form>
</div>
<script>
async function doLogin(e) {
  e.preventDefault();
  const errBox = document.getElementById('err-box');
  errBox.style.display = 'none';
  const res = await fetch('/api/login', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({
      username: document.getElementById('user').value,
      password: document.getElementById('pass').value
    })
  });
  const out = await res.json();
  if (out.ok) {
    window.location.href = '/';
  } else {
    errBox.innerText = out.message;
    errBox.style.display = 'block';
  }
}
</script>
</body>
</html>
"""


HTML_PAGE = """<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>RAMA Nav2 - Lantai 3 Magister Terapan Polines</title>
<style>
  body { font-family: system-ui, -apple-system, sans-serif; background: #0f172a; color: #f8fafc; margin: 0; padding: 16px; }
  .container { max-width: 820px; margin: auto; }
  .topbar { display: flex; justify-content: space-between; align-items: flex-start; gap: 10px; margin-bottom: 14px; }
  h1 { font-size: 1.35rem; margin: 0 0 4px 0; color: #38bdf8; }
  .sub { font-size: 0.88rem; color: #94a3b8; }
  .panel { background: #1e293b; border: 1px solid #334155; border-radius: 10px; padding: 14px; margin-bottom: 16px; }
  .status-box { display: flex; justify-content: space-between; align-items: center; flex-wrap: wrap; gap: 10px; }
  .badge { padding: 4px 10px; border-radius: 6px; font-weight: 700; font-size: 0.85rem; background: #0284c7; }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr)); gap: 12px; }
  .card { background: #1e293b; border: 1px solid #334155; border-radius: 10px; padding: 14px; }
  .card.home-card { border: 1px solid #f59e0b; background: #1e293b; }
  .card h3 { margin: 0 0 6px 0; font-size: 1.05rem; }
  .coords { font-family: monospace; font-size: 0.82rem; color: #cbd5e1; margin-bottom: 10px; }
  input { width: 100%; box-sizing: border-box; padding: 6px 8px; margin-bottom: 8px; border-radius: 6px; border: 1px solid #475569; background: #0f172a; color: #fff; }
  button { cursor: pointer; border: none; border-radius: 6px; padding: 8px 12px; font-weight: 600; font-size: 0.88rem; }
  .btn-go { background: #10b981; color: #052e16; width: 100%; margin-bottom: 6px; }
  .btn-home { background: #f59e0b; color: #451a03; width: 100%; margin-bottom: 6px; }
  .btn-loc { background: #8b5cf6; color: #fff; }
  .btn-go:disabled, .btn-home:disabled { background: #475569; color: #94a3b8; cursor: not-allowed; }
  .btn-save { background: #3b82f6; color: #fff; width: 100%; }
  .btn-stop { background: #ef4444; color: #fff; }
  .btn-power { background: #7f1d1d; border: 1px solid #ef4444; color: #fecaca; }
  .btn-logout { background: #334155; color: #e2e8f0; }
  .actions { display: flex; gap: 8px; flex-wrap: wrap; }
</style>
</head>
<body>
<div class="container">
  <div class="topbar">
    <div>
      <h1>RAMA Autonomous Room Navigation</h1>
      <div class="sub">Lantai 3 Gedung Magister Terapan Polines | Peta Aktif: <code>ramabot_map.yaml</code></div>
    </div>
    <button class="btn-logout" onclick="logout()">Keluar</button>
  </div>

  <div class="panel status-box">
    <div>
      <div><span class="badge" id="st-state">IDLE</span> <strong id="st-msg">Memuat status...</strong></div>
      <div style="font-size:0.85rem; color:#94a3b8; margin-top:6px;">
        Sisa Jarak: <strong id="st-dist">0.0</strong> m | Pose Robot (map): <span id="st-pose">-</span>
      </div>
    </div>
    <div class="actions">
      <button class="btn-loc" onclick="autoLocalize()">Auto-Lokalisasi & Pulang ke Home</button>
      <button class="btn-stop" onclick="cancelNav()">Hentikan</button>
      <button class="btn-power" onclick="shutdownJetson()">Matikan Jetson</button>
    </div>
  </div>

  <div class="grid" id="room-grid"></div>
</div>

<script>
async function authFetch(url, options = {}) {
  const res = await fetch(url, options);
  if (res.status === 401) {
    window.location.href = '/login';
    throw new Error('Unauthorized');
  }
  return res;
}

async function fetchState() {
  try {
    const res = await authFetch('/api/state');
    const data = await res.json();
    document.getElementById('st-state').innerText = data.status.state;
    document.getElementById('st-msg').innerText = data.status.message;
    document.getElementById('st-dist').innerText = data.status.distance_remaining;
    document.getElementById('st-pose').innerText = data.pose.valid
      ? `x=${data.pose.x}, y=${data.pose.y}, yaw=${data.pose.yaw_deg}° (cov=${data.pose.cov})`
      : 'TF belum siap';

    const grid = document.getElementById('room-grid');
    if (grid.children.length === 0) {
      for (const [id, r] of Object.entries(data.rooms)) {
        const isHome = (id === 'Home');
        const card = document.createElement('div');
        card.className = isHome ? 'card home-card' : 'card';
        card.innerHTML = `
          <h3 id="title-${id}">${r.label}</h3>
          <div class="coords" id="coord-${id}"></div>
          <input type="text" id="label-${id}" value="${r.label}" placeholder="Nama label titik">
          <button class="${isHome ? 'btn-home' : 'btn-go'}" id="go-${id}" onclick="goRoom('${id}')">
            ${isHome ? 'Kembali ke Homing Base' : 'Kirim ke Depan Pintu'}
          </button>
          <button class="btn-save" onclick="saveRoom('${id}')">Simpan Posisi Saat Ini</button>
        `;
        grid.appendChild(card);
      }
    }
    for (const [id, r] of Object.entries(data.rooms)) {
      document.getElementById(`title-${id}`).innerText = r.label;
      document.getElementById(`coord-${id}`).innerText = r.calibrated
        ? `Tersimpan: x=${r.x}, y=${r.y}`
        : 'Status: Belum dikalibrasi';
      document.getElementById(`go-${id}`).disabled = !r.calibrated;
    }
  } catch (e) {
    if (e.message !== 'Unauthorized') {
      document.getElementById('st-state').innerText = 'OFFLINE';
      document.getElementById('st-msg').innerText = 'Koneksi ke Jetson terputus (Sistem mati / reboot).';
    }
  }
}

async function autoLocalize() {
  const res = await authFetch('/api/auto_localize', {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({go_home: true})
  });
  const out = await res.json();
  if (!out.ok) alert(out.message);
  fetchState();
}

async function goRoom(id) {
  const res = await authFetch('/api/navigate', {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({room_id: id})
  });
  const out = await res.json();
  if (!out.ok) alert(out.message);
  fetchState();
}

async function saveRoom(id) {
  const label = document.getElementById(`label-${id}`).value.trim();
  const res = await authFetch('/api/save_waypoint', {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({room_id: id, label: label})
  });
  const out = await res.json();
  alert(out.message);
  fetchState();
}

async function cancelNav() {
  await authFetch('/api/cancel', {method: 'POST'});
  fetchState();
}

async function shutdownJetson() {
  if (!confirm('Yakin ingin mematikan (shutdown) NVIDIA Jetson Xavier NX sekarang?')) return;
  const res = await authFetch('/api/shutdown', {method: 'POST'});
  const out = await res.json();
  alert(out.message);
  fetchState();
}

async function logout() {
  await fetch('/api/logout', {method: 'POST'});
  window.location.href = '/login';
}

setInterval(fetchState, 1000);
fetchState();
</script>
</body>
</html>
"""


def make_handler(ros_node: RoomNavNode, auth_mgr: AuthManager):
    class DashboardHandler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _send_html(self, html_str: str, code=200):
            raw = html_str.encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _send_json(self, payload, code=200, extra_headers=None):
            raw = json.dumps(payload).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(raw)))
            if extra_headers:
                for k, v in extra_headers.items():
                    self.send_header(k, v)
            self.end_headers()
            self.wfile.write(raw)

        def _is_authenticated(self):
            return auth_mgr.is_valid_session(self.headers.get('Cookie', ''))

        def do_GET(self):
            if self.path == '/login':
                self._send_html(HTML_LOGIN_PAGE)
                return

            if not self._is_authenticated():
                if self.path.startswith('/api/'):
                    self._send_json({'ok': False, 'message': 'Sesi tidak valid. Silakan login.'}, code=401)
                else:
                    self.send_response(302)
                    self.send_header('Location', '/login')
                    self.end_headers()
                return

            if self.path == '/':
                self._send_html(HTML_PAGE)
            elif self.path == '/api/state':
                with ros_node.lock:
                    rooms_copy = json.loads(json.dumps(ros_node.waypoints))
                    status_copy = dict(ros_node.nav_status)
                self._send_json({
                    'pose': ros_node.get_current_pose(),
                    'rooms': rooms_copy,
                    'status': status_copy
                })
            else:
                self.send_error(404)

        def do_POST(self):
            length = int(self.headers.get('Content-Length', 0))
            body = json.loads(self.rfile.read(length).decode('utf-8')) if length > 0 else {}

            if self.path == '/api/login':
                client_ip = self.client_address[0]
                ok, token, msg = auth_mgr.authenticate(
                    str(body.get('username', '')),
                    str(body.get('password', '')),
                    client_ip
                )
                if ok:
                    cookie_val = f"rama_session={token}; Path=/; HttpOnly; SameSite=Strict; Max-Age={SESSION_TTL_SEC}"
                    self._send_json({'ok': True, 'message': msg}, extra_headers={'Set-Cookie': cookie_val})
                else:
                    self._send_json({'ok': False, 'message': msg}, code=401)
                return

            if self.path == '/api/logout':
                auth_mgr.revoke_session(self.headers.get('Cookie', ''))
                self._send_json(
                    {'ok': True},
                    extra_headers={'Set-Cookie': 'rama_session=deleted; Path=/; HttpOnly; SameSite=Strict; Max-Age=0'}
                )
                return

            if not self._is_authenticated():
                self._send_json({'ok': False, 'message': 'Akses ditolak. Silakan login terlebih dahulu.'}, code=401)
                return

            if self.path == '/api/save_waypoint':
                ok, msg = ros_node.record_room_waypoint(body.get('room_id', ''), body.get('label', ''))
                self._send_json({'ok': ok, 'message': msg})
            elif self.path == '/api/navigate':
                ok, msg = ros_node.navigate_to_room(body.get('room_id', ''))
                self._send_json({'ok': ok, 'message': msg})
            elif self.path == '/api/auto_localize':
                ok, msg = ros_node.start_auto_localize(bool(body.get('go_home', True)))
                self._send_json({'ok': ok, 'message': msg})
            elif self.path == '/api/cancel':
                ok, msg = ros_node.cancel_navigation()
                self._send_json({'ok': ok, 'message': msg})
            elif self.path == '/api/shutdown':
                ok, msg = ros_node.shutdown_jetson()
                self._send_json({'ok': ok, 'message': msg})
            else:
                self.send_error(404)

    return DashboardHandler


def main():
    parser = argparse.ArgumentParser(description='RAMA Room Navigation Web Dashboard')
    parser.add_argument('--set-auth', action='store_true', help='Atur username dan password operator baru')
    args, _ = parser.parse_known_args()

    if args.set_auth:
        user = input('Masukkan username baru [admin]: ').strip() or 'admin'
        pw1 = getpass.getpass('Masukkan password baru: ')
        pw2 = getpass.getpass('Ulangi password baru: ')
        if not pw1 or pw1 != pw2:
            print('Gagal: Password kosong atau tidak cocok.')
            return
        save_auth_credentials(user, pw1)
        print(f'Berhasil menyimpan kredensial operator "{user}" ke {AUTH_FILE}.')
        return

    rclpy.init()
    node = RoomNavNode()
    auth_mgr = AuthManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()

    server = ThreadingHTTPServer(('0.0.0.0', 8080), make_handler(node, auth_mgr))
    node.get_logger().info('Web Dashboard terproteksi berjalan di http://0.0.0.0:8080')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
