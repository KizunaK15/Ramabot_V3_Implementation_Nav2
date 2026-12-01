<a id="top"></a>

<div align="center">

# 🤖 RAMABOT V3 — Sistem Navigasi Otonom ROS 2 Nav2 & Peta Hibrida Metrik–Semantik

**Navigasi otonom berbasis ROS 2 Humble & Navigation2 (Nav2) untuk RAMABOT V3 (Robot Asisten Medis Autonomous) pada NVIDIA Jetson Xavier NX, dengan *dual-role* HTTPS web dashboard waypoint semantik dan operasi otomatis saat *booting*.**

![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20Hawksbill-22314E?logo=ros&logoColor=white)
![Nav2](https://img.shields.io/badge/Navigation2-Nav2-0A66C2)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20LTS-E95420?logo=ubuntu&logoColor=white)
![Jetson](https://img.shields.io/badge/NVIDIA-Jetson%20Xavier%20NX-76B900?logo=nvidia&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![ESP32](https://img.shields.io/badge/M5Stack-ESP32-E7352C)
![LiDAR](https://img.shields.io/badge/LiDAR-RPLIDAR%20A2M8%20%7C%20Unitree%20L1-555555)

[Arsitektur](#arsitektur) · [Rekayasa](#rekayasa) · [Waypoint](#waypoint) · [Struktur](#struktur) · [Quick Start](#quickstart) · [Daya & Shutdown](#daya) · [Troubleshooting](#troubleshooting)

</div>

---

## 📑 Daftar Isi

1. [Arsitektur Perangkat Keras & Lunak](#arsitektur)
2. [Solusi Rekayasa & Kalibrasi Geometri Fisik](#rekayasa)
3. [Koordinat Waypoint Semantik Terkalibrasi](#waypoint)
4. [Struktur Direktori Paket](#struktur)
5. [Quick Start: Kompilasi & Pengoperasian](#quickstart)
6. [Proteksi Daya & Shutdown Aman](#daya)
7. [Troubleshooting](#troubleshooting)

---

## 🎯 Latar Belakang

Repositori ini berisi implementasi perangkat lunak navigasi otonom RAMABOT V3 dan dikembangkan sebagai bagian dari **penelitian komparatif konfigurasi penempatan sensor Slamtec RPLIDAR A2M8 (2D LiDAR) dan Unitree L1 (4D LiDAR)** di lingkungan dalam ruangan, yaitu **Lantai 3 Gedung Magister Terapan (MST) Politeknik Negeri Semarang**.

---

<a id="arsitektur"></a>
## 1. Arsitektur Perangkat Keras & Lunak

RAMABOT V3 menggunakan arsitektur komputasi terdistribusi dua tingkat (*two-tier architecture*) untuk memisahkan pemrosesan spasial berat dari kendali motor *real-time*.

| Subsistem | Spesifikasi & Konfigurasi | Peran Sistem |
| :--- | :--- | :--- |
| **High-Level Computer** | NVIDIA Jetson Xavier NX (`MODE_15W_6CORE` + `jetson_clocks`, Ubuntu 22.04 LTS, ROS 2 Humble, Wi-Fi SSID `Ramabot`, mDNS `ramabotv3-xavier.local`) | Lokalisasi AMCL, SLAM, Costmap 2D, Global & Local Path Planning (Nav2), *dual-role* HTTPS dashboard, dan visualisasi WebSocket |
| **Low-Level Controller** | M5Stack Core Grey (ESP32 @ 240 MHz) + Motor DC PG-45 + Driver BTS7960 24V, penggerak diferensial 2 roda aktif | Kontrol kecepatan *closed-loop* PID dual-loop (kecepatan linier & *heading* IMU MPU6886), pembacaan encoder |
| **Sensor LiDAR 2D** | Slamtec RPLIDAR A2M8 (`/dev/rplidar` @ 115200 bps, mode `Sensitivity`) | Pemindaian rintangan $360^\circ$ & lokalisasi berbasis peta |
| **Jembatan Serial** | `mapping_odom_bridge.py` (`/dev/m5stack` @ 115200 bps) | Konversi `/cmd_vel` (`CMD:v,w\n`) ke serial M5Stack & publikasi `/odom` serta TF `odom -> base_footprint` |
| **Visualisasi Headless** | Foxglove Bridge (`ws://ramabotv3-xavier.local:8765` atau `ws://<IP-Jetson>:8765`) | Monitoring peta, *costmap*, TF tree, dan pengiriman *2D Pose Estimate* / *2D Nav Goal* tanpa membebani GPU Jetson |
| **Antarmuka Pengguna** | *Dual-Role* HTTPS Web Dashboard (port `8080`, TLS 1.2+ dengan `--auto-cert`) | Pemisahan peran **Operator** (`/` untuk pengantaran ruangan) dan **Admin** (`/admin` untuk kalibrasi, *auto-localization*, penguncian uji, & *safe shutdown*) |

### 🗺️ Diagram Alur Sistem

```mermaid
flowchart LR
    subgraph OP["👤 Pengguna (Admin & Operator)"]
        direction TB
        WEB["HTTPS Web Dashboard :8080<br/>Admin (/admin) · Operator (/)"]
        FOXC["Foxglove Studio<br/>ws://ramabotv3-xavier.local:8765"]
    end
    subgraph HL["🧠 High-Level — Jetson Xavier NX"]
        direction TB
        LIDAR["RPLIDAR A2M8<br/>/dev/rplidar"] -->|"/scan_raw"| FILTER["scan_body_filter.py"]
        FILTER -->|"/scan"| NAV["Nav2<br/>AMCL · Costmap 2D · DWB"]
        NAV -->|"/cmd_vel"| BRIDGE["Jembatan Serial<br/>odometri · /dev/m5stack"]
        BRIDGE -->|"/odom + TF"| NAV
    end
    subgraph LL["⚙️ Low-Level — M5Stack Core Grey (ESP32)"]
        direction TB
        ENC["Encoder + IMU MPU6886"] --> PID["PID dual-loop<br/>kecepatan linier + yaw"]
        PID --> DRV["Driver BTS7960"] --> MOT["Motor DC PG-45"]
    end
    WEB -->|"goal waypoint · cancel · auto-lokalisasi"| NAV
    NAV -.->|"Foxglove Bridge"| FOXC
    BRIDGE <-->|"Serial 115200 bps<br/>CMD:v,w"| PID
```

### 🌳 Pohon TF

```mermaid
flowchart LR
    M["map"] -->|"AMCL / SLAM Toolbox"| O["odom"]
    O -->|"jembatan serial odometri"| B["base_footprint"]
    B --> U["Frame URDF<br/>bodi & sensor"]
```

### 📦 Berkas Utama Paket (`src/rama_navigation`)

| Berkas | Fungsi |
| :--- | :--- |
| `config/nav2_params.yaml` | Konfigurasi AMCL (`max_particles: 6000`), DWB Local Planner ($295$ sampel lintasan), NavfnPlanner (A*), dan Costmap 2D (`inflation_radius: 0.40`) |
| `launch/robot_bringup_launch.py` | Inisialisasi serial odometri, sensor LiDAR, filter bodi, URDF/TF, dan Foxglove Bridge |
| `launch/nav2_launch.py` | Peluncuran `map_server`, `amcl`, `planner_server`, `controller_server`, `behavior_server`, dan `bt_navigator` |
| `launch/autostart_rama_launch.py` | *Master launch* bertahap ($t = 0\text{ s}, 4\text{ s}, 7\text{ s}$) untuk eksekusi otomatis saat *booting* via `systemd` (meluncurkan dashboard dengan `--host 0.0.0.0 --port 8080 --auto-cert`) |
| `scripts/room_nav_dashboard.py` | Antarmuka web lokal HTTPS terenkripsi berbasis RBAC (`admin` & `operator`) dengan PBKDF2-HMAC-SHA256 (`310.000` iterasi), penyimpanan atomik, dan sinkronisasi otomatis SAN sertifikat TLS |
| `scripts/scan_body_filter.py` | Penyaring pantulan bodi dan 8 tiang penyangga dari data LiDAR |

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<a id="rekayasa"></a>
## 2. Solusi Rekayasa & Kalibrasi Geometri Fisik

Selama pengujian pada perangkat keras fisik dengan dimensi dasar **57 cm × 50 cm**, diterapkan empat optimasi kritis:

<details open>
<summary><b>1️⃣ Aktivasi Penuh 6-Core Jetson Xavier NX (<code>nvpmodel -m 2</code>)</b></summary>

<br>

Menghilangkan *CPU starvation* dan peringatan `Control loop missed its desired rate of 10.0000Hz` pada `controller_server` saat perhitungan trajektori DWB berlangsung paralel dengan AMCL.

```bash
sudo nvpmodel -m 2     # MODE_15W_6CORE
sudo jetson_clocks     # kunci frekuensi CPU/GPU maksimum
sudo nvpmodel -q       # verifikasi mode aktif
```

</details>

<details open>
<summary><b>2️⃣ Pemodelan Poligon Footprint & Inflation Radius</b></summary>

<br>

- Dimensi fisik bodi ($0.57\text{ m} \times 0.50\text{ m}$) memiliki radius sirkumskrip sudut terluar $r_{\text{sudut}} = \sqrt{0.285^2 + 0.250^2} \approx 0.379\text{ m}$.
- Mengganti `robot_radius` lingkaran dengan `footprint: "[[0.285, 0.25], [0.285, -0.25], [-0.285, -0.25], [-0.285, 0.25]]"` dan mengatur `inflation_radius: 0.40` m (`cost_scaling_factor: 3.0`) untuk mencegah sudut terluar bodi menyenggol rintangan saat bermanuver.

</details>

<details open>
<summary><b>3️⃣ Filter Spasial Pantulan Bodi & 8 Tiang Penyangga (<code>scan_body_filter.py</code>)</b></summary>

<br>

- Menyaring data mentah LiDAR (`/scan_raw`) di dalam batas kotak fisik robot ($\vert{}x\vert{} \le 0.30\text{ m}$, $\vert{}y\vert{} \le 0.265\text{ m}$) sebelum dipublikasikan ke `/scan`.
- Menghilangkan 8 titik pantulan palsu tiang penyangga struktur atas robot dari *local costmap* dan *global costmap*.

</details>

<details open>
<summary><b>4️⃣ Mitigasi <i>Blind Spot</i> Tiang Penyangga</b></summary>

<br>

- Mengaktifkan `observation_persistence: 2.0` detik pada `local_costmap` agar rintangan kecil yang sempat tertutup bayangan sudut tiang penyangga selama manuver belok tetap dipertahankan dalam peta lokal.

</details>

### 📌 Ringkasan Parameter Kunci

| Parameter | Nilai | Lokasi |
| :--- | :---: | :--- |
| `footprint` | `[[0.285, 0.25], [0.285, -0.25], [-0.285, -0.25], [-0.285, 0.25]]` | `nav2_params.yaml` (costmap) |
| `inflation_radius` | `0.40` m | `nav2_params.yaml` (inflation layer) |
| `cost_scaling_factor` | `3.0` | `nav2_params.yaml` (inflation layer) |
| `observation_persistence` | `2.0` s | `nav2_params.yaml` (local costmap) |
| `max_particles` (AMCL) | `6000` | `nav2_params.yaml` (amcl) |
| Kotak filter bodi | $\vert{}x\vert{} \le 0.30$ m, $\vert{}y\vert{} \le 0.265$ m | `scripts/scan_body_filter.py` |
| Mode daya Jetson | `nvpmodel -m 2` (6-core) | Sistem operasi |

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<a id="waypoint"></a>
## 3. Koordinat Waypoint Semantik Terkalibrasi (`ramabot_map.yaml`)

Peta statis referensi menggunakan resolusi $0{,}05\text{ m/piksel}$ ($641 \times 456\text{ piksel}$). Berkas waypoint disimpan secara persisten di luar workspace `colcon` pada `~/ramabot_waypoints/classrooms_waypoints.yaml`.

| ID Titik | Label Semantik (Gedung MST Lt. 3) | $x$ [m] | $y$ [m] | $q_z$ | $q_w$ | Keterangan |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| `Home` | **Homing Position (Base)** | `0.908` | `-2.923` | `0.73379` | `0.67938` | Titik awal/akhir siklus navigasi |
| `R_MST_3_03` | **R MST 3.03** | `12.180` | `1.346` | `0.74064` | `0.67190` | Menghadap ambang pintu R MST 3.03 |
| `R_MST_3_04` | **R MST 3.04** | `15.560` | `1.360` | `0.70711` | `0.70711` | Menghadap ambang pintu R MST 3.04 |
| `R_MST_3_05` | **R MST 3.05** | `15.438` | `-1.180` | `-0.66077` | `0.75059` | Menghadap ambang pintu R MST 3.05 |
| `R_MST_3_06` | **R MST 3.06** | `12.373` | `-1.314` | `-0.71808` | `0.69596` | Menghadap ambang pintu R MST 3.06 |

> [!NOTE]
> `ID Titik` memakai garis bawah (`R_MST_3_03`) karena menjadi kunci pada berkas YAML, sedangkan label yang tampil di dashboard ditulis `R MST 3.03`.

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<a id="struktur"></a>
## 4. Struktur Direktori Paket (`rama_navigation`)

```text
rama_navigation/
├── config/
│   ├── mapper_params_online_async.yaml   # Konfigurasi SLAM Toolbox
│   ├── my_controllers.yaml               # Konfigurasi diff_drive_controller (simulasi)
│   ├── nav2_params.yaml                  # Parameter AMCL, Costmap, DWB, Planner, & Smoother
│   └── nav2_view.rviz                    # Konfigurasi tampilan RViz2 untuk Nav2
├── launch/
│   ├── robot_bringup_launch.py           # Bringup hardware: URDF, serial odometri, RPLIDAR, filter scan, Foxglove
│   ├── nav2_launch.py                    # Stack navigasi otonom Nav2 + Map Server + AMCL
│   ├── autostart_rama_launch.py          # Master launch bertahap untuk autostart systemd (HTTPS + --auto-cert)
│   ├── slam_launch.py                    # Pemetaan ruangan (SLAM)
│   └── sim_launch.py                     # Simulasi Gazebo & RViz
├── maps/
│   ├── ramabot_map.{yaml,pgm}            # Peta referensi navigasi (Lantai 3 MST)
│   ├── peta_ruangan.{yaml,pgm}           # Peta ruangan hasil SLAM
│   └── my_room_map.{yaml,pgm}            # Peta ruangan tambahan
├── meshes/                               # Mesh visual STL: base_link, link0 – link5
├── scripts/
│   ├── mapping_odom_bridge.py            # Node serial bidirectional Jetson <-> M5Stack Core Grey
│   ├── mcu_odometry_node.py              # Node odometri MCU
│   ├── scan_body_filter.py               # Filter LaserScan kotak bodi & 8 tiang penyangga
│   └── room_nav_dashboard.py             # Dual-role HTTPS web dashboard (Admin & Operator, port 8080)
├── urdf/                                 # Model kinematik & visual Xacro RAMABOT V3
│   ├── robot.urdf.xacro                  # Berkas utama
│   ├── robot_core.xacro  lidar.xacro  face.xacro
│   └── gazebo_control.xacro  ros2_control.xacro  inertial_macros.xacro
├── worlds/
│   └── mapping_room.world                # Dunia Gazebo untuk pemetaan
├── CMakeLists.txt
└── package.xml
```

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<a id="quickstart"></a>
## 5. Quick Start: Kompilasi & Pengoperasian

### ✅ Prasyarat

- [ ] Jetson Xavier NX dengan Ubuntu 22.04 LTS & ROS 2 Humble terpasang
- [ ] Nav2, SLAM Toolbox, Foxglove Bridge, dan `avahi-daemon` terpasang
- [ ] Perangkat `/dev/rplidar` dan `/dev/m5stack` terdeteksi
- [ ] Jetson & perangkat monitoring terhubung pada Wi-Fi **`Ramabot`**

### 📥 Unduh & Build

```bash
mkdir -p ~/rama_nav_ws/src && cd ~/rama_nav_ws/src
git clone [https://github.com/KizunaK15/Ramabot_V3_Implementation_Nav2.git](https://github.com/KizunaK15/Ramabot_V3_Implementation_Nav2.git) rama_navigation

cd ~/rama_nav_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select rama_navigation
source install/setup.bash
```

> [!TIP]
> Dengan `--symlink-install`, perubahan pada berkas `config/`, `launch/`, dan `scripts/` langsung berlaku tanpa *rebuild* ulang.

Pada tiap terminal baru, jalankan dahulu `source ~/rama_nav_ws/install/setup.bash`.

### 🔐 Pengaturan Akun Dual-Role Dashboard (`admin` & `operator`)

Sebelum menjalankan dashboard untuk pertama kali, wajib dibuat dua akun dengan peran terpisah (`admin` dan `operator`, kata sandi minimal 12 karakter). Kredensial disimpan terenkripsi (`PBKDF2-HMAC-SHA256`, `310.000` iterasi) pada `~/ramabot_waypoints/dashboard_auth.json` dengan izin `0600`:

```bash
ros2 run rama_navigation room_nav_dashboard.py --set-auth admin
ros2 run rama_navigation room_nav_dashboard.py --set-auth operator
```

| Peran | Rute Web | Hak Akses Utama |
| :--- | :---: | :--- |
| **`admin`** | `/admin` | Telemetri lengkap (pose TF, kovariansi AMCL, RAM, suhu Jetson), kalibrasi waypoint, `Reinitialize AMCL`, penguncian panel operator saat pengambilan data, navigasi, dan *safe shutdown* Jetson |
| **`operator`** | `/` | Antarmuka klinis ringkas untuk memilih tujuan pengantaran ruangan (`R MST 3.03` – `R MST 3.06`, `Home`) dan tombol **Hentikan Robot** (otomatis terkunci saat mode uji diaktifkan Admin) |

> [!CAUTION]
> Berkas `dashboard_auth.json` dan direktori `certs/` berada di `~/ramabot_waypoints/` (di luar repositori) dan **tidak boleh** di-*commit* ke Git.

### 🚀 Pilih Mode Operasi

<details open>
<summary><b>🤖 A. Mode Otomatis (systemd Autostart — HTTPS LAN & Android)</b></summary>

<br>

```bash
sudo systemctl enable --now rama-navigation.service
sudo systemctl status rama-navigation.service

# Cek daftar alamat HTTPS aktif (IP DHCP Wi-Fi "Ramabot" dan mDNS .local)
for ip in $(hostname -I); do echo "https://${ip}:8080"; done
echo "https://$(hostname).local:8080"
```

1. Hubungkan perangkat ke Wi-Fi **`Ramabot`**. Pada perangkat **Android**, pilih **Tetap terhubung (*Keep Wi-Fi connection*)** jika muncul notifikasi jaringan tanpa akses internet agar lalu lintas tidak dialihkan ke data seluler.
2. Buka salah satu URL **`https://...`** di atas (pada peringatan sertifikat *self-signed*, pilih **Advanced $\rightarrow$ Proceed**), lalu masuk sebagai **`admin`** atau **`operator`**.

```mermaid
flowchart LR
    A["Buka HTTPS Dashboard<br/>https://<IP-Jetson>:8080"] --> B["Login RBAC<br/>Admin / Operator"]
    B --> C["Admin Console (/admin)<br/>Reinitialize AMCL & cek kovariansi"]
    C --> D["Kunci Panel Operator<br/>(saat pengambilan data n=5)"]
    D --> E["Pilih waypoint<br/>R MST 3.03 – 3.06"]
    E --> F["Nav2 menavigasi robot"]
    F --> G["Kembali ke Home"]
```

</details>

<details>
<summary><b>🛠️ B. Mode Manual (Pengujian & Perekaman Data)</b></summary>

<br>

Hentikan layanan otomatis terlebih dahulu agar tidak ada *node* ganda, lalu jalankan setiap perintah pada terminal terpisah:

```bash
sudo systemctl stop rama-navigation.service
```

```bash
# Terminal 1: Bringup Hardware & Sensor
sudo nvpmodel -m 2 && sudo jetson_clocks
ros2 launch rama_navigation robot_bringup_launch.py
```

```bash
# Terminal 2: Stack Nav2 & AMCL
ros2 launch rama_navigation nav2_launch.py
```

```bash
# Terminal 3: Dual-Role HTTPS Web Dashboard dengan Auto-Sync Sertifikat TLS
ros2 run rama_navigation room_nav_dashboard.py --host 0.0.0.0 --port 8080 --auto-cert
```

Alternatif visualisasi tanpa dashboard: buka **Foxglove Studio** $\rightarrow$ *Open connection* $\rightarrow$ *Foxglove WebSocket* $\rightarrow$ `ws://ramabotv3-xavier.local:8765`, lalu kirim **2D Pose Estimate** untuk menginisialisasi AMCL dan **2D Nav Goal** untuk memulai navigasi.

</details>

<details>
<summary><b>🗺️ C. Pemetaan Ruangan (SLAM)</b></summary>

<br>

```bash
ros2 launch rama_navigation slam_launch.py
```

Simpan peta setelah seluruh ruangan terpindai. Gunakan nama baru agar peta referensi `ramabot_map` tidak tertimpa:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/rama_nav_ws/src/rama_navigation/maps/peta_baru
```

</details>

<details>
<summary><b>🧪 D. Simulasi (Gazebo & RViz)</b></summary>

<br>

```bash
ros2 launch rama_navigation sim_launch.py
```

</details>

### 🔍 Verifikasi Cepat

```bash
ros2 topic hz /scan                      # pastikan scan terfilter aktif
ros2 topic echo /odom --once             # pastikan odometri dari M5Stack masuk
ros2 run tf2_tools view_frames           # periksa pohon TF -> frames.pdf
ros2 lifecycle get /controller_server    # status node Nav2
```

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<a id="daya"></a>
## 6. Proteksi Daya & Shutdown Aman

| Metode | Mekanisme |
| :--- | :--- |
| **Admin Console Dashboard** (terautentikasi) | Tombol **Shutdown Jetson** pada `https://<IP-Jetson>:8080/admin` membatalkan navigasi aktif, lalu mengeksekusi `sudo /bin/systemctl poweroff`. |
| **Tombol Fisik GPIO** (opsional) | Daemon `/usr/local/bin/jetson_shutdown_button.py` (`jetson-shutdown-button.service`) memantau *push-button Normally Open* pada **Pin 29 (GPIO01)** dan **Pin 30 (GND)** dengan durasi tekan-tahan **$2{,}0\text{ detik}$** untuk mencegah *shutdown* tidak sengaja akibat getaran robot. |

> [!WARNING]
> Selalu matikan Jetson lewat Admin Console dashboard atau tombol fisik sebelum memutus daya baterai, agar sistem berkas dan data kalibrasi tidak rusak.

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<a id="troubleshooting"></a>
## 7. Troubleshooting

<details>
<summary><b>⚠️ Peringatan <code>Control loop missed its desired rate of 10.0000Hz</code></b></summary>

<br>

Pastikan Jetson berada pada mode 6-core penuh:

```bash
sudo nvpmodel -q          # harus menunjukkan MODE_15W_6CORE
sudo jetson_clocks
```

</details>

<details>
<summary><b>🔌 <code>/dev/rplidar</code> atau <code>/dev/m5stack</code> tidak ditemukan</b></summary>

<br>

```bash
ls -l /dev/rplidar /dev/m5stack
groups | grep dialout || sudo usermod -aG dialout $USER   # logout/login ulang setelahnya
```

Periksa kabel USB dan aturan `udev` yang membuat *symlink* perangkat.

</details>

<details>
<summary><b>📱 Dashboard tidak bisa diakses dari Android atau setelah ganti jaringan Wi-Fi</b></summary>

<br>

1. Pastikan menggunakan awalan protokol **`https://`** (bukan `http://`) dan alamat IP aktif dari `hostname -I`.
2. Pada Android, pastikan opsi **Tetap terhubung (*Keep Wi-Fi connection*)** dipilih pada Wi-Fi `Ramabot` atau matikan sementara data seluler.
3. Jika IP DHCP baru saja berubah saat Jetson sudah menyala, paksa regenerasi SAN sertifikat TLS dan buka port firewall:

```bash
rm -f ~/ramabot_waypoints/certs/cert.pem.san
sudo systemctl restart rama-navigation.service
ss -tlnp | grep -E '8765|8080'
```

</details>

<details>
<summary><b>🔑 Gagal memulai layanan karena error <code>Harus ada akun admin dan operator</code></b></summary>

<br>

Kedua peran (`admin` dan `operator`) wajib terdaftar di `~/ramabot_waypoints/dashboard_auth.json`. Buat ulang akun yang kurang lalu *restart* layanan:

```bash
ros2 run rama_navigation room_nav_dashboard.py --set-auth admin
ros2 run rama_navigation room_nav_dashboard.py --set-auth operator
sudo systemctl restart rama-navigation.service
```

</details>

<details>
<summary><b>🔁 Node atau topik ganda saat mode manual</b></summary>

<br>

Layanan otomatis dan peluncuran manual tidak boleh berjalan bersamaan:

```bash
sudo systemctl stop rama-navigation.service
ros2 node list | sort | uniq -d     # tidak boleh ada nama node yang muncul dua kali
```

</details>

<details>
<summary><b>🧱 Robot menyenggol rintangan di sudut bodi</b></summary>

<br>

Periksa kembali `footprint` poligon (bukan `robot_radius`), `inflation_radius: 0.40`, dan `cost_scaling_factor: 3.0` pada `nav2_params.yaml`.

</details>

> [!NOTE]
> Parameter pada dokumen ini dikalibrasi untuk dimensi bodi **57 cm × 50 cm**. Jika dimensi atau posisi tiang penyangga berubah, perbarui `footprint`, `inflation_radius`, dan kotak filter pada `scan_body_filter.py`.

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<div align="center">

**RAMABOT V3 — Robot Asisten Medis Autonomous** · ROS 2 Humble · Navigation2 · Politeknik Negeri Semarang

</div>
