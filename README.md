<a id="top"></a>

<div align="center">

# 🤖 RAMA V3 — Robot Asisten Medis Autonomous

**Implementasi navigasi otonom berbasis ROS 2 Humble & Navigation2 (Nav2) pada platform fisik RAMA V3 untuk logistik dalam ruangan dan layanan resepsionis medis.**

![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20Hawksbill-22314E?logo=ros&logoColor=white)
![Nav2](https://img.shields.io/badge/Navigation2-Nav2-0A66C2)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04%20LTS-E95420?logo=ubuntu&logoColor=white)
![Jetson](https://img.shields.io/badge/NVIDIA-Jetson%20Xavier%20NX-76B900?logo=nvidia&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![ESP32](https://img.shields.io/badge/M5Stack-ESP32-E7352C)

[Arsitektur](#arsitektur) · [Rekayasa](#rekayasa) · [Struktur](#struktur) · [Quick Start](#quickstart) · [Troubleshooting](#troubleshooting)

</div>

---

## 📑 Daftar Isi

1. [Arsitektur Perangkat Keras & Komputasi](#arsitektur)
2. [Solusi Rekayasa & Kalibrasi Geometri Fisik](#rekayasa)
3. [Struktur Direktori Paket](#struktur)
4. [Quick Start](#quickstart)
5. [Troubleshooting](#troubleshooting)

---

<a id="arsitektur"></a>
## 1. Arsitektur Perangkat Keras & Komputasi

RAMA V3 menggunakan arsitektur komputasi terdistribusi dua tingkat (*two-tier architecture*) untuk memisahkan pemrosesan spasial berat dari kendali motor *real-time*.

| Subsistem | Spesifikasi & Konfigurasi | Peran Sistem |
| :--- | :--- | :--- |
| **High-Level Computer** | NVIDIA Jetson Xavier NX (`MODE_15W_6CORE` + `jetson_clocks`, Ubuntu 22.04 LTS, ROS 2 Humble) | Lokalisasi AMCL, SLAM, Costmap 2D, Global & Local Path Planning (Nav2), Visualisasi WebSocket |
| **Low-Level Controller** | M5Stack Core Grey (ESP32 @ 240 MHz) + Motor DC PG-45 + Driver BTS7960 | Kontrol kecepatan *closed-loop* PID dual-loop (kecepatan linier & *yaw* IMU MPU6886), pembacaan encoder |
| **Sensor LiDAR 2D** | Slamtec RPLIDAR A2M8 (`/dev/rplidar` @ 115200 bps, mode `Sensitivity`) | Pemindaian rintangan $360^\circ$ & lokalisasi berbasis peta |
| **Jembatan Serial** | `mapping_odom_bridge.py` (`/dev/m5stack` @ 115200 bps) | Konversi `/cmd_vel` (`CMD:v,w\n`) ke serial M5Stack & publikasi `/odom` serta TF `odom -> base_footprint` |
| **Visualisasi Headless** | Foxglove Bridge (WebSocket Port `8765`) | Monitoring peta, *costmap*, TF tree, dan pengiriman *2D Pose Estimate* / *2D Nav Goal* tanpa membebani GPU Jetson |

### 🗺️ Diagram Alur Data

```mermaid
flowchart LR
    subgraph HL["🧠 High-Level — Jetson Xavier NX"]
        direction TB
        LIDAR["RPLIDAR A2M8<br/>/dev/rplidar"] -->|"/scan_raw"| FILTER["scan_body_filter.py"]
        FILTER -->|"/scan"| NAV["Nav2<br/>AMCL · Costmap 2D · DWB"]
        NAV -->|"/cmd_vel"| BRIDGE["mapping_odom_bridge.py<br/>/dev/m5stack"]
        BRIDGE -->|"/odom + TF"| NAV
        NAV -.->|"WebSocket :8765"| FOX["Foxglove Bridge"]
    end
    subgraph LL["⚙️ Low-Level — M5Stack Core Grey (ESP32)"]
        direction TB
        ENC["Encoder + IMU MPU6886"] --> PID["PID dual-loop<br/>kecepatan linier + yaw"]
        PID --> DRV["Driver BTS7960"] --> MOT["Motor DC PG-45"]
    end
    BRIDGE <-->|"Serial 115200 bps<br/>CMD:v,w"| PID
```

### 🌳 Pohon TF

```mermaid
flowchart LR
    M["map"] -->|"AMCL / SLAM Toolbox"| O["odom"]
    O -->|"mapping_odom_bridge.py"| B["base_footprint"]
    B --> U["Frame URDF<br/>bodi & sensor"]
```

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<a id="rekayasa"></a>
## 2. Solusi Rekayasa & Kalibrasi Geometri Fisik

Selama pengujian pada perangkat keras fisik dengan dimensi dasar **50 cm × 57 cm**, diterapkan empat optimasi kritis:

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

* Dimensi fisik bodi ($0.57\text{ m} \times 0.50\text{ m}$) memiliki radius sirkumskrip sudut terluar $r_{\text{sudut}} = \sqrt{0.285^2 + 0.250^2} \approx 0.379\text{ m}$.
* Mengganti `robot_radius` lingkaran dengan `footprint: "[[0.285, 0.25], [0.285, -0.25], [-0.285, -0.25], [-0.285, 0.25]]"` dan menaikkan `inflation_radius: 0.48` m (`cost_scaling_factor: 3.0`) untuk mencegah sudut terluar bodi menyenggol rintangan saat bermanuver.

</details>

<details open>
<summary><b>3️⃣ Filter Spasial Pantulan Bodi & 8 Tiang Penyangga (<code>scan_body_filter.py</code>)</b></summary>

<br>

* Menyaring data mentah LiDAR (`/scan_raw`) di dalam batas kotak fisik robot ($\vert{}x\vert{} \le 0.30\text{ m}$, $\vert{}y\vert{} \le 0.265\text{ m}$) sebelum dipublikasikan ke `/scan`.
* Menghilangkan 8 titik pantulan palsu tiang penyangga struktur atas robot dari *local costmap* dan *global costmap*.

</details>

<details open>
<summary><b>4️⃣ Mitigasi <i>Blind Spot</i> Tiang Penyangga</b></summary>

<br>

* Mengaktifkan `observation_persistence: 2.0` detik pada `local_costmap` agar rintangan kecil yang sempat tertutup bayangan sudut tiang penyangga selama manuver belok tetap dipertahankan dalam peta lokal.

</details>

### 📌 Ringkasan Parameter Kunci

| Parameter | Nilai | Lokasi |
| :--- | :---: | :--- |
| `footprint` | `[[0.285, 0.25], [0.285, -0.25], [-0.285, -0.25], [-0.285, 0.25]]` | `nav2_params.yaml` (costmap) |
| `inflation_radius` | `0.48` m | `nav2_params.yaml` (inflation layer) |
| `cost_scaling_factor` | `3.0` | `nav2_params.yaml` (inflation layer) |
| `observation_persistence` | `2.0` s | `nav2_params.yaml` (local costmap) |
| Kotak filter bodi | $\vert{}x\vert{} \le 0.30$ m, $\vert{}y\vert{} \le 0.265$ m | `scripts/scan_body_filter.py` |
| Mode daya Jetson | `nvpmodel -m 2` (6-core) | Sistem operasi |

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<a id="struktur"></a>
## 3. Struktur Direktori Paket (`rama_navigation`)

```text
rama_navigation/
├── config/
│   ├── mapper_params_online_async.yaml   # Konfigurasi SLAM Toolbox
│   ├── my_controllers.yaml               # Konfigurasi diff_drive_controller (simulasi)
│   └── nav2_params.yaml                  # Parameter lengkap AMCL, Costmap, DWB, & Smoother
├── launch/
│   ├── robot_bringup_launch.py           # Bringup hardware: URDF, M5Stack bridge, RPLIDAR, scan filter, Foxglove
│   ├── nav2_launch.py                    # Bringup stack navigasi otonom Nav2 + Map Server + AMCL
│   ├── slam_launch.py                    # Pemetaan ruangan (SLAM)
│   └── sim_launch.py                     # Simulasi Gazebo & RViz
├── maps/
│   └── peta_ruangan.{yaml,pgm}           # Peta okupansi ruangan hasil SLAM
├── scripts/
│   ├── mapping_odom_bridge.py            # Node serial bidirectional Jetson <-> M5Stack Core Grey
│   └── scan_body_filter.py               # Filter LaserScan kotak bodi & 8 tiang penyangga
├── urdf/                                 # Model kinematik & visual Xacro/STL RAMABOT V3
├── CMakeLists.txt
└── package.xml
```

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<a id="quickstart"></a>
## 4. Quick Start

### ✅ Prasyarat

- [ ] Jetson Xavier NX dengan Ubuntu 22.04 LTS & ROS 2 Humble terpasang
- [ ] Nav2, SLAM Toolbox, dan Foxglove Bridge terpasang
- [ ] Perangkat `/dev/rplidar` dan `/dev/m5stack` terdeteksi
- [ ] Jetson & laptop monitoring berada pada jaringan yang sama

### 🔧 Build Workspace

```bash
cd ~/rama_nav_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select rama_navigation
source install/setup.bash
```

> [!TIP]
> Dengan `--symlink-install`, perubahan pada file `config/`, `launch/`, dan `scripts/` langsung berlaku tanpa *rebuild* ulang.

### 🚀 Pilih Mode Operasi

Jalankan setiap perintah pada terminal terpisah. Pada tiap terminal, jalankan dahulu `source ~/rama_nav_ws/install/setup.bash`.

<details>
<summary><b>🔌 A. Bringup Hardware</b> (wajib untuk robot fisik)</summary>

<br>

```bash
sudo nvpmodel -m 2 && sudo jetson_clocks
ros2 launch rama_navigation robot_bringup_launch.py
```

Menjalankan: URDF, jembatan serial M5Stack, RPLIDAR, filter scan bodi, dan Foxglove Bridge.

</details>

<details>
<summary><b>🧭 B. Navigasi Otonom (Nav2 + AMCL)</b></summary>

<br>

```bash
ros2 launch rama_navigation nav2_launch.py
```

Lalu buka **Foxglove Studio** → *Open connection* → *Foxglove WebSocket* → `ws://<IP_JETSON>:8765`, kemudian:

1. Kirim **2D Pose Estimate** untuk menginisialisasi AMCL.
2. Kirim **2D Nav Goal** untuk memulai navigasi.

</details>

<details>
<summary><b>🗺️ C. Pemetaan Ruangan (SLAM)</b></summary>

<br>

```bash
ros2 launch rama_navigation slam_launch.py
```

Simpan peta setelah seluruh ruangan terpindai:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/rama_nav_ws/src/rama_navigation/maps/peta_ruangan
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

<a id="troubleshooting"></a>
## 5. Troubleshooting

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
<summary><b>🌐 Foxglove tidak bisa terhubung</b></summary>

<br>

```bash
ss -tlnp | grep 8765      # port WebSocket harus LISTEN
hostname -I               # pastikan IP Jetson benar & satu jaringan dengan laptop
```

</details>

<details>
<summary><b>🧱 Robot menyenggol rintangan di sudut bodi</b></summary>

<br>

Periksa kembali `footprint` poligon (bukan `robot_radius`), `inflation_radius: 0.48`, dan `cost_scaling_factor: 3.0` pada `nav2_params.yaml`.

</details>

> [!NOTE]
> Parameter pada dokumen ini dikalibrasi untuk dimensi bodi **50 cm × 57 cm**. Jika dimensi atau posisi tiang penyangga berubah, perbarui `footprint`, `inflation_radius`, dan kotak filter pada `scan_body_filter.py`.

<div align="right"><a href="#top">⬆ kembali ke atas</a></div>

---

<div align="center">

**RAMA V3 — Robot Asisten Medis Autonomous** · ROS 2 Humble · Navigation2

</div>
