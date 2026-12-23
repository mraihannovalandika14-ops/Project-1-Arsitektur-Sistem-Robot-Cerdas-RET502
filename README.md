# Project 1 — Arsitektur Sistem Robot Cerdas (RET502)

## 1. Pendahuluan

Project ini merupakan implementasi simulasi robot mobile otonom untuk mata kuliah **Arsitektur Sistem Robot Cerdas (RET502)**. Sistem dikembangkan menggunakan **ROS 2 Jazzy** dan **Gazebo Harmonic**.

Robot dirancang untuk mengikuti lintasan pada arena KKI, melewati gerbang yang dibentuk oleh marker merah dan hijau, mengamati objek menggunakan kamera, mengambil dokumentasi objek pada titik tertentu, kemudian bergerak menuju titik docking berupa bola biru. Pergerakan dan status sistem dapat diamati melalui RViz serta topik ROS 2 yang disediakan.

> **Catatan:** Deskripsi ini dibuat berdasarkan file yang terdapat pada repository. Arena yang didefinisikan di file `worlds/kki_field.sdf` berukuran 4 × 4 meter; gambar instruksi tugas pada E-Learning menunjukkan rancangan lintasan dengan ukuran 60 × 30. Pastikan kesesuaian arena ini dengan instruksi/demonstrasi kelompok sebelum README dikumpulkan.

## 2. Tujuan Praktik

- Membangun simulasi robot mobile menggunakan ROS 2 dan Gazebo.
- Memahami struktur model robot dan deskripsi URDF/Xacro.
- Mengembangkan navigasi otonom untuk mengikuti lintasan dan melewati gerbang.
- Menggunakan kamera simulasi dan OpenCV untuk mendeteksi objek berdasarkan warna.
- Memvisualisasikan robot, lintasan, dan status navigasi.
- Melakukan pendekatan ke titik docking dan menghentikan robot.
- Mendokumentasikan hasil simulasi dan deteksi objek.

## 3. Teknologi dan Perangkat

| Teknologi / Komponen | Peran dalam Project |
|---|---|
| ROS 2 Jazzy | Middleware dan integrasi node robot |
| Gazebo Harmonic | Simulasi fisika, arena, robot, dan sensor |
| RViz2 | Visualisasi model robot, TF, lintasan, dan marker |
| URDF / Xacro | Deskripsi struktur dan komponen robot |
| C++ | Implementasi node navigasi otonom |
| OpenCV | Pemrosesan citra dan deteksi objek berbasis warna |
| `ros_gz_sim` dan `ros_gz_bridge` | Menjalankan simulasi Gazebo serta menghubungkan topic Gazebo dengan ROS 2 |
| GitHub | Penyimpanan source code dan dokumentasi |

## 4. Gambaran Sistem

Robot menggunakan konfigurasi **differential drive**, yaitu dua roda penggerak utama di sisi kiri dan kanan, serta dua caster untuk menjaga keseimbangan. Model robot juga memiliki kamera RGB di bagian depan.

Sistem menerima citra kamera dan data odometri, kemudian node navigasi menghitung perintah kecepatan untuk mengarahkan robot. Perintah gerak dikirim melalui topic `/cmd_vel`.

Secara garis besar, alur sistem adalah:

1. Gazebo menjalankan arena dan model robot.
2. Sensor kamera mengirim citra ke ROS 2.
3. Node `autonomous_navigator` memproses citra menggunakan OpenCV dan menerima odometri.
4. Node menentukan state navigasi dan menerbitkan perintah gerak.
5. Robot mengikuti gerbang lintasan, menuju titik pengambilan foto, lalu melakukan docking.
6. RViz menampilkan model, TF, path, dan marker arena.

## 5. Model Robot

Model robot terdapat pada `urdf/robot.urdf.xacro`.

Spesifikasi yang didefinisikan pada model:
- Sasis berbentuk silinder dengan diameter 18 cm dan tinggi 10 cm.
- Dua roda penggerak dengan radius 4 cm.
- Dua caster berbentuk bola sebagai roda bebas.
- Kamera RGB di bagian depan robot.
- Plugin Gazebo untuk differential drive, odometri, joint state, dan kamera simulasi.

## 6. Arena dan Lintasan

Arena disimpan pada `worlds/kki_field.sdf`. File tersebut mendefinisikan arena darat, permukaan, grid, dinding, gerbang, obstacle berwarna, dan titik docking.

Node navigasi memiliki sepuluh definisi gerbang yang digunakan untuk mengikuti lintasan. Robot bergerak melalui beberapa bagian rute, kembali melalui waypoint, melewati jalur di antara balok biru dan balok teal, lalu mendekati bola biru sebagai target docking.

## 7. Navigasi Otonom dan Deteksi Objek

Program utama terdapat pada `src/autonomous_navigator.cpp` dan dijalankan sebagai node `autonomous_navigator`.

### 7.1 Navigasi

Node menggunakan data odometri dan hasil deteksi kamera untuk mengatur arah serta kecepatan robot. Robot mengikuti marker merah dan hijau pada gerbang lintasan, menggunakan waypoint untuk bagian rute tertentu, dan melakukan pendekatan ke target docking.

State navigasi yang didefinisikan pada program meliputi:
- `PREPARATION`
- `FOLLOW`
- `PASS_THROUGH`
- `RETURN_WAYPOINTS`
- `PHOTO_ALIGN`
- `PHOTO_SNAP`
- `DOCK_APPROACH`
- `PARKIR_SELESAI`

Ketika docking selesai, node menghentikan perintah gerak robot.

### 7.2 Deteksi Warna

OpenCV digunakan untuk memproses gambar kamera dengan rentang warna HSV. Program mendeteksi marker gerbang dan objek berwarna, antara lain:
- Merah dan hijau untuk marker gerbang.
- Teal untuk objek balok teal.
- Biru untuk balok dan bola docking.

Deteksi digunakan sebagai masukan untuk navigasi, penyelarasan robot saat pengambilan gambar, dan proses docking.

### 7.3 Pengambilan Foto

Pada waypoint foto, robot berhenti dan mengarahkan kamera ke objek. Program menunggu objek terlihat jelas, lalu menyimpan citra kamera dan gambar overlay deteksi. Program juga memeriksa bahwa file foto berhasil tersimpan sebelum melanjutkan misi.

Folder foto default pada komputer saat simulasi berjalan adalah `~/uts_robot_photos`. Repository juga memiliki contoh dokumentasi pada direktori `photos/`.

## 8. Struktur Repository

```text
Project-1-Arsitektur-Sistem-Robot-Cerdas-RET502/
├── launch/
│   └── simulation.launch.py       # Menjalankan Gazebo, robot, bridge, navigator, dan RViz
├── photos/
│   ├── photo1_surface_blue_block.png
│   ├── photo1_surface_blue_block_deteksi.png
│   ├── photo2_underwater_teal_block.png
│   └── photo2_underwater_teal_block_deteksi.png
├── rviz/
│   └── config.rviz                 # Konfigurasi visualisasi RViz2
├── src/
│   └── autonomous_navigator.cpp    # Navigasi otonom dan pemrosesan kamera
├── urdf/
│   └── robot.urdf.xacro            # Model robot
├── worlds/
│   └── kki_field.sdf               # Arena simulasi
├── .gitignore
├── CMakeLists.txt                  # Konfigurasi build package
├── package.xml                     # Metadata dan dependensi ROS 2
└── README.md                       # Dokumentasi project
```

## 9. Persiapan dan Menjalankan Simulasi

Project memerlukan lingkungan ROS 2 Jazzy dengan Gazebo Harmonic serta dependensi package yang tercantum di `package.xml`.

### 9.1 Menyiapkan Workspace

Salin folder package ini ke direktori `src` pada workspace ROS 2. Contoh:

```bash
mkdir -p ~/ros2_ws/src
```

Pastikan folder package berada di:

```text
~/ros2_ws/src/Project-1-Arsitektur-Sistem-Robot-Cerdas-RET502-main/
```

### 9.2 Build Package

```bash
cd ~/ros2_ws
colcon build --packages-select uts_robot_kki
source install/setup.bash
```

### 9.3 Menjalankan Simulasi

```bash
ros2 launch uts_robot_kki simulation.launch.py
```

Launch file akan menjalankan Gazebo, memuat model robot, menghubungkan topic Gazebo dan ROS 2 melalui bridge, menjalankan node navigasi otonom, dan membuka RViz2.

## 10. Topic ROS 2 Utama

| Topic | Fungsi |
|---|---|
| `/cmd_vel` | Perintah kecepatan linear dan angular robot |
| `/odom` | Odometri utama dari pose robot di simulator |
| `/odom_wheel` | Odometri berdasarkan roda sebagai referensi |
| `/camera/image_raw` | Citra kamera RGB simulasi |
| `/camera/camera_info` | Informasi parameter kamera |
| `/joint_states` | Data posisi joint roda |
| `/trajectory` | Path atau lintasan yang dipublikasikan node navigasi |
| `/mission_status` | Status misi dan state navigasi |
| `/debug/image` | Gambar debug pemrosesan |
| `/hud/image` | Tampilan HUD/monitoring |
| `/arena_markers` | Marker visual arena dan lintasan |

## 11. Dokumentasi Hasil

Contoh gambar pada folder `photos/` menunjukkan hasil visualisasi dan deteksi objek:

### Deteksi balok biru pada permukaan

- Citra: `photos/photo1_surface_blue_block.png`
- Hasil overlay deteksi: `photos/photo1_surface_blue_block_deteksi.png`

### Deteksi balok teal pada lingkungan bawah air

- Citra: `photos/photo2_underwater_teal_block.png`
- Hasil overlay deteksi: `photos/photo2_underwater_teal_block_deteksi.png`

Tambahkan screenshot atau video demonstrasi kelompok pada bagian ini jika tersedia, terutama saat robot mengikuti gerbang, melewati obstacle, dan mencapai docking.

## 12. Kesimpulan

Project ini mengimplementasikan simulasi robot mobile otonom menggunakan ROS 2 Jazzy dan Gazebo Harmonic. Robot menggunakan konfigurasi differential drive, kamera RGB, odometri simulator, serta node navigasi berbasis C++ dan OpenCV.

Sistem dirancang untuk mengikuti gerbang lintasan, melewati obstacle, mengambil dokumentasi objek pada waypoint tertentu, dan berhenti pada target docking. RViz2 digunakan untuk membantu visualisasi model robot, lintasan, serta status sistem.

Project ini menjadi sarana memahami integrasi model robot, simulasi, sensor, navigasi otonom, pemrosesan citra, dan visualisasi pada arsitektur robot cerdas.

## 13. Identitas Project

- Mata Kuliah: Arsitektur Sistem Robot Cerdas
- Kode Mata Kuliah: RET502
- Project: Project 1
- Simulasi: ROS 2 Jazzy dan Gazebo Harmonic
- Visualisasi: RViz2
- Pelaksanaan: Praktik Kelompok
- Repository ini: Dokumentasi dan pengumpulan individu

---
