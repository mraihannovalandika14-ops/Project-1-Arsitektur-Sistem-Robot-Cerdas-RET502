# Project 1 — Arsitektur Sistem Robot Cerdas (RET502)

Repository tugas **Project 1 — Arsitektur Sistem Robot Cerdas (RET502)** berbasis ROS 2 (`uts_robot_kki`).

## Clone Repository
git clone https://github.com/ayuamanda/Project-1-Arsitektur-Sistem-Robot-Cerdas-RET502.git

## Struktur Package
- launch/ — file launch ROS 2
- urdf/ — deskripsi model robot
- worlds/ — world/arena simulasi
- rviz/ — konfigurasi RViz
- src/ — source code node
- photos/ — tangkapan layar hasil simulasi & deteksi balok
- docs/ — dokumentasi tambahan

## Hasil Tangkap Layar Deteksi Balok
- Permukaan (balok biru): photos/photo1_surface_blue_block.png | Deteksi: photos/photo1_surface_blue_block_deteksi.png
- Bawah air (balok teal): photos/photo2_underwater_teal_block.png | Deteksi: photos/photo2_underwater_teal_block_deteksi.png

## Build & Jalankan (ROS 2)
cd ~/ros2_ws
colcon build --packages-select uts_robot_kki
source install/setup.bash

## Catatan File Terkait di Lokal
- Simulasi & navigator: ~/Documents/kki_differential_robot/ (autonomus_navigator.cpp, files.zip, kki_field.sdf, simulation.launch.py)
- Arsip tangkapan layar tambahan: ~/uts_robot_photos/
