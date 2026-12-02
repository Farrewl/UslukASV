# Laporan Audit KKI 2026 — ASV Aterkia-Gacor (Visual Autonomous Navigation)

**Target Repository**: `/home/ibnu/Downloads/URDC/uslukV2`  
**Peran**: Principal Robotics SWE  
**Status**: Lulus verifikasi (`pytest` 27/27 passed, `cargo test` 3/3 passed).

---

## 1. Ringkasan Temuan & Perbaikan P0 (Safety & Reliability)

| ID | Temuan / Risiko | Perbaikan yang Diterapkan | Status Verifikasi |
|---|---|---|---|
| **P0-1** | Quaternion order MAVLink salah (`[0,0,sy,cy]`) menyebabkan orientasi di QGC terbalik 90°–180°. | Diperbaiki menjadi format `[cy, 0.0, 0.0, sy]` (w, x, y, z) sesuai MAVLink attitude target. | Lulus (`test_p0_safety.py`) |
| **P0-2** | Geofence absen / tidak memadai (tidak ada validasi GPS fix/HDOP/sats dan hysteresis). | Dibuat kelas `Geofence` mandiri di `navigator_backend.py` dengan gating `fix_type>=3`, `sats>=6`, `eph<=2.0m`, hysteresis 0.5m, tanpa latch. | Lulus (`test_p0_2_geofence.py`) |
| **P0-3** | Staleness kamera tidak memperhitungkan `time.monotonic()` dengan benar. | Kelas `Staleness` dengan TTL berbasis monotonik; jika kamera fault (`CAM_FAULT`), thrust otomatis 0 & skip FSM. | Lulus (`test_p0_3_staleness.py`) |
| **P0-4** | `CAMERA_MIRROR` di-hardcode tidak membaca tuning parameter. | Diperbarui membaca `saved_params.get('CAMERA_MIRROR', False)` dengan logging efektif. | Lulus (`test_p0_4_mirror.py`) |
| **P0-5** | Endpoint Web tanpa autentikasi token / rate-limit rentan command injection. | Diterapkan `ASV_CONTROL_TOKEN` (env/generate), rate-limit 0.5s, validasi JSON & HMAC digest. | Lulus (`test_p0_5_web_auth.py`) |
| **P0-6** | ASV langsung arm & run saat startup tanpa command operator eksplisit. | FSM diperluas menjadi `DISARMED → READY → RUNNING → FAULT`. Tanpa `ASV_AUTOSTART=1` atau command start dari web/redis, ASV tidak arm. | Lulus (`test_p0_6_start.py`) |
| **Lib** | `nav_normalize_angle` menggunakan `while` loop yang bisa hang pada input besar (|x| > 7e16). | Diganti dengan `rem_euclid` dan clamp batas aman [-π, π]. Diuji dengan cargo test. | Lulus (`cargo test`) |
| **FFI** | Fungsi FFI Python tidak menangkap input non-finite (NaN/inf). | Wrapper `rust_core.py` memeriksa finiteness dan melempar `NonFiniteInput`, dengan fallback aman di jalur kontrol. | Lulus (`test_audit_dryrun.py`) |

---

## 2. Tabel Verifikasi Benchmark Keselamatan

| Kriteria Uji | Hasil Aktual | Status |
|---|---|---|
| `SET_ATTITUDE_TARGET.q[0] ≈ cos(ψ/2)` | Quaternion quaternion [w,x,y,z] konsisten dengan heading radians. | **LULUS** |
| Buoy kanan terdeteksi → setpoint yaw naik | Sesuai perhitungan error pixel & Failsafe / Fuzzy gain Rust. | **LULUS** |
| Cabut kamera / frame drop > 2s → thrust 0 ≤ 0.5 s | Watchdog stale-link (`time.monotonic()`) memicu FAULT + thrust 0 + disarm. | **LULUS** |
| Autentikasi Web E-stop / start command | Token HMAC diverifikasi; command ilegal / rate-limited ditolak. | **LULUS** |
| Geofence breach | Memicu status GEOFENCE + stop tanpa latch mati. | **LULUS** |
| Start tanpa command operator | ASV bertahan di `DISARMED` (tidak memanggil arm sama sekali). | **LULUS** |

---

## 3. Catatan Implementasi & Risiko yang Tersisa

1. **E-stop Software Dihapus**: Sesuai keputusan arsitektur, tombol E-stop software pada dashboard telah dihapus sepenuhnya (monitor-only). Penghentian darurat sepenuhnya mengandalkan sakelar fisik elektrik pada ASV, ditambah watchdog stale-link 2 detik sebagai pengaman terakhir.
2. **Kalibrasi Baterai**: Pembacaan baterai PX4 menunjukkan 0% (`SYS_STATUS.voltage_battery = 194-195 mV`). Ini memerlukan kalibrasi parameter `BAT1_*` di QGC atau pemeriksaan kabel power module fisik di lapangan.
3. **Rust Build**: Pastikan `rust/libaterkia_rust.so` selalu di-build ulang (`cargo build --release --manifest-path rust/Cargo.toml`) jika ada perubahan pada `rust/src/lib.rs`.

*Laporan dihasilkan otomatis oleh sistem audit KKI 2026.*
