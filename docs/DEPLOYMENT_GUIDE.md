# Panduan Deployment Dashboard & Tunnel Aterkia ASV

Langkah-langkah untuk menjalankan dashboard monitoring secara online dan otomatis terhubung ke kapal.

## 1. Persiapan Aset Web
1. Logo standby: `web/profile.webp` (sudah ada di repo). Cadangan: `web/vendor/images/profile.webp`.
2. Statis murni — tanpa CDN, tanpa font eksternal; aman dipakai offline.

## 2. Deploy ke Vercel (Static Site)
Dashboard dapat diakses dari mana saja tanpa menyalakan server Python di laptop juri.

1. **Push ke GitHub**:
   ```bash
   git push origin dev/ibnu              # repo tim (asv_backend)
   git push public dev/ibnu:main         # repo pribadi (UslukASV)
   ```
   Jangan push ke `main` di `asv_backend` (lihat `CLAUDE.md`).
2. **Konek ke Vercel**:
   - Buka [vercel.com](https://vercel.com), buat project baru, dan impor repository `asv_backend`.
   - **Root Directory**: Ubah menjadi `web`.
   - **Framework Preset**: Pilih `Other`.
   - **Build Command**: Kosongkan (atau biarkan default).
   - **Output Directory**: Kosongkan (otomatis folder `web` itu sendiri).
3. **Domain**: Vercel akan memberikan URL (misal: `asv-aterkia.vercel.app`). Juri cukup membuka URL ini.

## 3. Setup Tunnel Permanen (Cloudflared) di Kapal
Agar dashboard di internet bisa menghubungi NUC di dalam jaringan lokal kapal (melalui firewall/NAT), gunakan Cloudflare Tunnel.

1. **Instal Cloudflared** di NUC:
   ```bash
   curl -L --output cloudflared.deb https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-linux-amd64.deb
   sudo dpkg -i cloudflared.deb
   ```
2. **Buat Tunnel**:
   ```bash
   cloudflared tunnel login
   cloudflared tunnel create aterkia-asv
   ```
3. **Konfigurasi Routing**:
   Hubungkan hostname permanen ke port WebSocket lokal (`8765`):
   ```bash
   cloudflared tunnel route dns aterkia-asv ws-aterkia.domain-anda.com
   ```
4. **Jalankan Tunnel**:
   Buat file `config.yml` untuk cloudflared:
   ```yaml
   tunnel: aterkia-asv
   credentials-file: /home/ibnu/.cloudflared/<ID-TUNNEL>.json
   ingress:
     - hostname: ws-aterkia.domain-anda.com
       service: ws://localhost:8765
     - service: http_status:404
   ```
   Jalankan otomatis saat startup menggunakan systemd atau screen.

## 4. Cara Menjalankan Sistem
1. Jalankan tunnel di kapal.
2. Jalankan `./run.sh` (program navigasi).
3. Buka URL Vercel di browser laptop juri. Dashboard otomatis tersambung setelah data pertama diterima.

---
*Tips: URL WebSocket lain bisa dipaksa lewat parameter `?ws=wss://alamat-lain.com`. Modal setup manual: tambahkan `?setup=1`, Ctrl+K, atau 5× klik logo.*
