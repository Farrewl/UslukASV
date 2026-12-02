# Aturan Git — WAJIB

## DILARANG KERAS

- **DILARANG** commit atau push ke branch `main` pada repositori `aterkia/asv_backend`
  (`https://github.com/Roboboat-Aterkia/asv_backend.git`).
  Branch `main` di sana harus tetap di commit `ae5876b` (baseline) sampai diputuskan lain.

## Yang Diperbolehkan

| Repositori | Remote | Branch tujuan |
|---|---|---|
| `Roboboat-Aterkia/asv_backend` | `origin` | **hanya** `dev/ibnu` |
| `Farrewl/UslukASV` | `public` | `main` (langsung) |

Perintah:

```bash
# repo tim: hanya dev/ibnu
git push origin dev/ibnu

# repo pribadi: dev/ibnu -> main
git push public dev/ibnu:main
```

- `origin` HANYA repo tim. Jangan tambahkan push URL kedua ke `origin`
  (kesalahan ini pernah membuat commit ikut terkirim ke `main` repo tim).
- Jangan pernah pakai `git push --all`, `git push --mirror`, atau `git push origin main`.
- Cek `git remote -v` sebelum push. Jika ragu, sebut branch dan remote eksplisit.
