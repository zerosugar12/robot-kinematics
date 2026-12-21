# robot-kinematics

Pustaka Python kinematika robot differential drive untuk Praktikum 2 mata kuliah Version Control dan DevOps untuk Robotika.

Repositori: https://github.com/zerosugar12/robot-kinematics

## Struktur Proyek

```
robot-kinematics/
├── .github/workflows/ci.yml
├── diffdrive/
│   ├── __init__.py
│   └── kinematics.py
├── tests/
│   └── test_kinematics.py
├── .gitignore
├── pyproject.toml
├── requirements-dev.txt
└── README.md
```

## Menjalankan Pemeriksaan Lokal

```bash
python3 -m venv .venv
source .venv/bin/activate        # Windows Git Bash: source .venv/Scripts/activate
pip install -r requirements-dev.txt
ruff check .
pytest -v
```

## Pembagian Peran

| Peran | Tugas |
|-------|-------|
| A (`zerosugar12`) | Setup repositori, CI, collaborator, ruleset, review dan merge PR, rilis |
| B (`cheryll1007`) | Issue #2: inverse kinematics `(v, omega) -> kecepatan roda` |
| C (`mikhashintiaa`) | Issue #3: saturasi kecepatan roda tanpa mengubah arah belok |

## Status Repositori

- Collaborator: `cheryll1007` (B) dan `mikhashintiaa` (C).
- Ruleset `lindungi-main` aktif: semua perubahan ke `main` wajib melalui Pull Request, minimal 1 approval, status check `test (3.10)` dan `test (3.12)` harus lulus, dan force push diblokir.
- Issue terbaru: Issue #2 sudah selesai dan **Closed** melalui PR #9 (validasi `wheel_base` pada `inverse()` sudah di-merge ke `main`). Issue #3 (C) masih terbuka dan siap dikerjakan.
- Implementasi dasar `inverse()`, `saturate()`, dan `odometry_from_ticks()` sudah tersedia di `main` dari rilis `v1.0.0` dan `v1.1.0`, ditambah validasi `wheel_base` dari Issue #2. Karena itu C tidak boleh menyalin ulang fungsi yang sudah ada; langkah selanjutnya adalah melengkapi pengujian saturasi melalui branch serta Pull Request agar Issue #3 selesai lewat alur review yang benar.

## Panduan Umum Anggota B dan C

Semua perubahan berkas pada panduan ini dilakukan dari terminal menggunakan `cat` dan heredoc, tanpa perlu membuka editor seperti VS Code.

```bash
# 1. Clone repositori (sekali saja)
git clone git@github.com:zerosugar12/robot-kinematics.git
cd robot-kinematics

# 2. Pastikan selalu mulai dari main terbaru
git switch main
git pull

# 3. Buat branch sesuai tugas
git switch -c <nama-branch>
```

Aturan penting:

- `cat > berkas <<'EOF'` menulis ulang seluruh isi berkas. Pastikan menjalankannya dari root repositori.
- `cat >> berkas <<'EOF'` menambahkan isi ke bagian akhir berkas.
- Selalu jalankan `git diff` sebelum commit untuk memastikan perubahan sesuai.
- Jika salah tulis, kembalikan berkas dengan `git restore <berkas>` lalu ulangi.
- Jangan commit berkas di dalam `.venv/`.

---

## Tugas Anggota B — Issue #2: Inverse Kinematics

### Tujuan

Menyelesaikan Issue #2 dengan menambahkan validasi masukan pada fungsi `inverse()` yang mengubah kecepatan linier `v` (m/s) dan kecepatan sudut `w` (rad/s) menjadi kecepatan roda kiri dan kanan.

### 1. Siapkan branch

```bash
git switch main
git pull
git switch -c feature/2-inverse
```

### 2. Tulis ulang `diffdrive/kinematics.py` dengan `cat`

Fungsi `inverse()` sudah tersedia di `main`. Lengkapi dengan validasi `wheel_base` menggunakan perintah berikut dari root repositori:

```bash
cat > diffdrive/kinematics.py <<'EOF'
"""Kinematika robot differential drive."""
import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan roda kiri/kanan (m/s) -> kecepatan linier v (m/s) dan sudut w (rad/s)."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(x: float, y: float, theta: float, v: float, w: float, dt: float):
    """Perbarui pose (x, y, theta) dengan integrasi Euler selama dt detik."""
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(math.sin(theta + w * dt), math.cos(theta + w * dt))
    return x, y, theta


def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Skalakan kedua roda secara proporsional agar tidak melebihi v_max.

    Rasio kiri/kanan dipertahankan sehingga arah belok robot tidak berubah.
    """
    peak = max(abs(v_left), abs(v_right))
    if peak <= v_max:
        return v_left, v_right
    k = v_max / peak
    return v_left * k, v_right * k


def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    if wheel_base <= 0:
        raise ValueError("wheel_base harus lebih besar dari 0")
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right


def odometry_from_ticks(
    ticks_l: float,
    ticks_r: float,
    ticks_per_rev: float,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Perubahan tick encoder kiri/kanan -> jarak tempuh (m) dan perubahan sudut (rad).

    Jarak tempuh adalah panjang lintasan titik tengah robot dan perubahan sudut
    bernilai positif untuk putaran berlawanan arah jarum jam.
    """
    meters_per_tick = 2.0 * math.pi * wheel_radius / ticks_per_rev
    d_left = ticks_l * meters_per_tick
    d_right = ticks_r * meters_per_tick
    d = (d_right + d_left) / 2.0
    dtheta = (d_right - d_left) / wheel_base
    return d, dtheta
EOF
```

### 3. Tambahkan test dengan `cat >>`

Import di `tests/test_kinematics.py` sudah memuat `inverse`, jadi tidak perlu diubah. Tambahkan test di akhir berkas:

```bash
cat >> tests/test_kinematics.py <<'EOF'


def test_inverse_wheel_base_tidak_valid():
    with pytest.raises(ValueError):
        inverse(0.4, 0.8, 0.0)
EOF
```

### 4. Cek diff, uji lokal, commit, dan push

```bash
git diff
python3 -m venv .venv
source .venv/bin/activate        # Windows Git Bash: source .venv/Scripts/activate
pip install -r requirements-dev.txt
ruff check .
pytest -q                       # 9 passed
git status --short
git add diffdrive/kinematics.py tests/test_kinematics.py
git commit -m "feat(kin): validasi wheel_base pada inverse (Closes #2)"
git push -u origin feature/2-inverse
```

### 5. Buat Pull Request

Buka GitHub lalu klik **Compare & pull request** untuk `feature/2-inverse`.

- Base: `main`
- Compare: `feature/2-inverse`
- Judul: `feat(kin): validasi wheel_base pada inverse`
- Deskripsi:
  ```
  Menambahkan validasi wheel_base > 0 pada fungsi inverse().

  Perubahan:
  - validasi wheel_base pada diffdrive/kinematics.py
  - test test_inverse_wheel_base_tidak_valid

  Pengujian:
  - ruff check .
  - pytest -q (9 passed)

  Closes #2
  ```
- Reviewer: Anggota A (`zerosugar12`)

Alternatif melalui terminal:

```bash
gh pr create --fill --reviewer zerosugar12
```

Tunggu CI hijau pada `test (3.10)` dan `test (3.12)`, lalu A memberikan komentar, Approve, dan Merge. Setelah merge, Issue #2 tertutup otomatis dan branch dihapus.

### Checkpoint

- Tangkapan layar PR dengan komentar review, status approve, CI hijau, dan Issue #2 tertutup.

---

## Tugas Anggota C — Issue #3: Saturasi Kecepatan Roda

### Tujuan

Menyelesaikan Issue #3 dengan memastikan fungsi `saturate()` menskalakan kecepatan kedua roda secara proporsional agar tidak melebihi `v_max`, tanpa mengubah rasio kiri/kanan sehingga arah belok robot tetap, serta menambah pengujian untuk kasus di bawah batas dan arah negatif.

### 1. Siapkan branch

PR B (Issue #2) sudah di-merge ke `main`, sehingga `main` sudah memuat validasi `wheel_base` dan 9 test. C langsung mulai dari `main` terbaru tanpa perlu menunggu atau menyelesaikan konflik.

```bash
git switch main
git pull
git switch -c feature/3-saturasi
```

### 2. Tambahkan test dengan `cat >>`

Import di `tests/test_kinematics.py` sudah memuat `saturate`, jadi tidak perlu diubah. Tambahkan dua test di akhir berkas:

```bash
cat >> tests/test_kinematics.py <<'EOF'


def test_saturasi_tidak_mengubah_jika_di_bawah_batas():
    vl, vr = saturate(0.3, 0.6, 0.8)
    assert (vl, vr) == (pytest.approx(0.3), pytest.approx(0.6))


def test_saturasi_arah_negatif():
    vl, vr = saturate(-0.5, -1.0, 0.8)
    assert vr == pytest.approx(-0.8)
    assert vl / vr == pytest.approx(0.5)
EOF
```

### 3. Simulasi kegagalan CI dengan `cat`

Tulis ulang `diffdrive/kinematics.py` dengan menambahkan `import os` yang tidak terpakai di baris paling atas:

```bash
cat > diffdrive/kinematics.py <<'EOF'
import os

"""Kinematika robot differential drive."""
import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan roda kiri/kanan (m/s) -> kecepatan linier v (m/s) dan sudut w (rad/s)."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(x: float, y: float, theta: float, v: float, w: float, dt: float):
    """Perbarui pose (x, y, theta) dengan integrasi Euler selama dt detik."""
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(math.sin(theta + w * dt), math.cos(theta + w * dt))
    return x, y, theta


def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Skalakan kedua roda secara proporsional agar tidak melebihi v_max.

    Rasio kiri/kanan dipertahankan sehingga arah belok robot tidak berubah.
    """
    peak = max(abs(v_left), abs(v_right))
    if peak <= v_max:
        return v_left, v_right
    k = v_max / peak
    return v_left * k, v_right * k


def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    if wheel_base <= 0:
        raise ValueError("wheel_base harus lebih besar dari 0")
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right


def odometry_from_ticks(
    ticks_l: float,
    ticks_r: float,
    ticks_per_rev: float,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Perubahan tick encoder kiri/kanan -> jarak tempuh (m) dan perubahan sudut (rad).

    Jarak tempuh adalah panjang lintasan titik tengah robot dan perubahan sudut
    bernilai positif untuk putaran berlawanan arah jarum jam.
    """
    meters_per_tick = 2.0 * math.pi * wheel_radius / ticks_per_rev
    d_left = ticks_l * meters_per_tick
    d_right = ticks_r * meters_per_tick
    d = (d_right + d_left) / 2.0
    dtheta = (d_right - d_left) / wheel_base
    return d, dtheta
EOF
```

Commit dan push tanpa menjalankan lint lokal:

```bash
git add diffdrive/kinematics.py tests/test_kinematics.py
git commit -m "feat(kin): lengkapi pengujian saturasi roda (Closes #3)"
git push -u origin feature/3-saturasi
```

Buat Pull Request dengan base `main`, compare `feature/3-saturasi`, reviewer A. CI akan merah dengan log:

```
F401 [*] `os` imported but unused
--> diffdrive/kinematics.py:1:8
Error: Process completed with exit code 1.
```

Ambil tangkapan layar kegagalan ini untuk Checkpoint 3a.

### 4. Perbaiki CI dengan `cat`

Tulis ulang `diffdrive/kinematics.py` tanpa `import os`:

```bash
cat > diffdrive/kinematics.py <<'EOF'
"""Kinematika robot differential drive."""
import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan roda kiri/kanan (m/s) -> kecepatan linier v (m/s) dan sudut w (rad/s)."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(x: float, y: float, theta: float, v: float, w: float, dt: float):
    """Perbarui pose (x, y, theta) dengan integrasi Euler selama dt detik."""
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(math.sin(theta + w * dt), math.cos(theta + w * dt))
    return x, y, theta


def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Skalakan kedua roda secara proporsional agar tidak melebihi v_max.

    Rasio kiri/kanan dipertahankan sehingga arah belok robot tidak berubah.
    """
    peak = max(abs(v_left), abs(v_right))
    if peak <= v_max:
        return v_left, v_right
    k = v_max / peak
    return v_left * k, v_right * k


def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    if wheel_base <= 0:
        raise ValueError("wheel_base harus lebih besar dari 0")
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right


def odometry_from_ticks(
    ticks_l: float,
    ticks_r: float,
    ticks_per_rev: float,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Perubahan tick encoder kiri/kanan -> jarak tempuh (m) dan perubahan sudut (rad).

    Jarak tempuh adalah panjang lintasan titik tengah robot dan perubahan sudut
    bernilai positif untuk putaran berlawanan arah jarum jam.
    """
    meters_per_tick = 2.0 * math.pi * wheel_radius / ticks_per_rev
    d_left = ticks_l * meters_per_tick
    d_right = ticks_r * meters_per_tick
    d = (d_right + d_left) / 2.0
    dtheta = (d_right - d_left) / wheel_base
    return d, dtheta
EOF
ruff check .
pytest -q                       # 11 passed
git commit -am "fix(kin): hapus import tidak terpakai"
git push
```

CI akan berjalan ulang otomatis dan menjadi hijau.

### 5. Sinkronisasi jika `main` berubah (opsional)

Karena PR B sudah di-merge sebelum C mulai, langkah ini tidak wajib dilakukan. Jalankan hanya jika `main` berubah lagi selama C mengerjakan branch:

```bash
git fetch origin
git merge origin/main
```

Jika muncul konflik pada `diffdrive/kinematics.py` atau `tests/test_kinematics.py`, selesaikan tanpa editor dengan menulis ulang kedua berkas menggunakan `cat`.

Tulis ulang `diffdrive/kinematics.py` agar memuat validasi `wheel_base` dari B sekaligus seluruh fungsi lain:

```bash
cat > diffdrive/kinematics.py <<'EOF'
"""Kinematika robot differential drive."""
import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan roda kiri/kanan (m/s) -> kecepatan linier v (m/s) dan sudut w (rad/s)."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(x: float, y: float, theta: float, v: float, w: float, dt: float):
    """Perbarui pose (x, y, theta) dengan integrasi Euler selama dt detik."""
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(math.sin(theta + w * dt), math.cos(theta + w * dt))
    return x, y, theta


def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Skalakan kedua roda secara proporsional agar tidak melebihi v_max.

    Rasio kiri/kanan dipertahankan sehingga arah belok robot tidak berubah.
    """
    peak = max(abs(v_left), abs(v_right))
    if peak <= v_max:
        return v_left, v_right
    k = v_max / peak
    return v_left * k, v_right * k


def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    if wheel_base <= 0:
        raise ValueError("wheel_base harus lebih besar dari 0")
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right


def odometry_from_ticks(
    ticks_l: float,
    ticks_r: float,
    ticks_per_rev: float,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Perubahan tick encoder kiri/kanan -> jarak tempuh (m) dan perubahan sudut (rad).

    Jarak tempuh adalah panjang lintasan titik tengah robot dan perubahan sudut
    bernilai positif untuk putaran berlawanan arah jarum jam.
    """
    meters_per_tick = 2.0 * math.pi * wheel_radius / ticks_per_rev
    d_left = ticks_l * meters_per_tick
    d_right = ticks_r * meters_per_tick
    d = (d_right + d_left) / 2.0
    dtheta = (d_right - d_left) / wheel_base
    return d, dtheta
EOF
```

Tulis ulang `tests/test_kinematics.py` agar memuat seluruh test dari B dan C:

```bash
cat > tests/test_kinematics.py <<'EOF'
import math

import pytest

from diffdrive.kinematics import (
    forward,
    integrate_pose,
    inverse,
    odometry_from_ticks,
    saturate,
)

L = 0.30  # jarak antar-roda (m)


def test_maju_lurus():
    v, w = forward(0.5, 0.5, L)
    assert v == pytest.approx(0.5)
    assert w == pytest.approx(0.0)


def test_putar_di_tempat():
    v, w = forward(-0.15, 0.15, L)
    assert v == pytest.approx(0.0)
    assert w == pytest.approx(1.0)


def test_integrasi_seperempat_lingkaran():
    x = y = th = 0.0
    for _ in range(1000):  # w = pi/2 rad/s selama 1 s
        x, y, th = integrate_pose(x, y, th, 0.0, math.pi / 2, 0.001)
    assert th == pytest.approx(math.pi / 2, abs=1e-6)


def test_saturasi_menjaga_rasio():
    vl, vr = saturate(0.5, 1.0, 0.8)
    assert vr == pytest.approx(0.8)
    assert vl / vr == pytest.approx(0.5)


def test_inverse_kebalikan_forward():
    vl, vr = inverse(0.4, 0.8, L)
    v, w = forward(vl, vr, L)
    assert (v, w) == (pytest.approx(0.4), pytest.approx(0.8))


def test_odometri_maju_lurus_satu_putaran():
    d, dtheta = odometry_from_ticks(1000, 1000, 1000, 0.05, L)
    assert d == pytest.approx(2 * math.pi * 0.05)
    assert dtheta == pytest.approx(0.0)


def test_odometri_berbelok():
    ticks_l, ticks_r = 100, 300
    ticks_per_rev, wheel_radius = 1000, 0.05
    d_left = ticks_l * 2 * math.pi * wheel_radius / ticks_per_rev
    d_right = ticks_r * 2 * math.pi * wheel_radius / ticks_per_rev
    d, dtheta = odometry_from_ticks(
        ticks_l, ticks_r, ticks_per_rev, wheel_radius, L
    )
    assert d == pytest.approx((d_left + d_right) / 2.0)
    assert dtheta == pytest.approx((d_right - d_left) / L)


def test_odometri_tanpa_pergerakan():
    d, dtheta = odometry_from_ticks(0, 0, 1000, 0.05, L)
    assert (d, dtheta) == (pytest.approx(0.0), pytest.approx(0.0))


def test_inverse_wheel_base_tidak_valid():
    with pytest.raises(ValueError):
        inverse(0.4, 0.8, 0.0)


def test_saturasi_tidak_mengubah_jika_di_bawah_batas():
    vl, vr = saturate(0.3, 0.6, 0.8)
    assert (vl, vr) == (pytest.approx(0.3), pytest.approx(0.6))


def test_saturasi_arah_negatif():
    vl, vr = saturate(-0.5, -1.0, 0.8)
    assert vr == pytest.approx(-0.8)
    assert vl / vr == pytest.approx(0.5)
EOF
```

Pastikan tidak ada penanda konflik `<<<<<<<`, `=======`, atau `>>>>>>>`, lalu uji dan selesaikan merge:

```bash
grep -R "^<<<<<<<\|^=======\|^>>>>>>>" diffdrive tests
ruff check .
pytest -v                       # 11 passed
git add diffdrive/kinematics.py tests/test_kinematics.py
git commit --no-edit
git push
```

Jika `git merge origin/main` selesai otomatis tanpa konflik, cukup pastikan isi berkas sudah sesuai blok di atas lalu lanjutkan `ruff check .` dan `pytest -v`.

### 6. Review, merge, dan checkpoint

- Pastikan CI pada PR C hijau (`test (3.10)` dan `test (3.12)`).
- A meninjau, **Approve**, lalu **Merge pull request** → **Confirm**.
- Issue #3 tertutup otomatis.
- Ambil tangkapan layar:
  - PR dengan CI gagal beserta log galatnya (Checkpoint 3a).
  - PR setelah CI hijau dan di-merge (Checkpoint 3c).
  - Jika konflik muncul, tangkapan layar penanda konflik atau proses penyelesaiannya dengan `cat` (Checkpoint 3b).
