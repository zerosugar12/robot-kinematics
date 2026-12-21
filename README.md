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
| A | Setup repositori, CI, collaborator, ruleset, review dan merge PR, rilis |
| B | Issue #2: inverse kinematics `(v, omega) -> kecepatan roda` |
| C | Issue #3: saturasi kecepatan roda tanpa mengubah arah belok |

---

## Tugas Anggota B — Issue #2: Inverse Kinematics

### Tujuan

Menambahkan fungsi `inverse()` untuk mengubah perintah kecepatan linier `v` (m/s) dan kecepatan sudut `w` (rad/s) menjadi kecepatan roda kiri dan kanan.

### Branch

```bash
git clone git@github.com:<A>/robot-kinematics.git
cd robot-kinematics
git switch -c feature/2-inverse
```

### Perubahan di `diffdrive/kinematics.py`

```python
def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan v (m/s) dan w (rad/s) -> kecepatan roda kiri dan kanan (m/s)."""
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right
```

### Perubahan di `tests/test_kinematics.py`

```python
from diffdrive.kinematics import forward, integrate_pose, inverse

def test_inverse_kebalikan_forward():
    vl, vr = inverse(0.4, 0.8, L)
    v, w = forward(vl, vr, L)
    assert (v, w) == (pytest.approx(0.4), pytest.approx(0.8))
```

### Commit dan Push

```bash
ruff check .
pytest -q                       # 4 passed
git add diffdrive/kinematics.py tests/test_kinematics.py
git commit -m "feat(kin): inverse kinematics (Closes #2)"
git push -u origin feature/2-inverse
```

### Pull Request

- Base: `main` <- Compare: `feature/2-inverse`
- Judul: `feat(kin): inverse kinematics`
- Deskripsi memuat ringkasan perubahan, cara pengujian, dan `Closes #2`
- Reviewer: Anggota A
- CI harus hijau pada `test (3.10)` dan `test (3.12)` sebelum di-merge
- Setelah di-merge, Issue #2 tertutup otomatis

### Checkpoint

- Tangkapan layar PR dengan komentar review, status approve, CI hijau, dan Issue #2 tertutup.

---

## Tugas Anggota C — Issue #3: Saturasi Kecepatan Roda

### Tujuan

Menambahkan fungsi `saturate()` yang menskalakan kecepatan kedua roda secara proporsional agar tidak melebihi `v_max`, tanpa mengubah rasio kiri/kanan sehingga arah belok robot tetap.

### Branch

```bash
git clone git@github.com:<A>/robot-kinematics.git
cd robot-kinematics
git switch -c feature/3-saturasi
```

### Perubahan di `diffdrive/kinematics.py`

```python
def saturate(v_left: float, v_right: float, v_max: float) -> tuple[float, float]:
    """Skalakan kedua roda secara proporsional agar tidak melebihi v_max.

    Rasio kiri/kanan dipertahankan sehingga arah belok robot tidak berubah.
    """
    peak = max(abs(v_left), abs(v_right))
    if peak <= v_max:
        return v_left, v_right
    k = v_max / peak
    return v_left * k, v_right * k
```

### Perubahan di `tests/test_kinematics.py`

```python
from diffdrive.kinematics import forward, integrate_pose, saturate

def test_saturasi_menjaga_rasio():
    vl, vr = saturate(0.5, 1.0, 0.8)
    assert vr == pytest.approx(0.8)
    assert vl / vr == pytest.approx(0.5)
```

### Simulasi Kegagalan CI

Tambahkan `import os` yang tidak terpakai di baris atas `diffdrive/kinematics.py`, lalu commit dan push tanpa menjalankan lint:

```bash
git commit -am "feat(kin): saturasi kecepatan roda (Closes #3)"
git push -u origin feature/3-saturasi
```

CI akan gagal dengan pesan:

```
F401 [*] `os` imported but unused
--> diffdrive/kinematics.py:1:8
Error: Process completed with exit code 1.
```

Perbaiki dengan menghapus `import os`, lalu:

```bash
ruff check .
pytest -q
git commit -am "fix(kin): hapus import tidak terpakai"
git push
```

### Menyelesaikan Konflik dengan `main`

Setelah PR B di-merge, perbarui branch:

```bash
git fetch origin
git merge origin/main
```

Git melaporkan konflik pada `diffdrive/kinematics.py` dan `tests/test_kinematics.py`. Selesaikan dengan:

- Pilih **Accept Both Changes** untuk blok fungsi `saturate` dan `inverse` serta blok test keduanya.
- Gabungkan baris import menjadi:

```python
from diffdrive.kinematics import forward, integrate_pose, inverse, saturate
```

- Hapus seluruh penanda konflik `<<<<<<<`, `=======`, `>>>>>>>`.
- Jalankan ulang pemeriksaan:

```bash
ruff check .
pytest -v                       # 5 passed
git add diffdrive/kinematics.py tests/test_kinematics.py
git commit --no-edit
git push
```

### Pull Request

- Base: `main` <- Compare: `feature/3-saturasi`
- Judul: `feat(kin): saturasi kecepatan roda`
- Deskripsi memuat ringkasan perubahan, cara pengujian, dan `Closes #3`
- Reviewer: Anggota A
- CI harus hijau setelah perbaikan dan konflik diselesaikan
- Setelah di-merge, Issue #3 tertutup otomatis

### Checkpoint

- Tangkapan layar PR dengan CI gagal beserta log galatnya.
- Tangkapan layar penanda konflik di VS Code.
- Tangkapan layar PR yang sama setelah CI hijau dan di-merge.
