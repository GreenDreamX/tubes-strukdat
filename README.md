# Autonomous Warehouse Robot Stack & Linked List on CoppeliaSim

Simulasi 3D robot gudang otonom (**Pioneer P3-DX**) di **CoppeliaSim** yang menerapkan struktur data **Stack berbasis Singly Linked List (LIFO)** untuk navigasi dari **Dock** menuju **Rack** serta *Return-to-Home* (RTH / *backtracking*) secara otomatis saat paket telah diambil atau jalur terhalang.

---

## Fitur Utama

- **Stack Berbasis Singly Linked List (LIFO):** Menyimpan koordinat *waypoint* `(x, y)` secara dinamis setiap perpindahan 25 cm dengan kompleksitas waktu `O(1)` untuk operasi `push()` dan `pop()`.
- **Navigasi 8 Sensor Ultrasonik:** Menggunakan `ultrasonicSensor[0]` hingga `ultrasonicSensor[7]` (jangkauan kiri 90° hingga kanan 90°) untuk mendeteksi lorong sempit, sudut tembok dalam, dan dinding miring.
- **Adaptive Self-Correcting & Anti-Getar:** Menyeimbangkan jarak dinding kiri-kanan secara dinamis menggunakan *deadzone* 5 cm dan *low-pass filter smoothing* pada kendali kecepatan serta koreksi setir.
- **Anti-False-Object & U-Turn Guard:** Menggunakan konfirmasi rintangan 5 *tick* (*debounce*) dan pemantauan akumulasi sudut putaran (`> 120°` / `2.10 rad`) agar robot tidak salah mengira belokan sebagai jalan buntu, sekaligus otomatis beralih ke mode RTH jika terpaksa berputar balik.
- **Sistem Checkpoint Dock-to-Rack:** Posisi awal robot otomatis ditetapkan sebagai **Dock**, sedangkan titik tujuan dibaca dari objek Dummy `/Rack`.
- **Visualisasi Jalur (*Drawing Object*):**
  - **Garis Hijau:** Fase eksplorasi dari Dock menuju Rack (`EXPLORE`).
  - **Garis Merah:** Fase *backtracking* / RTH kembali ke Dock mengikuti *pop* Stack (`BACKTRACK`).

---

## Arsitektur Sistem & State Machine

Robot beroperasi menggunakan 5 *state* utama di dalam `sysCall_actuation()`:

| State | Deskripsi | Warna Jalur |
| :--- | :--- | :--- |
| `EXPLORE` | Menelusuri lorong menuju `/Rack` sambil mencatat koordinat `(x, y)` ke Stack. | Hijau |
| `TURNING` | Belok adaptif ke sisi dengan celah terluas sambil memantau batas *U-Turn Guard* (120°). | — |
| `WAIT_PICKUP` | Berhenti sejenak saat tiba di `/Rack` dan mencetak `[SUKSES] Paket telah diambil!`. | — |
| `BACKTRACK` | Melakukan `pop()` koordinat dari Stack satu per satu untuk pulang ke Dock (RTH). | Merah |
| `STOP` | Stack kosong dan robot telah kembali ke Dock; kedua motor dihentikan. | — |

---

## Struktur Data Stack

Setiap titik jalur direpresentasikan sebagai `Node` yang saling terhubung melalui pointer `next`:

```python
class Node:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.next = None
