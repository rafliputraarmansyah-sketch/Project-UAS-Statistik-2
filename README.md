# Benchmarking Algoritma Pathfinding: Dijkstra vs. A\* (Versi 2)

**Proyek UAS Statistik (PIF251314) · Topik 08 · Kelompok 2**
Program Studi Teknik Informatika · Fakultas Sains dan Teknologi
Universitas Islam Negeri Sultan Syarif Kasim Riau

---

## 1. Deskripsi Proyek

Repositori ini berisi implementasi **Versi 2** dari sistem *benchmarking* untuk membandingkan kinerja algoritma pencarian jalur terpendek (*pathfinding*) **Dijkstra** (*uninformed search*) dan **A\*** (*informed search* dengan heuristik *Manhattan Distance*) pada peta grid 2D.

### Parameter Eksperimen Baku
- **Ukuran Peta Grid:** `100x100` (10.000 sel)
- **Kepadatan Rintangan (*Obstacle Density*):** `0.25` (25% tembok acak)
- **Titik Uji:** Start `(0, 0)` menuju Goal `(99, 99)` dengan pergerakan 4 arah (atas, bawah, kiri, kanan)
- **Jumlah Sampel:** `n = 30` peta *solvable* independen dengan *paired testing* (total 60 baris pengukuran: 30 Dijkstra + 30 A\*)
- **Reproduksibilitas:** `BASE_SEED = 42` dengan seed unik per peta (`map_seed = 42 + iterasi`)

---

## 2. Identitas & Pembagian Tugas Kelompok

| No. | Nama | NIM | Peran | Ruang Lingkup Utama |
| :-: | :--- | :--- | :--- | :--- |
| 1 | **Rafli Putra Armansyah** | 12550111114 | **System & Benchmarking Engineer** | Desain eksperimen, implementasi Dijkstra & A\*, kontrol *noise*, *sanity check*, pembangkitan dataset mentah CSV, pencatatan spesifikasi perangkat (`system_info.txt`), dan dokumentasi repositori. |
| 2 | Fitri Khairani Sitorus | 12550120344 | Data Management & Descriptive Analyst | Pembersihan data, statistik deskriptif (mean, median, SD, IQR, outlier), dan visualisasi distribusi data. |
| 3 | Ahmad Farhan Rantisi | 12550111050 | Inferential Statistical Analyst | Pemeriksaan asumsi, pengujian hipotesis (*One-tailed Paired t-test* / *Wilcoxon*), *Confidence Interval*, *effect size*, dan interpretasi statistik. |

### Fokus Luaran Anggota 1 (Repositori Ini)
Repositori ini berfokus sepenuhnya pada tugas **Anggota 1**:
1. Kode eksperimen modular, bersih, dan terdokumentasi ([benchmark_pathfinding.py](benchmark_pathfinding.py)).
2. Dataset mentah siap pakai untuk Anggota 2 & Anggota 3 ([dataset_pathfinding.csv](dataset_pathfinding.csv)) serta versi *wide* pendamping siap salin ke template Excel dosen ([dataset_pathfinding_wide.csv](dataset_pathfinding_wide.csv)).
3. Pencatatan otomatis spesifikasi perangkat keras & lunak ([system_info.txt](system_info.txt)) untuk bahan penulisan Bab 3 laporan.
4. Dokumentasi protokol eksperimen & panduan eksekusi ulang ([README.md](README.md)).

---

## 3. Struktur Folder Proyek

```text
UAS_Statistika_Topik08_V2/
├── benchmark_pathfinding.py       # Skrip utama benchmarking Dijkstra vs. A* (Versi 2)
├── dataset_pathfinding.csv        # Dataset utama format long/tidy (60 baris, 9 kolom)
├── dataset_pathfinding_wide.csv   # Dataset pendamping format wide (30 baris, 5 kolom untuk Excel)
├── system_info.txt                # Spesifikasi perangkat & konfigurasi uji otomatis (Bab 3)
├── requirements.txt               # Dependensi Python (psutil)
├── .gitignore                     # Mengabaikan .venv/, __pycache__/, dan file sementara
└── README.md                      # Dokumentasi proyek & panduan eksekusi
```

---

## 4. Protokol Kontrol Noise & Validitas Internal

Untuk menjaga konsistensi pengukuran dan meminimalkan gangguan sistem (*noise*), Versi 2 menerapkan protokol berikut:

1. **Validasi Peta *Solvable* Sebelum Pengukuran:**
   Setiap peta grid 100×100 diverifikasi ketersediaan jalurnya dari `(0, 0)` ke `(99, 99)` menggunakan *Breadth-First Search* (BFS) berbasis `collections.deque` sebelum masuk ke tahap pengukuran.
2. **Reproduksibilitas Deterministik Per Peta (`map_seed`):**
   Generator peta menggunakan objek `random.Random(42 + iterasi)` yang terisolasi dari *global random state*, sehingga ke-30 peta yang dihasilkan 100% identik setiap kali program dijalankan ulang di mesin mana pun.
3. **Fase *Warm-up* (5 Iterasi Awal):**
   Sebelum benchmark utama dimulai, 5 peta *warm-up* (`seed = 10001..10005`) dijalankan untuk menstabilkan interpreter Python, alokasi internal, dan *cache* CPU. Hasil *warm-up* tidak dicatat ke CSV.
4. **Kontrol *Garbage Collector* Per Algoritma:**
   Sebelum setiap eksekusi algoritma, memori dibersihkan dengan `gc.collect()`, lalu *Garbage Collector* dimatikan sementara dengan `gc.disable()` sepanjang blok pengukuran waktu, dan selalu diaktifkan kembali melalui `try ... finally: gc.enable()`.
5. **Timer Monotonik Presisi Tinggi:**
   Pengukuran durasi menggunakan `time.perf_counter()` yang dikonversi ke milidetik (`ms`).
6. ***Paired Testing* dengan Urutan Eksekusi Selang-Seling (*Counterbalancing*):**
   Pada setiap iterasi, Dijkstra dan A\* diuji pada peta yang 100% identik. Urutan eksekusi diselang-seling:
   - **Iterasi ganjil (1, 3, 5, ...):** Dijkstra terlebih dahulu, lalu A\*.
   - **Iterasi genap (2, 4, 6, ...):** A\* terlebih dahulu, lalu Dijkstra.
   Langkah ini meminimalkan bias urutan maupun efek *CPU cache* antar algoritma.
7. **Pengukuran Puncak Memori (`tracemalloc`) pada *Pass* Terpisah:**
   Karena `tracemalloc` memasang *hook* pada alokasi memori Python yang menambah *overhead* waktu eksekusi, pengukuran `memori_puncak_kb` dilakukan pada *pass* kedua yang terpisah (pada peta identik) setelah pengukuran `waktu_eksekusi_ms` selesai. Hasil jumlah node dan panjang jalur antara *pass* waktu dan *pass* memori juga diverifikasi selalu identik.
8. **Validasi Otomatis (*Sanity Check*) Optimalitas Jalur:**
   Setiap iterasi menerapkan `assert` untuk memastikan `panjang_jalur` yang ditemukan Dijkstra dan A\* selalu valid (`> 0`) dan sama persis 100% (optimal).

> **Catatan Operasional:** Untuk hasil pengukuran paling bersih sebelum pengambilan data final, tutup aplikasi latar belakang yang berat dan hubungkan laptop ke daya listrik (*plugged in* / mode performa stabil).

---

## 5. Struktur Dataset Output

### A. Dataset Utama — `dataset_pathfinding.csv` (60 baris, Format *Long/Tidy*)
Siap digunakan oleh Anggota 2 dan Anggota 3 (Python/R/Excel Pivot):

| Kolom | Tipe | Keterangan |
| :--- | :--- | :--- |
| `iterasi` | int | Nomor iterasi peta (`1` sampai `30`) |
| `map_seed` | int | Seed deterministik peta (`43` sampai `72`, dari `42 + iterasi`) |
| `ukuran_grid` | str | Dimensi grid (`100x100`) |
| `densitas_rintangan` | float | Proporsi rintangan pada grid (`0.25`) |
| `algoritma` | str | Nama algoritma (`Dijkstra` atau `A*`) |
| `waktu_eksekusi_ms` | float | Waktu eksekusi murni dalam milidetik (`ms`) |
| `node_dieksplorasi` | int | Jumlah sel (*node*) yang dikunjungi hingga mencapai goal |
| `panjang_jalur` | int | Panjang rute terpendek dari `(0, 0)` ke `(99, 99)` |
| `memori_puncak_kb` | float | Puncak alokasi memori Python dalam kilobyte (`KB`) via `tracemalloc` |

### B. Dataset Pendamping — `dataset_pathfinding_wide.csv` (30 baris, Format *Wide*)
Disediakan agar langsung selaras dengan kolom lembar kerja Excel dosen:
`Peta`, `Dijkstra_ms`, `AStar_ms`, `Dijkstra_Nodes`, `AStar_Nodes`.

---

## 6. Panduan Menjalankan Proyek di Windows (`venv` & `py -m pip`)

### Langkah 1: Masuk ke Folder Proyek
Buka **PowerShell** atau **Command Prompt**, lalu arahkan ke folder proyek:
```powershell
cd "$env:USERPROFILE\Downloads\UAS_Statistika_Topik08_V2"
```

### Langkah 2: Buat *Virtual Environment* (`.venv`)
```powershell
py -m venv .venv
```

### Langkah 3: Aktifkan *Virtual Environment*
- **PowerShell:**
  ```powershell
  .\.venv\Scripts\Activate.ps1
  ```
  *(Jika muncul error kebijakan eksekusi skrip PowerShell, jalankan dulu perintah berikut sekali saja pada sesi terminal tersebut:)*
  ```powershell
  Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
  .\.venv\Scripts\Activate.ps1
  ```
- **Command Prompt (CMD):**
  ```cmd
  .venv\Scripts\activate.bat
  ```

### Langkah 4: Instal Dependensi
Pastikan prefix `(.venv)` sudah muncul di terminal, lalu jalankan:
```powershell
py -m pip install -r requirements.txt
```
*(Atau secara eksplisit menggunakan Python di dalam `.venv`: `.\.venv\Scripts\python.exe -m pip install -r requirements.txt`)*

### Langkah 5: Jalankan Program Benchmarking
```powershell
python benchmark_pathfinding.py
```
Setelah selesai, program akan:
1. Menyimpan spesifikasi perangkat ke `system_info.txt`.
2. Mengekspor 60 baris data ke `dataset_pathfinding.csv` dan 30 baris pendamping ke `dataset_pathfinding_wide.csv`.
3. Menampilkan ringkasan verifikasi singkat (jumlah baris, status *sanity check* 30/30, dan rata-rata singkat) di terminal.

### Langkah 6: Menonaktifkan *Virtual Environment*
```powershell
deactivate
```
