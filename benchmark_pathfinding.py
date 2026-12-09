"""Benchmarking Algoritma Pathfinding: Dijkstra vs. A* (Versi 2).

Proyek UAS Statistik (PIF251314) - Topik 08 - Kelompok 2
Peran: Anggota 1 (System & Benchmarking Engineer)

Skrip ini membandingkan performa algoritma Dijkstra (uninformed search) dan A*
(informed search dengan heuristik Manhattan Distance) pada peta grid 2D 100x100
dengan kepadatan rintangan 25% secara terkontrol dan reproducible.
"""

from __future__ import annotations

import csv
import gc
import heapq
import platform
import random
import time
import tracemalloc
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Callable

import psutil

# ==============================================================================
# KONFIGURASI EKSPERIMEN (PARAMETER BAKU)
# ==============================================================================
GRID_ROWS: int = 100
GRID_COLS: int = 100
OBSTACLE_DENSITY: float = 0.25
START_NODE: tuple[int, int] = (0, 0)
GOAL_NODE: tuple[int, int] = (GRID_ROWS - 1, GRID_COLS - 1)

NUM_ITERATIONS: int = 30
WARMUP_ITERATIONS: int = 5
BASE_SEED: int = 42
WARMUP_BASE_SEED: int = 10_000

DIRECTIONS_4: tuple[tuple[int, int], ...] = ((-1, 0), (1, 0), (0, -1), (0, 1))

BASE_DIR: Path = Path(__file__).resolve().parent
CSV_LONG_PATH: Path = BASE_DIR / "dataset_pathfinding.csv"
CSV_WIDE_PATH: Path = BASE_DIR / "dataset_pathfinding_wide.csv"
SYSTEM_INFO_PATH: Path = BASE_DIR / "system_info.txt"

Grid = list[list[int]]
Coord = tuple[int, int]
PathfinderFn = Callable[[Grid, Coord, Coord], tuple[int, int]]


@dataclass(frozen=True)
class BenchmarkRecord:
    """Struktur data satu baris hasil pengukuran untuk satu algoritma."""

    iterasi: int
    map_seed: int
    ukuran_grid: str
    densitas_rintangan: float
    algoritma: str
    waktu_eksekusi_ms: float
    node_dieksplorasi: int
    panjang_jalur: int
    memori_puncak_kb: float


# ==============================================================================
# 1. GENERATOR PETA GRID 2D & VALIDASI SOLVABILITY
# ==============================================================================
def generate_grid(
    rows: int,
    cols: int,
    obstacle_density: float,
    rng: random.Random,
    start: Coord = START_NODE,
    goal: Coord = GOAL_NODE,
) -> Grid:
    """Membangkitkan peta grid 2D acak (0 = jalan, 1 = rintangan/tembok)."""
    grid: Grid = [[0] * cols for _ in range(rows)]
    for r in range(rows):
        row = grid[r]
        for c in range(cols):
            # Pastikan titik start dan goal selalu bebas rintangan
            if (r, c) != start and (r, c) != goal:
                if rng.random() < obstacle_density:
                    row[c] = 1
    return grid


def is_solvable(grid: Grid, start: Coord, goal: Coord) -> bool:
    """Memeriksa ketersediaan jalur valid dari start ke goal menggunakan BFS."""
    rows = len(grid)
    cols = len(grid[0])
    queue: deque[Coord] = deque([start])
    visited: set[Coord] = {start}

    while queue:
        r, c = queue.popleft()
        if (r, c) == goal:
            return True

        for dr, dc in DIRECTIONS_4:
            nr, nc = r + dr, c + dc
            if (
                0 <= nr < rows
                and 0 <= nc < cols
                and grid[nr][nc] == 0
                and (nr, nc) not in visited
            ):
                visited.add((nr, nc))
                queue.append((nr, nc))

    return False


def generate_solvable_grid(
    rows: int,
    cols: int,
    obstacle_density: float,
    map_seed: int,
    start: Coord = START_NODE,
    goal: Coord = GOAL_NODE,
) -> Grid:
    """Membangkitkan peta deterministik yang dijamin solvable untuk seed tertentu."""
    # Menggunakan instance Random lokal agar terisolasi dari state global
    rng = random.Random(map_seed)
    while True:
        grid = generate_grid(rows, cols, obstacle_density, rng, start, goal)
        if is_solvable(grid, start, goal):
            return grid


# ==============================================================================
# 2. IMPLEMENTASI ALGORITMA PATHFINDING (4 ARAH)
# ==============================================================================
def dijkstra(grid: Grid, start: Coord, goal: Coord) -> tuple[int, int]:
    """Menjalankan algoritma Dijkstra (uninformed search) pada grid 2D.

    Mengembalikan tuple (node_dieksplorasi, panjang_jalur).
    Mengembalikan panjang_jalur = -1 jika tujuan tidak dapat dicapai.
    """
    rows = len(grid)
    cols = len(grid[0])
    counter = 0
    # Format antrean prioritas: (jarak_g, urutan_masuk, koordinat)
    pq: list[tuple[int, int, Coord]] = [(0, counter, start)]
    visited: set[Coord] = set()
    g_score: dict[Coord, int] = {start: 0}
    explored_nodes = 0

    while pq:
        current_g, _, current_node = heapq.heappop(pq)
        if current_node in visited:
            continue

        visited.add(current_node)
        explored_nodes += 1

        if current_node == goal:
            return explored_nodes, current_g

        r, c = current_node
        new_g = current_g + 1
        for dr, dc in DIRECTIONS_4:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == 0:
                neighbor = (nr, nc)
                if neighbor not in g_score or new_g < g_score[neighbor]:
                    g_score[neighbor] = new_g
                    counter += 1
                    heapq.heappush(pq, (new_g, counter, neighbor))

    return explored_nodes, -1


def manhattan_distance(p1: Coord, p2: Coord) -> int:
    """Menghitung jarak heuristik Manhattan untuk pergerakan 4 arah."""
    return abs(p1[0] - p2[0]) + abs(p1[1] - p2[1])


def a_star(grid: Grid, start: Coord, goal: Coord) -> tuple[int, int]:
    """Menjalankan algoritma A* dengan heuristik Manhattan Distance.

    Tie-breaker menggunakan -new_g agar saat f_score sama, node yang lebih dekat
    ke goal (g lebih besar, h lebih kecil) diprioritaskan tanpa mengorbankan
    optimalitas rute. Mengembalikan tuple (node_dieksplorasi, panjang_jalur).
    """
    rows = len(grid)
    cols = len(grid[0])
    counter = 0
    initial_h = manhattan_distance(start, goal)
    # Format antrean prioritas: (f_score, -g_score, urutan_masuk, koordinat)
    pq: list[tuple[int, int, int, Coord]] = [(initial_h, 0, counter, start)]
    visited: set[Coord] = set()
    g_score: dict[Coord, int] = {start: 0}
    explored_nodes = 0

    while pq:
        _, neg_current_g, _, current_node = heapq.heappop(pq)
        if current_node in visited:
            continue

        current_g = -neg_current_g
        visited.add(current_node)
        explored_nodes += 1

        if current_node == goal:
            return explored_nodes, current_g

        r, c = current_node
        new_g = current_g + 1
        for dr, dc in DIRECTIONS_4:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == 0:
                neighbor = (nr, nc)
                if neighbor not in g_score or new_g < g_score[neighbor]:
                    g_score[neighbor] = new_g
                    f_score = new_g + manhattan_distance(neighbor, goal)
                    counter += 1
                    heapq.heappush(pq, (f_score, -new_g, counter, neighbor))

    return explored_nodes, -1


# ==============================================================================
# 3. PROTOKOL PENGUKURAN & KONTROL NOISE
# ==============================================================================
def measure_execution_time_ms(
    algorithm_fn: PathfinderFn,
    grid: Grid,
    start: Coord,
    goal: Coord,
) -> tuple[float, int, int]:
    """Mengukur waktu eksekusi murni (ms) dengan kontrol Garbage Collector."""
    gc.collect()
    gc.disable()
    try:
        start_time = time.perf_counter()
        explored_nodes, path_length = algorithm_fn(grid, start, goal)
        elapsed_ms = (time.perf_counter() - start_time) * 1000.0
    finally:
        # Pastikan GC selalu aktif kembali meskipun terjadi error
        gc.enable()

    return elapsed_ms, explored_nodes, path_length


def measure_peak_memory_kb(
    algorithm_fn: PathfinderFn,
    grid: Grid,
    start: Coord,
    goal: Coord,
) -> tuple[float, int, int]:
    """Mengukur puncak penggunaan memori (KB) secara terpisah via tracemalloc.

    Dipisahkan dari pengukuran waktu agar overhead hook tracemalloc tidak
    memengaruhi metrik waktu_eksekusi_ms.
    """
    gc.collect()
    tracemalloc.start()
    try:
        explored_nodes, path_length = algorithm_fn(grid, start, goal)
        _, peak_bytes = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()

    peak_kb = peak_bytes / 1024.0
    return peak_kb, explored_nodes, path_length


def run_warmup(num_warmup: int = WARMUP_ITERATIONS) -> None:
    """Menjalankan fase warm-up (tidak dicatat ke CSV) untuk menstabilkan CPU & cache."""
    print(f"Menjalankan fase warm-up ({num_warmup} iterasi, tidak dicatat ke CSV)...")
    for idx in range(1, num_warmup + 1):
        warmup_seed = WARMUP_BASE_SEED + idx
        grid = generate_solvable_grid(
            GRID_ROWS, GRID_COLS, OBSTACLE_DENSITY, warmup_seed
        )
        _, _, dist_d = measure_execution_time_ms(dijkstra, grid, START_NODE, GOAL_NODE)
        _, _, dist_a = measure_execution_time_ms(a_star, grid, START_NODE, GOAL_NODE)
        if dist_d != dist_a or dist_d < 0:
            raise AssertionError(
                f"Sanity check warm-up {idx} gagal: Dijkstra={dist_d}, A*={dist_a}"
            )
    print("Fase warm-up selesai.\n")


# ==============================================================================
# 4. PENCATATAN SPESIFIKASI SISTEM & EKSPOR DATASET
# ==============================================================================
def get_cpu_name() -> str:
    """Mengambil nama prosesor yang deskriptif (terutama pada Windows)."""
    if platform.system() == "Windows":
        try:
            import winreg

            key_path = r"HARDWARE\DESCRIPTION\System\CentralProcessor\0"
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, key_path) as key:
                cpu_name, _ = winreg.QueryValueEx(key, "ProcessorNameString")
                if cpu_name:
                    return str(cpu_name).strip()
        except OSError:
            pass
    return platform.processor() or "Tidak terdeteksi"


def collect_and_save_system_info(output_path: Path = SYSTEM_INFO_PATH) -> str:
    """Mencatat spesifikasi perangkat pengujian ke file teks untuk bahan Bab 3."""
    vm = psutil.virtual_memory()
    ram_gb = vm.total / (1024**3)
    ram_mb = vm.total / (1024**2)
    cpu_freq = psutil.cpu_freq()
    freq_str = (
        f"{cpu_freq.max:.0f} MHz (maks) / {cpu_freq.current:.0f} MHz (saat ini)"
        if cpu_freq
        else "Tidak tersedia"
    )
    timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")

    lines = [
        "======================================================================",
        "SPESIFIKASI LINGKUNGAN PENGUJIAN (BAHAN BAB 3 LAPORAN)",
        "Proyek UAS Statistik (PIF251314) - Topik 08 - Kelompok 2",
        "======================================================================",
        f"Tanggal & Waktu Eksekusi : {timestamp}",
        f"Sistem Operasi           : {platform.system()} {platform.release()} ({platform.version()})",
        f"Arsitektur OS            : {platform.machine()}",
        f"Model Prosesor (CPU)     : {get_cpu_name()}",
        f"Jumlah Core CPU          : {psutil.cpu_count(logical=False)} fisik / {psutil.cpu_count(logical=True)} logical",
        f"Frekuensi CPU            : {freq_str}",
        f"Total Memori (RAM)       : {ram_gb:.2f} GB ({ram_mb:,.0f} MB)",
        f"Versi Python             : {platform.python_version()} ({platform.python_implementation()})",
        f"Compiler Python          : {platform.python_compiler()}",
        f"Versi Pustaka psutil     : {psutil.__version__}",
        "",
        "======================================================================",
        "KONFIGURASI EKSPERIMEN BENCHMARKING (VERSI 2)",
        "======================================================================",
        f"Ukuran Peta Grid         : {GRID_ROWS}x{GRID_COLS} ({GRID_ROWS * GRID_COLS:,} sel)",
        f"Kepadatan Rintangan      : {OBSTACLE_DENSITY:.2f} ({int(OBSTACLE_DENSITY * 100)}%)",
        f"Titik Start -> Goal      : {START_NODE} -> {GOAL_NODE} (pergerakan 4 arah)",
        f"Jumlah Sampel Utama      : {NUM_ITERATIONS} peta (paired testing = {NUM_ITERATIONS * 2} baris CSV)",
        f"Fase Warm-up             : {WARMUP_ITERATIONS} iterasi awal (tidak dicatat ke CSV)",
        f"Seed Deterministik       : BASE_SEED = {BASE_SEED} (map_seed = {BASE_SEED} + iterasi)",
        "Urutan Eksekusi          : Selang-seling (ganjil: Dijkstra->A*, genap: A*->Dijkstra)",
        "Kontrol Noise            : gc.collect() + gc.disable()/gc.enable() per algoritma",
        "Timer Presisi            : time.perf_counter() dalam milidetik (ms)",
        "Pengukuran Memori        : tracemalloc (KB) pada pass terpisah dari pengukuran waktu",
    ]
    report_text = "\n".join(lines) + "\n"
    output_path.write_text(report_text, encoding="utf-8")
    return report_text


def export_csv_long(records: list[BenchmarkRecord], output_path: Path) -> None:
    """Mengekspor dataset utama dalam format long/tidy (60 baris, 9 kolom)."""
    fieldnames = [
        "iterasi",
        "map_seed",
        "ukuran_grid",
        "densitas_rintangan",
        "algoritma",
        "waktu_eksekusi_ms",
        "node_dieksplorasi",
        "panjang_jalur",
        "memori_puncak_kb",
    ]
    with output_path.open(mode="w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(fieldnames)
        for rec in records:
            writer.writerow(
                [
                    rec.iterasi,
                    rec.map_seed,
                    rec.ukuran_grid,
                    rec.densitas_rintangan,
                    rec.algoritma,
                    f"{rec.waktu_eksekusi_ms:.4f}",
                    rec.node_dieksplorasi,
                    rec.panjang_jalur,
                    f"{rec.memori_puncak_kb:.2f}",
                ]
            )


def export_csv_wide(records: list[BenchmarkRecord], output_path: Path) -> None:
    """Mengekspor dataset pendamping format wide (30 baris) agar siap salin ke Excel."""
    by_iter: dict[int, dict[str, BenchmarkRecord]] = {}
    for rec in records:
        by_iter.setdefault(rec.iterasi, {})[rec.algoritma] = rec

    with output_path.open(mode="w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(
            ["Peta", "Dijkstra_ms", "AStar_ms", "Dijkstra_Nodes", "AStar_Nodes"]
        )
        for iterasi in sorted(by_iter):
            d_rec = by_iter[iterasi]["Dijkstra"]
            a_rec = by_iter[iterasi]["A*"]
            writer.writerow(
                [
                    iterasi,
                    f"{d_rec.waktu_eksekusi_ms:.4f}",
                    f"{a_rec.waktu_eksekusi_ms:.4f}",
                    d_rec.node_dieksplorasi,
                    a_rec.node_dieksplorasi,
                ]
            )


# ==============================================================================
# 5. EKSEKUSI UTAMA BENCHMARK
# ==============================================================================
def run_benchmark() -> None:
    """Menjalankan seluruh alur benchmarking, validasi, dan ekspor artefak."""
    system_info_text = collect_and_save_system_info(SYSTEM_INFO_PATH)
    print(system_info_text)

    # 1. Fase warm-up sebelum pencatatan data utama
    run_warmup(WARMUP_ITERATIONS)

    grid_label = f"{GRID_ROWS}x{GRID_COLS}"
    records: list[BenchmarkRecord] = []
    sanity_passed = 0

    print(
        f"Memulai benchmark utama: {NUM_ITERATIONS} peta {grid_label} "
        f"(densitas rintangan {OBSTACLE_DENSITY:.2f})..."
    )
    print("-" * 102)
    print(
        f"{'Iter':>4} | {'Seed':>4} | {'Urutan':<12} | {'Jalur':>5} | "
        f"{'Dijkstra (ms / nodes / KB)':<30} | {'A* (ms / nodes / KB)':<30}"
    )
    print("-" * 102)

    for iterasi in range(1, NUM_ITERATIONS + 1):
        map_seed = BASE_SEED + iterasi
        grid = generate_solvable_grid(
            GRID_ROWS, GRID_COLS, OBSTACLE_DENSITY, map_seed, START_NODE, GOAL_NODE
        )

        # Selang-seling urutan eksekusi untuk meminimalkan bias cache/urutan
        if iterasi % 2 == 1:
            execution_order = [("Dijkstra", dijkstra), ("A*", a_star)]
            order_label = "Dijkstra->A*"
        else:
            execution_order = [("A*", a_star), ("Dijkstra", dijkstra)]
            order_label = "A*->Dijkstra"

        # Pass 1: Pengukuran waktu eksekusi murni (tracemalloc mati)
        time_results: dict[str, tuple[float, int, int]] = {}
        for algo_name, algo_fn in execution_order:
            time_results[algo_name] = measure_execution_time_ms(
                algo_fn, grid, START_NODE, GOAL_NODE
            )

        # Pass 2: Pengukuran puncak memori (tracemalloc terpisah pada peta identik)
        mem_results: dict[str, tuple[float, int, int]] = {}
        for algo_name, algo_fn in execution_order:
            peak_kb, nodes_mem, dist_mem = measure_peak_memory_kb(
                algo_fn, grid, START_NODE, GOAL_NODE
            )
            _, nodes_time, dist_time = time_results[algo_name]
            assert nodes_mem == nodes_time and dist_mem == dist_time, (
                f"Inkonsistensi pass waktu vs memori pada iterasi {iterasi} ({algo_name})"
            )
            mem_results[algo_name] = (peak_kb, nodes_mem, dist_mem)

        d_ms, d_nodes, d_dist = time_results["Dijkstra"]
        a_ms, a_nodes, a_dist = time_results["A*"]
        d_mem_kb = mem_results["Dijkstra"][0]
        a_mem_kb = mem_results["A*"][0]

        # Sanity check otomatis: jalur terpendek Dijkstra dan A* wajib identik & valid
        assert d_dist > 0 and a_dist > 0, (
            f"Jalur tidak valid pada iterasi {iterasi}: Dijkstra={d_dist}, A*={a_dist}"
        )
        assert d_dist == a_dist, (
            f"Sanity check gagal pada iterasi {iterasi}: "
            f"panjang_jalur Dijkstra ({d_dist}) != A* ({a_dist})"
        )
        sanity_passed += 1

        # Simpan ke daftar hasil dengan urutan konsisten (Dijkstra lalu A*) per iterasi
        records.append(
            BenchmarkRecord(
                iterasi=iterasi,
                map_seed=map_seed,
                ukuran_grid=grid_label,
                densitas_rintangan=OBSTACLE_DENSITY,
                algoritma="Dijkstra",
                waktu_eksekusi_ms=d_ms,
                node_dieksplorasi=d_nodes,
                panjang_jalur=d_dist,
                memori_puncak_kb=d_mem_kb,
            )
        )
        records.append(
            BenchmarkRecord(
                iterasi=iterasi,
                map_seed=map_seed,
                ukuran_grid=grid_label,
                densitas_rintangan=OBSTACLE_DENSITY,
                algoritma="A*",
                waktu_eksekusi_ms=a_ms,
                node_dieksplorasi=a_nodes,
                panjang_jalur=a_dist,
                memori_puncak_kb=a_mem_kb,
            )
        )

        d_summary = f"{d_ms:6.2f} ms / {d_nodes:5d} / {d_mem_kb:6.1f} KB"
        a_summary = f"{a_ms:6.2f} ms / {a_nodes:5d} / {a_mem_kb:6.1f} KB"
        print(
            f"{iterasi:4d} | {map_seed:4d} | {order_label:<12} | {d_dist:5d} | "
            f"{d_summary:<30} | {a_summary:<30}"
        )

    print("-" * 102)

    # Ekspor dataset CSV (utama format long 60 baris + pendamping wide 30 baris)
    export_csv_long(records, CSV_LONG_PATH)
    export_csv_wide(records, CSV_WIDE_PATH)

    # Ringkasan verifikasi singkat (khusus validasi data Anggota 1)
    d_rows = [r for r in records if r.algoritma == "Dijkstra"]
    a_rows = [r for r in records if r.algoritma == "A*"]

    avg_d_ms = sum(r.waktu_eksekusi_ms for r in d_rows) / len(d_rows)
    avg_a_ms = sum(r.waktu_eksekusi_ms for r in a_rows) / len(a_rows)
    avg_d_nodes = sum(r.node_dieksplorasi for r in d_rows) / len(d_rows)
    avg_a_nodes = sum(r.node_dieksplorasi for r in a_rows) / len(a_rows)
    avg_d_mem = sum(r.memori_puncak_kb for r in d_rows) / len(d_rows)
    avg_a_mem = sum(r.memori_puncak_kb for r in a_rows) / len(a_rows)

    print("\n=== RINGKASAN VERIFIKASI DATA (ANGGOTA 1) ===")
    print(f"Total baris dataset utama : {len(records)} baris ({len(d_rows)} Dijkstra + {len(a_rows)} A*)")
    print(f"Status sanity check jalur : {sanity_passed}/{NUM_ITERATIONS} iterasi LOLOS (100% optimal identik)")
    print(
        f"Rata-rata singkat Dijkstra: {avg_d_ms:.2f} ms | "
        f"{avg_d_nodes:.1f} nodes | {avg_d_mem:.2f} KB"
    )
    print(
        f"Rata-rata singkat A*      : {avg_a_ms:.2f} ms | "
        f"{avg_a_nodes:.1f} nodes | {avg_a_mem:.2f} KB"
    )
    print(f"File dataset utama (long) : {CSV_LONG_PATH}")
    print(f"File dataset Excel (wide) : {CSV_WIDE_PATH}")
    print(f"File spesifikasi sistem   : {SYSTEM_INFO_PATH}")


if __name__ == "__main__":
    run_benchmark()
