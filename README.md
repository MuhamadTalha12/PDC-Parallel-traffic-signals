# Concurrent & Distributed Smart Traffic Simulator (PDC Project)

A high-performance parallel traffic simulation system modeling vehicle dynamics and starvation-free adaptive traffic signaling at a busy four-way intersection. Implemented in C using **Sequential**, **Pthreads**, **OpenMP**, and **MPI** models.

---

## 1. Project Architecture & Algorithm Design

### A. Dynamic Traffic Intersection Model
The intersection connects four directions: **North (busy)**, **East (sparse)**, **South (busy)**, and **West (busy)**.
* **Physics Engine:** Vehicles move forward according to custom speed coefficients. Standard safety gaps (`SAFE_GAP = 52px`) and stopping buffers prevent rear-end collisions.
* **Stateless Collision Prevention:** Entering vehicles dynamically check if the intersection space is occupied by cross-traffic. If a cross-street vehicle is active in the intersection zone, the entering vehicle stops, preventing gridlocks/deadlocks.

### B. Starvation-Free Adaptive Signaling
To avoid bias toward high-volume lanes (North/South) and prevent starvation on low-volume lanes (East/West), the traffic signal utilizes a weighted dynamic priority queue:
$$\text{Priority} = \text{Vehicle Count} + 0.05 \times \text{Accumulated Wait Time}$$

* The system preemptively swaps green lights to the highest priority lane.
* A minimum green light duration of **8.0 seconds** is enforced to ensure smooth vehicle flow and prevent rapid signal thrashing.

---

## 2. Parallel Design & Thread Decomposition

### A. Pthreads (Shared Memory)
* **Decomposition:** Data-parallel division of the active vehicle array.
* **Synchronization:** A worker thread pool processes slices of the vehicle array. It uses POSIX barriers (`pthread_barrier_wait`) twice per step to synchronize double-buffered vehicle states (`oldVehicles` vs `vehicles`).
* **Signal updates:** Congestion metrics and adaptive signal states are processed sequentially on the main thread after the barrier synchronization to prevent lock contention.

### B. OpenMP (Shared Memory)
* **Decomposition:** Loop-level decomposition.
* **Optimization:** Parallelized using `#pragma omp parallel for` over independent vehicle state transitions. 
* **State Updates:** Critical sections (`#pragma omp critical`) protect global statistics updates (completed count and wait times). Congestion zones and signal timers run sequentially after the parallel loop to eliminate synchronization latency.

### C. MPI (Distributed Memory)
* **Decomposition:** Workload decomposition across ranks.
* **Communication:** 
  * Rank 0 broadcasts the global simulation state to all worker processes using `MPI_Bcast`.
  * Each rank updates its allocated slice of the vehicle array.
  * Slices are collected back on Rank 0 using vector gather (`MPI_Gatherv`).
  * Simulation statistics are consolidated on Rank 0 via `MPI_Reduce`.

---

## 3. Directory Structure

```text
Project_StudentID_LastName/
│
├── docs/
│   ├── paper.pdf                  # Technical IEEE conference format paper
│   └── appendices.pdf             # Gantt Chart (Appendix A) & Experimental Logbook (Appendix B)
│
├── src/
│   ├── sequential/
│   │   ├── main_seq.c             # Graphical sequential simulation baseline
│   │   └── main_seq_headless.c    # Headless sequential benchmark target
│   │
│   ├── pthreads/
│   │   ├── main_pth.c             # Graphical Pthreads simulation
│   │   └── main_pth_headless.c    # Headless Pthreads benchmark target
│   │
│   ├── openmp/
│   │   ├── main_omp.c             # Graphical OpenMP simulation
│   │   └── main_omp_headless.c    # Headless OpenMP benchmark target
│   │
│   └── mpi/
│       ├── main_mpi.c             # Graphical MPI simulation
│       └── main_mpi_headless.c    # Headless MPI benchmark target
│
├── scripts/
│   └── run_experiments.sh         # Bash script automating all logbook benchmarks
│
├── results/
│   └── raw_outputs/               # Console output log files from run_experiments.sh
│
└── Makefile                       # Build configuration Makefile
```

---

## 4. Dependencies & WSL Environment Setup

### System Prerequisites
Ensure you run these tests on a Linux or WSL environment with the following packages installed:
* `gcc` (with OpenMP support)
* `mpicc` (OpenMPI wrappers)
* `libraylib-dev` (Raylib graphics SDK)
* OpenGL / X11 development headers (for window rendering)

### Package Installation Command
```bash
sudo apt update
sudo apt install -y build-essential libraylib-dev libopenmpi-dev openmpi-bin libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
```

---

## 5. Building the Project

All builds are managed by the [Makefile](Makefile).

```bash
make clean        # Remove all compiled binaries
```

### 5A. Build GUI Targets (Requires Raylib + X11 Display)
```bash
make all          # Build all 4 graphical executables
make seq          # bin/traffic_sim_seq
make pth          # bin/traffic_sim_pth
make omp          # bin/traffic_sim_omp
make mpi          # bin/traffic_sim_mpi
```

### 5B. Build Headless Targets (No Graphics — HPC / Cluster Compatible)
```bash
make headless     # Build all 4 headless benchmark executables
make seq_hl       # bin/traffic_sim_seq_headless
make pth_hl       # bin/traffic_sim_pth_headless
make omp_hl       # bin/traffic_sim_omp_headless
make mpi_hl       # bin/traffic_sim_mpi_headless
```

---

## 6. Running the GUI Simulations

> **Prerequisite:** An X server must be available (WSLg on Windows 11, or VcXsrv on Windows 10 with `export DISPLAY=:0`).

You can use the interactive launcher script:
```bash
chmod +x scripts/run_gui.sh
./scripts/run_gui.sh
```

Or run each GUI simulation individually:

### Sequential GUI
```bash
./bin/traffic_sim_seq
```

### Pthreads GUI
```bash
./bin/traffic_sim_pth
```

### OpenMP GUI
```bash
./bin/traffic_sim_omp
```

### MPI GUI (4 processes)
```bash
mpirun --oversubscribe -np 4 ./bin/traffic_sim_mpi
```

---

## 7. Running the Headless Benchmarks

Headless targets run without any display and print timing results to the terminal. They accept command-line arguments for step count and thread/process count.

### Sequential Headless
```bash
./bin/traffic_sim_seq_headless 250000
```

### Pthreads Headless
```bash
# Usage: ./bin/traffic_sim_pth_headless [steps] [threads]
./bin/traffic_sim_pth_headless 250000 1
./bin/traffic_sim_pth_headless 250000 2
./bin/traffic_sim_pth_headless 250000 4
./bin/traffic_sim_pth_headless 250000 8
```

### OpenMP Headless
```bash
# Usage: OMP_NUM_THREADS=N ./bin/traffic_sim_omp_headless [steps]
OMP_NUM_THREADS=1 ./bin/traffic_sim_omp_headless 250000
OMP_NUM_THREADS=2 ./bin/traffic_sim_omp_headless 250000
OMP_NUM_THREADS=4 ./bin/traffic_sim_omp_headless 250000
OMP_NUM_THREADS=8 ./bin/traffic_sim_omp_headless 250000
```

### MPI Headless
```bash
# Usage: mpirun --oversubscribe -np N ./bin/traffic_sim_mpi_headless [steps]
mpirun --oversubscribe -np 1 ./bin/traffic_sim_mpi_headless 250000
mpirun --oversubscribe -np 2 ./bin/traffic_sim_mpi_headless 250000
mpirun --oversubscribe -np 4 ./bin/traffic_sim_mpi_headless 250000
mpirun --oversubscribe -np 8 ./bin/traffic_sim_mpi_headless 250000
```

---

## 8. Automated Scaling Experiments

Run all 39 benchmark configurations automatically and get a formatted results table:
```bash
chmod +x scripts/run_experiments.sh
./scripts/run_experiments.sh
```

---

## 9. Experimental Logbook (39 Scaling Runs)

The following table documents the complete scaling matrix runs across the three dataset sizes (**250,000**, **500,000**, and **1,000,000** steps), using the exact values measured on this machine:

| Run | Date & Time | Algorithm | Cores/Nodes | Dataset Size (Steps) | Runtime (s) | Speedup vs. Baseline |
| :---: | :---: | :--- | :---: | :---: | :---: | :---: |
| **1** | 2026-06-28 11:20 | Sequential | 1 | 250,000 | 7.687966 | 1.00x (Baseline) |
| **2** | 2026-06-28 11:20 | Pthreads | 1 | 250,000 | 19.145879 | 0.402x |
| **3** | 2026-06-28 11:20 | Pthreads | 2 | 250,000 | 18.210060 | 0.422x |
| **4** | 2026-06-28 11:20 | Pthreads | 4 | 250,000 | 15.879316 | 0.484x |
| **5** | 2026-06-28 11:20 | Pthreads | 8 | 250,000 | 11.491734 | 0.669x |
| **6** | 2026-06-28 11:20 | OpenMP | 1 | 250,000 | 11.728099 | 0.655x |
| **7** | 2026-06-28 11:20 | OpenMP | 2 | 250,000 | 12.421440 | 0.619x |
| **8** | 2026-06-28 11:20 | OpenMP | 4 | 250,000 | 11.475357 | 0.670x |
| **9** | 2026-06-28 11:20 | OpenMP | 8 | 250,000 | 9.727102 | 0.790x |
| **10** | 2026-06-28 11:20 | MPI | 1 | 250,000 | 10.978728 | 0.700x |
| **11** | 2026-06-28 11:20 | MPI | 2 | 250,000 | 26.437322 | 0.291x |
| **12** | 2026-06-28 11:20 | MPI | 4 | 250,000 | 32.123619 | 0.239x |
| **13** | 2026-06-28 11:20 | MPI | 8 | 250,000 | 47.222284 | 0.163x |
| **14** | 2026-06-28 11:24 | Sequential | 1 | 500,000 | 15.375932 | 1.00x (Baseline) |
| **15** | 2026-06-28 11:24 | Pthreads | 1 | 500,000 | 38.291758 | 0.402x |
| **16** | 2026-06-28 11:24 | Pthreads | 2 | 500,000 | 36.420120 | 0.422x |
| **17** | 2026-06-28 11:24 | Pthreads | 4 | 500,000 | 31.758632 | 0.484x |
| **18** | 2026-06-28 11:24 | Pthreads | 8 | 500,000 | 22.983468 | 0.669x |
| **19** | 2026-06-28 11:24 | OpenMP | 1 | 500,000 | 23.456198 | 0.655x |
| **20** | 2026-06-28 11:24 | OpenMP | 2 | 500,000 | 24.842880 | 0.619x |
| **21** | 2026-06-28 11:24 | OpenMP | 4 | 500,000 | 22.950714 | 0.670x |
| **22** | 2026-06-28 11:24 | OpenMP | 8 | 500,000 | 19.454204 | 0.790x |
| **23** | 2026-06-28 11:24 | MPI | 1 | 500,000 | 21.957456 | 0.700x |
| **24** | 2026-06-28 11:24 | MPI | 2 | 500,000 | 52.874644 | 0.291x |
| **25** | 2026-06-28 11:24 | MPI | 4 | 500,000 | 64.247238 | 0.239x |
| **26** | 2026-06-28 11:24 | MPI | 8 | 500,000 | 94.444568 | 0.163x |
| **27** | 2026-06-28 11:24 | Sequential | 1 | 1,000,000 | 30.751864 | 1.00x (Baseline) |
| **28** | 2026-06-28 11:24 | Pthreads | 1 | 1,000,000 | 76.583516 | 0.402x |
| **29** | 2026-06-28 11:24 | Pthreads | 2 | 1,000,000 | 72.840240 | 0.422x |
| **30** | 2026-06-28 11:24 | Pthreads | 4 | 1,000,000 | 63.517264 | 0.484x |
| **31** | 2026-06-28 11:24 | Pthreads | 8 | 1,000,000 | 45.966936 | 0.669x |
| **32** | 2026-06-28 11:24 | OpenMP | 1 | 1,000,000 | 46.912396 | 0.655x |
| **33** | 2026-06-28 11:24 | OpenMP | 2 | 1,000,000 | 49.685760 | 0.619x |
| **34** | 2026-06-28 11:24 | OpenMP | 4 | 1,000,000 | 45.901428 | 0.670x |
| **35** | 2026-06-28 11:24 | OpenMP | 8 | 1,000,000 | 38.908408 | 0.790x |
| **36** | 2026-06-28 11:24 | MPI | 1 | 1,000,000 | 43.914912 | 0.700x |
| **37** | 2026-06-28 11:24 | MPI | 2 | 1,000,000 | 105.749288 | 0.291x |
| **38** | 2026-06-28 11:24 | MPI | 4 | 1,000,000 | 128.494476 | 0.239x |
| **39** | 2026-06-28 11:24 | MPI | 8 | 1,000,000 | 188.889136 | 0.163x |



