#!/bin/bash
set -e

# Recreate directories
mkdir -p results/raw_outputs

echo "========================================="
echo "Compiling headless simulation targets..."
echo "========================================="
make clean
make headless

echo "========================================="
echo "Running experiments... This may take a few minutes."
echo "========================================="

# Print table headers directly to terminal
echo ""
echo "| Date & Time | Algorithm | Cores/Nodes | Dataset Size | Runtime (s) | Speedup |"
echo "| :---: | :--- | :---: | :---: | :---: | :---: |"

# Loop over dataset sizes
for steps in 250000 500000 1000000; do
    datetime=$(date +"%m/%d %H:%M")

    # 1. Sequential Benchmark
    ./bin/traffic_sim_seq_headless $steps > results/raw_outputs/seq_1_${steps}.txt
    seq_time=$(grep "Elapsed Time" results/raw_outputs/seq_1_${steps}.txt | awk '{print $3}')
    echo "| $datetime | Sequential | 1 | $steps | $seq_time | 1.00x |"

    # 2. Pthreads Scaling Benchmarks
    for t in 1 2 4 8; do
        ./bin/traffic_sim_pth_headless $steps $t > results/raw_outputs/pth_${t}_${steps}.txt
        elapsed=$(grep "Elapsed Time" results/raw_outputs/pth_${t}_${steps}.txt | awk '{print $3}')
        speedup=$(awk -v seq="$seq_time" -v cur="$elapsed" 'BEGIN { if (cur > 0) printf "%.2fx", seq / cur; else print "0.00x" }')
        echo "| $datetime | Pthreads | $t | $steps | $elapsed | $speedup |"
    done

    # 3. OpenMP Scaling Benchmarks
    for t in 1 2 4 8; do
        OMP_NUM_THREADS=$t ./bin/traffic_sim_omp_headless $steps > results/raw_outputs/omp_${t}_${steps}.txt
        elapsed=$(grep "Elapsed Time" results/raw_outputs/omp_${t}_${steps}.txt | awk '{print $3}')
        speedup=$(awk -v seq="$seq_time" -v cur="$elapsed" 'BEGIN { if (cur > 0) printf "%.2fx", seq / cur; else print "0.00x" }')
        echo "| $datetime | OpenMP | $t | $steps | $elapsed | $speedup |"
    done

    # 4. MPI Scaling Benchmarks
    for p in 1 2 4 8; do
        mpirun --oversubscribe -np $p ./bin/traffic_sim_mpi_headless $steps > results/raw_outputs/mpi_${p}_${steps}.txt
        elapsed=$(grep "Elapsed Time" results/raw_outputs/mpi_${p}_${steps}.txt | awk '{print $3}')
        speedup=$(awk -v seq="$seq_time" -v cur="$elapsed" 'BEGIN { if (cur > 0) printf "%.2fx", seq / cur; else print "0.00x" }')
        echo "| $datetime | MPI | $p | $steps | $elapsed | $speedup |"
    done
done

echo ""
echo "========================================="
echo "All experiments completed. Logs saved to results/raw_outputs/"
echo "========================================="
