#!/bin/bash
set -e

echo "========================================="
echo "Building SmartTraffic Graphical Targets..."
echo "========================================="
make clean
make

echo ""
echo "Select which Graphical Simulation version to run:"
echo "1) Sequential Simulation"
echo "2) Pthreads Parallel Simulation (4 Threads)"
echo "3) OpenMP Parallel Simulation (4 Threads)"
echo "4) MPI Distributed Simulation (4 Processes)"
echo "5) Exit"
echo ""
read -p "Enter choice [1-5]: " choice

case $choice in
    1)
        echo "Launching Sequential GUI..."
        ./bin/traffic_sim_seq
        ;;
    2)
        echo "Launching Pthreads GUI..."
        ./bin/traffic_sim_pth
        ;;
    3)
        echo "Launching OpenMP GUI..."
        ./bin/traffic_sim_omp
        ;;
    4)
        echo "Launching MPI GUI (using mpirun -np 4)..."
        mpirun --oversubscribe -np 4 ./bin/traffic_sim_mpi
        ;;
    *)
        echo "Exiting."
        exit 0
        ;;
esac
