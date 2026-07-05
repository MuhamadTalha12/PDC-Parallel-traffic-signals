CC = gcc
MPICC = mpicc
CFLAGS = -Wall -Wextra -O2 -std=c99 -Iinclude
LIBS = -lraylib -lGL -lm -lpthread -ldl -lrt -lX11

SEQ_SRC = src/sequential/main_seq.c
SEQ_TARGET = bin/traffic_sim_seq

PTH_SRC = src/pthreads/main_pth.c
PTH_TARGET = bin/traffic_sim_pth

OMP_SRC = src/openmp/main_omp.c
OMP_TARGET = bin/traffic_sim_omp

MPI_SRC = src/mpi/main_mpi.c
MPI_TARGET = bin/traffic_sim_mpi

# Headless benchmark targets
SEQ_HL_SRC = src/sequential/main_seq_headless.c
SEQ_HL_TARGET = bin/traffic_sim_seq_headless

PTH_HL_SRC = src/pthreads/main_pth_headless.c
PTH_HL_TARGET = bin/traffic_sim_pth_headless

OMP_HL_SRC = src/openmp/main_omp_headless.c
OMP_HL_TARGET = bin/traffic_sim_omp_headless

MPI_HL_SRC = src/mpi/main_mpi_headless.c
MPI_HL_TARGET = bin/traffic_sim_mpi_headless

.PHONY: all clean run seq pth omp mpi parallel seq_hl pth_hl omp_hl mpi_hl headless

# Centralized build rule
all: seq parallel

seq: $(SEQ_TARGET)
$(SEQ_TARGET): $(SEQ_SRC)
	$(CC) $(CFLAGS) -o $(SEQ_TARGET) $(SEQ_SRC) $(LIBS)

pth: $(PTH_TARGET)
$(PTH_TARGET): $(PTH_SRC)
	$(CC) $(CFLAGS) -o $(PTH_TARGET) $(PTH_SRC) $(LIBS)

omp: $(OMP_TARGET)
$(OMP_TARGET): $(OMP_SRC)
	$(CC) $(CFLAGS) -fopenmp -o $(OMP_TARGET) $(OMP_SRC) $(LIBS)

mpi: $(MPI_TARGET)
$(MPI_TARGET): $(MPI_SRC)
	$(MPICC) $(CFLAGS) -o $(MPI_TARGET) $(MPI_SRC) $(LIBS)

parallel: pth omp mpi

# Headless rules
seq_hl: $(SEQ_HL_TARGET)
$(SEQ_HL_TARGET): $(SEQ_HL_SRC)
	$(CC) $(CFLAGS) -o $(SEQ_HL_TARGET) $(SEQ_HL_SRC) -lm -lrt

pth_hl: $(PTH_HL_TARGET)
$(PTH_HL_TARGET): $(PTH_HL_SRC)
	$(CC) $(CFLAGS) -o $(PTH_HL_TARGET) $(PTH_HL_SRC) -lm -lpthread -lrt

omp_hl: $(OMP_HL_TARGET)
$(OMP_HL_TARGET): $(OMP_HL_SRC)
	$(CC) $(CFLAGS) -fopenmp -o $(OMP_HL_TARGET) $(OMP_HL_SRC) -lm -lrt

mpi_hl: $(MPI_HL_TARGET)
$(MPI_HL_TARGET): $(MPI_HL_SRC)
	$(MPICC) $(CFLAGS) -o $(MPI_HL_TARGET) $(MPI_HL_SRC) -lm -lrt

headless: seq_hl pth_hl omp_hl mpi_hl

run: seq
	$(SEQ_TARGET)

clean:
	rm -f bin/traffic_sim_seq bin/traffic_sim_pth bin/traffic_sim_omp bin/traffic_sim_mpi bin/traffic_sim_seq_headless bin/traffic_sim_pth_headless bin/traffic_sim_omp_headless bin/traffic_sim_mpi_headless

