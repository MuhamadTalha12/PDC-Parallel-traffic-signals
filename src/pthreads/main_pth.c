#define _XOPEN_SOURCE 600
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <pthread.h>
#include "raylib.h"

#define SCREEN_WIDTH 1000
#define SCREEN_HEIGHT 700
#define MAX_VEHICLES 96

#define VEHICLE_LENGTH 34.0f
#define VEHICLE_WIDTH 18.0f

#define ROAD_SIZE 140
#define LANE_OFFSET 24.0f
#define STOP_GAP 10.0f
#define SAFE_GAP 52.0f
#define SPAWN_INTERVAL 0.75f
#define SIGNAL_GREEN_SECONDS 30.0f

#define INTERSECTION_LEFT ((SCREEN_WIDTH - ROAD_SIZE) / 2)
#define INTERSECTION_RIGHT ((SCREEN_WIDTH + ROAD_SIZE) / 2)
#define INTERSECTION_TOP ((SCREEN_HEIGHT - ROAD_SIZE) / 2)
#define INTERSECTION_BOTTOM ((SCREEN_HEIGHT + ROAD_SIZE) / 2)

#define NUM_THREADS 4

typedef enum {
    DIR_NORTH = 0,
    DIR_EAST,
    DIR_SOUTH,
    DIR_WEST,
    DIRECTION_COUNT
} Direction;

typedef struct {
    float x;
    float y;
    float speed;
    float baseSpeed;
    float waitTime;
    int direction;
    int lane;
    bool active;
    bool hasPassedIntersection;
} Vehicle;

typedef struct {
    float greenTime[DIRECTION_COUNT];
    int currentState;
    float timer;
    bool isAdaptive;
} TrafficSignal;

typedef struct {
    int vehicleCount;
    float density;
    float waitingTime;
} CongestionZone;

typedef struct {
    Vehicle vehicles[MAX_VEHICLES];
    int spawnSequence[DIRECTION_COUNT];
    int activeVehicleCount;
    int completedVehicleCount;
    float totalWaitTime;
    float spawnTimers[DIRECTION_COUNT];
    float nextSpawnInterval[DIRECTION_COUNT];
    TrafficSignal signal;
    CongestionZone congestion[DIRECTION_COUNT];
} Simulation;

static const bool SHOULD_SPAWN_TRAFFIC[DIRECTION_COUNT] = {
    true,  /* North: busy */
    true,  /* East: sparse */
    true,  /* South: busy */
    true   /* West: busy */
};

// Concurrency synchronization variables
static pthread_t threads[NUM_THREADS];
static pthread_t adaptiveThread;
static pthread_barrier_t barrierStart;
static pthread_barrier_t barrierEnd;
static pthread_mutex_t simMutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t congestionCond = PTHREAD_COND_INITIALIZER;
static pthread_cond_t signalUpdatedCond = PTHREAD_COND_INITIALIZER;

static bool threadsRunning = true;
static bool congestionPending = false;
static float currentDeltaTime = 0.0f;
static Simulation *globalSimPtr = NULL;

typedef struct {
    int threadId;
    Simulation *sim;
    const Vehicle *oldVehicles;
    float deltaTime;
} ThreadData;

static ThreadData threadData[NUM_THREADS];

const char *DirectionName(int direction)
{
    switch (direction) {
    case DIR_NORTH: return "North";
    case DIR_EAST:  return "East";
    case DIR_SOUTH: return "South";
    case DIR_WEST:  return "West";
    default:        return "Unknown";
    }
}

void InitTrafficSignal(TrafficSignal *signal, float greenSeconds)
{
    for (int i = 0; i < DIRECTION_COUNT; i++) {
        signal->greenTime[i] = greenSeconds;
    }
    signal->currentState = DIR_EAST;
    signal->timer = 0.0f;
    signal->isAdaptive = true; // Enabled for smart dynamic signals
}

static Vector2 DirectionStep(int direction)
{
    switch (direction) {
    case DIR_NORTH: return (Vector2){0.0f, 1.0f};
    case DIR_EAST:  return (Vector2){-1.0f, 0.0f};
    case DIR_SOUTH: return (Vector2){0.0f, -1.0f};
    case DIR_WEST:  return (Vector2){1.0f, 0.0f};
    default:        return (Vector2){0.0f, 0.0f};
    }
}

static float VehicleProgress(const Vehicle *vehicle)
{
    switch (vehicle->direction) {
    case DIR_NORTH: return vehicle->y;
    case DIR_EAST:  return (float)SCREEN_WIDTH - vehicle->x;
    case DIR_SOUTH: return (float)SCREEN_HEIGHT - vehicle->y;
    case DIR_WEST:  return vehicle->x;
    default:        return 0.0f;
    }
}

static float StopLineProgress(int direction)
{
    switch (direction) {
    case DIR_NORTH: return (float)INTERSECTION_TOP - VEHICLE_LENGTH - STOP_GAP;
    case DIR_EAST:  return (float)SCREEN_WIDTH - INTERSECTION_RIGHT - VEHICLE_LENGTH - STOP_GAP;
    case DIR_SOUTH: return (float)SCREEN_HEIGHT - INTERSECTION_BOTTOM - VEHICLE_LENGTH - STOP_GAP;
    case DIR_WEST:  return (float)INTERSECTION_LEFT - VEHICLE_LENGTH - STOP_GAP;
    default:        return 0.0f;
    }
}

static bool OutsideScreen(const Vehicle *vehicle)
{
    switch (vehicle->direction) {
    case DIR_NORTH: return vehicle->y > SCREEN_HEIGHT + 80.0f;
    case DIR_EAST:  return vehicle->x < -80.0f;
    case DIR_SOUTH: return vehicle->y < -80.0f;
    case DIR_WEST:  return vehicle->x > SCREEN_WIDTH + 80.0f;
    default:        return true;
    }
}

static float GetRandomSpawnInterval(int direction)
{
    switch (direction) {
    case DIR_NORTH: return 0.6f + (float)GetRandomValue(0, 60) / 100.0f;
    case DIR_EAST:  return 3.5f + (float)GetRandomValue(0, 250) / 100.0f;
    case DIR_SOUTH: return 2.0f + (float)GetRandomValue(0, 200) / 100.0f;
    case DIR_WEST:  return 1.5f + (float)GetRandomValue(0, 150) / 100.0f;
    default:        return 2.0f;
    }
}

static bool IsSpawnZoneClear(const Simulation *sim, int direction)
{
    for (int i = 0; i < MAX_VEHICLES; i++) {
        const Vehicle *v = &sim->vehicles[i];
        if (v->active && v->direction == direction) {
            float progress = VehicleProgress(v);
            if (progress < -VEHICLE_LENGTH + SAFE_GAP) {
                return false;
            }
        }
    }
    return true;
}

static void ConfigureSpawnAtProgress(Vehicle *vehicle, int direction, float progress, int sequence)
{
    vehicle->speed = 115.0f + (float)((sequence % 3) * 10);
    vehicle->baseSpeed = vehicle->speed;
    vehicle->waitTime = 0.0f;
    vehicle->direction = direction;
    vehicle->lane = 0;
    vehicle->active = true;
    vehicle->hasPassedIntersection = false;

    switch (direction) {
    case DIR_NORTH:
        vehicle->x = SCREEN_WIDTH / 2.0f - LANE_OFFSET;
        vehicle->y = progress;
        break;
    case DIR_EAST:
        vehicle->x = (float)SCREEN_WIDTH - progress;
        vehicle->y = SCREEN_HEIGHT / 2.0f - LANE_OFFSET;
        break;
    case DIR_SOUTH:
        vehicle->x = SCREEN_WIDTH / 2.0f + LANE_OFFSET;
        vehicle->y = (float)SCREEN_HEIGHT - progress;
        break;
    case DIR_WEST:
        vehicle->x = progress;
        vehicle->y = SCREEN_HEIGHT / 2.0f + LANE_OFFSET;
        break;
    }
}

static bool TrySpawnVehicleAtProgress(Simulation *sim, int direction, float progress)
{
    for (int i = 0; i < MAX_VEHICLES; i++) {
        if (!sim->vehicles[i].active) {
            ConfigureSpawnAtProgress(&sim->vehicles[i], direction, progress, sim->spawnSequence[direction]);
            sim->spawnSequence[direction]++;
            return true;
        }
    }
    return false;
}

static bool TrySpawnVehicle(Simulation *sim, int direction)
{
    if (!IsSpawnZoneClear(sim, direction)) {
        return false;
    }
    return TrySpawnVehicleAtProgress(sim, direction, -VEHICLE_LENGTH);
}

static void SpawnVehicles(Simulation *sim, float deltaTime)
{
    for (int direction = 0; direction < DIRECTION_COUNT; direction++) {
        if (!SHOULD_SPAWN_TRAFFIC[direction]) {
            continue;
        }
        sim->spawnTimers[direction] += deltaTime;
        if (sim->spawnTimers[direction] >= sim->nextSpawnInterval[direction]) {
            sim->spawnTimers[direction] = 0.0f;
            sim->nextSpawnInterval[direction] = GetRandomSpawnInterval(direction);
            TrySpawnVehicle(sim, direction);
        }
    }
}

static bool IsAheadInSameLane(const Vehicle *vehicles, int candidateIdx, int vehicleIdx)
{
    if (candidateIdx == vehicleIdx) {
        return false;
    }
    const Vehicle *candidate = &vehicles[candidateIdx];
    const Vehicle *vehicle = &vehicles[vehicleIdx];

    if (!candidate->active ||
        candidate->direction != vehicle->direction ||
        candidate->lane != vehicle->lane) {
        return false;
    }
    float candidateProgress = VehicleProgress(candidate);
    float vehicleProgress = VehicleProgress(vehicle);
    return candidateProgress > vehicleProgress &&
           candidateProgress - vehicleProgress < SAFE_GAP;
}

static bool ShouldStopForCarAhead(const Vehicle *vehicles, int vehicleIdx)
{
    for (int i = 0; i < MAX_VEHICLES; i++) {
        if (IsAheadInSameLane(vehicles, i, vehicleIdx)) {
            return true;
        }
    }
    return false;
}

static bool ShouldStopForSignal(const Simulation *sim, const Vehicle *vehicle)
{
    if (vehicle->hasPassedIntersection) {
        return false;
    }
    float progress = VehicleProgress(vehicle);
    float stopProgress = StopLineProgress(vehicle->direction);
    if (progress >= stopProgress) {
        return false;
    }
    // Shared signal state read
    pthread_mutex_lock(&simMutex);
    bool isGreen = (sim->signal.currentState == vehicle->direction);
    pthread_mutex_unlock(&simMutex);

    if (isGreen) {
        return false;
    }

    return progress >= stopProgress - 5.0f;
}

static void UpdateVehicle(Simulation *sim, const Vehicle *oldVehicles, int vehicleIdx, float deltaTime)
{
    Vehicle *vehicle = &sim->vehicles[vehicleIdx];
    bool shouldStop = ShouldStopForSignal(sim, vehicle) ||
                      ShouldStopForCarAhead(oldVehicles, vehicleIdx);
    
    if (shouldStop) {
        vehicle->speed = 0.0f;
        vehicle->waitTime += deltaTime;
        return;
    }

    float progress = VehicleProgress(vehicle);
    float stopProgress = StopLineProgress(vehicle->direction);
    bool enteringIntersection = (progress >= stopProgress - 5.0f && progress <= stopProgress + 2.0f);

    // Stateless Intersection occupancy checking (deadlock-proof collision prevention)
    if (enteringIntersection && !vehicle->hasPassedIntersection) {
        bool conflict = false;
        for (int k = 0; k < MAX_VEHICLES; k++) {
            const Vehicle *candidate = &oldVehicles[k];
            if (candidate->active && candidate->direction != vehicle->direction) {
                float candProgress = VehicleProgress(candidate);
                float candStopProgress = StopLineProgress(candidate->direction);
                if (candProgress > candStopProgress + 2.0f && candProgress <= candStopProgress + ROAD_SIZE) {
                    conflict = true;
                    break;
                }
            }
        }
        if (conflict) {
            vehicle->speed = 0.0f;
            vehicle->waitTime += deltaTime;
            return;
        }
    }

    Vector2 step = DirectionStep(vehicle->direction);
    vehicle->speed = vehicle->baseSpeed;
    vehicle->x += step.x * vehicle->speed * deltaTime;
    vehicle->y += step.y * vehicle->speed * deltaTime;

    if (VehicleProgress(vehicle) > stopProgress + ROAD_SIZE) {
        vehicle->hasPassedIntersection = true;
    }

    if (OutsideScreen(vehicle)) {
        vehicle->active = false;
        pthread_mutex_lock(&simMutex);
        sim->completedVehicleCount++;
        sim->totalWaitTime += vehicle->waitTime;
        pthread_mutex_unlock(&simMutex);
    }
}

static void UpdateCongestion(Simulation *sim)
{
    memset(sim->congestion, 0, sizeof(sim->congestion));
    sim->activeVehicleCount = 0;

    for (int i = 0; i < MAX_VEHICLES; i++) {
        Vehicle *vehicle = &sim->vehicles[i];
        if (!vehicle->active) {
            continue;
        }
        CongestionZone *zone = &sim->congestion[vehicle->direction];
        float progress = VehicleProgress(vehicle);
        float stopProgress = StopLineProgress(vehicle->direction);

        sim->activeVehicleCount++;
        zone->waitingTime += vehicle->waitTime;

        if (!vehicle->hasPassedIntersection &&
            progress > stopProgress - 180.0f &&
            progress < stopProgress + 40.0f) {
            zone->vehicleCount++;
        }
    }

    for (int direction = 0; direction < DIRECTION_COUNT; direction++) {
        sim->congestion[direction].density =
            (float)sim->congestion[direction].vehicleCount / 8.0f;
    }
}

static void UpdateAdaptiveSignal(Simulation *sim, float deltaTime)
{
    TrafficSignal *signal = &sim->signal;
    signal->timer += deltaTime;

    // Minimum green duration of 8.0 seconds to prevent too rapid switching
    if (signal->timer >= 8.0f) {
        float priorities[DIRECTION_COUNT];
        for (int i = 0; i < DIRECTION_COUNT; i++) {
            priorities[i] = (float)sim->congestion[i].vehicleCount + 0.05f * sim->congestion[i].waitingTime;
        }

        int currentDir = signal->currentState;
        int bestDir = currentDir;
        float maxPriority = priorities[currentDir];

        for (int i = 0; i < DIRECTION_COUNT; i++) {
            if (priorities[i] > maxPriority) {
                maxPriority = priorities[i];
                bestDir = i;
            }
        }

        // Switch to the direction with the highest priority to prevent starvation
        if (bestDir != currentDir) {
            signal->currentState = bestDir;
            float density = sim->congestion[bestDir].density;
            signal->greenTime[bestDir] = 10.0f + 25.0f * density;
            signal->timer = 0.0f;
            return;
        }
    }

    // Normal expiration check in case no preemption occurred
    if (signal->timer >= signal->greenTime[signal->currentState]) {
        float priorities[DIRECTION_COUNT];
        for (int i = 0; i < DIRECTION_COUNT; i++) {
            priorities[i] = (float)sim->congestion[i].vehicleCount + 0.05f * sim->congestion[i].waitingTime;
        }

        int bestDir = (signal->currentState + 1) % DIRECTION_COUNT;
        float maxPriority = priorities[bestDir];

        for (int i = 0; i < DIRECTION_COUNT; i++) {
            if (priorities[i] > maxPriority) {
                maxPriority = priorities[i];
                bestDir = i;
            }
        }

        signal->currentState = bestDir;
        float density = sim->congestion[bestDir].density;
        signal->greenTime[bestDir] = 10.0f + 25.0f * density;
        signal->timer = 0.0f;
    }
}

static void DrawRoads(void)
{
    ClearBackground((Color){232, 235, 232, 255});
    DrawRectangle(0, INTERSECTION_TOP, SCREEN_WIDTH, ROAD_SIZE, DARKGRAY);
    DrawRectangle(INTERSECTION_LEFT, 0, ROAD_SIZE, SCREEN_HEIGHT, DARKGRAY);
    DrawRectangle(INTERSECTION_LEFT, INTERSECTION_TOP, ROAD_SIZE, ROAD_SIZE, GRAY);

    DrawLine(0, SCREEN_HEIGHT / 2, SCREEN_WIDTH, SCREEN_HEIGHT / 2, YELLOW);
    DrawLine(SCREEN_WIDTH / 2, 0, SCREEN_WIDTH / 2, SCREEN_HEIGHT, YELLOW);

    DrawLine(INTERSECTION_LEFT, INTERSECTION_TOP, INTERSECTION_RIGHT, INTERSECTION_TOP, WHITE);
    DrawLine(INTERSECTION_LEFT, INTERSECTION_BOTTOM, INTERSECTION_RIGHT, INTERSECTION_BOTTOM, WHITE);
    DrawLine(INTERSECTION_LEFT, INTERSECTION_TOP, INTERSECTION_LEFT, INTERSECTION_BOTTOM, WHITE);
    DrawLine(INTERSECTION_RIGHT, INTERSECTION_TOP, INTERSECTION_RIGHT, INTERSECTION_BOTTOM, WHITE);
}

static void DrawTrafficLight(int x, int y, bool green)
{
    DrawRectangle(x, y, 26, 58, BLACK);
    DrawCircle(x + 13, y + 16, 9, green ? GREEN : DARKGRAY);
    DrawCircle(x + 13, y + 42, 9, green ? DARKGRAY : RED);
}

static void DrawTrafficSignals(const TrafficSignal *signal)
{
    DrawTrafficLight(INTERSECTION_LEFT - 42, INTERSECTION_TOP - 72, signal->currentState == DIR_NORTH);
    DrawTrafficLight(INTERSECTION_RIGHT + 18, INTERSECTION_TOP - 72, signal->currentState == DIR_EAST);
    DrawTrafficLight(INTERSECTION_RIGHT + 18, INTERSECTION_BOTTOM + 16, signal->currentState == DIR_SOUTH);
    DrawTrafficLight(INTERSECTION_LEFT - 42, INTERSECTION_BOTTOM + 16, signal->currentState == DIR_WEST);
}

static void DrawVehicle(const Vehicle *vehicle)
{
    Color color = BLUE;
    Rectangle body;

    switch (vehicle->direction) {
    case DIR_NORTH:
    case DIR_SOUTH:
        body = (Rectangle){vehicle->x - VEHICLE_WIDTH / 2.0f, vehicle->y, VEHICLE_WIDTH, VEHICLE_LENGTH};
        break;
    default:
        body = (Rectangle){vehicle->x, vehicle->y - VEHICLE_WIDTH / 2.0f, VEHICLE_LENGTH, VEHICLE_WIDTH};
        break;
    }

    if (vehicle->speed == 0.0f) {
        color = SKYBLUE;
    }

    DrawRectangleRec(body, color);
    DrawRectangleLinesEx(body, 1.0f, BLACK);
}

static void DrawStats(const Simulation *sim)
{
    float completedAverageWait = sim->completedVehicleCount > 0
                                     ? sim->totalWaitTime / sim->completedVehicleCount
                                     : 0.0f;
    int y = 18;

    DrawText("Traffic Simulation (Pthread)", 18, y, 22, BLACK);
    y += 34;
    DrawText("Green adjusts dynamically based on sensor density. Skips empty lanes.", 18, y, 16, MAROON);
    y += 24;
    DrawText(TextFormat("Active vehicles: %d", sim->activeVehicleCount), 18, y, 18, BLACK);
    y += 24;
    DrawText(TextFormat("Completed vehicles: %d", sim->completedVehicleCount), 18, y, 18, BLACK);
    y += 24;
    DrawText(TextFormat("Average wait: %.1fs", completedAverageWait), 18, y, 18, BLACK);
    y += 24;
    DrawText(TextFormat("Green direction: %s (%.1fs left)",
                        DirectionName(sim->signal.currentState),
                        sim->signal.greenTime[sim->signal.currentState] - sim->signal.timer),
             18, y, 18, BLACK);

    y = SCREEN_HEIGHT - 122;
    DrawText("Congestion near stop lines", 18, y, 18, BLACK);
    y += 24;

    for (int direction = 0; direction < DIRECTION_COUNT; direction++) {
        const CongestionZone *zone = &sim->congestion[direction];
        DrawText(TextFormat("%s: %d vehicles, density %.2f%s",
                            DirectionName(direction),
                            zone->vehicleCount,
                            fminf(zone->density, 1.0f),
                            SHOULD_SPAWN_TRAFFIC[direction] ? "" : " (empty demand)"),
                   18, y, 16, BLACK);
        y += 20;
    }
}

void InitSimulation(Simulation *sim)
{
    memset(sim, 0, sizeof(*sim));
    InitTrafficSignal(&sim->signal, SIGNAL_GREEN_SECONDS);

    for (int direction = 0; direction < DIRECTION_COUNT; direction++) {
        sim->spawnTimers[direction] = 0.0f;
        sim->nextSpawnInterval[direction] = GetRandomSpawnInterval(direction);
    }

    for (int direction = 0; direction < DIRECTION_COUNT; direction++) {
        if (!SHOULD_SPAWN_TRAFFIC[direction]) {
            continue;
        }

        int numVehicles = 0;
        switch (direction) {
        case DIR_EAST:  numVehicles = GetRandomValue(2, 10); break;
        case DIR_WEST:  numVehicles = GetRandomValue(5, 8); break;
        case DIR_NORTH: numVehicles = GetRandomValue(3, 5); break;
        case DIR_SOUTH: numVehicles = GetRandomValue(1, 3); break;
        }

        float stopLine = StopLineProgress(direction);
        for (int k = 0; k < numVehicles; k++) {
            float progress = stopLine - k * SAFE_GAP;
            TrySpawnVehicleAtProgress(sim, direction, progress);
        }
    }
    UpdateCongestion(sim);
}

void UpdateSimulation(Simulation *sim, float deltaTime)
{
    // Sequentially update spawners
    SpawnVehicles(sim, deltaTime);

    // Double buffering
    static Vehicle oldVehicles[MAX_VEHICLES];
    memcpy(oldVehicles, sim->vehicles, sizeof(oldVehicles));

    // Update parameters for worker threads
    for (int i = 0; i < NUM_THREADS; i++) {
        threadData[i].sim = sim;
        threadData[i].oldVehicles = oldVehicles;
        threadData[i].deltaTime = deltaTime;
    }

    // Wake workers up for vehicle engine processing
    pthread_barrier_wait(&barrierStart);

    // Wait for workers to finish updating vehicles
    pthread_barrier_wait(&barrierEnd);

    // Notify Adaptive Signal & Congestion Thread via Condition Variable
    pthread_mutex_lock(&simMutex);
    currentDeltaTime = deltaTime;
    globalSimPtr = sim;
    congestionPending = true;
    pthread_cond_signal(&congestionCond);
    pthread_mutex_unlock(&simMutex);

    // Wait for signal/congestion update to finish
    pthread_mutex_lock(&simMutex);
    while (congestionPending && threadsRunning) {
        pthread_cond_wait(&signalUpdatedCond, &simMutex);
    }
    pthread_mutex_unlock(&simMutex);
}

void DrawSimulation(const Simulation *sim)
{
    DrawRoads();
    DrawTrafficSignals(&sim->signal);

    for (int i = 0; i < MAX_VEHICLES; i++) {
        if (sim->vehicles[i].active) {
            DrawVehicle(&sim->vehicles[i]);
        }
    }

    DrawStats(sim);
    DrawFPS(SCREEN_WIDTH - 92, 16);
}

void *WorkerFunc(void *arg)
{
    ThreadData *data = (ThreadData *)arg;
    int threadId = data->threadId;

    while (true) {
        pthread_barrier_wait(&barrierStart);

        if (!threadsRunning) {
            break;
        }

        int chunk = MAX_VEHICLES / NUM_THREADS;
        int start = threadId * chunk;
        int end = (threadId == NUM_THREADS - 1) ? MAX_VEHICLES : start + chunk;

        for (int i = start; i < end; i++) {
            if (data->sim->vehicles[i].active) {
                UpdateVehicle(data->sim, data->oldVehicles, i, data->deltaTime);
            }
        }

        pthread_barrier_wait(&barrierEnd);
    }
    return NULL;
}

void *AdaptiveSignalThreadFunc(void *arg)
{
    (void)arg;
    while (true) {
        pthread_mutex_lock(&simMutex);
        while (!congestionPending && threadsRunning) {
            pthread_cond_wait(&congestionCond, &simMutex);
        }

        if (!threadsRunning) {
            pthread_mutex_unlock(&simMutex);
            break;
        }

        // Asynchronous Congestion Calculation Node
        UpdateCongestion(globalSimPtr);

        // Asynchronous Adaptive Signal Controller
        UpdateAdaptiveSignal(globalSimPtr, currentDeltaTime);

        congestionPending = false;
        pthread_cond_signal(&signalUpdatedCond);
        pthread_mutex_unlock(&simMutex);
    }
    return NULL;
}

int main(void)
{
    Simulation simulation;

    // Initialize barriers (NUM_THREADS workers + 1 main thread = NUM_THREADS + 1)
    pthread_barrier_init(&barrierStart, NULL, NUM_THREADS + 1);
    pthread_barrier_init(&barrierEnd, NULL, NUM_THREADS + 1);

    // Create workers
    for (int i = 0; i < NUM_THREADS; i++) {
        threadData[i].threadId = i;
        pthread_create(&threads[i], NULL, WorkerFunc, &threadData[i]);
    }

    // Create asynchronous adaptive signal controller thread
    pthread_create(&adaptiveThread, NULL, AdaptiveSignalThreadFunc, NULL);

    InitWindow(SCREEN_WIDTH, SCREEN_HEIGHT, "Traffic Simulation (Pthread)");
    SetTargetFPS(60);

    InitSimulation(&simulation);

    while (!WindowShouldClose()) {
        float deltaTime = GetFrameTime();
        UpdateSimulation(&simulation, deltaTime);

        BeginDrawing();
        DrawSimulation(&simulation);
        EndDrawing();
    }

    CloseWindow();

    // Terminate worker threads
    threadsRunning = false;
    pthread_barrier_wait(&barrierStart);
    for (int i = 0; i < NUM_THREADS; i++) {
        pthread_join(threads[i], NULL);
    }

    // Terminate adaptive thread
    pthread_mutex_lock(&simMutex);
    congestionPending = true;
    pthread_cond_signal(&congestionCond);
    pthread_mutex_unlock(&simMutex);
    pthread_join(adaptiveThread, NULL);

    pthread_barrier_destroy(&barrierStart);
    pthread_barrier_destroy(&barrierEnd);
    pthread_mutex_destroy(&simMutex);

    return 0;
}
