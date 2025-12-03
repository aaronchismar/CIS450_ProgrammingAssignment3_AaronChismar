#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <semaphore.h>
#include <unistd.h>
#include <time.h>

// =============================================================================
// CONSTANTS
// =============================================================================

// Time periods (in microseconds for usleep)
#define STOP_TIME      2000000   // 2 seconds to stop at sign
#define DELTA_LEFT     5000000   // 5 seconds for left turn
#define DELTA_STRAIGHT 4000000   // 4 seconds for straight
#define DELTA_RIGHT    3000000   // 3 seconds for right turn

// Direction characters
#define NORTH '^'
#define SOUTH 'v'
#define EAST  '>'
#define WEST  '<'

// Quadrant indices (for consistent lock ordering)
#define NW 0
#define NE 1
#define SW 2
#define SE 3

// Direction indices
#define DIR_NORTH 0
#define DIR_SOUTH 1
#define DIR_EAST  2
#define DIR_WEST  3

// =============================================================================
// DATA STRUCTURES
// =============================================================================

typedef struct _directions {
    char dir_original;
    char dir_target;
} directions;

typedef struct _car {
    int cid;                // Car ID
    double arrival_time;    // When the car should arrive
    directions dir;         // Original and target directions
    int arrival_order;      // Order in which car arrived at stop sign
} car;

// =============================================================================
// GLOBAL SYNCHRONIZATION PRIMITIVES
// =============================================================================

// Head-of-line locks for each direction (N, S, E, W)
pthread_mutex_t lane_lock[4];

// For each quadrant, we track which direction currently "owns" it
// and how many cars from that direction are using it (readers-writers style)
pthread_mutex_t quadrant_lock[4];      // Protects the quadrant state
int quadrant_owner[4];                  // Which direction owns it (-1 = free)
int quadrant_count[4];                  // How many cars from owner direction are using it
pthread_cond_t quadrant_free[4];        // Signal when quadrant becomes free

// Arrival ordering - track who's waiting at each stop sign
int waiting_order[4] = {-1, -1, -1, -1};  // Arrival order of car at front of each stop sign
pthread_mutex_t waiting_lock;
pthread_cond_t priority_changed;

// Global arrival counter
int arrival_counter = 0;
pthread_mutex_t arrival_lock;

// Start time for simulation
double start_time;

// =============================================================================
// HELPER FUNCTIONS
// =============================================================================

// Get current time in seconds since simulation start
double get_time() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9 - start_time;
}

// Convert direction char to index
int dir_to_index(char dir) {
    switch(dir) {
        case NORTH: return DIR_NORTH;
        case SOUTH: return DIR_SOUTH;
        case EAST:  return DIR_EAST;
        case WEST:  return DIR_WEST;
        default:    return -1;
    }
}

// Determine turn type: 0 = right, 1 = straight, 2 = left
int get_turn_type(char from, char to) {
    if (from == to) {
        return 1; // Straight
    }
    // Right turns (clockwise): N->E, E->S, S->W, W->N
    if ((from == NORTH && to == EAST) ||
        (from == EAST && to == SOUTH) ||
        (from == SOUTH && to == WEST) ||
        (from == WEST && to == NORTH)) {
        return 0; // Right
    }
    return 2; // Left
}

// Get crossing time based on turn type
int get_crossing_time(int turn_type) {
    switch(turn_type) {
        case 0: return DELTA_RIGHT;
        case 1: return DELTA_STRAIGHT;
        case 2: return DELTA_LEFT;
        default: return DELTA_STRAIGHT;
    }
}

// Get quadrants needed for a given path
int get_quadrants_needed(char from, char to, int* quadrants_needed) {
    int count = 0;
    
    if (from == NORTH) {  // Entering from South, traveling north
        if (to == NORTH) {      // Straight
            quadrants_needed[count++] = SE;
            quadrants_needed[count++] = NE;
        } else if (to == EAST) { // Right turn
            quadrants_needed[count++] = SE;
        } else if (to == WEST) { // Left turn
            quadrants_needed[count++] = SE;
            quadrants_needed[count++] = NE;
            quadrants_needed[count++] = NW;
        }
    } else if (from == SOUTH) {  // Entering from North, traveling south
        if (to == SOUTH) {      // Straight
            quadrants_needed[count++] = NW;
            quadrants_needed[count++] = SW;
        } else if (to == WEST) { // Right turn
            quadrants_needed[count++] = NW;
        } else if (to == EAST) { // Left turn
            quadrants_needed[count++] = NW;
            quadrants_needed[count++] = SW;
            quadrants_needed[count++] = SE;
        }
    } else if (from == EAST) {  // Entering from West, traveling east
        if (to == EAST) {       // Straight
            quadrants_needed[count++] = SW;
            quadrants_needed[count++] = SE;
        } else if (to == SOUTH) { // Right turn
            quadrants_needed[count++] = SW;
        } else if (to == NORTH) { // Left turn
            quadrants_needed[count++] = SW;
            quadrants_needed[count++] = SE;
            quadrants_needed[count++] = NE;
        }
    } else if (from == WEST) {  // Entering from East, traveling west
        if (to == WEST) {       // Straight
            quadrants_needed[count++] = NE;
            quadrants_needed[count++] = NW;
        } else if (to == NORTH) { // Right turn
            quadrants_needed[count++] = NE;
        } else if (to == SOUTH) { // Left turn
            quadrants_needed[count++] = NE;
            quadrants_needed[count++] = NW;
            quadrants_needed[count++] = SW;
        }
    }
    
    return count;
}

// Sort quadrants for consistent lock ordering
void sort_quadrants(int* quads, int count) {
    for (int i = 0; i < count - 1; i++) {
        for (int j = i + 1; j < count; j++) {
            if (quads[i] > quads[j]) {
                int temp = quads[i];
                quads[i] = quads[j];
                quads[j] = temp;
            }
        }
    }
}

// Spin function (simulate crossing time)
void Spin(int microseconds) {
    usleep(microseconds);
}

// =============================================================================
// QUADRANT ACQUISITION (Readers-Writers Style)
// =============================================================================

// Acquire a quadrant - allows multiple cars from same direction
void acquire_quadrant(int q, int dir_idx) {
    pthread_mutex_lock(&quadrant_lock[q]);
    
    // Wait until quadrant is free OR owned by our direction
    while (quadrant_owner[q] != -1 && quadrant_owner[q] != dir_idx) {
        pthread_cond_wait(&quadrant_free[q], &quadrant_lock[q]);
    }
    
    // Take ownership or join existing group
    quadrant_owner[q] = dir_idx;
    quadrant_count[q]++;
    
    pthread_mutex_unlock(&quadrant_lock[q]);
}

// Release a quadrant
void release_quadrant(int q) {
    pthread_mutex_lock(&quadrant_lock[q]);
    
    quadrant_count[q]--;
    if (quadrant_count[q] == 0) {
        quadrant_owner[q] = -1;
        pthread_cond_broadcast(&quadrant_free[q]);
    }
    
    pthread_mutex_unlock(&quadrant_lock[q]);
}

// =============================================================================
// MAIN TRAFFIC CONTROL FUNCTIONS
// =============================================================================

void ArriveIntersection(car* c) {
    int dir_idx = dir_to_index(c->dir.dir_original);
    
    // Print arrival message
    printf("Time %.1f: Car %d (%c %c) arriving\n", 
           get_time(), c->cid, c->dir.dir_original, c->dir.dir_target);
    
    // Stop at the sign for 2 seconds
    usleep(STOP_TIME);
    
    // Acquire head-of-line lock (wait for cars ahead in same lane)
    pthread_mutex_lock(&lane_lock[dir_idx]);
    
    // Record arrival order at the stop sign
    pthread_mutex_lock(&arrival_lock);
    c->arrival_order = arrival_counter++;
    pthread_mutex_unlock(&arrival_lock);
    
    // Register that we're waiting at this stop sign
    pthread_mutex_lock(&waiting_lock);
    waiting_order[dir_idx] = c->arrival_order;
    
    // Wait until no car at OTHER stop signs arrived before us
    // (cars at same stop sign are handled by lane_lock)
    while (1) {
        int dominated = 0;
        for (int i = 0; i < 4; i++) {
            if (i != dir_idx && waiting_order[i] != -1 && 
                waiting_order[i] < c->arrival_order) {
                dominated = 1;
                break;
            }
        }
        if (!dominated) break;
        pthread_cond_wait(&priority_changed, &waiting_lock);
    }
    
    pthread_mutex_unlock(&waiting_lock);
}

void CrossIntersection(car* c) {
    int dir_idx = dir_to_index(c->dir.dir_original);
    
    // Figure out which quadrants we need
    int quadrants_needed[4];
    int num_quadrants = get_quadrants_needed(c->dir.dir_original, 
                                              c->dir.dir_target, 
                                              quadrants_needed);
    
    // Sort quadrants for consistent lock ordering
    sort_quadrants(quadrants_needed, num_quadrants);
    
    // Acquire all needed quadrants (readers-writers style)
    for (int i = 0; i < num_quadrants; i++) {
        acquire_quadrant(quadrants_needed[i], dir_idx);
    }
    
    // Clear our waiting status (we're now crossing, not waiting)
    pthread_mutex_lock(&waiting_lock);
    waiting_order[dir_idx] = -1;
    pthread_cond_broadcast(&priority_changed);
    pthread_mutex_unlock(&waiting_lock);
    
    // Release head-of-line lock so next car in our lane can pull up
    pthread_mutex_unlock(&lane_lock[dir_idx]);
    
    // Print crossing message
    printf("Time %.1f: Car %d (%c %c)\t\tcrossing\n", 
           get_time(), c->cid, c->dir.dir_original, c->dir.dir_target);
    
    // Cross the intersection
    int turn_type = get_turn_type(c->dir.dir_original, c->dir.dir_target);
    Spin(get_crossing_time(turn_type));
    
    // Release quadrants
    for (int i = 0; i < num_quadrants; i++) {
        release_quadrant(quadrants_needed[i]);
    }
}

void ExitIntersection(car* c) {
    printf("Time %.1f: Car %d (%c %c)\t\t\t\texiting\n", 
           get_time(), c->cid, c->dir.dir_original, c->dir.dir_target);
}

// =============================================================================
// CAR THREAD FUNCTION
// =============================================================================

void* Car(void* arg) {
    car* c = (car*)arg;
    
    // Wait until our arrival time
    double wait_time = c->arrival_time - get_time();
    if (wait_time > 0) {
        usleep((int)(wait_time * 1000000));
    }
    
    ArriveIntersection(c);
    CrossIntersection(c);
    ExitIntersection(c);
    
    return NULL;
}

// =============================================================================
// INITIALIZATION AND MAIN
// =============================================================================

void init_synchronization() {
    for (int i = 0; i < 4; i++) {
        pthread_mutex_init(&lane_lock[i], NULL);
        pthread_mutex_init(&quadrant_lock[i], NULL);
        pthread_cond_init(&quadrant_free[i], NULL);
        quadrant_owner[i] = -1;
        quadrant_count[i] = 0;
    }
    pthread_mutex_init(&arrival_lock, NULL);
    pthread_mutex_init(&waiting_lock, NULL);
    pthread_cond_init(&priority_changed, NULL);
}

void cleanup_synchronization() {
    for (int i = 0; i < 4; i++) {
        pthread_mutex_destroy(&lane_lock[i]);
        pthread_mutex_destroy(&quadrant_lock[i]);
        pthread_cond_destroy(&quadrant_free[i]);
    }
    pthread_mutex_destroy(&arrival_lock);
    pthread_mutex_destroy(&waiting_lock);
    pthread_cond_destroy(&priority_changed);
}

int main() {
    // Initialize timing
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    start_time = ts.tv_sec + ts.tv_nsec / 1e9;
    
    // Initialize synchronization primitives
    init_synchronization();
    
    // Test case from the assignment
    // dir_original = direction car is traveling (^ = northbound from south)
    // dir_target = direction car ends up going
    car cars[8] = {
        {1, 1.1, {NORTH, NORTH}, 0},  // Car 1: ^ ^  (northbound, straight)
        {2, 2.2, {NORTH, NORTH}, 0},  // Car 2: ^ ^  (northbound, straight)
        {3, 3.3, {NORTH, WEST}, 0},   // Car 3: ^ <  (northbound, left turn)
        {4, 4.4, {SOUTH, SOUTH}, 0},  // Car 4: v v  (southbound, straight)
        {5, 5.5, {SOUTH, EAST}, 0},   // Car 5: v >  (southbound, left turn)
        {6, 6.6, {NORTH, NORTH}, 0},  // Car 6: ^ ^  (northbound, straight)
        {7, 7.7, {EAST, NORTH}, 0},   // Car 7: > ^  (eastbound, left turn)
        {8, 8.8, {WEST, NORTH}, 0},   // Car 8: < ^  (westbound, right turn)
    };
    
    pthread_t threads[8];
    
    // Create threads for each car
    for (int i = 0; i < 8; i++) {
        pthread_create(&threads[i], NULL, Car, &cars[i]);
    }
    
    // Wait for all cars to finish
    for (int i = 0; i < 8; i++) {
        pthread_join(threads[i], NULL);
    }
    
    // Cleanup
    cleanup_synchronization();
    
    printf("\nSimulation complete.\n");
    return 0;
}
