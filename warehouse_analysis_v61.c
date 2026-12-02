#include "raylib.h"
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <time.h>

#define ROWS 12
#define COLS 14
#define CELL 42
#define GX 35
#define GY 155
#define INF 1000000000
#define MAX_CELLS (ROWS * COLS)
#define MAX_DELIVERIES 5
#define MAX_ROUTE (MAX_CELLS * MAX_DELIVERIES)

typedef struct {
    int r, c;
} Point;

/* 0 = normal, 1 = obstacle, 2 = slow floor */

const int originalGrid[ROWS][COLS] = {
    {0,0,2,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,1,1,1,0,0,0,1,1,0,0,0},
    {0,1,2,0,0,1,0,1,0,0,0,0,1,0},
    {0,1,0,1,0,0,0,1,0,1,1,0,1,0},
    {0,0,0,1,2,1,0,0,0,0,0,0,0,0},
    {0,1,0,0,0,1,1,1,0,1,1,1,0,0},
    {0,1,1,1,0,0,0,0,0,0,0,1,0,0},
    {0,0,0,1,0,1,1,1,1,1,0,1,0,0},
    {0,1,0,0,0,2,0,0,0,0,0,0,0,0},
    {0,1,1,1,1,0,1,1,1,0,1,1,1,0},
    {0,0,0,0,0,0,0,0,0,0,2,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0,0,0}
};

int grid[ROWS][COLS];

Point start = {1, 1};
Point deliveries[MAX_DELIVERIES];

int deliveryCount = 0;

bool path[ROWS][COLS] = {{false}};
bool deliveryReached[MAX_DELIVERIES] = {false};

int deliveryRouteIndex[MAX_DELIVERIES];

Point route[MAX_ROUTE];
int routeLength = 0;
int animationIndex = 0;

bool isAnimating = false;
float animationTimer = 0.0f;
float animationSpeed = 0.25f;

/* Current route results */

int totalCost = 0;
int totalMoves = 0;
int totalVisited = 0;

/* Performance measurements */

double bfsTime = -1;
double dijkstraTime = -1;
double manualTime = -1;
double greedyTime = -1;

int bfsVisited = 0;
int dijkstraVisited = 0;
int manualVisited = 0;
int greedyVisited = 0;

int bfsMoves = -1;
int dijkstraCost = -1;

int manualCost = -1;
int greedyCost = -1;

int manualMoves = -1;
int greedyMoves = -1;

char message[220] = "Add delivery locations to begin.";

char scheduleName[60] = "No route calculated";

enum {
    MODE_NONE,
    MODE_OBSTACLE,
    MODE_SLOW,
    MODE_ERASE,
    MODE_DELIVERY
};

int editMode = MODE_NONE;

int dr[4] = {-1, 1, 0, 0};
int dc[4] = {0, 0, -1, 1};

/* BASIC FUNCTIONS */

int indexOf(int r, int c) {
    return r * COLS + c;
}

bool valid(int r, int c) {
    return r >= 0 && r < ROWS &&
           c >= 0 && c < COLS &&
           grid[r][c] != 1;
}

bool samePoint(Point a, Point b) {
    return a.r == b.r && a.c == b.c;
}

void stopAnimation(void) {
    isAnimating = false;
    animationTimer = 0;
}

void clearRoute(void) {
    memset(path, 0, sizeof(path));

    routeLength = 0;
    animationIndex = 0;

    totalCost = 0;
    totalMoves = 0;
    totalVisited = 0;

    memset(deliveryReached, 0, sizeof(deliveryReached));

    for (int i = 0; i < MAX_DELIVERIES; i++)
        deliveryRouteIndex[i] = -1;

    stopAnimation();
}

void clearPerformance(void) {
    bfsTime = -1;
    dijkstraTime = -1;
    manualTime = -1;
    greedyTime = -1;

    bfsVisited = 0;
    dijkstraVisited = 0;
    manualVisited = 0;
    greedyVisited = 0;

    bfsMoves = -1;
    dijkstraCost = -1;

    manualCost = -1;
    greedyCost = -1;

    manualMoves = -1;
    greedyMoves = -1;
}

/* DIJKSTRA BETWEEN TWO POINTS */

bool findDijkstra(
    Point sourcePoint,
    Point destinationPoint,
    Point segment[],
    int *length,
    int *cost,
    int *visitedCount
) {
    int dist[MAX_CELLS];
    int parent[MAX_CELLS];
    bool visited[MAX_CELLS] = {false};

    int source = indexOf(sourcePoint.r, sourcePoint.c);
    int destination = indexOf(destinationPoint.r, destinationPoint.c);

    *length = 0;
    *cost = 0;
    *visitedCount = 0;

    for (int i = 0; i < MAX_CELLS; i++) {
        dist[i] = INF;
        parent[i] = -1;
    }

    dist[source] = 0;

    for (int step = 0; step < MAX_CELLS; step++) {
        int u = -1;
        int minimum = INF;

        for (int i = 0; i < MAX_CELLS; i++) {
            if (!visited[i] && dist[i] < minimum) {
                minimum = dist[i];
                u = i;
            }
        }

        if (u == -1)
            break;

        visited[u] = true;
        (*visitedCount)++;

        if (u == destination)
            break;

        int r = u / COLS;
        int c = u % COLS;

        for (int d = 0; d < 4; d++) {
            int nr = r + dr[d];
            int nc = c + dc[d];

            if (!valid(nr, nc))
                continue;

            int v = indexOf(nr, nc);

            if (visited[v])
                continue;

            int weight = (grid[nr][nc] == 2) ? 5 : 1;

            if (dist[u] + weight < dist[v]) {
                dist[v] = dist[u] + weight;
                parent[v] = u;
            }
        }
    }

    if (dist[destination] == INF)
        return false;

    int reverseRoute[MAX_CELLS];
    int count = 0;
    int current = destination;

    while (current != -1 && count < MAX_CELLS) {
        reverseRoute[count++] = current;

        if (current == source)
            break;

        current = parent[current];
    }

    if (count == 0 || reverseRoute[count - 1] != source)
        return false;

    for (int i = count - 1; i >= 0; i--) {
        int cell = reverseRoute[i];

        segment[*length].r = cell / COLS;
        segment[*length].c = cell % COLS;

        (*length)++;
    }

    *cost = dist[destination];

    return true;
}
/* BREADTH-FIRST SEARCH */

bool findBFS(
    Point sourcePoint,
    Point destinationPoint,
    Point segment[],
    int *length,
    int *cost,
    int *visitedCount
) {
    int parent[MAX_CELLS];
    bool visited[MAX_CELLS] = {false};
    int queue[MAX_CELLS];

    int front = 0;
    int rear = 0;

    int source = indexOf(sourcePoint.r, sourcePoint.c);
    int destination = indexOf(destinationPoint.r, destinationPoint.c);

    *length = 0;
    *cost = 0;
    *visitedCount = 0;

    for (int i = 0; i < MAX_CELLS; i++)
        parent[i] = -1;

    queue[rear++] = source;
    visited[source] = true;

    while (front < rear) {
        int u = queue[front++];

        (*visitedCount)++;

        if (u == destination)
            break;

        int r = u / COLS;
        int c = u % COLS;

        for (int d = 0; d < 4; d++) {
            int nr = r + dr[d];
            int nc = c + dc[d];

            if (!valid(nr, nc))
                continue;

            int v = indexOf(nr, nc);

            if (!visited[v]) {
                visited[v] = true;
                parent[v] = u;
                queue[rear++] = v;
            }
        }
    }

    if (!visited[destination])
        return false;

    int reverseRoute[MAX_CELLS];
    int count = 0;
    int current = destination;

    while (current != -1 && count < MAX_CELLS) {
        reverseRoute[count++] = current;

        if (current == source)
            break;

        current = parent[current];
    }

    if (count == 0 || reverseRoute[count - 1] != source)
        return false;

    for (int i = count - 1; i >= 0; i--) {
        int cell = reverseRoute[i];

        segment[*length].r = cell / COLS;
        segment[*length].c = cell % COLS;

        (*length)++;
    }

    *cost = *length - 1;

    return true;
}
/* APPEND PATH SEGMENT */

bool appendSegment(Point segment[], int length) {
    if (length <= 0)
        return false;

    int first = (routeLength == 0) ? 0 : 1;

    if (routeLength + length - first > MAX_ROUTE)
        return false;

    for (int i = first; i < length; i++) {
        Point p = segment[i];

        route[routeLength++] = p;
        path[p.r][p.c] = true;
    }

    return true;
}

/* BFS PERFORMANCE TEST: FIRST DELIVERY */

void runBFS(void) {
    clearRoute();

    if (deliveryCount == 0) {
        snprintf(message, sizeof(message),
                 "Add a delivery before running BFS.");
        return;
    }

    Point segment[MAX_CELLS];

    int length, cost, visited;

    clock_t begin = clock();

    bool found = findBFS(
        start, deliveries[0],
        segment, &length, &cost, &visited
    );

    clock_t finish = clock();

    bfsTime = 1000.0 * (double)(finish - begin) / CLOCKS_PER_SEC;

    if (!found) {
        snprintf(message, sizeof(message),
                 "BFS could not reach the first delivery.");
        return;
    }

    if (!appendSegment(segment, length)) {
        snprintf(message, sizeof(message),
                 "Could not construct BFS route.");
        clearRoute();
        return;
    }

    totalMoves = cost;
    totalCost = cost;
    totalVisited = visited;

    bfsVisited = visited;
    bfsMoves = cost;

    snprintf(scheduleName, sizeof(scheduleName),
             "BFS - First delivery");

    snprintf(message, sizeof(message),
             "BFS completed. Time: %.4f ms", bfsTime);
}

/* DIJKSTRA PERFORMANCE TEST: FIRST DELIVERY */

void runDijkstraFirst(void) {
    clearRoute();

    if (deliveryCount == 0) {
        snprintf(message, sizeof(message),
                 "Add a delivery before running Dijkstra.");
        return;
    }

    Point segment[MAX_CELLS];

    int length, cost, visited;

    clock_t begin = clock();

    bool found = findDijkstra(
        start, deliveries[0],
        segment, &length, &cost, &visited
    );

    clock_t finish = clock();

    dijkstraTime =
        1000.0 * (double)(finish - begin) / CLOCKS_PER_SEC;

    if (!found) {
        snprintf(message, sizeof(message),
                 "Dijkstra could not reach the first delivery.");
        return;
    }

    if (!appendSegment(segment, length)) {
        snprintf(message, sizeof(message),
                 "Could not construct Dijkstra route.");
        clearRoute();
        return;
    }

    totalCost = cost;
    totalMoves = length - 1;
    totalVisited = visited;

    dijkstraVisited = visited;
    dijkstraCost = cost;

    snprintf(scheduleName, sizeof(scheduleName),
             "Dijkstra - First delivery");

    snprintf(message, sizeof(message),
             "Dijkstra completed. Time: %.4f ms", dijkstraTime);
}

/* MANUAL DIJKSTRA: ALL DELIVERIES */

void runManual(void) {
    clearRoute();

    if (deliveryCount == 0) {
        snprintf(message, sizeof(message),
                 "Add delivery locations first.");
        return;
    }

    Point current = start;
    Point segment[MAX_CELLS];

    int newCost = 0;
    int newMoves = 0;
    int newVisited = 0;

    clock_t begin = clock();

    for (int i = 0; i < deliveryCount; i++) {
        int length, cost, visited;

        if (!findDijkstra(
                current, deliveries[i],
                segment, &length, &cost, &visited)) {

            clock_t finish = clock();

            manualTime =
                1000.0 * (double)(finish - begin) / CLOCKS_PER_SEC;

            snprintf(message, sizeof(message),
                     "No route to delivery D%d.", i + 1);

            clearRoute();
            return;
        }

        if (!appendSegment(segment, length)) {
            snprintf(message, sizeof(message),
                     "Route is too long.");
            clearRoute();
            return;
        }

        newCost += cost;
        newMoves += length - 1;
        newVisited += visited;

        deliveryRouteIndex[i] = routeLength - 1;
        current = deliveries[i];
    }

    clock_t finish = clock();

    manualTime =
        1000.0 * (double)(finish - begin) / CLOCKS_PER_SEC;

    totalCost = newCost;
    totalMoves = newMoves;
    totalVisited = newVisited;

    manualCost = newCost;
    manualMoves = newMoves;
    manualVisited = newVisited;

    snprintf(scheduleName, sizeof(scheduleName),
             "Manual delivery order");

    snprintf(message, sizeof(message),
             "Manual schedule calculated. Time: %.4f ms",
             manualTime);
}

/* GREEDY SCHEDULING */

void runGreedy(void) {
    clearRoute();

    if (deliveryCount == 0) {
        snprintf(message, sizeof(message),
                 "Add delivery locations first.");
        return;
    }

    bool selected[MAX_DELIVERIES] = {false};

    Point current = start;
    Point bestSegment[MAX_CELLS];

    int newCost = 0;
    int newMoves = 0;
    int newVisited = 0;

    clock_t begin = clock();

    for (int step = 0; step < deliveryCount; step++) {
        int bestIndex = -1;
        int bestCost = INF;
        int bestLength = 0;

        for (int i = 0; i < deliveryCount; i++) {
            if (selected[i])
                continue;

            Point candidate[MAX_CELLS];

            int length, cost, visited;

            bool found = findDijkstra(
                current, deliveries[i],
                candidate, &length, &cost, &visited
            );

            newVisited += visited;

            if (found && cost < bestCost) {
                bestCost = cost;
                bestIndex = i;
                bestLength = length;

                memcpy(bestSegment, candidate,
                       length * sizeof(Point));
            }
        }

        if (bestIndex == -1) {
            clock_t finish = clock();

            greedyTime =
                1000.0 * (double)(finish - begin) / CLOCKS_PER_SEC;

            snprintf(message, sizeof(message),
                     "Greedy could not reach a remaining delivery.");

            clearRoute();
            return;
        }

        if (!appendSegment(bestSegment, bestLength)) {
            snprintf(message, sizeof(message),
                     "Greedy route is too long.");
            clearRoute();
            return;
        }

        selected[bestIndex] = true;

        deliveryRouteIndex[bestIndex] = routeLength - 1;

        newCost += bestCost;
        newMoves += bestLength - 1;

        current = deliveries[bestIndex];
    }

    clock_t finish = clock();

    greedyTime =
        1000.0 * (double)(finish - begin) / CLOCKS_PER_SEC;

    totalCost = newCost;
    totalMoves = newMoves;
    totalVisited = newVisited;

    greedyCost = newCost;
    greedyMoves = newMoves;
    greedyVisited = newVisited;

    snprintf(scheduleName, sizeof(scheduleName),
             "Greedy nearest-next schedule");

    snprintf(message, sizeof(message),
             "Greedy schedule calculated. Time: %.4f ms",
             greedyTime);
}
/* DELIVERY MANAGEMENT */

void addDelivery(int r, int c) {
    Point p = {r, c};

    if (!valid(r, c)) {
        snprintf(message, sizeof(message),
                 "Cannot add a delivery on an obstacle.");
        return;
    }

    if (samePoint(p, start)) {
        snprintf(message, sizeof(message),
                 "Start cell is protected.");
        return;
    }

    for (int i = 0; i < deliveryCount; i++) {
        if (samePoint(p, deliveries[i])) {
            snprintf(message, sizeof(message),
                     "Delivery already exists.");
            return;
        }
    }

    if (deliveryCount >= MAX_DELIVERIES) {
        snprintf(message, sizeof(message),
                 "Maximum of five deliveries reached.");
        return;
    }

    clearRoute();
    clearPerformance();

    deliveries[deliveryCount++] = p;

    snprintf(message, sizeof(message),
             "Delivery D%d added.", deliveryCount);
}

void removeLastDelivery(void) {
    if (deliveryCount == 0) {
        snprintf(message, sizeof(message),
                 "No delivery to remove.");
        return;
    }

    deliveryCount--;

    clearRoute();
    clearPerformance();

    snprintf(message, sizeof(message),
             "Last delivery removed.");
}

void clearDeliveries(void) {
    deliveryCount = 0;

    clearRoute();
    clearPerformance();

    snprintf(message, sizeof(message),
             "All deliveries cleared.");
}

/* ROBOT ANIMATION */

void animateRobot(void) {
    if (routeLength == 0) {
        snprintf(message, sizeof(message),
                 "Calculate a route before animation.");
        return;
    }

    animationIndex = 0;
    animationTimer = 0;
    isAnimating = true;

    memset(deliveryReached, 0, sizeof(deliveryReached));

    snprintf(message, sizeof(message),
             "Robot animation started.");
}

void resetRobot(void) {
    stopAnimation();
    animationIndex = 0;

    memset(deliveryReached, 0, sizeof(deliveryReached));

    snprintf(message, sizeof(message),
             "Robot reset.");
}

void updateAnimation(void) {
    if (!isAnimating || routeLength == 0)
        return;

    animationTimer += GetFrameTime();

    while (animationTimer >= animationSpeed) {
        animationTimer -= animationSpeed;

        if (animationIndex < routeLength - 1)
            animationIndex++;

        for (int i = 0; i < deliveryCount; i++) {
            if (deliveryRouteIndex[i] >= 0 &&
                animationIndex >= deliveryRouteIndex[i])
                deliveryReached[i] = true;
        }

        if (animationIndex >= routeLength - 1) {
            stopAnimation();

            snprintf(message, sizeof(message),
                     "All planned deliveries completed!");
            break;
        }
    }
}

/* MAP EDITING */

void resetMap(void) {
    memcpy(grid, originalGrid, sizeof(grid));

    deliveryCount = 0;
    editMode = MODE_NONE;

    clearRoute();
    clearPerformance();

    snprintf(message, sizeof(message),
             "Original warehouse restored.");
}

void selectMode(int mode) {
    editMode = mode;

    clearRoute();
    clearPerformance();

    if (mode == MODE_DELIVERY)
        snprintf(message, sizeof(message),
                 "Click a free cell to add delivery.");
    else if (mode == MODE_OBSTACLE)
        snprintf(message, sizeof(message),
                 "Click a cell to add obstacle.");
    else if (mode == MODE_SLOW)
        snprintf(message, sizeof(message),
                 "Click a cell to add slow floor.");
    else if (mode == MODE_ERASE)
        snprintf(message, sizeof(message),
                 "Click a cell to erase.");
}

void editCell(int r, int c) {
    if (r == start.r && c == start.c) {
        snprintf(message, sizeof(message),
                 "Start cell is protected.");
        return;
    }

    if (editMode == MODE_DELIVERY) {
        addDelivery(r, c);
        return;
    }

    for (int i = 0; i < deliveryCount; i++) {
        if (deliveries[i].r == r && deliveries[i].c == c) {
            snprintf(message, sizeof(message),
                     "Remove D%d before editing this cell.", i + 1);
            return;
        }
    }

    clearRoute();
    clearPerformance();

    if (editMode == MODE_OBSTACLE) {
        grid[r][c] = 1;
        snprintf(message, sizeof(message), "Obstacle added.");
    }
    else if (editMode == MODE_SLOW) {
        grid[r][c] = 2;
        snprintf(message, sizeof(message), "Slow floor added.");
    }
    else if (editMode == MODE_ERASE) {
        grid[r][c] = 0;
        snprintf(message, sizeof(message), "Cell erased.");
    }
}

/* BUTTON */

bool button(Rectangle rec, const char *label, bool selected) {
    Vector2 mouse = GetMousePosition();

    bool hover = CheckCollisionPointRec(mouse, rec);

    Color color = selected ? DARKBLUE :
                  hover ? BLUE : (Color){65, 105, 160, 255};

    DrawRectangleRec(rec, color);
    DrawRectangleLinesEx(rec, 2, SKYBLUE);

    int width = MeasureText(label, 15);

    DrawText(label,
             (int)(rec.x + (rec.width - width) / 2),
             (int)(rec.y + 12),
             15, WHITE);

    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

/* HANDLE MAP CLICK */

void handleGridClick(void) {
    if (!IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
        return;

    if (editMode == MODE_NONE)
        return;

    Vector2 mouse = GetMousePosition();

    if (mouse.x < GX || mouse.y < GY)
        return;

    int c = (int)((mouse.x - GX) / CELL);
    int r = (int)((mouse.y - GY) / CELL);

    if (r < 0 || r >= ROWS || c < 0 || c >= COLS)
        return;

    Rectangle cell = {
        (float)(GX + c * CELL),
        (float)(GY + r * CELL),
        CELL - 2.0f,
        CELL - 2.0f
    };

    if (CheckCollisionPointRec(mouse, cell))
        editCell(r, c);
}

/* DRAW MAP */

void drawWarehouse(void) {
    for (int r = 0; r < ROWS; r++) {
        for (int c = 0; c < COLS; c++) {
            int x = GX + c * CELL;
            int y = GY + r * CELL;

            Color color = RAYWHITE;

            if (grid[r][c] == 1)
                color = DARKGRAY;
            else if (grid[r][c] == 2)
                color = GOLD;

            DrawRectangle(x, y, CELL - 2, CELL - 2, color);

            DrawRectangleLines(
                x, y, CELL - 2, CELL - 2,
                LIGHTGRAY
            );

            if (path[r][c] && grid[r][c] != 1) {
                DrawRectangle(
                    x + 5, y + 5,
                    CELL - 12, CELL - 12,
                    (Color){100, 190, 255, 150}
                );
            }

            if (r == start.r && c == start.c) {
                DrawCircle(
                    x + CELL / 2 - 1,
                    y + CELL / 2 - 1,
                    14, GREEN
                );

                DrawText(
                    "S", x + 14, y + 10,
                    20, WHITE
                );
            }

            for (int i = 0; i < deliveryCount; i++) {
                if (deliveries[i].r == r &&
                    deliveries[i].c == c) {

                    Color deliveryColor =
                        deliveryReached[i] ? DARKGREEN : RED;

                    DrawCircle(
                        x + CELL / 2 - 1,
                        y + CELL / 2 - 1,
                        14, deliveryColor
                    );

                    char label[8];
                    snprintf(label, sizeof(label),
                             "D%d", i + 1);

                    DrawText(
                        label, x + 6, y + 12,
                        15, WHITE
                    );
                }
            }
        }
    }

    /* Draw the robot */

    if (routeLength > 0) {
        Point robot = route[animationIndex];

        DrawCircle(
            GX + robot.c * CELL + CELL / 2 - 1,
            GY + robot.r * CELL + CELL / 2 - 1,
            11, ORANGE
        );

        DrawCircleLines(
            GX + robot.c * CELL + CELL / 2 - 1,
            GY + robot.r * CELL + CELL / 2 - 1,
            12, BLACK
        );
    }
}

/* PERFORMANCE BAR */

void drawBar(
    int x,
    int y,
    int width,
    const char *label,
    double value,
    double maximum,
    Color color
) {
    /* Card background */
    DrawRectangleRounded(
        (Rectangle){(float)x, (float)y, (float)width, 55},
        0.12f, 8,
        RAYWHITE
    );

    /* Algorithm name */
    DrawText(label, x + 10, y + 5, 14, DARKBLUE);

    /* Execution time */
    if (value < 0) {
        DrawText("Not tested", x + 10, y + 24, 12, GRAY);
    } else {
        DrawText(
            TextFormat("Time: %.4f ms", value),
            x + 10, y + 24, 12, DARKGRAY
        );
    }

    /* Performance bar background */
    DrawRectangle(
        x + 10, y + 42,
        width - 20, 7,
        LIGHTGRAY
    );

    /* Performance bar fill */
    if (value >= 0 && maximum > 0) {
        float fillWidth =
            (float)(value / maximum) * (width - 20);

        if (fillWidth > width - 20)
            fillWidth = (float)(width - 20);

        if (fillWidth < 0)
            fillWidth = 0;

        DrawRectangle(
            x + 10, y + 42,
            (int)fillWidth, 7,
            color
        );
    }
}
/* MAIN */

int main(void) {
    memcpy(grid, originalGrid, sizeof(grid));

    for (int i = 0; i < MAX_DELIVERIES; i++)
        deliveryRouteIndex[i] = -1;

    InitWindow(1500, 1000,
               "Warehouse Management System - Version 6.1");
    SetTargetFPS(60);

    /* Algorithm buttons */
    Rectangle bBFS = {710, 185, 680, 42};
    Rectangle bDIJ = {710, 235, 680, 42};
    Rectangle bMANUAL = {710, 285, 680, 42};
    Rectangle bGREEDY = {710, 335, 680, 42};

    /* Robot buttons */
    Rectangle bANIMATE = {710, 415, 330, 42};
    Rectangle bRESETROBOT = {1060, 415, 330, 42};

    /* Delivery buttons */
    Rectangle bADD = {710, 505, 330, 42};
    Rectangle bREMOVE = {1060, 505, 330, 42};
    Rectangle bCLEAR = {710, 555, 680, 42};

    /* Map editing buttons */
    Rectangle bOBSTACLE = {710, 650, 330, 42};
    Rectangle bSLOW = {1060, 650, 330, 42};
    Rectangle bERASE = {710, 700, 330, 42};
    Rectangle bRESETMAP = {1060, 700, 330, 42};

    /* Performance reset button */
    Rectangle bRESETSTATS = {710, 790, 680, 34};

    while (!WindowShouldClose()) {
        updateAnimation();

        BeginDrawing();
        ClearBackground((Color){242, 246, 252, 255});

        /* HEADER */
        DrawRectangle(0, 0, 1500, 115,
                      (Color){222, 233, 248, 255});

        DrawText("WAREHOUSE MANAGEMENT SYSTEM",
                 38, 22, 31, DARKBLUE);

        DrawText("VERSION 6.1  |  PROFESSIONAL CONTROL CENTER",
                 42, 72, 17, DARKGRAY);

        DrawText("DAA PROJECT  |  BFS  |  DIJKSTRA  |  GREEDY SCHEDULING",
                 1040, 78, 13, DARKGRAY);

        /* LEFT COLUMN: MAP */
        DrawText("WAREHOUSE FLOOR PLAN",
                 38, 125, 19, DARKBLUE);

        DrawText("Select an editing mode, then click a cell to modify the map.",
                 38, 145, 13, GRAY);

        drawWarehouse();
        

        /* LEFT COLUMN: LIVE STATUS CARD */
        DrawRectangleRounded(
            (Rectangle){30, 690, 615, 190},
            0.035f, 10,
            (Color){228, 236, 248, 255}
        );

        DrawText("LIVE SYSTEM STATUS",
                 55, 710, 21, DARKBLUE);

        DrawText(message, 55, 750, 15, DARKGRAY);

        DrawLine(55, 780, 615, 780,
                 (Color){190, 202, 220, 255});

        DrawText(TextFormat("TOTAL COST   %d", totalCost),
                 55, 800, 17, DARKBLUE);

        DrawText(TextFormat("MOVES   %d", totalMoves),
                 245, 800, 17, DARKBLUE);

        DrawText(TextFormat("VISITED   %d", totalVisited),
                 405, 800, 17, DARKBLUE);

        DrawText("Normal floor = 1 cost     Slow floor = 5 cost",
                 55, 840, 14, GRAY);

        /* LEGEND */
        DrawRectangle(38, 910, 16, 16, BLUE);
        DrawText("Start", 60, 910, 14, DARKGRAY);

        DrawRectangle(130, 910, 16, 16,
                      (Color){75, 83, 95, 255});
        DrawText("Obstacle", 152, 910, 14, DARKGRAY);

        DrawRectangle(270, 910, 16, 16,
                      (Color){240, 190, 90, 255});
        DrawText("Slow floor", 292, 910, 14, DARKGRAY);

        DrawRectangle(420, 910, 16, 16,
                      (Color){90, 190, 125, 255});
        DrawText("Route", 442, 910, 14, DARKGRAY);

        DrawCircle(535, 918, 8, ORANGE);
        DrawText("Robot", 550, 910, 14, DARKGRAY);

        /* RIGHT COLUMN: CONTROL PANEL */
        DrawRectangleRounded(
            (Rectangle){675, 125, 795, 835},
            0.025f, 10,
            (Color){228, 236, 248, 255}
        );

        DrawText("01  PATHFINDING & SCHEDULING",
                 710, 150, 20, DARKBLUE);

        if (button(bBFS,
                   "BFS  |  SHORTEST FIRST DELIVERY", false))
            runBFS();

        if (button(bDIJ,
                   "DIJKSTRA  |  LOWEST-COST FIRST DELIVERY", false))
            runDijkstraFirst();

        if (button(bMANUAL,
                   "DIJKSTRA  |  ALL DELIVERIES IN ADDED ORDER", false))
            runManual();

        if (button(bGREEDY,
                   "GREEDY  |  NEAREST NEXT DELIVERY", false))
            runGreedy();

        DrawLine(705, 390, 1440, 390,
                 (Color){190, 202, 220, 255});

        DrawText("02  ROBOT MOVEMENT",
                 710, 395, 20, DARKBLUE);

        if (button(bANIMATE, "ANIMATE ROBOT", false))
            animateRobot();

        if (button(bRESETROBOT, "RESET ROBOT", false))
            resetRobot();

        DrawLine(705, 475, 1440, 475,
                 (Color){190, 202, 220, 255});

        DrawText("03  DELIVERY MANAGEMENT",
                 710, 480, 20, DARKBLUE);

        if (button(bADD, "ADD DELIVERY",
                   editMode == MODE_DELIVERY))
            selectMode(MODE_DELIVERY);

        if (button(bREMOVE, "REMOVE LAST", false))
            removeLastDelivery();

        if (button(bCLEAR, "CLEAR ALL DELIVERIES", false))
            clearDeliveries();

        DrawText(TextFormat("DELIVERIES ADDED: %d / %d",
                            deliveryCount, MAX_DELIVERIES),
                 710, 605, 14, DARKGRAY);

        DrawLine(705, 630, 1440, 630,
                 (Color){190, 202, 220, 255});

        DrawText("04  WAREHOUSE EDITING",
                 710, 635, 20, DARKBLUE);

        if (button(bOBSTACLE, "ADD OBSTACLE",
                   editMode == MODE_OBSTACLE))
            selectMode(MODE_OBSTACLE);

        if (button(bSLOW, "SLOW FLOOR",
                   editMode == MODE_SLOW))
            selectMode(MODE_SLOW);

        if (button(bERASE, "ERASE CELL",
                   editMode == MODE_ERASE))
            selectMode(MODE_ERASE);

        if (button(bRESETMAP, "RESET MAP", false))
            resetMap();

        DrawLine(705, 765, 1440, 765,
                 (Color){190, 202, 220, 255});

        DrawText("05  ALGORITHM PERFORMANCE",
                 710, 770, 19, DARKBLUE);

        if (button(bRESETSTATS,
                   "RESET PERFORMANCE RESULTS", false))
            clearPerformance();

        double maxTime = 0.001;

        if (bfsTime > maxTime) maxTime = bfsTime;
        if (dijkstraTime > maxTime) maxTime = dijkstraTime;
        if (manualTime > maxTime) maxTime = manualTime;
        if (greedyTime > maxTime) maxTime = greedyTime;

       drawBar(710, 830, 330, "BFS - First Delivery",
        bfsTime, maxTime, GREEN);

drawBar(1070, 830, 330, "Dijkstra - First Delivery",
        dijkstraTime, maxTime, BLUE);

drawBar(710, 890, 330, "Manual - All Deliveries",
        manualTime, maxTime, ORANGE);

drawBar(1070, 890, 330, "Greedy - All Deliveries",
        greedyTime, maxTime, PURPLE);

        /* DELIVERY COUNT */
        DrawText(TextFormat("DELIVERIES: %d / %d",
                            deliveryCount, MAX_DELIVERIES),
                 38, 950, 15, DARKBLUE);

        /* Handle map editing clicks */
        handleGridClick();

        EndDrawing();
    }

    CloseWindow();
    return 0;
}