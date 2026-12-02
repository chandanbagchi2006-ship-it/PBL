
#include "raylib.h"
#include <stdio.h>
#include <stdbool.h>
#include <string.h>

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

/* 0 = normal floor, 1 = obstacle, 2 = slow floor */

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
int deliveryRouteIndex[MAX_DELIVERIES];
bool deliveryReached[MAX_DELIVERIES] = {false};

Point route[MAX_ROUTE];
int routeLength = 0;
int animationIndex = 0;

bool path[ROWS][COLS] = {{false}};

bool isAnimating = false;
float animationTimer = 0.0f;
float animationSpeed = 0.25f;

int totalCost = 0;
int totalMoves = 0;
int totalVisited = 0;

int manualCost = -1;
int greedyCost = -1;

char message[220] =
    "Add delivery locations to begin.";

char scheduleName[40] = "No schedule calculated";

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

/* BASIC HELPERS */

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
    animationTimer = 0.0f;
}

void clearPlan(void) {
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

/* SHORTEST PATH BETWEEN TWO POINTS USING DIJKSTRA */

bool findDijkstraSegment(
    Point sourcePoint,
    Point destinationPoint,
    Point segment[],
    int *segmentLength,
    int *segmentCost,
    int *visitedCount
) {
    int dist[MAX_CELLS];
    int parent[MAX_CELLS];
    bool visited[MAX_CELLS] = {false};

    int source = indexOf(sourcePoint.r, sourcePoint.c);
    int destination = indexOf(destinationPoint.r, destinationPoint.c);

    *segmentLength = 0;
    *segmentCost = 0;
    *visitedCount = 0;

    for (int i = 0; i < MAX_CELLS; i++) {
        dist[i] = INF;
        parent[i] = -1;
    }

    dist[source] = 0;

    for (int step = 0; step < MAX_CELLS; step++) {
        int u = -1;
        int minimum = INF;

        /* Select unvisited vertex with minimum distance */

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

    /* Reconstruct the shortest path */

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

        segment[*segmentLength].r = cell / COLS;
        segment[*segmentLength].c = cell % COLS;

        (*segmentLength)++;
    }

    *segmentCost = dist[destination];

    return true;
}

/* BFS FOR FIRST DELIVERY */

bool findBFSSegment(
    Point sourcePoint,
    Point destinationPoint,
    Point segment[],
    int *segmentLength,
    int *segmentCost,
    int *visitedCount
) {
    int parent[MAX_CELLS];
    bool visited[MAX_CELLS] = {false};
    int queue[MAX_CELLS];

    int source = indexOf(sourcePoint.r, sourcePoint.c);
    int destination = indexOf(destinationPoint.r, destinationPoint.c);

    *segmentLength = 0;
    *segmentCost = 0;
    *visitedCount = 0;

    for (int i = 0; i < MAX_CELLS; i++)
        parent[i] = -1;

    int front = 0;
    int rear = 0;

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

            if (visited[v])
                continue;

            visited[v] = true;
            parent[v] = u;

            queue[rear++] = v;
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

        segment[*segmentLength].r = cell / COLS;
        segment[*segmentLength].c = cell % COLS;

        (*segmentLength)++;
    }

    *segmentCost = count - 1;

    return true;
}

/* APPEND A SEGMENT TO THE COMPLETE ROUTE */

bool appendSegment(Point segment[], int segmentLength) {
    if (segmentLength <= 0)
        return false;

    int first = (routeLength == 0) ? 0 : 1;

    if (routeLength + segmentLength - first > MAX_ROUTE)
        return false;

    for (int i = first; i < segmentLength; i++) {
        Point p = segment[i];

        route[routeLength++] = p;
        path[p.r][p.c] = true;
    }

    return true;
}

/* BFS: FIRST DELIVERY */

void runBFS(void) {
    clearPlan();

    if (deliveryCount == 0) {
        snprintf(message, sizeof(message),
                 "Add a delivery destination first.");
        return;
    }

    Point segment[MAX_CELLS];

    int length, cost, visited;

    if (!findBFSSegment(start, deliveries[0],
                        segment, &length, &cost, &visited)) {
        snprintf(message, sizeof(message),
                 "BFS: No route to first delivery.");
        return;
    }

    if (!appendSegment(segment, length)) {
        snprintf(message, sizeof(message),
                 "Could not construct route.");
        clearPlan();
        return;
    }

    totalMoves = length - 1;
    totalCost = cost;
    totalVisited = visited;

    deliveryRouteIndex[0] = routeLength - 1;

    snprintf(scheduleName, sizeof(scheduleName),
             "BFS - First delivery");

    snprintf(message, sizeof(message),
             "BFS | First delivery | Moves: %d | Visited: %d",
             totalMoves, totalVisited);
}

/* MANUAL DIJKSTRA: DELIVERIES IN ADDED ORDER */

void runManualDijkstra(void) {
    clearPlan();

    if (deliveryCount == 0) {
        snprintf(message, sizeof(message),
                 "Add delivery destinations first.");
        return;
    }

    Point current = start;
    Point segment[MAX_CELLS];

    for (int i = 0; i < deliveryCount; i++) {
        int length, cost, visited;

        if (!findDijkstraSegment(
                current, deliveries[i],
                segment, &length, &cost, &visited)) {

            snprintf(message, sizeof(message),
                     "No route to delivery D%d.", i + 1);

            clearPlan();
            return;
        }

        if (!appendSegment(segment, length)) {
            snprintf(message, sizeof(message),
                     "Route is too long.");
            clearPlan();
            return;
        }

        totalCost += cost;
        totalMoves += length - 1;
        totalVisited += visited;

        deliveryRouteIndex[i] = routeLength - 1;
        current = deliveries[i];
    }

    manualCost = totalCost;

    snprintf(scheduleName, sizeof(scheduleName),
             "Manual delivery order");

    snprintf(message, sizeof(message),
             "Manual Dijkstra | Cost: %d | Moves: %d",
             totalCost, totalMoves);
}

/* VERSION 5: GREEDY DELIVERY SCHEDULING */

/*
   Greedy strategy:
   1. Start at the robot's current location.
   2. Find the Dijkstra cost to every unvisited delivery.
   3. Choose the cheapest reachable delivery.
   4. Travel there and mark it completed in the schedule.
   5. Repeat until all deliveries are scheduled.

   This is a nearest-next greedy heuristic.
*/

void runGreedy(void) {
    clearPlan();

    if (deliveryCount == 0) {
        snprintf(message, sizeof(message),
                 "Add delivery destinations first.");
        return;
    }

    bool selected[MAX_DELIVERIES] = {false};

    Point current = start;
    Point bestSegment[MAX_CELLS];

    for (int step = 0; step < deliveryCount; step++) {
        int bestIndex = -1;
        int bestCost = INF;
        int bestLength = 0;
        int bestVisited = 0;

        /* Examine all remaining destinations */

        for (int i = 0; i < deliveryCount; i++) {
            if (selected[i])
                continue;

            Point candidateSegment[MAX_CELLS];

            int length, cost, visited;

            bool found = findDijkstraSegment(
                current,
                deliveries[i],
                candidateSegment,
                &length,
                &cost,
                &visited
            );

            if (found && cost < bestCost) {
                bestCost = cost;
                bestIndex = i;
                bestLength = length;
                bestVisited = visited;

                memcpy(bestSegment, candidateSegment,
                       length * sizeof(Point));
            }
        }

        /* No remaining reachable delivery */

        if (bestIndex == -1) {
            snprintf(message, sizeof(message),
                     "Greedy: A delivery is unreachable.");
            clearPlan();
            return;
        }

        /* Travel to the selected destination */

        if (!appendSegment(bestSegment, bestLength)) {
            snprintf(message, sizeof(message),
                     "Greedy route is too long.");
            clearPlan();
            return;
        }

        selected[bestIndex] = true;

        deliveryRouteIndex[bestIndex] = routeLength - 1;

        totalCost += bestCost;
        totalMoves += bestLength - 1;

        /*
           This count includes the Dijkstra searches used
           to evaluate the remaining destinations.
        */

        totalVisited += bestVisited;

        current = deliveries[bestIndex];
    }

    greedyCost = totalCost;

    snprintf(scheduleName, sizeof(scheduleName),
             "Greedy nearest-next order");

    snprintf(message, sizeof(message),
             "Greedy scheduling complete | Cost: %d | Moves: %d",
             totalCost, totalMoves);
}

/* DELIVERY MANAGEMENT */

void addDelivery(int r, int c) {
    Point p = {r, c};

    if (!valid(r, c)) {
        snprintf(message, sizeof(message),
                 "Cannot add delivery on an obstacle.");
        return;
    }

    if (samePoint(p, start)) {
        snprintf(message, sizeof(message),
                 "Start cell cannot be a delivery.");
        return;
    }

    for (int i = 0; i < deliveryCount; i++) {
        if (samePoint(p, deliveries[i])) {
            snprintf(message, sizeof(message),
                     "Delivery location already exists.");
            return;
        }
    }

    if (deliveryCount >= MAX_DELIVERIES) {
        snprintf(message, sizeof(message),
                 "Maximum of %d deliveries reached.",
                 MAX_DELIVERIES);
        return;
    }

    clearPlan();

    manualCost = -1;
    greedyCost = -1;

    deliveries[deliveryCount++] = p;

    snprintf(message, sizeof(message),
             "Delivery D%d added successfully.",
             deliveryCount);
}

void removeLastDelivery(void) {
    if (deliveryCount == 0) {
        snprintf(message, sizeof(message),
                 "No deliveries to remove.");
        return;
    }

    int removed = deliveryCount--;

    clearPlan();

    manualCost = -1;
    greedyCost = -1;

    snprintf(message, sizeof(message),
             "Delivery D%d removed.", removed);
}

void clearDeliveries(void) {
    deliveryCount = 0;

    clearPlan();

    manualCost = -1;
    greedyCost = -1;

    snprintf(message, sizeof(message),
             "All delivery locations cleared.");
}

/* ROBOT ANIMATION */

void animateRobot(void) {
    if (routeLength == 0) {
        snprintf(message, sizeof(message),
                 "Calculate a route before animation.");
        return;
    }

    animationIndex = 0;
    animationTimer = 0.0f;
    isAnimating = true;

    memset(deliveryReached, 0, sizeof(deliveryReached));

    snprintf(message, sizeof(message),
             "Robot started its delivery journey.");
}

void resetRobot(void) {
    stopAnimation();
    animationIndex = 0;

    memset(deliveryReached, 0, sizeof(deliveryReached));

    snprintf(message, sizeof(message),
             "Robot reset to starting position.");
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

/* WAREHOUSE EDITING */

void resetMap(void) {
    memcpy(grid, originalGrid, sizeof(grid));

    deliveryCount = 0;
    editMode = MODE_NONE;

    clearPlan();

    manualCost = -1;
    greedyCost = -1;

    snprintf(message, sizeof(message),
             "Original warehouse restored.");
}

void selectMode(int mode) {
    editMode = mode;

    clearPlan();

    manualCost = -1;
    greedyCost = -1;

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

    if (editMode == MODE_OBSTACLE || editMode == MODE_SLOW) {
        for (int i = 0; i < deliveryCount; i++) {
            if (deliveries[i].r == r && deliveries[i].c == c) {
                snprintf(message, sizeof(message),
                         "Remove delivery D%d before editing its cell.",
                         i + 1);
                return;
            }
        }
    }

    clearPlan();

    manualCost = -1;
    greedyCost = -1;

    if (editMode == MODE_OBSTACLE) {
        grid[r][c] = 1;

        snprintf(message, sizeof(message),
                 "Obstacle added at row %d, column %d.",
                 r + 1, c + 1);
    }
    else if (editMode == MODE_SLOW) {
        grid[r][c] = 2;

        snprintf(message, sizeof(message),
                 "Slow floor added at row %d, column %d.",
                 r + 1, c + 1);
    }
    else if (editMode == MODE_ERASE) {
        grid[r][c] = 0;

        snprintf(message, sizeof(message),
                 "Cell erased successfully.");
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

    int textWidth = MeasureText(label, 15);

    DrawText(label,
             (int)(rec.x + (rec.width - textWidth) / 2),
             (int)(rec.y + 12),
             15, WHITE);

    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

/* MAP CLICK */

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

    int x = GX + c * CELL;
    int y = GY + r * CELL;

    Rectangle cell = {
        (float)x, (float)y, CELL - 2.0f, CELL - 2.0f
    };

    if (CheckCollisionPointRec(mouse, cell))
        editCell(r, c);
}

/* DRAW WAREHOUSE */

void drawWarehouse(void) {
    for (int r = 0; r < ROWS; r++) {
        for (int c = 0; c < COLS; c++) {
            int x = GX + c * CELL;
            int y = GY + r * CELL;

            Rectangle cell = {
                (float)x, (float)y, CELL - 2.0f, CELL - 2.0f
            };

            Color col = RAYWHITE;

            if (grid[r][c] == 1)
                col = (Color){75, 83, 95, 255};
            else if (grid[r][c] == 2)
                col = (Color){240, 190, 90, 255};

            if (path[r][c])
                col = (Color){90, 190, 125, 255};

            if (r == start.r && c == start.c)
                col = BLUE;

            DrawRectangleRec(cell, col);
            DrawRectangleLinesEx(cell, 1, LIGHTGRAY);

            if (r == start.r && c == start.c)
                DrawText("S", x + 12, y + 9, 20, WHITE);
        }
    }

    /* Draw delivery destinations */

    for (int i = 0; i < deliveryCount; i++) {
        int x = GX + deliveries[i].c * CELL;
        int y = GY + deliveries[i].r * CELL;

        Color col = deliveryReached[i] ? DARKGREEN : PURPLE;

        DrawRectangle(x + 2, y + 2, CELL - 6, CELL - 6, col);

        DrawText(TextFormat("D%d", i + 1),
                 x + 5, y + 11, 17, WHITE);

        if (deliveryReached[i])
            DrawCircle(x + CELL - 9, y + 8, 5, LIME);
    }
}

/* DRAW ROBOT */

void drawRobot(void) {
    if (routeLength == 0)
        return;

    Point p = route[animationIndex];

    int x = GX + p.c * CELL + CELL / 2 - 1;
    int y = GY + p.r * CELL + CELL / 2 - 1;

    DrawCircle(x, y, 13, ORANGE);
    DrawCircleLines(x, y, 13, BLACK);
    DrawText("R", x - 6, y - 8, 16, WHITE);
}

/* DELIVERY PROGRESS */

void drawDeliveryProgress(void) {
    DrawText("DELIVERY PROGRESS",
             695, 790, 19, DARKBLUE);

    if (deliveryCount == 0) {
        DrawText("No delivery locations added.",
                 695, 825, 15, GRAY);
        return;
    }

    for (int i = 0; i < deliveryCount; i++) {
        int y = 825 + i * 23;

        Color statusColor =
            deliveryReached[i] ? GREEN : ORANGE;

        const char *status =
            deliveryReached[i] ? "COMPLETED" : "PENDING";

        DrawCircle(704, y + 7, 6, statusColor);

        DrawText(TextFormat("D%d", i + 1),
                 720, y, 15, DARKBLUE);

        DrawText(status, 770, y, 15,
                 deliveryReached[i] ? DARKGREEN : DARKGRAY);
    }
}

/* MAIN PROGRAM */

int main(void) {
    memcpy(grid, originalGrid, sizeof(grid));

    for (int i = 0; i < MAX_DELIVERIES; i++)
        deliveryRouteIndex[i] = -1;

    InitWindow(1280, 960,
               "Warehouse Management System - Version 5");

    SetTargetFPS(60);

    Rectangle bBFS = {695, 180, 500, 42};
    Rectangle bMANUAL = {695, 230, 500, 42};
    Rectangle bGREEDY = {695, 280, 500, 42};

    Rectangle bANIMATE = {695, 365, 240, 42};
    Rectangle bRESETROBOT = {955, 365, 240, 42};

    Rectangle bADDDELIVERY = {695, 465, 240, 42};
    Rectangle bREMOVEDELIVERY = {955, 465, 240, 42};
    Rectangle bCLEARDELIVERIES = {695, 515, 500, 42};

    Rectangle bOBSTACLE = {695, 625, 240, 42};
    Rectangle bSLOW = {955, 625, 240, 42};
    Rectangle bERASE = {695, 675, 240, 42};
    Rectangle bRESETMAP = {955, 675, 240, 42};

    while (!WindowShouldClose()) {
        updateAnimation();

        BeginDrawing();
        ClearBackground((Color){242, 245, 250, 255});

        /* HEADER */

        DrawRectangle(0, 0, 1280, 115,
                      (Color){225, 234, 246, 255});

        DrawText("WAREHOUSE MANAGEMENT SYSTEM",
                 35, 22, 31, DARKBLUE);

        DrawText("VERSION 5 | GREEDY DELIVERY SCHEDULING",
                 38, 72, 17, DARKGRAY);

        /* LEFT SIDE */

        DrawText("WAREHOUSE FLOOR PLAN",
                 35, 120, 19, DARKBLUE);

        drawWarehouse();
        drawRobot();

        /* SYSTEM PERFORMANCE */

        DrawRectangleRounded(
            (Rectangle){30, 680, 600, 190},
            0.025f, 8,
            (Color){229, 235, 245, 255}
        );

        DrawText("SYSTEM PERFORMANCE",
                 55, 700, 20, DARKBLUE);

        DrawText(message,
                 55, 740, 16, DARKGRAY);

        DrawText(TextFormat("TOTAL COST: %d", totalCost),
                 55, 790, 17, DARKBLUE);

        DrawText(TextFormat("MOVES: %d", totalMoves),
                 250, 790, 17, DARKBLUE);

        DrawText(TextFormat("VISITED: %d", totalVisited),
                 400, 790, 17, DARKBLUE);

        DrawText("Normal floor = 1 cost | Slow floor = 5 cost",
                 55, 830, 15, GRAY);

        /* MAP LEGEND */

        DrawRectangle(35, 900, 16, 16, BLUE);
        DrawText("Start", 57, 900, 14, DARKGRAY);

        DrawRectangle(125, 900, 16, 16,
                      (Color){75, 83, 95, 255});
        DrawText("Obstacle", 147, 900, 14, DARKGRAY);

        DrawRectangle(255, 900, 16, 16,
                      (Color){240, 190, 90, 255});
        DrawText("Slow floor", 277, 900, 14, DARKGRAY);

        DrawRectangle(395, 900, 16, 16,
                      (Color){90, 190, 125, 255});
        DrawText("Route", 417, 900, 14, DARKGRAY);

        DrawCircle(510, 908, 8, ORANGE);
        DrawText("Robot", 527, 900, 14, DARKGRAY);

        /* RIGHT PANEL */

        DrawRectangleRounded(
            (Rectangle){665, 120, 575, 795},
            0.025f, 8,
            (Color){229, 235, 245, 255}
        );

        /* PATHFINDING */

        DrawText("01  PATHFINDING & SCHEDULING",
                 695, 145, 20, DARKBLUE);

        if (button(bBFS, "BFS - FIRST DELIVERY", false))
            runBFS();

        if (button(bMANUAL, "DIJKSTRA - MANUAL ORDER", false))
            runManualDijkstra();

        if (button(bGREEDY, "GREEDY - OPTIMISED NEXT DELIVERY", false))
            runGreedy();

        /* ROBOT MOVEMENT */

        DrawLine(690, 340, 1215, 340, LIGHTGRAY);

        DrawText("02  ROBOT MOVEMENT",
                 695, 345, 20, DARKBLUE);

        if (button(bANIMATE, "ANIMATE ROBOT", false))
            animateRobot();

        if (button(bRESETROBOT, "RESET ROBOT", false))
            resetRobot();

        /* DELIVERY MANAGEMENT */

        DrawLine(690, 440, 1215, 440, LIGHTGRAY);

        DrawText("03  DELIVERY MANAGEMENT",
                 695, 445, 20, DARKBLUE);

        if (button(bADDDELIVERY, "ADD DELIVERY",
                   editMode == MODE_DELIVERY))
            selectMode(MODE_DELIVERY);

        if (button(bREMOVEDELIVERY, "REMOVE LAST", false))
            removeLastDelivery();

        if (button(bCLEARDELIVERIES, "CLEAR ALL DELIVERIES", false))
            clearDeliveries();

        /* WAREHOUSE EDITING */

        DrawLine(690, 600, 1215, 600, LIGHTGRAY);

        DrawText("04  WAREHOUSE EDITING",
                 695, 605, 20, DARKBLUE);

        if (button(bOBSTACLE, "ADD OBSTACLE",
                   editMode == MODE_OBSTACLE))
            selectMode(MODE_OBSTACLE);

        if (button(bSLOW, "SLOW FLOOR",
                   editMode == MODE_SLOW))
            selectMode(MODE_SLOW);

        if (button(bERASE, "ERASE",
                   editMode == MODE_ERASE))
            selectMode(MODE_ERASE);

        if (button(bRESETMAP, "RESET MAP", false))
            resetMap();

        /* COMPARISON PANEL */

        DrawLine(690, 735, 1215, 735, LIGHTGRAY);

        DrawText("05  SCHEDULING COMPARISON",
                 695, 745, 19, DARKBLUE);

        DrawText(
            manualCost >= 0
                ? TextFormat("Manual order cost: %d", manualCost)
                : "Manual order cost: Not calculated",
            695, 775, 14, DARKGRAY
        );

        DrawText(
            greedyCost >= 0
                ? TextFormat("Greedy order cost: %d", greedyCost)
                : "Greedy order cost: Not calculated",
            695, 798, 14, DARKGRAY
        );

        DrawText(TextFormat("DELIVERIES: %d / %d",
                            deliveryCount, MAX_DELIVERIES),
                 695, 825, 14, DARKBLUE);

        DrawText(scheduleName,
                 695, 850, 14, DARKGRAY);

        /* MAP EDITING */

        handleGridClick();

        EndDrawing();
    }

    CloseWindow();
    return 0;
}
