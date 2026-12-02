#include "raylib.h"
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <time.h>

#define ROWS 12
#define COLS 14
#define CELL 42
#define MAP_X 35
#define MAP_Y 165
#define MAX_CELLS (ROWS * COLS)
#define MAX_DELIVERIES 5
#define MAX_ROUTE (MAX_CELLS * MAX_DELIVERIES)
#define INF 1000000000

typedef struct {
    int r, c;
} Point;

/* Cell types: 0 = normal, 1 = obstacle, 2 = slow floor */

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

Point route[MAX_ROUTE];
int routeLength = 0;
int robotIndex = 0;

bool path[ROWS][COLS] = {{false}};
bool reached[MAX_DELIVERIES] = {false};
int deliveryIndex[MAX_DELIVERIES];

bool animating = false;
float animTimer = 0.0f;
float animSpeed = 0.18f;

int totalCost = 0;
int totalMoves = 0;
int totalVisited = 0;

double bfsTime = -1;
double dijkstraTime = -1;
double manualTime = -1;
double greedyTime = -1;

int bfsVisited = 0;
int dijkstraVisited = 0;
int manualVisited = 0;
int greedyVisited = 0;

int bfsCost = -1;
int dijkstraCost = -1;
int manualCost = -1;
int greedyCost = -1;

char statusMessage[180] = "Add delivery points to begin.";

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

/* --------------------------------------------------
   BASIC HELPERS
   -------------------------------------------------- */

int cellIndex(int r, int c) {
    return r * COLS + c;
}

bool validCell(int r, int c) {
    return r >= 0 && r < ROWS &&
           c >= 0 && c < COLS &&
           grid[r][c] != 1;
}

bool samePoint(Point a, Point b) {
    return a.r == b.r && a.c == b.c;
}

void stopAnimation(void) {
    animating = false;
    animTimer = 0.0f;
}

void clearRoute(void) {
    memset(path, 0, sizeof(path));
    memset(reached, 0, sizeof(reached));

    routeLength = 0;
    robotIndex = 0;
    totalCost = 0;
    totalMoves = 0;
    totalVisited = 0;

    for (int i = 0; i < MAX_DELIVERIES; i++)
        deliveryIndex[i] = -1;

    stopAnimation();
}

void clearResults(void) {
    bfsTime = -1;
    dijkstraTime = -1;
    manualTime = -1;
    greedyTime = -1;

    bfsVisited = 0;
    dijkstraVisited = 0;
    manualVisited = 0;
    greedyVisited = 0;

    bfsCost = -1;
    dijkstraCost = -1;
    manualCost = -1;
    greedyCost = -1;
}

void resetPlanning(void) {
    clearRoute();
    clearResults();
}

/* --------------------------------------------------
   DIJKSTRA ALGORITHM
   Normal cell cost = 1
   Slow floor cost = 5

   This implementation uses a linear search for
   the unvisited vertex with the smallest distance.
   -------------------------------------------------- */

bool dijkstra(
    Point source,
    Point destination,
    Point segment[],
    int *length,
    int *cost,
    int *visitedCount
) {
    int distance[MAX_CELLS];
    int parent[MAX_CELLS];
    bool visited[MAX_CELLS] = {false};

    int src = cellIndex(source.r, source.c);
    int dest = cellIndex(destination.r, destination.c);

    *length = 0;
    *cost = 0;
    *visitedCount = 0;

    for (int i = 0; i < MAX_CELLS; i++) {
        distance[i] = INF;
        parent[i] = -1;
    }

    distance[src] = 0;

    for (int step = 0; step < MAX_CELLS; step++) {
        int u = -1;
        int minimum = INF;

        for (int i = 0; i < MAX_CELLS; i++) {
            if (!visited[i] && distance[i] < minimum) {
                minimum = distance[i];
                u = i;
            }
        }

        if (u == -1)
            break;

        visited[u] = true;
        (*visitedCount)++;

        if (u == dest)
            break;

        int r = u / COLS;
        int c = u % COLS;

        for (int d = 0; d < 4; d++) {
            int nr = r + dr[d];
            int nc = c + dc[d];

            if (!validCell(nr, nc))
                continue;

            int v = cellIndex(nr, nc);

            if (visited[v])
                continue;

            int weight = (grid[nr][nc] == 2) ? 5 : 1;

            if (distance[u] + weight < distance[v]) {
                distance[v] = distance[u] + weight;
                parent[v] = u;
            }
        }
    }

    if (distance[dest] == INF)
        return false;

    int reversePath[MAX_CELLS];
    int count = 0;
    int current = dest;

    while (current != -1 && count < MAX_CELLS) {
        reversePath[count++] = current;

        if (current == src)
            break;

        current = parent[current];
    }

    if (count == 0 || reversePath[count - 1] != src)
        return false;

    for (int i = count - 1; i >= 0; i--) {
        int cell = reversePath[i];

        segment[*length].r = cell / COLS;
        segment[*length].c = cell % COLS;
        (*length)++;
    }

    *cost = distance[dest];
    return true;
}

/* --------------------------------------------------
   BREADTH-FIRST SEARCH
   BFS finds a path with the minimum number of moves.
   Treats every walkable cell as 1 hop in the queue,
   then tallies actual terrain cost across the path.
   -------------------------------------------------- */

bool bfs(
    Point source,
    Point destination,
    Point segment[],
    int *length,
    int *cost,
    int *visitedCount
) {
    int parent[MAX_CELLS];
    bool visited[MAX_CELLS] = {false};
    int queue[MAX_CELLS];

    int src = cellIndex(source.r, source.c);
    int dest = cellIndex(destination.r, destination.c);

    int front = 0;
    int rear = 0;

    *length = 0;
    *cost = 0;
    *visitedCount = 0;

    for (int i = 0; i < MAX_CELLS; i++)
        parent[i] = -1;

    queue[rear++] = src;
    visited[src] = true;

    while (front < rear) {
        int u = queue[front++];
        (*visitedCount)++;

        if (u == dest)
            break;

        int r = u / COLS;
        int c = u % COLS;

        for (int d = 0; d < 4; d++) {
            int nr = r + dr[d];
            int nc = c + dc[d];

            if (!validCell(nr, nc))
                continue;

            int v = cellIndex(nr, nc);

            if (!visited[v]) {
                visited[v] = true;
                parent[v] = u;
                queue[rear++] = v;
            }
        }
    }

    if (!visited[dest])
        return false;

    int reversePath[MAX_CELLS];
    int count = 0;
    int current = dest;

    while (current != -1 && count < MAX_CELLS) {
        reversePath[count++] = current;

        if (current == src)
            break;

        current = parent[current];
    }

    if (count == 0 || reversePath[count - 1] != src)
        return false;

    for (int i = count - 1; i >= 0; i--) {
        int cell = reversePath[i];

        segment[*length].r = cell / COLS;
        segment[*length].c = cell % COLS;
        (*length)++;
    }

    int realCost = 0;
    for (int i = 1; i < *length; i++) {
        realCost += (grid[segment[i].r][segment[i].c] == 2) ? 5 : 1;
    }
    *cost = realCost;
    return true;
}

/* Add a path segment to the complete robot route. */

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

/* --------------------------------------------------
   PERFORMANCE TIMER
   -------------------------------------------------- */

double elapsedMilliseconds(clock_t begin, clock_t finish) {
    return 1000.0 * (double)(finish - begin) / CLOCKS_PER_SEC;
}

/* --------------------------------------------------
   BFS: FIRST DELIVERY
   -------------------------------------------------- */

void runBFS(void) {
    resetPlanning();

    if (deliveryCount == 0) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "Please add a delivery point first.");
        return;
    }

    Point segment[MAX_CELLS];
    int length, cost, visited;

    clock_t begin = clock();

    bool found = bfs(start, deliveries[0],
                     segment, &length, &cost, &visited);

    clock_t finish = clock();

    bfsTime = elapsedMilliseconds(begin, finish);

    if (!found) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "No path to the first delivery.");
        return;
    }

    appendSegment(segment, length);
    deliveryIndex[0] = routeLength - 1;

    totalCost = cost;
    totalMoves = length - 1;
    totalVisited = visited;

    bfsVisited = visited;
    bfsCost = cost;

    snprintf(statusMessage, sizeof(statusMessage),
             "BFS route calculated for the first delivery.");
}

/* --------------------------------------------------
   DIJKSTRA: FIRST DELIVERY
   -------------------------------------------------- */

void runDijkstra(void) {
    resetPlanning();

    if (deliveryCount == 0) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "Please add a delivery point first.");
        return;
    }

    Point segment[MAX_CELLS];
    int length, cost, visited;

    clock_t begin = clock();

    bool found = dijkstra(start, deliveries[0],
                          segment, &length, &cost, &visited);

    clock_t finish = clock();

    dijkstraTime = elapsedMilliseconds(begin, finish);

    if (!found) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "No path to the first delivery.");
        return;
    }

    appendSegment(segment, length);
    deliveryIndex[0] = routeLength - 1;

    totalCost = cost;
    totalMoves = length - 1;
    totalVisited = visited;

    dijkstraVisited = visited;
    dijkstraCost = cost;

    snprintf(statusMessage, sizeof(statusMessage),
             "Dijkstra minimum-cost route calculated.");
}

/* --------------------------------------------------
   MANUAL DELIVERY ORDER
   Visits deliveries in the order they were added.
   -------------------------------------------------- */

void runManual(void) {
    resetPlanning();

    if (deliveryCount == 0) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "Please add delivery points first.");
        return;
    }

    Point current = start;
    Point segment[MAX_CELLS];

    int sumCost = 0;
    int sumMoves = 0;
    int sumVisited = 0;

    clock_t begin = clock();

    for (int i = 0; i < deliveryCount; i++) {
        int length, cost, visited;

        if (!dijkstra(current, deliveries[i],
                      segment, &length, &cost, &visited)) {
            clearRoute();
            snprintf(statusMessage, sizeof(statusMessage),
                     "A delivery cannot be reached.");
            return;
        }

        if (!appendSegment(segment, length)) {
            clearRoute();
            snprintf(statusMessage, sizeof(statusMessage),
                     "The route is too long.");
            return;
        }

        sumCost += cost;
        sumMoves += length - 1;
        sumVisited += visited;

        deliveryIndex[i] = routeLength - 1;
        current = deliveries[i];
    }

    clock_t finish = clock();

    manualTime = elapsedMilliseconds(begin, finish);

    totalCost = sumCost;
    totalMoves = sumMoves;
    totalVisited = sumVisited;

    manualCost = sumCost;
    manualVisited = sumVisited;

    snprintf(statusMessage, sizeof(statusMessage),
             "Manual delivery route calculated.");
}

/* --------------------------------------------------
   GREEDY NEAREST-NEXT SCHEDULING
   Chooses the closest remaining delivery each time.
   This is a heuristic, not a guaranteed global optimum.
   -------------------------------------------------- */

void runGreedy(void) {
    resetPlanning();

    if (deliveryCount == 0) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "Please add delivery points first.");
        return;
    }

    bool selected[MAX_DELIVERIES] = {false};

    Point current = start;
    Point bestSegment[MAX_CELLS];

    int sumCost = 0;
    int sumMoves = 0;
    int sumVisited = 0;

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

            bool found = dijkstra(
                current, deliveries[i],
                candidate, &length, &cost, &visited
            );

            sumVisited += visited;

            if (found && cost < bestCost) {
                bestCost = cost;
                bestIndex = i;
                bestLength = length;

                memcpy(bestSegment, candidate,
                       length * sizeof(Point));
            }
        }

        if (bestIndex == -1) {
            clearRoute();
            snprintf(statusMessage, sizeof(statusMessage),
                     "A remaining delivery cannot be reached.");
            return;
        }

        if (!appendSegment(bestSegment, bestLength)) {
            clearRoute();
            snprintf(statusMessage, sizeof(statusMessage),
                     "The route is too long.");
            return;
        }

        selected[bestIndex] = true;
        deliveryIndex[bestIndex] = routeLength - 1;

        sumCost += bestCost;
        sumMoves += bestLength - 1;

        current = deliveries[bestIndex];
    }

    clock_t finish = clock();

    greedyTime = elapsedMilliseconds(begin, finish);

    totalCost = sumCost;
    totalMoves = sumMoves;
    totalVisited = sumVisited;

    greedyCost = sumCost;
    greedyVisited = sumVisited;

    snprintf(statusMessage, sizeof(statusMessage),
             "Greedy nearest-next schedule calculated.");
}

/* --------------------------------------------------
   DELIVERY MANAGEMENT
   -------------------------------------------------- */

void addDelivery(int r, int c) {
    Point p = {r, c};

    if (!validCell(r, c)) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "Choose a free cell for delivery.");
        return;
    }

    if (samePoint(p, start)) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "The start cell is protected.");
        return;
    }

    for (int i = 0; i < deliveryCount; i++) {
        if (samePoint(p, deliveries[i])) {
            snprintf(statusMessage, sizeof(statusMessage),
                     "This delivery already exists.");
            return;
        }
    }

    if (deliveryCount >= MAX_DELIVERIES) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "Maximum of five deliveries reached.");
        return;
    }

    resetPlanning();
    deliveries[deliveryCount++] = p;

    snprintf(statusMessage, sizeof(statusMessage),
             "Delivery D%d added.", deliveryCount);
}

void removeLastDelivery(void) {
    if (deliveryCount == 0) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "There are no deliveries to remove.");
        return;
    }

    deliveryCount--;
    resetPlanning();

    snprintf(statusMessage, sizeof(statusMessage),
             "Last delivery removed.");
}

void clearDeliveries(void) {
    deliveryCount = 0;
    resetPlanning();

    snprintf(statusMessage, sizeof(statusMessage),
             "All delivery points cleared.");
}

/* --------------------------------------------------
   MAP EDITING
   -------------------------------------------------- */

void resetMap(void) {
    memcpy(grid, originalGrid, sizeof(grid));

    deliveryCount = 0;
    editMode = MODE_NONE;

    resetPlanning();

    snprintf(statusMessage, sizeof(statusMessage),
             "Original warehouse map restored.");
}

void editCell(int r, int c) {
    if (r == start.r && c == start.c) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "The start cell cannot be edited.");
        return;
    }

    if (editMode == MODE_DELIVERY) {
        addDelivery(r, c);
        return;
    }

    for (int i = 0; i < deliveryCount; i++) {
        if (samePoint(deliveries[i], (Point){r, c})) {
            snprintf(statusMessage, sizeof(statusMessage),
                     "Remove the delivery before editing this cell.");
            return;
        }
    }

    if (editMode == MODE_NONE)
        return;

    resetPlanning();

    if (editMode == MODE_OBSTACLE) {
        grid[r][c] = 1;
        snprintf(statusMessage, sizeof(statusMessage),
                 "Obstacle added.");
    }
    else if (editMode == MODE_SLOW) {
        grid[r][c] = 2;
        snprintf(statusMessage, sizeof(statusMessage),
                 "Slow floor added.");
    }
    else if (editMode == MODE_ERASE) {
        grid[r][c] = 0;
        snprintf(statusMessage, sizeof(statusMessage),
                 "Cell cleared.");
    }
}

void selectEditMode(int mode) {
    editMode = mode;

    if (mode == MODE_DELIVERY)
        snprintf(statusMessage, sizeof(statusMessage),
                 "Click a free map cell to add a delivery.");
    else if (mode == MODE_OBSTACLE)
        snprintf(statusMessage, sizeof(statusMessage),
                 "Click a cell to add an obstacle.");
    else if (mode == MODE_SLOW)
        snprintf(statusMessage, sizeof(statusMessage),
                 "Click a cell to add slow floor.");
    else if (mode == MODE_ERASE)
        snprintf(statusMessage, sizeof(statusMessage),
                 "Click a cell to clear it.");
    else
        snprintf(statusMessage, sizeof(statusMessage),
                 "Map editing disabled.");
}

/* --------------------------------------------------
   ROBOT ANIMATION
   -------------------------------------------------- */

void startAnimation(void) {
    if (routeLength == 0) {
        snprintf(statusMessage, sizeof(statusMessage),
                 "Calculate a route before starting animation.");
        return;
    }

    robotIndex = 0;
    animTimer = 0;
    animating = true;

    memset(reached, 0, sizeof(reached));

    snprintf(statusMessage, sizeof(statusMessage),
             "Robot is moving along the calculated route.");
}

void resetRobot(void) {
    stopAnimation();
    robotIndex = 0;
    memset(reached, 0, sizeof(reached));

    snprintf(statusMessage, sizeof(statusMessage),
             "Robot returned to the starting position.");
}

void updateAnimation(void) {
    if (!animating || routeLength == 0)
        return;

    animTimer += GetFrameTime();

    while (animTimer >= animSpeed) {
        animTimer -= animSpeed;

        if (robotIndex < routeLength - 1)
            robotIndex++;

        for (int i = 0; i < deliveryCount; i++) {
            if (deliveryIndex[i] >= 0 &&
                robotIndex >= deliveryIndex[i])
                reached[i] = true;
        }

        if (robotIndex >= routeLength - 1) {
            stopAnimation();

            snprintf(statusMessage, sizeof(statusMessage),
                     "All planned deliveries completed!");
            break;
        }
    }
}

/* --------------------------------------------------
   MAP CLICK HANDLING
   -------------------------------------------------- */

void handleMapClick(void) {
    if (!IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
        return;

    if (editMode == MODE_NONE)
        return;

    Vector2 mouse = GetMousePosition();

    if (mouse.x < MAP_X || mouse.y < MAP_Y)
        return;

    int c = (int)((mouse.x - MAP_X) / CELL);
    int r = (int)((mouse.y - MAP_Y) / CELL);

    if (r < 0 || r >= ROWS || c < 0 || c >= COLS)
        return;

    editCell(r, c);
}

/* --------------------------------------------------
   COLOUR PALETTE
   -------------------------------------------------- */

Color NAVY       = {22, 43, 68, 255};
Color NAVY_LIGHT = {39, 65, 94, 255};
Color TEAL       = {35, 150, 145, 255};
Color BACKGROUND = {244, 247, 250, 255};
Color PANEL      = {255, 255, 255, 255};
Color TEXT_DARK  = {48, 63, 78, 255};
Color TEXT_LIGHT = {115, 130, 145, 255};
Color GRID_LINE  = {215, 222, 229, 255};
Color OBSTACLE   = {67, 78, 91, 255};
Color SLOW       = {244, 190, 91, 255};
Color ROUTE      = {160, 220, 215, 255};
Color ROBOT      = {245, 155, 55, 255};

/* --------------------------------------------------
   BUTTON
   -------------------------------------------------- */

bool drawButton(Rectangle rec, const char *label,
                bool selected) {
    Vector2 mouse = GetMousePosition();
    bool hover = CheckCollisionPointRec(mouse, rec);

    Color fill = selected ? TEAL :
                 hover ? NAVY_LIGHT : NAVY;

    DrawRectangleRounded(rec, 0.12f, 8, fill);

    int fontSize = 15;
    int textWidth = MeasureText(label, fontSize);

    DrawText(label,
             (int)(rec.x + (rec.width - textWidth) / 2),
             (int)(rec.y + (rec.height - fontSize) / 2),
             fontSize, WHITE);

    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

/* --------------------------------------------------
   SECTION HEADING
   -------------------------------------------------- */

void drawSectionTitle(const char *title, int x, int y) {
    DrawText(title, x, y, 19, NAVY);

    DrawRectangle(x, y + 27, 45, 3, TEAL);
}

/* --------------------------------------------------
   WAREHOUSE MAP
   -------------------------------------------------- */

void drawWarehouse(void) {
    DrawRectangleRounded(
        (Rectangle){20, 145, 620, 555},
        0.025f, 10, PANEL
    );

    drawSectionTitle("WAREHOUSE FLOOR", 38, 158);

    DrawText("Select a tool and click a map cell to edit.",
             38, 190, 13, TEXT_LIGHT);

    for (int r = 0; r < ROWS; r++) {
        for (int c = 0; c < COLS; c++) {
            int x = MAP_X + c * CELL;
            int y = MAP_Y + r * CELL;

            Rectangle cell = {
                (float)x, (float)y,
                CELL - 2.0f, CELL - 2.0f
            };

            Color fill = (Color){250, 251, 252, 255};

            if (grid[r][c] == 1)
                fill = OBSTACLE;
            else if (grid[r][c] == 2)
                fill = SLOW;
            else if (path[r][c])
                fill = ROUTE;

            DrawRectangleRec(cell, fill);
            DrawRectangleLinesEx(cell, 1, GRID_LINE);

            /* Starting point */

            if (r == start.r && c == start.c) {
                DrawCircle(x + CELL / 2 - 1,
                           y + CELL / 2 - 1,
                           13, TEAL);

                DrawText("S", x + 14, y + 9,
                         17, WHITE);
            }

            /* Delivery points */

            for (int i = 0; i < deliveryCount; i++) {
                if (deliveries[i].r == r &&
                    deliveries[i].c == c) {

                    Color deliveryColor =
                        reached[i] ? TEAL : NAVY;

                    DrawCircle(x + CELL / 2 - 1,
                               y + CELL / 2 - 1,
                               13, deliveryColor);

                    DrawText(
                        TextFormat("D%d", i + 1),
                        x + 5, y + 10, 14, WHITE
                    );
                }
            }
        }
    }

    /* Robot position */

    if (routeLength > 0) {
        Point p = route[robotIndex];

        DrawCircle(
            MAP_X + p.c * CELL + CELL / 2 - 1,
            MAP_Y + p.r * CELL + CELL / 2 - 1,
            10, ROBOT
        );

        DrawCircleLines(
            MAP_X + p.c * CELL + CELL / 2 - 1,
            MAP_Y + p.r * CELL + CELL / 2 - 1,
            11, WHITE
        );
    }
}

/* --------------------------------------------------
   STATUS PANEL
   -------------------------------------------------- */

void drawStatusPanel(void) {
    DrawRectangleRounded(
        (Rectangle){20, 715, 620, 155},
        0.04f, 10, PANEL
    );

    drawSectionTitle("LIVE STATUS", 38, 730);

    DrawText(statusMessage, 38, 770,
             14, TEXT_DARK);

    DrawLine(38, 795, 620, 795, GRID_LINE);

    DrawText(TextFormat("COST  %d", totalCost),
             40, 810, 18, NAVY);

    DrawText(TextFormat("MOVES  %d", totalMoves),
             225, 810, 18, NAVY);

    DrawText(TextFormat("VISITED  %d", totalVisited),
             420, 810, 18, NAVY);

    DrawText("Normal floor: 1 cost     Slow floor: 5 cost",
             40, 842, 13, TEXT_LIGHT);
}

/* --------------------------------------------------
   PERFORMANCE CARDS
   -------------------------------------------------- */

void drawPerformanceCard(
    int x, int y,
    const char *name,
    double milliseconds,
    int cost,
    int visited,
    Color accent
) {
    DrawRectangleRounded(
        (Rectangle){(float)x, (float)y, 330, 82},
        0.06f, 8, PANEL
    );

    DrawRectangle(x, y + 8, 4, 65, accent);

    DrawText(name, x + 14, y + 9, 15, NAVY);

    if (milliseconds < 0) {
        DrawText("Not tested yet", x + 14, y + 34,
                 13, TEXT_LIGHT);
    } else {
        DrawText(
            TextFormat("Time: %.4f ms", milliseconds),
            x + 14, y + 32, 13, TEXT_DARK
        );

        DrawText(
            TextFormat("Cost: %d   Visited: %d",
                       cost, visited),
            x + 14, y + 53, 12, TEXT_LIGHT
        );
    }
}

/* --------------------------------------------------
   PERFORMANCE PANEL
   -------------------------------------------------- */

void drawPerformancePanel(void) {
    DrawRectangleRounded(
        (Rectangle){660, 670, 770, 200},
        0.025f, 10, (Color){233, 239, 245, 255}
    );

    drawSectionTitle("ALGORITHM PERFORMANCE", 685, 685);

    drawPerformanceCard(
        685, 725, "BFS - First Delivery",
        bfsTime, bfsCost, bfsVisited, TEAL
    );

    drawPerformanceCard(
        1050, 725, "Dijkstra - First Delivery",
        dijkstraTime, dijkstraCost,
        dijkstraVisited, (Color){65, 125, 190, 255}
    );

    drawPerformanceCard(
        685, 817, "Manual - All Deliveries",
        manualTime, manualCost,
        manualVisited, (Color){220, 155, 65, 255}
    );

    drawPerformanceCard(
        1050, 817, "Greedy - All Deliveries",
        greedyTime, greedyCost,
        greedyVisited, (Color){135, 105, 185, 255}
    );
}

/* --------------------------------------------------
   MAIN PROGRAM
   -------------------------------------------------- */

int main(void) {
    memcpy(grid, originalGrid, sizeof(grid));

    for (int i = 0; i < MAX_DELIVERIES; i++)
        deliveryIndex[i] = -1;

    InitWindow(1450, 900,
               "Warehouse Robot Planner - Version 7.0");

    SetTargetFPS(60);

    /* Algorithm buttons */

    Rectangle bBFS     = {685, 220, 345, 43};
    Rectangle bDIJ     = {1050, 220, 345, 43};
    Rectangle bMANUAL  = {685, 273, 345, 43};
    Rectangle bGREEDY  = {1050, 273, 345, 43};

    /* Animation buttons */

    Rectangle bANIMATE = {685, 380, 345, 43};
    Rectangle bRESET   = {1050, 380, 345, 43};

    /* Delivery buttons */

    Rectangle bADD     = {685, 485, 225, 43};
    Rectangle bREMOVE  = {925, 485, 225, 43};
    Rectangle bCLEAR   = {1165, 485, 230, 43};

    /* Map editing buttons */

    Rectangle bOBSTACLE = {685, 585, 170, 40};
    Rectangle bSLOW     = {865, 585, 170, 40};
    Rectangle bERASE    = {1045, 585, 170, 40};
    Rectangle bMAPRESET = {1225, 585, 170, 40};

    while (!WindowShouldClose()) {
        updateAnimation();

        BeginDrawing();
        ClearBackground(BACKGROUND);

        /* HEADER */

        DrawRectangle(0, 0, 1450, 120, NAVY);

        DrawText("WAREHOUSE ROBOT PLANNER",
                 35, 27, 32, WHITE);

        DrawText("DESIGN AND ANALYSIS OF ALGORITHMS",
                 38, 72, 15,
                 (Color){190, 210, 225, 255});

        DrawText("SEMESTER 3  |  C PROJECT",
                 1130, 77, 13,
                 (Color){190, 210, 225, 255});

        /* LEFT: WAREHOUSE */

        drawWarehouse();
        drawStatusPanel();

        /* MAP LEGEND */

        DrawCircle(40, 890, 7, TEAL);
        DrawText("Start", 54, 882, 12, TEXT_DARK);

        DrawRectangle(125, 883, 13, 13, OBSTACLE);
        DrawText("Obstacle", 145, 882, 12, TEXT_DARK);

        DrawRectangle(225, 883, 13, 13, SLOW);
        DrawText("Slow floor", 245, 882, 12, TEXT_DARK);

        DrawRectangle(340, 883, 13, 13, ROUTE);
        DrawText("Route", 360, 882, 12, TEXT_DARK);

        DrawCircle(440, 890, 7, ROBOT);
        DrawText("Robot", 455, 882, 12, TEXT_DARK);

        DrawText(
            TextFormat("DELIVERIES: %d / %d",
                       deliveryCount, MAX_DELIVERIES),
            520, 882, 13, NAVY
        );

        /* RIGHT: CONTROL PANEL */

        DrawRectangleRounded(
            (Rectangle){660, 145, 770, 510},
            0.025f, 10, PANEL
        );

        drawSectionTitle("PATHFINDING ALGORITHMS", 685, 160);

        if (drawButton(bBFS, "BFS - SHORTEST FIRST DELIVERY", false))
            runBFS();

        if (drawButton(bDIJ, "DIJKSTRA - LOWEST COST", false))
            runDijkstra();

        if (drawButton(bMANUAL, "MANUAL DELIVERY ORDER", false))
            runManual();

        if (drawButton(bGREEDY, "GREEDY - NEAREST NEXT", false))
            runGreedy();

        DrawLine(685, 340, 1405, 340, GRID_LINE);

        drawSectionTitle("ROBOT MOVEMENT", 685, 350);

        if (drawButton(bANIMATE, "START ROBOT", false))
            startAnimation();

        if (drawButton(bRESET, "RESET ROBOT", false))
            resetRobot();

        DrawLine(685, 440, 1405, 440, GRID_LINE);

        drawSectionTitle("DELIVERY MANAGEMENT", 685, 450);

        if (drawButton(bADD, "ADD DELIVERY",
                       editMode == MODE_DELIVERY))
            selectEditMode(MODE_DELIVERY);

        if (drawButton(bREMOVE, "REMOVE LAST", false))
            removeLastDelivery();

        if (drawButton(bCLEAR, "CLEAR ALL", false))
            clearDeliveries();

        DrawText(
            TextFormat("%d of %d delivery points added",
                       deliveryCount, MAX_DELIVERIES),
            685, 535, 13, TEXT_LIGHT
        );

        DrawLine(685, 565, 1405, 565, GRID_LINE);

        drawSectionTitle("MAP EDITING", 685, 570);

        if (drawButton(bOBSTACLE, "OBSTACLE",
                       editMode == MODE_OBSTACLE))
            selectEditMode(MODE_OBSTACLE);

        if (drawButton(bSLOW, "SLOW FLOOR",
                       editMode == MODE_SLOW))
            selectEditMode(MODE_SLOW);

        if (drawButton(bERASE, "ERASE",
                       editMode == MODE_ERASE))
            selectEditMode(MODE_ERASE);

        if (drawButton(bMAPRESET, "RESET MAP", false))
            resetMap();

        /* PERFORMANCE */

        drawPerformancePanel();

        /* MAP CLICK */

        handleMapClick();

        EndDrawing();
    }

    CloseWindow();
    return 0;
}