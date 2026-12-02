
#include "raylib.h"
#include <stdio.h>
#include <stdbool.h>
#include <string.h>

#define ROWS 12
#define COLS 14
#define CELL 42
#define GX 35
#define GY 125
#define INF 1000000000
#define MAX_CELLS (ROWS * COLS)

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
Point goal = {10, 12};

bool path[ROWS][COLS] = {{false}};

/* Ordered route used by the animation */
Point route[MAX_CELLS];
int routeLength = 0;
int animationIndex = 0;

bool isAnimating = false;
float animationTimer = 0.0f;
float animationSpeed = 0.25f;

char message[200] = "Choose an algorithm to calculate a route.";

int totalCost = 0;
int visitedCount = 0;
int pathMoves = 0;

enum {
    MODE_NONE,
    MODE_OBSTACLE,
    MODE_SLOW,
    MODE_ERASE
};

int editMode = MODE_NONE;

int dr[4] = {-1, 1, 0, 0};
int dc[4] = {0, 0, -1, 1};

int indexOf(int r, int c) {
    return r * COLS + c;
}

bool valid(int r, int c) {
    return r >= 0 && r < ROWS &&
           c >= 0 && c < COLS &&
           grid[r][c] != 1;
}

void stopAnimation(void) {
    isAnimating = false;
    animationTimer = 0.0f;
}

void clearResult(void) {
    memset(path, 0, sizeof(path));

    routeLength = 0;
    animationIndex = 0;

    totalCost = 0;
    visitedCount = 0;
    pathMoves = 0;

    stopAnimation();
}

/* Reconstruct and reverse the route */
void buildPath(int parent[], int destination) {
    int reverseRoute[MAX_CELLS];
    int count = 0;
    int current = destination;

    memset(path, 0, sizeof(path));
    routeLength = 0;

    while (current != -1 && count < MAX_CELLS) {
        reverseRoute[count++] = current;

        if (current == indexOf(start.r, start.c))
            break;

        current = parent[current];
    }

    /* Check that the route reaches the start */
    if (count == 0 ||
        reverseRoute[count - 1] != indexOf(start.r, start.c)) {
        routeLength = 0;
        return;
    }

    /* Reverse route into start-to-goal order */
    for (int i = count - 1; i >= 0; i--) {
        int cell = reverseRoute[i];

        route[routeLength].r = cell / COLS;
        route[routeLength].c = cell % COLS;

        path[route[routeLength].r][route[routeLength].c] = true;

        routeLength++;
    }

    pathMoves = routeLength - 1;
}

/* BFS: minimum number of moves */
void bfs(void) {
    clearResult();

    int queue[MAX_CELLS];
    int parent[MAX_CELLS];
    bool visited[ROWS][COLS] = {{false}};

    for (int i = 0; i < MAX_CELLS; i++)
        parent[i] = -1;

    int front = 0;
    int rear = 0;

    int source = indexOf(start.r, start.c);
    int destination = indexOf(goal.r, goal.c);

    queue[rear++] = source;
    visited[start.r][start.c] = true;

    while (front < rear) {
        int current = queue[front++];

        int r = current / COLS;
        int c = current % COLS;

        visitedCount++;

        if (current == destination)
            break;

        for (int d = 0; d < 4; d++) {
            int nr = r + dr[d];
            int nc = c + dc[d];

            if (valid(nr, nc) && !visited[nr][nc]) {
                visited[nr][nc] = true;

                int next = indexOf(nr, nc);

                parent[next] = current;
                queue[rear++] = next;
            }
        }
    }

    if (!visited[goal.r][goal.c]) {
        snprintf(message, sizeof(message),
                 "BFS: No path found!");
        return;
    }

    buildPath(parent, destination);

    totalCost = pathMoves;

    snprintf(message, sizeof(message),
             "BFS | Moves: %d | Visited: %d",
             pathMoves, visitedCount);
}

/* Dijkstra: minimum weighted movement cost */
void dijkstra(void) {
    clearResult();

    int dist[MAX_CELLS];
    int parent[MAX_CELLS];
    bool visited[MAX_CELLS] = {false};

    for (int i = 0; i < MAX_CELLS; i++) {
        dist[i] = INF;
        parent[i] = -1;
    }

    int source = indexOf(start.r, start.c);
    int destination = indexOf(goal.r, goal.c);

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
        visitedCount++;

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

    if (dist[destination] == INF) {
        snprintf(message, sizeof(message),
                 "Dijkstra: No path found!");
        return;
    }

    buildPath(parent, destination);

    totalCost = dist[destination];

    snprintf(message, sizeof(message),
             "Dijkstra | Cost: %d | Moves: %d | Visited: %d",
             totalCost, pathMoves, visitedCount);
}

/* Start robot animation */
void animateRobot(void) {
    if (routeLength == 0) {
        snprintf(message, sizeof(message),
                 "Calculate a route before animation.");
        return;
    }

    animationIndex = 0;
    animationTimer = 0.0f;
    isAnimating = true;

    snprintf(message, sizeof(message),
             "Robot is moving along the calculated route.");
}

/* Reset robot to the starting point */
void resetRobot(void) {
    stopAnimation();
    animationIndex = 0;

    if (routeLength > 0) {
        snprintf(message, sizeof(message),
                 "Robot returned to the starting position.");
    } else {
        snprintf(message, sizeof(message),
                 "No route available. Run an algorithm first.");
    }
}

/* Update robot position */
void updateAnimation(void) {
    if (!isAnimating || routeLength == 0)
        return;

    animationTimer += GetFrameTime();

    while (animationTimer >= animationSpeed) {
        animationTimer -= animationSpeed;
        animationIndex++;

        if (animationIndex >= routeLength - 1) {
            animationIndex = routeLength - 1;
            stopAnimation();

            snprintf(message, sizeof(message),
                     "Robot successfully reached the destination!");

            break;
        }
    }
}

/* Restore original warehouse */
void resetMap(void) {
    memcpy(grid, originalGrid, sizeof(grid));

    clearResult();

    editMode = MODE_NONE;

    snprintf(message, sizeof(message),
             "Warehouse restored to original layout.");
}

/* Select editing mode */
void selectMode(int mode) {
    editMode = mode;
    clearResult();

    if (mode == MODE_OBSTACLE)
        snprintf(message, sizeof(message),
                 "Obstacle mode: Click a warehouse cell.");

    else if (mode == MODE_SLOW)
        snprintf(message, sizeof(message),
                 "Slow floor mode: Click a warehouse cell.");

    else if (mode == MODE_ERASE)
        snprintf(message, sizeof(message),
                 "Erase mode: Click a warehouse cell.");
}

/* Edit warehouse cell */
void editCell(int r, int c) {
    if ((r == start.r && c == start.c) ||
        (r == goal.r && c == goal.c)) {

        snprintf(message, sizeof(message),
                 "Start and destination are protected.");
        return;
    }

    clearResult();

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
                 "Cell cleared at row %d, column %d.",
                 r + 1, c + 1);
    }
}

/* Draw and detect button clicks */
bool button(Rectangle rec, const char *label, bool selected) {
    Vector2 mouse = GetMousePosition();

    bool hover = CheckCollisionPointRec(mouse, rec);

    Color color = selected ? DARKBLUE :
                  hover ? BLUE : (Color){65, 105, 160, 255};

    DrawRectangleRec(rec, color);
    DrawRectangleLinesEx(rec, 2, SKYBLUE);

    int textWidth = MeasureText(label, 16);

    DrawText(label,
             (int)(rec.x + (rec.width - textWidth) / 2),
             (int)(rec.y + 12),
             16, WHITE);

    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

/* Handle warehouse clicks */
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
        (float)x, (float)y,
        CELL - 2.0f, CELL - 2.0f
    };

    if (!CheckCollisionPointRec(mouse, cell))
        return;

    editCell(r, c);
}

/* Draw warehouse */
void drawWarehouse(void) {
    for (int r = 0; r < ROWS; r++) {
        for (int c = 0; c < COLS; c++) {
            int x = GX + c * CELL;
            int y = GY + r * CELL;

            Rectangle cell = {
                (float)x, (float)y,
                CELL - 2.0f, CELL - 2.0f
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

            if (r == goal.r && c == goal.c)
                col = RED;

            DrawRectangleRec(cell, col);
            DrawRectangleLinesEx(cell, 1, LIGHTGRAY);

            if (r == start.r && c == start.c)
                DrawText("S", x + 12, y + 9, 20, WHITE);

            if (r == goal.r && c == goal.c)
                DrawText("G", x + 12, y + 9, 20, WHITE);
        }
    }
}

/* Draw moving robot */
void drawRobot(void) {
    if (routeLength == 0)
        return;

    Point p = route[animationIndex];

    int centerX = GX + p.c * CELL + CELL / 2 - 1;
    int centerY = GY + p.r * CELL + CELL / 2 - 1;

    DrawCircle(centerX, centerY, 13, ORANGE);
    DrawCircleLines(centerX, centerY, 13, BLACK);

    DrawText("R", centerX - 6, centerY - 8, 16, WHITE);
}

int main(void) {
    memcpy(grid, originalGrid, sizeof(grid));

    InitWindow(1100, 800,
               "Warehouse Robot - Version 3");

    SetTargetFPS(60);

    Rectangle bBFS = {675, 160, 350, 40};
    Rectangle bDIJ = {675, 210, 350, 40};
    Rectangle bCLEAR = {675, 260, 350, 40};

    Rectangle bANIMATE = {675, 330, 165, 40};
    Rectangle bRESETROBOT = {860, 330, 165, 40};

    Rectangle bOBSTACLE = {675, 435, 165, 40};
    Rectangle bSLOW = {860, 435, 165, 40};
    Rectangle bERASE = {675, 485, 165, 40};
    Rectangle bRESETMAP = {860, 485, 165, 40};

    while (!WindowShouldClose()) {

        /* Update animation before drawing */
        updateAnimation();

        BeginDrawing();

        ClearBackground((Color){245, 247, 250, 255});

        DrawText("WAREHOUSE ROBOT PATH PLANNER",
                 35, 28, 27, DARKBLUE);

        DrawText("VERSION 3 | ROBOT MOVEMENT ANIMATION",
                 37, 65, 17, DARKGRAY);

        drawWarehouse();
        drawRobot();

        /* Control panel */
        DrawRectangle(650, 115, 400, 550,
                      (Color){230, 235, 243, 255});

        DrawText("ALGORITHM CONTROLS",
                 680, 125, 20, DARKBLUE);

        if (button(bBFS, "RUN BFS", false))
            bfs();

        if (button(bDIJ, "RUN DIJKSTRA", false))
            dijkstra();

        if (button(bCLEAR, "CLEAR ROUTE", false)) {
            clearResult();

            snprintf(message, sizeof(message),
                     "Route cleared.");
        }

        DrawText("ROBOT MOVEMENT",
                 680, 305, 20, DARKBLUE);

        if (button(bANIMATE, "ANIMATE ROBOT", false))
            animateRobot();

        if (button(bRESETROBOT, "RESET ROBOT", false))
            resetRobot();

        DrawText("WAREHOUSE EDITING",
                 680, 390, 20, DARKBLUE);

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

        handleGridClick();

        /* Animation information */
        DrawText("ANIMATION STATUS",
                 680, 545, 18, DARKBLUE);

        if (isAnimating)
            DrawText("Robot is moving...", 680, 572, 15, GREEN);
        else if (routeLength > 0 &&
                 animationIndex == routeLength - 1)
            DrawText("Destination reached!", 680, 572, 15, DARKGREEN);
        else
            DrawText("Robot is waiting.", 680, 572, 15, DARKGRAY);

        if (routeLength > 0) {
            DrawText(TextFormat("Route progress: %d / %d",
                     animationIndex, routeLength - 1),
                     680, 600, 15, DARKGRAY);
        }

        /* Legend */
        DrawRectangle(680, 630, 15, 15, ORANGE);
        DrawText("Robot", 702, 630, 14, DARKGRAY);

        DrawRectangle(785, 630, 15, 15,
                      (Color){90, 190, 125, 255});
        DrawText("Path", 807, 630, 14, DARKGRAY);

        DrawRectangle(875, 630, 15, 15,
                      (Color){240, 190, 90, 255});
        DrawText("Slow floor", 897, 630, 14, DARKGRAY);

        /* Results */
        DrawText("RESULT:",
                 35, 650, 19, DARKBLUE);

        DrawText(message,
                 125, 650, 16, DARKGRAY);

        DrawText("BFS: minimum moves | Dijkstra: minimum weighted cost",
                 35, 690, 16, GRAY);

        DrawText("Normal floor = 1 cost | Slow floor = 5 cost",
                 35, 715, 15, GRAY);

        EndDrawing();
    }

    CloseWindow();
    return 0;
}
