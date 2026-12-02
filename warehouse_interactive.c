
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

char message[200] = "Choose an algorithm or edit the warehouse.";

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

void clearResult(void) {
    memset(path, 0, sizeof(path));
    totalCost = 0;
    visitedCount = 0;
    pathMoves = 0;
}

void buildPath(int parent[], int destination) {
    int current = destination;
    int count = 0;

    memset(path, 0, sizeof(path));

    while (current != -1 && count < MAX_CELLS) {
        int r = current / COLS;
        int c = current % COLS;

        path[r][c] = true;

        if (current == indexOf(start.r, start.c))
            break;

        current = parent[current];
        count++;
    }

    pathMoves = count;
}

/* BFS: minimum number of moves */
void bfs(void) {
    clearResult();

    int queue[MAX_CELLS];
    int parent[MAX_CELLS];
    bool visited[ROWS][COLS] = {{false}};

    for (int i = 0; i < MAX_CELLS; i++)
        parent[i] = -1;

    int front = 0, rear = 0;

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

/* Reset map */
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

/* Edit a cell */
void editCell(int r, int c) {
    if ((r == start.r && c == start.c) ||
        (r == goal.r && c == goal.c)) {

        snprintf(message, sizeof(message),
                 "Start and destination are protected.");
        return;
    }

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

    clearResult();
}

/* Draw button and detect click */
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

/* Handle warehouse cell clicks */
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

/* Draw warehouse grid */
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

int main(void) {
    memcpy(grid, originalGrid, sizeof(grid));

    InitWindow(1100, 760,
               "Warehouse Robot - Version 2");

    SetTargetFPS(60);

    Rectangle bBFS = {675, 165, 350, 42};
    Rectangle bDIJ = {675, 215, 350, 42};
    Rectangle bCLEAR = {675, 265, 350, 42};

    Rectangle bOBSTACLE = {675, 365, 165, 42};
    Rectangle bSLOW = {860, 365, 165, 42};
    Rectangle bERASE = {675, 415, 165, 42};
    Rectangle bRESET = {860, 415, 165, 42};

    while (!WindowShouldClose()) {
        BeginDrawing();

        ClearBackground((Color){245, 247, 250, 255});

        DrawText("WAREHOUSE ROBOT PATH PLANNER",
                 35, 28, 27, DARKBLUE);

        DrawText("VERSION 2 | INTERACTIVE WAREHOUSE",
                 37, 65, 17, DARKGRAY);

        drawWarehouse();

        DrawRectangle(650, 115, 400, 510,
                      (Color){230, 235, 243, 255});

        DrawText("ALGORITHM CONTROLS",
                 680, 125, 20, DARKBLUE);

        if (button(bBFS, "RUN BFS", false))
            bfs();

        if (button(bDIJ, "RUN DIJKSTRA", false))
            dijkstra();

        if (button(bCLEAR, "CLEAR ROUTE", false)) {
            clearResult();
            snprintf(message, sizeof(message), "Route cleared.");
        }

        DrawText("WAREHOUSE EDITING",
                 680, 325, 20, DARKBLUE);

        if (button(bOBSTACLE, "ADD OBSTACLE",
                   editMode == MODE_OBSTACLE))
            selectMode(MODE_OBSTACLE);

        if (button(bSLOW, "SLOW FLOOR",
                   editMode == MODE_SLOW))
            selectMode(MODE_SLOW);

        if (button(bERASE, "ERASE",
                   editMode == MODE_ERASE))
            selectMode(MODE_ERASE);

        if (button(bRESET, "RESET MAP", false))
            resetMap();

        handleGridClick();

        DrawText("Click a mode, then click a grid cell.",
                 675, 475, 14, DARKGRAY);

        DrawText("Start and destination are protected.",
                 675, 498, 14, DARKGRAY);

        DrawText("LEGEND", 675, 530, 18, DARKBLUE);

        DrawRectangle(675, 558, 18, 18, BLUE);
        DrawText("Start", 700, 558, 14, DARKGRAY);

        DrawRectangle(765, 558, 18, 18, RED);
        DrawText("Goal", 790, 558, 14, DARKGRAY);

        DrawRectangle(850, 558, 18, 18,
                      (Color){75, 83, 95, 255});
        DrawText("Obstacle", 875, 558, 14, DARKGRAY);

        DrawRectangle(675, 588, 18, 18,
                      (Color){240, 190, 90, 255});
        DrawText("Slow floor", 700, 588, 14, DARKGRAY);

        DrawRectangle(820, 588, 18, 18,
                      (Color){90, 190, 125, 255});
        DrawText("Path", 845, 588, 14, DARKGRAY);

        DrawText("RESULT:", 35, 650, 19, DARKBLUE);
        DrawText(message, 125, 650, 16, DARKGRAY);

        DrawText("BFS: minimum moves | Dijkstra: minimum weighted cost",
                 35, 690, 16, GRAY);

        DrawText("Normal floor = 1 cost | Slow floor = 5 cost",
                 35, 715, 15, GRAY);

        EndDrawing();
    }

    CloseWindow();
    return 0;
}
