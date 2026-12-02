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

/* 0 = free, 1 = obstacle, 2 = slow floor */
int grid[ROWS][COLS] = {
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

Point start = {1, 1};
Point goal = {10, 12};

bool path[ROWS][COLS] = {{false}};
char message[150] = "Choose BFS or Dijkstra to find a route.";

int totalCost = 0;
int visitedCount = 0;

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
}

void buildPath(int parent[], int destination) {
    int current = destination;
    int count = 0;

    while (current != -1 && count < MAX_CELLS) {
        int r = current / COLS;
        int c = current % COLS;

        path[r][c] = true;

        if (current == indexOf(start.r, start.c))
            break;

        current = parent[current];
        count++;
    }
}

/* Breadth First Search: minimum number of moves */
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

    int cells = 0;

    for (int r = 0; r < ROWS; r++)
        for (int c = 0; c < COLS; c++)
            if (path[r][c])
                cells++;

    totalCost = cells - 1;

    snprintf(message, sizeof(message),
             "BFS: %d moves | %d cells visited",
             totalCost, visitedCount);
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
             "Dijkstra: Cost %d | %d cells visited",
             totalCost, visitedCount);
}

/* Draw a button and detect mouse clicks.
   Call this function only between BeginDrawing and EndDrawing. */
bool button(Rectangle rec, const char *label) {
    Vector2 mouse = GetMousePosition();

    bool hover = CheckCollisionPointRec(mouse, rec);
    Color color = hover ? DARKBLUE : BLUE;

    DrawRectangleRec(rec, color);
    DrawRectangleLinesEx(rec, 2, SKYBLUE);

    int textWidth = MeasureText(label, 19);

    DrawText(label,
             (int)(rec.x + (rec.width - textWidth) / 2),
             (int)(rec.y + 12),
             19, WHITE);

    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

int main(void) {
    InitWindow(1000, 720,
               "Warehouse Robot Path and Task Planner");

    SetTargetFPS(60);

    Rectangle bBFS = {650, 160, 290, 48};
    Rectangle bDIJ = {650, 225, 290, 48};
    Rectangle bCLEAR = {650, 290, 290, 48};

    while (!WindowShouldClose()) {

        BeginDrawing();

        ClearBackground((Color){245, 247, 250, 255});

        DrawText("WAREHOUSE ROBOT PATH PLANNER",
                 35, 28, 27, DARKBLUE);

        DrawText("DAA PROJECT | BFS | DIJKSTRA",
                 37, 65, 17, DARKGRAY);

        /* Draw warehouse grid */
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

                if (grid[r][c] == 2)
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

        /* Control panel */
        DrawRectangle(630, 115, 330, 490,
                      (Color){230, 235, 243, 255});

        DrawText("ALGORITHM CONTROLS",
                 660, 125, 20, DARKBLUE);

        /* Buttons are drawn and checked inside drawing mode */
        if (button(bBFS, "RUN BFS"))
            bfs();

        if (button(bDIJ, "RUN DIJKSTRA"))
            dijkstra();

        if (button(bCLEAR, "CLEAR ROUTE")) {
            clearResult();
            snprintf(message, sizeof(message),
                     "Route cleared. Choose an algorithm.");
        }

        /* Legend */
        DrawText("LEGEND", 660, 375, 19, DARKBLUE);

        DrawRectangle(660, 410, 20, 20, BLUE);
        DrawText("Robot Start", 690, 410, 17, DARKGRAY);

        DrawRectangle(660, 440, 20, 20, RED);
        DrawText("Destination", 690, 440, 17, DARKGRAY);

        DrawRectangle(660, 470, 20, 20,
                      (Color){75, 83, 95, 255});
        DrawText("Obstacle", 690, 470, 17, DARKGRAY);

        DrawRectangle(660, 500, 20, 20,
                      (Color){90, 190, 125, 255});
        DrawText("Calculated Path", 690, 500, 17, DARKGRAY);

        DrawRectangle(660, 530, 20, 20,
                      (Color){240, 190, 90, 255});
        DrawText("Slow Floor", 690, 530, 17, DARKGRAY);

        /* Results */
        DrawText("RESULT:", 40, 645, 19, DARKBLUE);
        DrawText(message, 130, 645, 17, DARKGRAY);

        DrawText("BFS: minimum moves | Dijkstra: minimum cost",
                 40, 680, 15, GRAY);

        EndDrawing();
    }

    CloseWindow();
    return 0;
}
