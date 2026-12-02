
#include <stdio.h>

#define ROWS 7
#define COLS 9
#define MAX_CELLS (ROWS * COLS)

char warehouse[ROWS][COLS + 1] = {
    "S...#....",
    "...#.##..",
    "...#.....",
    ".####.##.",
    "......#..",
    "##..#....",
    "...#...#G"
};

int queueRow[MAX_CELLS], queueCol[MAX_CELLS];
int visited[ROWS][COLS];
int parentRow[ROWS][COLS], parentCol[ROWS][COLS];

int inside(int r, int c) {
    return r >= 0 && r < ROWS &&
           c >= 0 && c < COLS;
}

int main(void) {
    int startRow = 0, startCol = 0;
    int goalRow = 0, goalCol = 0;
    int r, c, i;
    int front = 0, rear = 0;
    int found = 0, visitedCount = 0;
    int dr[] = {-1, 1, 0, 0};
    int dc[] = {0, 0, -1, 1};
    int moves = 0;

    /* Find start and goal */
    for (r = 0; r < ROWS; r++) {
        for (c = 0; c < COLS; c++) {
            visited[r][c] = 0;
            parentRow[r][c] = -1;
            parentCol[r][c] = -1;

            if (warehouse[r][c] == 'S') {
                startRow = r;
                startCol = c;
            }

            if (warehouse[r][c] == 'G') {
                goalRow = r;
                goalCol = c;
            }
        }
    }

    /* Add starting position to queue */
    queueRow[rear] = startRow;
    queueCol[rear] = startCol;
    rear++;
    visited[startRow][startCol] = 1;

    /* Breadth-First Search */
    while (front < rear) {
        int currentRow = queueRow[front];
        int currentCol = queueCol[front];
        front++;
        visitedCount++;

        if (currentRow == goalRow &&
            currentCol == goalCol) {
            found = 1;
            break;
        }

        for (i = 0; i < 4; i++) {
            int nextRow = currentRow + dr[i];
            int nextCol = currentCol + dc[i];

            if (inside(nextRow, nextCol) &&
                warehouse[nextRow][nextCol] != '#' &&
                !visited[nextRow][nextCol]) {

                visited[nextRow][nextCol] = 1;
                parentRow[nextRow][nextCol] = currentRow;
                parentCol[nextRow][nextCol] = currentCol;

                queueRow[rear] = nextRow;
                queueCol[rear] = nextCol;
                rear++;
            }
        }
    }

    if (!found) {
        printf("No path found.\n");
        return 0;
    }

    /* Reconstruct path from goal to start */
    r = goalRow;
    c = goalCol;

    while (r != startRow || c != startCol) {
        int previousRow = parentRow[r][c];
        int previousCol = parentCol[r][c];

        if (r != goalRow || c != goalCol)
            warehouse[r][c] = '*';

        r = previousRow;
        c = previousCol;
        moves++;
    }

    /* Display result */
    printf("WAREHOUSE ROBOT PATH PLANNER\n\n");
    printf("S = Start, G = Goal\n");
    printf("# = Obstacle, * = Path\n\n");

    for (r = 0; r < ROWS; r++) {
        printf("%s\n", warehouse[r]);
    }

    printf("\nShortest path: %d moves\n", moves);
    printf("Visited cells: %d\n", visitedCount);
    printf("Algorithm: BFS\n");

    return 0;
}
