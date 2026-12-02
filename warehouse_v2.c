
#include <stdio.h>

#define ROWS 7
#define COLS 9
#define INF 999999

/* Warehouse layout */
char warehouse[ROWS][COLS + 1] = {
    "S...#....",
    "...#.##..",
    "...#.....",
    ".####.##.",
    "......#..",
    "##..#....",
    "...#...#G"
};

/*
   Movement cost:
   1 = Normal floor
   5 = High-cost floor
   0 = Obstacle
*/
int cost[ROWS][COLS] = {
    {1, 1, 1, 1, 0, 1, 1, 1, 1},
    {1, 1, 1, 0, 0, 0, 0, 1, 1},
    {1, 1, 1, 0, 1, 5, 1, 1, 1},
    {1, 0, 0, 0, 0, 1, 0, 0, 1},
    {1, 1, 1, 1, 1, 5, 0, 1, 1},
    {0, 0, 1, 1, 0, 1, 5, 1, 1},
    {1, 1, 1, 0, 1, 1, 1, 0, 1}
};

/* Dijkstra data structures */
int distance[ROWS][COLS];
int visited[ROWS][COLS];

int parentRow[ROWS][COLS];
int parentCol[ROWS][COLS];

/* Find unvisited cell with minimum distance */
int findMinDistance(int *minRow, int *minCol) {

    int min = INF;
    int found = 0;

    for (int r = 0; r < ROWS; r++) {
        for (int c = 0; c < COLS; c++) {

            if (warehouse[r][c] != '#' &&
                !visited[r][c] &&
                distance[r][c] < min) {

                min = distance[r][c];

                *minRow = r;
                *minCol = c;

                found = 1;
            }
        }
    }

    return found;
}

/* Main function */
int main(void) {

    int startRow = -1, startCol = -1;
    int goalRow = -1, goalCol = -1;

    int dr[4] = {-1, 1, 0, 0};
    int dc[4] = {0, 0, -1, 1};

    int currentRow, currentCol;
    int found = 0;
    int visitedCount = 0;
    int moves = 0;

    /* Initialize arrays and locate start and goal */
    for (int r = 0; r < ROWS; r++) {
        for (int c = 0; c < COLS; c++) {

            distance[r][c] = INF;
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

    /* Check start and goal */
    if (startRow == -1 || goalRow == -1) {
        printf("Start or goal not found!\n");
        return 1;
    }

    /* Starting position has zero cost */
    distance[startRow][startCol] = 0;

    /* Dijkstra's algorithm */
    while (findMinDistance(&currentRow, &currentCol)) {

        visited[currentRow][currentCol] = 1;
        visitedCount++;

        /* Check whether goal is reached */
        if (currentRow == goalRow &&
            currentCol == goalCol) {

            found = 1;
            break;
        }

        /* Explore four neighbouring cells */
        for (int i = 0; i < 4; i++) {

            int nextRow = currentRow + dr[i];
            int nextCol = currentCol + dc[i];

            if (nextRow >= 0 && nextRow < ROWS &&
                nextCol >= 0 && nextCol < COLS &&
                warehouse[nextRow][nextCol] != '#' &&
                !visited[nextRow][nextCol]) {

                int newDistance =
                    distance[currentRow][currentCol] +
                    cost[nextRow][nextCol];

                /* Update minimum distance */
                if (newDistance < distance[nextRow][nextCol]) {

                    distance[nextRow][nextCol] = newDistance;

                    parentRow[nextRow][nextCol] = currentRow;
                    parentCol[nextRow][nextCol] = currentCol;
                }
            }
        }
    }

    /* Check whether a path exists */
    if (!found) {
        printf("No path found!\n");
        return 0;
    }

    /* Reconstruct the path */
    int r = goalRow;
    int c = goalCol;

    while (r != startRow || c != startCol) {

        int previousRow = parentRow[r][c];
        int previousCol = parentCol[r][c];

        if (previousRow == -1 || previousCol == -1) {
            printf("Path reconstruction failed!\n");
            return 1;
        }

        if (r != goalRow || c != goalCol) {
            warehouse[r][c] = '*';
        }

        r = previousRow;
        c = previousCol;

        moves++;
    }

    /* Display final result */
    printf("\n====================================\n");
    printf(" WAREHOUSE ROBOT PATH PLANNER V2\n");
    printf("====================================\n\n");

    printf("Algorithm: Dijkstra\n\n");

    printf("Legend:\n");
    printf("S = Starting position\n");
    printf("G = Goal position\n");
    printf("# = Obstacle\n");
    printf("* = Robot's path\n");
    printf(". = Free floor\n\n");

    printf("Warehouse route:\n\n");

    for (int r = 0; r < ROWS; r++) {
        printf("%s\n", warehouse[r]);
    }

    printf("\n====================================\n");
    printf("Total path cost : %d\n",
           distance[goalRow][goalCol]);

    printf("Number of moves : %d\n", moves);

    printf("Visited cells   : %d\n", visitedCount);

    printf("Algorithm       : Dijkstra\n");
    printf("====================================\n");

    return 0;
}


