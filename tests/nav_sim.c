/*******************************************************************
 * nav_sim.c - run the robot's maze-solving logic (Sources/nav.c) on a
 * PC, through simulated mazes.
 *
 * A maze is a grid of cells joined by line segments. The simulated
 * robot moves one cell at a time and calls nav.c exactly where the
 * firmware (robot.c) would:
 *
 *   - line ends at a block       -> NAV_ON_FRONT_BUMP()
 *   - destination cell           -> NAV_ON_DESTINATION()  (rear bumper)
 *   - a side exit appears        -> NAV_ON_JUNCTION(exits seen)
 *
 * Each test checks the robot reaches the destination, retraces the
 * solved path home with no detours, stops at the start, and that nav's
 * HEADING always matches the robot's real heading.
 *
 * Build and run (from the repo root):
 *     gcc -std=c89 -Wall -ISources Sources/nav.c tests/nav_sim.c -o tests/nav_sim
 *     tests/nav_sim
 * or just run tests/run_tests.ps1
 *******************************************************************/
#include <stdio.h>
#include <string.h>
#include "nav.h"

#define MAXN 128
static int edges[MAXN][4]; /* neighbour per compass dir N0 E1 S2 W3, -1 = none */
static const int DX[4] = {0, 1, 0, -1}, DY[4] = {-1, 0, 1, 0};
static const char *NAMES = "NESW";
static int W, verbose = 0;
static const char *(*labeler)(int) = 0;

static int id(int x, int y) { return y * W + x; }

/* Draw a straight line of n cells from (x,y) going compass dir d. */
static void path(int x, int y, int d, int n)
{
    while (n--)
    {
        int a = id(x, y), b = id(x + DX[d], y + DY[d]);
        edges[a][d] = b;
        edges[b][(d + 2) & 3] = a;
        x += DX[d];
        y += DY[d];
    }
}

static void new_maze(int w)
{
    W = w;
    memset(edges, -1, sizeof edges);
    labeler = 0;
    verbose = 0;
}

static const char *label(int n)
{
    static char b[16];
    if (labeler && labeler(n))
        return labeler(n);
    sprintf(b, "(%d,%d)", n % W, n / W);
    return b;
}

static const char *mode_name(unsigned char m)
{
    return m == NAV_EXPLORE ? "explore" : m == NAV_BACKTRACK ? "backtrack" : "retrace";
}

static const char *turn_name(unsigned char t)
{
    return t == TURN_STRAIGHT ? "straight" : t == TURN_RIGHT ? "right" : t == TURN_LEFT ? "left" : "back";
}

/* Drive the maze from `start` (facing East) to `goal` and home again.
   expect_home = number of cells the trip home should take. */
static int run(const char *name, int start, int goal, int expect_home)
{
    int node = start, h = HEAD_EAST, steps = 0, reached = 0, home_len = 0, stopped = 0;

    NAV_RESET();
    while (steps++ < 500)
    {
        int rel, exits = 0, count = 0;

        if (HEADING != h)
        {
            printf("  %s: FAIL nav HEADING %c but robot faces %c\n", name, NAMES[HEADING], NAMES[h]);
            return 0;
        }
        if (edges[node][h] < 0)
        {
            printf("  %s: FAIL drove off the line at %s facing %c (%s)\n", name, label(node), NAMES[h], mode_name(NAV_MODE));
            return 0;
        }
        node = edges[node][h];
        if (NAV_MODE == NAV_RETRACE)
            home_len++;

        if (node == goal && NAV_MODE == NAV_EXPLORE)
        {
            reached = 1;
            if (verbose)
            {
                int i;
                printf("    destination - rear bumper. Maze Solution list:");
                for (i = 0; i < MAZE_COUNT; i++)
                    printf(" %c", NAMES[MAZE_SOLUTION[i]]);
                printf("\n");
            }
            NAV_ON_DESTINATION();
            h = (h + 2) & 3; /* U-turn */
            continue;
        }

        /* Which ways on can the robot see (left, straight, right)? */
        for (rel = 0; rel < 4; rel++)
        {
            if (rel == TURN_BACK)
                continue;
            if (edges[node][(h + rel) & 3] >= 0)
            {
                exits |= EXIT_BIT(rel);
                count++;
            }
        }

        if (count == 0)
        {
            /* Line ends at a block: front bumper. */
            if (verbose)
                printf("    front bumper at %s (%s)\n", label(node),
                       NAV_MODE == NAV_EXPLORE ? "dead end -> U-turn, backtrack" : "home -> stop");
            if (!NAV_ON_FRONT_BUMP())
            {
                stopped = 1;
                break;
            }
            h = (h + 2) & 3; /* U-turn */
            continue;
        }

        if (exits == EXIT_BIT(TURN_STRAIGHT))
            continue; /* plain line: the outriggers see nothing */

        {
            unsigned char mode = NAV_MODE;
            unsigned char t = NAV_ON_JUNCTION((unsigned char)exits);
            if (t == NAV_STOP)
            {
                printf("  %s: FAIL nav said stop\n", name);
                return 0;
            }
            if (verbose && count > 1)
                printf("    %-9s %-5s facing %c: %-8s -> %c\n", mode_name(mode), label(node),
                       NAMES[h], turn_name(t), NAMES[(h + t) & 3]);
            h = (h + t) & 3;
        }
    }

    if (!reached)
    {
        printf("  %s: FAIL never reached the destination\n", name);
        return 0;
    }
    if (!stopped || node != start)
    {
        printf("  %s: FAIL did not stop at the start (stopped at %s)\n", name, label(node));
        return 0;
    }
    if (home_len != expect_home)
    {
        printf("  %s: FAIL trip home took %d cells, expected %d\n", name, home_len, expect_home);
        return 0;
    }
    printf("  %s: OK (home in %d cells, %d junctions on record)\n", name, home_len, MAZE_COUNT);
    return 1;
}

/* Names for the handout maze's junctions */
static const char *handout_label(int n)
{
    static const int X[] = {3, 3, 3, 6, 6, 7, 7, 10, 0};
    static const int Y[] = {2, 3, 4, 4, 3, 3, 2, 2, 1};
    static const char *L[] = {"J1", "J2", "J3", "J4", "J5", "J5b", "J6", "DEST", "START"};
    int i;
    for (i = 0; i < 9; i++)
        if (id(X[i], Y[i]) == n)
            return L[i];
    return 0;
}

/* Check the turn formula against the handout's worked example. */
static int unit_tests(void)
{
    int ok = 1;
    /* J1: arrived East, went straight (East), dead end, back facing West.
       To go South (a right relative to the East arrival) is a LEFT turn. */
    if (NAV_TURN_FROM_RETURN(TURN_STRAIGHT, TURN_RIGHT) != TURN_LEFT)
        ok = 0, printf("  FAIL handout J1 example\n");
    /* Retrace mirrors turns: came via left -> leave by turning right. */
    if (NAV_TURN_FROM_RETURN(TURN_LEFT, TURN_BACK) != TURN_RIGHT)
        ok = 0, printf("  FAIL mirror left\n");
    if (NAV_TURN_FROM_RETURN(TURN_RIGHT, TURN_BACK) != TURN_LEFT)
        ok = 0, printf("  FAIL mirror right\n");
    if (NAV_NEXT_EXIT(EXIT_BIT(TURN_LEFT) | EXIT_BIT(TURN_RIGHT), EXIT_BIT(TURN_LEFT)) != TURN_RIGHT)
        ok = 0, printf("  FAIL next exit\n");
    if (ok)
        printf("  turn formula and exit order: OK\n");
    return ok;
}

int main(void)
{
    int ok = unit_tests();

    new_maze(8); path(0, 2, 1, 6); path(3, 2, 0, 2);
    ok &= run("left dead end, then straight", id(0, 2), id(6, 2), 6);

    new_maze(8); path(0, 2, 1, 6); path(3, 2, 0, 2);
    ok &= run("left branch is the goal", id(0, 2), id(3, 0), 5);

    new_maze(8); path(0, 1, 1, 5); path(3, 1, 2, 3);
    ok &= run("straight dead end, right to goal", id(0, 1), id(3, 4), 6);

    new_maze(9); path(0, 4, 1, 7); path(3, 4, 0, 3); path(3, 1, 1, 2); path(3, 1, 3, 2);
    ok &= run("nested dead ends", id(0, 4), id(7, 4), 7);

    new_maze(9); path(0, 5, 1, 2); path(2, 5, 0, 3); path(2, 2, 1, 4); path(4, 2, 0, 2); path(6, 2, 2, 3);
    ok &= run("corners + dead end after a corner", id(0, 5), id(6, 5), 12);

    new_maze(8); path(0, 3, 1, 3); path(3, 3, 0, 2); path(3, 3, 2, 3);
    ok &= run("T from the stem, left dead", id(0, 3), id(3, 6), 6);

    new_maze(10); path(0, 8, 1, 3); path(3, 8, 1, 2); path(5, 8, 2, 1); path(3, 8, 0, 4);
    path(3, 4, 3, 2); path(3, 4, 1, 3); path(6, 4, 0, 2); path(6, 4, 1, 2);
    ok &= run("three junctions on the solved path", id(0, 8), id(8, 4), 12);

    /* The project handout's figure 1 maze (S-turn drawn as two corners) */
    new_maze(11);
    labeler = handout_label;
    path(0, 1, 1, 2); path(2, 1, 2, 1); path(2, 2, 1, 1);  /* start East, S-turn, into J1 */
    path(3, 2, 1, 2);                                      /* J1 east -> block */
    path(3, 2, 2, 1); path(3, 3, 1, 2);                    /* J1 south -> J2; J2 east -> block */
    path(3, 3, 2, 1); path(3, 4, 3, 1); path(3, 4, 1, 3);  /* J2 south -> J3; J3 west block, east -> J4 */
    path(6, 4, 1, 2); path(6, 4, 0, 1);                    /* J4 east block, north -> J5 */
    path(6, 3, 0, 2); path(6, 3, 1, 1);                    /* J5 north block, east -> J5b */
    path(7, 3, 1, 2); path(7, 3, 0, 1);                    /* J5b east block, north -> J6 */
    path(7, 2, 0, 2); path(7, 2, 1, 3);                    /* J6 north block, east -> destination */
    verbose = 1;
    printf("  -- handout figure 1 maze --\n");
    ok &= run("handout maze", id(0, 1), id(10, 2), 15);

    printf(ok ? "ALL PASS\n" : "FAILURES\n");
    return !ok;
}
