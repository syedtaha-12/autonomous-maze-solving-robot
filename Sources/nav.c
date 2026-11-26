/*******************************************************************
 * nav.c - the maze-solving brain (pure logic, no hardware)
 *
 * The maze (project handout): every junction is an L or T with two
 * ways on; a wrong way ends at a block (front bumper). The operator
 * taps the rear bumper at the destination.
 *
 * The algorithm is a depth-first search:
 *
 *   EXPLORE   At a new junction, push a record {exits seen, exits
 *             tried, exit taken} and take the first exit in the order
 *             left, straight, right.
 *   dead end  U-turn and switch to BACKTRACK.
 *   BACKTRACK The first junction reached is always the newest record
 *             (I'm coming out of its branch). If it has an untried exit,
 *             take it and go back to EXPLORE. If not, pop it and keep
 *             backtracking - its entry leads to the junction before it.
 *   destination  U-turn and switch to RETRACE. Dead-end branches have
 *             been removed from the record by now, so it is the solved
 *             path. At each junction, newest first, leave by its entry.
 *
 * Directions are quarter turns clockwise: STRAIGHT 0, RIGHT 1, BACK 2,
 * LEFT 3 (and headings N0 E1 S2 W3), so turning is (dir + turn) & 3.
 * Exits are stored relative to the heading I first ARRIVED with.
 *
 * Coming back into a junction along exit `c` (I'm facing c + 2), to
 * leave by exit `t` I turn t - (c + 2) = (t - c + 2) & 3. With t = BACK
 * (the entry) that is just -c: a left becomes a right, and so on.
 *******************************************************************/
#include "nav.h"

unsigned char NAV_MODE = NAV_EXPLORE;
unsigned char HEADING = HEAD_EAST; /* the handout: start facing East */
unsigned char MAZE_COUNT = 0;
unsigned char RETRACE_REMAINING = 0;

unsigned char MAZE_EXITS[MAX_INTERSECTIONS];
unsigned char MAZE_TRIED[MAX_INTERSECTIONS];
unsigned char MAZE_CHOICE[MAX_INTERSECTIONS];
unsigned char MAZE_SOLUTION[MAX_INTERSECTIONS];

void NAV_RESET(void)
{
    NAV_MODE = NAV_EXPLORE;
    HEADING = HEAD_EAST;
    MAZE_COUNT = 0;
    RETRACE_REMAINING = 0;
}

/* How many exits are in the set. */
unsigned char NAV_COUNT_EXITS(unsigned char exits)
{
    unsigned char n = 0;

    if (exits & EXIT_BIT(TURN_LEFT))
        n++;
    if (exits & EXIT_BIT(TURN_STRAIGHT))
        n++;
    if (exits & EXIT_BIT(TURN_RIGHT))
        n++;
    return n;
}

/* First exit in `exits` not yet in `tried`, in the order left, straight,
   right. TURN_BACK if every exit has been tried. */
unsigned char NAV_NEXT_EXIT(unsigned char exits, unsigned char tried)
{
    unsigned char left = (unsigned char)(exits & (unsigned char)~tried);

    if (left & EXIT_BIT(TURN_LEFT))
        return TURN_LEFT;
    if (left & EXIT_BIT(TURN_STRAIGHT))
        return TURN_STRAIGHT;
    if (left & EXIT_BIT(TURN_RIGHT))
        return TURN_RIGHT;
    return TURN_BACK;
}

/* Coming back into a junction along exit `came_from`, the relative turn
   that leaves by exit `target` (TURN_BACK = the junction's entry). */
unsigned char NAV_TURN_FROM_RETURN(unsigned char came_from, unsigned char target)
{
    return (unsigned char)((target + TURN_BACK + 4 - came_from) & 0x03);
}

/* Called once per junction/corner event with the exits the sensors see,
   relative to the current heading. */
unsigned char NAV_ON_JUNCTION(unsigned char exits)
{
    unsigned char idx;
    unsigned char next;
    unsigned char turn;

    if (NAV_COUNT_EXITS(exits) < 2)
    {
        /* A corner (one way on): follow it, don't record it. */
        if (exits & EXIT_BIT(TURN_LEFT))
            turn = TURN_LEFT;
        else if (exits & EXIT_BIT(TURN_RIGHT))
            turn = TURN_RIGHT;
        else
            turn = TURN_STRAIGHT;
    }
    else if (NAV_MODE == NAV_EXPLORE)
    {
        /* New junction: record it and take the first exit. */
        if (MAZE_COUNT >= MAX_INTERSECTIONS)
            return NAV_STOP; /* out of memory - stop rather than guess */

        turn = NAV_NEXT_EXIT(exits, 0);
        MAZE_EXITS[MAZE_COUNT] = exits;
        MAZE_TRIED[MAZE_COUNT] = EXIT_BIT(turn);
        MAZE_CHOICE[MAZE_COUNT] = turn;
        MAZE_SOLUTION[MAZE_COUNT] = (unsigned char)((HEADING + turn) & 0x03);
        MAZE_COUNT++;
    }
    else if (NAV_MODE == NAV_BACKTRACK)
    {
        if (MAZE_COUNT == 0)
        {
            turn = TURN_STRAIGHT; /* no record left; shouldn't see one */
        }
        else
        {
            /* Back at the newest junction, coming out of the dead branch. */
            idx = (unsigned char)(MAZE_COUNT - 1);
            next = NAV_NEXT_EXIT(MAZE_EXITS[idx], MAZE_TRIED[idx]);

            if (next != TURN_BACK)
            {
                /* Try the next exit and go back to exploring. */
                turn = NAV_TURN_FROM_RETURN(MAZE_CHOICE[idx], next);
                MAZE_TRIED[idx] |= EXIT_BIT(next);
                MAZE_CHOICE[idx] = next;
                MAZE_SOLUTION[idx] = (unsigned char)((HEADING + turn) & 0x03);
                NAV_MODE = NAV_EXPLORE;
            }
            else
            {
                /* Every exit here dead-ends: forget this junction and keep
                   backing out toward the one before it. */
                turn = NAV_TURN_FROM_RETURN(MAZE_CHOICE[idx], TURN_BACK);
                MAZE_COUNT = idx;
            }
        }
    }
    else
    {
        /* RETRACE: replay junctions newest-first, leaving each by its entry. */
        if (RETRACE_REMAINING == 0)
        {
            turn = TURN_STRAIGHT; /* no record left; shouldn't see one */
        }
        else
        {
            RETRACE_REMAINING--;
            turn = NAV_TURN_FROM_RETURN(MAZE_CHOICE[RETRACE_REMAINING], TURN_BACK);
        }
    }

    HEADING = (unsigned char)((HEADING + turn) & 0x03);
    return turn;
}

unsigned char NAV_ON_FRONT_BUMP(void)
{
    if (NAV_MODE == NAV_EXPLORE && MAZE_COUNT > 0)
    {
        /* Dead end: go back to the last junction and try another exit. */
        NAV_MODE = NAV_BACKTRACK;
        HEADING = (unsigned char)((HEADING + TURN_BACK) & 0x03);
        return 1;
    }

    /* RETRACE: back home. BACKTRACK: back at the start with every
       branch tried. EXPLORE with no junctions yet: nothing to go back to. */
    return 0;
}

void NAV_ON_DESTINATION(void)
{
    RETRACE_REMAINING = MAZE_COUNT;
    NAV_MODE = NAV_RETRACE;
    HEADING = (unsigned char)((HEADING + TURN_BACK) & 0x03);
}
