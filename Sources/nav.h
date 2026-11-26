/*******************************************************************
 * nav.h - the maze-solving brain (pure logic, no hardware)
 *
 * Layer 4 (no dependencies). See nav.c. Because it never touches a
 * register, nav.c also compiles on a PC - tests/nav_sim.c runs it
 * through simulated mazes.
 *******************************************************************/
#ifndef NAV_H
#define NAV_H

/* Relative turns / junction exits, in clockwise quarter turns */
#define TURN_STRAIGHT 0
#define TURN_RIGHT 1
#define TURN_BACK 2
#define TURN_LEFT 3
#define NAV_STOP 0xFF /* NAV_ON_JUNCTION's "stop the robot" answer */

/* A set of exits is a bit mask: bit t set = exit t exists */
#define EXIT_BIT(t) ((unsigned char)(1u << (t)))
#define SIDE_EXITS (EXIT_BIT(TURN_LEFT) | EXIT_BIT(TURN_RIGHT))

/* Compass headings, same clockwise convention: heading + turn, mod 4 */
#define HEAD_NORTH 0
#define HEAD_EAST 1
#define HEAD_SOUTH 2
#define HEAD_WEST 3

/* What the robot is doing on the maze */
#define NAV_EXPLORE 0   /* driving forward, choosing new branches */
#define NAV_BACKTRACK 1 /* returning from a dead end to the last junction */
#define NAV_RETRACE 2   /* destination found, driving the solved path home */

#define MAX_INTERSECTIONS 16

extern unsigned char NAV_MODE;
extern unsigned char HEADING;
extern unsigned char MAZE_COUNT;
extern unsigned char RETRACE_REMAINING;

extern unsigned char MAZE_EXITS[MAX_INTERSECTIONS];    /* exits seen on arrival */
extern unsigned char MAZE_TRIED[MAX_INTERSECTIONS];    /* exits already taken */
extern unsigned char MAZE_CHOICE[MAX_INTERSECTIONS];   /* exit currently taken (TURN_*) */
extern unsigned char MAZE_SOLUTION[MAX_INTERSECTIONS]; /* compass heading taken (HEAD_*) */

/* Start a fresh run: empty record, exploring, facing East. */
void NAV_RESET(void);

/* A junction or corner with these exits: which way do I turn?
   Returns TURN_* (and updates HEADING) or NAV_STOP. */
unsigned char NAV_ON_JUNCTION(unsigned char exits);

/* Front bumper hit. Returns 1 = do a U-turn and carry on,
   0 = stop (home, or nothing left to try). */
unsigned char NAV_ON_FRONT_BUMP(void);

/* Rear bumper while exploring: destination. Caller does the U-turn. */
void NAV_ON_DESTINATION(void);

/* Helpers (exposed so they can be tested on their own) */
unsigned char NAV_COUNT_EXITS(unsigned char exits);
unsigned char NAV_NEXT_EXIT(unsigned char exits, unsigned char tried);
unsigned char NAV_TURN_FROM_RETURN(unsigned char came_from, unsigned char target);

#endif
