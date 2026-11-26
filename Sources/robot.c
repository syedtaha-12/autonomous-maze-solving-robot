/*******************************************************************
 * robot.c - the robot's state machine and status display
 *
 * This is where the layers meet: it reads the guider, drives the
 * motors, watches the bumpers, and asks nav.c what to do at junctions.
 *
 * One state handler runs per pass of the main loop:
 *
 *   ALL_STOP --touch a bumper--> START --release--> FWD
 *
 *   FWD / BACKTRACK / RETRACE   (one handler, DRIVE_ST; the state shows
 *       which nav mode is active)  follow the line; on a junction ask
 *       nav which way to go; on a bumper ask nav what it means.
 *   LEFT_TRN / RIGHT_TRN   pivot until the bow sensor finds a line,
 *       then go back to driving.
 *   LEFT_ALIGN / RIGHT_ALIGN   one-pass nudges back onto the line.
 *
 * Junction detection is edge-triggered (the handout's "galloping
 * state" warning): an event fires once when an outrigger (B or D) sees
 * a line while the centre sensor C does too, and re-arms only after
 * both outriggers are clear again.
 *
 * Bumpers (PORTAD0, active low): front = 0x04, rear = 0x08.
 *******************************************************************/
#include <hidef.h>      /* common defines and macros */
#include "derivative.h" /* derivative-specific definitions */
#include "robot.h"
#include "nav.h"
#include "guider.h"
#include "motors.h"
#include "lcd.h"
#include "timing.h"

#define BUMP_FRONT 0x04
#define BUMP_REAR 0x08
#define BUMP_BOTH (BUMP_FRONT | BUMP_REAR)

/* Drive forward this long after a junction event so the wheels are over
   the crossing before deciding/pivoting. Retune on hardware. */
#define T_JUNCTION_CREEP 6000

/* Pivot blind for this long at the start of every turn/U-turn so the bow
   sensor leaves the current line before it starts looking for the next
   one. Retune on hardware. */
#define T_PIVOT_BLIND 6000

/* Back up this long before a U-turn. */
#define T_BACKUP 6000

unsigned char CRNT_STATE = ALL_STOP;

/* Junction events fire only when this is set (edge-triggered). */
static unsigned char SIDE_ARMED = 0;

/* ALL_STOP waits for both bumpers to be released before a touch can
   restart the robot (so stopping against a wall doesn't restart it). */
static unsigned char STOP_ARMED = 0;

/* LCD text. State names are padded to the same width so a shorter
   name fully overwrites a longer one. */
static const char msg1[] = "Battery volt ";
static const char msg2[] = "State";
static const char tab_start[] = "Start      ";
static const char tab_fwd[] = "Fwd        ";
static const char tab_all_stp[] = "AllStop    ";
static const char tab_left_turn[] = "LeftTurn   ";
static const char tab_right_turn[] = "RightTurn  ";
static const char tab_left_align[] = "LeftAlign  ";
static const char tab_right_align[] = "RightAlign ";
static const char tab_retrace[] = "Retrace    ";
static const char tab_backtrack[] = "Backtrack  ";

static const char *const tab[9] = {
    tab_start, tab_fwd, tab_all_stp, tab_left_turn,
    tab_right_turn, tab_left_align, tab_right_align, tab_retrace,
    tab_backtrack};

static const char HEADING_CHAR[4] = {'N', 'E', 'S', 'W'};

static void START_ST(void);
static void DRIVE_ST(void);
static void TURN_ST(void);
static void ALL_STOP_ST(void);
static unsigned char VISIBLE_EXITS(void);
static void EXECUTE_TURN(unsigned char turn);
static void START_UTURN(void);
static void RESUME_DRIVE(void);
static void STOP_ROBOT(void);

/*******************************************************************
 * State dispatcher - exactly one state handler per call.
 *******************************************************************/
void DISPATCHER(unsigned char state)
{
    switch (state)
    {
    case START:
        START_ST();
        break;
    case FWD:
    case BACKTRACK:
    case RETRACE:
        DRIVE_ST();
        break;
    case ALL_STOP:
        ALL_STOP_ST();
        break;
    case LEFT_TRN:
    case RIGHT_TRN:
        TURN_ST();
        break;
    case LEFT_ALIGN:
    case RIGHT_ALIGN:
        RESUME_DRIVE(); /* alignment nudges last one loop pass */
        break;
    default:
        break;
    }
}

/*******************************************************************
 * ALL_STOP: with both bumpers released, touching either one goes to
 * START.
 *******************************************************************/
static void ALL_STOP_ST(void)
{
    if ((PORTAD0 & BUMP_BOTH) == BUMP_BOTH)
    {
        STOP_ARMED = 1;
    }
    else if (STOP_ARMED)
    {
        CRNT_STATE = START;
    }
}

/*******************************************************************
 * START: wait for both bumpers to be released, then start a fresh
 * run with an empty maze record.
 *******************************************************************/
static void START_ST(void)
{
    if ((PORTAD0 & BUMP_BOTH) == BUMP_BOTH)
    {
        NAV_RESET();
        SIDE_ARMED = 0;
        RESUME_DRIVE();
    }
}

/*******************************************************************
 * DRIVE (FWD / BACKTRACK / RETRACE): line-following, junction
 * events, and bumper handling.
 *******************************************************************/
static void DRIVE_ST(void)
{
    unsigned char exits;
    unsigned char turn;

    if ((PORTAD0 & BUMP_FRONT) == 0)
    {
        if (NAV_ON_FRONT_BUMP())
            START_UTURN(); /* dead end: back to the last junction */
        else
            STOP_ROBOT(); /* home, or nothing left to try */
        return;
    }

    if (NAV_MODE == NAV_EXPLORE && (PORTAD0 & BUMP_REAR) == 0)
    {
        NAV_ON_DESTINATION(); /* operator: destination reached */
        START_UTURN();
        return;
    }

    if (!BOW_ON_LINE() && !MID_ON_LINE())
    {
        /* Drifted off the line: nudge back toward it using the line
           sensor. (High reading -> nudge right, otherwise left.) */
        if (LINE_HIGH())
        {
            INIT_RIGHT();
            CRNT_STATE = RIGHT_ALIGN;
        }
        else
        {
            INIT_LEFT();
            CRNT_STATE = LEFT_ALIGN;
        }
        return;
    }

    if (!PORT_ON_LINE() && !STBD_ON_LINE())
    {
        SIDE_ARMED = 1; /* outriggers clear: ready for the next junction */
        return;
    }

    if (!SIDE_ARMED)
        return; /* still crossing a junction I've already handled */
    if (!MID_ON_LINE())
        return; /* outrigger only (e.g. cutting a curve): not a junction */
    SIDE_ARMED = 0;

    /* Junction or corner. Creep over it, sample again, and combine:
       side exits seen in either sample, straight from the second one
       (the bow is past the crossing by then). */
    exits = (unsigned char)(VISIBLE_EXITS() & SIDE_EXITS);
    del_50us(T_JUNCTION_CREEP);
    SAMPLE_SENSORS();
    exits |= VISIBLE_EXITS();

    turn = NAV_ON_JUNCTION(exits);
    if (turn == NAV_STOP)
    {
        STOP_ROBOT();
        return;
    }
    EXECUTE_TURN(turn);
}

/*******************************************************************
 * LEFT_TRN / RIGHT_TRN: keep pivoting until the bow finds a line.
 *******************************************************************/
static void TURN_ST(void)
{
    if (BOW_ON_LINE())
        RESUME_DRIVE();
}

/* Exits visible from the current sensor readings, in nav's terms. */
static unsigned char VISIBLE_EXITS(void)
{
    unsigned char exits = 0;

    if (PORT_ON_LINE())
        exits |= EXIT_BIT(TURN_LEFT);
    if (BOW_ON_LINE())
        exits |= EXIT_BIT(TURN_STRAIGHT);
    if (STBD_ON_LINE())
        exits |= EXIT_BIT(TURN_RIGHT);
    return exits;
}

/* Start the relative turn nav chose at a junction/corner. */
static void EXECUTE_TURN(unsigned char turn)
{
    if (turn == TURN_LEFT)
    {
        INIT_LEFT();
        CRNT_STATE = LEFT_TRN;
        del_50us(T_PIVOT_BLIND);
    }
    else if (turn == TURN_RIGHT)
    {
        INIT_RIGHT();
        CRNT_STATE = RIGHT_TRN;
        del_50us(T_PIVOT_BLIND);
    }
    else
    {
        RESUME_DRIVE(); /* straight on (the nav mode may have changed) */
    }
}

/* Back up, pivot off the line, then let RIGHT_TRN pivot until the bow
   finds the line again (facing back the way I came). */
static void START_UTURN(void)
{
    SIDE_ARMED = 0;

    INIT_REV();
    del_50us(T_BACKUP);
    INIT_RIGHT();
    CRNT_STATE = RIGHT_TRN;
    del_50us(T_PIVOT_BLIND);
}

/* Drive forward in the state that matches nav's current mode. */
static void RESUME_DRIVE(void)
{
    if (NAV_MODE == NAV_BACKTRACK)
        CRNT_STATE = BACKTRACK;
    else if (NAV_MODE == NAV_RETRACE)
        CRNT_STATE = RETRACE;
    else
        CRNT_STATE = FWD;
    INIT_FWD();
}

static void STOP_ROBOT(void)
{
    INIT_STOP();
    STOP_ARMED = 0;
    CRNT_STATE = ALL_STOP;
}

/*******************************************************************
 * Display
 *
 *   row 1: "Battery volt " xx.x  (col 18) heading  (col 19) alive
 *   row 2: "State"  name (cols 7-17)       (col 19) junctions on record
 *******************************************************************/
void DISPLAY_INIT(void)
{
    clrLCD();
    putsLCD(msg1);
    cmd2LCD(0xC0); /* start of row 2 */
    putsLCD(msg2);
}

void UPDT_DISPL(void)
{
    unsigned int battery;

    battery = READ_BATTERY();
    battery = (unsigned int)(battery * 39) + 600; /* scale to 10 mV units */
    int2BCD(battery);
    BCD2ASC();

    cmd2LCD(0x8D); /* row 1, col 13: just after msg1 */
    putcLCD(TEN_THOUS);
    putcLCD(THOUSANDS);
    putcLCD('.');
    putcLCD(HUNDREDS);

    cmd2LCD(0x92); /* row 1, col 18: heading, then alive indicator */
    putcLCD((unsigned char)HEADING_CHAR[HEADING & 0x03]);
    putcLCD((unsigned char)((TOF_COUNTER & 0x08) ? '*' : ' '));

    cmd2LCD(0xC7); /* row 2, col 7: state name */
    putsLCD(tab[CRNT_STATE]);

    cmd2LCD(0xD3); /* row 2, col 19: junctions on record */
    putcLCD((unsigned char)HEX_TABLE[MAZE_COUNT & 0x0F]);
}
