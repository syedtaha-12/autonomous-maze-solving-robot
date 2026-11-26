/*******************************************************************
 * Autonomous Maze-Solving Robot (MC9S12C32)
 *
 * My firmware for the COE538 Robot Guidance Challenge: the eebot
 * line-follows a maze track, explores unknown branches, backtracks out
 * of dead ends, and retraces the learned path home once the operator
 * marks the forward destination.
 *
 * The maze (project handout, figure 1): start facing East, an S-turn,
 * then a chain of L/T junctions. Every junction has exactly two ways on;
 * the wrong one ends at an obstacle block (front bumper). The forward
 * destination is the end of a line with no block - the operator taps
 * the rear bumper there. The start area is a box, so on the way home the
 * front bumper hits its back wall.
 *
 * Design notes:
 *
 *  - DISPATCHER is a plain switch: exactly one state handler runs
 *    per call. FWD, BACKTRACK and RETRACE all share one line-following
 *    handler (DRIVE_ST); the state number doubles as the driving mode.
 *
 *  - Guider (guider handout): A = bow, B = port, C = mid, D = starboard
 *    absolute sensors; E-F = differential line sensor. B, C and D sit on
 *    one row across the robot with A ahead of them. Readings rise as a
 *    sensor gets darker, so with a dark line a reading at or above
 *    (BASE - VARIANCE) means that sensor sees the line. All of those
 *    tests go through SEES_LINE(), which compares as 16-bit integers so
 *    a very low or very high reading can never wrap around.
 *
 *  - Bumpers (PORTAD0, active low): front = 0x04, rear = 0x08.
 *    Touching either one starts the robot. Front bumper while exploring
 *    = dead end; while retracing = home. Rear bumper while exploring =
 *    operator says "destination reached".
 *
 *  - LCD (20x2): row 1 = battery voltage, heading letter (N/E/S/W) and
 *    a blinking alive indicator; row 2 = state name and the number of
 *    junctions on record.
 *
 *  - UPDT_DISPL looks up the current state's display name from
 *    `tab`, an array of string pointers indexed by state number.
 *
 *  - openADC() and initAD() are both called from main() and both
 *    write ATDCTL2/3/4 - initAD() runs second, so its settings are
 *    what actually take effect. Left as-is (harmless, just redundant).
 *
 *  - DISPLAY_SENSORS/BIN2ASC/TOP_LINE/BOT_LINE build a debug readout
 *    of the raw sensor values; I can call DISPLAY_SENSORS() from
 *    main()'s loop instead of/alongside UPDT_DISPL() when tuning.
 *
 *  - del_50us() is a simple busy-wait delay, not a cycle-accurate
 *    timing loop.
 *
 * Navigation manager (depth-first search over the junctions):
 *
 *  Directions are clockwise quarter turns: STRAIGHT 0, RIGHT 1,
 *  BACK 2, LEFT 3 - the same convention as HEADING (N0 E1 S2 W3), so
 *  turning is just (heading + turn) & 3.
 *
 *   - Junction detection is edge-triggered (the handout's "galloping
 *     state" warning): an event fires once when an outrigger (B or D)
 *     sees a line while the centre sensor C is also on the line, and
 *     re-arms only after both outriggers are clear again. On an event the robot
 *     creeps forward over the crossing, samples again, and builds the
 *     set of exits it can take (left / straight / right).
 *   - One exit = a corner: just follow it, nothing is recorded.
 *     Two or more = a junction.
 *   - FWD (exploring): at a new junction I push a record {exits seen,
 *     exits tried, exit taken} and take the first exit in the order
 *     left, straight, right. MAZE_SOLUTION[] keeps the compass heading
 *     I left each junction by - the handout's "Maze Solution" list.
 *   - Front bumper while exploring = dead end: U-turn and switch to
 *     BACKTRACK. The first junction I reach is always the top record
 *     (I came out of its branch). If it still has an untried exit I
 *     take it and go back to FWD; if not, I pop it and keep
 *     backtracking toward its entry, which leads to the junction
 *     below it. This handles dead ends nested at any depth.
 *   - Rear bumper while exploring = destination: U-turn and switch to
 *     RETRACE. The record now holds only the junctions on the solved
 *     path (dead-end branches were popped or replaced), so at each
 *     junction, newest first, I take the exit back toward its entry.
 *   - Coming back into a junction along exit `c`, the turn needed to
 *     leave by exit `t` is (t - c + 2) & 3 (NAV_TURN_FROM_RETURN).
 *     For retracing (t = BACK) that is just the mirror of `c`.
 *   - U-turns pivot blind for a short time to get the bow off the
 *     line, then keep pivoting until the bow finds the line again,
 *     instead of relying on one fixed 180-degree delay.
 *******************************************************************/
#include <hidef.h>      /* common defines and macros */
#include "derivative.h" /* derivative-specific definitions */

/* LCD equates */
#define CLEAR_HOME 0x01 /* clear the display and home the cursor */
#define CURSOR_OFF 0x0C /* display on, cursor off */
#define SHIFT_OFF 0x06  /* address increments, no character shift */
#define LCD_SEC_LINE 64 /* starting addr. of 2nd line of LCD */

#define LCD_CNTR PTJ  /* LCD Control Register: E = PJ7, RS = PJ6 */
#define LCD_DAT PORTB /* LCD Data Register: D7 = PB7, ..., D0 = PB0 */
#define LCD_E 0x80
#define LCD_RS 0x40

#define DEL_50US_INNER_COUNT 300

/* Bumper bits on PORTAD0 (active low) */
#define BUMP_FRONT 0x04
#define BUMP_REAR 0x08
#define BUMP_BOTH (BUMP_FRONT | BUMP_REAR)

/* Drive forward this long after a junction event so the wheels are over
   the crossing before deciding/pivoting (my old branch-commit delay). */
#define T_JUNCTION_CREEP 6000

/* Pivot blind for this long at the start of every turn/U-turn so the bow
   sensor leaves the current line before it starts looking for the next
   one. Retune on hardware. */
#define T_PIVOT_BLIND 6000

/* Back up this long before a U-turn. */
#define T_BACKUP 6000

/* Robot states */
#define START 0
#define FWD 1
#define ALL_STOP 2
#define LEFT_TRN 3
#define RIGHT_TRN 4
#define LEFT_ALIGN 5
#define RIGHT_ALIGN 6
#define RETRACE 7
#define BACKTRACK 8

/* Compass heading - telemetry only, starts facing East per the spec.
   Turning right advances it, turning left goes back, mod 4. */
#define HEAD_NORTH 0
#define HEAD_EAST 1
#define HEAD_SOUTH 2
#define HEAD_WEST 3

/* Relative turns / junction exits, in clockwise quarter turns */
#define TURN_STRAIGHT 0
#define TURN_RIGHT 1
#define TURN_BACK 2
#define TURN_LEFT 3
#define NAV_STOP 0xFF /* NAV_ON_JUNCTION: stop the robot */

#define EXIT_BIT(t) ((unsigned char)(1u << (t)))
#define SIDE_EXITS (EXIT_BIT(TURN_LEFT) | EXIT_BIT(TURN_RIGHT))

#define MAX_INTERSECTIONS 16

#define LINE_LEN 20

/* variables */

/* Baseline sensor readings and their allowed variance, established
   by testing against the actual guide track / robot. */
unsigned char BASE_LINE = 0x9D;
unsigned char BASE_BOW = 0xCA;
unsigned char BASE_MID = 0xCA;
unsigned char BASE_PORT = 0xCC;
unsigned char BASE_STBD = 0xCC;

unsigned char LINE_VARIANCE = 0x18;
unsigned char BOW_VARIANCE = 0x30;
unsigned char PORT_VARIANCE = 0x20;
unsigned char MID_VARIANCE = 0x20;
unsigned char STARBOARD_VARIANCE = 0x15;

char TOP_LINE[LINE_LEN + 1];
char BOT_LINE[LINE_LEN + 1];
const char CLEAR_LINE[LINE_LEN + 1] = "                    ";

/* Guider sensor readings, initialized to my test values */
unsigned char SENSOR_LINE = 0x01;
unsigned char SENSOR_BOW = 0x23;
unsigned char SENSOR_PORT = 0x45;
unsigned char SENSOR_MID = 0x67;
unsigned char SENSOR_STBD = 0x89;
unsigned char SENSOR_NUM;

/* Counts timer overflows; not used for navigation yet, but available
   for replacing the busy-wait delays with real timing. */
volatile unsigned char TOF_COUNTER = 0;
unsigned char CRNT_STATE = ALL_STOP;
unsigned char TEN_THOUS;
unsigned char THOUSANDS;
unsigned char HUNDREDS;
unsigned char TENS;
unsigned char UNITS;

/* Navigation manager - see the file header for the design. */
unsigned char HEADING = HEAD_EAST;
unsigned char DRIVE_MODE = FWD; /* FWD, BACKTRACK or RETRACE */

unsigned char MAZE_EXITS[MAX_INTERSECTIONS];  /* EXIT_BITs seen on arrival */
unsigned char MAZE_TRIED[MAX_INTERSECTIONS];  /* EXIT_BITs already taken */
unsigned char MAZE_CHOICE[MAX_INTERSECTIONS]; /* exit currently taken (TURN_*) */
unsigned char MAZE_SOLUTION[MAX_INTERSECTIONS]; /* compass heading taken (HEAD_*) */
unsigned char MAZE_COUNT = 0;                 /* junctions on record */

/* How many recorded junctions are left to replay while retracing. */
unsigned char RETRACE_REMAINING = 0;

/* Junction events fire only when this is set; it is set again once
   both side sensors are clear (edge-triggered detection). */
unsigned char SIDE_ARMED = 0;

/* ALL_STOP waits for the front bumper to be released before a press
   can restart the robot (so stopping against a wall doesn't restart). */
unsigned char STOP_ARMED = 0;

const char HEADING_CHAR[4] = {'N', 'E', 'S', 'W'};

const char HEX_TABLE[16] = {
    '0', '1', '2', '3', '4', '5', '6', '7',
    '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'};

/* messages - state names are padded to the same width so a shorter
   name fully overwrites a longer one on the LCD */
const char msg1[] = "Battery volt ";
const char msg2[] = "State";
const char tab_start[] = "Start      ";
const char tab_fwd[] = "Fwd        ";
const char tab_all_stp[] = "AllStop    ";
const char tab_left_turn[] = "LeftTurn   ";
const char tab_right_turn[] = "RightTurn  ";
const char tab_left_align[] = "LeftAlign  ";
const char tab_right_align[] = "RightAlign ";
const char tab_retrace[] = "Retrace    ";
const char tab_backtrack[] = "Backtrack  ";

const char *const tab[9] = {
    tab_start, tab_fwd, tab_all_stp, tab_left_turn,
    tab_right_turn, tab_left_align, tab_right_align, tab_retrace,
    tab_backtrack};

/* prototypes */
void DISPATCHER(unsigned char state);
void START_ST(void);
void DRIVE_ST(void);
void LEFT(void);
void RIGHT(void);
void ALIGN_DONE(void);
void ALL_STOP_ST(void);

unsigned char SEES_LINE(unsigned char reading, unsigned char variance, unsigned char base);
unsigned char VISIBLE_EXITS(void);

void NAV_RESET(void);
unsigned char NAV_COUNT_EXITS(unsigned char exits);
unsigned char NAV_NEXT_EXIT(unsigned char exits, unsigned char tried);
unsigned char NAV_TURN_FROM_RETURN(unsigned char came_from, unsigned char target);
unsigned char NAV_ON_JUNCTION(unsigned char exits);
void NAV_ON_FRONT_BUMP(void);
void NAV_ON_DESTINATION(void);
void EXECUTE_TURN(unsigned char turn);
void START_UTURN(void);
void RESUME_DRIVE(void);
void STOP_ROBOT(void);

void INIT_RIGHT(void);
void INIT_LEFT(void);
void INIT_FWD(void);
void INIT_REV(void);
void INIT_STOP(void);

void INIT(void);
void openADC(void);
void STRCPY(const char *src, char *dst);
void CLR_LCD_BUF(void);
void G_LEDS_ON(void);
void G_LEDS_OFF(void);
void SAMPLE_SENSORS(void);
void READ_SENSORS(void);
void SELECT_SENSOR(unsigned char sensor_num);
void DISPLAY_SENSORS(void);

void initLCD(void);
void clrLCD(void);
void del_50us(unsigned int n);
void cmd2LCD(unsigned char cmd);
void putsLCD(const char *s);
void putcLCD(unsigned char c);
void dataMov(unsigned char b);
void initAD(void);
void LCD_POS_CRSR(unsigned char addr);

void int2BCD(unsigned int val);
void BCD2ASC(void);
void BIN2ASC(unsigned char val, char *hi, char *lo);

void ENABLE_TOF(void);
void UPDT_DISPL(void);

/*******************************************************************
 * Entry point
 *******************************************************************/
void main(void)
{
    EnableInterrupts; /* CLI */

    INIT();
    openADC();
    initLCD();
    CLR_LCD_BUF();

    DDRA |= 0x03; /* PA0 = port motor dir, PA1 = starboard motor dir */
    DDRT |= 0x30; /* STAR_SPEED, PORT_SPEED */

    initAD(); /* final ADC config (overrides openADC's) */
    initLCD();
    clrLCD();

    putsLCD(msg1);

    cmd2LCD(0xC0);
    putsLCD(msg2);

    ENABLE_TOF();

    for (;;)
    {
        SAMPLE_SENSORS();
        UPDT_DISPL();
        DISPATCHER(CRNT_STATE);
    }
}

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
        LEFT();
        break;
    case RIGHT_TRN:
        RIGHT();
        break;
    case LEFT_ALIGN:
    case RIGHT_ALIGN:
        ALIGN_DONE();
        break;
    default:
        break;
    }
}

/*******************************************************************
 * START: wait for both bumpers to be released, then start a fresh
 * run with an empty maze record.
 *******************************************************************/
void START_ST(void)
{
    if ((PORTAD0 & BUMP_BOTH) == BUMP_BOTH)
    {
        NAV_RESET();
        DRIVE_MODE = FWD;
        RESUME_DRIVE();
    }
}

/*******************************************************************
 * Sensor helpers
 *******************************************************************/

/* 1 if `reading` is within `variance` of (or above) `base`. Compared as
   16-bit so no reading can wrap around. */
unsigned char SEES_LINE(unsigned char reading, unsigned char variance, unsigned char base)
{
    return (unsigned char)((unsigned int)reading + variance >= base);
}

#define BOW_ON_LINE() SEES_LINE(SENSOR_BOW, BOW_VARIANCE, BASE_BOW)
#define MID_ON_LINE() SEES_LINE(SENSOR_MID, MID_VARIANCE, BASE_MID)
#define PORT_ON_LINE() SEES_LINE(SENSOR_PORT, PORT_VARIANCE, BASE_PORT)
#define STBD_ON_LINE() SEES_LINE(SENSOR_STBD, STARBOARD_VARIANCE, BASE_STBD)
#define LINE_HIGH() SEES_LINE(SENSOR_LINE, LINE_VARIANCE, BASE_LINE)

/* Exits visible from the current sensor readings, relative to the
   robot's heading. */
unsigned char VISIBLE_EXITS(void)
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

/*******************************************************************
 * DRIVE state (FWD / BACKTRACK / RETRACE): line-following, junction
 * events, and bumper handling. CRNT_STATE is the driving mode.
 *******************************************************************/
void DRIVE_ST(void)
{
    unsigned char exits;
    unsigned char turn;

    if ((PORTAD0 & BUMP_FRONT) == 0)
    {
        NAV_ON_FRONT_BUMP();
        return;
    }

    if (DRIVE_MODE == FWD && (PORTAD0 & BUMP_REAR) == 0)
    {
        NAV_ON_DESTINATION();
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
 * Pivot states: keep turning until the bow sensor finds a line.
 *******************************************************************/
void LEFT(void)
{
    if (BOW_ON_LINE())
        RESUME_DRIVE();
}

void RIGHT(void)
{
    if (BOW_ON_LINE())
        RESUME_DRIVE();
}

/* Alignment nudges last one control-loop pass. */
void ALIGN_DONE(void)
{
    RESUME_DRIVE();
}

/*******************************************************************
 * ALL_STOP: with both bumpers released, touching either one goes to
 * START (so stopping against a wall doesn't restart the robot).
 *******************************************************************/
void ALL_STOP_ST(void)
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
 * Navigation manager: junction memory, depth-first backtracking, and
 * retracing the learned path home. See the file header for the design.
 *******************************************************************/

void NAV_RESET(void)
{
    MAZE_COUNT = 0;
    RETRACE_REMAINING = 0;
    HEADING = HEAD_EAST;
    SIDE_ARMED = 0;
}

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

/* Arriving back into a junction along exit `came_from` (facing out of
   it), the relative turn that leaves by exit `target`. Both are
   relative to the original arrival heading; TURN_BACK = its entry. */
unsigned char NAV_TURN_FROM_RETURN(unsigned char came_from, unsigned char target)
{
    return (unsigned char)((target + TURN_BACK + 4 - came_from) & 0x03);
}

/* Called once per junction/corner event with the exits visible.
   Returns the relative turn to make, or NAV_STOP. */
unsigned char NAV_ON_JUNCTION(unsigned char exits)
{
    unsigned char idx;
    unsigned char came_from;
    unsigned char next;
    unsigned char turn;

    if (NAV_COUNT_EXITS(exits) < 2)
    {
        /* A corner (one way on): follow it, don't record it. */
        if (exits & EXIT_BIT(TURN_LEFT))
            return TURN_LEFT;
        if (exits & EXIT_BIT(TURN_RIGHT))
            return TURN_RIGHT;
        return TURN_STRAIGHT;
    }

    if (DRIVE_MODE == FWD)
    {
        /* New junction: record it and take the first exit. */
        if (MAZE_COUNT >= MAX_INTERSECTIONS)
            return NAV_STOP; /* out of memory - stop rather than guess */

        next = NAV_NEXT_EXIT(exits, 0);
        MAZE_EXITS[MAZE_COUNT] = exits;
        MAZE_TRIED[MAZE_COUNT] = EXIT_BIT(next);
        MAZE_CHOICE[MAZE_COUNT] = next;
        MAZE_SOLUTION[MAZE_COUNT] = (unsigned char)((HEADING + next) & 0x03);
        MAZE_COUNT++;
        return next;
    }

    if (DRIVE_MODE == BACKTRACK)
    {
        if (MAZE_COUNT == 0)
            return TURN_STRAIGHT; /* no record left; shouldn't see one */

        /* Back at the top junction, coming out of the dead branch. */
        idx = (unsigned char)(MAZE_COUNT - 1);
        came_from = MAZE_CHOICE[idx];
        next = NAV_NEXT_EXIT(MAZE_EXITS[idx], MAZE_TRIED[idx]);

        if (next != TURN_BACK)
        {
            turn = NAV_TURN_FROM_RETURN(came_from, next);
            MAZE_TRIED[idx] |= EXIT_BIT(next);
            MAZE_CHOICE[idx] = next;
            MAZE_SOLUTION[idx] = (unsigned char)((HEADING + turn) & 0x03);
            DRIVE_MODE = FWD; /* exploring again */
            return turn;
        }

        /* Every exit here dead-ends: forget this junction and keep
           backing out toward the one before it. */
        MAZE_COUNT = idx;
        return NAV_TURN_FROM_RETURN(came_from, TURN_BACK);
    }

    /* RETRACE: replay junctions newest-first, leaving each by its entry. */
    if (RETRACE_REMAINING == 0)
        return TURN_STRAIGHT; /* no record left; shouldn't see one */
    RETRACE_REMAINING--;
    return NAV_TURN_FROM_RETURN(MAZE_CHOICE[RETRACE_REMAINING], TURN_BACK);
}

/* Front bumper while driving. */
void NAV_ON_FRONT_BUMP(void)
{
    if (DRIVE_MODE == FWD && MAZE_COUNT > 0)
    {
        /* Dead end: go back to the last junction and try another exit. */
        DRIVE_MODE = BACKTRACK;
        START_UTURN();
        return;
    }

    /* RETRACE: back home. BACKTRACK: back at the start with every
       branch tried. FWD with no junctions yet: nothing to go back to. */
    STOP_ROBOT();
}

/* Rear bumper while exploring: destination reached, retrace home. */
void NAV_ON_DESTINATION(void)
{
    RETRACE_REMAINING = MAZE_COUNT;
    DRIVE_MODE = RETRACE;
    START_UTURN();
}

/* Start a relative turn decided at a junction/corner. */
void EXECUTE_TURN(unsigned char turn)
{
    HEADING = (unsigned char)((HEADING + turn) & 0x03);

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
        RESUME_DRIVE(); /* straight on (DRIVE_MODE may have changed) */
    }
}

/* Back up, pivot off the line, then let RIGHT_TRN pivot until the bow
   finds the line again (facing back the way I came). */
void START_UTURN(void)
{
    HEADING = (unsigned char)((HEADING + TURN_BACK) & 0x03);
    SIDE_ARMED = 0;

    INIT_REV();
    del_50us(T_BACKUP);
    INIT_RIGHT();
    CRNT_STATE = RIGHT_TRN;
    del_50us(T_PIVOT_BLIND);
}

/* Drive forward in the current driving mode. */
void RESUME_DRIVE(void)
{
    CRNT_STATE = DRIVE_MODE;
    INIT_FWD();
}

void STOP_ROBOT(void)
{
    INIT_STOP();
    STOP_ARMED = 0;
    CRNT_STATE = ALL_STOP;
}

/*******************************************************************
 * Motor subroutines
 *******************************************************************/
/* PORTA bit 0 = port motor, bit 1 = starboard motor; 0 = forward. */
void INIT_RIGHT(void)
{
    PORTA |= 0x02;                 /* starboard reverse */
    PORTA &= (unsigned char)~0x01; /* port forward -> pivot clockwise */
}

void INIT_LEFT(void)
{
    PORTA |= 0x01;                 /* port reverse */
    PORTA &= (unsigned char)~0x02; /* starboard forward -> pivot anticlockwise */
}

void INIT_FWD(void)
{
    PORTA &= (unsigned char)~0x03; /* FWD direction, both motors */
    PTT |= 0x30;                   /* drive motors on */
}

void INIT_REV(void)
{
    PORTA |= 0x03; /* REV direction, both motors */
    PTT |= 0x30;   /* drive motors on */
}

void INIT_STOP(void)
{
    PTT &= (unsigned char)~0x30; /* drive motors off */
}

/*******************************************************************
 * Initialize sensors/ports: PORTAD input, PORTA/PORTB/PORTJ(7:6) out
 *******************************************************************/
void INIT(void)
{
    DDRAD = 0x00; /* PORTAD all input */
    DDRA |= 0xFF;
    DDRB |= 0xFF;
    DDRJ |= 0xC0;
}

/*******************************************************************
 * Initialize ADC (first pass - see initAD() for the config that
 * actually ends up in effect).
 *******************************************************************/
void openADC(void)
{
    ATDCTL2 = 0x80; /* turn on ADC */
    del_50us(1);    /* wait for ADC to be ready */
    ATDCTL3 = 0x20; /* 4 conversions on channel AN1 */
    ATDCTL4 = 0x97; /* 8-bit resolution, prescaler=48 */
}

/*******************************************************************
 * Copies a null-terminated string, including the null.
 *******************************************************************/
void STRCPY(const char *src, char *dst)
{
    for (;;)
    {
        *dst = *src;
        if (*dst == '\0')
            break;
        src++;
        dst++;
    }
}

/*******************************************************************
 * Fill the LCD display buffers with spaces, ready to build a
 * new display buffer.
 *******************************************************************/
void CLR_LCD_BUF(void)
{
    STRCPY(CLEAR_LINE, TOP_LINE);
    STRCPY(CLEAR_LINE, BOT_LINE);
}

/*******************************************************************
 * Guider LEDs ON/OFF: readings correspond to "illuminated" vs
 * "ambient lighting" when read with the LEDs off.
 *******************************************************************/
void G_LEDS_ON(void)
{
    PORTA |= 0x20;
}

void G_LEDS_OFF(void)
{
    PORTA &= (unsigned char)~0x20;
}

/* One full illuminated sensor sample. */
void SAMPLE_SENSORS(void)
{
    G_LEDS_ON();
    READ_SENSORS();
    G_LEDS_OFF();
}

/*******************************************************************
 * Read all 5 guider sensors (line, bow, port, mid, starboard) in
 * turn, selecting each on the analog mux before converting.
 *******************************************************************/
void READ_SENSORS(void)
{
    static unsigned char *const sensor_reg[5] = {
        &SENSOR_LINE, &SENSOR_BOW, &SENSOR_PORT, &SENSOR_MID, &SENSOR_STBD};
    unsigned char i;

    for (i = 0; i < 5; i++)
    {
        SENSOR_NUM = i;
        SELECT_SENSOR(i);
        del_50us(400); /* let the sensor stabilize */

        ATDCTL5 = 0x81; /* start A/D conversion sequence on AN1 */
        while ((ATDSTAT0 & 0x80) == 0)
        {
            /* wait for conversion to complete */
        }

        /* initAD() sets 8 conversions per sequence, all on AN1; average
           the first 4 (ATDDR0L..ATDDR3L) to reduce noise. */
        *sensor_reg[i] = (unsigned char)(((unsigned int)ATDDR0L + ATDDR1L + ATDDR2L + ATDDR3L) / 4);
    }
}

/*******************************************************************
 * Select which sensor's signal is routed to the ADC input, via the
 * analog mux select bits on PORTA (bits 2-4).
 *******************************************************************/
void SELECT_SENSOR(unsigned char sensor_num)
{
    unsigned char temp = (unsigned char)(PORTA & 0xE3);
    unsigned char sel = (unsigned char)((sensor_num << 2) & 0x1C);
    PORTA = (unsigned char)(sel | temp);
}

/*******************************************************************
 * Debug readout of the raw sensor values on the LCD. I don't call
 * it from main()'s loop by default - I can call it instead of/
 * alongside UPDT_DISPL() if I want the sensor readout my project
 * write-up recommends.
 *******************************************************************/
void DISPLAY_SENSORS(void)
{
    BIN2ASC(SENSOR_BOW, &TOP_LINE[3], &TOP_LINE[4]);
    BIN2ASC(SENSOR_PORT, &BOT_LINE[0], &BOT_LINE[1]);
    BIN2ASC(SENSOR_MID, &BOT_LINE[3], &BOT_LINE[4]);
    BIN2ASC(SENSOR_STBD, &BOT_LINE[6], &BOT_LINE[7]);
    BIN2ASC(SENSOR_LINE, &BOT_LINE[9], &BOT_LINE[10]);

    cmd2LCD(CLEAR_HOME);
    del_50us(40);

    putsLCD(TOP_LINE);
    LCD_POS_CRSR(LCD_SEC_LINE);
    putsLCD(BOT_LINE);
}

/*******************************************************************
 * Initialization of the LCD: 4-bit data width, 2-line display,
 * turn on display, cursor and blinking off. Shift cursor right.
 *******************************************************************/
void initLCD(void)
{
    DDRB |= 0xFF;
    DDRJ |= 0xC0;

    del_50us(2000);

    cmd2LCD(0x28);
    cmd2LCD(0x0C);
    cmd2LCD(0x06);
}

/*******************************************************************
 * Clear display and home cursor
 *******************************************************************/
void clrLCD(void)
{
    cmd2LCD(0x01);
    del_50us(40);
}

/*******************************************************************
 * Approximately (n x 50us) busy-wait delay.
 *******************************************************************/
void del_50us(unsigned int n)
{
    unsigned int i;
    volatile unsigned int j;

    for (i = 0; i < n; i++)
    {
        for (j = 0; j < DEL_50US_INNER_COUNT; j++)
        {
            /* spin */
        }
    }
}

/*******************************************************************
 * Sends a command to the LCD instruction register
 *******************************************************************/
void cmd2LCD(unsigned char cmd)
{
    LCD_CNTR &= (unsigned char)~LCD_RS;
    dataMov(cmd);
}

/*******************************************************************
 * Outputs a NULL-terminated string
 *******************************************************************/
void putsLCD(const char *s)
{
    while (*s)
    {
        putcLCD((unsigned char)*s);
        s++;
    }
}

/*******************************************************************
 * Outputs one character to the LCD
 *******************************************************************/
void putcLCD(unsigned char c)
{
    LCD_CNTR |= LCD_RS;
    dataMov(c);
}

/*******************************************************************
 * Sends a byte to the LCD IR or DR, as two 4-bit nibble writes.
 *******************************************************************/
void dataMov(unsigned char b)
{
    LCD_CNTR |= LCD_E;
    LCD_DAT = b;
    LCD_CNTR &= (unsigned char)~LCD_E;

    b = (unsigned char)(b << 4);

    LCD_CNTR |= LCD_E;
    LCD_DAT = b;
    LCD_CNTR &= (unsigned char)~LCD_E;

    del_50us(1);
}

/*******************************************************************/
void initAD(void)
{
    ATDCTL2 = 0xC0;
    del_50us(1);
    ATDCTL3 = 0x00; /* 8 conversions per sequence */
    ATDCTL4 = 0x85;
    ATDDIEN |= 0x0C; /* AN2/AN3 (bumpers) as digital inputs */
}

/*******************************************************************
 * Positions the LCD cursor at the given DDRAM address.
 *******************************************************************/
void LCD_POS_CRSR(unsigned char addr)
{
    cmd2LCD((unsigned char)(addr | 0x80));
}

/*****************************************************************
 * Integer to BCD Conversion Routine
 *****************************************************************/
void int2BCD(unsigned int val)
{
    TEN_THOUS = 0;
    THOUSANDS = 0;
    HUNDREDS = 0;
    TENS = 0;
    UNITS = 0;

    if (val == 0)
        return;

    UNITS = (unsigned char)(val % 10);
    val /= 10;
    if (val == 0)
        return;

    TENS = (unsigned char)(val % 10);
    val /= 10;
    if (val == 0)
        return;

    HUNDREDS = (unsigned char)(val % 10);
    val /= 10;
    if (val == 0)
        return;

    THOUSANDS = (unsigned char)(val % 10);
    val /= 10;
    if (val == 0)
        return;

    TEN_THOUS = (unsigned char)(val % 10);
}

/****************************************************************
 * BCD to ASCII Conversion Routine, with leading-zero blanking.
 ****************************************************************/
void BCD2ASC(void)
{
    unsigned char no_blank = 0;

    if (TEN_THOUS != 0 || no_blank != 0)
    {
        TEN_THOUS |= 0x30;
        no_blank = 1;
    }
    else
    {
        TEN_THOUS = ' ';
    }

    if (THOUSANDS != 0 || no_blank != 0)
    {
        THOUSANDS |= 0x30;
        no_blank = 1;
    }
    else
    {
        THOUSANDS = ' ';
    }

    if (HUNDREDS != 0 || no_blank != 0)
    {
        HUNDREDS |= 0x30;
        no_blank = 1;
    }
    else
    {
        HUNDREDS = ' ';
    }

    if (TENS != 0 || no_blank != 0)
    {
        TENS |= 0x30;
        no_blank = 1;
    }
    else
    {
        TENS = ' ';
    }

    UNITS |= 0x30;
}

/*******************************************************************
 * Converts a byte into two ASCII hex digit characters.
 *******************************************************************/
void BIN2ASC(unsigned char val, char *hi, char *lo)
{
    *lo = HEX_TABLE[val & 0x0F];
    *hi = HEX_TABLE[(unsigned char)(val >> 4) & 0x0F];
}

/************************************************************/
void ENABLE_TOF(void)
{
    TSCR1 = 0x80;
    TFLG2 = 0x80;
    TSCR2 = 0x84;
}

/************************************************************
 * Timer overflow ISR. The VectorNumber_Vtimovf macro comes from
 * derivative.h; if my CodeWarrior version names the timer-overflow
 * vector differently, I need to search that header for "timovf"
 * and adjust.
 ************************************************************/
void interrupt VectorNumber_Vtimovf TOF_ISR(void)
{
    TOF_COUNTER++;
    TFLG2 = 0x80;
}

/*******************************************************************
 * Update Display: battery voltage, heading, alive indicator (row 1);
 * current state and junctions on record (row 2).
 *******************************************************************/
void UPDT_DISPL(void)
{
    unsigned int battery;

    ATDCTL5 = 0x90;
    while ((ATDSTAT0 & 0x80) == 0)
    {
        /* wait until the conversion sequence is complete */
    }
    battery = ATDDR0L;

    battery = (unsigned int)(battery * 39) + 600;
    int2BCD(battery);
    BCD2ASC();

    cmd2LCD(0x8D); /* 1st row, end of msg1 */
    putcLCD(TEN_THOUS);
    putcLCD(THOUSANDS);
    putcLCD('.');
    putcLCD(HUNDREDS);

    cmd2LCD(0x92); /* 1st row, col 18: heading, then alive indicator */
    putcLCD((unsigned char)HEADING_CHAR[HEADING & 0x03]);
    putcLCD((unsigned char)((TOF_COUNTER & 0x08) ? '*' : ' '));

    cmd2LCD(0xC7); /* 2nd row, col 7: state name (cols 7-17) */
    putsLCD(tab[CRNT_STATE]);

    cmd2LCD(0xD3); /* 2nd row, col 19: junctions on record */
    putcLCD((unsigned char)HEX_TABLE[MAZE_COUNT & 0x0F]);
}
