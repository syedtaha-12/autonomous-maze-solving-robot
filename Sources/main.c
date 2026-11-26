/*******************************************************************
 * Autonomous Maze-Solving Robot (MC9S12C32) - main.c
 *
 * Firmware for the COE538 Robot Guidance Challenge: the eebot follows
 * a line through a maze of L/T junctions, explores branches, backs out
 * of dead ends (front bumper), and - once the operator taps the rear
 * bumper at the destination - drives the solved path home.
 *
 * The program is split into layers; each file only uses the ones
 * above it in this list (see LEARNING.md for a guided tour):
 *
 *   timing.c   busy-wait delays, timer-overflow interrupt
 *   lcd.c      20x2 LCD, number-to-text conversion
 *   guider.c   A/D converter and the five line sensors
 *   motors.c   motor direction and on/off
 *   nav.c      maze-solving logic (no hardware - testable on a PC)
 *   robot.c    state machine joining it all, status display
 *   main.c     this file: initialization and the main loop
 *
 * As the project handout recommends, initialization and the main loop
 * are short: everything else is a subroutine call.
 *******************************************************************/
#include <hidef.h>      /* common defines and macros */
#include "derivative.h" /* derivative-specific definitions */
#include "timing.h"
#include "lcd.h"
#include "guider.h"
#include "motors.h"
#include "robot.h"

/*******************************************************************
 * Port directions: PORTAD in (bumpers), PORTA/PORTB/PTJ(7:6) out
 * (sensor select + LEDs + motor direction, LCD data, LCD control).
 *******************************************************************/
static void INIT(void)
{
    DDRAD = 0x00;
    DDRA |= 0xFF;
    DDRB |= 0xFF;
    DDRJ |= 0xC0;
}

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

    MOTORS_INIT();

    initAD(); /* final ADC config (overrides openADC's) */
    initLCD();
    DISPLAY_INIT();

    ENABLE_TOF();

    for (;;)
    {
        SAMPLE_SENSORS();       /* read the guider */
        UPDT_DISPL();           /* refresh the LCD */
        DISPATCHER(CRNT_STATE); /* run one step of the state machine */
    }
}
