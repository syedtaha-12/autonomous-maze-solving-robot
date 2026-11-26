/*******************************************************************
 * timing.c - delays and the timer-overflow tick
 *
 * Two ways of measuring time on the HCS12:
 *
 *  1. del_50us(): a busy-wait. The CPU just counts in a loop, so
 *     nothing else happens while it waits. Simple, but the length
 *     depends on the bus clock and compiler, so treat "50 us" as
 *     approximate and tune delays on the robot.
 *
 *  2. The timer module (TCNT) counts on its own in hardware. Each time
 *     it wraps from 0xFFFF to 0 it raises a timer-overflow interrupt;
 *     TOF_ISR counts those in TOF_COUNTER. The main code can read the
 *     counter without stopping - used here to blink the LCD's alive
 *     indicator.
 *******************************************************************/
#include <hidef.h>      /* common defines and macros */
#include "derivative.h" /* derivative-specific definitions */
#include "timing.h"

#define DEL_50US_INNER_COUNT 300

volatile unsigned char TOF_COUNTER = 0;

/*******************************************************************
 * Approximately (n x 50us) busy-wait delay.
 *   Passed:  n - number of ~50 us units
 *   Returns: nothing
 *******************************************************************/
void del_50us(unsigned int n)
{
    unsigned int i;
    volatile unsigned int j; /* volatile so the compiler keeps the loop */

    for (i = 0; i < n; i++)
    {
        for (j = 0; j < DEL_50US_INNER_COUNT; j++)
        {
            /* spin */
        }
    }
}

/*******************************************************************
 * Enable the timer and its overflow interrupt.
 *   TSCR1 = 0x80: timer enable
 *   TFLG2 = 0x80: clear any pending overflow flag
 *   TSCR2 = 0x84: overflow interrupt on, prescaler /16
 *******************************************************************/
void ENABLE_TOF(void)
{
    TSCR1 = 0x80;
    TFLG2 = 0x80;
    TSCR2 = 0x84;
}

/************************************************************
 * Timer overflow ISR. "interrupt VectorNumber_Vtimovf" tells the
 * compiler to return with RTI and to put this function's address in
 * the timer-overflow vector (the number comes from derivative.h).
 ************************************************************/
void interrupt VectorNumber_Vtimovf TOF_ISR(void)
{
    TOF_COUNTER++;
    TFLG2 = 0x80; /* clear the flag, or the interrupt fires again at once */
}
