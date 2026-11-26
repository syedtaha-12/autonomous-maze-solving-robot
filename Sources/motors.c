/*******************************************************************
 * motors.c - the two drive motors
 *
 * Each motor has two control bits:
 *   direction (PORTA): bit 0 = port motor, bit 1 = starboard motor;
 *                      0 = forward, 1 = reverse
 *   on/off    (PTT):   bits 4 and 5 = the two motors' enables
 *
 * There is no speed control - a motor is either fully on or off.
 * Turning on the spot ("pivoting") = one motor forward, one reverse.
 *******************************************************************/
#include <hidef.h>      /* common defines and macros */
#include "derivative.h" /* derivative-specific definitions */
#include "motors.h"

#define DIR_PORT 0x01
#define DIR_STBD 0x02
#define MOTOR_ENABLES 0x30

/* Make the motor control pins outputs. */
void MOTORS_INIT(void)
{
    DDRA |= (DIR_PORT | DIR_STBD);
    DDRT |= MOTOR_ENABLES;
}

void INIT_FWD(void)
{
    PORTA &= (unsigned char)~(DIR_PORT | DIR_STBD); /* both forward */
    PTT |= MOTOR_ENABLES;                           /* motors on */
}

void INIT_REV(void)
{
    PORTA |= (DIR_PORT | DIR_STBD); /* both reverse */
    PTT |= MOTOR_ENABLES;           /* motors on */
}

void INIT_RIGHT(void)
{
    PORTA |= DIR_STBD;                   /* starboard reverse */
    PORTA &= (unsigned char)~DIR_PORT;   /* port forward -> clockwise */
}

void INIT_LEFT(void)
{
    PORTA |= DIR_PORT;                   /* port reverse */
    PORTA &= (unsigned char)~DIR_STBD;   /* starboard forward -> anticlockwise */
}

void INIT_STOP(void)
{
    PTT &= (unsigned char)~MOTOR_ENABLES; /* motors off */
}
