/*******************************************************************
 * motors.h - the two drive motors
 *
 * Layer 3 (no dependencies). See motors.c.
 *******************************************************************/
#ifndef MOTORS_H
#define MOTORS_H

void MOTORS_INIT(void);

void INIT_FWD(void);   /* both forward, motors on */
void INIT_REV(void);   /* both reverse, motors on */
void INIT_LEFT(void);  /* pivot anticlockwise (keeps motors' on/off state) */
void INIT_RIGHT(void); /* pivot clockwise (keeps motors' on/off state) */
void INIT_STOP(void);  /* motors off */

#endif
