/*******************************************************************
 * robot.h - the robot's state machine and status display
 *
 * Layer 5 (uses everything below). See robot.c.
 *******************************************************************/
#ifndef ROBOT_H
#define ROBOT_H

/* Robot states (also the index into the LCD state-name table) */
#define START 0
#define FWD 1
#define ALL_STOP 2
#define LEFT_TRN 3
#define RIGHT_TRN 4
#define LEFT_ALIGN 5
#define RIGHT_ALIGN 6
#define RETRACE 7
#define BACKTRACK 8

extern unsigned char CRNT_STATE;

/* Run the current state's handler once. */
void DISPATCHER(unsigned char state);

/* Write the fixed labels on the LCD. */
void DISPLAY_INIT(void);

/* Refresh battery, heading, alive indicator, state and junction count. */
void UPDT_DISPL(void);

#endif
