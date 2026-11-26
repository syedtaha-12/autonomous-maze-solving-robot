/*******************************************************************
 * timing.h - delays and the timer-overflow tick
 *
 * Layer 1 (no dependencies). See timing.c.
 *******************************************************************/
#ifndef TIMING_H
#define TIMING_H

/* Incremented by the timer-overflow interrupt. */
extern volatile unsigned char TOF_COUNTER;

/* Busy-wait for roughly n x 50 microseconds. */
void del_50us(unsigned int n);

/* Start the free-running timer and its overflow interrupt. */
void ENABLE_TOF(void);

#endif
