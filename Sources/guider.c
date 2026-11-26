/*******************************************************************
 * guider.c - the eebot's line sensors and the A/D converter
 *
 * The guider (guider handout) has five light sensors under the bow.
 * Each is a CdS photoresistor with its own LED; the darker the floor
 * under it, the higher its voltage and its A/D reading.
 *
 *  - PORTA bits 2-4 pick ONE sensor: they drive both the LED decoder
 *    and the analog mux, so the chosen sensor's LED lights and its
 *    voltage goes to A/D channel AN1. PORTA bit 5 enables the LEDs.
 *    (Bits 0-1 are the motor directions - never disturb them here.)
 *  - CdS cells are slow to darken, so wait ~20 ms after switching
 *    sensors before converting.
 *  - The A/D does a sequence of conversions on AN1; averaging four of
 *    them reduces noise (guider handout, appendix).
 *
 * The sensor numbers on the mux:
 *    0 = E-F line, 1 = A bow, 2 = B port, 3 = C mid, 4 = D starboard
 *******************************************************************/
#include <hidef.h>      /* common defines and macros */
#include "derivative.h" /* derivative-specific definitions */
#include "guider.h"
#include "lcd.h"
#include "timing.h"

/* Baseline sensor readings and their allowed variance, established
   by testing against the actual guide track / robot. Recalibrate on
   the real track with DISPLAY_SENSORS(). */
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

/* Guider sensor readings, initialized to test values */
unsigned char SENSOR_LINE = 0x01;
unsigned char SENSOR_BOW = 0x23;
unsigned char SENSOR_PORT = 0x45;
unsigned char SENSOR_MID = 0x67;
unsigned char SENSOR_STBD = 0x89;
unsigned char SENSOR_NUM;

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
 * Final ADC configuration.
 *******************************************************************/
void initAD(void)
{
    ATDCTL2 = 0xC0;  /* power up, fast flag clear */
    del_50us(1);
    ATDCTL3 = 0x00;  /* 8 conversions per sequence */
    ATDCTL4 = 0x85;  /* 8-bit resolution, prescaler=12 */
    ATDDIEN |= 0x0C; /* AN2/AN3 (bumpers) as digital inputs */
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

/*******************************************************************
 * One full illuminated sample of all five sensors.
 *******************************************************************/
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
        del_50us(400); /* ~20 ms: let the CdS cell settle */

        ATDCTL5 = 0x81; /* right-justified, single channel, start on AN1 */
        while ((ATDSTAT0 & 0x80) == 0)
        {
            /* wait for the sequence-complete flag */
        }

        /* initAD() sets 8 conversions per sequence, all on AN1; average
           the first 4 (ATDDR0L..ATDDR3L) to reduce noise. */
        *sensor_reg[i] = (unsigned char)(((unsigned int)ATDDR0L + ATDDR1L + ATDDR2L + ATDDR3L) / 4);
    }
}

/*******************************************************************
 * Select which sensor's signal is routed to the ADC input, via the
 * analog mux select bits on PORTA (bits 2-4), leaving the other bits.
 *******************************************************************/
void SELECT_SENSOR(unsigned char sensor_num)
{
    unsigned char temp = (unsigned char)(PORTA & 0xE3);
    unsigned char sel = (unsigned char)((sensor_num << 2) & 0x1C);
    PORTA = (unsigned char)(sel | temp);
}

/*******************************************************************
 * Battery reading: one multi-channel sequence starting at AN0; the
 * battery divider is on AN0, so the result is in ATDDR0L.
 *******************************************************************/
unsigned char READ_BATTERY(void)
{
    ATDCTL5 = 0x90; /* right-justified, multi-channel from AN0 */
    while ((ATDSTAT0 & 0x80) == 0)
    {
        /* wait until the conversion sequence is complete */
    }
    return ATDDR0L;
}

/*******************************************************************
 * 1 if `reading` is within `variance` of (or above) `base`. Compared as
 * 16-bit so no reading can wrap around and flip the answer.
 *******************************************************************/
unsigned char SEES_LINE(unsigned char reading, unsigned char variance, unsigned char base)
{
    return (unsigned char)((unsigned int)reading + variance >= base);
}

/*******************************************************************
 * Debug readout of the raw sensor values on the LCD, laid out like
 * the sensors themselves. Call it from main()'s loop instead of
 * UPDT_DISPL() when calibrating:
 *      row 1:    BB              (bow)
 *      row 2: PP MM SS LL        (port, mid, starboard, line)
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
