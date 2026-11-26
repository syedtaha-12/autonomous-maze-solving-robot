/*******************************************************************
 * guider.h - the eebot's line sensors and the A/D converter
 *
 * Layer 3 (uses timing, lcd). See guider.c.
 *
 *            A            A = bow (front)
 *         B  C  D         B = port, C = mid, D = starboard
 *           E-F           E-F = line (differential pair)
 *******************************************************************/
#ifndef GUIDER_H
#define GUIDER_H

/* Latest readings (0x00..0xFF, higher = darker) */
extern unsigned char SENSOR_LINE;
extern unsigned char SENSOR_BOW;
extern unsigned char SENSOR_PORT;
extern unsigned char SENSOR_MID;
extern unsigned char SENSOR_STBD;
extern unsigned char SENSOR_NUM;

/* Calibration: reading over the line, and how far below it still counts */
extern unsigned char BASE_LINE;
extern unsigned char BASE_BOW;
extern unsigned char BASE_MID;
extern unsigned char BASE_PORT;
extern unsigned char BASE_STBD;

extern unsigned char LINE_VARIANCE;
extern unsigned char BOW_VARIANCE;
extern unsigned char PORT_VARIANCE;
extern unsigned char MID_VARIANCE;
extern unsigned char STARBOARD_VARIANCE;

void openADC(void);
void initAD(void);

void G_LEDS_ON(void);
void G_LEDS_OFF(void);
void SAMPLE_SENSORS(void);
void READ_SENSORS(void);
void SELECT_SENSOR(unsigned char sensor_num);

unsigned char READ_BATTERY(void);
void DISPLAY_SENSORS(void);

unsigned char SEES_LINE(unsigned char reading, unsigned char variance, unsigned char base);

/* "Does this sensor see the line?" - 1 or 0, from the last sample */
#define BOW_ON_LINE() SEES_LINE(SENSOR_BOW, BOW_VARIANCE, BASE_BOW)
#define MID_ON_LINE() SEES_LINE(SENSOR_MID, MID_VARIANCE, BASE_MID)
#define PORT_ON_LINE() SEES_LINE(SENSOR_PORT, PORT_VARIANCE, BASE_PORT)
#define STBD_ON_LINE() SEES_LINE(SENSOR_STBD, STARBOARD_VARIANCE, BASE_STBD)
#define LINE_HIGH() SEES_LINE(SENSOR_LINE, LINE_VARIANCE, BASE_LINE)

#endif
