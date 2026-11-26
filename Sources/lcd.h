/*******************************************************************
 * lcd.h - 20x2 character LCD and number-to-text helpers
 *
 * Layer 2 (uses timing). See lcd.c.
 *******************************************************************/
#ifndef LCD_H
#define LCD_H

/* LCD commands / addresses */
#define CLEAR_HOME 0x01   /* clear the display and home the cursor */
#define CURSOR_OFF 0x0C   /* display on, cursor off */
#define SHIFT_OFF 0x06    /* address increments, no character shift */
#define LCD_SEC_LINE 64   /* DDRAM address of the 2nd line */

#define LINE_LEN 20

/* Shadow buffers for building a full screen before writing it */
extern char TOP_LINE[LINE_LEN + 1];
extern char BOT_LINE[LINE_LEN + 1];

extern const char HEX_TABLE[16];

/* Decimal digits produced by int2BCD() / BCD2ASC() */
extern unsigned char TEN_THOUS;
extern unsigned char THOUSANDS;
extern unsigned char HUNDREDS;
extern unsigned char TENS;
extern unsigned char UNITS;

void initLCD(void);
void clrLCD(void);
void cmd2LCD(unsigned char cmd);
void putsLCD(const char *s);
void putcLCD(unsigned char c);
void LCD_POS_CRSR(unsigned char addr);

void STRCPY(const char *src, char *dst);
void CLR_LCD_BUF(void);

void int2BCD(unsigned int val);
void BCD2ASC(void);
void BIN2ASC(unsigned char val, char *hi, char *lo);

#endif
