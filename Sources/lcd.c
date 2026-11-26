/*******************************************************************
 * lcd.c - 20x2 character LCD and number-to-text helpers
 *
 * Wiring: data on PORTB, control on PTJ (E = PJ7, RS = PJ6).
 *  - RS = 0 sends a command (clear, move cursor...), RS = 1 a character.
 *  - The LCD latches the data lines when E goes from high to low.
 *  - It runs in 4-bit mode: each byte is sent as two halves (high
 *    nibble, then low nibble) on the top four data lines.
 *
 * The number helpers turn a binary value into printable characters:
 * int2BCD splits it into decimal digits, BCD2ASC turns those digits into
 * ASCII (blanking leading zeros), BIN2ASC gives two hex characters.
 *******************************************************************/
#include <hidef.h>      /* common defines and macros */
#include "derivative.h" /* derivative-specific definitions */
#include "lcd.h"
#include "timing.h"

#define LCD_CNTR PTJ  /* LCD Control Register: E = PJ7, RS = PJ6 */
#define LCD_DAT PORTB /* LCD Data Register: D7 = PB7, ..., D0 = PB0 */
#define LCD_E 0x80
#define LCD_RS 0x40

char TOP_LINE[LINE_LEN + 1];
char BOT_LINE[LINE_LEN + 1];
static const char CLEAR_LINE[LINE_LEN + 1] = "                    ";

const char HEX_TABLE[16] = {
    '0', '1', '2', '3', '4', '5', '6', '7',
    '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'};

unsigned char TEN_THOUS;
unsigned char THOUSANDS;
unsigned char HUNDREDS;
unsigned char TENS;
unsigned char UNITS;

static void dataMov(unsigned char b);

/*******************************************************************
 * Initialization of the LCD: 4-bit data width, 2-line display,
 * turn on display, cursor and blinking off. Shift cursor right.
 *******************************************************************/
void initLCD(void)
{
    DDRB |= 0xFF;
    DDRJ |= 0xC0;

    del_50us(2000); /* ~100 ms for the LCD to power up */

    cmd2LCD(0x28);
    cmd2LCD(CURSOR_OFF);
    cmd2LCD(SHIFT_OFF);
}

/*******************************************************************
 * Clear display and home cursor
 *******************************************************************/
void clrLCD(void)
{
    cmd2LCD(CLEAR_HOME);
    del_50us(40); /* clear takes ~1.6 ms */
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
 * Positions the LCD cursor at the given DDRAM address
 * (row 1 = 0..19, row 2 = 64..83).
 *******************************************************************/
void LCD_POS_CRSR(unsigned char addr)
{
    cmd2LCD((unsigned char)(addr | 0x80));
}

/*******************************************************************
 * Sends a byte to the LCD IR or DR, as two 4-bit nibble writes.
 *******************************************************************/
static void dataMov(unsigned char b)
{
    LCD_CNTR |= LCD_E;
    LCD_DAT = b; /* high nibble on PB7..PB4 */
    LCD_CNTR &= (unsigned char)~LCD_E;

    b = (unsigned char)(b << 4);

    LCD_CNTR |= LCD_E;
    LCD_DAT = b; /* low nibble on PB7..PB4 */
    LCD_CNTR &= (unsigned char)~LCD_E;

    del_50us(1); /* most commands finish in ~40 us */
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

/*****************************************************************
 * Integer to BCD: splits val into decimal digits TEN_THOUS..UNITS.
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
 * BCD to ASCII, in place, with leading-zero blanking.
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
