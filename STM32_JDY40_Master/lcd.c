/**
 * lcd.c - LCD Display Functions (4-bit interface mode)
 * 
 * This file implements LCD control functions for a 4-bit interface LCD display.
 * Uses GPIO pins PA0-PA5 for control and data lines.
 */

#include "../Common/Include/stm32l051xx.h"
#include "lcd.h"

// ============================================================================
// DELAY FUNCTIONS
// ============================================================================

/**
 * Delay function using SysTick
 * @param us Number of microseconds to delay
 */
void Delay_us(unsigned char us)
{
	// For SysTick info check the STM32L0xxx Cortex-M0 programming manual page 85
	SysTick->LOAD = (F_CPU / (1000000L / us)) - 1;  // Set reload register
	SysTick->VAL = 0;                                // Load the SysTick counter
	SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;  // Enable SysTick
	while ((SysTick->CTRL & BIT16) == 0);  // Wait for COUNTFLAG (bit 16)
	SysTick->CTRL = 0x00;  // Disable SysTick counter
}

/**
 * Delay function in milliseconds
 * @param ms Number of milliseconds to delay
 */
void waitms(unsigned int ms)
{
	unsigned int j;
	unsigned char k;
	for (j = 0; j < ms; j++)
	{
		for (k = 0; k < 4; k++)
		{
			Delay_us(250);
		}
	}
}

// ============================================================================
// LCD LOW-LEVEL FUNCTIONS
// ============================================================================

/**
 * Generate LCD enable pulse
 */
void LCD_pulse(void)
{
	LCD_E_1;
	Delay_us(40);
	LCD_E_0;
}

/**
 * Send a byte to LCD (4-bit mode, sends in two nibbles)
 * @param x Byte to send
 */
void LCD_byte(unsigned char x)
{
	// Send high nibble (bits 7-4)
	if (x & 0x80) LCD_D7_1; else LCD_D7_0;
	if (x & 0x40) LCD_D6_1; else LCD_D6_0;
	if (x & 0x20) LCD_D5_1; else LCD_D5_0;
	if (x & 0x10) LCD_D4_1; else LCD_D4_0;
	LCD_pulse();
	Delay_us(40);
	
	// Send low nibble (bits 3-0)
	if (x & 0x08) LCD_D7_1; else LCD_D7_0;
	if (x & 0x04) LCD_D6_1; else LCD_D6_0;
	if (x & 0x02) LCD_D5_1; else LCD_D5_0;
	if (x & 0x01) LCD_D4_1; else LCD_D4_0;
	LCD_pulse();
}

/**
 * Write data byte to LCD
 * @param x Data byte to write
 */
void WriteData(unsigned char x)
{
	LCD_RS_1;  // Set RS high for data
	LCD_byte(x);
	waitms(2);
}

/**
 * Write command byte to LCD
 * @param x Command byte to write
 */
void WriteCommand(unsigned char x)
{
	LCD_RS_0;  // Set RS low for command
	LCD_byte(x);
	waitms(5);
}

// ============================================================================
// LCD INITIALIZATION
// ============================================================================

/**
 * Initialize LCD in 4-bit mode
 * Performs initialization sequence and configuration
 */
void LCD_4BIT(void)
{
	LCD_E_0;  // Resting state of LCD's enable is zero
	waitms(20);
	
	// First make sure the LCD is in 8-bit mode, then change to 4-bit mode
	WriteCommand(0x33);
	WriteCommand(0x33);
	WriteCommand(0x32);  // Change to 4-bit mode

	// Configure the LCD
	WriteCommand(0x28);  // Function set: 4-bit, 2 lines, 5x8 font
	WriteCommand(0x0c);  // Display control: display on, cursor off, blink off
	WriteCommand(0x01);  // Clear screen command (takes some time)
	waitms(20);          // Wait for clear screen command to finish
}

// ============================================================================
// LCD HIGH-LEVEL FUNCTIONS
// ============================================================================

/**
 * Print string to LCD at specified line
 * @param string Null-terminated string to print
 * @param line Line number (1 or 2)
 * @param clear If non-zero, clear the rest of the line
 */
void LCDprint(char *string, unsigned char line, unsigned char clear)
{
	int j;

	// Set cursor position: 0x80 for line 1, 0xC0 for line 2
	WriteCommand(line == 2 ? 0xc0 : 0x80);
	waitms(5);
	
	// Write the message
	for (j = 0; string[j] != 0; j++)
	{
		WriteData(string[j]);
	}
	
	// Clear the rest of the line if requested
	if (clear)
	{
		for (; j < CHARS_PER_LINE; j++)
		{
			WriteData(' ');
		}
	}
}
