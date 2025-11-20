/**
 * main.c - Coin-Picking Robot Master Controller
 * 
 * This file implements the master controller for the coin-picking robot.
 * It handles joystick input, LCD display, radio communication with the slave,
 * and metal detection feedback.
 */

// ============================================================================
// INCLUDES
// ============================================================================
#include "../Common/Include/stm32l051xx.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../Common/Include/serial.h"
#include "UART2.h"
#include "adc.h"
#include "lcd.h"

// ============================================================================
// CONSTANTS AND CONFIGURATION
// ============================================================================
#define SYSCLK           32000000L
#define F_CPU            32000000L
#define DEF_F            15000L
#define DEF_L            10000L  // 1ms tick

// Communication protocol codes
#define CMD_POSITION     'P'  // Send position update to slave
#define CMD_MODE         'M'  // Request mode change
#define CMD_PERIOD       'A'  // Request period measurement
#define CMD_COIN_PICKUP  'C'  // Request coin pickup
#define RESP_PERIOD      'P'  // Receive period measurement
#define RESP_MODE        'M'  // Receive mode status
#define RESP_BASELINE    'S'  // Receive baseline period

// Mode definitions
#define MODE_MANUAL      1
#define MODE_AUTOMATIC   0

// Joystick ADC thresholds
#define JOYSTICK_X_LEFT_MIN      0
#define JOYSTICK_X_LEFT_MAX      10
#define JOYSTICK_X_CENTER_MIN    3000
#define JOYSTICK_X_CENTER_MAX    3150
#define JOYSTICK_X_RIGHT_MIN     2730
#define JOYSTICK_X_RIGHT_MAX     2800

#define JOYSTICK_Y_UP_MIN        0
#define JOYSTICK_Y_UP_MAX        10
#define JOYSTICK_Y_CENTER_MIN    3100
#define JOYSTICK_Y_CENTER_MAX    3200
#define JOYSTICK_Y_DOWN_MIN      2710
#define JOYSTICK_Y_DOWN_MAX      2780

// Timer and alarm constants
#define TIMER_COUNTER_MAX        2000
#define ALARM_THRESHOLD_OFFSET   5
#define ALARM_SCALAR_DEFAULT     1
#define ALARM_TRIGGER_TIME       10

// LCD display constants
#define LCD_ANIMATION_DELAY_SEC  5
#define RADIO_TIMEOUT_MS         25
#define RADIO_TIMEOUT_COUNT      250
#define RADIO_DELAY_US           100
#define MAIN_LOOP_DELAY_MS       50

// ============================================================================
// PIN DEFINITIONS
// ============================================================================
// LQFP32 pinout reference:
//             ----------
//       VDD -|1       32|- VSS
//      PC14 -|2       31|- BOOT0
//      PC15 -|3       30|- PB7
//      NRST -|4       29|- PB6
//      VDDA -|5       28|- PB5
//       PA0 -|6       27|- PB4
//       PA1 -|7       26|- PB3
//       PA2 -|8       25|- PA15 (UART2 RXD, connects to JDY40 TXD)
//       PA3 -|9       24|- PA14 (UART2 TXD, connects to JDY40 RXD)
//       PA4 -|10      23|- PA13 (JDY40 SET pin)
//       PA5 -|11      22|- PA12
//       PA6 -|12      21|- PA11
//       PA7 -|13      20|- PA10 (Reserved for UART1 RXD)
//       PB0 -|14      19|- PA9  (Reserved for UART1 TXD)
//       PB1 -|15      18|- PA8  (Pushbutton/LED)
//       VSS -|16      17|- VDD
//             ----------

#define PA8_0 (GPIOA->ODR &= ~BIT8)  // PA8 output low
#define PA8_1 (GPIOA->ODR |= BIT8)   // PA8 output high
#define PA5_0 (GPIOA->ODR &= ~BIT5)  // PA5 output low
#define PA5_1 (GPIOA->ODR |= BIT5)   // PA5 output high

#define PA7 (GPIOA->IDR & BIT7)  // Button 1 (mode switch)
#define PA6 (GPIOA->IDR & BIT6)  // Joystick button (start)

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================
volatile int timer_counter = 0;
volatile int enable_alarm = 0;
volatile int alarm_scalar = ALARM_SCALAR_DEFAULT;
volatile int period_average = 0;

// ============================================================================
// TIMER INTERRUPT HANDLER
// ============================================================================

/**
 * Timer2 interrupt handler
 * Handles periodic tasks and alarm generation
 */
void TIM2_Handler(void)
{
	TIM2->SR &= ~BIT0;  // Clear update interrupt flag
	timer_counter++;
	
	if (timer_counter > TIMER_COUNTER_MAX)
	{
		timer_counter = 0;
	}
	
	// Generate alarm signal if enabled
	if (enable_alarm)
	{
		if (timer_counter > (ALARM_TRIGGER_TIME * alarm_scalar))
		{
			GPIOA->ODR ^= BIT8;  // Toggle PA8 (alarm output)
		}
	}
	else
	{
		PA8_0;  // Turn off alarm
	}
}

// ============================================================================
// HARDWARE INITIALIZATION
// ============================================================================

/**
 * Initialize hardware peripherals
 * Configures GPIO, ADC, and Timer2
 */
void Hardware_Init(void)
{
	// Configure the pins used for analog input: PB0 and PB1 (pins 14 and 15)
	GPIOB->MODER |= (BIT0 | BIT1);  // Select analog mode for PB0 (pin 14 of LQFP32 package)
	GPIOB->MODER |= (BIT2 | BIT3);  // Select analog mode for PB1 (pin 15 of LQFP32 package)
	GPIOB->MODER |= (BIT6 | BIT7);  // Select analog mode for PB3 (pin 26 of LQFP32 package)
	initADC();

	// Configure GPIOA for high speed
	GPIOA->OSPEEDR = 0xffffffff;
	RCC->IOPENR |= BIT0;  // Enable GPIOA clock

	// Configure PA13 (JDY40 SET pin) as output
	GPIOA->MODER = (GPIOA->MODER & ~(BIT27 | BIT26)) | BIT26;
	GPIOA->ODR |= BIT13;  // Set to 1 for normal operation mode

	// Configure PA8 (LED/Alarm) as output
	GPIOA->MODER = (GPIOA->MODER & ~(BIT17 | BIT16)) | BIT16;
	PA8_0;  // Initialize to low

	// Configure PA7 (Button 1) as input with pull-up
	GPIOA->MODER &= ~(BIT14 | BIT15);
	GPIOA->PUPDR |= BIT14;
	GPIOA->PUPDR &= ~(BIT15);

	// Configure PA6 (Joystick button) as input with pull-up
	GPIOA->MODER &= ~(BIT12 | BIT13);
	GPIOA->PUPDR |= BIT12;
	GPIOA->PUPDR &= ~(BIT13);

	// Configure PA5 as output
	GPIOA->MODER = (GPIOA->MODER & ~(BIT10 | BIT11)) | BIT10;
	GPIOA->OTYPER &= ~BIT5;
	
	// Configure Timer2 for periodic interrupts
	RCC->APB1ENR |= BIT0;  // Enable Timer2 clock
	TIM2->ARR = F_CPU / DEF_L - 1;
	NVIC->ISER[0] |= BIT15;  // Enable Timer2 interrupts in NVIC
	TIM2->CR1 |= BIT4;       // Downcounting
	TIM2->CR1 |= BIT7;       // ARPE enable
	TIM2->DIER |= BIT0;      // Enable update event interrupt
	TIM2->CR1 |= BIT0;       // Enable counting
	
	__enable_irq();
}

/**
 * Configure GPIO pins for LCD and other outputs
 */
void Configure_Pins(void)
{
	RCC->IOPENR |= BIT0;  // Enable GPIOA clock
	
	// Configure PA0-PA5 as outputs for LCD
	GPIOA->MODER = (GPIOA->MODER & ~(BIT0 | BIT1)) | BIT0;  // PA0
	GPIOA->OTYPER &= ~BIT0;
	
	GPIOA->MODER = (GPIOA->MODER & ~(BIT2 | BIT3)) | BIT2;  // PA1
	GPIOA->OTYPER &= ~BIT1;
	
	GPIOA->MODER = (GPIOA->MODER & ~(BIT4 | BIT5)) | BIT4;  // PA2
	GPIOA->OTYPER &= ~BIT2;
	
	GPIOA->MODER = (GPIOA->MODER & ~(BIT6 | BIT7)) | BIT6;  // PA3
	GPIOA->OTYPER &= ~BIT3;
	
	GPIOA->MODER = (GPIOA->MODER & ~(BIT8 | BIT9)) | BIT8;  // PA4
	GPIOA->OTYPER &= ~BIT4;
	
	GPIOA->MODER = (GPIOA->MODER & ~(BIT10 | BIT11)) | BIT10;  // PA5
	GPIOA->OTYPER &= ~BIT5;
}

// ============================================================================
// COMMUNICATION FUNCTIONS
// ============================================================================

/**
 * Send AT command to JDY40 radio module
 * @param s AT command string (must end with \r\n)
 */
void SendATCommand(char *s)
{
	char buff[40];
	printf("Command: %s", s);
	
	GPIOA->ODR &= ~(BIT13);  // Set pin to 0 for AT mode
	waitms(10);
	eputs2(s);
	egets2(buff, sizeof(buff) - 1);
	GPIOA->ODR |= BIT13;  // Set pin to 1 for normal operation mode
	waitms(10);
	printf("Response: %s", buff);
}

/**
 * Disable reception by setting JDY40 to unused device ID
 */
void ReceptionOff(void)
{
	GPIOA->ODR &= ~(BIT13);  // Set pin to 0 for AT mode
	waitms(10);
	eputs2("AT+DVID0000\r\n");  // Set to unused ID to disable reception
	waitms(10);
	GPIOA->ODR |= BIT13;  // Set pin to 1 for normal operation mode
	
	// Clear receive buffer
	while (ReceivedBytes2() > 0)
	{
		egetc2();
	}
}

/**
 * Send integer value to slave
 * @param num Integer to send
 */
void SendIntegerToSlave(int num)
{
	char buffer[80];
	sprintf(buffer, "%d\n", num);
	eputs2(buffer);
}

// ============================================================================
// JOYSTICK FUNCTIONS
// ============================================================================

/**
 * Read joystick position and convert to discrete values
 * @param pos Output array [x, y] where:
 *            x: 0=center, 1=left, 2=right
 *            y: 0=center, 1=up, 2=down
 */
void GetJoyStickPosition(int pos[2])
{
	int read_x, read_y;

	read_x = readADC(ADC_CHSELR_CHSEL9);
	read_y = readADC(ADC_CHSELR_CHSEL8);

	// Determine X position
	if (read_x >= JOYSTICK_X_LEFT_MIN && read_x <= JOYSTICK_X_LEFT_MAX)
	{
		pos[0] = 2;  // Right (inverted)
	}
	else if (read_x >= JOYSTICK_X_CENTER_MIN && read_x <= JOYSTICK_X_CENTER_MAX)
	{
		pos[0] = 0;  // Center
	}
	else if (read_x >= JOYSTICK_X_RIGHT_MIN && read_x <= JOYSTICK_X_RIGHT_MAX)
	{
		pos[0] = 1;  // Left (inverted)
	}
	
	// Determine Y position
	if (read_y >= JOYSTICK_Y_UP_MIN && read_y <= JOYSTICK_Y_UP_MAX)
	{
		pos[1] = 1;  // Up
	}
	else if (read_y >= JOYSTICK_Y_CENTER_MIN && read_y <= JOYSTICK_Y_CENTER_MAX)
	{
		pos[1] = 0;  // Center
	}
	else if (read_y >= JOYSTICK_Y_DOWN_MIN && read_y <= JOYSTICK_Y_DOWN_MAX)
	{
		pos[1] = 2;  // Down
	}
}

/**
 * Send joystick position to slave
 * @param pos Joystick position array [x, y]
 */
void SendJoyStickToSlave(int pos[2])
{
	char buff[10];
	GetJoyStickPosition(pos);
	sprintf(buff, "%d%d\n", pos[0], pos[1]);
	eputc2(CMD_POSITION);  // Send position command code
	waitms(10);
	eputs2(buff);
}

// ============================================================================
// MAIN FUNCTION
// ============================================================================

/**
 * Main program entry point
 */
int main(void)
{
	// Variable declarations
	int j, v;                    // ADC variables (unused)
	int m_period;                // Metal detection period
	int sec = LCD_ANIMATION_DELAY_SEC;  // LCD animation delay
	int mode = MODE_MANUAL;      // Operating mode (driven by slave)
	int position[2];             // Joystick position [x, y]
	char buff[80];               // Communication buffer
	int timeout_cnt = 0;         // Radio timeout counter
	int cont1 = 0, cont2 = 100;  // Radio handling counters (unused)
	
	PA5_0;  // Initialize PA5 to low
	
	// Hardware initialization
	Configure_Pins();
	LCD_4BIT();
	Hardware_Init();
	initUART2(9600);
	waitms(1000);  // Give serial terminal time to start
	ReceptionOff();
	
	// Configure JDY40 radio module
	SendATCommand("AT+VER\r\n");
	SendATCommand("AT+BAUD\r\n");
	SendATCommand("AT+RFID\r\n");
	SendATCommand("AT+DVID\r\n");
	SendATCommand("AT+RFC\r\n");
	SendATCommand("AT+POWE\r\n");
	SendATCommand("AT+CLSS\r\n");
	
	// Set unique device ID
	SendATCommand("AT+DVIDBACC\r\n");
	
	// Display startup screen
	sprintf(buff, "Press Joystick");
	LCDprint(buff, 1, 1);
	sprintf(buff, "To Start");
	LCDprint(buff, 2, 1);
	
	// Wait for joystick button press to start
	while (1)
	{
		if (!PA6)  // Joystick button pressed
		{
			eputc2(CMD_COIN_PICKUP);  // Send start command
			break;
		}
	}
	waitms(50);
	
	// Main control loop
	while (1)
	{
		// Display joystick information and mode on LCD
		sprintf(buff, "x:%dy:%d", position[0], period_average);
		LCDprint(buff, 2, 1);
		sprintf(buff, "  Manual  Mode");
		LCDprint(buff, 1, 1);
		
		// Continuously send joystick position to slave
		SendJoyStickToSlave(position);
		
		// Radio communication handling
		if (++cont1 > 200) cont1 = 0;
		if (++cont2 > 200) cont2 = 0;
		waitms(5);
		
		// Request period measurement during manual mode
		if (mode == MODE_MANUAL)
		{
			eputc2(CMD_PERIOD);  // Request period
			waitms(5);
		}
		
		// Handle button 1 press (mode switch)
		if (!PA7)
		{
			eputc2(CMD_MODE);  // Request mode change
			printf("Button 1\r\n");
			
			// If switching to automatic mode, show countdown animation
			if (mode == MODE_MANUAL)
			{
				sprintf(buff, "%d\n", sec);
				eputs2(buff);
				
				// Clear LCD and show countdown
				LCDprint(" ", 2, 1);
				LCDprint(" ", 1, 1);
				for (int i = 1; i <= sec; i++)
				{
					sprintf(buff, "Auto Start In: %d", i);
					LCDprint(buff, 1, 1);
					waitms(995);  // Slightly less than 1 second to account for transmission delay
				}
			}
		}
		
		// Handle joystick button press (coin pickup)
		if (!PA6)
		{
			eputc2(CMD_COIN_PICKUP);
		}
		
		// Wait for response from slave
		timeout_cnt = 0;
		while (1)
		{
			if (ReceivedBytes2() > 5) break;  // Data available
			if (++timeout_cnt > RADIO_TIMEOUT_COUNT) break;  // Timeout
			Delay_us(RADIO_DELAY_US);
		}
		
		// Process received data
		if (ReceivedBytes2() > 0)
		{
			egets2(buff, sizeof(buff) - 1);
			
			// Validate message size
			if (strlen(buff) <= 10)
			{
				// Process period measurement
				if (buff[0] == RESP_PERIOD)
				{
					printf("Slave says: %s\r", buff);
					m_period = atoi(buff);
					
					// Check if metal detected (period below baseline)
					if (m_period < (period_average - ALARM_THRESHOLD_OFFSET))
					{
						enable_alarm = 1;
						// TODO: Add alarm_scalar logic here
					}
				}
				
				// Process mode status
				if (buff[0] == RESP_MODE)
				{
					mode = buff[1] - '0';  // Convert ASCII to integer
				}
				
				// Process baseline period
				if (buff[0] == RESP_BASELINE)
				{
					period_average = atoi(buff);
				}
			}
			else
			{
				// Invalid message - clear buffer
				while (ReceivedBytes2())
				{
					egetc2();
				}
				printf("*** BAD MESSAGE ***: %s\r", buff);
			}
		}
		else
		{
			// Timeout - clear buffer
			while (ReceivedBytes2())
			{
				egetc2();
			}
		}
		
		waitms(MAIN_LOOP_DELAY_MS);  // Main loop delay
	}
}
