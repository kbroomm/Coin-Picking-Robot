/**
 * Robot_Base.c - Coin-Picking Robot Slave Controller
 * 
 * This file implements the slave controller for the coin-picking robot.
 * It handles motor control, servo control, edge detection, and communication
 * with the master controller via JDY40 radio module.
 */

// ============================================================================
// INCLUDES
// ============================================================================
#include <EFM8LB1.h>
#include <stdlib.h>
#include <stdio.h>
#include "EFM8_JDY40_test.h"

// ============================================================================
// CONSTANTS AND CONFIGURATION
// ============================================================================
#define SYSCLK           72000000L  // System clock frequency in Hz
#define BAUDRATE         115200L    // UART baud rate
#define SARCLK           18000000L  // SAR clock frequency for ADC
#define RELOAD_10us      (0x10000L-(SYSCLK/(12L*100000L)))  // Timer reload for 10us

// Communication protocol codes
#define CMD_POSITION     'P'  // Master sends position update
#define CMD_MODE         'M'  // Master requests mode change
#define CMD_PERIOD       'A'  // Master requests period measurement
#define CMD_COIN_PICKUP  'C'  // Master requests coin pickup
#define RESP_PERIOD      'P'  // Slave sends period measurement
#define RESP_MODE        'M'  // Slave sends mode status
#define RESP_BASELINE    'S'  // Slave sends baseline period

// Mode definitions
#define MODE_MANUAL      1
#define MODE_AUTOMATIC   0

// Motor control constants
#define PWM_MOTOR1_DEFAULT  40
#define PWM_MOTOR2_DEFAULT  65
#define PWM_PERIOD          100  // PWM period in timer ticks (1ms at 10us intervals)

// Servo control constants
#define SERVO_BASE_DEFAULT  175
#define SERVO_ARM_DEFAULT   188
#define SERVO_PERIOD         2000  // Servo period in timer ticks (20ms at 10us intervals)

// Edge detection constants
#define EDGE_DETECTION_THRESHOLD  5500  // ADC threshold for edge detection
#define EDGE_REVERSE_TIME_MS      500   // Time to reverse when edge detected
#define EDGE_TURN_TIME_MS         1000  // Time to turn after reversing

// Coin pickup constants
#define SERVO_BASE_CENTER     175
#define SERVO_BASE_LEFT       240
#define SERVO_BASE_RIGHT      140
#define SERVO_BASE_DROP       130
#define SERVO_ARM_UP          188
#define SERVO_ARM_DOWN        30
#define SERVO_MOVE_DELAY_MS   20
#define MAGNET_ON_DELAY_MS    1000
#define MAGNET_OFF_DELAY_MS   500

// ============================================================================
// PIN DEFINITIONS
// ============================================================================
// Servo control pins
#define SERVO1   P1_7  // Arm servo
#define SERVO2   P1_5  // Base servo
#define EMAGNET  P1_4  // Electromagnet control

// Motor control pins
#define LEFT1    P1_0  // Left motor forward
#define LEFT2    P1_2  // Left motor reverse
#define RIGHT1   P1_1  // Right motor forward
#define RIGHT2   P1_3  // Right motor reverse

// Sensor pins
#define PERIOD_PIN  P2_1  // Metal detector period measurement
#define BOOT        P3_7  // Boot pin

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================
// Motor control variables
volatile unsigned int motor_counter = 0;
volatile unsigned char pwm1 = PWM_MOTOR1_DEFAULT;
volatile unsigned char pwm2 = PWM_MOTOR2_DEFAULT;
volatile unsigned char motorsignal1 = 0;
volatile unsigned char motorsignal2 = 0;

// Servo control variables
volatile unsigned int servo_counter = 0;
volatile unsigned char baseservo = SERVO_BASE_DEFAULT;
volatile unsigned char armservo = SERVO_ARM_DEFAULT;

// ============================================================================
// HARDWARE INITIALIZATION
// ============================================================================

/**
 * System startup and initialization function
 * Configures watchdog, clock, GPIO, UART, and timers
 */
char _c51_external_startup(void)
{
	// Disable Watchdog with key sequence
	SFRPAGE = 0x00;
	WDTCN = 0xDE;  // First key
	WDTCN = 0xAD;  // Second key
  
	VDM0CN |= 0x80;
	RSTSRC = 0x02 | 0x04;  // Enable reset on missing clock detector and VDD

	// Configure clock pre-fetch based on system clock
	#if (SYSCLK == 48000000L)	
		SFRPAGE = 0x10;
		PFE0CN  = 0x10;  // SYSCLK < 50 MHz
		SFRPAGE = 0x00;
	#elif (SYSCLK == 72000000L)
		SFRPAGE = 0x10;
		PFE0CN  = 0x20;  // SYSCLK < 75 MHz
		SFRPAGE = 0x00;
	#endif
	
	// Configure system clock
	#if (SYSCLK == 12250000L)
		CLKSEL = 0x10;
		CLKSEL = 0x10;
		while ((CLKSEL & 0x80) == 0);
	#elif (SYSCLK == 24500000L)
		CLKSEL = 0x00;
		CLKSEL = 0x00;
		while ((CLKSEL & 0x80) == 0);
	#elif (SYSCLK == 48000000L)	
		// Before setting clock to 48 MHz, must transition to 24.5 MHz first
		CLKSEL = 0x00;
		CLKSEL = 0x00;
		while ((CLKSEL & 0x80) == 0);
		CLKSEL = 0x07;
		CLKSEL = 0x07;
		while ((CLKSEL & 0x80) == 0);
	#elif (SYSCLK == 72000000L)
		// Before setting clock to 72 MHz, must transition to 24.5 MHz first
		CLKSEL = 0x00;
		CLKSEL = 0x00;
		while ((CLKSEL & 0x80) == 0);
		CLKSEL = 0x03;
		CLKSEL = 0x03;
		while ((CLKSEL & 0x80) == 0);
	#else
		#error SYSCLK must be either 12250000L, 24500000L, 48000000L, or 72000000L
	#endif
	
	// Configure GPIO pins as outputs
	P1MDOUT |= 0b_1111_1111;  // All P1 pins as push-pull outputs
	P0MDOUT |= 0x11;          // Enable UART0 TX (P0.4) and UART1 TX (P0.0) as push-pull outputs
	P2MDOUT |= 0x01;          // P2.0 in push-pull mode
	
	// Configure crossbar for UART
	XBR0 = 0x01;  // Enable UART0 on P0.4(TX) and P0.5(RX)
	XBR1 = 0x00;
	XBR2 = 0x41;  // Enable crossbar and UART1

	// Validate baud rate configuration
	#if (((SYSCLK/BAUDRATE)/(2L*12L))>0xFFL)
		#error Timer 0 reload value is incorrect because (SYSCLK/BAUDRATE)/(2L*12L) > 0xFF
	#endif
	
	// Configure UART0
	SCON0 = 0x10;
	CKCON0 |= 0b_0000_0000;  // Timer 1 uses the system clock divided by 12
	TH1 = 0x100 - ((SYSCLK/BAUDRATE)/(2L*12L));
	TL1 = TH1;               // Init Timer1
	TMOD &= ~0xf0;           // TMOD: timer 1 in 8-bit auto-reload
	TMOD |=  0x20;                       
	TR1 = 1;                 // Start Timer1
	TI = 1;                  // Indicate TX0 ready

	P2_0 = 1;  // 'set' pin to 1 is normal operation mode
	
	// Initialize Timer5 for periodic interrupts (10us intervals)
	SFRPAGE = 0x10;
	TMR5CN0 = 0x00;
	TMR5 = 0xffff;           // Set to reload immediately
	EIE2 |= 0b_0000_1000;    // Enable Timer5 interrupts
	TR5 = 1;                 // Start Timer5
	EA = 1;                  // Enable global interrupts
	
	SFRPAGE = 0x00;
	
	return 0;
}

// ============================================================================
// ADC FUNCTIONS
// ============================================================================

/**
 * Initialize ADC for analog measurements
 */
void InitADC(void)
{
	SFRPAGE = 0x00;
	ADEN = 0;  // Disable ADC
	
	// Configure ADC0CN1: 14-bit resolution, no shift, single conversion
	ADC0CN1 = (0x2 << 6) |  // 14-bit resolution
	          (0x0 << 3) |  // No shift
	          (0x0 << 0);   // Single conversion (no accumulation)
	
	// Configure ADC0CF0: SAR clock divider
	ADC0CF0 = ((SYSCLK/SARCLK) << 3) |  // SAR Clock Divider (max 18MHz)
	          (0x0 << 2);                // Use SYSCLK as ADC clock
	
	// Configure ADC0CF1: Low power mode and tracking time
	ADC0CF1 = (0 << 7)   |  // Disable low power mode
	          (0x1E << 0);  // Conversion tracking time
	
	// Configure ADC0CN0: ADC control
	ADC0CN0 = (0x0 << 7) |  // ADEN: Disable ADC0 (will enable later)
	          (0x0 << 6) |  // IPOEN: Keep ADC powered on
	          (0x0 << 5) |  // ADINT: Clear interrupt flag
	          (0x0 << 4) |  // ADBUSY: Clear busy flag
	          (0x0 << 3) |  // ADWINT: Clear window interrupt
	          (0x0 << 2) |  // ADGN: PGA gain = 1
	          (0x0 << 0);   // TEMPE: Disable temperature sensor

	// Configure ADC0CF2: Reference and power-up delay
	ADC0CF2 = (0x0 << 7) |  // GNDSL: Use GND pin as reference
	          (0x1 << 5) |  // REFSL: Use VDD as reference
	          (0x1F << 0);  // ADPWR: Power-up delay time
	
	// Configure ADC0CN2: Accumulator and conversion mode
	ADC0CN2 = (0x0 << 7) |  // PACEN: Overwrite accumulator
	          (0x0 << 0);   // ADCM: Use ADBUSY trigger

	ADEN = 1;  // Enable ADC
}

/**
 * Configure a pin for analog input
 * @param portno Port number (0, 1, or 2)
 * @param pin_num Pin number (0-7)
 */
void InitPinADC(unsigned char portno, unsigned char pin_num)
{
	unsigned char mask = 1 << pin_num;

	SFRPAGE = 0x20;
	switch (portno)
	{
		case 0:
			P0MDIN &= (~mask);  // Set pin as analog input
			P0SKIP |= mask;     // Skip Crossbar decoding for this pin
			break;
		case 1:
			P1MDIN &= (~mask);  // Set pin as analog input
			P1SKIP |= mask;     // Skip Crossbar decoding for this pin
			break;
		case 2:
			P2MDIN &= (~mask);  // Set pin as analog input
			P2SKIP |= mask;     // Skip Crossbar decoding for this pin
			break;
		default:
			break;
	}
	SFRPAGE = 0x00;
}

/**
 * Read ADC value from specified pin
 * @param pin Pin mux value (e.g., QFP32_MUX_P2_2)
 * @return 14-bit ADC value
 */
unsigned int ADC_at_Pin(unsigned char pin)
{
	ADC0MX = pin;   // Select input from pin
	ADINT = 0;
	ADBUSY = 1;     // Start conversion
	while (!ADINT); // Wait for conversion to complete
	return (ADC0);
}

// ============================================================================
// TIMER FUNCTIONS
// ============================================================================

/**
 * Timer5 interrupt service routine
 * Generates PWM signals for motors and servos at 10us intervals
 */
void Timer5_ISR(void) interrupt INTERRUPT_TIMER5
{
	SFRPAGE = 0x10;
	TF5H = 0;  // Clear Timer5 interrupt flag
	TMR5RL = RELOAD_10us;
	
	// Motor PWM generation (1ms period = 100 * 10us)
	motor_counter++;
	if (motor_counter >= PWM_PERIOD)
	{
		motor_counter = 0;
	}
	
	// Generate motor PWM signals
	motorsignal1 = (pwm1 >= motor_counter) ? 1 : 0;
	motorsignal2 = (pwm2 >= motor_counter) ? 1 : 0;

	// Servo PWM generation (20ms period = 2000 * 10us)
	servo_counter++;
	if (servo_counter >= SERVO_PERIOD)
	{
		servo_counter = 0;
	}
	
	// Generate servo PWM signals
	SERVO1 = (baseservo >= servo_counter) ? 1 : 0;  // Base servo
	SERVO2 = (armservo >= servo_counter) ? 1 : 0;   // Arm servo
}

/**
 * Delay function using Timer3
 * @param us Number of microseconds to delay
 */
void Timer3us(unsigned char us)
{
	unsigned char i;
	
	// The input for Timer 3 is selected as SYSCLK
	CKCON0 |= 0b_0100_0000;
	
	TMR3RL = (-(SYSCLK)/1000000L);  // Set Timer3 to overflow in 1us
	TMR3 = TMR3RL;                   // Initialize Timer3 for first overflow
	
	TMR3CN0 = 0x04;                  // Start Timer3 and clear overflow flag
	for (i = 0; i < us; i++)         // Count <us> overflows
	{
		while (!(TMR3CN0 & 0x80));   // Wait for overflow
		TMR3CN0 &= ~(0x80);          // Clear overflow indicator
	}
	TMR3CN0 = 0;                     // Stop Timer3 and clear overflow flag
}

/**
 * Delay function in milliseconds
 * @param ms Number of milliseconds to delay
 */
void waitms(unsigned int ms)
{
	unsigned int j;
	for (j = ms; j != 0; j--)
	{
		Timer3us(249);
		Timer3us(249);
		Timer3us(249);
		Timer3us(250);
	}
}

/**
 * Measure the period of a square wave signal at PERIOD_PIN
 * @param n Number of periods to measure (for averaging)
 * @return Period in clock cycles, or 0 if no signal detected
 */
unsigned long GetPeriod(int n)
{
	unsigned int overflow_count;
	unsigned char i;
	
	// Configure Timer0 as 16-bit timer
	TR0 = 0;  // Stop Timer/Counter 0
	TMOD &= 0b_1111_0000;  // Clear Timer0 bits
	TMOD |= 0b_0000_0001;  // Timer0 in 16-bit mode

	// Wait for signal to be zero
	TR0 = 0;
	TL0 = 0;
	TH0 = 0;
	TF0 = 0;
	overflow_count = 0;
	TR0 = 1;
	while (PERIOD_PIN != 0)
	{
		if (TF0 == 1)  // Timer overflow
		{
			TF0 = 0;
			overflow_count++;
			if (overflow_count == 10)  // Timeout - no signal
			{
				TR0 = 0;
				return 0;
			}
		}
	}
	
	// Wait for signal to be one
	TR0 = 0;
	TL0 = 0;
	TH0 = 0;
	TF0 = 0;
	overflow_count = 0;
	TR0 = 1;
	while (PERIOD_PIN != 1)
	{
		if (TF0 == 1)  // Timer overflow
		{
			TF0 = 0;
			overflow_count++;
			if (overflow_count == 10)  // Timeout - no signal
			{
				TR0 = 0;
				return 0;
			}
		}
	}
	
	// Measure n periods
	TR0 = 0;
	TL0 = 0;
	TH0 = 0;
	TF0 = 0;
	overflow_count = 0;
	TR0 = 1;  // Start the timer
	for (i = 0; i < n; i++)
	{
		while (PERIOD_PIN != 0)  // Wait for falling edge
		{
			if (TF0 == 1)
			{
				TF0 = 0;
				overflow_count++;
			}
		}
		while (PERIOD_PIN != 1)  // Wait for rising edge
		{
			if (TF0 == 1)
			{
				TF0 = 0;
				overflow_count++;
			}
		}
	}
	TR0 = 0;  // Stop timer
	
	// Calculate period: overflow_count * 65536 + TH0 * 256 + TL0
	return (overflow_count * 65536 + TH0 * 256 + TL0);
}

// ============================================================================
// COMMUNICATION FUNCTIONS
// ============================================================================

/**
 * Print string to UART
 * @param String Null-terminated string to print
 */
void eputs(char *String)
{	
	while (*String)
	{
		putchar(*String);
		String++;
	}
}

/**
 * Print number in specified base
 * @param val Value to print
 * @param Base Number base (2, 8, 10, 16)
 * @param digits Minimum number of digits to print
 */
void PrintNumber(long int val, int Base, int digits)
{ 
	code const char HexDigit[] = "0123456789ABCDEF";
	int j;
	#define NBITS 32
	xdata char buff[NBITS+1];
	buff[NBITS] = 0;
	
	if (val < 0)
	{
		putchar('-');
		val *= -1;
	}

	j = NBITS - 1;
	while ((val > 0) | (digits > 0))
	{
		buff[j--] = HexDigit[val % Base];
		val /= Base;
		if (digits != 0) digits--;
	}
	eputs(&buff[j+1]);
}

// ============================================================================
// MOTOR CONTROL FUNCTIONS
// ============================================================================

/**
 * Control robot movement based on joystick position
 * @param x X position: 0=center, 1=left, 2=right
 * @param y Y position: 0=center, 1=forward, 2=reverse
 */
void manual_control(int x, int y)
{
	if (x == 1 && y == 0)  // Left turn
	{
		LEFT1 = 0;
		LEFT2 = 0;
		RIGHT1 = 1;
		RIGHT2 = 0;
	}
	else if (x == 2 && y == 0)  // Right turn
	{
		LEFT1 = 1;
		LEFT2 = 0;
		RIGHT1 = 0;
		RIGHT2 = 0;
	}
	else if (x == 1 && y == 1)  // Curve left (forward)
	{
		LEFT1 = motorsignal1;
		LEFT2 = 0;
		RIGHT1 = motorsignal2;
		RIGHT2 = 0;
	}
	else if (x == 2 && y == 1)  // Curve right (forward)
	{
		LEFT1 = motorsignal2;
		LEFT2 = 0;
		RIGHT1 = motorsignal1;
		RIGHT2 = 0;
	}
	else if (x == 1 && y == 2)  // Reverse curve left
	{
		LEFT1 = 0;
		LEFT2 = motorsignal1;
		RIGHT1 = 0;
		RIGHT2 = motorsignal2;
	}
	else if (x == 2 && y == 2)  // Reverse curve right
	{
		LEFT1 = 0;
		LEFT2 = motorsignal2;
		RIGHT1 = 0;
		RIGHT2 = motorsignal1;
	}
	else if (x == 0 && y == 1)  // Forward
	{
		LEFT1 = 1;
		LEFT2 = 0;
		RIGHT1 = 1;
		RIGHT2 = 0;
	}
	else if (x == 0 && y == 2)  // Reverse
	{
		LEFT1 = 0;
		LEFT2 = 1;
		RIGHT1 = 0;
		RIGHT2 = 1;
	}
	else  // Stop
	{
		LEFT1 = 0;
		LEFT2 = 0;
		RIGHT1 = 0;
		RIGHT2 = 0;
	}
}

/**
 * Respond to edge detection by reversing and turning
 * @param adc_value ADC reading from edge sensor
 */
void edge_detection_response(long int adc_value)
{
	if (adc_value > EDGE_DETECTION_THRESHOLD)
	{
		// Reverse
		LEFT1 = 0;
		LEFT2 = 1;
		RIGHT1 = 0;
		RIGHT2 = 1;
		waitms(EDGE_REVERSE_TIME_MS);
		waitms(EDGE_REVERSE_TIME_MS);
		
		// Turn right
		LEFT1 = 0;
		LEFT2 = 0;
		RIGHT1 = 1;
		RIGHT2 = 0;
		waitms(EDGE_TURN_TIME_MS);
		waitms(EDGE_TURN_TIME_MS);
		waitms(EDGE_TURN_TIME_MS);
		waitms(EDGE_TURN_TIME_MS);
	}
}

// ============================================================================
// SERVO CONTROL FUNCTIONS
// ============================================================================

/**
 * Move base servo from start to end position
 * @param start Starting position (0-255)
 * @param end Ending position (0-255)
 * @param step Step size for movement
 */
void moveBaseServo(unsigned char start, unsigned char end, unsigned char step)
{
	unsigned char j;
	eputs("base\n");
	
	if (start < end)
	{
		for (j = start; j < end; j += step)
		{
			baseservo = j;
			waitms(SERVO_MOVE_DELAY_MS);
		}
	}
	else
	{
		for (j = start; j > end; j -= step)
		{
			baseservo = j;
			waitms(SERVO_MOVE_DELAY_MS);
		}
	}
}

/**
 * Move arm servo from start to end position
 * @param start Starting position (0-255)
 * @param end Ending position (0-255)
 * @param step Step size for movement
 */
void moveArmServo(unsigned char start, unsigned char end, unsigned char step)
{
	unsigned char j;
	eputs("arm\n");
	
	if (start < end)
	{
		for (j = start; j < end; j += step)
		{
			armservo = j;
			waitms(SERVO_MOVE_DELAY_MS);
		}
	}
	else
	{
		for (j = start; j > end; j -= step)
		{
			armservo = j;
			waitms(SERVO_MOVE_DELAY_MS);
		}
	}
}

/**
 * Control electromagnet
 * @param state 1 to turn on, 0 to turn off
 */
void controlElectromagnet(unsigned char state)
{
	eputs("mag\n");
	EMAGNET = state;
	waitms(MAGNET_ON_DELAY_MS);
}

/**
 * Execute coin pickup sequence
 * 1. Turn on magnet
 * 2. Sweep base servo left and right
 * 3. Move arm down and base to drop position
 * 4. Turn off magnet
 * 5. Return to original position
 */
void pick_up_coin(void)
{
	eputs("Coin\n");
	
	// Turn on magnet
	controlElectromagnet(1);
	
	// Sweep around to find coin
	moveBaseServo(SERVO_BASE_CENTER, SERVO_BASE_LEFT, 1);
	moveBaseServo(SERVO_BASE_LEFT, SERVO_BASE_RIGHT, 1);
	moveBaseServo(SERVO_BASE_RIGHT, SERVO_BASE_CENTER, 1);
	
	// Move to drop position
	moveArmServo(SERVO_ARM_UP, SERVO_ARM_DOWN, 1);
	moveBaseServo(SERVO_BASE_CENTER, SERVO_BASE_DROP, 1);
	waitms(500);
	
	// Turn off magnet and drop coin
	controlElectromagnet(0);
	waitms(MAGNET_OFF_DELAY_MS);
	
	// Return to original position
	moveBaseServo(SERVO_BASE_DROP, SERVO_BASE_CENTER, 1);
	moveArmServo(SERVO_ARM_DOWN, SERVO_ARM_UP, 1);
}

// ============================================================================
// MAIN FUNCTION
// ============================================================================

/**
 * Main program entry point
 */
void main(void)
{
	// Variable declarations
	int position[2];           // Joystick position [x, y]
	char buff[10];             // Communication buffer
	char c;                    // Received command character
	int mode = MODE_MANUAL;    // Operating mode (manual/automatic)
	float m_period;            // Metal detection period
	int x = 0;                 // Discrete X position
	int y = 0;                 // Discrete Y position
	long int p_param;          // Perimeter detection ADC value
	long int p_voltage;        // Perimeter detection voltage (unused)
	long int total_period = 0; // Total period for baseline calculation
	int i;                     // Loop counter
	
	// Initialize hardware
	UART1_Init(9600);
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
	
	// Initialize ADC for edge detection
	InitPinADC(2, 2);  // Configure P2.2 as analog input
	InitADC();
	
	// Initialize motor and electromagnet to safe state
	LEFT1 = 0;
	LEFT2 = 0;
	RIGHT1 = 0;
	RIGHT2 = 0;
	controlElectromagnet(0);
	
	// Wait for start command from master
	while (1)
	{
		c = getchar1();
		if (c == CMD_COIN_PICKUP)  // 'C' command starts initialization
		{
			break;
		}
	}
	
	// Calculate baseline period for metal detection (average of 10 measurements)
	for (i = 0; i < 10; i++)
	{
		EA = 0;  // Disable interrupts during measurement
		total_period += GetPeriod(10);
		EA = 1;  // Re-enable interrupts
		waitms(10);
	}
	
	// Send baseline to master (send 100 times for reliability)
	for (i = 0; i < 100; i++)
	{
		sprintf(buff, "%c%d\n", RESP_BASELINE, (int)total_period);
		sendstr1(buff);
		eputs(buff);
		waitms(10);
	}
	
	// Main control loop
	while (1)
	{
		// Check for incoming commands from master
		if (RXU1())  // Data available
		{
			c = getchar1();
			
			if (c == CMD_POSITION)  // Master sends position update
			{
				getstr1(buff, sizeof(buff) - 1);
				position[0] = buff[0] - '0';  // Convert ASCII to integer
				position[1] = buff[1] - '0';
			}
			else if (c == CMD_MODE)  // Master requests mode change
			{
				getstr1(buff, sizeof(buff) - 1);
				
				// Toggle mode
				mode ^= 1;
				
				// If switching to automatic mode, wait for animation delay
				if (!mode)
				{
					for (i = 0; i < 5; i++)  // 5 second delay matches master animation
					{
						waitms(1000);
					}
				}
				
				// Send mode status back to master (multiple times for reliability)
				for (i = 0; i < 10; i++)
				{
					waitms(5);  // Radio needs delay
					sprintf(buff, "%c%d\n", RESP_MODE, mode);
					sendstr1(buff);
				}
			}
			else if (c == CMD_PERIOD)  // Master requests period measurement
			{
				m_period = GetPeriod(10);  // Measure period with 10 samples
				sprintf(buff, "%c%d\n", RESP_PERIOD, (int)m_period);
				waitms(5);  // Radio needs delay
				sendstr1(buff);
			}
			else if (c == CMD_COIN_PICKUP)  // Master requests coin pickup
			{
				if (mode == MODE_MANUAL)
				{
					pick_up_coin();
				}
			}
		}
		
		// Execute control based on mode
		if (mode == MODE_MANUAL)
		{
			// Manual control: use joystick position
			x = position[0];
			y = position[1];
			manual_control(x, y);
		}
		else
		{
			// Automatic control: move forward until edge detected
			LEFT1 = 1;
			LEFT2 = 0;
			RIGHT1 = 1;
			RIGHT2 = 0;
			
			// Read edge detection sensor
			p_param = ADC_at_Pin(QFP32_MUX_P2_2);
			p_voltage = (p_param * 33000) / 0x3fff;  // Convert to voltage (unused)
			
			// Respond to edge detection
			edge_detection_response(p_param);
		}
	}
}
