/**
 * adc.c - ADC (Analog-to-Digital Converter) Functions
 * 
 * This file implements ADC initialization and reading functions for the STM32L051.
 * Code is based on the STM32L05X reference manual RM0451.
 */

#include "../Common/Include/stm32l051xx.h"
#include "adc.h"

/**
 * Initialize ADC peripheral
 * Configures ADC clock, enables ADC, and performs calibration
 */
void initADC(void)
{
	printf("testADC");
	
	// Enable ADC peripheral clock (page 175 of RM0451)
	RCC->APB2ENR |= BIT9;

	// ADC clock selection procedure (page 746 of RM0451)
	// Select PCLK by writing 11 in CKMODE
	ADC1->CFGR2 |= ADC_CFGR2_CKMODE;
	
	// ADC enable sequence procedure (page 745 of RM0451)
	// (1) Clear the ADRDY bit
	// (2) Enable the ADC
	// (3) Wait until ADC ready
	ADC1->ISR |= ADC_ISR_ADRDY;  // (1) Clear ADRDY
	ADC1->CR |= ADC_CR_ADEN;     // (2) Enable ADC
	if ((ADC1->CFGR1 & ADC_CFGR1_AUTOFF) == 0)
	{
		while ((ADC1->ISR & ADC_ISR_ADRDY) == 0)  // (3) Wait for ready
		{
			// For robust implementation, add here time-out management
		}
	}

	// Calibration code procedure (page 745 of RM0451)
	// (1) Ensure that ADEN = 0
	// (2) Clear ADEN
	// (3) Set ADCAL=1
	// (4) Wait until EOCAL=1
	// (5) Clear EOCAL
	if ((ADC1->CR & ADC_CR_ADEN) != 0)  // (1)
	{
		ADC1->CR |= ADC_CR_ADDIS;  // (2)
	}
	ADC1->CR |= ADC_CR_ADCAL;  // (3)
	while ((ADC1->ISR & ADC_ISR_EOCAL) == 0)  // (4)
	{
		// For robust implementation, add here time-out management
	}
	ADC1->ISR |= ADC_ISR_EOCAL;  // (5)
}

/**
 * Read ADC value from specified channel
 * @param channel ADC channel selection (e.g., ADC_CHSELR_CHSEL8)
 * @return 12-bit ADC value (0-4095)
 */
int readADC(unsigned int channel)
{
	// Single conversion sequence code example - Software trigger (page 746 of RM0451)
	// (1) Select HSI16 by writing 00 in CKMODE (reset value)
	// (2) Select the auto off mode
	// (3) Select channel
	// (4) Select a sampling mode of 111 i.e. 239.5 ADC clk to be greater than 17.1us
	// (5) Wake-up the VREFINT (only for VRefInt)
	
	// Note: CKMODE selection commented out - using default
	// ADC1->CFGR2 &= ~ADC_CFGR2_CKMODE;  // (1)
	
	ADC1->CFGR1 |= ADC_CFGR1_AUTOFF;     // (2) Auto off mode
	ADC1->CHSELR = channel;              // (3) Select channel
	ADC1->SMPR |= ADC_SMPR_SMP_0 | ADC_SMPR_SMP_1 | ADC_SMPR_SMP_2;  // (4) Sampling mode
	
	// Wake up VREFINT if reading internal reference
	if (channel == ADC_CHSELR_CHSEL17)
	{
		ADC->CCR |= ADC_CCR_VREFEN;  // (5)
	}
	
	// Perform the ADC conversion
	ADC1->CR |= ADC_CR_ADSTART;  // Start the ADC conversion
	while ((ADC1->ISR & ADC_ISR_EOC) == 0)  // Wait for end of conversion
	{
		// For robust implementation, add here time-out management
	}

	return ADC1->DR;  // Return 12-bit ADC value
}
