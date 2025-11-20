/**
 * Robot_Base.h - Header file for Robot_Base.c
 * 
 * Function declarations for the coin-picking robot slave controller
 */

#ifndef ROBOT_BASE_H
#define ROBOT_BASE_H

#include <EFM8LB1.h>
#include <stdlib.h>
#include <stdio.h>

// Function declarations
char _c51_external_startup(void);
void Timer3us(unsigned char us);
void waitms(unsigned int ms);

#endif // ROBOT_BASE_H
