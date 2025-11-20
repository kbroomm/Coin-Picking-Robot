//  EFM8_Servo.c: Uses timer 5 interrupt to generate a servo motor control signal.


#include <EFM8LB1.h>
#include <stdlib.h>
#include <stdio.h>
#include "Robot_Base.h"

volatile unsigned char baseservo=175, armservo=188;
void moveBaseServo(unsigned char start, unsigned char end, unsigned char step)
{
	unsigned char j;
    if (start < end) {
        for (j = start; j < end; j += step) {
            baseservo = j;
            waitms(20);
        }
    } else {
        for (j = start; j > end; j -= step) {
            baseservo = j;
            waitms(20);
        }
    }
}


void moveArmServo(unsigned char start, unsigned char end, unsigned char step)
{
    unsigned char j;
    if (start < end) {
        for (j = start; j < end; j += step) {
            armservo = j;
            waitms(20);
        }
    } else {
        for (j = start; j > end; j -= step) {
            armservo = j;
            waitms(20);
        }
    }
}

