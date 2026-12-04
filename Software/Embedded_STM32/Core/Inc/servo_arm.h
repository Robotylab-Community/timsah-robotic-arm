#ifndef SERVO_ARM_H
#define SERVO_ARM_H

#include <stdbool.h>
#include <stdint.h>

#define ARM_SERVO_COUNT    6
#define ARM_UPDATE_MS      20     /* call Arm_Update() at this period */

void Arm_Init(void);
/* Enables the servos one by one at their home angle (limits inrush current). */
void Arm_StartAtHome(void);
void Arm_Update(void);
bool Arm_SetTarget(uint8_t servo, int16_t deg);
void Arm_Home(void);
void Arm_Off(void);
void Arm_PrintHelp(void);
/* Parses one text command line (see Arm_PrintHelp). */
void Arm_Command(char *line);

#endif /* SERVO_ARM_H */
