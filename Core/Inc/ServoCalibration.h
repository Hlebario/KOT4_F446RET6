/*
 * ServoCalibration.h
 *
 *  Created on: Nov 16, 2026
 *      Author: user
 */

#ifndef INC_SERVOCALIBRATION_H_
#define INC_SERVOCALIBRATION_H_
#include "ff.h"

#include <stdint.h>

extern float servoOffset[12];
extern uint8_t servoReverse[12];

FRESULT ServoCalibration_Init(void);
FRESULT ServoCalibration_Load(void);
FRESULT ServoCalibration_Save(void);

#endif /* INC_SERVOCALIBRATION_H_ */
