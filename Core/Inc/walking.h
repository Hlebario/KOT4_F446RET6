
#ifndef INC_WALKING_H_
#define INC_WALKING_H_

#include <stdint.h>
#include "mpu6050.h"

void step(void);
void stand(void);
void move_z(void);
void move_x(void);
void angles_sensors_Read_All(void);
void stop_move(void);

void Walking_RequestCalibration(void);
uint8_t Walking_IsCalibrationReady(void);
void Walking_RefreshCalibrationPose(void);
void Walking_ExitCalibration(void);

#endif
