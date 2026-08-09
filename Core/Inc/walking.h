/*
 * walking.h
 *
 *  Created on: Aug 9, 2026
 *      Author: user
 */

#ifndef INC_WALKING_H_
#define INC_WALKING_H_

#include "mpu6050.h"
//typedef struct MPU6050_t myMPU6050;
//extern MPU6050_t myMPU6050;

void step();
void stand();
void move_z();
void move_x();
void angles_sensors_Read_All();

#endif /* INC_WALKING_H_ */
