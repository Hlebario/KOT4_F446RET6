/*
 * walking.c
 *
 *  Created on: Aug 9, 2026
 *      Author: user
 */
#include "mpu6050.h"
#include "walking.h"

#define half_L_body 110

MPU6050_t myMPU6050;
extern void moveTOPS(float X0, float Y0, float Z0,    //FL leg
              	  float X1, float Y1, float Z1,    //FR leg
				  float X2, float Y2, float Z2,    //BL leg
				  float X3, float Y3, float Z3);	   //BR leg

void step()
{
  int normY = 0;
  int normX = 35;
  int normZ = 140;
  int time = 5;
  int offset = 30;
  float kY = 1.2;

  for(int i = 0; i <= offset; i=i+2)
  {
	    moveTOPS(normX, normY + i * kY, normZ + i,                //FL
	    		 normX, normY + offset * kY - i, normZ + offset,  //FR
				 normX, normY + offset * kY - i, normZ + offset,  //BL
				 normX, normY + i * kY, normZ + i);               //BR
	    HAL_Delay(time);
  }
  //HAL_Delay(500);
  for(int i = 0; i <= offset; i=i+2)
  {
	    moveTOPS(normX, normY + offset * kY - i, normZ + offset,                                                            //FL
	    		 normX, normY - offset * kY + i * kY, normZ  + offset - i,  //FR
				 normX, normY - offset * kY + i * kY, normZ  + offset - i,                          //BL
				 normX, normY + offset * kY - i, normZ + offset);                                                           //BR
	    HAL_Delay(time);
  }
  //HAL_Delay(500);
  for(int i = 0; i <= offset; i=i+2)
    {
  	    moveTOPS(normX, normY - offset * kY + i * kY, normZ  + offset - i,                //FL
  	    		 normX, normY + i * kY, normZ + i,  //FR
				 normX, normY + i * kY, normZ + i,  //BL
				 normX, normY - offset * kY + i * kY, normZ  + offset - i);               //BR
  	    HAL_Delay(time);
    }
}

void stand()
{
	int normY = 0;
	int normX = 35;
	int normZ = 140;
	int time = 10;
	//double Z_sin = sin(myMPU6050.KalmanAngleX * M_PI / 180);
	float Z_rad = sin(myMPU6050.KalmanAngleX * M_PI / 180);
	float Z = normZ - half_L_body * sin(-myMPU6050.KalmanAngleX *  M_PI / 180);
	float Z1 = normZ - half_L_body * sin(myMPU6050.KalmanAngleX *  M_PI / 180);
	moveTOPS(normX, normY, Z,
	         normX, normY, Z,
	         normX, normY, Z1,
	         normX, normY, Z1);
	HAL_Delay(time);
}

void move_z()
{
	int normY = 0;
	int normX = 50;
	int normZ = 140;
	int time = 50;
	int offset = 70;
	for(int i = 0; i <= offset; i=i+3)
	  {
		  moveTOPS(normX, normY, normZ - i,////   //FL
		           normX, normY, normZ,                 //FR
		           normX, normY, normZ,                 //BL
		           normX, normY, normZ + i);  //BR
		  HAL_Delay(time);
	  }
	  for(int i = 0; i <= offset; i=i+3)
	  {
		    moveTOPS(normX, normY, normZ - offset,                           //FL
		             normX, normY, normZ,                                                             //FR
		             normX, normY, normZ,                                                             //BL
		             normX, normY, normZ + offset);  //BR
		    HAL_Delay(time);
	  }
	  for(int i = offset; i >= 0; i=i-3)
	  {
		    moveTOPS(normX, normY, normZ - i,                           //FL
		             normX, normY, normZ,                                               //FR
		             normX, normY, normZ,                                               //BL
		             normX, normY, normZ + i);  //BR
		    HAL_Delay(time);
	  }
	  for(int i = offset; i >= 0; i=i-3)
	    {
	  	    moveTOPS(normX, normY, normZ,                           //FL
	  	             normX, normY, normZ,                                                             //FR
	  	             normX, normY, normZ,                                                             //BL
	  	             normX, normY, normZ);  //BR
	  	    HAL_Delay(time);
	    }

	  for(int i = 0; i <= offset; i=i+3)
	  {
		    moveTOPS(normX, normY, normZ,                //FL
		             normX, normY, normZ + i,  //FR
		             normX, normY, normZ - i,  //BL
		             normX, normY, normZ);               //BR
		    HAL_Delay(time);
	  }
	  for(int i = 0; i <= offset; i=i+3)
	  {
		    moveTOPS(normX, normY, normZ,                                                            //FL
		             normX, normY, normZ + offset,  //FR
		             normX, normY, normZ - offset,                          //BL
		             normX, normY, normZ);                                                           //BR
		    HAL_Delay(time);
	  }
	  for(int i = offset; i >= 0; i=i-3)
	    {
	  	    moveTOPS(normX, normY, normZ,                //FL
	  	             normX, normY, normZ + i,  //FR
	  	             normX, normY, normZ - i,  //BL
	  	             normX, normY, normZ);               //BR
	  	    HAL_Delay(time);
	    }
	    for(int i = offset; i >= 0; i=i-3)
	    {
	  	    moveTOPS(normX, normY, normZ,                                                            //FL
	  	             normX, normY, normZ,  //FR
	  	             normX, normY, normZ,                          //BL
	  	             normX, normY, normZ);                                                           //BR
	  	    HAL_Delay(time);
	    }
}

void move_x()
{
	int normY = 0;
	int normX = 50;
	int normZ = 140;
	int time = 50;
	int offset = 70;
	for(int i = 0; i <= offset; i=i+3)
	  {
		  moveTOPS(normX - i, normY, normZ,////   //FL
		           normX, normY, normZ,                 //FR
		           normX, normY, normZ,                 //BL
		           normX + i, normY, normZ);  //BR
		  HAL_Delay(time);
	  }
	  for(int i = 0; i <= offset; i=i+3)
	  {
		    moveTOPS(normX - offset, normY, normZ,                           //FL
		             normX, normY, normZ,                                                             //FR
		             normX, normY, normZ,                                                             //BL
		             normX + offset, normY, normZ);  //BR
		    HAL_Delay(time);
	  }
	  for(int i = offset; i >= 0; i=i-3)
	  {
		    moveTOPS(normX - i, normY, normZ,                           //FL
		             normX, normY, normZ,                                               //FR
		             normX, normY, normZ,                                               //BL
		             normX + i, normY, normZ);  //BR
		    HAL_Delay(time);
	  }
	  for(int i = offset; i >= 0; i=i-3)
	    {
	  	    moveTOPS(normX, normY, normZ,                           //FL
	  	             normX, normY, normZ,                                                             //FR
	  	             normX, normY, normZ,                                                             //BL
	  	             normX, normY, normZ);  //BR
	  	    HAL_Delay(time);
	    }

	  for(int i = 0; i <= offset; i=i+3)
	  {
		    moveTOPS(normX, normY, normZ,                //FL
		             normX + i, normY, normZ,  //FR
		             normX - i, normY, normZ,  //BL
		             normX, normY, normZ);               //BR
		    HAL_Delay(time);
	  }
	  for(int i = 0; i <= offset; i=i+3)
	  {
		    moveTOPS(normX, normY, normZ,                                                            //FL
		             normX + offset, normY, normZ,  //FR
		             normX - offset, normY, normZ,                          //BL
		             normX, normY, normZ);                                                           //BR
		    HAL_Delay(time);
	  }
	  for(int i = offset; i >= 0; i=i-3)
	    {
	  	    moveTOPS(normX, normY, normZ,                //FL
	  	             normX + i, normY, normZ,  //FR
	  	             normX - i, normY, normZ,  //BL
	  	             normX, normY, normZ);               //BR
	  	    HAL_Delay(time);
	    }
	    for(int i = offset; i >= 0; i=i-3)
	    {
	  	    moveTOPS(normX, normY, normZ,                                                            //FL
	  	             normX, normY, normZ,  //FR
	  	             normX, normY, normZ,                          //BL
	  	             normX, normY, normZ);                                                           //BR
	  	    HAL_Delay(time);
	    }
}
void angles_sensors_Read_All()
{
	MPU6050_Read_All(&hi2c2, &myMPU6050);
}

