/*
 * math.c
 *
 *  Created on: Aug 9, 2026
 *      Author: user
 */
#include <my_math.h>

float getTheta(int joint, float X, float Y, float Z)
{
	float L = 0.0f;
	float angle = 0.0f;

	L = X * X + Y * Y + Z * Z;
	//calculates abad, hip, or knee angle
	switch (joint)
	{
    case 0:  //abad
      angle = atanf(X / Z) + acosf(a_paw / (sqrtf(X * X + Z * Z)));
      break;
    case 1:  //hip
      angle = (M_PI / 2) - asinf(-Y / sqrtf(L - a_paw * a_paw)) - acosf((b_paw * b_paw - a_paw * a_paw - c_paw * c_paw + L) / (2 * b_paw * sqrtf(L - a_paw * a_paw)));
      break;
    case 2:  //knee
      angle = acosf((a_paw * a_paw + b_paw * b_paw + c_paw * c_paw - L) / (2 * b_paw * c_paw));
      break;
	}
	return (angle * (180.0f / M_PI));
    //converts angle to degrees and returns the value
}
