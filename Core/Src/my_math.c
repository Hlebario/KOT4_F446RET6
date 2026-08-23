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
      angle = atanf(X / Z) + acosf(a / (sqrtf(X * X + Z * Z)));
      break;
    case 1:  //hip
      angle = (M_PI / 2) - asinf(-Y / sqrtf(L - a * a)) - acosf((b * b - a * a - c * c + L) / (2 * b * sqrtf(L - a * a)));
      break;
    case 2:  //knee
      angle = acosf((a * a + b * b + c * c - L) / (2 * b * c));
      break;
	}
	return (angle * (180.0f / M_PI));
    //converts angle to degrees and returns the value
}
