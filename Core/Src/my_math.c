/*
 * math.c
 *
 *  Created on: Aug 9, 2026
 *      Author: user
 */
#include <my_math.h>

float getTheta(int joint, float X, float Y, float Z)
{
	float L = 0;
	float angle = 0;

	L = pow(X, 2) + pow(Y, 2) + pow(Z, 2);
	//calculates abad, hip, or knee angle
	switch (joint)
	{
    case 0:  //abad
      angle = atan(X / Z) + acos(a / (sqrt(pow(X, 2) + pow(Z, 2))));
      break;
    case 1:  //hip
      angle = (M_PI / 2) - asin(-Y / sqrt(L - pow(a, 2))) - acos((pow(b, 2) - pow(a, 2) - pow(c, 2) + L) / (2 * b * sqrt(L - pow(a, 2))));
      break;
    case 2:  //knee
      angle = acos((pow(a, 2) + pow(b, 2) + pow(c, 2) - L) / (2 * b * c));
      break;
	}
	return (angle * (180 / M_PI));
    //converts angle to degrees and returns the value
}
