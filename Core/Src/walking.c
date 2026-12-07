
#include "main.h"
#include "math.h"
#include "mpu6050.h"
#include "walking.h"
#include "i2c.h"
#include "BLE_ESP32-S3.h"

#define half_L_body 110.0f
#define normY 10.0f
#define normX 35.0f
#define normZ 140.0f
#define time 10.0f
#define offset 17.0f
#define MAX_FORWARD_STEP 100.0f
#define MAX_SIDE_STEP 50.0f
#define MAX_TURN_STEP 50.0f
#define STEP_HEIGHT 30.0f
#define STEP_PERIOD 800.0f
#define SWING_RATIO 0.30f
#define GAIT_DT 10.0f
#define CMD_FILTER 0.15f
#define STOP_TRANSITION_TIME 1000.0f

MPU6050_t myMPU6050;
uint16_t last_update = 0;

extern void moveTOPS(float X0,float Y0,float Z0,
                     float X1,float Y1,float Z1,
                     float X2,float Y2,float Z2,
                     float X3,float Y3,float Z3);

static float gait_phase = 0.0f;
static uint32_t gait_last_tick = 0;
static float cmdForward = 0.0f;
static float cmdSide = 0.0f;
static float cmdTurn = 0.0f;
static uint8_t gait_stopped = 0;

static float lastFeet[4][3] = {
    {normX,normY,normZ},
    {normX,normY,normZ},
    {normX,normY,normZ},
    {normX,normY,normZ}
};

static float stopStartFeet[4][3];
static uint8_t calibrationLock = 0;
static uint8_t calibrationReady = 0;
static uint8_t stopTransitionActive = 0;
static uint32_t stopTransitionStart = 0;

static void Walking_MoveFeet(float X0,float Y0,float Z0,
                             float X1,float Y1,float Z1,
                             float X2,float Y2,float Z2,
                             float X3,float Y3,float Z3)
{
    lastFeet[0][0]=X0; lastFeet[0][1]=Y0; lastFeet[0][2]=Z0;
    lastFeet[1][0]=X1; lastFeet[1][1]=Y1; lastFeet[1][2]=Z1;
    lastFeet[2][0]=X2; lastFeet[2][1]=Y2; lastFeet[2][2]=Z2;
    lastFeet[3][0]=X3; lastFeet[3][1]=Y3; lastFeet[3][2]=Z3;
    moveTOPS(X0,Y0,Z0,X1,Y1,Z1,X2,Y2,Z2,X3,Y3,Z3);
}

void Walking_RequestCalibration(void)
{
    calibrationLock = 1;
    calibrationReady = 0;
    stopTransitionActive = 0;
    gait_stopped = 0;
    robotX = 0;
    robotY = 0;
    robotRY = 0;
    robotTurn = 0;
}

uint8_t Walking_IsCalibrationReady(void)
{
    return calibrationReady;
}

void Walking_RefreshCalibrationPose(void)
{
    if (!calibrationLock || !calibrationReady) return;
    Walking_MoveFeet(normX,normY,normZ,
                     normX,normY,normZ,
                     normX,normY,normZ,
                     normX,normY,normZ);
}

void Walking_ExitCalibration(void)
{
    calibrationLock = 0;
    calibrationReady = 0;
    stopTransitionActive = 0;
    cmdForward = 0.0f;
    cmdSide = 0.0f;
    cmdTurn = 0.0f;
    gait_phase = 0.0f;
    gait_stopped = 1;
    gait_last_tick = HAL_GetTick();
    robotX = 0;
    robotY = 0;
    robotRY = 0;
    robotTurn = 0;
}

static void swing_trajectory(float t,float sx,float sy,float lift,
                             float *X,float *Y,float *Z)
{
    float q = 2.0f * (float)M_PI * t;
    float p = t - sinf(q) / (2.0f * (float)M_PI);
    *X = normX - sx + sx * p;
    *Y = normY - sy + sy * p;
    *Z = normZ - lift * (1.0f - cosf(q)) * 0.5f;
}

static void stance_trajectory(float t,float sx,float sy,
                              float *X,float *Y,float *Z)
{
    *X = normX - sx * t;
    *Y = normY - sy * t;
    *Z = normZ;
}

static void leg_trajectory(float phase,float sx,float sy,float lift,
                           float *X,float *Y,float *Z)
{
    float t;
    if (phase < SWING_RATIO) {
        t = phase / SWING_RATIO;
        swing_trajectory(t,sx,sy,lift,X,Y,Z);
    } else {
        t = (phase - SWING_RATIO) / (1.0f - SWING_RATIO);
        stance_trajectory(t,sx,sy,X,Y,Z);
    }
}

void step(void)
{
    uint32_t now = HAL_GetTick();
    float dt, phaseA, phaseB;
    float targetForward, targetSide, targetTurn;
    float forward, side, turn, lift;
    float xFL,yFL,zFL,xFR,yFR,zFR;
    float xBL,yBL,zBL,xBR,yBR,zBR;

    if (calibrationLock && calibrationReady) return;

    if (gait_last_tick == 0) {
        gait_last_tick = now;
        return;
    }

    dt = (float)(now - gait_last_tick);
    if (dt < GAIT_DT) return;
    gait_last_tick = now;

    if (calibrationLock) {
        targetForward = 0.0f;
        targetSide = 0.0f;
        targetTurn = 0.0f;
    } else {
        targetForward = (float)robotRY;
        targetSide = (float)robotX;
        targetTurn = (float)robotTurn;
    }

    cmdForward += (targetForward - cmdForward) * CMD_FILTER;
    cmdSide += (targetSide - cmdSide) * CMD_FILTER;
    cmdTurn += (targetTurn - cmdTurn) * CMD_FILTER;

    if (targetForward == 0.0f && targetSide == 0.0f &&
        targetTurn == 0.0f && fabsf(cmdForward) < 1.0f &&
        fabsf(cmdSide) < 1.0f && fabsf(cmdTurn) < 1.0f) {

        cmdForward = 0.0f;
        cmdSide = 0.0f;
        cmdTurn = 0.0f;

        if (!gait_stopped) {
            if (!stopTransitionActive) {
                float maxDiff = 0.0f;

                for (int leg = 0; leg < 4; leg++) {
                    for (int axis = 0; axis < 3; axis++) {
                        stopStartFeet[leg][axis] = lastFeet[leg][axis];
                        float target = (axis == 0) ? normX :
                                       (axis == 1) ? normY : normZ;
                        float diff = fabsf(target - lastFeet[leg][axis]);
                        if (diff > maxDiff) maxDiff = diff;
                    }
                }

                if (maxDiff < 0.5f) {
                    Walking_MoveFeet(normX,normY,normZ,
                                     normX,normY,normZ,
                                     normX,normY,normZ,
                                     normX,normY,normZ);
                    gait_stopped = 1;
                    if (calibrationLock) calibrationReady = 1;
                } else {
                    stopTransitionStart = now;
                    stopTransitionActive = 1;
                }
            }

            if (stopTransitionActive) {
                float t = (float)(now - stopTransitionStart) / STOP_TRANSITION_TIME;
                if (t > 1.0f) t = 1.0f;
                float smooth = t * t * (3.0f - 2.0f * t);
                float x[4],y[4],z[4];

                for (int leg = 0; leg < 4; leg++) {
                    x[leg] = stopStartFeet[leg][0] +
                             (normX - stopStartFeet[leg][0]) * smooth;
                    y[leg] = stopStartFeet[leg][1] +
                             (normY - stopStartFeet[leg][1]) * smooth;
                    z[leg] = stopStartFeet[leg][2] +
                             (normZ - stopStartFeet[leg][2]) * smooth;
                }

                Walking_MoveFeet(x[0],y[0],z[0],
                                 x[1],y[1],z[1],
                                 x[2],y[2],z[2],
                                 x[3],y[3],z[3]);

                if (t >= 1.0f) {
                    stopTransitionActive = 0;
                    gait_stopped = 1;
                    if (calibrationLock) calibrationReady = 1;
                }
            }
        } else if (calibrationLock) {
            Walking_MoveFeet(normX,normY,normZ,
                             normX,normY,normZ,
                             normX,normY,normZ,
                             normX,normY,normZ);
            calibrationReady = 1;
        }

        gait_phase = 0.0f;
        return;
    }

    gait_stopped = 0;
    forward = cmdForward * MAX_FORWARD_STEP / 100.0f;
    side = cmdSide * MAX_SIDE_STEP / 100.0f;
    turn = cmdTurn * MAX_TURN_STEP / 100.0f;

    lift = STEP_HEIGHT *
           fmaxf(fabsf(cmdForward),fmaxf(fabsf(cmdSide),fabsf(cmdTurn))) / 100.0f;

    gait_phase += dt / STEP_PERIOD;
    while (gait_phase >= 1.0f) gait_phase -= 1.0f;

    phaseA = gait_phase;
    phaseB = gait_phase + 0.5f;
    if (phaseB >= 1.0f) phaseB -= 1.0f;

    leg_trajectory(phaseB,side,forward + turn,lift,&xFL,&yFL,&zFL);
    leg_trajectory(phaseA,side,forward - turn,lift,&xFR,&yFR,&zFR);
    leg_trajectory(phaseA,side,forward + turn,lift,&xBL,&yBL,&zBL);
    leg_trajectory(phaseB,side,forward - turn,lift,&xBR,&yBR,&zBR);

    Walking_MoveFeet(xFL,yFL,zFL,
                     xFR,yFR,zFR,
                     xBL,yBL,zBL,
                     xBR,yBR,zBR);
}

void stand(void)
{
    if (calibrationLock) return;

    if (HAL_GetTick() - last_update >= time) {
        float Z = normZ - half_L_body * asinf(-myMPU6050.KalmanAngleX * M_PI / 180.0f);
        float Z1 = normZ - half_L_body * asinf(myMPU6050.KalmanAngleX * M_PI / 180.0f);
        Walking_MoveFeet(normX,normY,Z,normX,normY,Z,
                         normX,normY,Z1,normX,normY,Z1);
        last_update = HAL_GetTick();
    }
}

void move_z(void)
{
    if (calibrationLock) return;

    for (int i=0;i<=offset;i+=3) {
        Walking_MoveFeet(normX,normY,normZ-i,normX,normY,normZ,
                         normX,normY,normZ,normX,normY,normZ+i);
        HAL_Delay(time);
    }
    for (int i=0;i<=offset;i+=3) {
        Walking_MoveFeet(normX,normY,normZ-offset,normX,normY,normZ,
                         normX,normY,normZ,normX,normY,normZ+offset);
        HAL_Delay(time);
    }
    for (int i=offset;i>=0;i-=3) {
        Walking_MoveFeet(normX,normY,normZ-i,normX,normY,normZ,
                         normX,normY,normZ,normX,normY,normZ+i);
        HAL_Delay(time);
    }
    for (int i=offset;i>=0;i-=3) {
        Walking_MoveFeet(normX,normY,normZ,normX,normY,normZ,
                         normX,normY,normZ,normX,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=0;i<=offset;i+=3) {
        Walking_MoveFeet(normX,normY,normZ,normX,normY,normZ+i,
                         normX,normY,normZ-i,normX,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=0;i<=offset;i+=3) {
        Walking_MoveFeet(normX,normY,normZ,normX,normY,normZ+offset,
                         normX,normY,normZ-offset,normX,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=offset;i>=0;i-=3) {
        Walking_MoveFeet(normX,normY,normZ,normX,normY,normZ+i,
                         normX,normY,normZ-i,normX,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=offset;i>=0;i-=3) {
        Walking_MoveFeet(normX,normY,normZ,normX,normY,normZ,
                         normX,normY,normZ,normX,normY,normZ);
        HAL_Delay(time);
    }
}

void move_x(void)
{
    if (calibrationLock) return;

    for (int i=0;i<=offset;i+=3) {
        Walking_MoveFeet(normX-i,normY,normZ,normX,normY,normZ,
                         normX,normY,normZ,normX+i,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=0;i<=offset;i+=3) {
        Walking_MoveFeet(normX-offset,normY,normZ,normX,normY,normZ,
                         normX,normY,normZ,normX+offset,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=offset;i>=0;i-=3) {
        Walking_MoveFeet(normX-i,normY,normZ,normX,normY,normZ,
                         normX,normY,normZ,normX+i,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=offset;i>=0;i-=3) {
        Walking_MoveFeet(normX,normY,normZ,normX,normY,normZ,
                         normX,normY,normZ,normX,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=0;i<=offset;i+=3) {
        Walking_MoveFeet(normX,normY,normZ,normX+i,normY,normZ,
                         normX-i,normY,normZ,normX,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=0;i<=offset;i+=3) {
        Walking_MoveFeet(normX,normY,normZ,normX+offset,normY,normZ,
                         normX-offset,normY,normZ,normX,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=offset;i>=0;i-=3) {
        Walking_MoveFeet(normX,normY,normZ,normX+i,normY,normZ,
                         normX-i,normY,normZ,normX,normY,normZ);
        HAL_Delay(time);
    }
    for (int i=offset;i>=0;i-=3) {
        Walking_MoveFeet(normX,normY,normZ,normX,normY,normZ,
                         normX,normY,normZ,normX,normY,normZ);
        HAL_Delay(time);
    }
}

void stop_move(void)
{
    if (calibrationLock) return;
    Walking_MoveFeet(normX,normY,normZ,normX,normY,normZ,
                     normX,normY,normZ,normX,normY,normZ);
    HAL_Delay(time);
}

void angles_sensors_Read_All(void)
{
    MPU6050_Read_All(&hi2c2,&myMPU6050);
}
