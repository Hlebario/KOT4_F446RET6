
#ifndef INC_BLE_ESP32_S3_H_
#define INC_BLE_ESP32_S3_H_

#include <stdint.h>

enum
{
    CAL_CMD_NONE = 0,
    CAL_CMD_ENTER = 1,
    CAL_CMD_SELECT = 2,
    CAL_CMD_ADJUST = 3,
    CAL_CMD_SAVE = 4,
    CAL_CMD_EXIT = 5,
    CAL_CMD_REVERSE = 6
};

extern volatile int8_t robotX;
extern volatile int8_t robotY;
extern volatile int8_t robotTurn;
extern volatile int8_t robotRY;
extern volatile uint8_t robotNewCommand;

extern volatile uint32_t uart2RxCount;
extern volatile uint8_t uart2LastByte;
extern volatile uint32_t packetCount;
extern volatile uint32_t crcErrorCount;
extern volatile uint32_t packetFormatErrorCount;

void RobotControl_Init(void);
void RobotControl_ProcessByte(uint8_t byte);
void Calibration_PostCommand(uint8_t command, uint8_t servo, int8_t delta);

#endif
