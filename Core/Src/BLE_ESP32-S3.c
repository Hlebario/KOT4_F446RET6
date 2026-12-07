
#include "main.h"
#include "usart.h"
#include "BLE_ESP32-S3.h"
#include <stdint.h>
#include "i2c.h"

#define RX_PACKET_MAX_SIZE 11

static uint8_t rxPacket[RX_PACKET_MAX_SIZE];
static uint8_t rxIndex = 0;
static uint8_t expectedPacketSize = 0;

extern uint8_t rxByte;

volatile int8_t robotX = 0;
volatile int8_t robotY = 0;
volatile int8_t robotTurn = 0;
volatile int8_t robotRY = 0;
volatile uint8_t robotNewCommand = 0;

volatile uint32_t uart2RxCount = 0;
volatile uint8_t uart2LastByte = 0;
volatile uint32_t packetCount = 0;
volatile uint32_t crcErrorCount = 0;
volatile uint32_t packetFormatErrorCount = 0;

static uint16_t crc16(const uint8_t *data, uint8_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 1) crc = (crc >> 1) ^ 0xA001;
            else crc >>= 1;
        }
    }
    return crc;
}

void RobotControl_Init(void)
{
    rxIndex = 0;
    expectedPacketSize = 0;
    HAL_UART_Receive_IT(&huart2, &rxByte, 1);
}

void RobotControl_ProcessByte(uint8_t byte)
{
    if (rxIndex == 0) {
        if (byte == 0xA5) rxPacket[rxIndex++] = byte;
        return;
    }

    if (rxIndex == 1) {
        if (byte == 0x5A) rxPacket[rxIndex++] = byte;
        else {
            rxIndex = (byte == 0xA5) ? 1 : 0;
            if (rxIndex) rxPacket[0] = 0xA5;
        }
        return;
    }

    if (rxIndex >= RX_PACKET_MAX_SIZE) {
        rxIndex = 0;
        expectedPacketSize = 0;
        packetFormatErrorCount++;
        return;
    }

    rxPacket[rxIndex++] = byte;

    if (rxIndex == 4) {
        if (rxPacket[3] > 4) {
            rxIndex = 0;
            expectedPacketSize = 0;
            packetFormatErrorCount++;
            return;
        }
        expectedPacketSize = 7 + rxPacket[3];
    }

    if (expectedPacketSize == 0 || rxIndex < expectedPacketSize) return;

    uint8_t type = rxPacket[2];
    uint8_t length = rxPacket[3];
    uint8_t *data = &rxPacket[5];
    uint8_t crcIndex = 5 + length;

    uint16_t receivedCRC = (uint16_t)rxPacket[crcIndex] |
                           ((uint16_t)rxPacket[crcIndex + 1] << 8);
    uint16_t calculatedCRC = crc16(&rxPacket[2], 3 + length);

    rxIndex = 0;
    expectedPacketSize = 0;

    if (receivedCRC != calculatedCRC) {
        crcErrorCount++;
        return;
    }

    packetCount++;

    switch (type) {
        case 0x01:
            if (length != 4) {
                packetFormatErrorCount++;
                return;
            }
            robotX = (int8_t)data[0];
            robotY = (int8_t)data[1];
            robotTurn = (int8_t)data[2];
            robotRY = (int8_t)data[3];
            robotNewCommand = 1;
            break;

        case 0x02:
            if (length != 0) {
                packetFormatErrorCount++;
                return;
            }
            robotX = 0;
            robotY = 0;
            robotTurn = 0;
            robotRY = 0;
            robotNewCommand = 1;
            break;

        case 0x03:
            if (length != 4)
            {
                packetFormatErrorCount++;
                break;
            }

            if (data[0] < CAL_CMD_ENTER || data[0] > CAL_CMD_REVERSE)
            {
                packetFormatErrorCount++;
                break;
            }

            if ((data[0] == CAL_CMD_SELECT ||
                 data[0] == CAL_CMD_ADJUST ||
                 data[0] == CAL_CMD_REVERSE) && data[1] >= 12)
            {
                packetFormatErrorCount++;
                break;
            }

            Calibration_PostCommand(data[0], data[1], (int8_t)data[2]);
            packetCount++;
            break;
    }
}
