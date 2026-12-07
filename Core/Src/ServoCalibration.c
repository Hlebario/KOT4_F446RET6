#include "ServoCalibration.h"
#include "fatfs.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

float servoOffset[12] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
uint8_t servoReverse[12] = {0};

//float servoAngle[12] = {90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90, 90};
uint8_t selectedServo = 0;
static char filePath[32];

FRESULT ServoCalibration_Init(void)
{
    FRESULT result;
    if (retSD != 0)
        return FR_NOT_READY;
    result = f_mount(&SDFatFS, (TCHAR const*)SDPath, 1);
    if (result != FR_OK)
        return result;
    snprintf(filePath, sizeof(filePath), "%sservo.cfg", SDPath);
    result = ServoCalibration_Load();
    if (result == FR_NO_FILE || result == FR_INVALID_OBJECT)
    {
        for (int i = 0; i < 12; i++)
            servoOffset[i] = 0.0f;
        return ServoCalibration_Save();
    }
    return result;
}

FRESULT ServoCalibration_Load(void)
{
    FRESULT result;
    UINT bytesRead;
    char buffer[256];
    char *ptr;
    char *end;
    char *section;
    float tempOffset[12];
    uint8_t tempReverse[12] = {0};

    result = f_open(&SDFile, filePath, FA_READ);
    if (result != FR_OK)
        return result;

    result = f_read(&SDFile, buffer, sizeof(buffer) - 1, &bytesRead);
    f_close(&SDFile);

    if (result != FR_OK)
        return result;

    buffer[bytesRead] = '\0';

    /* Ищем блок калибровочных коэффициентов */
    section = strstr(buffer, "Calibration coefficients");

    if (section != NULL)
    {
        ptr = section + strlen("Calibration coefficients");
    }
    else
    {
        /* Поддержка старого формата без заголовков */
        ptr = buffer;
    }

    /* Читаем 12 калибровочных коэффициентов */
    for (int i = 0; i < 12; i++)
    {
        long value = strtol(ptr, &end, 10);

        if (ptr == end || value < -18000 || value > 18000)
            return FR_INVALID_OBJECT;

        tempOffset[i] = value / 100.0f;
        ptr = end;
    }

    /* Ищем блок реверса */
    section = strstr(buffer, "servo reverse flags");

    if (section != NULL)
    {
        ptr = section + strlen("servo reverse flags");

        for (int i = 0; i < 12; i++)
        {
            long value = strtol(ptr, &end, 10);

            if (ptr == end || (value != 0 && value != 1))
                return FR_INVALID_OBJECT;

            tempReverse[i] = (uint8_t)value;
            ptr = end;
        }
    }
    else
    {
        /* Старый файл без флагов реверса */
        tempReverse[0] = 0;
    }

    for (int i = 0; i < 12; i++)
    {
        servoOffset[i] = tempOffset[i];
        servoReverse[i] = tempReverse[i];
    }

    return FR_OK;
}

FRESULT ServoCalibration_Save(void)
{
    FRESULT result;
    UINT bytesWritten;
    char buffer[256];
    int length = 0;
    int written;

    /* Заголовок калибровочных коэффициентов */
    written = snprintf(buffer + length, sizeof(buffer) - length,
                       "Calibration coefficients\n");
    if (written < 0 || written >= (int)(sizeof(buffer) - length))
        return FR_INVALID_PARAMETER;
    length += written;

    /* Запись 12 коэффициентов */
    for (int i = 0; i < 12; i++)
    {
        int value = (int)(servoOffset[i] * 100.0f +
                         (servoOffset[i] >= 0 ? 0.5f : -0.5f));

        written = snprintf(buffer + length, sizeof(buffer) - length,
                           "%d\n", value);

        if (written < 0 || written >= (int)(sizeof(buffer) - length))
            return FR_INVALID_PARAMETER;

        length += written;
    }

    /* Заголовок реверса */
    written = snprintf(buffer + length, sizeof(buffer) - length,
                       "\nservo reverse flags\n");

    if (written < 0 || written >= (int)(sizeof(buffer) - length))
        return FR_INVALID_PARAMETER;

    length += written;

    /* Запись 12 флагов реверса */
    for (int i = 0; i < 12; i++)
    {
        written = snprintf(buffer + length, sizeof(buffer) - length,
                           "%u\n", servoReverse[i] ? 1U : 0U);

        if (written < 0 || written >= (int)(sizeof(buffer) - length))
            return FR_INVALID_PARAMETER;

        length += written;
    }

    /* Сохранение файла */
    result = f_open(&SDFile, filePath, FA_CREATE_ALWAYS | FA_WRITE);
    if (result != FR_OK)
        return result;

    result = f_write(&SDFile, buffer, length, &bytesWritten);

    if (result == FR_OK && bytesWritten != (UINT)length)
        result = FR_DISK_ERR;

    if (result == FR_OK)
        result = f_sync(&SDFile);

    FRESULT closeResult = f_close(&SDFile);

    if (result == FR_OK)
        result = closeResult;

    if (result != FR_OK)
        return result;

    /* Проверка записанного файла */
    result = f_open(&SDFile, filePath, FA_READ);
    if (result != FR_OK)
        return result;

    if (f_size(&SDFile) != (FSIZE_t)length)
        result = FR_DISK_ERR;

    f_close(&SDFile);

    return result;
}

/*void ServoCalibration_SetAngle(uint8_t servo, float angle)
{
    if (servo >= 12 || angle < 0.0f || angle > 180.0f) return;
    servoAngle[servo] = angle;
    PCA9685_SetServoAngle(servo, angle);
}*/
