#ifndef STANDARD_ROBOT_C_HI12_H
#define STANDARD_ROBOT_C_HI12_H
#include <stdbool.h>
#include "typedef.h"
#include "usart/bsp_uart.h"

#pragma pack(push, 1)
typedef struct {
    uint8_t header[6];
    uint8_t tag;
    uint16_t main_status;
    int8_t temperature;
    float air_pressure;
    uint32_t system_time;
    float acc_b[3];
    float gyr_b[3];
    float mag_b[3];
    float roll;
    float pitch;
    float yaw;
    float quat[4];
} SensorDataPacket;
#pragma pack(pop)

typedef struct
{
    UART_Instance_t imu_uart;
    SensorDataPacket imu_data;
    uint32_t update_time;
    uint8_t data_ready;
    uint8_t init;
} hi12_t;

void HI12_Init(UART_HandleTypeDef* uart_handle);
hi12_t* HI12_GetInstance(const UART_HandleTypeDef* uart_handle);
bool HI12_GetInstanceData(const hi12_t* device, SensorDataPacket* data, uint32_t* update_time);

// 常规云台调用沿用 USART1。
hi12_t* Get_HI12_Instance(void);
bool HI12_GetData(SensorDataPacket* data, uint32_t* update_time);

#endif //STANDARD_ROBOT_C_HI12_H
