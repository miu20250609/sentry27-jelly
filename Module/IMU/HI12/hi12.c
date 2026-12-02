#include "hi12.h"
#include <math.h>
#include <string.h>
#include "crc.h"

#define HI12_HEADER_SIZE 6U
#define HI12_PAYLOAD_SIZE 76U
#define HI12_FRAME_SIZE (HI12_HEADER_SIZE + HI12_PAYLOAD_SIZE)

typedef struct
{
    hi12_t device;
    uint8_t rx_buffer[HI12_FRAME_SIZE];
    uint16_t rx_size;
} hi12_receiver_t;

static hi12_receiver_t hi12_uart1;
static hi12_receiver_t hi12_uart6;

static void HI12_ParseBuffer(hi12_receiver_t* receiver)
{
    uint8_t* rx_buffer = receiver->rx_buffer;
    uint16_t rx_size = receiver->rx_size;
    uint16_t consumed = 0;
    while (consumed < rx_size)
    {
        uint8_t* frame = &rx_buffer[consumed];
        const uint16_t available = rx_size - consumed;
        if (frame[0] != 0x5AU)
        {
            consumed++;
            continue;
        }
        if (available < 2U)
            break;
        if (frame[1] != 0xA5U)
        {
            consumed++;
            continue;
        }
        if (available < HI12_HEADER_SIZE)
            break;
        const uint16_t payload_size = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8);
        if (payload_size != HI12_PAYLOAD_SIZE)
        {
            consumed++;
            continue;
        }
        if (available < HI12_FRAME_SIZE)
            break;

        uint16_t crc = 0;
        crc16_update(&crc, frame, 4);
        crc16_update(&crc, frame + HI12_HEADER_SIZE, payload_size);
        const uint16_t expected = (uint16_t)frame[4] | ((uint16_t)frame[5] << 8);
        if (crc != expected || frame[6] != 0x91U)
        {
            consumed++;
            continue;
        }

        SensorDataPacket sample;
        memcpy(&sample, frame, sizeof(sample));
        if (isfinite(sample.yaw) && isfinite(sample.pitch) && isfinite(sample.roll) &&
            sample.yaw >= -180.0f && sample.yaw <= 180.0f &&
            sample.pitch >= -90.0f && sample.pitch <= 90.0f)
        {
            receiver->device.imu_data = sample;
            receiver->device.update_time = HAL_GetTick();
            receiver->device.data_ready = 1;
        }
        consumed += HI12_FRAME_SIZE;
    }
    if (consumed != 0U)
    {
        rx_size -= consumed;
        memmove(rx_buffer, &rx_buffer[consumed], rx_size);
    }
    receiver->rx_size = rx_size;
}

static void HI12_Receive(hi12_receiver_t* receiver, const uint8_t* data, uint16_t length)
{
    if (!receiver->device.init || data == NULL)
        return;
    for (uint16_t offset = 0; offset < length;)
    {
        uint16_t copy_size = sizeof(receiver->rx_buffer) - receiver->rx_size;
        if (copy_size > length - offset)
            copy_size = length - offset;
        memcpy(&receiver->rx_buffer[receiver->rx_size], &data[offset], copy_size);
        receiver->rx_size += copy_size;
        offset += copy_size;
        HI12_ParseBuffer(receiver);
    }
}

static void HI12_RxUart1(uint8_t* data, uint16_t length)
{
    HI12_Receive(&hi12_uart1, data, length);
}

static void HI12_RxUart6(uint8_t* data, uint16_t length)
{
    HI12_Receive(&hi12_uart6, data, length);
}

hi12_t* HI12_GetInstance(const UART_HandleTypeDef* uart_handle)
{
    if (uart_handle == NULL)
        return NULL;
    if (uart_handle->Instance == USART1)
        return &hi12_uart1.device;
    if (uart_handle->Instance == USART6)
        return &hi12_uart6.device;
    return NULL;
}

void HI12_Init(UART_HandleTypeDef* uart_handle)
{
    hi12_t* device = HI12_GetInstance(uart_handle);
    if (device == NULL || device->init)
        return;

    const UART_RxCallback_t callback = uart_handle->Instance == USART1 ?
                                       HI12_RxUart1 : HI12_RxUart6;
    if (BSP_UART_Init(&device->imu_uart, uart_handle, 115200, callback,
                      NULL, 0, RX_BUFFER_SIZE) == UART_OK)
        device->init = 1;
}

hi12_t* Get_HI12_Instance(void)
{
    return &hi12_uart1.device;
}

bool HI12_GetInstanceData(const hi12_t* device, SensorDataPacket* data, uint32_t* update_time)
{
    if (device == NULL || data == NULL || update_time == NULL)
        return false;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool ready = device->data_ready != 0U;
    if (ready)
    {
        *data = device->imu_data;
        *update_time = device->update_time;
    }
    __set_PRIMASK(primask);
    return ready;
}

bool HI12_GetData(SensorDataPacket* data, uint32_t* update_time)
{
    return HI12_GetInstanceData(Get_HI12_Instance(), data, update_time);
}
