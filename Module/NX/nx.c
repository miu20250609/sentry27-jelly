#include "nx.h"
#include "robot_config.h"
#include <string.h>

#define NX_SCAN_TIMEOUT_MS 200U
#define NX_AIM_TIMEOUT_MS 200U

static nx_ctrl_t nx_instance;

void NX_CtrlCallback(const uint8_t *data, uint32_t id, void* arg);

void NX_Init(CAN_HandleTypeDef *hcan)
{
    if (hcan == NULL || nx_instance.init)
        return;
    memset(&nx_instance, 0, sizeof(nx_ctrl_t));
    nx_instance.nx_can = BSP_CAN_Init(hcan);
    if (nx_instance.nx_can == NULL ||
        BSP_CAN_RegisterStdCallback(nx_instance.nx_can, CMD_ID_GIMBAL_CTRL, NX_CtrlCallback, &nx_instance) != CAN_OK)
        return;
    nx_instance.init = 1;
}

void NX_CtrlCallback(const uint8_t *data, uint32_t id, void *arg)
{
    if (data == NULL || arg == NULL || id != CMD_ID_GIMBAL_CTRL)
        return;
    nx_ctrl_t *nx_ctrl = (nx_ctrl_t *)arg;
    if (!nx_ctrl->init)
        return;
    nx_ctrl->fire = data[0] & 0x01;
    nx_ctrl->scan = (data[0] >> 1) & 0x01;
    const int16_t yaw = (int16_t)(data[1] | (data[2] << 8));
    const int16_t pitch = (int16_t)(data[3] | (data[4] << 8));
    nx_ctrl->target_yaw = (float)yaw / 100.0f;   // 转换为度
    nx_ctrl->target_pitch = (float)pitch / 100.0f; // 转换为度
    nx_ctrl->update_time = HAL_GetTick();
    nx_ctrl->data_ready = 1;
}

bool NX_GetScanRequest(const nx_ctrl_t* nx_ctrl, bool* scan)
{
    if (nx_ctrl == NULL || scan == NULL)
        return false;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool fresh = nx_ctrl->init && nx_ctrl->data_ready &&
                       (uint32_t)(HAL_GetTick() - nx_ctrl->update_time) < NX_SCAN_TIMEOUT_MS;
    *scan = fresh && nx_ctrl->scan;
    __set_PRIMASK(primask);
    return fresh;
}

bool NX_IsAimCommandFresh(const nx_ctrl_t* nx_ctrl)
{
    if (nx_ctrl == NULL)
        return false;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool fresh = nx_ctrl->init && nx_ctrl->data_ready &&
                       (uint32_t)(HAL_GetTick() - nx_ctrl->update_time) < NX_AIM_TIMEOUT_MS;
    __set_PRIMASK(primask);
    return fresh;
}

bool NX_SendFoldStatus(uint8_t status)
{
    if (!nx_instance.init) return false;
    CAN_HandleTypeDef* can = nx_instance.nx_can->handle;
    CAN_TxHeaderTypeDef header = {0};
    header.StdId = CMD_ID_FOLD_STATUS;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 1U;
    uint8_t data[8] = {status};
    uint32_t mailbox;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool sent = HAL_CAN_GetTxMailboxesFreeLevel(can) != 0U &&
                      HAL_CAN_AddTxMessage(can, &header, data, &mailbox) == HAL_OK;
    __set_PRIMASK(primask);
    return sent;
}

void NX_SendAngle(const fp32 q[4])
{
    if (!nx_instance.init) return;
    int16_t q_int[4];
    uint8_t data[8];
    for (int i = 0; i < 4; i++)
    {
        q_int[i] = (int16_t)(q[i] * 10000.0f);
        data[2*i] = q_int[i] & 0xFF;
        data[2*i+1] = (q_int[i] >> 8) & 0xFF;
    }
    BSP_CAN_Transmit(nx_instance.nx_can, CMD_ID_GIMBAL_ANGLE, CAN_ID_STD, data, 8);
}

nx_ctrl_t *Get_NX_Ctrl_Instance(void)
{
    return &nx_instance;
}

#if GIMBAL_CAN_BENCH
enum {
    NX_BENCH_REQUEST_ID = 0x700U,
    NX_BENCH_REPLY_ID = 0x701U,
    NX_BENCH_QUEUE_SIZE = 16U
};

static struct {
    CAN_HandleTypeDef *can;
    uint8_t replies[NX_BENCH_QUEUE_SIZE][8];
    uint16_t received;
    uint8_t read, write, queued;
} nx_bench;

static void NX_BenchReceive(const uint8_t *data, uint32_t id, void *argument)
{
    ++nx_bench.received;
    if (nx_bench.queued == NX_BENCH_QUEUE_SIZE)
        return;

    uint8_t *reply = nx_bench.replies[nx_bench.write];
    memcpy(reply, data, 6U);
    reply[6] = (uint8_t)nx_bench.received;
    reply[7] = (uint8_t)(nx_bench.received >> 8);
    nx_bench.write = (nx_bench.write + 1U) % NX_BENCH_QUEUE_SIZE;
    ++nx_bench.queued;
}

void NX_BenchInit(CAN_HandleTypeDef *hcan)
{
    CAN_Instance_t *can = BSP_CAN_Init(hcan);
    if (BSP_CAN_RegisterStdDataCallback(can, NX_BENCH_REQUEST_ID, 6U,
                                      NX_BenchReceive, NULL) == CAN_OK)
        nx_bench.can = hcan;
}

void NX_BenchTask(const void *argument)
{
    CAN_TxHeaderTypeDef header = {0};
    header.StdId = NX_BENCH_REPLY_ID;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    while (1)
    {
        osDelay(1);
        if (nx_bench.can == NULL || (nx_bench.can->Instance->ESR & CAN_ESR_BOFF) != 0U)
            continue;

        uint32_t mailbox;
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if (nx_bench.queued != 0U && HAL_CAN_GetTxMailboxesFreeLevel(nx_bench.can) != 0U &&
            HAL_CAN_AddTxMessage(nx_bench.can, &header, nx_bench.replies[nx_bench.read], &mailbox) == HAL_OK)
        {
            nx_bench.read = (nx_bench.read + 1U) % NX_BENCH_QUEUE_SIZE;
            --nx_bench.queued;
        }
        __set_PRIMASK(primask);
    }
}
#endif
