#ifndef STANDARD_ROBOT_C_NX_H
#define STANDARD_ROBOT_C_NX_H
#include "can/bsp_can.h"
#include "typedef.h"
#include <stdbool.h>

typedef enum
{
    CMD_ID_GIMBAL_CTRL = 0x404,
    CMD_ID_GIMBAL_ANGLE = 0x504,
    CMD_ID_FOLD_STATUS = 0x505,
} nx_cmd_id_t;

typedef struct
{
    bool scan;
    bool actuate;
    fp32 target_yaw;
    fp32 target_pitch;
} nx_motion_cmd_t;

typedef struct
{
    CAN_Instance_t* nx_can;
    nx_motion_cmd_t motion;
    uint32_t update_time;
    uint8_t data_ready;
    uint8_t init;
} nx_ctrl_t;

void NX_Init(CAN_HandleTypeDef *hcan);
void NX_BenchInit(CAN_HandleTypeDef *hcan);
void NX_BenchTask(const void *argument);
enum {
    NX_FOLD_INHIBITED = 1U, NX_FOLD_REQUESTED = 2U, NX_FOLD_PARKED = 4U,
    NX_FOLD_COMPLETE = 8U, NX_UPRIGHT_COMPLETE = 16U, NX_FOLD_PROCESS_ACTIVE = 32U
};
bool NX_SendFoldStatus(uint8_t status);
void NX_SendAngle(const fp32 q[4]);
bool NX_GetMotionCommand(const nx_ctrl_t* nx_ctrl, nx_motion_cmd_t* command);
nx_ctrl_t *Get_NX_Ctrl_Instance(void);

#endif //STANDARD_ROBOT_C_NX_H
