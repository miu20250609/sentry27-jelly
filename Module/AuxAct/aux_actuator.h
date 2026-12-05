#ifndef STANDARD_ROBOT_C_AUX_ACTUATOR_H
#define STANDARD_ROBOT_C_AUX_ACTUATOR_H

#include <stdbool.h>
#include "can/bsp_can.h"
#include "robot_config.h"

#if AUX_ACTUATOR_ENABLE
void AUX_Init(CAN_HandleTypeDef* hcan);
void AUX_SetRequest(bool actuate);
void AUX_WheelTask(void);
void AUX_FeedTask(void);
#endif

#endif //STANDARD_ROBOT_C_AUX_ACTUATOR_H
