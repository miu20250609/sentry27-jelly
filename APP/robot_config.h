/* 板型由 Keil 配置或 CMake 的 SENTRY_BUILD_CHASSIS 选择。 */
#ifndef STANDARD_ROBOT_C_ROBOT_CONFIG_H
#define STANDARD_ROBOT_C_ROBOT_CONFIG_H

// 底盘 NUC 控制来源：1 = CAN2，0 = USART6。
#ifndef NUC_USE_CAN
#define NUC_USE_CAN 1
#endif

// 底盘仅接 USART1 和 CAN2 联调时置 1，恢复整车控制前改回 0。
#ifndef CHASSIS_COMM_ONLY
#define CHASSIS_COMM_ONLY 0
#endif
#if CHASSIS_COMM_ONLY != 0 && CHASSIS_COMM_ONLY != 1
#error "CHASSIS_COMM_ONLY must be 0 or 1"
#endif

// 云台 CAN2 通信台架，仅运行回显和灯效。
#ifndef GIMBAL_CAN_BENCH
#define GIMBAL_CAN_BENCH 0
#endif

// 双 HI12 台架，仅收 USART1/USART6 姿态数据，优先于板型选择。
#ifndef GIMBAL_HI12_BENCH
#define GIMBAL_HI12_BENCH 0
#endif

// 选择 VOFA 接口，观测变量在各板 debug() 的发送数组中修改。
#define VOFA_PORT_OFF 0
#define VOFA_PORT_UART1 1
#define VOFA_PORT_UART6 6

#ifndef GIMBAL_VOFA_PORT
//#define GIMBAL_VOFA_PORT VOFA_PORT_UART1
//#define GIMBAL_VOFA_PORT VOFA_PORT_UART6
#define GIMBAL_VOFA_PORT VOFA_PORT_OFF
#endif

#ifndef CHASSIS_VOFA_PORT
#define CHASSIS_VOFA_PORT VOFA_PORT_UART6
//#define CHASSIS_VOFA_PORT VOFA_PORT_OFF
#endif

#if GIMBAL_VOFA_PORT != VOFA_PORT_OFF && GIMBAL_VOFA_PORT != VOFA_PORT_UART1 && GIMBAL_VOFA_PORT != VOFA_PORT_UART6
#error "GIMBAL_VOFA_PORT must be OFF, UART1 or UART6"
#endif
#if CHASSIS_VOFA_PORT != VOFA_PORT_OFF && CHASSIS_VOFA_PORT != VOFA_PORT_UART6
#error "CHASSIS_VOFA_PORT supports OFF or UART6"
#endif
#if CHASSIS_VOFA_PORT != VOFA_PORT_OFF && !NUC_USE_CAN
#error "Chassis UART6 VOFA requires NUC control over CAN"
#endif

// 辅助执行机构模块（轮组与送料电机）：0 不接入，1 接入。
#ifndef AUX_ACTUATOR_ENABLE
#define AUX_ACTUATOR_ENABLE 1
#endif

#ifndef MADE_BY_CMAKE

//#define USE_CBOARD_IMU
#ifndef CHASSIS
#define CHASSIS
#endif
//#define GIMBAL
#ifndef OMNI
#define OMNI
#endif

#endif

#endif //STANDARD_ROBOT_C_ROBOT_CONFIG_H
