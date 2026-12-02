#include "task_init.h"
#include "cmsis_os.h"
#include "chassis.h"
#include "gimbal.h"
#include "daemon.h"
#include "module_init.h"
#include "robot_config.h"
osThreadId chassis_taskHandle;
osThreadId gimbal_taskHandle;
osThreadId daemon_taskHandle;
void task_init()
{

#if GIMBAL_HI12_BENCH
    // HI12 由 UART DMA 中断接收，无需创建控制任务。
#elif defined(CHASSIS)
    osThreadDef(ChassisTask, Chassis_Task, osPriorityNormal, 0, 256);
    chassis_taskHandle = osThreadCreate(osThread(ChassisTask), NULL);
#elif GIMBAL_CAN_BENCH
    osThreadDef(GimbalBenchTask, NX_BenchTask, osPriorityNormal, 0, 128);
    gimbal_taskHandle = osThreadCreate(osThread(GimbalBenchTask), NULL);
#else
    osThreadDef(GimbalTask, Gimbal_Task, osPriorityNormal, 0, 256);
    gimbal_taskHandle = osThreadCreate(osThread(GimbalTask), NULL);
#endif

    osThreadDef(DaemonTask, Daemon_Task, osPriorityLow, 0, 128);
    daemon_taskHandle = osThreadCreate(osThread(DaemonTask), NULL);

}
