#include "aux_actuator.h"

#if AUX_ACTUATOR_ENABLE

#include "motor/DJI/M3508/m3508.h"
#include "motor/DJI/M2006/m2006.h"
#include "pid.h"

#define AUX_WHEEL_SPEED_MAX 5000
#define AUX_WHEEL_READY_SPEED 3000
#define AUX_FEED_SPEED_MAX 1000

static const pid_config wheel_pid_config = {.mode = PID_POSITION, .kp = 3.0f, .ki = 0.0f, .kd = 1.0f, .max_out = 16000.0f, .max_iout = 3000.0f,
    .out_limit_delta_P = 1000.0f, .out_limit_delta_N = 4000.0f, .deadzone = 0.0f};
static const pid_config feed_pid_config = {.mode = PID_POSITION, .kp = 8.0f, .ki = 0.0f, .kd = 0.0f, .max_out = 16000.0f, .max_iout = 3000.0f,
    .out_limit_delta_P = 1000.0f, .out_limit_delta_N = 4000.0f, .deadzone = 0.0f};

typedef struct
{
    pid_t pid;
    int16_t given_speed;
    fp32 out;
} aux_motor_ctrl_t;

typedef struct
{
    aux_motor_ctrl_t wheel[2];
    aux_motor_ctrl_t feed;
    m3508_instance* wheel_motor;
    m2006_instance* feed_motor;
    uint8_t actuate;
    uint8_t spin_enable;
    uint8_t ready;
    uint8_t init;
} aux_ctrl_t;

static aux_ctrl_t aux;

void AUX_Init(CAN_HandleTypeDef* hcan)
{
    if (aux.init)
        return;
    m3508_init(hcan, M3508_TX_1, 2);
    m2006_init(hcan, M2006_TX_2, 1);
    aux.wheel_motor = Get_M3508_Ptr(M3508_TX_1);
    aux.feed_motor = Get_M2006_Ptr(M2006_TX_2);
    PID_init(&aux.wheel[0].pid, wheel_pid_config);
    PID_init(&aux.wheel[1].pid, wheel_pid_config);
    PID_init(&aux.feed.pid, feed_pid_config);
    aux.init = 1;
}

void AUX_SetRequest(bool actuate)
{
    if (!aux.init)
        return;
    aux.actuate = actuate ? 1U : 0U;
    aux.spin_enable = aux.actuate;
}

void AUX_WheelTask(void)
{
    if (!aux.init)
        return;
    aux.wheel[0].given_speed = aux.spin_enable ? AUX_WHEEL_SPEED_MAX : 0;
    aux.wheel[1].given_speed = aux.spin_enable ? -AUX_WHEEL_SPEED_MAX : 0;
    PID_calc(&aux.wheel[0].pid, aux.wheel_motor->ecd[0].speed, aux.wheel[0].given_speed);
    PID_calc(&aux.wheel[1].pid, aux.wheel_motor->ecd[1].speed, aux.wheel[1].given_speed);
    aux.wheel[0].out = aux.wheel[0].pid.out[0];
    aux.wheel[1].out = aux.wheel[1].pid.out[0];
    int16_t iq[4] = {(int16_t)aux.wheel[0].out, (int16_t)aux.wheel[1].out, 0, 0};
    m3508_ctrl(aux.wheel_motor, iq);
}

void AUX_FeedTask(void)
{
    if (!aux.init)
        return;
    aux.ready = aux.spin_enable &&
        aux.wheel_motor->ecd[0].speed > AUX_WHEEL_READY_SPEED &&
        aux.wheel_motor->ecd[1].speed < -AUX_WHEEL_READY_SPEED;
    aux.feed.given_speed = (aux.actuate && aux.ready) ? AUX_FEED_SPEED_MAX : 0;
    PID_calc(&aux.feed.pid, aux.feed_motor->ecd[0].speed, aux.feed.given_speed);
    aux.feed.out = aux.feed.pid.out[0];
    int16_t iq[4] = {(int16_t)aux.feed.out, 0, 0, 0};
    m2006_ctrl(aux.feed_motor, iq);
}

#endif
