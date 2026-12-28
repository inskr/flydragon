#include "control.h"
#include "flight_config.h"
#include "flight_state.h"
#include "mixer.h"
#include "pid.h"
#include "protocol.h"
#include "rc_map.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CHECK(condition)                                                     \
    do {                                                                     \
        if (!(condition)) {                                                  \
            fprintf(stderr, "  check failed at %s:%d: %s\n",                 \
                    __FILE__, __LINE__, #condition);                         \
            return false;                                                    \
        }                                                                    \
    } while (0)

static bool approx(float actual, float expected)
{
    return fabsf(actual - expected) < 0.0001f;
}

static PID_HandleTypeDef make_pid(float kp, float ki, float kd)
{
    PID_InitTypeDef init = {
        .mode = PID_MODE_POSITION,
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .iOutMax = 0.0f,
        .outMax = 0.0f,
        .dAlpha = 0.0f,
        .iSepThres = 0.0f,
    };
    PID_HandleTypeDef pid;
    PID_init(&pid, &init);
    return pid;
}

static void make_frame(uint8_t buf[PROTOCOL_FRAME_SIZE],
                       uint16_t throttle,
                       uint16_t roll_channel,
                       uint16_t pitch_channel,
                       uint16_t yaw_channel,
                       const uint8_t pid_param[6])
{
    uint16_t channel[4] = {throttle, roll_channel, pitch_channel, yaw_channel};
    int i;

    memset(buf, 0, PROTOCOL_FRAME_SIZE);
    for (i = 0; i < 4; i++) {
        buf[2 * i] = (uint8_t)(channel[i] >> 8);
        buf[2 * i + 1] = (uint8_t)channel[i];
    }
    if (pid_param != NULL) {
        memcpy(&buf[8], pid_param, 6);
    }
}

static bool send_frame(control_ctx_t *ctx,
                       uint32_t now_ms,
                       uint16_t throttle,
                       uint16_t roll_channel,
                       uint16_t pitch_channel,
                       uint16_t yaw_channel,
                       const uint8_t pid_param[6])
{
    uint8_t buf[PROTOCOL_FRAME_SIZE];
    make_frame(buf, throttle, roll_channel, pitch_channel, yaw_channel, pid_param);
    return control_on_rc_frame(ctx, buf, now_ms);
}

/* Fifteen 10 Hz state ticks, t=0..1400 ms, ending armed. */
static void arm_control(control_ctx_t *ctx)
{
    static const uint8_t zero_pid[6] = {0};
    uint32_t t;

    for (t = 0; t <= 1400U; t += 100U) {
        (void)send_frame(ctx, t, 1000, 1500, 1500, 1000, zero_pid);
        control_on_imu(ctx, t);
        control_state_task(ctx, t, 0.0f, 0.0f);
    }
}

static void fresh_armed(control_ctx_t *ctx, sensor_snapshot_t *sensor)
{
    control_init(ctx);
    memset(sensor, 0, sizeof(*sensor));
    arm_control(ctx);
}

static bool test_pid_proportional(void)
{
    PID_HandleTypeDef pid = make_pid(2.0f, 0.0f, 0.0f);
    CHECK(approx(PID_calc(&pid, 10.0f, 3.0f, 0.01f), 14.0f));
    return true;
}

static bool test_pid_integral_dt(void)
{
    PID_HandleTypeDef slow = make_pid(0.0f, 2.0f, 0.0f);
    PID_HandleTypeDef fast = make_pid(0.0f, 2.0f, 0.0f);
    CHECK(approx(PID_calc(&slow, 10.0f, 0.0f, 0.1f), 2.0f));
    CHECK(approx(PID_calc(&fast, 10.0f, 0.0f, 0.01f), 0.2f));
    return true;
}

static bool test_pid_integral_clamp(void)
{
    PID_HandleTypeDef pid = make_pid(0.0f, 10.0f, 0.0f);
    pid.iOutMax = 5.0f;
    CHECK(approx(PID_calc(&pid, 10.0f, 0.0f, 1.0f), 5.0f));
    CHECK(approx(PID_calc(&pid, -10.0f, 0.0f, 1.0f), -5.0f));
    return true;
}

static bool test_pid_integral_separation(void)
{
    PID_HandleTypeDef pid = make_pid(0.0f, 1.0f, 0.0f);
    pid.iSepThres = 5.0f;
    CHECK(approx(PID_calc(&pid, 10.0f, 0.0f, 1.0f), 0.0f));
    CHECK(approx(PID_calc(&pid, 4.0f, 0.0f, 1.0f), 4.0f));
    return true;
}

static bool test_pid_derivative_on_measurement(void)
{
    PID_HandleTypeDef pid = make_pid(0.0f, 0.0f, 1.0f);
    CHECK(approx(PID_calc(&pid, 0.0f, 0.0f, 0.1f), 0.0f));
    CHECK(approx(PID_calc(&pid, 10.0f, 0.0f, 0.1f), 0.0f));
    CHECK(approx(PID_calc(&pid, 10.0f, 1.0f, 0.1f), -10.0f));
    return true;
}

static bool test_pid_derivative_filter(void)
{
    PID_HandleTypeDef pid = make_pid(0.0f, 0.0f, 1.0f);
    pid.dAlpha = 0.2f;
    CHECK(approx(PID_calc(&pid, 0.0f, 0.0f, 1.0f), 0.0f));
    CHECK(approx(PID_calc(&pid, 0.0f, 10.0f, 1.0f), -2.0f));
    return true;
}

static bool test_pid_output_clamp(void)
{
    PID_HandleTypeDef pid = make_pid(100.0f, 0.0f, 0.0f);
    pid.outMax = 25.0f;
    CHECK(approx(PID_calc(&pid, 10.0f, 0.0f, 0.01f), 25.0f));
    CHECK(approx(PID_calc(&pid, -10.0f, 0.0f, 0.01f), -25.0f));
    return true;
}

static bool test_pid_invalid_dt(void)
{
    PID_HandleTypeDef pid = make_pid(1.0f, 1.0f, 0.0f);
    float out = PID_calc(&pid, 10.0f, 0.0f, 0.1f);
    CHECK(approx(PID_calc(&pid, 100.0f, 0.0f, 0.0f), out));
    CHECK(approx(PID_calc(&pid, 100.0f, 0.0f, -0.1f), out));
    CHECK(approx(PID_calc(NULL, 1.0f, 0.0f, 0.1f), 0.0f));
    return true;
}

static bool test_pid_clear(void)
{
    PID_HandleTypeDef pid = make_pid(1.0f, 1.0f, 1.0f);
    (void)PID_calc(&pid, 10.0f, 0.0f, 0.1f);
    PID_cleardata(&pid);
    CHECK(approx(pid.out, 0.0f));
    CHECK(approx(pid.iOut, 0.0f));
    CHECK(pid.primed == 0U);
    return true;
}

static bool test_pid_incremental(void)
{
    PID_HandleTypeDef pid = make_pid(1.0f, 1.0f, 0.0f);
    pid.mode = PID_MODE_ADD;
    CHECK(approx(PID_calc(&pid, 10.0f, 0.0f, 0.1f), 11.0f));
    CHECK(approx(PID_calc(&pid, 10.0f, 0.0f, 0.1f), 12.0f));
    return true;
}

static bool test_rc_angle(void)
{
    CHECK(approx(rc_map_to_angle_deg(1500), 0.0f));
    CHECK(approx(rc_map_to_angle_deg(1519), 0.0f));
    CHECK(approx(rc_map_to_angle_deg(2000), 30.0f));
    CHECK(approx(rc_map_to_angle_deg(1000), -30.0f));
    CHECK(approx(rc_map_to_angle_deg(3100), 30.0f));
    CHECK(approx(rc_map_to_angle_deg(900), -30.0f));
    return true;
}

static bool test_rc_rate(void)
{
    CHECK(approx(rc_map_to_rate_dps(1500), 0.0f));
    CHECK(approx(rc_map_to_rate_dps(1750), 71.875f));
    CHECK(approx(rc_map_to_rate_dps(2000), 150.0f));
    CHECK(approx(rc_map_to_rate_dps(1000), -150.0f));
    return true;
}

static bool test_rc_throttle(void)
{
    CHECK(rc_map_to_throttle(900) == FLIGHT_MOTOR_IDLE);
    CHECK(rc_map_to_throttle(1000) == FLIGHT_MOTOR_IDLE);
    CHECK(rc_map_to_throttle(1500) == 529);
    CHECK(rc_map_to_throttle(2000) == FLIGHT_PWM_MAX);
    CHECK(rc_map_to_throttle(3100) == FLIGHT_PWM_MAX);
    return true;
}

static bool test_rc_stick_thresholds(void)
{
    CHECK(rc_map_stick_low(1074));
    CHECK(!rc_map_stick_low(1075));
    CHECK(!rc_map_stick_high(1925));
    CHECK(rc_map_stick_high(1926));
    return true;
}

static bool test_protocol_parse(void)
{
    static const uint8_t pid_param[6] = {15, 1, 2, 40, 3, 4};
    uint8_t buf[PROTOCOL_FRAME_SIZE];
    protocol_frame_t frame;

    make_frame(buf, 1000, 1500, 2000, 3100, pid_param);
    CHECK(protocol_parse_frame(buf, &frame));
    CHECK(frame.channel[0] == 1000U);
    CHECK(frame.channel[1] == 1500U);
    CHECK(frame.channel[2] == 2000U);
    CHECK(frame.channel[3] == 3100U);
    CHECK(approx(frame.pid_param[0], 1.5f));
    CHECK(approx(frame.pid_param[5], 0.4f));
    return true;
}

static bool test_protocol_reject_low(void)
{
    uint8_t buf[PROTOCOL_FRAME_SIZE];
    protocol_frame_t frame;
    int i;

    for (i = 0; i < 4; i++) {
        frame.channel[i] = 1234U;
    }
    make_frame(buf, 899, 1500, 1500, 1500, NULL);
    CHECK(!protocol_parse_frame(buf, &frame));
    CHECK(frame.channel[0] == 1234U);
    CHECK(frame.channel[3] == 1234U);
    return true;
}

static bool test_protocol_reject_high(void)
{
    uint8_t buf[PROTOCOL_FRAME_SIZE];
    protocol_frame_t frame;

    make_frame(buf, 1500, 1500, 1500, 3101, NULL);
    CHECK(!protocol_parse_frame(buf, &frame));
    return true;
}

static bool test_protocol_null(void)
{
    uint8_t buf[PROTOCOL_FRAME_SIZE] = {0};
    protocol_frame_t frame;
    CHECK(!protocol_parse_frame(NULL, &frame));
    CHECK(!protocol_parse_frame(buf, NULL));
    return true;
}

static bool test_mixer_zero(void)
{
    int motor[4];
    mixer_compute(500, 0.0f, 0.0f, 0.0f, motor);
    CHECK(motor[0] == 500 && motor[1] == 500 &&
          motor[2] == 500 && motor[3] == 500);
    return true;
}

static bool test_mixer_signs(void)
{
    int motor[4];

    mixer_compute(500, 100.0f, 0.0f, 0.0f, motor);
    CHECK(motor[0] == 400 && motor[1] == 400 &&
          motor[2] == 600 && motor[3] == 600);

    mixer_compute(500, 0.0f, 100.0f, 0.0f, motor);
    CHECK(motor[0] == 600 && motor[1] == 400 &&
          motor[2] == 400 && motor[3] == 600);

    mixer_compute(500, 0.0f, 0.0f, 100.0f, motor);
    CHECK(motor[0] == 600 && motor[1] == 400 &&
          motor[2] == 600 && motor[3] == 400);
    return true;
}

static bool test_mixer_desaturation_shift(void)
{
    int motor[4];
    mixer_compute(60, 400.0f, 0.0f, 0.0f, motor);
    CHECK(motor[0] == 0 && motor[1] == 0 &&
          motor[2] == 800 && motor[3] == 800);
    return true;
}

static bool test_mixer_desaturation_scale(void)
{
    int motor[4];
    mixer_compute(500, 1000.0f, 1000.0f, 1000.0f, motor);
    CHECK(motor[0] == 998 && motor[1] == 0 &&
          motor[2] == 998 && motor[3] == 998);
    return true;
}

static bool test_mixer_property(void)
{
    static const int throttles[] = {
        0, 1, 60, 100, 250, 499, 500, 750, 900, 998, 999
    };
    long combinations = 0;
    size_t ti;
    int roll;
    int pitch;
    int yaw;
    int i;

    for (ti = 0; ti < sizeof(throttles) / sizeof(throttles[0]); ti++) {
        for (roll = -1200; roll <= 1200; roll += 60) {
            for (pitch = -1200; pitch <= 1200; pitch += 60) {
                for (yaw = -1200; yaw <= 1200; yaw += 60) {
                    int motor[4];
                    mixer_compute(throttles[ti], (float)roll,
                                  (float)pitch, (float)yaw, motor);
                    for (i = 0; i < 4; i++) {
                        CHECK(motor[i] >= 0 && motor[i] <= FLIGHT_PWM_MAX);
                    }
                    combinations++;
                }
            }
        }
    }
    printf("  mixer property: %ld combinations, 0 range violations\n",
           combinations);
    return true;
}

static bool state_tick(flight_state_ctx_t *ctx,
                       uint32_t now_ms,
                       const uint16_t channel[4],
                       float roll_deg,
                       float pitch_deg)
{
    flight_state_notify_rc(ctx, now_ms);
    flight_state_notify_imu(ctx, now_ms);
    return flight_state_task(ctx, now_ms, channel, roll_deg, pitch_deg);
}

static void arm_flight_state(flight_state_ctx_t *ctx)
{
    static const uint16_t arm_channel[4] = {1000, 1500, 1500, 1000};
    uint32_t t;

    flight_state_init(ctx);
    for (t = 0; t <= 1400U; t += 100U) {
        (void)state_tick(ctx, t, arm_channel, 0.0f, 0.0f);
    }
}

static bool test_flight_arm_hold(void)
{
    static const uint16_t arm_channel[4] = {1000, 1500, 1500, 1000};
    flight_state_ctx_t ctx;
    uint32_t t;

    flight_state_init(&ctx);
    for (t = 0; t < 1400U; t += 100U) {
        CHECK(!state_tick(&ctx, t, arm_channel, 0.0f, 0.0f));
        CHECK(ctx.state == FLIGHT_DISARMED);
    }
    CHECK(state_tick(&ctx, 1400U, arm_channel, 0.0f, 0.0f));
    CHECK(ctx.state == FLIGHT_ARMED);
    return true;
}

static bool test_flight_arm_reset(void)
{
    static const uint16_t arm_channel[4] = {1000, 1500, 1500, 1000};
    flight_state_ctx_t ctx;
    uint32_t t;

    flight_state_init(&ctx);
    for (t = 0; t < 1400U; t += 100U) {
        (void)state_tick(&ctx, t, arm_channel, 0.0f, 0.0f);
    }
    CHECK(!state_tick(&ctx, 1400U, arm_channel, 10.0f, 0.0f));
    for (t = 1500U; t < 2900U; t += 100U) {
        CHECK(!state_tick(&ctx, t, arm_channel, 0.0f, 0.0f));
    }
    CHECK(state_tick(&ctx, 2900U, arm_channel, 0.0f, 0.0f));
    return true;
}

static bool test_flight_manual_disarm(void)
{
    static const uint16_t disarm_channel[4] = {1000, 1500, 1500, 2000};
    flight_state_ctx_t ctx;

    arm_flight_state(&ctx);
    CHECK(ctx.state == FLIGHT_ARMED);
    CHECK(!state_tick(&ctx, 1500U, disarm_channel, 0.0f, 0.0f));
    CHECK(ctx.state == FLIGHT_DISARMED);
    return true;
}

static bool test_flight_rc_timeout(void)
{
    static const uint16_t channel[4] = {1500, 1500, 1500, 1500};
    flight_state_ctx_t ctx;

    arm_flight_state(&ctx);
    flight_state_notify_imu(&ctx, 1700U);
    CHECK(!flight_state_task(&ctx, 1700U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FLIGHT_ARMED);

    flight_state_notify_imu(&ctx, 1701U);
    CHECK(!flight_state_task(&ctx, 1701U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FLIGHT_FAILSAFE);
    return true;
}

static bool test_flight_imu_timeout(void)
{
    static const uint16_t channel[4] = {1500, 1500, 1500, 1500};
    flight_state_ctx_t ctx;

    arm_flight_state(&ctx);
    flight_state_notify_rc(&ctx, 1450U);
    CHECK(!flight_state_task(&ctx, 1450U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FLIGHT_ARMED);

    flight_state_notify_rc(&ctx, 1451U);
    CHECK(!flight_state_task(&ctx, 1451U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FLIGHT_FAILSAFE);
    return true;
}

static bool test_flight_failsafe_recovery(void)
{
    static const uint16_t arm_channel[4] = {1000, 1500, 1500, 1000};
    flight_state_ctx_t ctx;

    arm_flight_state(&ctx);
    flight_state_force_failsafe(&ctx);
    CHECK(!state_tick(&ctx, 1500U, arm_channel, 0.0f, 0.0f));
    CHECK(ctx.state == FLIGHT_DISARMED);
    CHECK(!state_tick(&ctx, 1600U, arm_channel, 0.0f, 0.0f));
    CHECK(ctx.state == FLIGHT_DISARMED);
    return true;
}

static bool test_flight_invalid_state(void)
{
    static const uint16_t channel[4] = {1500, 1500, 1500, 1500};
    flight_state_ctx_t ctx;

    flight_state_init(&ctx);
    ctx.state = (flight_state_t)99;
    CHECK(!state_tick(&ctx, 0U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FLIGHT_DISARMED);
    return true;
}

static bool test_control_disarmed_zero(void)
{
    static const uint8_t zero_pid[6] = {0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor = {0};
    int motor[4] = {1, 2, 3, 4};

    control_init(&ctx);
    CHECK(send_frame(&ctx, 0U, 2000, 1500, 1500, 1500, zero_pid));
    control_on_imu(&ctx, 0U);
    control_step(&ctx, &sensor, 0.01f, 0U, motor);
    CHECK(motor[0] == 0 && motor[1] == 0 && motor[2] == 0 && motor[3] == 0);
    return true;
}

static bool test_control_zero_pid_ignored(void)
{
    static const uint8_t zero_pid[6] = {0};
    control_ctx_t ctx;

    control_init(&ctx);
    CHECK(send_frame(&ctx, 0U, 1000, 1500, 1500, 1500, zero_pid));
    CHECK(approx(ctx.rate_roll.kp, FLIGHT_DEF_RATE_KP));
    CHECK(approx(ctx.angle_roll.kp, FLIGHT_DEF_ANGLE_KP));
    return true;
}

static bool test_control_pid_update_disarmed(void)
{
    static const uint8_t pid_param[6] = {20, 1, 1, 50, 2, 1};
    control_ctx_t ctx;

    control_init(&ctx);
    ctx.angle_roll.iOut = 3.0f;
    CHECK(send_frame(&ctx, 0U, 1000, 1500, 1500, 1500, pid_param));
    CHECK(approx(ctx.rate_roll.kp, 2.0f));
    CHECK(approx(ctx.rate_roll.ki, 0.1f));
    CHECK(approx(ctx.rate_yaw.kd, 0.1f));
    CHECK(approx(ctx.angle_pitch.kp, 5.0f));
    CHECK(approx(ctx.angle_pitch.ki, 0.2f));
    CHECK(approx(ctx.angle_roll.iOut, 0.0f));
    return true;
}

static bool test_control_pid_rejected_armed(void)
{
    static const uint8_t pid_param[6] = {30, 2, 0, 60, 0, 0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor;

    fresh_armed(&ctx, &sensor);
    CHECK(ctx.flight.state == FLIGHT_ARMED);
    CHECK(send_frame(&ctx, 1410U, 1500, 1500, 1500, 1500, pid_param));
    CHECK(approx(ctx.rate_roll.kp, FLIGHT_DEF_RATE_KP));
    CHECK(approx(ctx.angle_roll.kp, FLIGHT_DEF_ANGLE_KP));
    return true;
}

static bool test_control_pid_param_range(void)
{
    static const uint8_t pid_param[6] = {201, 0, 0, 50, 0, 0};
    control_ctx_t ctx;

    control_init(&ctx);
    CHECK(send_frame(&ctx, 0U, 1234, 1500, 1500, 1500, pid_param));
    CHECK(ctx.channel[0] == 1234U);
    CHECK(approx(ctx.rate_roll.kp, FLIGHT_DEF_RATE_KP));
    CHECK(approx(ctx.angle_roll.kp, FLIGHT_DEF_ANGLE_KP));
    return true;
}

static bool test_control_invalid_frame_no_refresh(void)
{
    static const uint8_t zero_pid[6] = {0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor;

    fresh_armed(&ctx, &sensor);
    CHECK(send_frame(&ctx, 1410U, 1500, 1500, 1500, 1500, zero_pid));
    CHECK(!send_frame(&ctx, 1600U, 100, 1500, 1500, 1500, zero_pid));
    CHECK(ctx.channel[0] == 1500U);
    CHECK(ctx.flight.rc_last_ms == 1410U);
    return true;
}

static bool test_control_throttle_slew(void)
{
    static const uint8_t zero_pid[6] = {0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor;
    int motor[4];

    fresh_armed(&ctx, &sensor);
    CHECK(send_frame(&ctx, 1410U, 2000, 1500, 1500, 1500, zero_pid));
    control_on_imu(&ctx, 1410U);
    control_step(&ctx, &sensor, 0.01f, 1410U, motor);
    CHECK(motor[0] == 80 && motor[1] == 80 &&
          motor[2] == 80 && motor[3] == 80);

    CHECK(send_frame(&ctx, 1420U, 2000, 1500, 1500, 1500, zero_pid));
    control_on_imu(&ctx, 1420U);
    control_step(&ctx, &sensor, 0.01f, 1420U, motor);
    CHECK(motor[0] == 100 && motor[1] == 100 &&
          motor[2] == 100 && motor[3] == 100);
    return true;
}

static bool test_control_tilt_warn(void)
{
    static const uint8_t small_pid[6] = {1, 0, 0, 1, 0, 0};
    static const uint8_t zero_pid[6] = {0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor = {0};
    int motor[4];
    uint32_t t;

    control_init(&ctx);
    CHECK(send_frame(&ctx, 0U, 1000, 1500, 1500, 1000, small_pid));
    arm_control(&ctx);
    CHECK(ctx.flight.state == FLIGHT_ARMED);

    for (t = 1410U; t <= 1710U; t += 10U) {
        CHECK(send_frame(&ctx, t, 1600, 1500, 1500, 1500, zero_pid));
        control_on_imu(&ctx, t);
        control_step(&ctx, &sensor, 0.01f, t, motor);
    }
    CHECK(motor[0] == 623 && motor[3] == 623);

    sensor.roll_deg = 50.0f;
    for (t = 1720U; t <= 1920U; t += 10U) {
        CHECK(send_frame(&ctx, t, 1600, 1500, 1500, 1500, zero_pid));
        control_on_imu(&ctx, t);
        control_step(&ctx, &sensor, 0.01f, t, motor);
        if (t == 1910U) {
            CHECK(motor[0] == 623 && motor[2] == 623);
        }
    }
    CHECK(motor[0] == 186 && motor[1] == 186 &&
          motor[2] == 186 && motor[3] == 186);
    CHECK(ctx.flight.state == FLIGHT_ARMED);
    return true;
}

static bool test_control_tilt_cut(void)
{
    static const uint8_t zero_pid[6] = {0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor;
    int motor[4];
    uint32_t t;

    fresh_armed(&ctx, &sensor);
    sensor.roll_deg = 80.0f;
    for (t = 1410U; t <= 1610U; t += 10U) {
        CHECK(send_frame(&ctx, t, 1600, 1500, 1500, 1500, zero_pid));
        control_on_imu(&ctx, t);
        control_step(&ctx, &sensor, 0.01f, t, motor);
        if (t == 1600U) {
            CHECK(ctx.flight.state == FLIGHT_ARMED);
        }
    }
    CHECK(ctx.flight.state == FLIGHT_FAILSAFE);
    CHECK(motor[0] == 0 && motor[1] == 0 && motor[2] == 0 && motor[3] == 0);
    return true;
}

static bool test_control_rc_timeout_step(void)
{
    static const uint8_t zero_pid[6] = {0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor;
    int motor[4];

    fresh_armed(&ctx, &sensor);
    CHECK(send_frame(&ctx, 1410U, 1600, 1500, 1500, 1500, zero_pid));
    control_on_imu(&ctx, 1711U);
    control_step(&ctx, &sensor, 0.01f, 1711U, motor);
    CHECK(motor[0] == 0 && motor[1] == 0 && motor[2] == 0 && motor[3] == 0);
    CHECK(ctx.flight.state == FLIGHT_ARMED);
    CHECK(!ctx.flight.rc_valid);
    return true;
}

static bool test_control_imu_timeout_step(void)
{
    static const uint8_t zero_pid[6] = {0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor;
    int motor[4];

    fresh_armed(&ctx, &sensor);
    CHECK(send_frame(&ctx, 1461U, 1600, 1500, 1500, 1500, zero_pid));
    control_step(&ctx, &sensor, 0.01f, 1461U, motor);
    CHECK(motor[0] == 0 && motor[1] == 0 && motor[2] == 0 && motor[3] == 0);
    CHECK(ctx.flight.state == FLIGHT_ARMED);
    CHECK(!ctx.flight.imu_valid);
    return true;
}

static bool test_control_arm_clears_pid(void)
{
    static const uint8_t zero_pid[6] = {0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor = {0};
    int motor[4];
    uint32_t t;
    int i;

    control_init(&ctx);
    sensor.roll_deg = 2.0f;
    CHECK(send_frame(&ctx, 0U, 1500, 1500, 1500, 1500, zero_pid));
    control_on_imu(&ctx, 0U);
    for (i = 0; i < 10; i++) {
        control_step(&ctx, &sensor, 0.01f, 0U, motor);
    }
    CHECK(fabsf(ctx.rate_roll.iOut) > 0.0001f);

    for (t = 100U; t <= 1500U; t += 100U) {
        CHECK(send_frame(&ctx, t, 1000, 1500, 1500, 1000, zero_pid));
        control_on_imu(&ctx, t);
        control_state_task(&ctx, t, 0.0f, 0.0f);
    }
    CHECK(ctx.flight.state == FLIGHT_ARMED);
    CHECK(approx(ctx.rate_roll.iOut, 0.0f));
    CHECK(approx(ctx.rate_roll.out, 0.0f));
    return true;
}

static bool test_control_same_pid_no_clear(void)
{
    static const uint8_t pid_param[6] = {20, 10, 0, 50, 0, 0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor = {0};
    int motor[4];
    float integral;

    control_init(&ctx);
    CHECK(send_frame(&ctx, 0U, 1500, 1500, 1500, 1500, pid_param));
    control_on_imu(&ctx, 0U);
    sensor.roll_deg = 2.0f;
    control_step(&ctx, &sensor, 0.1f, 0U, motor);
    integral = ctx.rate_roll.iOut;
    CHECK(fabsf(integral) > 0.0001f);

    CHECK(send_frame(&ctx, 10U, 1500, 1500, 1500, 1500, pid_param));
    CHECK(approx(ctx.rate_roll.iOut, integral));
    return true;
}

static bool test_control_armed_pid_applies_after_disarm(void)
{
    static const uint8_t zero_pid[6] = {0};
    static const uint8_t pid_param[6] = {30, 2, 0, 60, 0, 0};
    control_ctx_t ctx;
    sensor_snapshot_t sensor;

    fresh_armed(&ctx, &sensor);
    CHECK(send_frame(&ctx, 1410U, 1500, 1500, 1500, 1500, pid_param));
    CHECK(approx(ctx.rate_roll.kp, FLIGHT_DEF_RATE_KP));

    CHECK(send_frame(&ctx, 1500U, 1000, 1500, 1500, 2000, zero_pid));
    control_on_imu(&ctx, 1500U);
    control_state_task(&ctx, 1500U, 0.0f, 0.0f);
    CHECK(ctx.flight.state == FLIGHT_DISARMED);

    CHECK(send_frame(&ctx, 1510U, 1000, 1500, 1500, 1500, pid_param));
    CHECK(approx(ctx.rate_roll.kp, 3.0f));
    CHECK(approx(ctx.angle_roll.kp, 6.0f));
    return true;
}

typedef bool (*test_fn_t)(void);

typedef struct {
    const char *name;
    test_fn_t fn;
} test_case_t;

int main(void)
{
    static const test_case_t tests[] = {
        {"pid_proportional", test_pid_proportional},
        {"pid_integral_dt", test_pid_integral_dt},
        {"pid_integral_clamp", test_pid_integral_clamp},
        {"pid_integral_separation", test_pid_integral_separation},
        {"pid_derivative_on_measurement", test_pid_derivative_on_measurement},
        {"pid_derivative_filter", test_pid_derivative_filter},
        {"pid_output_clamp", test_pid_output_clamp},
        {"pid_invalid_dt", test_pid_invalid_dt},
        {"pid_clear", test_pid_clear},
        {"pid_incremental", test_pid_incremental},
        {"rc_angle", test_rc_angle},
        {"rc_rate", test_rc_rate},
        {"rc_throttle", test_rc_throttle},
        {"rc_stick_thresholds", test_rc_stick_thresholds},
        {"protocol_parse", test_protocol_parse},
        {"protocol_reject_low", test_protocol_reject_low},
        {"protocol_reject_high", test_protocol_reject_high},
        {"protocol_null", test_protocol_null},
        {"mixer_zero", test_mixer_zero},
        {"mixer_signs", test_mixer_signs},
        {"mixer_desaturation_shift", test_mixer_desaturation_shift},
        {"mixer_desaturation_scale", test_mixer_desaturation_scale},
        {"mixer_property", test_mixer_property},
        {"flight_arm_hold", test_flight_arm_hold},
        {"flight_arm_reset", test_flight_arm_reset},
        {"flight_manual_disarm", test_flight_manual_disarm},
        {"flight_rc_timeout", test_flight_rc_timeout},
        {"flight_imu_timeout", test_flight_imu_timeout},
        {"flight_failsafe_recovery", test_flight_failsafe_recovery},
        {"flight_invalid_state", test_flight_invalid_state},
        {"control_disarmed_zero", test_control_disarmed_zero},
        {"control_zero_pid_ignored", test_control_zero_pid_ignored},
        {"control_pid_update_disarmed", test_control_pid_update_disarmed},
        {"control_pid_rejected_armed", test_control_pid_rejected_armed},
        {"control_pid_param_range", test_control_pid_param_range},
        {"control_invalid_frame_no_refresh", test_control_invalid_frame_no_refresh},
        {"control_throttle_slew", test_control_throttle_slew},
        {"control_tilt_warn", test_control_tilt_warn},
        {"control_tilt_cut", test_control_tilt_cut},
        {"control_rc_timeout_step", test_control_rc_timeout_step},
        {"control_imu_timeout_step", test_control_imu_timeout_step},
        {"control_arm_clears_pid", test_control_arm_clears_pid},
        {"control_same_pid_no_clear", test_control_same_pid_no_clear},
        {"control_armed_pid_applies_after_disarm",
         test_control_armed_pid_applies_after_disarm},
    };
    size_t i;
    int failures = 0;

    for (i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
        bool ok = tests[i].fn();
        printf("%s %s\n", ok ? "PASS" : "FAIL", tests[i].name);
        if (!ok) {
            failures++;
        }
    }

    printf("%zu tests, %d failure(s)\n",
           sizeof(tests) / sizeof(tests[0]), failures);
    return failures == 0 ? 0 : 1;
}
