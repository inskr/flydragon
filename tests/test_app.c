#include "fc_ctrl.h"
#include "fc_config.h"
#include "fc_state.h"
#include "fc_telemetry.h"
#include "gyro_cal.h"
#include "scheduler.h"
#include "mixer.h"
#include "pid.h"
#include "rc_parser.h"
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

static uint8_t test_seq;

static void make_frame(uint8_t buf[RC_FRAME_SIZE],
                       uint16_t throttle,
                       uint16_t roll_channel,
                       uint16_t pitch_channel,
                       uint16_t yaw_channel,
                       const uint8_t pid_param[6])
{
    rc_input_t frame;

    memset(&frame, 0, sizeof(frame));
    frame.seq = test_seq++;
    frame.channel[0] = throttle;
    frame.channel[1] = roll_channel;
    frame.channel[2] = pitch_channel;
    frame.channel[3] = yaw_channel;
    if (pid_param != NULL) {
        frame.tune_axis = RC_TUNE_RATE_ROLL;
        frame.tune_kp = (float)pid_param[0] / 10.0f;
        frame.tune_ki = (float)pid_param[1] / 10.0f;
        frame.tune_kd = (float)pid_param[2] / 10.0f;
    }
    rc_frame_encode(buf, &frame);
}

/*
 * Legacy test helper: pid_param is {rate kp/ki/kd, angle kp/ki/kd} in
 * tenths. Protocol v2 tunes one axis per frame, so this sends five frames
 * (rate roll/pitch/yaw, angle roll/pitch) with the same channels.
 */
static bool send_frame(fc_ctrl_ctx_t *ctx,
                       uint32_t now_ms,
                       uint16_t throttle,
                       uint16_t roll_channel,
                       uint16_t pitch_channel,
                       uint16_t yaw_channel,
                       const uint8_t pid_param[6])
{
    static const rc_tune_axis_t axes[5] = {
        RC_TUNE_RATE_ROLL, RC_TUNE_RATE_PITCH, RC_TUNE_RATE_YAW,
        RC_TUNE_ANGLE_ROLL, RC_TUNE_ANGLE_PITCH
    };
    bool ok = true;
    int i;

    for (i = 0; i < 5; i++) {
        rc_input_t frame;
        uint8_t buf[RC_FRAME_SIZE];

        memset(&frame, 0, sizeof(frame));
        frame.seq = test_seq++;
        frame.channel[0] = throttle;
        frame.channel[1] = roll_channel;
        frame.channel[2] = pitch_channel;
        frame.channel[3] = yaw_channel;
        if (pid_param != NULL) {
            const uint8_t *src = (i < 3) ? &pid_param[0] : &pid_param[3];
            frame.tune_axis = axes[i];
            frame.tune_kp = (float)src[0] / 10.0f;
            frame.tune_ki = (float)src[1] / 10.0f;
            frame.tune_kd = (float)src[2] / 10.0f;
        }
        rc_frame_encode(buf, &frame);
        if (!fc_ctrl_on_rc_frame(ctx, buf, now_ms)) {
            ok = false;
        }
    }
    return ok;
}

/* Fifteen 10 Hz state ticks, t=0..1400 ms, ending armed. */
static void arm_control(fc_ctrl_ctx_t *ctx)
{
    static const uint8_t zero_pid[6] = {0};
    uint32_t t;

    for (t = 0; t <= 1400U; t += 100U) {
        (void)send_frame(ctx, t, 1000, 1500, 1500, 1000, zero_pid);
        fc_ctrl_on_imu(ctx, t);
        fc_ctrl_state_task(ctx, t, 100U, 0.0f, 0.0f);
    }
}

static void fresh_armed(fc_ctrl_ctx_t *ctx, imu_data_t *sensor)
{
    fc_ctrl_init(ctx);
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
    uint8_t buf[RC_FRAME_SIZE];
    rc_input_t frame;

    make_frame(buf, 1000, 1500, 2000, 2100, pid_param);
    CHECK(rc_parser_parse(buf, &frame));
    CHECK(frame.channel[0] == 1000U);
    CHECK(frame.channel[1] == 1500U);
    CHECK(frame.channel[2] == 2000U);
    CHECK(frame.channel[3] == 2100U);
    CHECK(frame.tune_axis == RC_TUNE_RATE_ROLL);
    CHECK(approx(frame.tune_kp, 1.5f));
    CHECK(approx(frame.tune_kd, 0.2f));
    return true;
}

static bool test_protocol_reject_low(void)
{
    uint8_t buf[RC_FRAME_SIZE];
    rc_input_t frame;
    int i;

    for (i = 0; i < 4; i++) {
        frame.channel[i] = 1234U;
    }
    make_frame(buf, 899, 1500, 1500, 1500, NULL);
    CHECK(!rc_parser_parse(buf, &frame));
    CHECK(frame.channel[0] == 1234U);
    CHECK(frame.channel[3] == 1234U);
    return true;
}

static bool test_protocol_reject_high(void)
{
    uint8_t buf[RC_FRAME_SIZE];
    rc_input_t frame;

    make_frame(buf, 1500, 1500, 1500, 2101, NULL);
    CHECK(!rc_parser_parse(buf, &frame));
    return true;
}

static bool test_protocol_null(void)
{
    uint8_t buf[RC_FRAME_SIZE] = {0};
    rc_input_t frame;
    CHECK(!rc_parser_parse(NULL, &frame));
    CHECK(!rc_parser_parse(buf, NULL));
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

static bool state_tick(fc_state_ctx_t *ctx,
                       uint32_t now_ms,
                       const uint16_t channel[4],
                       float roll_deg,
                       float pitch_deg)
{
    fc_state_notify_rc(ctx, now_ms);
    fc_state_notify_imu(ctx, now_ms);
    return fc_state_task(ctx, now_ms, 100U, channel, roll_deg, pitch_deg);
}

static void arm_flight_state(fc_state_ctx_t *ctx)
{
    static const uint16_t arm_channel[4] = {1000, 1500, 1500, 1000};
    uint32_t t;

    fc_state_init(ctx);
    for (t = 0; t <= 1400U; t += 100U) {
        (void)state_tick(ctx, t, arm_channel, 0.0f, 0.0f);
    }
}

static bool test_flight_arm_hold(void)
{
    static const uint16_t arm_channel[4] = {1000, 1500, 1500, 1000};
    fc_state_ctx_t ctx;
    uint32_t t;

    fc_state_init(&ctx);
    for (t = 0; t < 1400U; t += 100U) {
        CHECK(!state_tick(&ctx, t, arm_channel, 0.0f, 0.0f));
        CHECK(ctx.state == FC_DISARMED);
    }
    CHECK(state_tick(&ctx, 1400U, arm_channel, 0.0f, 0.0f));
    CHECK(ctx.state == FC_ARMED);
    return true;
}

static bool test_flight_arm_reset(void)
{
    static const uint16_t arm_channel[4] = {1000, 1500, 1500, 1000};
    fc_state_ctx_t ctx;
    uint32_t t;

    fc_state_init(&ctx);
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
    fc_state_ctx_t ctx;

    arm_flight_state(&ctx);
    CHECK(ctx.state == FC_ARMED);
    CHECK(!state_tick(&ctx, 1500U, disarm_channel, 0.0f, 0.0f));
    CHECK(ctx.state == FC_DISARMED);
    return true;
}

static bool test_flight_rc_timeout(void)
{
    static const uint16_t channel[4] = {1500, 1500, 1500, 1500};
    fc_state_ctx_t ctx;

    arm_flight_state(&ctx);
    fc_state_notify_imu(&ctx, 1700U);
    CHECK(!fc_state_task(&ctx, 1700U, 100U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FC_ARMED);

    fc_state_notify_imu(&ctx, 1701U);
    CHECK(!fc_state_task(&ctx, 1701U, 100U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FC_FAILSAFE);
    return true;
}

static bool test_flight_imu_timeout(void)
{
    static const uint16_t channel[4] = {1500, 1500, 1500, 1500};
    fc_state_ctx_t ctx;

    arm_flight_state(&ctx);
    fc_state_notify_rc(&ctx, 1450U);
    CHECK(!fc_state_task(&ctx, 1450U, 100U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FC_ARMED);

    fc_state_notify_rc(&ctx, 1451U);
    CHECK(!fc_state_task(&ctx, 1451U, 100U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FC_FAILSAFE);
    return true;
}

static bool test_flight_failsafe_recovery(void)
{
    static const uint16_t arm_channel[4] = {1000, 1500, 1500, 1000};
    fc_state_ctx_t ctx;

    arm_flight_state(&ctx);
    fc_state_force_failsafe(&ctx);
    CHECK(!state_tick(&ctx, 1500U, arm_channel, 0.0f, 0.0f));
    CHECK(ctx.state == FC_DISARMED);
    CHECK(!state_tick(&ctx, 1600U, arm_channel, 0.0f, 0.0f));
    CHECK(ctx.state == FC_DISARMED);
    return true;
}

static bool test_flight_invalid_state(void)
{
    static const uint16_t channel[4] = {1500, 1500, 1500, 1500};
    fc_state_ctx_t ctx;

    fc_state_init(&ctx);
    ctx.state = (fc_state_t)99;
    CHECK(!state_tick(&ctx, 0U, channel, 0.0f, 0.0f));
    CHECK(ctx.state == FC_DISARMED);
    return true;
}

static bool test_control_disarmed_zero(void)
{
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor = {0};
    int motor[4] = {1, 2, 3, 4};

    fc_ctrl_init(&ctx);
    CHECK(send_frame(&ctx, 0U, 2000, 1500, 1500, 1500, zero_pid));
    fc_ctrl_on_imu(&ctx, 0U);
    fc_ctrl_step(&ctx, &sensor, 0.01f, 0U, motor);
    CHECK(motor[0] == 0 && motor[1] == 0 && motor[2] == 0 && motor[3] == 0);
    return true;
}

static bool test_control_zero_pid_ignored(void)
{
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;

    fc_ctrl_init(&ctx);
    CHECK(send_frame(&ctx, 0U, 1000, 1500, 1500, 1500, zero_pid));
    CHECK(approx(ctx.rate_roll.kp, FLIGHT_DEF_RATE_KP));
    CHECK(approx(ctx.angle_roll.kp, FLIGHT_DEF_ANGLE_KP));
    return true;
}

static bool test_control_pid_update_disarmed(void)
{
    static const uint8_t pid_param[6] = {20, 1, 1, 50, 2, 1};
    fc_ctrl_ctx_t ctx;

    fc_ctrl_init(&ctx);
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
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor;

    fresh_armed(&ctx, &sensor);
    CHECK(ctx.flight.state == FC_ARMED);
    CHECK(send_frame(&ctx, 1410U, 1500, 1500, 1500, 1500, pid_param));
    CHECK(approx(ctx.rate_roll.kp, FLIGHT_DEF_RATE_KP));
    CHECK(approx(ctx.angle_roll.kp, FLIGHT_DEF_ANGLE_KP));
    return true;
}

static bool test_control_pid_param_range(void)
{
    rc_input_t frame;
    uint8_t buf[RC_FRAME_SIZE];
    fc_ctrl_ctx_t ctx;

    memset(&frame, 0, sizeof(frame));
    frame.channel[0] = 1234;
    frame.channel[1] = 1500;
    frame.channel[2] = 1500;
    frame.channel[3] = 1500;
    frame.tune_axis = RC_TUNE_RATE_ROLL;
    frame.tune_kp = 25.0f; /* Encoder clamps; craft the raw value instead. */
    rc_frame_encode(buf, &frame);
    buf[12] = (uint8_t)(20100U & 0xFFU);
    buf[13] = (uint8_t)(20100U >> 8);
    buf[30] = (uint8_t)rc_crc16(buf, 30U);
    buf[31] = (uint8_t)(rc_crc16(buf, 30U) >> 8);
    fc_ctrl_init(&ctx);
    CHECK(!fc_ctrl_on_rc_frame(&ctx, buf, 0U));
    CHECK(approx(ctx.rate_roll.kp, FLIGHT_DEF_RATE_KP));
    return true;
}

static bool test_control_invalid_frame_no_refresh(void)
{
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor;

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
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor;
    int motor[4];

    fresh_armed(&ctx, &sensor);
    CHECK(send_frame(&ctx, 1410U, 2000, 1500, 1500, 1500, zero_pid));
    fc_ctrl_on_imu(&ctx, 1410U);
    fc_ctrl_step(&ctx, &sensor, 0.01f, 1410U, motor);
    CHECK(motor[0] == 80 && motor[1] == 80 &&
          motor[2] == 80 && motor[3] == 80);

    CHECK(send_frame(&ctx, 1420U, 2000, 1500, 1500, 1500, zero_pid));
    fc_ctrl_on_imu(&ctx, 1420U);
    fc_ctrl_step(&ctx, &sensor, 0.01f, 1420U, motor);
    CHECK(motor[0] == 100 && motor[1] == 100 &&
          motor[2] == 100 && motor[3] == 100);
    return true;
}

static bool test_control_tilt_warn(void)
{
    static const uint8_t small_pid[6] = {1, 0, 0, 1, 0, 0};
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor = {0};
    int motor[4];
    uint32_t t;

    fc_ctrl_init(&ctx);
    CHECK(send_frame(&ctx, 0U, 1000, 1500, 1500, 1000, small_pid));
    arm_control(&ctx);
    CHECK(ctx.flight.state == FC_ARMED);

    for (t = 1410U; t <= 1710U; t += 10U) {
        CHECK(send_frame(&ctx, t, 1600, 1500, 1500, 1500, zero_pid));
        fc_ctrl_on_imu(&ctx, t);
        fc_ctrl_step(&ctx, &sensor, 0.01f, t, motor);
    }
    CHECK(motor[0] == 623 && motor[3] == 623);

    sensor.roll_deg = 50.0f;
    for (t = 1720U; t <= 1920U; t += 10U) {
        CHECK(send_frame(&ctx, t, 1600, 1500, 1500, 1500, zero_pid));
        fc_ctrl_on_imu(&ctx, t);
        fc_ctrl_step(&ctx, &sensor, 0.01f, t, motor);
        if (t == 1910U) {
            CHECK(motor[0] == 623 && motor[2] == 623);
        }
    }
    CHECK(motor[0] == 186 && motor[1] == 186 &&
          motor[2] == 186 && motor[3] == 186);
    CHECK(ctx.flight.state == FC_ARMED);
    return true;
}

static bool test_control_tilt_cut(void)
{
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor;
    int motor[4];
    uint32_t t;

    fresh_armed(&ctx, &sensor);
    sensor.roll_deg = 80.0f;
    for (t = 1410U; t <= 1610U; t += 10U) {
        CHECK(send_frame(&ctx, t, 1600, 1500, 1500, 1500, zero_pid));
        fc_ctrl_on_imu(&ctx, t);
        fc_ctrl_step(&ctx, &sensor, 0.01f, t, motor);
        if (t == 1600U) {
            CHECK(ctx.flight.state == FC_ARMED);
        }
    }
    CHECK(ctx.flight.state == FC_FAILSAFE);
    CHECK(motor[0] == 0 && motor[1] == 0 && motor[2] == 0 && motor[3] == 0);
    return true;
}

static bool test_control_rc_timeout_step(void)
{
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor;
    int motor[4];

    fresh_armed(&ctx, &sensor);
    CHECK(send_frame(&ctx, 1410U, 1600, 1500, 1500, 1500, zero_pid));
    fc_ctrl_on_imu(&ctx, 1711U);
    fc_ctrl_step(&ctx, &sensor, 0.01f, 1711U, motor);
    CHECK(motor[0] == 0 && motor[1] == 0 && motor[2] == 0 && motor[3] == 0);
    CHECK(ctx.flight.state == FC_ARMED);
    CHECK(!ctx.flight.rc_valid);
    return true;
}

static bool test_control_imu_timeout_step(void)
{
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor;
    int motor[4];

    fresh_armed(&ctx, &sensor);
    CHECK(send_frame(&ctx, 1461U, 1600, 1500, 1500, 1500, zero_pid));
    fc_ctrl_step(&ctx, &sensor, 0.01f, 1461U, motor);
    CHECK(motor[0] == 0 && motor[1] == 0 && motor[2] == 0 && motor[3] == 0);
    CHECK(ctx.flight.state == FC_ARMED);
    CHECK(!ctx.flight.imu_valid);
    return true;
}

static bool test_control_arm_clears_pid(void)
{
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor = {0};
    int motor[4];
    uint32_t t;
    int i;

    fc_ctrl_init(&ctx);
    sensor.roll_deg = 2.0f;
    CHECK(send_frame(&ctx, 0U, 1500, 1500, 1500, 1500, zero_pid));
    fc_ctrl_on_imu(&ctx, 0U);
    for (i = 0; i < 10; i++) {
        fc_ctrl_step(&ctx, &sensor, 0.01f, 0U, motor);
    }
    CHECK(fabsf(ctx.rate_roll.iOut) > 0.0001f);

    for (t = 100U; t <= 1500U; t += 100U) {
        CHECK(send_frame(&ctx, t, 1000, 1500, 1500, 1000, zero_pid));
        fc_ctrl_on_imu(&ctx, t);
        fc_ctrl_state_task(&ctx, t, 100U, 0.0f, 0.0f);
    }
    CHECK(ctx.flight.state == FC_ARMED);
    CHECK(approx(ctx.rate_roll.iOut, 0.0f));
    CHECK(approx(ctx.rate_roll.out, 0.0f));
    return true;
}

static bool test_control_same_pid_no_clear(void)
{
    static const uint8_t pid_param[6] = {20, 10, 0, 50, 0, 0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor = {0};
    int motor[4];
    float integral;

    fc_ctrl_init(&ctx);
    CHECK(send_frame(&ctx, 0U, 1500, 1500, 1500, 1500, pid_param));
    fc_ctrl_on_imu(&ctx, 0U);
    sensor.roll_deg = 2.0f;
    fc_ctrl_step(&ctx, &sensor, 0.1f, 0U, motor);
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
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor;

    fresh_armed(&ctx, &sensor);
    CHECK(send_frame(&ctx, 1410U, 1500, 1500, 1500, 1500, pid_param));
    CHECK(approx(ctx.rate_roll.kp, FLIGHT_DEF_RATE_KP));

    CHECK(send_frame(&ctx, 1500U, 1000, 1500, 1500, 2000, zero_pid));
    fc_ctrl_on_imu(&ctx, 1500U);
    fc_ctrl_state_task(&ctx, 1500U, 100U, 0.0f, 0.0f);
    CHECK(ctx.flight.state == FC_DISARMED);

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


static bool test_telemetry_format(void)
{
    fc_ctrl_ctx_t ctx;
    imu_data_t imu = {1.5f, -2.5f, 90.0f, {0, 0, 0}};
    ctrl_out_t out = {{60, 100, 200, 999}};
    char buf[128];
    size_t len;

    fc_ctrl_init(&ctx);
    ctx.channel[0] = 1000;
    ctx.channel[1] = 1500;
    ctx.channel[2] = 1500;
    ctx.channel[3] = 1500;
    len = fc_telemetry_format(buf, sizeof(buf), &ctx, &imu, &out);
    CHECK(len == strlen(buf));
    CHECK(strstr(buf, "st=0 ch=1000,1500,1500,1500") != NULL);
    CHECK(strstr(buf, "mot=60,100,200,999") != NULL);
    return true;
}

static bool test_telemetry_rejects_small_buffer(void)
{
    fc_ctrl_ctx_t ctx;
    imu_data_t imu = {0};
    ctrl_out_t out = {{0}};
    char buf[8];

    fc_ctrl_init(&ctx);
    CHECK(fc_telemetry_format(buf, sizeof(buf), &ctx, &imu, &out) == 0U);
    CHECK(fc_telemetry_format(NULL, 128U, &ctx, &imu, &out) == 0U);
    return true;
}


static bool test_scheduler_rates_10s(void)
{
    scheduler_ctx_t sched;
    uint32_t t;

    scheduler_init(&sched, 0U);
    for (t = 1U; t <= 10000U; t++) {
        (void)scheduler_poll(&sched, t);
    }
    CHECK(sched.exec_count[SCHED_TASK_CONTROL] == 2000U);
    CHECK(sched.exec_count[SCHED_TASK_OUTER] == 1000U);
    CHECK(sched.exec_count[SCHED_TASK_RC] == 500U);
    CHECK(sched.exec_count[SCHED_TASK_SLOW] == 100U);
    CHECK(sched.miss_count[SCHED_TASK_CONTROL] == 0U);
    return true;
}

static bool test_scheduler_miss_no_catchup(void)
{
    scheduler_ctx_t sched;
    uint32_t due;

    scheduler_init(&sched, 0U);
    /* Block the loop for 103 ms: control is ~20 periods behind. */
    due = scheduler_poll(&sched, 103U);
    CHECK((due & SCHED_DUE(SCHED_TASK_CONTROL)) != 0U);
    CHECK(sched.exec_count[SCHED_TASK_CONTROL] == 1U);
    CHECK(sched.miss_count[SCHED_TASK_CONTROL] >= 19U);
    /* Next poll 1 ms later must not burst-run the dropped executions. */
    due = scheduler_poll(&sched, 104U);
    CHECK((due & SCHED_DUE(SCHED_TASK_CONTROL)) == 0U);
    CHECK(sched.exec_count[SCHED_TASK_CONTROL] == 1U);
    return true;
}

static bool test_idle_gate_output_and_freeze(void)
{
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor;
    int motor[4];
    float i_before;
    int i;

    fresh_armed(&ctx, &sensor);
    /* Armed, throttle still at minimum, large attitude error. */
    sensor.roll_deg = 20.0f;
    sensor.gyro_raw[0] = 500;
    (void)send_frame(&ctx, 1500U, 1000, 1900, 1500, 1500, zero_pid);
    fc_ctrl_on_imu(&ctx, 1500U);
    ctx.rate_roll.iOut = 10.0f;
    i_before = ctx.rate_roll.iOut;
    for (i = 0; i < 50; i++) {
        fc_ctrl_step(&ctx, &sensor, 0.005f, 1500U + (uint32_t)i * 5U, motor);
        fc_ctrl_on_imu(&ctx, 1500U + (uint32_t)i * 5U);
        (void)send_frame(&ctx, 1500U + (uint32_t)i * 5U,
                         1000, 1900, 1500, 1500, zero_pid);
    }
    CHECK(ctx.idle_gate_active);
    CHECK(motor[0] == FLIGHT_MOTOR_IDLE && motor[1] == FLIGHT_MOTOR_IDLE &&
          motor[2] == FLIGHT_MOTOR_IDLE && motor[3] == FLIGHT_MOTOR_IDLE);
    CHECK(ctx.rate_roll.iOut == i_before);
    return true;
}

static bool test_idle_gate_hysteresis(void)
{
    static const uint8_t zero_pid[6] = {0};
    fc_ctrl_ctx_t ctx;
    imu_data_t sensor;
    int motor[4];

    fresh_armed(&ctx, &sensor);
    (void)send_frame(&ctx, 1500U, 1000, 1500, 1500, 1500, zero_pid);
    fc_ctrl_on_imu(&ctx, 1500U);
    fc_ctrl_step(&ctx, &sensor, 0.005f, 1500U, motor);
    CHECK(ctx.idle_gate_active);
    /* Between enter (1050) and exit (1100): gate stays on. */
    (void)send_frame(&ctx, 1510U, 1075, 1500, 1500, 1500, zero_pid);
    fc_ctrl_on_imu(&ctx, 1510U);
    fc_ctrl_step(&ctx, &sensor, 0.005f, 1510U, motor);
    CHECK(ctx.idle_gate_active);
    /* Above exit threshold: gate releases. */
    (void)send_frame(&ctx, 1520U, 1200, 1500, 1500, 1500, zero_pid);
    fc_ctrl_on_imu(&ctx, 1520U);
    fc_ctrl_step(&ctx, &sensor, 0.005f, 1520U, motor);
    CHECK(!ctx.idle_gate_active);
    return true;
}

static bool test_fault_inhibits_arming(void)
{
    static const uint16_t arm_channel[4] = {1000, 1500, 1500, 1000};
    fc_state_ctx_t ctx;
    uint32_t t;

    fc_state_init(&ctx);
    fc_state_set_fault(&ctx, true);
    for (t = 0; t <= 3000U; t += 10U) {
        fc_state_notify_rc(&ctx, t);
        fc_state_notify_imu(&ctx, t);
        CHECK(!fc_state_task(&ctx, t, 10U, arm_channel, 0.0f, 0.0f));
    }
    CHECK(ctx.state == FC_DISARMED);
    fc_state_set_fault(&ctx, false);
    for (t = 3010U; t <= 4510U; t += 10U) {
        fc_state_notify_rc(&ctx, t);
        fc_state_notify_imu(&ctx, t);
        (void)fc_state_task(&ctx, t, 10U, arm_channel, 0.0f, 0.0f);
    }
    CHECK(ctx.state == FC_ARMED);
    return true;
}

static bool test_gyro_cal_accept(void)
{
    gyro_cal_ctx_t cal;
    float bias[3];
    int i;

    gyro_cal_init(&cal);
    for (i = 0; i < 200; i++) {
        int16_t raw[3] = {(int16_t)(100 + (i % 3) - 1),
                          (int16_t)(-50 + (i % 5) - 2),
                          (int16_t)(10 + (i % 2))};
        gyro_cal_add(&cal, raw);
    }
    CHECK(gyro_cal_finish(&cal, bias, 50.0f, 500.0f));
    CHECK(bias[0] > 98.0f && bias[0] < 102.0f);
    CHECK(bias[1] > -52.0f && bias[1] < -48.0f);
    return true;
}

static bool test_gyro_cal_reject_movement(void)
{
    gyro_cal_ctx_t cal;
    float bias[3];
    int i;

    gyro_cal_init(&cal);
    for (i = 0; i < 200; i++) {
        int16_t raw[3] = {(int16_t)((i % 2) ? 800 : -800), 0, 0};
        gyro_cal_add(&cal, raw);
    }
    CHECK(!gyro_cal_finish(&cal, bias, 50.0f, 500.0f));
    return true;
}


static bool test_protocol_v2_single_bit_flips(void)
{
    rc_input_t frame;
    rc_input_t parsed;
    uint8_t buf[RC_FRAME_SIZE];
    int byte;
    int bit;
    int rejected = 0;

    memset(&frame, 0, sizeof(frame));
    frame.seq = 42;
    frame.channel[0] = 1000;
    frame.channel[1] = 1500;
    frame.channel[2] = 1600;
    frame.channel[3] = 1400;
    frame.tune_axis = RC_TUNE_RATE_YAW;
    frame.tune_kp = 1.8f;
    frame.tune_ki = 0.05f;
    frame.tune_kd = 0.01f;
    rc_frame_encode(buf, &frame);
    CHECK(rc_parser_parse(buf, &parsed));

    for (byte = 0; byte < (int)RC_FRAME_SIZE; byte++) {
        for (bit = 0; bit < 8; bit++) {
            uint8_t bad[RC_FRAME_SIZE];
            memcpy(bad, buf, RC_FRAME_SIZE);
            bad[byte] = (uint8_t)(bad[byte] ^ (1U << bit));
            if (!rc_parser_parse(bad, &parsed)) {
                rejected++;
            }
        }
    }
    CHECK(rejected == 256);
    return true;
}

static bool send_seq(fc_ctrl_ctx_t *ctx, uint8_t seq, uint32_t now_ms)
{
    rc_input_t frame;
    uint8_t buf[RC_FRAME_SIZE];

    memset(&frame, 0, sizeof(frame));
    frame.seq = seq;
    frame.channel[0] = 1000;
    frame.channel[1] = 1500;
    frame.channel[2] = 1500;
    frame.channel[3] = 1500;
    rc_frame_encode(buf, &frame);
    return fc_ctrl_on_rc_frame(ctx, buf, now_ms);
}

static bool test_protocol_v2_seq_stats(void)
{
    fc_ctrl_ctx_t ctx;

    fc_ctrl_init(&ctx);
    CHECK(send_seq(&ctx, 250U, 0U));
    CHECK(send_seq(&ctx, 251U, 20U));
    CHECK(send_seq(&ctx, 251U, 40U));  /* duplicate */
    CHECK(send_seq(&ctx, 254U, 60U));  /* 252, 253 lost */
    CHECK(send_seq(&ctx, 0U, 80U));    /* wrap: 255 lost */
    CHECK(ctx.rc_dup_count == 1U);
    CHECK(ctx.rc_drop_count == 3U);
    return true;
}

static bool test_tune_per_axis_idempotent(void)
{
    rc_input_t frame;
    uint8_t buf[RC_FRAME_SIZE];
    fc_ctrl_ctx_t ctx;

    fc_ctrl_init(&ctx);
    memset(&frame, 0, sizeof(frame));
    frame.channel[0] = 1000;
    frame.channel[1] = 1500;
    frame.channel[2] = 1500;
    frame.channel[3] = 1500;
    frame.tune_axis = RC_TUNE_RATE_YAW;
    frame.tune_kp = 2.5f;
    frame.tune_ki = 0.1f;
    frame.tune_kd = 0.0f;
    rc_frame_encode(buf, &frame);
    CHECK(fc_ctrl_on_rc_frame(&ctx, buf, 0U));
    CHECK(approx(ctx.rate_yaw.kp, 2.5f));
    CHECK(approx(ctx.rate_roll.kp, FLIGHT_DEF_RATE_KP));
    /* Repeating the same tuning must not clear PID history again. */
    ctx.rate_yaw.iOut = 7.0f;
    frame.seq = 1;
    rc_frame_encode(buf, &frame);
    CHECK(fc_ctrl_on_rc_frame(&ctx, buf, 20U));
    CHECK(approx(ctx.rate_yaw.iOut, 7.0f));
    return true;
}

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
        {"telemetry_format", test_telemetry_format},
        {"telemetry_rejects_small_buffer", test_telemetry_rejects_small_buffer},
        {"scheduler_rates_10s", test_scheduler_rates_10s},
        {"scheduler_miss_no_catchup", test_scheduler_miss_no_catchup},
        {"idle_gate_output_and_freeze", test_idle_gate_output_and_freeze},
        {"idle_gate_hysteresis", test_idle_gate_hysteresis},
        {"fault_inhibits_arming", test_fault_inhibits_arming},
        {"gyro_cal_accept", test_gyro_cal_accept},
        {"gyro_cal_reject_movement", test_gyro_cal_reject_movement},
        {"protocol_v2_single_bit_flips", test_protocol_v2_single_bit_flips},
        {"protocol_v2_seq_stats", test_protocol_v2_seq_stats},
        {"tune_per_axis_idempotent", test_tune_per_axis_idempotent},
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
