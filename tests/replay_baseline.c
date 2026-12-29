/*
 * Behaviour replay for the stage-1 refactor.
 *
 * fixtures/baseline_replay.csv was generated before the refactor by compiling
 * master a7dd2b6 MyCode/remote.c + MyCode/pid.c on the host with HAL/timer
 * stubs and driving the same 560-tick scenario below. This program drives the
 * new App/control.c API with identical frames, sensor values, timestamps, and
 * call order, then compares state and all four motor commands every tick.
 *
 * Usage: replay_baseline [fixture.csv]
 * Without an argument it prints the CSV instead of comparing.
 */

#include "control.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static control_ctx_t control;
static sensor_snapshot_t sensor;
static uint32_t now_ms;
static int motor[4];
static FILE *fixture;
static int mismatches;

static void send_frame(uint16_t throttle,
                       uint16_t roll_channel,
                       uint16_t pitch_channel,
                       uint16_t yaw_channel,
                       const uint8_t pid[6])
{
    uint8_t buf[PROTOCOL_FRAME_SIZE] = {0};
    uint16_t channel[4] = {throttle, roll_channel, pitch_channel, yaw_channel};
    int i;

    for (i = 0; i < 4; i++) {
        buf[2 * i] = (uint8_t)(channel[i] >> 8);
        buf[2 * i + 1] = (uint8_t)channel[i];
    }
    if (pid != NULL) {
        memcpy(&buf[8], pid, 6);
    }
    (void)control_on_rc_frame(&control, buf, now_ms);
}

static void check_line(const char *actual)
{
    char expected[128];

    if (fixture == NULL) {
        fputs(actual, stdout);
        return;
    }
    if (fgets(expected, sizeof(expected), fixture) == NULL) {
        fprintf(stderr, "fixture ended before: %s", actual);
        mismatches++;
        return;
    }
    if (strcmp(actual, expected) != 0) {
        fprintf(stderr, "mismatch\nexpected: %sactual:   %s", expected, actual);
        mismatches++;
    }
}

static void tick(int index, int send_imu, int run_state_task)
{
    char line[128];

    if (send_imu) {
        control_on_imu(&control, now_ms);
    }
    if (run_state_task) {
        control_state_task(&control, now_ms, sensor.roll_deg, sensor.pitch_deg);
    }
    control_step(&control, &sensor, 0.01f, now_ms, motor);

    (void)snprintf(line, sizeof(line), "%d,%u,%d,%d,%d,%d,%d\n",
                   index, (unsigned int)now_ms, (int)control.flight.state,
                   motor[0], motor[1], motor[2], motor[3]);
    check_line(line);
    now_ms += 10U;
}

int main(int argc, char **argv)
{
    static const uint8_t zero_pid[6] = {0};
    static const uint8_t new_pid[6] = {20, 1, 0, 50, 0, 0};
    static const uint8_t armed_pid[6] = {30, 2, 0, 60, 0, 0};
    char extra[128];
    int i = 0;

    if (argc > 2) {
        fprintf(stderr, "usage: %s [fixture.csv]\n", argv[0]);
        return 2;
    }
    if (argc == 2) {
        fixture = fopen(argv[1], "r");
        if (fixture == NULL) {
            perror(argv[1]);
            return 2;
        }
    }

    control_init(&control);
    memset(&sensor, 0, sizeof(sensor));
    check_line("tick,now_ms,state,m1,m2,m3,m4\n");

    for (; i < 160; i++) {
        send_frame(1000, 1500, 1500, 1000, zero_pid);
        tick(i, 1, (i % 10) == 0);
    }

    for (; i < 220; i++) {
        uint16_t throttle = (uint16_t)(1000 + (i - 160) * 10);
        if (throttle > 1600U) {
            throttle = 1600U;
        }
        sensor.roll_deg = (i >= 180) ? 5.0f : 0.0f;
        sensor.pitch_deg = (i >= 190) ? -4.0f : 0.0f;
        sensor.gyro_raw[0] = (i >= 180) ? 100 : 0;
        sensor.gyro_raw[1] = (i >= 190) ? -80 : 0;
        sensor.gyro_raw[2] = (i >= 200) ? 50 : 0;
        send_frame(throttle, 1650, 1400, 1600, armed_pid);
        tick(i, 1, (i % 10) == 0);
    }

    for (; i < 270; i++) {
        sensor.roll_deg = (i < 245) ? 50.0f : 80.0f;
        sensor.pitch_deg = 0.0f;
        sensor.gyro_raw[0] = 0;
        sensor.gyro_raw[1] = 0;
        sensor.gyro_raw[2] = 0;
        send_frame(1600, 1500, 1500, 1500, zero_pid);
        tick(i, 1, (i % 10) == 0);
    }

    sensor.roll_deg = 0.0f;
    for (; i < 290; i++) {
        send_frame(1000, 1500, 1500, 1500, zero_pid);
        tick(i, 1, (i % 10) == 0);
    }

    send_frame(1000, 1500, 1500, 1000, new_pid);
    for (; i < 450; i++) {
        send_frame(1000, 1500, 1500, 1000, new_pid);
        tick(i, 1, (i % 10) == 0);
    }

    for (; i < 490; i++) {
        sensor.roll_deg = 3.0f;
        sensor.pitch_deg = -2.0f;
        sensor.gyro_raw[0] = 40;
        sensor.gyro_raw[1] = -30;
        sensor.gyro_raw[2] = 20;
        send_frame(1400, 1600, 1450, 1550, armed_pid);
        tick(i, 1, (i % 10) == 0);
    }

    for (; i < 540; i++) {
        tick(i, 1, (i % 10) == 0);
    }

    send_frame(100, 1500, 1500, 1500, zero_pid);
    for (; i < 560; i++) {
        tick(i, 1, (i % 10) == 0);
    }

    if (fixture != NULL) {
        if (fgets(extra, sizeof(extra), fixture) != NULL) {
            fprintf(stderr, "fixture has extra line: %s", extra);
            mismatches++;
        }
        fclose(fixture);
        if (mismatches != 0) {
            fprintf(stderr, "baseline replay: %d mismatch(es)\n", mismatches);
            return 1;
        }
        printf("baseline replay: 560 ticks identical\n");
    }

    return 0;
}
