/**
  ******************************************************************************
  * @file    ins_replay.c
  * @brief   PC-side replay of the EKF in external/stm32_ekf, compiled from its
  *          own unmodified ekf_imp.c and CMSIS-DSP sources. The filter's
  *          functions are static, so this file includes ekf_imp.c and calls
  *          them in the order the messages arrive, as its ekf_task does when
  *          each queue holds one message. Not part of any firmware build:
  *          host/build.py compiles it, matlab/ins_ekf/+ins_ekf/replay.m runs it.
  *
  *          ins_replay <messages.csv> <states.csv> [every]
  *          Each message row is kind,t_us,v1..v9 (unused values 0):
  *            0  start  v1 yaw [rad], v2..v4 mean accelerometer for the levelling,
  *                      v5 nonzero to start the filter clock at t_us (the firmware
  *                      leaves it at 0, so its first step spans the time since boot)
  *            1  accelerometer [m/s^2], SH2_ACCELEROMETER: predicts
  *            2  gyroscope [rad/s], SH2_GYROSCOPE_CALIBRATED: held for the next prediction;
  *                      in the gyro variant v4 nonzero marks the body as known still
  *            3  GNSS: v1..v6 NED position [m] and velocity [m/s], v7..v9 hAcc vAcc sAcc
  *          After every correction, and every [every]th prediction (default 1), it
  *          writes t_us,kind,X,P with P row by row, n = STATE_SPACE_DIM states.
  ******************************************************************************
  */
#include "ekf_imp.c"

#include <stdio.h>
#include <stdlib.h>

osMessageQueueId_t osMessageQueueNew(uint32_t msg_count, uint32_t msg_size, const osMessageQueueAttr_t *attr)
{
    (void) msg_count, (void) msg_size, (void) attr;
    return NULL;
}
osThreadId_t osThreadNew(osThreadFunc_t func, void *argument, const osThreadAttr_t *attr)
{
    (void) func, (void) argument, (void) attr;
    return NULL;
}
osStatus_t osMessageQueueGet(osMessageQueueId_t mq_id, void *msg_ptr, uint8_t *msg_prio, uint32_t timeout)
{
    (void) mq_id, (void) msg_ptr, (void) msg_prio, (void) timeout;
    return osError;
}
osStatus_t osMessageQueuePut(osMessageQueueId_t mq_id, const void *msg_ptr, uint8_t msg_prio, uint32_t timeout)
{
    (void) mq_id, (void) msg_ptr, (void) msg_prio, (void) timeout;
    return osOK;
}
uint32_t osMessageQueueGetCount(osMessageQueueId_t mq_id)
{
    (void) mq_id;
    return 10U; /* full, so the filter skips queueing its outputs */
}
osStatus_t osDelay(uint32_t ticks)
{
    (void) ticks;
    return osOK;
}
osMessageQueueId_t get_gnss_queue(void)
{
    return NULL;
}
osMessageQueueId_t get_imu_queue(void)
{
    return NULL;
}
uint32_t timeNowUs(void)
{
    return 0U;
}

static void write_state(FILE *out, unsigned long t_us, int kind)
{
    fprintf(out, "%lu,%d", t_us, kind);
    for (unsigned i = 0; i < STATE_SPACE_DIM; i++)
    {
        fprintf(out, ",%.9g", (double) ekf.X_buf[i]);
    }
    for (unsigned i = 0; i < STATE_SPACE_DIM * STATE_SPACE_DIM; i++)
    {
        fprintf(out, ",%.9g", (double) ekf.P_buf[i]);
    }
    fputc('\n', out);
}

int main(int argc, char **argv)
{
    if (argc != 3 && argc != 4)
    {
        fprintf(stderr, "usage: %s <messages.csv> <states.csv> [every]\n", argv[0]);
        return 2;
    }
    const long every       = argc == 4 ? atol(argv[3]) : 1;
    long       predictions = 0;
    FILE *in  = fopen(argv[1], "r");
    FILE *out = fopen(argv[2], "w");
    if (in == NULL || out == NULL)
    {
        fprintf(stderr, "cannot open %s or %s\n", argv[1], argv[2]);
        return 2;
    }
    int           kind;
    unsigned long t_us;
    double        v[9];
    long          row = 0;
    while (fscanf(in, " %d,%lu,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &kind, &t_us, &v[0], &v[1], &v[2], &v[3], &v[4],
                  &v[5], &v[6], &v[7], &v[8]) == 11)
    {
        row++;
        if (kind == 0)
        {
            ekf_init(&ekf, v[0]);
            float32_t a[3] = {(float32_t) v[1], (float32_t) v[2], (float32_t) v[3]};
            set_initial_quaternion_from_gravity(&ekf, a);
            ekf.NED_frame_is_computed = true;
            if (v[4] != 0.0)
            {
                ekf.t_us = (uint32_t) t_us;
            }
        }
        else if (kind == 1 || kind == 2)
        {
            imu_msg_t m;
            memset(&m, 0, sizeof(m));
            m.timestamp_us = (uint32_t) t_us;
            if (kind == 1)
            {
                m.val.sensorId           = SH2_ACCELEROMETER;
                m.val.un.accelerometer.x = (float32_t) v[0];
                m.val.un.accelerometer.y = (float32_t) v[1];
                m.val.un.accelerometer.z = (float32_t) v[2];
            }
            else
            {
                m.val.sensorId       = SH2_GYROSCOPE_CALIBRATED;
                m.val.un.gyroscope.x = (float32_t) v[0];
                m.val.un.gyroscope.y = (float32_t) v[1];
                m.val.un.gyroscope.z = (float32_t) v[2];
#ifdef EKF_GYRO_MODEL
                ekf.still = v[3] != 0.0;
#endif
            }
            ekf.predict(&ekf, &m);
            if (kind == 1 && every > 0 && ++predictions % every == 0)
            {
                write_state(out, t_us, kind);
            }
        }
        else if (kind == 3)
        {
            gnss_msg_t g;
            memset(&g, 0, sizeof(g));
            g.timestamp_us = (uint32_t) t_us;
            g.pN = (float32_t) v[0], g.pE = (float32_t) v[1], g.pD = (float32_t) v[2];
            g.vN = (float32_t) v[3], g.vE = (float32_t) v[4], g.vD = (float32_t) v[5];
            g.hAcc = (float32_t) v[6], g.vAcc = (float32_t) v[7], g.sAcc = (float32_t) v[8];
            ekf.correct(&ekf, &g);
            write_state(out, t_us, kind);
        }
        else
        {
            fprintf(stderr, "row %ld: unknown kind %d\n", row, kind);
            return 2;
        }
    }
    if (!feof(in))
    {
        fprintf(stderr, "row %ld: cannot parse\n", row + 1);
        return 2;
    }
    fclose(in);
    fclose(out);
    return 0;
}
