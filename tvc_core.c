#include "tvc_core.h"
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#define I_LIM         0.08f
#define RATE_LIM      1.5f
#define GIMBAL_LIM    0.14f
#define YAW_RATE      1.0f
#define YAW_LIM       0.10f
#define MAX_TILT      0.52f
#define ARM_TILT      0.09f
#define THR_IDLE      0.05f
#define CAL_N         2000
#define CAL_GYRO_MAX  0.05f
#define CAL_ACC_TOL   0.05f
#define BIAS_TRACK    0.002f
#define I_MIN_THR     0.15f
#define THR_RISE      0.8f
#define D_TAU         0.004f
#define ACC_TAU       1.0f
#define K_MIN         0.3f
#define K_MAX         2.0f

static float KANG = 3.0f;
static float KP   = 0.10f;
static float KI   = 0.15f;
static float KD   = 0.003f;
static float KYAW = 0.05f;
static float HOVER_THR = 0.35f;
static float TEXP = 2.0f;
static float GLPF = 80.0f;

static float SIGN_X = 1.0f;
static float SIGN_Y = 1.0f;
static float SIGN_YAW = 1.0f;
static float US_PER_RAD = 640.0f;
static float TRIM_X_US = 1500.0f;
static float TRIM_Y_US = 1500.0f;
static float OFF_X = 0.0f;
static float OFF_Y = 0.0f;

static float up[3] = {0.0f, 0.0f, 1.0f};
static float bias[3], sum[3];
static float integ[2], prev_w[2], dfilt[2];
static float lp1[3], lp2[3], thr_s;
static int   cal_count;
static bool  armed, prev_sw;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

void tvc_init(void)
{
    memset(bias, 0, sizeof bias);
    memset(sum, 0, sizeof sum);
    memset(integ, 0, sizeof integ);
    memset(prev_w, 0, sizeof prev_w);
    memset(dfilt, 0, sizeof dfilt);
    memset(lp1, 0, sizeof lp1);
    memset(lp2, 0, sizeof lp2);
    up[0] = up[1] = 0.0f; up[2] = 1.0f;
    thr_s = 0.0f;
    cal_count = 0;
    armed = false;
    prev_sw = true;
}

static bool is_still(const tvc_in_t *in)
{
    float an = sqrtf(in->accel[0]*in->accel[0] + in->accel[1]*in->accel[1] + in->accel[2]*in->accel[2]);
    float wn = fabsf(in->gyro[0]) + fabsf(in->gyro[1]) + fabsf(in->gyro[2]);
    return wn < CAL_GYRO_MAX && fabsf(an - 1.0f) < CAL_ACC_TOL;
}

static void calibrate(const tvc_in_t *in)
{
    if (!is_still(in)) {
        cal_count = 0;
        memset(sum, 0, sizeof sum);
        return;
    }
    for (int i = 0; i < 3; i++) sum[i] += in->gyro[i];
    if (++cal_count == CAL_N)
        for (int i = 0; i < 3; i++) bias[i] = sum[i] / CAL_N;
}

static void track_bias(const tvc_in_t *in)
{
    if (!is_still(in)) return;
    for (int i = 0; i < 3; i++) bias[i] += BIAS_TRACK * (in->gyro[i] - bias[i]);
}

static void estimate(const float w[3], const float a[3], float dt, bool use_acc)
{
    float d0 = -(w[1]*up[2] - w[2]*up[1]);
    float d1 = -(w[2]*up[0] - w[0]*up[2]);
    float d2 = -(w[0]*up[1] - w[1]*up[0]);
    up[0] += d0*dt; up[1] += d1*dt; up[2] += d2*dt;

    if (use_acc) {
        float an = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
        if (fabsf(an - 1.0f) < 0.1f) {
            float g = dt / ACC_TAU;
            for (int i = 0; i < 3; i++) up[i] += g * (a[i]/an - up[i]);
        }
    }

    float n = sqrtf(up[0]*up[0] + up[1]*up[1] + up[2]*up[2]);
    if (!(n > 0.5f)) {
        up[0] = up[1] = 0.0f; up[2] = 1.0f;
        return;
    }
    for (int i = 0; i < 3; i++) up[i] /= n;
}

void tvc_step(const tvc_in_t *in, tvc_out_t *out, float dt)
{
    if (!(dt > 1e-5f && dt < 0.02f)) dt = 0.001f;

    float w[3] = {0};
    bool thrusting = armed && thr_s >= THR_IDLE;

    if (in->imu_ok) {
        if (!armed) {
            if (cal_count < CAL_N) calibrate(in);
            else                   track_bias(in);
        }
        for (int i = 0; i < 3; i++) w[i] = in->gyro[i] - bias[i];
        estimate(w, in->accel, dt, !thrusting);

        float a = dt / (dt + 1.0f / (6.2832f * GLPF));
        for (int i = 0; i < 3; i++) {
            lp1[i] += a * (w[i] - lp1[i]);
            lp2[i] += a * (lp1[i] - lp2[i]);
            w[i] = lp2[i];
        }
    }

    float tilt = acosf(clampf(up[2], -1.0f, 1.0f));

    if (!in->rc_arm || !in->rc_ok || !in->imu_ok || tilt > MAX_TILT) armed = false;
    else if (!prev_sw && cal_count >= CAL_N && in->rc_throttle < THR_IDLE && tilt < ARM_TILT)
        armed = true;
    prev_sw = in->rc_arm;

    float cmd[2] = {0};
    float yaw = 0.0f, thr = 0.0f;

    if (armed && in->rc_throttle >= THR_IDLE) {
        thr = clampf(in->rc_throttle, 0.0f, 1.0f - YAW_LIM);
        if (thr > thr_s + THR_RISE*dt) thr = thr_s + THR_RISE*dt;
        thr_s = thr;

        float r = HOVER_THR / fmaxf(thr, 0.05f);
        float k = clampf(powf(r, TEXP), K_MIN, K_MAX);

        float err[2] = { -up[1] - OFF_X, up[0] - OFF_Y };
        for (int i = 0; i < 2; i++) {
            float sp = clampf(KANG * err[i], -RATE_LIM, RATE_LIM);
            float e  = sp - w[i];
            float d  = (w[i] - prev_w[i]) / dt;
            dfilt[i] += (d - dfilt[i]) * (dt / (dt + D_TAU));
            float u = k * (KP*e - KD*dfilt[i]) + integ[i];
            bool sat = fabsf(u) >= GIMBAL_LIM;
            if (thr > I_MIN_THR && (!sat || u*err[i] < 0.0f))
                integ[i] = clampf(integ[i] + KI * err[i] * dt, -I_LIM, I_LIM);
            cmd[i] = clampf(u, -GIMBAL_LIM, GIMBAL_LIM);
        }
        yaw = SIGN_YAW * KYAW * (in->rc_yaw * YAW_RATE - w[2]);
        yaw = clampf(yaw, -YAW_LIM, YAW_LIM);
        if (yaw >  thr) yaw =  thr;
        if (yaw < -thr) yaw = -thr;
    } else {
        integ[0] = integ[1] = dfilt[0] = dfilt[1] = 0.0f;
        thr_s = 0.0f;
    }
    prev_w[0] = w[0]; prev_w[1] = w[1];

    out->servo_x_us = (uint16_t)clampf(TRIM_X_US + SIGN_X * cmd[0] * US_PER_RAD, 1000.0f, 2000.0f);
    out->servo_y_us = (uint16_t)clampf(TRIM_Y_US + SIGN_Y * cmd[1] * US_PER_RAD, 1000.0f, 2000.0f);
    out->motor_top = clampf(thr + yaw, 0.0f, 1.0f);
    out->motor_bot = clampf(thr - yaw, 0.0f, 1.0f);
    out->armed = armed;
}

bool tvc_set(const char *name, float v)
{
    static const struct { const char *n; float *p; float min, max; } t[] = {
        {"KP", &KP, 0, 0.6f}, {"KI", &KI, 0, 1.0f}, {"KD", &KD, 0, 0.02f},
        {"KANG", &KANG, 0, 10}, {"KYAW", &KYAW, 0, 0.2f}, {"HOVER", &HOVER_THR, 0.05f, 0.8f},
        {"SIGNX", &SIGN_X, -1, 1}, {"SIGNY", &SIGN_Y, -1, 1}, {"SIGNYAW", &SIGN_YAW, -1, 1},
        {"USRAD", &US_PER_RAD, 100, 2000},
        {"TRIMX", &TRIM_X_US, 1300, 1700}, {"TRIMY", &TRIM_Y_US, 1300, 1700},
        {"OFFX", &OFF_X, -0.15f, 0.15f}, {"OFFY", &OFF_Y, -0.15f, 0.15f},
        {"TEXP", &TEXP, 0, 3}, {"GLPF", &GLPF, 20, 250} };
    if (armed) return false;
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++)
        if (!strcmp(name, t[i].n) && v >= t[i].min && v <= t[i].max) { *t[i].p = v; return true; }
    return false;
}

void tvc_get_up(float u[3]) { memcpy(u, up, sizeof up); }