#include "main.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "usbd_cdc_if.h"
#include "tvc_core.h"
#include "flight_app.h"

#define ESC_HZ   400
#define LINK_MS  300

extern SPI_HandleTypeDef hspi1;
extern TIM_HandleTypeDef htim2, htim3;

static uint8_t q[512];
static volatile uint32_t qh, qt;
static float nose[3] = {0, 0, 1}, axis1[3] = {1, 0, 0}, grav[3] = {0, 0, 1};
static float cmd_thr, cmd_yaw, mot_max = 0.30f;
static uint32_t hb_time;
static int hb_seen, want_arm;
static char reply[96];

void Flight_RxByte(uint8_t b) { (void)b; }

void Flight_RxUsb(const uint8_t *b, uint32_t n)
{
    while (n--) { if (qh - qt < sizeof q) { q[qh % sizeof q] = *b; qh++; } b++; }
}

static int imu_xfer(uint8_t *o, uint8_t *i, uint16_t n)
{
    HAL_GPIO_WritePin(imu_cs_GPIO_Port, imu_cs_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef r = HAL_SPI_TransmitReceive(&hspi1, o, i, n, 2);
    HAL_GPIO_WritePin(imu_cs_GPIO_Port, imu_cs_Pin, GPIO_PIN_SET);
    return r == HAL_OK;
}

static float dot(const float *a, const float *b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static int unit(float *v) { float n = sqrtf(dot(v, v)); if (n < 1e-3f) return 0; v[0]/=n; v[1]/=n; v[2]/=n; return 1; }

static void imu_read(tvc_in_t *in)
{
    static uint8_t prev[12]; static int same = 100;
    uint8_t o[13] = {0x9F}, r[13];
    in->imu_ok = false;
    if (!imu_xfer(o, r, 13)) return;
    same = memcmp(prev, r + 1, 12) ? 0 : same + 1;
    memcpy(prev, r + 1, 12);
    if (same > 20) { same = 21; return; }

    float v[6];
    for (int k = 0; k < 6; k++) v[k] = (int16_t)((r[1+2*k] << 8) | r[2+2*k]);
    for (int k = 0; k < 3; k++) grav[k] += 0.005f * (v[k] / 2048.0f - grav[k]);

    const float *z = nose, *y = axis1;
    float x[3] = { y[1]*z[2]-y[2]*z[1], y[2]*z[0]-y[0]*z[2], y[0]*z[1]-y[1]*z[0] };
    const float *m[3] = { x, y, z };
    for (int a = 0; a < 3; a++) {
        in->accel[a] = dot(m[a], v) / 2048.0f;
        in->gyro[a]  = dot(m[a], v + 3) / 16.4f * 0.0174533f;
    }
    in->imu_ok = true;
}

static void send_mount(void)
{
    snprintf(reply, sizeof reply, "MNT,%d,%d,%d,%d,%d,%d\n",
             (int)(nose[0]*1000), (int)(nose[1]*1000), (int)(nose[2]*1000),
             (int)(axis1[0]*1000), (int)(axis1[1]*1000), (int)(axis1[2]*1000));
}

static void command(char *s, int armed)
{
    char *a = strtok(s, " ");
    if (!a) return;
    if (!strcmp(a, "HB")) {
        char *t = strtok(NULL, " "), *y = strtok(NULL, " ");
        if (!t || !y) return;
        cmd_thr = fminf(fmaxf(strtof(t, NULL), 0), mot_max);
        cmd_yaw = fminf(fmaxf(strtof(y, NULL), -1), 1);
        hb_time = HAL_GetTick(); hb_seen = 1;
    } else if (!strcmp(a, "STOP")) {
        want_arm = 0; cmd_thr = 0;
    } else if (!strcmp(a, "ARM")) {
        want_arm = 1;
    } else if (armed) {
        snprintf(reply, sizeof reply, "MSG,disarm first\n");
    } else if (!strcmp(a, "SET")) {
        char *n = strtok(NULL, " "), *v = strtok(NULL, " ");
        if (!n || !v) return;
        float f = strtof(v, NULL);
        int ok;
        if (!strcmp(n, "MOTMAX")) { ok = f >= 0.1f && f <= 0.8f; if (ok) mot_max = f; }
        else ok = tvc_set(n, f);
        if (!ok) snprintf(reply, sizeof reply, "MSG,refused %s %s\n", n, v);
    } else if (!strcmp(a, "CAL1")) {
        float g[3] = { grav[0], grav[1], grav[2] };
        if (unit(g)) { memcpy(nose, g, sizeof g); tvc_init(); send_mount(); }
    } else if (!strcmp(a, "CAL2")) {
        float g[3] = { grav[0], grav[1], grav[2] }, t[3];
        unit(g);
        float c = dot(g, nose);
        for (int i = 0; i < 3; i++) t[i] = c*nose[i] - g[i];
        if (dot(t, t) < 0.03f) snprintf(reply, sizeof reply, "MSG,tilt at least 10 degrees\n");
        else { unit(t); memcpy(axis1, t, sizeof t); tvc_init(); send_mount(); }
    } else if (!strcmp(a, "MOUNT")) {
        float v[6];
        for (int i = 0; i < 6; i++) { char *p = strtok(NULL, " "); if (!p) return; v[i] = strtof(p, NULL); }
        if (unit(v) && unit(v + 3) && fabsf(dot(v, v + 3)) < 0.1f) {
            memcpy(nose, v, sizeof nose); memcpy(axis1, v + 3, sizeof axis1); tvc_init();
        }
    }
}

static void poll_commands(int armed)
{
    static char line[96]; static unsigned n;
    while (qt != qh) {
        char c = (char)q[qt % sizeof q]; qt++;
        if (c == '\n' || c == '\r') { line[n] = 0; if (n) command(line, armed); n = 0; }
        else if (n < sizeof line - 1) line[n++] = c;
    }
}

static void outputs(const tvc_out_t *o)
{
    float top = fminf(o->motor_top, mot_max + 0.1f), bot = fminf(o->motor_bot, mot_max + 0.1f);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, (uint32_t)(1000 + 1000 * top));
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, (uint32_t)(1000 + 1000 * bot));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, o->servo_x_us);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, o->servo_y_us);
}

static void watchdog_start(void)
{
    IWDG1->KR = 0xCCCC; IWDG1->KR = 0x5555;
    IWDG1->PR = 3; IWDG1->RLR = 50;
    while (IWDG1->SR) {}
    IWDG1->KR = 0xAAAA;
}

void Flight_Run(void)
{
    static char tx[128];
    tvc_in_t in = {0};
    tvc_out_t out = {0};
    uint32_t ticks = 0;
    uint8_t cfg[3][2] = {{0x4E, 0x0F}, {0x4F, 0x06}, {0x50, 0x06}}, r[2];
    for (int i = 0; i < 3; i++) { imu_xfer(cfg[i], r, 2); HAL_Delay(50); }

    __HAL_TIM_SET_AUTORELOAD(&htim3, 1000000 / ESC_HZ - 1);
    tvc_init();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uint32_t period = SystemCoreClock / 1000, last = DWT->CYCCNT;
    watchdog_start();

    for (;;) {
        while (DWT->CYCCNT - last < period) {}
        float dt = (float)(DWT->CYCCNT - last) / (float)SystemCoreClock;
        last = DWT->CYCCNT;

        imu_read(&in);
        poll_commands(out.armed);
        in.rc_ok = hb_seen && (HAL_GetTick() - hb_time) < LINK_MS;
        in.rc_throttle = cmd_thr;
        in.rc_yaw = cmd_yaw;
        in.rc_arm = want_arm;
        tvc_step(&in, &out, dt > 0.01f ? 0.001f : dt);
        if (want_arm && !out.armed) {
            want_arm = 0; cmd_thr = 0;
            snprintf(reply, sizeof reply, "MSG,DISARMED: check still 3s, upright, throttle 0, link\n");
        }
        outputs(&out);
        IWDG1->KR = 0xAAAA;

        ++ticks;
        if (reply[0] && ticks % 10 == 5) {
            static char m[96];
            memcpy(m, reply, sizeof m);
            if (CDC_Transmit_FS((uint8_t *)m, (uint16_t)strlen(m)) == USBD_OK) reply[0] = 0;
        }
        if (ticks % 50 == 0) {
            float u[3]; tvc_get_up(u);
            int n = snprintf(tx, sizeof tx, "T,%d,%d,%d,%d,%d,%d,%u,%u,%d,%d\n", out.armed,
                (int)(atan2f(u[1], u[2]) * 573), (int)(atan2f(-u[0], u[2]) * 573),
                (int)(in.gyro[0]*1000), (int)(in.gyro[1]*1000), (int)(in.gyro[2]*1000),
                out.servo_x_us, out.servo_y_us,
                (int)(out.motor_top*100), (int)(out.motor_bot*100));
            CDC_Transmit_FS((uint8_t *)tx, (uint16_t)n);
        }
    }
}