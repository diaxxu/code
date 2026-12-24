#include "main.h"
#include "fatfs.h"
#include "usb_device.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "usbd_cdc_if.h"
#include "flight_app.h"

#undef BARO_CS_GPIO_Port
#define BARO_CS_GPIO_Port GPIOE
#undef BARO_CS_Pin
#define BARO_CS_Pin GPIO_PIN_3

#define PC_UART          huart1
#define USE_USB_CDC_PC   1
#define USE_TIM1_SERVO4  1

#define GPS_BAUD         115200UL
#define ELRS_BAUD        420000UL

#define IMU_CS_GPIO_Port imu_cs_GPIO_Port
#define IMU_CS_Pin       imu_cs_Pin

#define ICM_WHO_AM_I     0x75U
#define ICM_PWR_MGMT0    0x4EU
#define ICM_ACCEL_X1     0x1FU

#define DPS_PSR_B2       0x00U
#define DPS_TMP_B2       0x03U
#define DPS_PRS_CFG      0x06U
#define DPS_TMP_CFG      0x07U
#define DPS_MEAS_CFG     0x08U
#define DPS_PROD_ID      0x0DU

#define RAD2DEG          57.2957795f
#define DEG2RAD          0.0174532925f
#define MAHONY_KP        2.0f
#define CTRL_PERIOD_MS   5U
#define TLM_PERIOD_MS    50U
#define SERVO_CENTER_US  1500.0f

ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

SD_HandleTypeDef hsd1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;

extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t pc_rx_byte;
static char    pc_line[64];
static uint8_t pc_idx = 0;

static char              cmd_buf[64];
static volatile uint8_t  cmd_ready = 0;

static uint8_t gps_rx_byte;
static char    gps_buf[96];
static char    gps_last_nmea[96] = "NO_GPS_DATA";
static uint8_t gps_idx = 0;
static volatile uint32_t gps_bytes_rx = 0;

static uint8_t elrs_rx_byte;
static volatile uint32_t elrs_bytes_rx = 0;
static volatile uint8_t  elrs_last_type = 0;

static uint8_t sd_ready = 0;
static volatile uint8_t baro_hold = 0;

static uint8_t usb_tx_buf[256];

static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
static float gyro_bias[3] = {0.0f, 0.0f, 0.0f};
static float gyro_rads[3] = {0.0f, 0.0f, 0.0f};
static float u_b[3]  = {0.0f, 0.0f, 1.0f};
static float e1_b[3] = {1.0f, 0.0f, 0.0f};
static float e2_b[3] = {0.0f, 1.0f, 0.0f};
static float spin_ref = 0.0f;
static float lean1 = 0.0f, lean2 = 0.0f;
static float rate1 = 0.0f, rate2 = 0.0f;
static float spin_deg = 0.0f;
static uint16_t out1_us = 1500, out2_us = 1500;
static uint8_t stab_on = 0;
static uint8_t imu_ok = 0;

static float kp_us = 10.0f;
static float kd_us = 1.2f;
static float lim_us = 300.0f;
static float inv1 = 1.0f, inv2 = 1.0f;
static uint8_t swap_axes = 0;
static float trim1 = 0.0f, trim2 = 0.0f;

void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SDMMC1_SD_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART6_UART_Init(void);
void DIDI_CDC_RxHandler(uint8_t *buf, uint32_t len);
static void DIDI_ClockFix(void);
static void DIDI_ApplyFixes(void);
static void PC_SendEx(const char *msg, uint32_t wait_ms);
static void PC_Send(const char *msg);
static void Beep_Ms(uint16_t ms);
static uint8_t SPI1_ReadReg(GPIO_TypeDef *port, uint16_t pin, uint8_t reg, uint8_t read_mask);
static void SPI1_WriteReg(GPIO_TypeDef *port, uint16_t pin, uint8_t reg, uint8_t val);
static void SPI1_ReadBurst(GPIO_TypeDef *port, uint16_t pin, uint8_t start_reg, uint8_t read_mask, uint8_t *buf, uint16_t len);
static void Set_PWM_Us(TIM_HandleTypeDef *htim, uint32_t ch, uint16_t us);
static uint32_t Read_ADC_Ch(uint32_t ch);
static void Test_I2C1_Scan(void);
static void Test_SDCard(void);
static void Test_Baro(void);
static void SPI1_SetMode(uint32_t pol, uint32_t pha, uint32_t presc);
static void Baro_Scan(void);
static void Baro_Reset(void);
static void Handle_PC_Cmd(char *cmd);
static void Process_Rx_Byte(uint8_t ch);
static void IMU_Read(float acc[3], float gyr_dps[3]);
static void Gyro_Calibrate(uint16_t samples);
static void Boot_Calibrate(void);
static void Mahony_Update(float gx, float gy, float gz, float ax, float ay, float az, float dt);
static void Update_Tilt(void);
static void Stabilize_Run(void);
static uint8_t Cal_Axis(void);
static void Cal_Vertical(void);
static void Servos_Center(void);

static void DIDI_ClockFix(void)
{
    RCC_PeriphCLKInitTypeDef p = {0};
    p.PeriphClockSelection = RCC_PERIPHCLK_USB | RCC_PERIPHCLK_ADC;
    p.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
    p.AdcClockSelection = RCC_ADCCLKSOURCE_CLKP;
    if (HAL_RCCEx_PeriphCLKConfig(&p) != HAL_OK) {
        Error_Handler();
    }
}

static uint32_t Tim_Clk_APB1(void)
{
    uint32_t f = HAL_RCC_GetPCLK1Freq();
    if (RCC->D2CFGR & RCC_D2CFGR_D2PPRE1_2) f *= 2U;
    return f;
}
static uint32_t Tim_Clk_APB2(void)
{
    uint32_t f = HAL_RCC_GetPCLK2Freq();
    if (RCC->D2CFGR & RCC_D2CFGR_D2PPRE2_2) f *= 2U;
    return f;
}

static void Timer_1us_50Hz(TIM_HandleTypeDef *h, uint32_t timclk)
{
    uint32_t psc = (timclk / 1000000UL) - 1UL;
    h->Init.Prescaler = psc;
    h->Init.Period = 19999U;
    __HAL_TIM_SET_PRESCALER(h, psc);
    __HAL_TIM_SET_AUTORELOAD(h, 19999U);
    HAL_TIM_GenerateEvent(h, TIM_EVENTSOURCE_UPDATE);
}

static void UART_SetBaud(UART_HandleTypeDef *h, uint32_t baud)
{
    h->Init.BaudRate = baud;
    if (HAL_UART_Init(h) != HAL_OK) {
        Error_Handler();
    }
}

static void DIDI_ApplyFixes(void)
{
    HAL_SPI_DeInit(&hspi1);
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }

    Timer_1us_50Hz(&htim2, Tim_Clk_APB1());
    Timer_1us_50Hz(&htim3, Tim_Clk_APB1());
    Timer_1us_50Hz(&htim1, Tim_Clk_APB2());

    UART_SetBaud(&huart6, GPS_BAUD);
    UART_SetBaud(&huart3, ELRS_BAUD);
}

static float vdot(const float a[3], const float b[3]) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static void vcross(const float a[3], const float b[3], float o[3])
{
    o[0] = a[1]*b[2] - a[2]*b[1];
    o[1] = a[2]*b[0] - a[0]*b[2];
    o[2] = a[0]*b[1] - a[1]*b[0];
}
static float vnorm(float v[3])
{
    float n = sqrtf(vdot(v, v));
    if (n > 1e-6f) { v[0] /= n; v[1] /= n; v[2] /= n; }
    return n;
}
static float wrap180(float x)
{
    while (x > 180.0f)  x -= 360.0f;
    while (x < -180.0f) x += 360.0f;
    return x;
}

static void PC_SendEx(const char *msg, uint32_t wait_ms)
{
    size_t len = strlen(msg);
    if (len == 0U) return;
    if (len > sizeof(usb_tx_buf)) len = sizeof(usb_tx_buf);

#if USE_USB_CDC_PC
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == NULL) return;

    uint32_t t0 = HAL_GetTick();
    while (hcdc->TxState != 0U) {
        if ((HAL_GetTick() - t0) >= wait_ms) return;
    }
    memcpy(usb_tx_buf, msg, len);
    (void)CDC_Transmit_FS(usb_tx_buf, (uint16_t)len);
#else
    (void)wait_ms;
    HAL_UART_Transmit(&PC_UART, (uint8_t *)msg, (uint16_t)len, 50);
#endif
}

static void PC_Send(const char *msg)
{
    PC_SendEx(msg, 50U);
}

static void Beep_Ms(uint16_t ms)
{
    uint32_t half_period = HAL_RCC_GetHCLKFreq() / 5000U;
    uint32_t cycles = (uint32_t)ms * 5U;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    for (uint32_t i = 0; i < cycles * 2U; i++) {
        uint32_t start = DWT->CYCCNT;
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin,
                          (i & 1U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
        while ((uint32_t)(DWT->CYCCNT - start) < half_period) { }
    }
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
}

static uint8_t SPI1_ReadReg(GPIO_TypeDef *port, uint16_t pin, uint8_t reg, uint8_t read_mask)
{
    uint8_t tx[2] = { (uint8_t)((reg & 0x7FU) | read_mask), 0x00U };
    uint8_t rx[2] = { 0U, 0U };
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 20);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    return rx[1];
}

static void SPI1_WriteReg(GPIO_TypeDef *port, uint16_t pin, uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7FU), val };
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, tx, 2, 20);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
}

static void SPI1_ReadBurst(GPIO_TypeDef *port, uint16_t pin, uint8_t start_reg, uint8_t read_mask, uint8_t *buf, uint16_t len)
{
    uint8_t cmd = (uint8_t)((start_reg & 0x7FU) | read_mask);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, &cmd, 1, 20);
    HAL_SPI_Receive(&hspi1, buf, len, 50);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
}

static void Set_PWM_Us(TIM_HandleTypeDef *htim, uint32_t ch, uint16_t us)
{
    if (us < 800U)  us = 800U;
    if (us > 2200U) us = 2200U;
    __HAL_TIM_SET_COMPARE(htim, ch, us);
}

static uint32_t Read_ADC_Ch(uint32_t ch)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel      = ch;
    sConfig.Rank         = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_8CYCLES_5;
    sConfig.SingleDiff   = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) return 0U;
    if (HAL_ADC_Start(&hadc1) != HAL_OK) return 0U;
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) { HAL_ADC_Stop(&hadc1); return 0U; }
    uint32_t val = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return val;
}

static void Test_I2C1_Scan(void)
{
    char out[160] = "I2C1_SCAN:";
    uint8_t found = 0;
    for (uint8_t addr = 0x08U; addr <= 0x77U; addr++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2, 5) == HAL_OK) {
            char tmp[12];
            snprintf(tmp, sizeof(tmp), " 0x%02X", addr);
            strncat(out, tmp, sizeof(out) - strlen(out) - 1U);
            found++;
        }
    }
    if (!found) strncat(out, " NONE", sizeof(out) - strlen(out) - 1U);
    strncat(out, "\r\n", sizeof(out) - strlen(out) - 1U);
    PC_Send(out);
}

static void Test_Baro(void)
{
    char out[200];
    uint8_t id_r1 = SPI1_ReadReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_PROD_ID,  0x80U);
    uint8_t id_r0 = SPI1_ReadReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_PROD_ID,  0x00U);
    uint8_t meas  = SPI1_ReadReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_MEAS_CFG, 0x80U);
    uint8_t cs    = (uint8_t)HAL_GPIO_ReadPin(BARO_CS_GPIO_Port, BARO_CS_Pin);
    uint8_t i2c76 = (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(0x76U << 1), 2, 5) == HAL_OK);
    uint8_t i2c77 = (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(0x77U << 1), 2, 5) == HAL_OK);
    snprintf(out, sizeof(out),
             "BARO_DBG:ID(rd=0x80)=0x%02X ID(rd=0x00)=0x%02X MEAS_CFG=0x%02X CS_PIN=%u I2C76=%u I2C77=%u (exp ID 0x10)\r\n",
             id_r1, id_r0, meas, cs, i2c76, i2c77);
    PC_Send(out);
}

static void SPI1_SetMode(uint32_t pol, uint32_t pha, uint32_t presc)
{
    HAL_SPI_DeInit(&hspi1);
    hspi1.Init.CLKPolarity = pol;
    hspi1.Init.CLKPhase = pha;
    hspi1.Init.BaudRatePrescaler = presc;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        PC_Send("SPI_REINIT_FAIL\r\n");
    }
}

static void Baro_Scan(void)
{
    char out[256];
    int n = snprintf(out, sizeof(out), "BARO_SCAN:");
    const uint32_t pols[2]   = { SPI_POLARITY_LOW, SPI_POLARITY_HIGH };
    const uint32_t phas[2]   = { SPI_PHASE_1EDGE,  SPI_PHASE_2EDGE };
    const uint32_t prescs[2] = { SPI_BAUDRATEPRESCALER_16, SPI_BAUDRATEPRESCALER_256 };

    for (int m = 0; m < 2; m++) {
        for (int p = 0; p < 2; p++) {
            SPI1_SetMode(pols[m], phas[m], prescs[p]);
            HAL_Delay(2);
            uint8_t imu = SPI1_ReadReg(IMU_CS_GPIO_Port, IMU_CS_Pin, ICM_WHO_AM_I, 0x80U);
            uint8_t b1  = SPI1_ReadReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_PROD_ID, 0x80U);
            uint8_t b0  = SPI1_ReadReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_PROD_ID, 0x00U);
            n += snprintf(out + n, sizeof(out) - (size_t)n, " M%c%c[imu=%02X r80=%02X r00=%02X]",
                          m ? '3' : '0', p ? 'S' : 'F', imu, b1, b0);
        }
    }
    SPI1_SetMode(SPI_POLARITY_HIGH, SPI_PHASE_2EDGE, SPI_BAUDRATEPRESCALER_16);
    snprintf(out + n, sizeof(out) - (size_t)n, "\r\n");
    PC_Send(out);
}

static void Baro_Reset(void)
{
    char out[160];
    SPI1_WriteReg(BARO_CS_GPIO_Port, BARO_CS_Pin, 0x0CU, 0x09U);
    HAL_Delay(60);
    uint8_t id = SPI1_ReadReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_PROD_ID, 0x80U);
    SPI1_WriteReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_PRS_CFG, 0x01U);
    SPI1_WriteReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_TMP_CFG, 0x80U);
    SPI1_WriteReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_MEAS_CFG, 0x07U);
    HAL_Delay(30);
    uint8_t meas = SPI1_ReadReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_MEAS_CFG, 0x80U);
    snprintf(out, sizeof(out), "BARO_RST:ID=0x%02X(exp 0x10) MEAS_CFG=0x%02X\r\n", id, meas);
    PC_Send(out);
}

static void Test_SDCard(void)
{
    char msg[160];
    GPIO_PinState cd = HAL_GPIO_ReadPin(SD_CD_GPIO_Port, SD_CD_Pin);

    if (!sd_ready) {
        if (HAL_SD_Init(&hsd1) != HAL_OK) {
            snprintf(msg, sizeof(msg), "SD_TEST:INIT_FAIL(CD_PIN=%d,ERR=0x%lX)\r\n", (int)cd, (unsigned long)hsd1.ErrorCode);
            PC_Send(msg);
            HAL_SD_DeInit(&hsd1);
            return;
        }
        sd_ready = 1;
    }

    HAL_SD_CardInfoTypeDef info;
    HAL_SD_GetCardInfo(&hsd1, &info);
    uint32_t mb = (uint32_t)(((uint64_t)info.LogBlockNbr * info.LogBlockSize) / (1024ULL * 1024ULL));

    uint32_t t0 = HAL_GetTick();
    while (HAL_SD_GetCardState(&hsd1) != HAL_SD_CARD_TRANSFER) {
        if ((HAL_GetTick() - t0) > 500U) break;
    }

    uint8_t blk0[512] = {0};
    HAL_StatusTypeDef rd = HAL_SD_ReadBlocks(&hsd1, blk0, 0, 1, 1000);
    snprintf(msg, sizeof(msg), "SD_TEST:%s,CD=%d,SIZE=%luMB,SIG=0x%02X%02X,ERR=0x%lX\r\n",
             (rd == HAL_OK) ? "PASS" : "READ_ERR", (int)cd, (unsigned long)mb,
             blk0[510], blk0[511], (unsigned long)hsd1.ErrorCode);
    PC_Send(msg);
}

static void IMU_Read(float acc[3], float gyr_dps[3])
{
    uint8_t raw[12] = {0};
    SPI1_ReadBurst(IMU_CS_GPIO_Port, IMU_CS_Pin, ICM_ACCEL_X1, 0x80U, raw, 12);
    acc[0]     = (float)((int16_t)((raw[0]  << 8) | raw[1]))  / 2048.0f;
    acc[1]     = (float)((int16_t)((raw[2]  << 8) | raw[3]))  / 2048.0f;
    acc[2]     = (float)((int16_t)((raw[4]  << 8) | raw[5]))  / 2048.0f;
    gyr_dps[0] = (float)((int16_t)((raw[6]  << 8) | raw[7]))  / 16.4f;
    gyr_dps[1] = (float)((int16_t)((raw[8]  << 8) | raw[9]))  / 16.4f;
    gyr_dps[2] = (float)((int16_t)((raw[10] << 8) | raw[11])) / 16.4f;
}

static void Gyro_Calibrate(uint16_t samples)
{
    float gsum[3] = {0.0f, 0.0f, 0.0f};
    for (uint16_t i = 0; i < samples; i++) {
        float a[3], g[3];
        IMU_Read(a, g);
        gsum[0] += g[0]; gsum[1] += g[1]; gsum[2] += g[2];
        HAL_Delay(5);
    }
    gyro_bias[0] = gsum[0] / (float)samples;
    gyro_bias[1] = gsum[1] / (float)samples;
    gyro_bias[2] = gsum[2] / (float)samples;
}

static void Body_To_Earth(const float v[3], float o[3])
{
    o[0] = (1.0f - 2.0f*(q2*q2 + q3*q3))*v[0] + 2.0f*(q1*q2 - q0*q3)*v[1] + 2.0f*(q1*q3 + q0*q2)*v[2];
    o[1] = 2.0f*(q1*q2 + q0*q3)*v[0] + (1.0f - 2.0f*(q1*q1 + q3*q3))*v[1] + 2.0f*(q2*q3 - q0*q1)*v[2];
    o[2] = 2.0f*(q1*q3 - q0*q2)*v[0] + 2.0f*(q2*q3 + q0*q1)*v[1] + (1.0f - 2.0f*(q1*q1 + q2*q2))*v[2];
}

static void Up_In_Body(float w[3])
{
    w[0] = 2.0f*(q1*q3 - q0*q2);
    w[1] = 2.0f*(q0*q1 + q2*q3);
    w[2] = q0*q0 - q1*q1 - q2*q2 + q3*q3;
}

static float Spin_Raw(void)
{
    float e1w[3];
    Body_To_Earth(e1_b, e1w);
    return atan2f(e1w[1], e1w[0]) * RAD2DEG;
}

static void Default_Axes(void)
{
    int k = 0;
    float m = fabsf(u_b[0]);
    if (fabsf(u_b[1]) < m) { k = 1; m = fabsf(u_b[1]); }
    if (fabsf(u_b[2]) < m) { k = 2; }
    float ax[3] = {0.0f, 0.0f, 0.0f};
    ax[k] = 1.0f;
    float d = vdot(ax, u_b);
    e1_b[0] = ax[0] - d*u_b[0];
    e1_b[1] = ax[1] - d*u_b[1];
    e1_b[2] = ax[2] - d*u_b[2];
    vnorm(e1_b);
    vcross(u_b, e1_b, e2_b);
    vnorm(e2_b);
    spin_ref = Spin_Raw();
}

static void Boot_Calibrate(void)
{
    float asum[3] = {0.0f, 0.0f, 0.0f};
    float gsum[3] = {0.0f, 0.0f, 0.0f};
    const int N = 400;

    for (int i = 0; i < N; i++) {
        float a[3], g[3];
        IMU_Read(a, g);
        asum[0] += a[0]; asum[1] += a[1]; asum[2] += a[2];
        gsum[0] += g[0]; gsum[1] += g[1]; gsum[2] += g[2];
        HAL_Delay(5);
    }
    float am[3] = { asum[0]/N, asum[1]/N, asum[2]/N };
    float an = sqrtf(vdot(am, am));
    if (an < 0.7f || an > 1.3f) {
        imu_ok = 0;
        return;
    }
    gyro_bias[0] = gsum[0]/N; gyro_bias[1] = gsum[1]/N; gyro_bias[2] = gsum[2]/N;

    u_b[0] = am[0]/an; u_b[1] = am[1]/an; u_b[2] = am[2]/an;

    float qa = 1.0f + u_b[2];
    if (qa < 0.001f) { q0 = 0.0f; q1 = 1.0f; q2 = 0.0f; q3 = 0.0f; }
    else {
        float n = sqrtf(qa*qa + u_b[1]*u_b[1] + u_b[0]*u_b[0]);
        q0 = qa / n; q1 = u_b[1] / n; q2 = -u_b[0] / n; q3 = 0.0f;
    }
    Default_Axes();
    imu_ok = 1;
}

static void Mahony_Update(float gx, float gy, float gz, float ax, float ay, float az, float dt)
{
    float norm = sqrtf(ax*ax + ay*ay + az*az);
    if (norm > 0.7f && fabsf(norm - 1.0f) < 0.25f) {
        float inv = 1.0f / norm;
        ax *= inv; ay *= inv; az *= inv;
        float vx = 2.0f*(q1*q3 - q0*q2);
        float vy = 2.0f*(q0*q1 + q2*q3);
        float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;
        float ex = ay*vz - az*vy;
        float ey = az*vx - ax*vz;
        float ez = ax*vy - ay*vx;
        gx += MAHONY_KP * ex;
        gy += MAHONY_KP * ey;
        gz += MAHONY_KP * ez;
    }
    gx *= 0.5f*dt; gy *= 0.5f*dt; gz *= 0.5f*dt;
    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb*gx - qc*gy - q3*gz);
    q1 += ( qa*gx + qc*gz - q3*gy);
    q2 += ( qa*gy - qb*gz + q3*gx);
    q3 += ( qa*gz + qb*gy - qc*gx);
    float n = 1.0f / sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

static void Update_Tilt(void)
{
    float w[3];
    Up_In_Body(w);
    float c  = vdot(w, u_b);
    float s1 = vdot(w, e1_b);
    float s2 = vdot(w, e2_b);
    lean1 = -atan2f(s1, c) * RAD2DEG;
    lean2 = -atan2f(s2, c) * RAD2DEG;
    rate1 =  vdot(gyro_rads, e2_b) * RAD2DEG;
    rate2 = -vdot(gyro_rads, e1_b) * RAD2DEG;
    spin_deg = wrap180(Spin_Raw() - spin_ref);
}

static void Servos_Center(void)
{
    out1_us = (uint16_t)(SERVO_CENTER_US + trim1);
    out2_us = (uint16_t)(SERVO_CENTER_US + trim2);
    Set_PWM_Us(&htim2, TIM_CHANNEL_1, out1_us);
    Set_PWM_Us(&htim2, TIM_CHANNEL_2, out2_us);
}

static void Stabilize_Run(void)
{
    float c1 = kp_us * lean1 + kd_us * rate1;
    float c2 = kp_us * lean2 + kd_us * rate2;
    if (c1 >  lim_us) c1 =  lim_us;
    if (c1 < -lim_us) c1 = -lim_us;
    if (c2 >  lim_us) c2 =  lim_us;
    if (c2 < -lim_us) c2 = -lim_us;

    float a1 = swap_axes ? c2 : c1;
    float a2 = swap_axes ? c1 : c2;
    float o1 = SERVO_CENTER_US + trim1 + inv1 * a1;
    float o2 = SERVO_CENTER_US + trim2 + inv2 * a2;
    if (o1 < 800.0f) o1 = 800.0f;
    if (o1 > 2200.0f) o1 = 2200.0f;
    if (o2 < 800.0f) o2 = 800.0f;
    if (o2 > 2200.0f) o2 = 2200.0f;
    out1_us = (uint16_t)o1;
    out2_us = (uint16_t)o2;
    Set_PWM_Us(&htim2, TIM_CHANNEL_1, out1_us);
    Set_PWM_Us(&htim2, TIM_CHANNEL_2, out2_us);
}

static void Cal_Vertical(void)
{
    float w[3];
    Up_In_Body(w);
    u_b[0] = w[0]; u_b[1] = w[1]; u_b[2] = w[2];
    vnorm(u_b);
    Default_Axes();
}

static uint8_t Cal_Axis(void)
{
    float w[3];
    Up_In_Body(w);
    float c = vdot(w, u_b);
    float p[3] = { c*u_b[0] - w[0], c*u_b[1] - w[1], c*u_b[2] - w[2] };
    if (sqrtf(vdot(p, p)) < 0.0872f) return 0;
    vnorm(p);
    e1_b[0] = p[0]; e1_b[1] = p[1]; e1_b[2] = p[2];
    vcross(u_b, e1_b, e2_b);
    vnorm(e2_b);
    spin_ref = Spin_Raw();
    return 1;
}

static void Handle_PC_Cmd(char *cmd)
{
    char out[220];

    if (strcmp(cmd, "PING") == 0) {
        PC_Send("ACK:PONG\r\n");
    } else if (strcmp(cmd, "BUZZ") == 0) {
        Beep_Ms(150);
        PC_Send("ACK:BUZZ_OK\r\n");
    } else if (strcmp(cmd, "LED") == 0) {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        PC_Send("ACK:LED_TOGGLED\r\n");
    } else if (strcmp(cmd, "ID") == 0) {
        uint8_t imu_id  = SPI1_ReadReg(IMU_CS_GPIO_Port, IMU_CS_Pin, ICM_WHO_AM_I, 0x80U);
        uint8_t baro_id = SPI1_ReadReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_PROD_ID, 0x80U);
        snprintf(out, sizeof(out), "ACK:IMU=0x%02X(exp 0x47), BARO=0x%02X(exp 0x10)\r\n", imu_id, baro_id);
        PC_Send(out);
    } else if (strcmp(cmd, "BARO") == 0) {
        Test_Baro();
    } else if (strcmp(cmd, "BAROSCAN") == 0) {
        Baro_Scan();
    } else if (strcmp(cmd, "BARORST") == 0) {
        Baro_Reset();
    } else if (strcmp(cmd, "CSLOW") == 0) {
        baro_hold = 1;
        HAL_GPIO_WritePin(BARO_CS_GPIO_Port, BARO_CS_Pin, GPIO_PIN_RESET);
        HAL_Delay(2);
        snprintf(out, sizeof(out), "ACK:BARO_CS driven LOW, MCU pin reads back %d (should be 0). Measure CSB now, send CSHIGH to release\r\n",
                 (int)HAL_GPIO_ReadPin(BARO_CS_GPIO_Port, BARO_CS_Pin));
        PC_Send(out);
    } else if (strcmp(cmd, "CSHIGH") == 0) {
        HAL_GPIO_WritePin(BARO_CS_GPIO_Port, BARO_CS_Pin, GPIO_PIN_SET);
        HAL_Delay(2);
        baro_hold = 0;
        snprintf(out, sizeof(out), "ACK:BARO_CS released HIGH, MCU pin reads back %d (should be 1)\r\n",
                 (int)HAL_GPIO_ReadPin(BARO_CS_GPIO_Port, BARO_CS_Pin));
        PC_Send(out);
    } else if (strcmp(cmd, "SD") == 0) {
        Test_SDCard();
    } else if (strcmp(cmd, "I2C") == 0) {
        Test_I2C1_Scan();
    } else if (strcmp(cmd, "GPS") == 0) {
        snprintf(out, sizeof(out), "GPS_INFO:BYTES=%lu,LAST=%s\r\n", (unsigned long)gps_bytes_rx, gps_last_nmea);
        PC_Send(out);
    } else if (strcmp(cmd, "ELRS") == 0) {
        snprintf(out, sizeof(out), "ELRS_INFO:BYTES=%lu,LAST_BYTE=0x%02X\r\n", (unsigned long)elrs_bytes_rx, elrs_last_type);
        PC_Send(out);

    } else if (strncmp(cmd, "STAB:", 5) == 0) {
        uint8_t on = (uint8_t)(atoi(cmd + 5) != 0);
        if (on && !imu_ok) {
            PC_Send("ACK:STAB refused: IMU not calibrated (send GCAL/CAL1 or reboot vertical and still)\r\n");
        } else {
            stab_on = on;
            if (!stab_on) Servos_Center();
            snprintf(out, sizeof(out), "ACK:STAB=%u\r\n", stab_on);
            PC_Send(out);
        }
    } else if (strcmp(cmd, "CAL1") == 0) {
        if (!imu_ok) { PC_Send("ACK:CAL1 refused: IMU not ready\r\n"); }
        else {
            Cal_Vertical();
            snprintf(out, sizeof(out), "ACK:CAL1_OK nose axis in sensor frame = (%.2f, %.2f, %.2f). Now do CAL2 if the gimbal axis is wrong\r\n",
                     u_b[0], u_b[1], u_b[2]);
            PC_Send(out);
        }
    } else if (strcmp(cmd, "CAL2") == 0) {
        if (!imu_ok) { PC_Send("ACK:CAL2 refused: IMU not ready\r\n"); }
        else if (Cal_Axis()) {
            snprintf(out, sizeof(out), "ACK:CAL2_OK gimbal axis 1 = (%.2f, %.2f, %.2f)\r\n", e1_b[0], e1_b[1], e1_b[2]);
            PC_Send(out);
        } else {
            PC_Send("ACK:CAL2 refused: tilt the rocket at least 10 degrees toward axis 1 first\r\n");
        }
    } else if (strcmp(cmd, "GCAL") == 0) {
        PC_Send("ACK:GCAL keep the rocket still for 1 second...\r\n");
        Gyro_Calibrate(200);
        PC_Send("ACK:GCAL_DONE\r\n");
    } else if (strncmp(cmd, "KP:", 3) == 0) {
        kp_us = (float)atof(cmd + 3);
        snprintf(out, sizeof(out), "ACK:KP=%.2f\r\n", kp_us); PC_Send(out);
    } else if (strncmp(cmd, "KD:", 3) == 0) {
        kd_us = (float)atof(cmd + 3);
        snprintf(out, sizeof(out), "ACK:KD=%.2f\r\n", kd_us); PC_Send(out);
    } else if (strncmp(cmd, "LIM:", 4) == 0) {
        lim_us = (float)atof(cmd + 4);
        if (lim_us < 0.0f) lim_us = 0.0f;
        if (lim_us > 700.0f) lim_us = 700.0f;
        snprintf(out, sizeof(out), "ACK:LIM=%.0f us\r\n", lim_us); PC_Send(out);
    } else if (strncmp(cmd, "T1:", 3) == 0) {
        trim1 = (float)atof(cmd + 3);
        if (!stab_on) Servos_Center();
        snprintf(out, sizeof(out), "ACK:TRIM1=%.0f us\r\n", trim1); PC_Send(out);
    } else if (strncmp(cmd, "T2:", 3) == 0) {
        trim2 = (float)atof(cmd + 3);
        if (!stab_on) Servos_Center();
        snprintf(out, sizeof(out), "ACK:TRIM2=%.0f us\r\n", trim2); PC_Send(out);
    } else if (strcmp(cmd, "INV1") == 0) {
        inv1 = -inv1;
        snprintf(out, sizeof(out), "ACK:SERVO1 direction %s\r\n", inv1 > 0 ? "NORMAL" : "REVERSED"); PC_Send(out);
    } else if (strcmp(cmd, "INV2") == 0) {
        inv2 = -inv2;
        snprintf(out, sizeof(out), "ACK:SERVO2 direction %s\r\n", inv2 > 0 ? "NORMAL" : "REVERSED"); PC_Send(out);
    } else if (strcmp(cmd, "SWAP") == 0) {
        swap_axes = (uint8_t)!swap_axes;
        snprintf(out, sizeof(out), "ACK:SWAP=%u (servo1/servo2 axes %s)\r\n", swap_axes, swap_axes ? "SWAPPED" : "normal"); PC_Send(out);
    } else if (strcmp(cmd, "GAINS") == 0) {
        snprintf(out, sizeof(out), "GAINS:KP=%.2f KD=%.2f LIM=%.0f INV1=%.0f INV2=%.0f SWAP=%u T1=%.0f T2=%.0f STAB=%u IMU_OK=%u\r\n",
                 kp_us, kd_us, lim_us, inv1, inv2, swap_axes, trim1, trim2, stab_on, imu_ok);
        PC_Send(out);

    } else if (strncmp(cmd, "S1:", 3) == 0) {
        uint16_t us = (uint16_t)atoi(cmd + 3);
        if (stab_on) { PC_Send("ACK:SERVO1 ignored (stabilizer ON, send STAB:0 first)\r\n"); }
        else {
            out1_us = us;
            Set_PWM_Us(&htim2, TIM_CHANNEL_1, us);
            snprintf(out, sizeof(out), "ACK:SERVO1=%u us\r\n", us);
            PC_Send(out);
        }
    } else if (strncmp(cmd, "S2:", 3) == 0) {
        uint16_t us = (uint16_t)atoi(cmd + 3);
        if (stab_on) { PC_Send("ACK:SERVO2 ignored (stabilizer ON, send STAB:0 first)\r\n"); }
        else {
            out2_us = us;
            Set_PWM_Us(&htim2, TIM_CHANNEL_2, us);
            snprintf(out, sizeof(out), "ACK:SERVO2=%u us\r\n", us);
            PC_Send(out);
        }
    } else if (strncmp(cmd, "S3:", 3) == 0) {
        uint16_t us = (uint16_t)atoi(cmd + 3);
        Set_PWM_Us(&htim2, TIM_CHANNEL_3, us);
        snprintf(out, sizeof(out), "ACK:SERVO3=%u us\r\n", us);
        PC_Send(out);
    } else if (strncmp(cmd, "S4:", 3) == 0) {
        uint16_t us = (uint16_t)atoi(cmd + 3);
#if USE_TIM1_SERVO4
        Set_PWM_Us(&htim1, TIM_CHANNEL_1, us);
#endif
        snprintf(out, sizeof(out), "ACK:SERVO4=%u us\r\n", us);
        PC_Send(out);
    } else if (strncmp(cmd, "E1:", 3) == 0) {
        uint16_t us = (uint16_t)atoi(cmd + 3);
        Set_PWM_Us(&htim3, TIM_CHANNEL_4, us);
        snprintf(out, sizeof(out), "ACK:ESC1=%u us\r\n", us);
        PC_Send(out);
    } else if (strncmp(cmd, "E2:", 3) == 0) {
        uint16_t us = (uint16_t)atoi(cmd + 3);
        Set_PWM_Us(&htim3, TIM_CHANNEL_3, us);
        snprintf(out, sizeof(out), "ACK:ESC2=%u us\r\n", us);
        PC_Send(out);
    } else if (strcmp(cmd, "DISARM") == 0) {
        Set_PWM_Us(&htim3, TIM_CHANNEL_4, 1000U);
        Set_PWM_Us(&htim3, TIM_CHANNEL_3, 1000U);
        PC_Send("ACK:DISARMED_ALL_ESCS_1000us\r\n");
    }
}

static void Process_Rx_Byte(uint8_t ch)
{
    if (ch == '\r' || ch == '\n') {
        if (pc_idx > 0U) {
            pc_line[pc_idx] = '\0';
            if (!cmd_ready) {
                memcpy(cmd_buf, pc_line, (size_t)pc_idx + 1U);
                cmd_ready = 1;
            }
            pc_idx = 0U;
        }
    } else if (pc_idx < (sizeof(pc_line) - 1U)) {
        pc_line[pc_idx++] = (char)ch;
    } else {
        pc_idx = 0U;
    }
}

void DIDI_CDC_RxHandler(uint8_t *buf, uint32_t len)
{
    if (buf == NULL || len == 0U) return;
    Flight_RxUsb(buf, len);
    for (uint32_t i = 0; i < len; i++) {
        Process_Rx_Byte(buf[i]);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == PC_UART.Instance) {
#if !USE_USB_CDC_PC
        Process_Rx_Byte(pc_rx_byte);
#endif
        HAL_UART_Receive_IT(&PC_UART, &pc_rx_byte, 1);
    } else if (huart->Instance == huart6.Instance) {
        gps_bytes_rx++;
        if (gps_rx_byte == '\n' || gps_rx_byte == '\r') {
            if (gps_idx > 4U) {
                gps_buf[gps_idx] = '\0';
                if (strstr(gps_buf, "GGA,") != NULL || strstr(gps_buf, "RMC,") != NULL) {
                    strncpy(gps_last_nmea, gps_buf, sizeof(gps_last_nmea) - 1U);
                    gps_last_nmea[sizeof(gps_last_nmea) - 1U] = '\0';
                }
            }
            gps_idx = 0U;
        } else if (gps_idx < (sizeof(gps_buf) - 1U)) {
            gps_buf[gps_idx++] = (char)gps_rx_byte;
        } else {
            gps_idx = 0U;
        }
        HAL_UART_Receive_IT(&huart6, &gps_rx_byte, 1);
    } else if (huart->Instance == huart3.Instance) {
        elrs_bytes_rx++;
        elrs_last_type = elrs_rx_byte;
        HAL_UART_Receive_IT(&huart3, &elrs_rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == huart6.Instance) {
        HAL_UART_Receive_IT(&huart6, &gps_rx_byte, 1);
    } else if (huart->Instance == huart3.Instance) {
        HAL_UART_Receive_IT(&huart3, &elrs_rx_byte, 1);
    } else if (huart->Instance == PC_UART.Instance) {
        HAL_UART_Receive_IT(&PC_UART, &pc_rx_byte, 1);
    }
}

int main(void)
{
  MPU_Config();
  HAL_Init();
  SystemClock_Config();
  DIDI_ClockFix();

  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SDMMC1_SD_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART6_UART_Init();
  MX_FATFS_Init();
  MX_USB_DEVICE_Init();

  DIDI_ApplyFixes();

  HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);

  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(BARO_CS_GPIO_Port, BARO_CS_Pin, GPIO_PIN_SET);

  HAL_Delay(50);

  SPI1_WriteReg(IMU_CS_GPIO_Port, IMU_CS_Pin, ICM_PWR_MGMT0, 0x0FU);
  HAL_Delay(60);

  SPI1_WriteReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_PRS_CFG, 0x01U);
  SPI1_WriteReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_TMP_CFG, 0x80U);
  SPI1_WriteReg(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_MEAS_CFG, 0x07U);

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
#if USE_TIM1_SERVO4
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
#endif

  Set_PWM_Us(&htim2, TIM_CHANNEL_3, 1500U);
#if USE_TIM1_SERVO4
  Set_PWM_Us(&htim1, TIM_CHANNEL_1, 1500U);
#endif
  Set_PWM_Us(&htim3, TIM_CHANNEL_3, 1000U);
  Set_PWM_Us(&htim3, TIM_CHANNEL_4, 1000U);
  Servos_Center();

  HAL_UART_Receive_IT(&PC_UART, &pc_rx_byte, 1);
  HAL_UART_Receive_IT(&huart6,  &gps_rx_byte, 1);
  HAL_UART_Receive_IT(&huart3,  &elrs_rx_byte, 1);

  Beep_Ms(300);
  Boot_Calibrate();
  if (imu_ok) {
      Beep_Ms(80); HAL_Delay(100); Beep_Ms(80);
      stab_on = 1;
  } else {
      Beep_Ms(700);
  }
  Flight_Run();

  uint32_t last_ctrl = HAL_GetTick();
  uint32_t last_tlm  = HAL_GetTick();

  while (1)
  {
    if (cmd_ready) {
      Handle_PC_Cmd(cmd_buf);
      cmd_ready = 0;
    }

    uint32_t now = HAL_GetTick();

    if ((now - last_ctrl) >= CTRL_PERIOD_MS) {
      float dt = (float)(now - last_ctrl) * 0.001f;
      last_ctrl = now;
      if (dt > 0.05f) dt = 0.05f;

      float acc[3], gyr[3];
      IMU_Read(acc, gyr);
      gyro_rads[0] = (gyr[0] - gyro_bias[0]) * DEG2RAD;
      gyro_rads[1] = (gyr[1] - gyro_bias[1]) * DEG2RAD;
      gyro_rads[2] = (gyr[2] - gyro_bias[2]) * DEG2RAD;

      if (imu_ok) {
        Mahony_Update(gyro_rads[0], gyro_rads[1], gyro_rads[2], acc[0], acc[1], acc[2], dt);
        Update_Tilt();
        if (stab_on) {
          Stabilize_Run();
        }
      }
    }

    if ((now - last_tlm) >= TLM_PERIOD_MS) {
      last_tlm = now;

      uint8_t pbuf[3] = {0};
      if (!baro_hold) {
        SPI1_ReadBurst(BARO_CS_GPIO_Port, BARO_CS_Pin, DPS_PSR_B2, 0x80U, pbuf, 3);
      }
      int32_t raw_press = ((int32_t)pbuf[0] << 16) | ((int32_t)pbuf[1] << 8) | pbuf[2];
      if (raw_press & 0x800000) raw_press -= 0x1000000;

      uint32_t adc11 = Read_ADC_Ch(ADC_CHANNEL_11);
      uint32_t adc15 = Read_ADC_Ch(ADC_CHANNEL_15);
      uint8_t sd_cd  = (uint8_t)HAL_GPIO_ReadPin(SD_CD_GPIO_Port, SD_CD_Pin);

      float s_p = 2.0f*(q0*q2 - q3*q1);
      if (s_p > 1.0f) s_p = 1.0f;
      if (s_p < -1.0f) s_p = -1.0f;
      float roll_e  = atan2f(2.0f*(q0*q1 + q2*q3), 1.0f - 2.0f*(q1*q1 + q2*q2)) * RAD2DEG;
      float pitch_e = asinf(s_p) * RAD2DEG;
      float yaw_e   = atan2f(2.0f*(q0*q3 + q1*q2), 1.0f - 2.0f*(q2*q2 + q3*q3)) * RAD2DEG;

      char tlm[192];
      snprintf(tlm, sizeof(tlm),
               "TLM,%.2f,%.2f,%.2f,%ld,%lu,%lu,%u,%lu,%lu,%.1f,%.1f,%.1f,%u,%u,%u\r\n",
               pitch_e, roll_e, yaw_e, (long)raw_press,
               (unsigned long)adc11, (unsigned long)adc15,
               sd_cd, (unsigned long)gps_bytes_rx, (unsigned long)elrs_bytes_rx,
               lean1, lean2, spin_deg, out1_us, out2_us, (unsigned)stab_on);
      PC_SendEx(tlm, 0U);
    }
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 18;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOMEDIUM;
  RCC_OscInitStruct.PLL.PLLFRACN = 6144;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_ADC1_Init(void)
{
  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_16B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.Oversampling.Ratio = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x109093DC;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_SDMMC1_SD_Init(void)
{
  hsd1.Instance = SDMMC1;
  hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
  hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
  hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
  hsd1.Init.ClockDiv = 2;
  return;

  hsd1.Instance = SDMMC1;
  hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
  hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
  hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_DISABLE;
  hsd1.Init.ClockDiv = 0;
  if (HAL_SD_Init(&hsd1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_SPI1_Init(void)
{
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM1_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_TIM_MspPostInit(&htim1);
}

static void MX_TIM2_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 63;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_TIM_MspPostInit(&htim2);
}

static void MX_TIM3_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_TIM_MspPostInit(&htim3);
}

static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART3_UART_Init(void)
{
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART6_UART_Init(void)
{
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  huart6.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart6.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart6.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart6, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart6, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  HAL_GPIO_WritePin(BARO_CS_GPIO_Port, BARO_CS_Pin, GPIO_PIN_SET);

  HAL_GPIO_WritePin(GPIOE, LED_Pin|BUZZER_Pin, GPIO_PIN_RESET);

  HAL_GPIO_WritePin(imu_cs_GPIO_Port, imu_cs_Pin, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = BARO_CS_Pin|LED_Pin|BUZZER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = SD_CD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SD_CD_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = imu_cs_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(imu_cs_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = IMU_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IMU_INT_GPIO_Port, &GPIO_InitStruct);
}

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  HAL_MPU_Disable();

  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    for (volatile uint32_t i = 0; i < 2000000UL; i++) { }
  }
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif