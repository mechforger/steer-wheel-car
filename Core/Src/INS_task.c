#include "INS_task.h"
#include "MahonyAHRS.h"
#include "bmi088driver.h"
#include "bsp_spi.h"
#include "main.h"
#include "spi.h"
#include "stdbool.h"
#include "stm32g4xx_hal_gpio.h"
#include "struct_typedef.h"
#include <math.h>
#include <stdint.h>

extern DMA_HandleTypeDef hdma_spi2_rx;
extern DMA_HandleTypeDef hdma_spi2_tx;
static volatile bool readturn = 0;
static volatile bool finishread = 0;
static volatile bool gyro_read_flag = 0;
static volatile bool accel_read_flag = 0;
/* magnetometer removed */
static volatile uint8_t imu_start_dma_flag = 0;

uint8_t gyro_dma_rx_buf[8];
uint8_t gyro_dma_tx_buf[8] = {0x82, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t accel_dma_rx_buf[9];
uint8_t accel_dma_tx_buf[9] = {0x92, 0xFF, 0xFF, 0xFF, 0xFF,
                               0xFF, 0xFF, 0xFF, 0xFF};


fp32 INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f}; // 欧拉角 单位 rad
fp32 INS_WorldGyro[3] = {0.0f, 0.0f, 0.0f}; // 世界系角速度 单位 rad/s
extern SPI_HandleTypeDef hspi2;
bmi088_real_data_t bmi088_real_data;

static void imu_cmd_spi_dma(void);
static void AHRS_init(fp32 quat[4], fp32 accel[3]);
static void AHRS_update(fp32 quat[4], fp32 time, fp32 gyro[3], fp32 accel[3]);
static void get_angle(fp32 q[4], fp32 *yaw, fp32 *pitch, fp32 *roll);

void INS_task_Init(void) {
  while (BMI088_init()) {
  };
  BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel,
              &bmi088_real_data.temp);

  AHRS_init(INS_quat, bmi088_real_data.accel);
  //hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8; // TODO
  spi2_DMA_init((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, 8);
  imu_start_dma_flag = 1;
}

void INS_task(void) {
  // 陀螺仪
  if (readturn == 0) {
    imu_cmd_spi_dma();

  }

  // 加速度计
  if (readturn == 1) {
    imu_cmd_spi_dma();

  }

  if (finishread) {
    AHRS_update(INS_quat, 0.001f, bmi088_real_data.gyro,
                bmi088_real_data.accel);
    get_angle(INS_quat, INS_angle + INS_YAW_ADDRESS_OFFSET,
              INS_angle + INS_PITCH_ADDRESS_OFFSET,
              INS_angle + INS_ROLL_ADDRESS_OFFSET);
    CalcWorldGyro(bmi088_real_data.gyro, INS_quat, INS_WorldGyro);
    finishread = 0;
  }
}

static void AHRS_init(fp32 quat[4], fp32 accel[3]) {
  quat[0] = 1.0f;
  quat[1] = 0.0f;
  quat[2] = 0.0f;
  quat[3] = 0.0f;
}
static void AHRS_update(fp32 quat[4], fp32 time, fp32 gyro[3], fp32 accel[3]) {
  /* No magnetometer: pass zeros for magnetic field */
  MahonyAHRSupdate(quat, gyro[0], gyro[1], gyro[2], accel[0], accel[1],
                   accel[2], 0.0f, 0.0f, 0.0f);
}
static void get_angle(fp32 q[4], fp32 *yaw, fp32 *pitch, fp32 *roll) {
  *yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f);
  *pitch = asinf(-2.0f * (q[1] * q[3] - q[0] * q[2]));
  *roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
                 2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f);
}

// 假设你已经定义了 Vector3 和 Quaternion 结构体

// 1. 从四元数计算旋转矩阵 (Body 到 World)
void QuatToMatrix(float q[4], float R[3][3]) {
    R[0][0] = 1.0f - 2.0f * q[2] * q[2] - 2.0f * q[3] * q[3];
    R[0][1] = 2.0f * (q[1] * q[2] - q[0] * q[3]);
    R[0][2] = 2.0f * (q[1] * q[3] + q[0] * q[2]);
    
    R[1][0] = 2.0f * (q[1] * q[2] + q[0] * q[3]);
    R[1][1] = 1.0f - 2.0f * q[1] * q[1] - 2.0f * q[3] * q[3];
    R[1][2] = 2.0f * (q[2] * q[3] - q[0] * q[1]);
    
    R[2][0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    R[2][1] = 2.0f * (q[2] * q[3] + q[0] * q[1]);
    R[2][2] = 1.0f - 2.0f * q[1] * q[1] - 2.0f * q[2] * q[2];
}

// 2. 将载体系角速度投影到世界系
void CalcWorldGyro(float gyro_body[3], float q[4], float gyro_world[3]) {
    float R[3][3];
    QuatToMatrix(q, R);

    // 矩阵乘法: gyro_world = R * gyro_body
    gyro_world[0] = R[0][0] * gyro_body[0] + R[0][1] * gyro_body[1] + R[0][2] * gyro_body[2];
    gyro_world[1] = R[1][0] * gyro_body[0] + R[1][1] * gyro_body[1] + R[1][2] * gyro_body[2];
    gyro_world[2] = R[2][0] * gyro_body[0] + R[2][1] * gyro_body[1] + R[2][2] * gyro_body[2];
}


static void imu_cmd_spi_dma(void) {
  // 开启陀螺仪的DMA传输
  if (readturn == 0 && !(hdma_spi2_rx.Instance->CCR & DMA_CCR_EN) &&
      !(hdma_spi2_tx.Instance->CCR & DMA_CCR_EN)) {

    HAL_GPIO_WritePin(BMI088_CS_GYRO_GPIO_Port, BMI088_CS_GYRO_Pin,
                      GPIO_PIN_RESET);
    spi2_DMA_enable((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, 8);
    gyro_read_flag = 1;
    readturn = 1;
    return;
  }
  // 开启加速度计的DMA传输
  if (readturn == 1 && !(hdma_spi2_tx.Instance->CCR & DMA_CCR_EN) &&
      !(hdma_spi2_rx.Instance->CCR & DMA_CCR_EN)) {

    HAL_GPIO_WritePin(BMI088_CS_ACC_GPIO_Port, BMI088_CS_ACC_Pin,
                      GPIO_PIN_RESET);
    spi2_DMA_enable((uint32_t)accel_dma_tx_buf, (uint32_t)accel_dma_rx_buf, 9);
    accel_read_flag = 1;
    readturn = 0;
    return;
  }
}

void user_dma_rxcpltcallback(DMA_HandleTypeDef *hdma) {
  if (gyro_read_flag) {
    //删除DMA_CCR_EN标志位
    hdma_spi2_rx.Instance->CCR &= ~DMA_CCR_EN;
    hdma_spi2_tx.Instance->CCR &= ~DMA_CCR_EN;
    HAL_GPIO_WritePin(BMI088_CS_GYRO_GPIO_Port, BMI088_CS_GYRO_Pin, GPIO_PIN_SET);
    BMI088_gyro_read_over(gyro_dma_rx_buf + BMI088_GYRO_RX_BUF_DATA_OFFSET,
                          bmi088_real_data.gyro);
    gyro_read_flag = 0;
  }
  if (accel_read_flag) {
    //删除DMA_CCR_EN标志位
    hdma_spi2_rx.Instance->CCR &= ~DMA_CCR_EN;
    hdma_spi2_tx.Instance->CCR &= ~DMA_CCR_EN;
    HAL_GPIO_WritePin(BMI088_CS_ACC_GPIO_Port, BMI088_CS_ACC_Pin, GPIO_PIN_SET);
    BMI088_accel_read_over(accel_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET,
                           bmi088_real_data.accel, &bmi088_real_data.time);
    finishread = 1;
    accel_read_flag = 0;
  }
}
