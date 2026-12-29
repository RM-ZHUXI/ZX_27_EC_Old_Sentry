/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_board_IMU.cpp
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/18
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Board IMU(BMI088) mod-layer driver. Hardware resource
  *                   mapping follows the old control project:
  *                   SPI1 + PA4(accel CS) + PB0(gyro CS).
  ******************************************************************************
  */
/* USER CODE END Header */

#include "mod_Board_IMU.h"
#include "stm32f4xx_hal.h"
#include "tim.h"
#include <cmath>
#include <cstring>

namespace
{
    constexpr float kRadToDeg = BOARD_IMU_RAD_TO_DEG;
    constexpr float kDegToRad = BOARD_IMU_DEG_TO_RAD;
}

namespace
{
    inline float Board_Imu_Wrap_Deg(float deg)
    {
        while (deg > 180.0f) { deg -= 360.0f; }
        while (deg < -180.0f) { deg += 360.0f; }
        return deg;
    }


}

float Class_Board_IMU::Get_Roll() const
{
#if BOARD_IMU_ENABLE_MOUNT_OFFSET
    return Data.Roll + BOARD_IMU_MOUNT_ROLL_OFFSET_DEG;
#else
    return Data.Roll;
#endif
}

float Class_Board_IMU::Get_Pitch() const
{
#if BOARD_IMU_ENABLE_MOUNT_OFFSET
    return Data.Pitch + BOARD_IMU_MOUNT_PITCH_OFFSET_DEG;
#else
    return Data.Pitch;
#endif
}

float Class_Board_IMU::Get_Yaw() const
{
#if BOARD_IMU_ENABLE_MOUNT_OFFSET
    return Board_Imu_Wrap_Deg(Data.Yaw + BOARD_IMU_MOUNT_YAW_OFFSET_DEG);
#else
    return Data.Yaw;
#endif
}

float Class_Board_IMU::Get_Yaw_Total() const
{
#if BOARD_IMU_ENABLE_MOUNT_OFFSET
    return Data.Yaw_Total + BOARD_IMU_MOUNT_YAW_OFFSET_DEG;
#else
    return Data.Yaw_Total;
#endif
}


void Class_Board_IMU::Update_Control_Filter(float pitch_rate_raw_dps)
{
    if (!Is_Alive(BOARD_IMU_LOOP_UPDATE_PERIOD_MS * 4U))
    {
        return;
    }

    const uint32_t update_count = Diag.Update_Count;
    if (update_count == Control_Filter_Update_Count)
    {
        return;
    }
    Control_Filter_Update_Count = update_count;

#if BOARD_IMU_ENABLE_CTRL_FILTER
    Control_Yaw_Filter.Set_Now(Get_Yaw());
    Control_Yaw_Filter.TIM_Calculate_PeriodElapsedCallback();
    Control_Yaw_Filtered_Deg = Control_Yaw_Filter.Get_Out();

    Control_Pitch_Filter.Set_Now(Get_Pitch());
    Control_Pitch_Filter.TIM_Calculate_PeriodElapsedCallback();
    Control_Pitch_Filtered_Deg = Control_Pitch_Filter.Get_Out();

    Control_Pitch_Rate_Filter.Set_Now(pitch_rate_raw_dps);
    Control_Pitch_Rate_Filter.TIM_Calculate_PeriodElapsedCallback();
    Control_Pitch_Rate_Filtered_Dps = Control_Pitch_Rate_Filter.Get_Out();
#else
    Control_Yaw_Filtered_Deg = Get_Yaw();
    Control_Pitch_Filtered_Deg = Get_Pitch();
    Control_Pitch_Rate_Filtered_Dps = pitch_rate_raw_dps;
#endif
}

float Class_Board_IMU::Map_Pitch_To_Feedback(const Struct_Board_IMU_Pitch_Map_Config &cfg, float imu_pitch_raw_deg) const
{
    if (!cfg.map_enable)
    {
        float out = cfg.feedback_zero_deg + (imu_pitch_raw_deg - cfg.fallback_zero_deg);
        if (out > cfg.sanity_max_deg) out = cfg.sanity_max_deg;
        if (out < cfg.sanity_min_deg) out = cfg.sanity_min_deg;
        return out;
    }

    if ((cfg.raw_max_deg - cfg.raw_zero_deg) < 1e-4f || (cfg.raw_zero_deg - cfg.raw_min_deg) < 1e-4f)
    {
        float out = cfg.feedback_zero_deg + (imu_pitch_raw_deg - cfg.fallback_zero_deg);
        if (out > cfg.sanity_max_deg) out = cfg.sanity_max_deg;
        if (out < cfg.sanity_min_deg) out = cfg.sanity_min_deg;
        return out;
    }

    float out = cfg.feedback_zero_deg;
    if (imu_pitch_raw_deg >= cfg.raw_zero_deg)
    {
        const float k_up = (cfg.feedback_max_deg - cfg.feedback_zero_deg) / (cfg.raw_max_deg - cfg.raw_zero_deg);
        out = cfg.feedback_zero_deg + (imu_pitch_raw_deg - cfg.raw_zero_deg) * k_up;
    }
    else
    {
        const float k_down = (cfg.feedback_zero_deg - cfg.feedback_min_deg) / (cfg.raw_zero_deg - cfg.raw_min_deg);
        out = cfg.feedback_zero_deg + (imu_pitch_raw_deg - cfg.raw_zero_deg) * k_down;
    }

    if (out > cfg.sanity_max_deg) out = cfg.sanity_max_deg;
    if (out < cfg.sanity_min_deg) out = cfg.sanity_min_deg;
    return out;
}

float Class_Board_IMU::Map_Pitch_Rate_To_Feedback(const Struct_Board_IMU_Pitch_Map_Config &cfg,
                                                   float imu_pitch_raw_deg,
                                                   float imu_pitch_raw_rate_dps) const
{
    if (!cfg.map_enable)
    {
        return imu_pitch_raw_rate_dps;
    }

    if ((cfg.raw_max_deg - cfg.raw_zero_deg) < 1e-4f || (cfg.raw_zero_deg - cfg.raw_min_deg) < 1e-4f)
    {
        return imu_pitch_raw_rate_dps;
    }

    const float slope = (imu_pitch_raw_deg >= cfg.raw_zero_deg)
                            ? ((cfg.feedback_max_deg - cfg.feedback_zero_deg) / (cfg.raw_max_deg - cfg.raw_zero_deg))
                            : ((cfg.feedback_zero_deg - cfg.feedback_min_deg) / (cfg.raw_zero_deg - cfg.raw_min_deg));
    return imu_pitch_raw_rate_dps * slope;
}

void Class_Board_IMU::Init(SPI_HandleTypeDef *hspi)
{
    // MX_TIM10_Init 已在 main 中执行。先关热，再做可能失败的 IMU 初始化。
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, 0U);
    SPI_Handler = hspi;
    Data = {};

    // 40℃附近静置260s漂移-7deg，备用零偏由-0.01279修正为-0.0132598963 rad/s。
    // 启用自动校准时用实测均值覆盖；关闭校准时直接沿用此固定值。
    Data.Gyro_Offset[2] = BoardImuCalibration::kFallbackZRadS;

    Diag = {};
    Heater.Reset(HAL_GetTick());
    Temperature_Poll_Tick = HAL_GetTick();
    SPI_Transfer_OK = true;
    // [手眼标定USB 2026-10-06] 初始化期间不得发布伪造的单位姿态。
    Attitude_Snapshot = {};
    Last_Update_Tick_Internal = 0U;
    Calibration.Reset(BOARD_IMU_AUTO_CALIB_SAMPLE_TARGET, BOARD_IMU_AUTO_CALIB_STABLE_HOLD_MS,
                      BOARD_IMU_MEKF_INIT_MAX_GAP_MS);
    Control_Yaw_Filter.Init(BOARD_IMU_CTRL_YAW_FILTER_ALPHA, 0.0f);
    Control_Pitch_Filter.Init(BOARD_IMU_CTRL_PITCH_FILTER_ALPHA, 0.0f);
    Control_Pitch_Rate_Filter.Init(BOARD_IMU_PITCH_RATE_CTRL_FILTER_ALPHA, 0.0f);
    for (uint8_t i = 0U; i < 3U; ++i)
    {
        MEKF_Accel_Filter[i].Init(BOARD_IMU_MEKF_ACCEL_FILTER_ALPHA, 0.0f);
        MEKF_Gyro_Filter[i].Init(BOARD_IMU_MEKF_GYRO_FILTER_ALPHA, 0.0f);
        MEKF_Accel_Filtered[i] = 0.0f;
        MEKF_Gyro_Filtered[i] = 0.0f;
    }
    MEKF_Filter_Seeded = false;
    State_FSM.Init();
    Control_Yaw_Filtered_Deg = 0.0f;
    Control_Pitch_Filtered_Deg = 0.0f;
    Control_Pitch_Rate_Filtered_Dps = 0.0f;
    Control_Filter_Update_Count = 0U;
    Diag.Init_Tick = HAL_GetTick();
    Diag.Init_OK = Configure();
    if (!Diag.Init_OK || !SPI_Transfer_OK)
    {
        Diag.Init_OK = false;
        Heater.Trip(BoardImuHeater::Fault::Sensor);
    }
    else if (HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1) != HAL_OK)
    {
        Heater.Trip(BoardImuHeater::Fault::Pwm);
    }
    else
    {
        Diag.Heater_PWM_Ready = true;
    }
    Apply_Heater_Output();
    Attitude_MEKF.Init(static_cast<float>(BOARD_IMU_LOOP_UPDATE_PERIOD_MS) * 0.001f,
                       BOARD_IMU_MEKF_ACCEL_NOISE,
                       BOARD_IMU_MEKF_GYRO_NOISE,
                       BOARD_IMU_MEKF_GYRO_BIAS_NOISE,
                       BOARD_IMU_MEKF_ACCEL_CORRECT_TOL_G);
}

bool Class_Board_IMU::Configure()
{
    if (SPI_Handler == nullptr)
    {
        return false;
    }

    /*
     * BMI088 accel has a known SPI bring-up characteristic: after power-on or
     * soft-reset, the first accel read can be invalid while the device switches
     * from the default interface state into stable SPI communication. In the
     * previous version we only read the accel chip-id once and returned false
     * immediately when that first read was 0xFF. Gyro could already read 0x0F,
     * so the whole init stopped on accel only.
     *
     * Here we keep the fix minimal: do several accel chip-id retries with short
     * CS re-toggle / delay before deciding init failed.
     */
    const auto read_accel_chip_id_retry = [this]() -> uint8_t
    {
        uint8_t chip_id = 0xFFU;
        for (uint8_t i = 0U; i < 6U; ++i)
        {
            Accel_Unselect();
            HAL_Delay(1);
            chip_id = Accel_Read_Byte(BMI088_ACC_CHIP_ID);
            if (chip_id == BMI088_ACC_CHIP_ID_VALUE)
            {
                break;
            }
            HAL_Delay(1);
        }
        return chip_id;
    };

    Accel_Unselect();
    Gyro_Unselect();
    HAL_Delay(5);

    Diag.Acc_Chip_Id = read_accel_chip_id_retry();
    Diag.Gyro_Chip_Id = Gyro_Read_Byte(BMI088_GYRO_CHIP_ID);

    if (Diag.Gyro_Chip_Id != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return false;
    }

    if (Diag.Acc_Chip_Id != BMI088_ACC_CHIP_ID_VALUE)
    {
        return false;
    }

    Accel_Write_Byte(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
    HAL_Delay(80);
    Gyro_Write_Byte(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
    HAL_Delay(80);

    /* accel needs the same retry again after soft-reset */
    Diag.Acc_Chip_Id = read_accel_chip_id_retry();
    Diag.Gyro_Chip_Id = Gyro_Read_Byte(BMI088_GYRO_CHIP_ID);
    if (Diag.Acc_Chip_Id != BMI088_ACC_CHIP_ID_VALUE || Diag.Gyro_Chip_Id != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return false;
    }

    Accel_Write_Byte(BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON);
    HAL_Delay(2);
    Accel_Write_Byte(BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE);
    HAL_Delay(2);
    Accel_Write_Byte(BMI088_ACC_CONF, BMI088_ACC_CONF_MUST_SET | BMI088_ACC_NORMAL | BMI088_ACC_800_HZ);
    HAL_Delay(2);
    Accel_Write_Byte(BMI088_ACC_RANGE, BMI088_ACC_RANGE_6G);
    HAL_Delay(2);

    Gyro_Write_Byte(BMI088_GYRO_RANGE, BMI088_GYRO_2000);
    HAL_Delay(2);
    Gyro_Write_Byte(BMI088_GYRO_BANDWIDTH, BMI088_GYRO_BANDWIDTH_MUST_SET | BMI088_GYRO_2000_230_HZ);
    HAL_Delay(2);
    Gyro_Write_Byte(BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE);
    HAL_Delay(2);
    Gyro_Write_Byte(BMI088_GYRO_CTRL, BMI088_DRDY_ON);
    HAL_Delay(2);

    Diag.Acc_Chip_Id = read_accel_chip_id_retry();
    Diag.Gyro_Chip_Id = Gyro_Read_Byte(BMI088_GYRO_CHIP_ID);

    return (Diag.Acc_Chip_Id == BMI088_ACC_CHIP_ID_VALUE && Diag.Gyro_Chip_Id == BMI088_GYRO_CHIP_ID_VALUE);
}

bool Class_Board_IMU::Calibrate_Gyro(uint16_t sample_count, uint32_t sample_interval_ms)
{
#if BOARD_IMU_ENABLE_AUTO_STATIC_CALIBRATION
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const bool accepted = Diag.Init_OK && !Diag.Auto_Calibrated && !Diag.Kalman_Ready &&
                          sample_count > 0U && sample_interval_ms == BOARD_IMU_LOOP_UPDATE_PERIOD_MS;
    if (accepted)
    {
        Calibration.Reset(sample_count, BOARD_IMU_AUTO_CALIB_STABLE_HOLD_MS,
                          BOARD_IMU_MEKF_INIT_MAX_GAP_MS);
        Interrupt_Startup_Calibration();
    }
    __set_PRIMASK(irq_state);
    return accepted;
#else
    (void)sample_count;
    (void)sample_interval_ms;
    return false;
#endif
}

bool Class_Board_IMU::Temperature_Ready_For_Bias(uint32_t now_tick) const
{
    return Diag.Temperature_Valid && Diag.Heater_PWM_Ready &&
           now_tick - Diag.Temperature_Last_Valid_Tick <= BoardImuHeater::kSampleTimeoutMs &&
           Heater.fault == BoardImuHeater::Fault::None && Heater.state == BoardImuHeater::State::Stable;
}

void Class_Board_IMU::Interrupt_Startup_Calibration()
{
    Calibration.Interrupt();
    Diag.Temperature_Ready_For_Calibration = false;
    Diag.Online_Bias_Tracking = false;
    Diag.Z_Bias_Tracking = false;
    Diag.Z_Bias_Static_Hold_Ms = 0U;
    Diag.Stationary_Hold_Ms = 0U;
    if (!Diag.Auto_Calibrated)
    {
        Diag.Auto_Calib_Sample_Count = 0U;
        Diag.Calib_Stationary_Hold_Ms = 0U;
        Set_Auto_Calib_State(Board_IMU_AutoCalib_WaitTemperature);
        Diag.Init_Valid_Hold_Ms = 0U;
    }
}

Struct_Board_IMU_Attitude_Snapshot Class_Board_IMU::Read_Attitude_Snapshot() const
{
    // [手眼标定USB 2026-10-06] 单核中断互斥；只复制几十字节，不等待SPI或USB。
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    Struct_Board_IMU_Attitude_Snapshot snapshot = Attitude_Snapshot;
    snapshot.valid = snapshot.valid && Diag.Init_OK && Diag.Kalman_Ready;
    __set_PRIMASK(irq_state);
    return snapshot;
}

void Class_Board_IMU::Apply_Heater_Output()
{
    const float duty = Diag.Heater_PWM_Ready && Heater.fault == BoardImuHeater::Fault::None
                           ? BoardImuHeater::Clamp(Heater.duty, 0.0f, BoardImuHeater::kMaxDuty)
                           : 0.0f;
    // 沿用 CubeMX 的 TIM10 50Hz PWM；热系统不需要改变控制定时器频率。
    const uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim10) + 1U;
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, static_cast<uint32_t>(duty * period));
    Diag.Heater_Duty_Percent = duty * 100.0f;
    Diag.Heater_Integral_Percent = Heater.integral * 100.0f;
    Diag.Heater_Error_C = Heater.error;
    Diag.Heater_State = static_cast<uint8_t>(Heater.state);
    Diag.Heater_Fault = static_cast<uint8_t>(Heater.fault);
    Diag.Heater_Stable_Hold_Ms = Heater.stable_ms;
}

void Class_Board_IMU::Heater_Safety_Tick()
{
    // 主循环 IMU 模式也适用：只保护状态和 CCR，绝不在关中断期间做 SPI。
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    Heater.CheckTimeout(now);
    if (Diag.Temperature_Valid && now - Diag.Temperature_Last_Valid_Tick > BoardImuHeater::kSampleTimeoutMs)
        Diag.Temperature_Valid = false;
    Apply_Heater_Output();
    __set_PRIMASK(irq_state);
}

void Class_Board_IMU::Update_Temperature(uint32_t now_tick)
{
    if (now_tick - Diag.Init_Tick < BoardImuHeater::kStartupMs ||
        now_tick - Temperature_Poll_Tick < BoardImuHeater::kPollMs)
        return;
    Temperature_Poll_Tick = now_tick;
    uint8_t temp_buf[2] = {};
    // HAL 返回 OK 不代表从设备在线。额外检查 ID，避免断线全零被当成 23℃持续加热。
    const uint8_t chip_id = Accel_Read_Byte(BMI088_ACC_CHIP_ID);
    // 此函数已有 address + dummy + MSB + LSB 的正确 SPI 时序。
    Accel_Read_Buffer(BMI088_TEMP_M, temp_buf, 2U);
    float temperature = 0.0f;
    const bool valid = SPI_Transfer_OK && chip_id == BMI088_ACC_CHIP_ID_VALUE &&
                       BoardImuHeater::DecodeTemperature(temp_buf[0], temp_buf[1], temperature);
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    Diag.Temperature_Valid = valid;
    if (valid)
    {
        Data.Temperature = temperature;
        Diag.Temperature_Last_Valid_Tick = now_tick;
    }
    Heater.Sample(temperature, valid, now_tick);
    Apply_Heater_Output();
    __set_PRIMASK(irq_state);
}

bool Class_Board_IMU::Update()
{
    if (!Diag.Init_OK || SPI_Handler == nullptr)
    {
        return false;
    }

    uint8_t acc_buf[6] = {0};
    uint8_t gyro_buf[6] = {0};

    SPI_Transfer_OK = true;
    Accel_Read_Buffer(BMI088_ACC_XOUT_L, acc_buf, 6);
    Gyro_Read_Buffer(BMI088_GYRO_X_L, gyro_buf, 6);
    if (!SPI_Transfer_OK)
    {
        const uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        Heater.Trip(BoardImuHeater::Fault::Sensor);
        Diag.Temperature_Valid = false;
        Interrupt_Startup_Calibration();
        Apply_Heater_Output();
        __set_PRIMASK(irq_state);
        return false; // 不把失败传输得到的零填充数据送入姿态解算。
    }
    Update_Temperature(HAL_GetTick());
    const uint32_t now_tick = HAL_GetTick();
    const bool temperature_ready = Temperature_Ready_For_Bias(now_tick);
    Diag.Temperature_Ready_For_Calibration = temperature_ready;

    const int16_t ax_raw = static_cast<int16_t>((static_cast<uint16_t>(acc_buf[1]) << 8) | acc_buf[0]);
    const int16_t ay_raw = static_cast<int16_t>((static_cast<uint16_t>(acc_buf[3]) << 8) | acc_buf[2]);
    const int16_t az_raw = static_cast<int16_t>((static_cast<uint16_t>(acc_buf[5]) << 8) | acc_buf[4]);

    const int16_t gx_raw = static_cast<int16_t>((static_cast<uint16_t>(gyro_buf[1]) << 8) | gyro_buf[0]);
    const int16_t gy_raw = static_cast<int16_t>((static_cast<uint16_t>(gyro_buf[3]) << 8) | gyro_buf[2]);
    const int16_t gz_raw = static_cast<int16_t>((static_cast<uint16_t>(gyro_buf[5]) << 8) | gyro_buf[4]);

    Data.Accel[0] = static_cast<float>(ax_raw) * BOARD_IMU_BMI088_ACCEL_SEN_6G;
    Data.Accel[1] = static_cast<float>(ay_raw) * BOARD_IMU_BMI088_ACCEL_SEN_6G;
    Data.Accel[2] = static_cast<float>(az_raw) * BOARD_IMU_BMI088_ACCEL_SEN_6G;

    const float gyro_raw_x = static_cast<float>(gx_raw) * BOARD_IMU_BMI088_GYRO_SEN_2000;
    const float gyro_raw_y = static_cast<float>(gy_raw) * BOARD_IMU_BMI088_GYRO_SEN_2000;
    const float gyro_raw_z = static_cast<float>(gz_raw) * BOARD_IMU_BMI088_GYRO_SEN_2000;

    Data.Gyro[0] = gyro_raw_x - Data.Gyro_Offset[0];
    Data.Gyro[1] = gyro_raw_y - Data.Gyro_Offset[1];
    Data.Gyro[2] = gyro_raw_z - Data.Gyro_Offset[2];

    Update_Sensor_Filter();

    const float accel_norm_g = sqrtf(MEKF_Accel_Filtered[0] * MEKF_Accel_Filtered[0] +
                                     MEKF_Accel_Filtered[1] * MEKF_Accel_Filtered[1] +
                                     MEKF_Accel_Filtered[2] * MEKF_Accel_Filtered[2]);
    Diag.Accel_Norm_G = accel_norm_g;

    /* 日志显示：未标定时 gyro_z 原始角速度在静止桌面上仍有 ±0.6~2.8 dps 抖动。
     * 如果直接用严格 0.12 dps 阈值，Auto_Calib_State 会长期停在“等待静止”，Yaw 零偏一直为 0。
     * 这里改成两级阈值：首次自动标定用宽阈值；标定完成后的在线跟踪用严阈值。
     */
    const bool initial_calibration_pending = BOARD_IMU_ENABLE_AUTO_STATIC_CALIBRATION && !Diag.Auto_Calibrated;
    const float stationary_gyro_threshold_dps = initial_calibration_pending
                                                    ? BOARD_IMU_AUTO_CALIB_GYRO_DPS_THRESHOLD
                                                    : BOARD_IMU_ONLINE_BIAS_GYRO_DPS_THRESHOLD;
    const float stationary_gyro_threshold_radps = stationary_gyro_threshold_dps * kDegToRad;
    const bool gyro_nearly_static = (fabsf(MEKF_Gyro_Filtered[0]) <= stationary_gyro_threshold_radps) &&
                                    (fabsf(MEKF_Gyro_Filtered[1]) <= stationary_gyro_threshold_radps) &&
                                    (fabsf(MEKF_Gyro_Filtered[2]) <= stationary_gyro_threshold_radps);
    const bool accel_nearly_static = fabsf(accel_norm_g - 1.0f) <= BOARD_IMU_STATIONARY_ACCEL_G_TOL;
    Diag.Is_Stationary = gyro_nearly_static && accel_nearly_static;

    /* [Z轴温度漂移跟踪 2026-11-27]
     * X/Y零偏由加速度修正，Z没有观测，且温度变化会让Z零偏缓慢变化。
     * 这里只要求Z轴准静止+重力有效，不要求X/Y都静止，避免云台微小振动使在线跟踪永不触发。
     * 2s准静止后以很慢的IIR更新Gyro_Offset[2]；有真实慢速转动时门限会自动退出。 */
    const float z_bias_gate_radps = 0.25f * kDegToRad;
    const bool z_quasi_static = Diag.Auto_Calibrated && temperature_ready &&
                                (fabsf(MEKF_Gyro_Filtered[2]) <= z_bias_gate_radps) &&
                                accel_nearly_static;
    if (z_quasi_static)
    {
        if (Diag.Z_Bias_Static_Hold_Ms < 0xFFFFFFFFU - 2U)
        {
            Diag.Z_Bias_Static_Hold_Ms += 2U;
        }
    }
    else
    {
        Diag.Z_Bias_Static_Hold_Ms = 0U;
    }
    Diag.Z_Bias_Tracking = (Diag.Z_Bias_Static_Hold_Ms >= 2000U);
    if (Diag.Z_Bias_Tracking)
    {
        constexpr float kZTrackAlpha = 0.0005f;
        Data.Gyro_Offset[2] += kZTrackAlpha * (gyro_raw_z - Data.Gyro_Offset[2]);
        Data.Gyro[2] = gyro_raw_z - Data.Gyro_Offset[2];
    }

    State_FSM.TIM_Calculate_PeriodElapsedCallback();
    uint32_t update_dt_ms = 0U;
    if (Last_Update_Tick_Internal != 0U && now_tick >= Last_Update_Tick_Internal)
    {
        update_dt_ms = now_tick - Last_Update_Tick_Internal;
    }

    if (Diag.Is_Stationary)
    {
        Diag.Stationary_Hold_Ms += update_dt_ms;
    }
    else
    {
        Diag.Stationary_Hold_Ms = 0U;
    }

#if BOARD_IMU_ENABLE_AUTO_STATIC_CALIBRATION
    const float calibration_raw[3] = {gyro_raw_x, gyro_raw_y, gyro_raw_z};
    const bool calibration_completed = Calibration.Step(temperature_ready, Diag.Is_Stationary,
                                                         calibration_raw, now_tick);
    Diag.Auto_Calib_Sample_Count = Calibration.count;
    Diag.Calib_Stationary_Hold_Ms = Calibration.held_ms;
    switch (Calibration.phase)
    {
        case BoardImuCalibration::Phase::WaitTemperature:
            Set_Auto_Calib_State(Board_IMU_AutoCalib_WaitTemperature);
            break;
        case BoardImuCalibration::Phase::WaitStill:
            Set_Auto_Calib_State(Board_IMU_AutoCalib_WaitStill);
            break;
        case BoardImuCalibration::Phase::Sampling:
            Set_Auto_Calib_State(Board_IMU_AutoCalib_Sampling);
            break;
        case BoardImuCalibration::Phase::Done:
            Set_Auto_Calib_State(Board_IMU_AutoCalib_Done);
            break;
    }
    if (calibration_completed)
    {
        for (uint8_t i = 0U; i < 3U; ++i)
            Data.Gyro_Offset[i] = Calibration.mean[i];
        Data.Gyro[0] = gyro_raw_x - Data.Gyro_Offset[0];
        Data.Gyro[1] = gyro_raw_y - Data.Gyro_Offset[1];
        Data.Gyro[2] = gyro_raw_z - Data.Gyro_Offset[2];
        // 仅首次启动校准提交；此时从未对外发布可用于控制的姿态。
        Data.Yaw = Data.Yaw_Total = 0.0f;
        Attitude_MEKF.Reset();
        Diag.Kalman_Ready = false;
        Diag.Init_Valid_Hold_Ms = 0U;
        Diag.Auto_Calibrated = true;
        Diag.Last_Calibrate_Tick = now_tick;
        Diag.Stationary_Hold_Ms = 0U;
        Diag.Z_Bias_Static_Hold_Ms = 0U;
        // 新零偏下重新播种输入滤波器，避免冷机残余数据进入姿态初始化。
        MEKF_Filter_Seeded = false;
        Update_Sensor_Filter();
        Set_Fusion_State(Board_IMU_Fusion_WaitStill);
    }
#else
    Set_Auto_Calib_State(Board_IMU_AutoCalib_Skipped);
#endif

#if BOARD_IMU_ENABLE_ONLINE_BIAS_TRACK
    Diag.Online_Bias_Tracking = (Diag.Auto_Calibrated && temperature_ready && Diag.Is_Stationary &&
                                 Diag.Stationary_Hold_Ms >= BOARD_IMU_ONLINE_BIAS_STABLE_HOLD_MS);
    if (Diag.Online_Bias_Tracking)
    {
        Data.Gyro_Offset[0] += BOARD_IMU_ONLINE_BIAS_ALPHA * (gyro_raw_x - Data.Gyro_Offset[0]);
        Data.Gyro_Offset[1] += BOARD_IMU_ONLINE_BIAS_ALPHA * (gyro_raw_y - Data.Gyro_Offset[1]);
        Data.Gyro_Offset[2] += BOARD_IMU_ONLINE_BIAS_ALPHA * (gyro_raw_z - Data.Gyro_Offset[2]);
        Data.Gyro[0] = gyro_raw_x - Data.Gyro_Offset[0];
        Data.Gyro[1] = gyro_raw_y - Data.Gyro_Offset[1];
        Data.Gyro[2] = gyro_raw_z - Data.Gyro_Offset[2];
    }
    else
    {
        Diag.Online_Bias_Tracking = false;
    }
#else
    Diag.Online_Bias_Tracking = false;
#endif

    float dt_s = 0.001f;
    if (Last_Update_Tick_Internal != 0U && now_tick >= Last_Update_Tick_Internal)
    {
        dt_s = static_cast<float>(now_tick - Last_Update_Tick_Internal) * 0.001f;
        if (dt_s < 0.0005f)
        {
            dt_s = 0.0005f;
        }
        if (dt_s > 0.05f)
        {
            dt_s = 0.05f;
        }
    }
    Last_Update_Tick_Internal = now_tick;

    Update_Attitude(dt_s);

    /* [手眼标定USB 2026-10-06] 融合更新后发布同一周期的q/时间/序号；
     * 未就绪时只撤销有效性，不将回退欧拉角伪装成标定姿态。 */
    Struct_Board_IMU_Attitude_Snapshot snapshot = {};
    snapshot.valid = Diag.Kalman_Ready;
    snapshot.sequence = Attitude_Snapshot.sequence;
    if (snapshot.valid)
    {
        Attitude_MEKF.Copy_Quaternion(snapshot.q);
        snapshot.update_tick = now_tick;
        ++snapshot.sequence;
    }
    const uint32_t publish_irq_state = __get_PRIMASK();
    __disable_irq();
    Attitude_Snapshot = snapshot;
    __set_PRIMASK(publish_irq_state);

    Diag.Update_Count++;
    Diag.Last_Update_Tick = now_tick;
    return true;
}

bool Class_Board_IMU::Is_Alive(uint32_t timeout_ms, uint32_t now_tick) const
{
    if (!Diag.Init_OK || Diag.Last_Update_Tick == 0U)
    {
        return false;
    }
    if (now_tick == 0U)
    {
        now_tick = HAL_GetTick();
    }
    return (now_tick - Diag.Last_Update_Tick) <= timeout_ms;
}

void Class_Board_IMU::Set_Auto_Calib_State(uint8_t state)
{
    State_FSM.Set_Auto_Calib_State(state);
    Diag.Auto_Calib_State = State_FSM.Get_Auto_Calib_State();
}

void Class_Board_IMU::Set_Fusion_State(uint8_t state)
{
    State_FSM.Set_Fusion_State(state);
    Diag.Fusion_State = State_FSM.Get_Fusion_State();
}

void Class_Board_IMU::Update_Sensor_Filter()
{
    if (!MEKF_Filter_Seeded)
    {
        for (uint8_t i = 0U; i < 3U; ++i)
        {
            const float accel_g = Data.Accel[i] * BOARD_IMU_ACCEL_MPS2_TO_G;
            MEKF_Accel_Filter[i].Init(BOARD_IMU_MEKF_ACCEL_FILTER_ALPHA, accel_g);
            MEKF_Gyro_Filter[i].Init(BOARD_IMU_MEKF_GYRO_FILTER_ALPHA, Data.Gyro[i]);
            MEKF_Accel_Filtered[i] = accel_g;
            MEKF_Gyro_Filtered[i] = Data.Gyro[i];
        }
        MEKF_Filter_Seeded = true;
        Set_Fusion_State(Board_IMU_Fusion_WaitStill);
        return;
    }

    for (uint8_t i = 0U; i < 3U; ++i)
    {
        const float accel_g = Data.Accel[i] * BOARD_IMU_ACCEL_MPS2_TO_G;
        MEKF_Accel_Filter[i].Set_Now(accel_g);
        MEKF_Accel_Filter[i].TIM_Calculate_PeriodElapsedCallback();
        MEKF_Accel_Filtered[i] = MEKF_Accel_Filter[i].Get_Out();

        MEKF_Gyro_Filter[i].Set_Now(Data.Gyro[i]);
        MEKF_Gyro_Filter[i].TIM_Calculate_PeriodElapsedCallback();
        MEKF_Gyro_Filtered[i] = MEKF_Gyro_Filter[i].Get_Out();
    }
}

void Class_Board_IMU::Update_Attitude(float dt_s)
{
    Diag.Startup_Ready = BoardImuCalibration::StartupReady(
        BOARD_IMU_ENABLE_AUTO_STATIC_CALIBRATION != 0, Diag.Auto_Calibrated,
        Temperature_Ready_For_Bias(HAL_GetTick()), Diag.Startup_Ready);
    if (!Diag.Startup_Ready)
    {
        // 预热/校准期间继续采样与温控，但不运行融合器，也不发布有效姿态。
        Diag.Kalman_Ready = false;
        Diag.Init_Sample_Valid = false;
        Diag.Init_Valid_Hold_Ms = 0U;
        Set_Fusion_State(BOARD_IMU_ENABLE_AUTO_STATIC_CALIBRATION ?
                         Board_IMU_Fusion_WaitCalibration : Board_IMU_Fusion_WaitTemperature);
        return;
    }
#if BOARD_IMU_ENABLE_KALMAN_MEKF
    // 使用独立副本，每帧只补偿一次；自动校准/在线学习仍使用未叠加补偿的数据。
    const float gyro_for_fusion[3] = {
        MEKF_Gyro_Filtered[0], MEKF_Gyro_Filtered[1],
        BoardImuCalibration::CorrectZRate(MEKF_Gyro_Filtered[2], Diag.Startup_Ready)};
    if (dt_s > 1.0e-6f)
    {
        Attitude_MEKF.Set_Sample_Time(dt_s);
    }

    /* [2026-09-15] 正常自转不等价于重力不可用；用连续有效窗口代替无限等待三轴静止。
     * MEKF的Initialize_Attitude_From_Accel只初始化四元数，不会把此刻陀螺速度写成零偏。 */
    Diag.Init_Sample_Valid = Board_Imu_Init_Sample_Valid(
        MEKF_Accel_Filtered, gyro_for_fusion,
        BOARD_IMU_MEKF_INIT_ACCEL_TOL_G, BOARD_IMU_MEKF_INIT_MAX_RATE_RAD_S);
#if BOARD_IMU_MEKF_REQUIRE_STATIONARY_INIT
    Diag.Init_Sample_Valid = Diag.Init_Sample_Valid && Diag.Is_Stationary;
#endif
    if (!Diag.Kalman_Ready)
    {
        const uint32_t step_ms = std::isfinite(dt_s) && dt_s > 0.0f && dt_s < 1.0f ?
            static_cast<uint32_t>(dt_s * 1000.0f + 0.5f) : 0U;
        Diag.Init_Valid_Hold_Ms = Board_Imu_Init_Hold(Diag.Init_Valid_Hold_Ms,
            Diag.Init_Sample_Valid, step_ms, BOARD_IMU_MEKF_INIT_VALID_HOLD_MS,
            BOARD_IMU_MEKF_INIT_MAX_GAP_MS);
    }
    const bool allow_mekf_init = Diag.Init_Valid_Hold_Ms >= BOARD_IMU_MEKF_INIT_VALID_HOLD_MS;

    const bool ready = Attitude_MEKF.Update(MEKF_Accel_Filtered,
                                            gyro_for_fusion,
                                            allow_mekf_init,
                                            Diag.Is_Stationary);
    Diag.Kalman_Ready = ready;
    if (ready && Diag.First_Kalman_Ready_Tick == 0xFFFFFFFFU)
        Diag.First_Kalman_Ready_Tick = HAL_GetTick(); // [2026-09-15] 仅记录首次，不随采样刷新。
    Set_Fusion_State(ready ? Board_IMU_Fusion_Running : Board_IMU_Fusion_WaitStill);

    if (ready)
    {
        Data.Roll = Attitude_MEKF.Get_Roll_Rad() * kRadToDeg;
        Data.Pitch = Attitude_MEKF.Get_Pitch_Rad() * kRadToDeg;
        Data.Yaw = Board_Imu_Wrap_Deg(Attitude_MEKF.Get_Yaw_Rad() * kRadToDeg);
        Data.Yaw_Total = Attitude_MEKF.Get_Yaw_Total_Rad() * kRadToDeg;
        Diag.Kalman_Bias_Dps[0] = Attitude_MEKF.Get_Gyro_Bias_X_Radps() * kRadToDeg;
        Diag.Kalman_Bias_Dps[1] = Attitude_MEKF.Get_Gyro_Bias_Y_Radps() * kRadToDeg;
        Diag.Kalman_Bias_Dps[2] = Attitude_MEKF.Get_Gyro_Bias_Z_Radps() * kRadToDeg;
    }
    else
    {
        /* MEKF 完成初始化前，只用加速度给调试输出一个可观察角度；
         * [2026-09-15] 此输出不用于闭环；默认等待100ms连续合格窗口，不再宣称1~2帧即就绪。
         */
        Data.Roll = atan2f(MEKF_Accel_Filtered[1], MEKF_Accel_Filtered[2]) * kRadToDeg;
        Data.Pitch = atan2f(-MEKF_Accel_Filtered[0],
                            sqrtf(MEKF_Accel_Filtered[1] * MEKF_Accel_Filtered[1] +
                                  MEKF_Accel_Filtered[2] * MEKF_Accel_Filtered[2])) * kRadToDeg;
        Data.Yaw = Board_Imu_Wrap_Deg(Data.Yaw + gyro_for_fusion[2] * dt_s * kRadToDeg);
        Data.Yaw_Total += gyro_for_fusion[2] * dt_s * kRadToDeg;
    }
#else
    const float roll_acc = atan2f(Data.Accel[1], Data.Accel[2]) * kRadToDeg;
    const float pitch_acc = atan2f(-Data.Accel[0], sqrtf(Data.Accel[1] * Data.Accel[1] + Data.Accel[2] * Data.Accel[2])) * kRadToDeg;

    const float alpha = BOARD_IMU_ATTITUDE_COMPLEMENTARY_ALPHA;
    Data.Roll = alpha * (Data.Roll + Data.Gyro[0] * dt_s * kRadToDeg) + (1.0f - alpha) * roll_acc;
    Data.Pitch = alpha * (Data.Pitch + Data.Gyro[1] * dt_s * kRadToDeg) + (1.0f - alpha) * pitch_acc;
    const float corrected_z = BoardImuCalibration::CorrectZRate(Data.Gyro[2], Diag.Startup_Ready);
    Data.Yaw += corrected_z * dt_s * kRadToDeg;
    Data.Yaw_Total += corrected_z * dt_s * kRadToDeg;

    if (Data.Yaw > 180.0f) Data.Yaw -= 360.0f;
    if (Data.Yaw < -180.0f) Data.Yaw += 360.0f;
#endif
}

void Class_Board_IMU::Accel_Select()
{
    HAL_GPIO_WritePin(BOARD_IMU_ACCEL_CS_GPIO_Port, BOARD_IMU_ACCEL_CS_Pin, GPIO_PIN_RESET);
}

void Class_Board_IMU::Accel_Unselect()
{
    HAL_GPIO_WritePin(BOARD_IMU_ACCEL_CS_GPIO_Port, BOARD_IMU_ACCEL_CS_Pin, GPIO_PIN_SET);
}

void Class_Board_IMU::Gyro_Select()
{
    HAL_GPIO_WritePin(BOARD_IMU_GYRO_CS_GPIO_Port, BOARD_IMU_GYRO_CS_Pin, GPIO_PIN_RESET);
}

void Class_Board_IMU::Gyro_Unselect()
{
    HAL_GPIO_WritePin(BOARD_IMU_GYRO_CS_GPIO_Port, BOARD_IMU_GYRO_CS_Pin, GPIO_PIN_SET);
}

uint8_t Class_Board_IMU::SPI_Swap_Byte(uint8_t tx_byte)
{
    uint8_t rx_byte = 0U;
    if (HAL_SPI_TransmitReceive(SPI_Handler, &tx_byte, &rx_byte, 1U, 10U) != HAL_OK)
        SPI_Transfer_OK = false;
    return rx_byte;
}

uint8_t Class_Board_IMU::Accel_Read_Byte(uint8_t reg)
{
    uint8_t value = 0U;
    Accel_Select();
    SPI_Swap_Byte(reg | 0x80U);
    SPI_Swap_Byte(0x55U);
    value = SPI_Swap_Byte(0x55U);
    Accel_Unselect();
    return value;
}

uint8_t Class_Board_IMU::Gyro_Read_Byte(uint8_t reg)
{
    uint8_t value = 0U;
    Gyro_Select();
    SPI_Swap_Byte(reg | 0x80U);
    value = SPI_Swap_Byte(0x55U);
    Gyro_Unselect();
    return value;
}

void Class_Board_IMU::Accel_Write_Byte(uint8_t reg, uint8_t value)
{
    Accel_Select();
    SPI_Swap_Byte(reg & 0x7FU);
    SPI_Swap_Byte(value);
    Accel_Unselect();
}

void Class_Board_IMU::Gyro_Write_Byte(uint8_t reg, uint8_t value)
{
    Gyro_Select();
    SPI_Swap_Byte(reg & 0x7FU);
    SPI_Swap_Byte(value);
    Gyro_Unselect();
}

void Class_Board_IMU::Accel_Read_Buffer(uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (buf == nullptr || len == 0U)
    {
        return;
    }

    Accel_Select();
    SPI_Swap_Byte(reg | 0x80U);
    SPI_Swap_Byte(0x55U);
    for (uint16_t i = 0; i < len; ++i)
    {
        buf[i] = SPI_Swap_Byte(0x55U);
    }
    Accel_Unselect();
}

void Class_Board_IMU::Gyro_Read_Buffer(uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (buf == nullptr || len == 0U)
    {
        return;
    }

    Gyro_Select();
    SPI_Swap_Byte(reg | 0x80U);
    for (uint16_t i = 0; i < len; ++i)
    {
        buf[i] = SPI_Swap_Byte(0x55U);
    }
    Gyro_Unselect();
}
