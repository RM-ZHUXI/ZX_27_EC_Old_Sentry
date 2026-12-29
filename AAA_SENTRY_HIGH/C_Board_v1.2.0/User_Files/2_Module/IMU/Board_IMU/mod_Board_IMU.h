/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_board_IMU.h
  * @brief          : 板载 BMI088 IMU 模块。
  * @author         : CHAOS
  * @date           : 2026/4/20
  * @version        : v1.1
  ******************************************************************************
  * @attention      :
  * 1. 本文件同时保留 BMI088 寄存器定义、模块配置宏与类声明；
  * 2. 不再额外拆分 mod_board_IMU_reg.h，避免配置分散；
  * 3. 这里只放“板载 IMU 自己的模块参数”，不放整机模式切换。
  * 4. 新增固定安装零位偏置，可把当前机械零位下的静态角度偏差直接修正到输出值。
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef MOD_BOARD_IMU_H
#define MOD_BOARD_IMU_H

#include "spi.h"
#include "main.h"
#include "alg_filter.h"
#include "alg_fsm.h"
#include "board_imu_init_policy.h" // [2026-09-15] 与离线回归共用初始化资格判断。
#include "board_imu_heater.h"      // 40℃温控参数、状态与不依赖 HAL 的 PI 算法。
#include "board_imu_calibration.h" // 恒温后静止校准，完成前不发布有效姿态。
#include <cstdint>

#define BOARD_IMU_RAD_TO_DEG 57.29577951308232f
#define BOARD_IMU_DEG_TO_RAD 0.017453292519943295f

/* ========================================================================== */
/* 一、硬件引脚定义                                                            */
/* ========================================================================== */
#define BOARD_IMU_ACCEL_CS_GPIO_Port GPIOA
#define BOARD_IMU_ACCEL_CS_Pin       GPIO_PIN_4
#define BOARD_IMU_GYRO_CS_GPIO_Port  GPIOB
#define BOARD_IMU_GYRO_CS_Pin        GPIO_PIN_0

/* ========================================================================== */
/* 二、模块配置区（板载 IMU 自己的参数都放这里）                               */
/* ========================================================================== */
#define BOARD_IMU_AUTO_CALIBRATE_AT_BOOT          0       // 保留旧宏：0=不上电阻塞校准，避免影响 VT13 / 串口启动链
#define BOARD_IMU_LOOP_UPDATE_PERIOD_MS          2U      // 板载 IMU 更新周期（ms）；参考 easytan-Sentry，尽量贴近云台控制周期
#define BOARD_IMU_ENABLE_UPDATE_IN_CONTROL_TICK  1       // 1=在 1ms/2ms 控制节拍中更新 IMU，0=仍放在主循环中更新
#define BOARD_IMU_ENABLE_CTRL_FILTER             0       // 卡尔曼输出已经作为控制反馈，默认不再二次低通，避免闭环相位滞后
#define BOARD_IMU_CTRL_YAW_FILTER_ALPHA          0.25f   // 若重新打开控制侧低通，YAW 只做轻滤波
#define BOARD_IMU_CTRL_PITCH_FILTER_ALPHA        0.55f   // 若重新打开控制侧低通，PITCH 不宜过重
#define BOARD_IMU_PITCH_RATE_CTRL_FILTER_ALPHA   0.45f   // 若重新打开控制侧低通，PITCH 角速度滤波系数
#define BOARD_IMU_PITCH_RATE_SIGN                1.0f    // 若 PITCH 开 IMU 后速度阻尼方向反了，改为 -1.0f
#define BOARD_IMU_ENABLE_KALMAN_MEKF             1       // 1=使用参考 easytan-Sentry 的 6 轴 MEKF 卡尔曼姿态解算
#define BOARD_IMU_MEKF_ACCEL_FILTER_ALPHA        0.32f   // 进入 MEKF 前的加速度一阶低通，参考 easytan 的 accel_lpf_alpha
#define BOARD_IMU_MEKF_GYRO_FILTER_ALPHA         0.40f   // 进入 MEKF 前的陀螺一阶低通，参考 easytan 的 gyro_lpf_alpha
#define BOARD_IMU_MEKF_ACCEL_NOISE               0.020f  // MEKF 加速度观测噪声
#define BOARD_IMU_MEKF_GYRO_NOISE                1.0e-5f // MEKF 陀螺过程噪声
#define BOARD_IMU_MEKF_GYRO_BIAS_NOISE           1.0e-7f // MEKF 陀螺零偏随机游走噪声
#define BOARD_IMU_ACCEL_MPS2_TO_G                  0.1019716213f // Data.Accel 为 m/s^2，送入 MEKF 前转成 g
#define BOARD_IMU_MEKF_GRAVITY_REF_G             1.0f    // MEKF/FSM 内部加速度单位为 g
#define BOARD_IMU_MEKF_ACCEL_CORRECT_TOL_G       0.45f   // 加速度模长偏离 1g 太多时，不用加速度校正姿态
/* [Pitch启动等待修复 2026-09-15] 姿态初始化只需要可信重力，不要求三轴陀螺都低于3.5dps。
 * 自转不再无限等待“全静止”；仍需连续100ms有效样本，且不改陀螺零偏和运行期加速度校正条件。 */
#define BOARD_IMU_MEKF_REQUIRE_STATIONARY_INIT   0
#define BOARD_IMU_MEKF_INIT_ACCEL_TOL_G          0.15f   // 模长允许偏离1g的范围。
#define BOARD_IMU_MEKF_INIT_MAX_RATE_RAD_S       5.0f    // 各轴初始化最大转速，过快运动继续等待。
#define BOARD_IMU_MEKF_INIT_VALID_HOLD_MS        100U    // 连续有效数据窗口，ms。
#define BOARD_IMU_MEKF_INIT_MAX_GAP_MS           10U     // 采样间隔超过此值重建窗口，ms。
#define BOARD_IMU_ENABLE_MOUNT_OFFSET            0       // PITCH 控制零点直接采用 MEKF/IMU pitch=0，不再额外叠安装零位偏置

/* 板载 IMU 静止判定 / 自动零偏修正参数 */
#define BOARD_IMU_ENABLE_AUTO_STATIC_CALIBRATION 0       // 试验：关闭开机校准，39.5~40.5℃连续2s后使用固定零偏；改回1恢复校准
#define BOARD_IMU_AUTO_CALIB_SAMPLE_TARGET       200U    // 首次自动标定需要累计的静止样本数（按 Update 次数计）
#define BOARD_IMU_AUTO_CALIB_STABLE_HOLD_MS      500U    // 自动标定前要求连续静止多久（ms）
/* 当前日志中 gyro_z 原始值在静止时仍有约 ±0.6~2.8 dps 抖动，旧 0.12 dps 阈值会导致自动零偏一直采不到样。
 * 因此：首次自动标定使用较宽阈值；标定完成后的在线零偏跟踪再使用严格阈值，避免慢速转动时误学习。
 */
#define BOARD_IMU_AUTO_CALIB_GYRO_DPS_THRESHOLD  3.5f    // 首次自动零偏：静止判定角速度阈值（deg/s）
#define BOARD_IMU_ONLINE_BIAS_GYRO_DPS_THRESHOLD 0.45f   // 在线零偏跟踪：严格静止角速度阈值（deg/s）
#define BOARD_IMU_STATIONARY_GYRO_DPS_THRESHOLD  BOARD_IMU_ONLINE_BIAS_GYRO_DPS_THRESHOLD
#define BOARD_IMU_STATIONARY_ACCEL_G_TOL         0.10f   // 静止判定：加速度模长与 1g 的允许偏差（g）
#define BOARD_IMU_ENABLE_ONLINE_BIAS_TRACK       1       // [yaw漂移修复] 静止时用IIR跟踪残余零偏；需先完成自动静止校准
#define BOARD_IMU_ONLINE_BIAS_STABLE_HOLD_MS      900U    // 运行期在线学习保持原900ms，独立于启动校准
#define BOARD_IMU_ONLINE_BIAS_ALPHA              0.0012f // 在线零偏跟踪 IIR 系数，越小越稳
#define BOARD_IMU_MOUNT_ROLL_OFFSET_DEG        0.00f   // ROLL 固定零位偏置（度），正值表示输出角增大
#define BOARD_IMU_MOUNT_PITCH_OFFSET_DEG       0.00f   // 已关闭安装偏置：PITCH 控制零点直接使用 IMU pitch=0
#define BOARD_IMU_MOUNT_YAW_OFFSET_DEG        -0.35f   // YAW 固定零位偏置（度），用于抵消当前机械零位下约 +0.35° 的静态偏差

/* ========================================================================== */
/* 三、BMI088 寄存器与常量定义（原 reg.h 内容统一保留在这里）                  */
/* ========================================================================== */
#define BMI088_ACC_CHIP_ID             0x00U
#define BMI088_ACC_CHIP_ID_VALUE       0x1EU
#define BMI088_ACC_XOUT_L              0x12U
#define BMI088_TEMP_M                  0x22U
#define BMI088_TEMP_L                  0x23U
#define BMI088_ACC_CONF                0x40U
#define BMI088_ACC_RANGE               0x41U
#define BMI088_ACC_PWR_CONF            0x7CU
#define BMI088_ACC_PWR_CTRL            0x7DU
#define BMI088_ACC_SOFTRESET           0x7EU

#define BMI088_ACC_PWR_ACTIVE_MODE     0x00U
#define BMI088_ACC_ENABLE_ACC_ON       0x04U
#define BMI088_ACC_SOFTRESET_VALUE     0xB6U
#define BMI088_ACC_CONF_MUST_SET       0x80U
#define BMI088_ACC_NORMAL              0x20U
#define BMI088_ACC_800_HZ              0x0BU
#define BMI088_ACC_RANGE_6G            0x01U

#define BMI088_GYRO_CHIP_ID            0x00U
#define BMI088_GYRO_CHIP_ID_VALUE      0x0FU
#define BMI088_GYRO_X_L                0x02U
#define BMI088_GYRO_RANGE              0x0FU
#define BMI088_GYRO_BANDWIDTH          0x10U
#define BMI088_GYRO_LPM1               0x11U
#define BMI088_GYRO_SOFTRESET          0x14U
#define BMI088_GYRO_CTRL               0x15U

#define BMI088_GYRO_2000               0x00U
#define BMI088_GYRO_2000_230_HZ        0x01U
#define BMI088_GYRO_BANDWIDTH_MUST_SET 0x80U
#define BMI088_GYRO_NORMAL_MODE        0x00U
#define BMI088_GYRO_SOFTRESET_VALUE    0xB6U
#define BMI088_DRDY_ON                 0x80U

#define BOARD_IMU_BMI088_ACCEL_SEN_6G  0.00179443359375f
#define BOARD_IMU_BMI088_GYRO_SEN_2000 0.0010652644360316953f


/* Board_IMU 状态编号与状态机封装已移动到 1_Middlleware/2_Algorithm/FSM/alg_fsm.*。 */

struct Struct_Board_IMU_Pitch_Map_Config
{
    bool map_enable = false;
    float raw_min_deg = 0.0f;
    float raw_zero_deg = 0.0f;
    float raw_max_deg = 0.0f;
    float feedback_min_deg = 0.0f;
    float feedback_zero_deg = 0.0f;
    float feedback_max_deg = 0.0f;
    float fallback_zero_deg = 0.0f;
    float sanity_min_deg = -180.0f;
    float sanity_max_deg = 180.0f;
};

struct Struct_Board_IMU_Data
{
    float Accel[3] = {0.0f, 0.0f, 0.0f};
    float Gyro[3] = {0.0f, 0.0f, 0.0f};
    float Gyro_Offset[3] = {0.0f, 0.0f, 0.0f};
    float Roll = 0.0f;
    float Pitch = 0.0f;
    float Yaw = 0.0f;
    float Yaw_Total = 0.0f;
    float Temperature = 0.0f;
};

/* [手眼标定USB 2026-10-06] 独立姿态快照：不改变现有欧拉角/控制反馈接口。
 * q描述IMU本体到初始化绝对参考系的旋转；实际板轴方向需与相机安装一起确认。 */
struct Struct_Board_IMU_Attitude_Snapshot
{
    float q[4] = {};              // 原始融合四元数wxyz；valid=false时禁止使用。
    uint32_t update_tick = 0U;    // 该次SPI采样后、融合计算前的HAL毫秒时间。
    uint32_t sequence = 0U;       // 发布的有效姿态序号，不进入43字节线协议。
    bool valid = false;           // 初始化、重置或融合未就绪时为false。
};

struct Struct_Board_IMU_Diag
{
    uint32_t Init_Tick = 0U;
    uint32_t Update_Count = 0U;
    uint32_t Last_Update_Tick = 0U;
    uint32_t Last_Calibrate_Tick = 0U;
    uint8_t Acc_Chip_Id = 0U;
    uint8_t Gyro_Chip_Id = 0U;
    bool Init_OK = false;
    bool Is_Stationary = false;
    bool Auto_Calibrated = false;
    bool Startup_Ready = false; // 首次恒温及所选校准策略已满足；不冒充Auto_Calibrated。
    bool Online_Bias_Tracking = false;
    /* [Z轴温度漂移跟踪] X/Y由加速度修正，Z没有观测；这里单独做Z轴准静止慢跟踪。 */
    bool Z_Bias_Tracking = false;
    uint32_t Z_Bias_Static_Hold_Ms = 0U;
    float Accel_Norm_G = 0.0f;
    uint32_t Auto_Calib_Sample_Count = 0U;
    uint32_t Stationary_Hold_Ms = 0U;
    uint32_t Calib_Stationary_Hold_Ms = 0U; // 温度稳定之后重新累计的静止时间。
    bool Temperature_Ready_For_Calibration = false;
    uint8_t Auto_Calib_State = 0U;   // Enum_Board_IMU_AutoCalib_State
    uint8_t Fusion_State = 0U;       // Enum_Board_IMU_Fusion_State
    bool Kalman_Ready = false;       // MEKF 是否已完成可信重力初始化并可用于云台闭环。
    // [2026-09-15] 启动诊断：区分SPI未初始化、样本不合格、连续窗口不足和姿态就绪。
    bool Init_Sample_Valid = false; // 当前加速度/陀螺有限且在初始化范围内。
    uint32_t Init_Valid_Hold_Ms = 0U; // 连续有效样本累计毫秒，最大100。
    uint32_t First_Kalman_Ready_Tick = 0xFFFFFFFFU; // 首次姿态就绪的系统时刻，ms；全F表示尚未就绪。
    float Kalman_Bias_Dps[3] = {0.0f, 0.0f, 0.0f};
    // 温控独立于遥控使能；状态/故障编号见 board_imu_heater.h。
    float Heater_Target_C = BoardImuHeater::kTargetC;
    float Heater_Duty_Percent = 0.0f;
    float Heater_Integral_Percent = 0.0f;
    float Heater_Error_C = 0.0f;
    uint32_t Temperature_Last_Valid_Tick = 0U;
    uint32_t Heater_Stable_Hold_Ms = 0U;
    uint8_t Heater_State = 0U;
    uint8_t Heater_Fault = 0U;
    bool Heater_PWM_Ready = false;
    bool Temperature_Valid = false;
};

class Class_Board_IMU
{
public:
    void Init(SPI_HandleTypeDef *hspi = &hspi1);
    bool Configure();
    // 兼容入口改为非阻塞启动请求；true=接受请求，通过 Is_Auto_Calibrated 查询完成。
    // 仅在首次校准完成前允许调用，不允许运行中清零姿态；间隔必须等于 Update 周期。
    bool Calibrate_Gyro(uint16_t sample_count = BOARD_IMU_AUTO_CALIB_SAMPLE_TARGET,
                        uint32_t sample_interval_ms = BOARD_IMU_LOOP_UPDATE_PERIOD_MS);
    bool Update();
    void Heater_Safety_Tick(); // 每 1ms 调用，即使没有新的 IMU 样本也检查断流。
    // [手眼标定USB 2026-10-06] 有界临界区复制，不返回可能被中断改写的内部指针。
    Struct_Board_IMU_Attitude_Snapshot Read_Attitude_Snapshot() const;

    inline const Struct_Board_IMU_Data &Get_Data() const { return Data; }
    inline const Struct_Board_IMU_Diag &Get_Diag() const { return Diag; }
    inline float Get_Roll_Raw() const { return Data.Roll; }
    inline float Get_Pitch_Raw() const { return Data.Pitch; }
    inline float Get_Yaw_Raw() const { return Data.Yaw; }
    inline float Get_Yaw_Total_Raw() const { return Data.Yaw_Total; }
    float Get_Roll() const;
    float Get_Pitch() const;
    float Get_Yaw() const;
    float Get_Yaw_Total() const;


    /* 控制侧使用的 IMU 滤波与 PITCH raw->反馈坐标映射。
     * 这里属于板载 IMU 数据处理，不放在 rbt_gimbal 总控里。
     */
    void Update_Control_Filter(float pitch_rate_raw_dps);
    float Map_Pitch_To_Feedback(const Struct_Board_IMU_Pitch_Map_Config &cfg, float imu_pitch_raw_deg) const;
    float Map_Pitch_Rate_To_Feedback(const Struct_Board_IMU_Pitch_Map_Config &cfg,
                                     float imu_pitch_raw_deg,
                                     float imu_pitch_raw_rate_dps) const;
    inline float Get_Control_Yaw_Filtered_Deg() const { return Control_Yaw_Filtered_Deg; }
    inline float Get_Control_Pitch_Filtered_Deg() const { return Control_Pitch_Filtered_Deg; }
    inline float Get_Control_Pitch_Rate_Filtered_Dps() const { return Control_Pitch_Rate_Filtered_Dps; }
    inline float Get_Temperature() const { return Data.Temperature; }
    inline float Get_Gyro_X_Radps() const { return Data.Gyro[0]; }
    inline float Get_Gyro_Y_Radps() const { return Data.Gyro[1]; }
    inline float Get_Gyro_Z_Radps() const { return Data.Gyro[2]; }
    inline float Get_Gyro_X_Dps() const { return Data.Gyro[0] * BOARD_IMU_RAD_TO_DEG; }
    inline float Get_Gyro_Y_Dps() const { return Data.Gyro[1] * BOARD_IMU_RAD_TO_DEG; }
    inline float Get_Gyro_Z_Dps() const { return Data.Gyro[2] * BOARD_IMU_RAD_TO_DEG; }
    inline float Get_Gyro_Offset_X_Dps() const { return Data.Gyro_Offset[0] * BOARD_IMU_RAD_TO_DEG; }
    inline float Get_Gyro_Offset_Y_Dps() const { return Data.Gyro_Offset[1] * BOARD_IMU_RAD_TO_DEG; }
    inline float Get_Gyro_Offset_Z_Dps() const { return Data.Gyro_Offset[2] * BOARD_IMU_RAD_TO_DEG; }
    // IMU分阶段观测：读取输入一阶低通后的Z角速度，输出单位为deg/s。
    inline float Get_LowPass_Gyro_Z_Dps() const
    {
        return MEKF_Gyro_Filtered[2] * BOARD_IMU_RAD_TO_DEG;
    }
    inline float Get_Gyro_Z_Raw_Dps() const { return (Data.Gyro[2] + Data.Gyro_Offset[2]) * BOARD_IMU_RAD_TO_DEG; }
    inline float Get_Kalman_Gyro_X_Dps() const { return Attitude_MEKF.Get_Corrected_Gyro_X_Radps() * BOARD_IMU_RAD_TO_DEG; }
    inline float Get_Kalman_Gyro_Y_Dps() const { return Attitude_MEKF.Get_Corrected_Gyro_Y_Radps() * BOARD_IMU_RAD_TO_DEG; }
    inline float Get_Kalman_Gyro_Z_Dps() const { return Attitude_MEKF.Get_Corrected_Gyro_Z_Radps() * BOARD_IMU_RAD_TO_DEG; }
    inline uint32_t Get_Last_Update_Tick() const { return Diag.Last_Update_Tick; }
    inline bool Is_Init_OK() const { return Diag.Init_OK; }
    inline bool Is_Stationary() const { return Diag.Is_Stationary; }
    inline bool Is_Auto_Calibrated() const { return Diag.Auto_Calibrated; }
    inline bool Is_Kalman_Ready() const { return Diag.Kalman_Ready; }
    inline uint8_t Get_Fusion_State() const { return Diag.Fusion_State; }
    inline bool Is_Online_Bias_Tracking() const { return Diag.Online_Bias_Tracking; }
    inline float Get_Accel_Norm_G() const { return Diag.Accel_Norm_G; }
    bool Is_Alive(uint32_t timeout_ms = 20U, uint32_t now_tick = 0U) const;

private:
    SPI_HandleTypeDef *SPI_Handler = nullptr;
    Struct_Board_IMU_Data Data = {};
    Struct_Board_IMU_Diag Diag = {};
    BoardImuHeater::Controller Heater;
    BoardImuCalibration::Calibrator Calibration;
    bool SPI_Transfer_OK = true;
    uint32_t Temperature_Poll_Tick = 0U;
    void Update_Temperature(uint32_t now_tick);
    void Apply_Heater_Output(); // 调用者保护与 1ms 温控检查之间的并发。
    Struct_Board_IMU_Attitude_Snapshot Attitude_Snapshot = {};
    uint32_t Last_Update_Tick_Internal = 0U;
    bool Temperature_Ready_For_Bias(uint32_t now_tick) const;
    void Interrupt_Startup_Calibration();

    /* 控制侧 IMU 缓存/滤波状态：
     * 上一版把 Update_Control_Filter()、Get_Control_*() 移到 Board_IMU 模块，
     * 但漏掉了这些成员变量声明，导致所有 include mod_Board_IMU.h 的文件都编译失败。
     */
    Class_Filter_LowPass Control_Yaw_Filter;
    Class_Filter_LowPass Control_Pitch_Filter;
    Class_Filter_LowPass Control_Pitch_Rate_Filter;
    float Control_Yaw_Filtered_Deg = 0.0f;
    float Control_Pitch_Filtered_Deg = 0.0f;
    float Control_Pitch_Rate_Filtered_Dps = 0.0f;
    uint32_t Control_Filter_Update_Count = 0U;

    void Accel_Select();
    void Accel_Unselect();
    void Gyro_Select();
    void Gyro_Unselect();

    uint8_t SPI_Swap_Byte(uint8_t tx_byte);
    uint8_t Accel_Read_Byte(uint8_t reg);
    uint8_t Gyro_Read_Byte(uint8_t reg);
    void Accel_Write_Byte(uint8_t reg, uint8_t value);
    void Gyro_Write_Byte(uint8_t reg, uint8_t value);
    void Accel_Read_Buffer(uint8_t reg, uint8_t *buf, uint16_t len);
    void Gyro_Read_Buffer(uint8_t reg, uint8_t *buf, uint16_t len);

    void Update_Sensor_Filter();
    void Update_Attitude(float dt_s);
    void Set_Auto_Calib_State(uint8_t state);
    void Set_Fusion_State(uint8_t state);

    Class_Filter_LowPass MEKF_Accel_Filter[3];
    Class_Filter_LowPass MEKF_Gyro_Filter[3];
    float MEKF_Accel_Filtered[3] = {0.0f, 0.0f, 0.0f};
    float MEKF_Gyro_Filtered[3] = {0.0f, 0.0f, 0.0f};
    bool MEKF_Filter_Seeded = false;

    Class_Filter_MEKF_6Axis Attitude_MEKF;
    Class_FSM_Board_IMU State_FSM;
};

#endif // C_BOARD_MOD_BOARD_IMU_H
