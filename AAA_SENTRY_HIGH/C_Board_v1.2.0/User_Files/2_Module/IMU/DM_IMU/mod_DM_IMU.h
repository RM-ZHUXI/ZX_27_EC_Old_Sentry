/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : mod_DM_IMU.h
  * @brief          : User file module.
  * @author         : CHAOS
  * @date           : 2026/4/3
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Auto-added file header during migration finishing stage.
  ******************************************************************************
  */
/* USER CODE END Header */

/**
 * @file mod_DM_IMU.h
 * @brief 达妙 IMU 模块。
 *        当前按新固件与 V1.2 协议使用完整 8 字节 CAN 请求：
 *        StdId = IMU_ID，DLC = 8，DATA = {0xCC, REG_ID, 0x00, 0xDD, 0, 0, 0, 0}。
 */

#ifndef MOD_DM_IMU_H
#define MOD_DM_IMU_H

#include "drv_can.h"
#include <cstdint>

#define DM_IMU_CANID      0x01
#define DM_IMU_MSTID      0x11
#define DM_IMU_CANID2     0x02
#define DM_IMU_MSTID2     0x12

#define DM_IMU_ACC_REG  1
#define DM_IMU_GYRO_REG 2
#define DM_IMU_EUL_REG  3
#define DM_IMU_QUA_REG  4

#define PITCH_CAN_MAX  90.0f
#define PITCH_CAN_MIN -90.0f
#define ROLL_CAN_MAX  180.0f
#define ROLL_CAN_MIN -180.0f
#define YAW_CAN_MAX   180.0f
#define YAW_CAN_MIN  -180.0f

struct Struct_DM_IMU_Data
{
    float Roll = 0.0f;
    float Pitch = 0.0f;
    float Yaw = 0.0f;
    /* [双YAW反馈链 2026-08-01]
     * 新增：由连续Yaw按真实接收周期差分得到的大YAW平台角速度，供0x312板间反馈使用。 */
    float Yaw_Rate_Dps = 0.0f;
    float Quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    double Yaw_Total = 0.0;
    /* [大YAW启动世界零点 2026-08-02]
     * 新增：保留传感器原始连续角，同时把上板本次启动收到的第一帧有效YAW定义为0deg。
     * 这里只建立RAM坐标原点，不写IMU Flash，也不写达妙电机零点。 */
    double Yaw_Startup_Zero_Raw_Deg = 0.0;    // 本次上板启动时锁存的IMU原始连续角，单位deg。
    double Yaw_From_Startup_Zero_Deg = 0.0;   // 相对本次启动零点的连续角，单位deg；首帧为0。
    bool Yaw_Startup_Zero_Valid = false;      // 启动零点是否已由第一帧有效欧拉角建立。
    uint8_t Yaw_Coordinate_Epoch = 0U;        // 本次启动坐标标识，0表示尚未建立，1~15随零点生成。
    uint32_t Yaw_Startup_Zero_Capture_Count = 0U; // 启动零点锁存次数；正常每次上板开机只从0变1。
};

struct Struct_DM_IMU_Diag
{
    uint32_t Request_Count = 0;
    uint32_t Rx_Count = 0;
    uint32_t Last_Request_Tick = 0;
    uint32_t Last_Rx_Tick = 0;
    uint32_t Last_StdId = 0;
    uint8_t Last_Raw[8] = {0};
};

class Class_DM_IMU
{
public:
    void Init(CAN_HandleTypeDef *hcan, uint16_t imu_id = DM_IMU_CANID);
    void Request_Euler();
    // [2026-12-13] Measurement only; acceleration never refreshes Euler liveness.
    void Request_Accel();
    bool Copy_Accel_Frame(uint8_t out[8], uint32_t &sequence) const;
    void CAN_RxCpltCallback(uint32_t std_id, uint8_t *data, uint16_t len);

    inline const Struct_DM_IMU_Data &Get_Data() const { return Data; }
    inline float Get_Roll() const { return Data.Roll; }
    inline float Get_Pitch() const { return Data.Pitch; }
    inline float Get_Yaw() const { return Data.Yaw; }
    inline float Get_Yaw_Rate_Dps() const { return Data.Yaw_Rate_Dps; }
    inline double Get_Yaw_Total() const { return Data.Yaw_Total; }
    inline double Get_Yaw_From_Startup_Zero_Deg() const { return Data.Yaw_From_Startup_Zero_Deg; }
    inline double Get_Yaw_Startup_Zero_Raw_Deg() const { return Data.Yaw_Startup_Zero_Raw_Deg; }
    inline bool Is_Yaw_Startup_Zero_Valid() const { return Data.Yaw_Startup_Zero_Valid; }
    inline uint8_t Get_Yaw_Coordinate_Epoch() const { return Data.Yaw_Coordinate_Epoch; }
    inline const float *Get_Quaternion() const { return Data.Quaternion; }
    inline const Struct_DM_IMU_Diag &Get_Diag() const { return Diag; }
    inline uint32_t Get_Request_Count() const { return Diag.Request_Count; }
    inline uint32_t Get_Rx_Count() const { return Diag.Rx_Count; }
    inline uint32_t Get_Last_Request_Tick() const { return Diag.Last_Request_Tick; }
    inline uint32_t Get_Last_Rx_Tick() const { return Diag.Last_Rx_Tick; }
    inline uint32_t Get_Rx_Age(uint32_t now_tick) const { return (Diag.Last_Rx_Tick == 0U) ? 0xFFFFFFFFU : (now_tick - Diag.Last_Rx_Tick); }
    inline bool Is_Yaw_Rate_Ready() const { return Yaw_Rate_Ready; }
    bool Is_Alive(uint32_t timeout_ms = 20U, uint32_t now_tick = 0U) const;

    static int Float_To_Uint(float x_float, float x_min, float x_max, int bits);
    static float Uint_To_Float(int x_int, float x_min, float x_max, int bits);

private:
    CAN_HandleTypeDef *CAN_Handler = nullptr;
    uint16_t Imu_Id = DM_IMU_CANID;
    Struct_DM_IMU_Data Data = {};
    Struct_DM_IMU_Diag Diag = {};
    float Last_Yaw = 0.0f;
    int16_t Circle = 0;
    /* [双YAW反馈链 2026-08-01]
     * 新增：保存上一次连续Yaw及时间戳，避免用固定周期假设计算角速度。 */
    double Last_Yaw_Total_For_Rate = 0.0;
    uint32_t Last_Euler_Tick = 0U;
    bool Yaw_Rate_Ready = false;

    uint8_t Accel_Raw[8] = {};
    uint32_t Accel_Rx_Count = 0U;
    uint32_t Accel_Last_Rx_Tick = 0U;
    void Update_Euler(uint8_t *data, uint32_t now_tick);
};

#endif // C_BOARD_DM_IMU_H
