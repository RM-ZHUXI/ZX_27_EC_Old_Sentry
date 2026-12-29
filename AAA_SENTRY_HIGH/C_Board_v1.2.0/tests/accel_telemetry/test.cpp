#include "mod_DM_IMU.h"
#include <cassert>
#include <cstring>
#include <iostream>
static uint32_t tick=0;
uint32_t HAL_GetTick() { return tick; }
static uint8_t last_packet[8];
static uint16_t last_id=0;
static unsigned sends=0;
static uint8_t send_result=HAL_OK;
uint8_t CAN_Send_Data(CAN_HandleTypeDef*, uint16_t id, uint8_t* data, uint16_t size) {
    assert(size==8); ++sends; last_id=id; std::memcpy(last_packet,data,8); return send_result;
}
#define USER_TASK_ENABLE_BOARD_LINK_TX 1
#define USER_TASK_ENABLE_DM_IMU 1
#define BOARD_LINK_CAN_ID_MASTER_TO_SLAVE_ACCEL 0x318U
struct Manage { CAN_HandleTypeDef *CAN_Handler; };
struct Class_Board_Link {
    Class_DM_IMU *External_Big_Yaw_IMU;
    Manage *CAN_Manage_Object;
    uint32_t Last_Accel_Sequence_Sent=0;
    void TIM_10ms_Send_Accel();
};
#include "forward.inc"

int main() {
    CAN_HandleTypeDef can;
    Class_DM_IMU imu;
    imu.Init(&can);
    imu.Request_Accel();
    const uint8_t request[8]={0xCC,1,0,0xDD,0,0,0,0};
    assert(last_id==DM_IMU_CANID && std::memcmp(request,last_packet,8)==0);
    imu.Request_Euler(); assert(last_packet[1]==3);
    uint8_t accel[8]={1,25,0,0,255,255,0,128}, copy[8]; uint32_t seq;
    assert(!imu.Copy_Accel_Frame(copy,seq));
    tick=1; imu.CAN_RxCpltCallback(DM_IMU_MSTID,accel,8);
    assert(imu.Get_Rx_Count()==0 && !imu.Is_Alive());
    assert(imu.Copy_Accel_Frame(copy,seq) && seq==1 && std::memcmp(copy,accel,8)==0);
    uint8_t euler[8]={3,0,0,128,0,128,0,128};
    tick=2; imu.CAN_RxCpltCallback(DM_IMU_MSTID,euler,8);
    assert(imu.Get_Rx_Count()==1 && imu.Get_Last_Rx_Tick()==2);
    const float yaw=imu.Get_Yaw();
    tick=30; imu.CAN_RxCpltCallback(DM_IMU_MSTID,accel,8);
    assert(imu.Get_Yaw()==yaw && imu.Get_Last_Rx_Tick()==2 && !imu.Is_Alive());
    assert(imu.Copy_Accel_Frame(copy,seq) && seq==2);
    uint8_t ack[8]={0xCC,3,0xDD,0,0,0,0,0};
    imu.CAN_RxCpltCallback(DM_IMU_MSTID,ack,8);
    imu.CAN_RxCpltCallback(DM_IMU_MSTID,euler,7);
    imu.CAN_RxCpltCallback(0x777,euler,8);
    assert(imu.Get_Rx_Count()==1);
    Manage manage{&can}; Class_Board_Link link{&imu,&manage};
    sends=0; link.TIM_10ms_Send_Accel();
    assert(sends==1 && last_id==0x318 && std::memcmp(last_packet,accel,8)==0);
    link.TIM_10ms_Send_Accel(); assert(sends==1);
    tick=40; imu.CAN_RxCpltCallback(DM_IMU_MSTID,accel,8);
    send_result=1; link.TIM_10ms_Send_Accel(); assert(sends==2);
    send_result=HAL_OK; link.TIM_10ms_Send_Accel(); assert(sends==3);
    tick=41; imu.CAN_RxCpltCallback(DM_IMU_MSTID,accel,8);
    tick=62; link.TIM_10ms_Send_Accel(); assert(sends==3);
    tick=UINT32_MAX-9U; imu.CAN_RxCpltCallback(DM_IMU_MSTID,accel,8);
    tick=10; assert(imu.Copy_Accel_Frame(copy,seq));
    tick=11; assert(!imu.Copy_Accel_Frame(copy,seq));
    std::cout << "PASS: DM requests, packet-type isolation, Euler liveness, fresh-only forwarding, CAN retry, tick wrap\n";
}
