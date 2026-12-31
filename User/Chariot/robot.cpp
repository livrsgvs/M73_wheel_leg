#include "FreeRTOS.h"
#include "task.h"

#include "robot.h"
#include "drv_can.h"
#include "drv_dwt.h"
#include "drv_i2c.h"
#include "cantransmit_msg.h"
#include "balance_chassis.h"
#include "i2c.h"
#include "dvc_SDM20.h"
#include "dvc_DTS6012M.h"

#include "ins_task.h"
#include "robot_task.h"
#include "printf_task.h"

/* 测距模块实例，全部挂载在 I2C2 上 */
Class_SDM20 SDM20_1;
Class_SDM20 SDM20_2;
Class_DTS6012M DTS6012M_1;
Class_DTS6012M DTS6012M_2;

void Chassis_Device_CAN1_Callback(Struct_CAN_Rx_Buffer *CAN_RxMessage){
  switch (CAN_RxMessage->Header.Identifier){
    case(0x01):
    {
      Balance_Chassis.Left_Leg.Front_Joint.CAN_RxCpltCallback(CAN_RxMessage->Data);
      break;
    }
    case(0x02):
    {
      Balance_Chassis.Left_Leg.Back_Joint.CAN_RxCpltCallback(CAN_RxMessage->Data);
      break;
    }
    case(0x202):
    {
      Balance_Chassis.Left_Leg.Wheel_Motor.CAN_RxCpltCallback(CAN_RxMessage->Data);
      break;
    }
  }
}

void Chassis_Device_CAN2_Callback(Struct_CAN_Rx_Buffer *CAN_RxMessage){
  switch (CAN_RxMessage->Header.Identifier){
    case(0x01):
    {
      Balance_Chassis.Right_Leg.Front_Joint.CAN_RxCpltCallback(CAN_RxMessage->Data);
      break;
    }
    case(0x02):
    {
      Balance_Chassis.Right_Leg.Back_Joint.CAN_RxCpltCallback(CAN_RxMessage->Data);
      break;
    }
    case(0x204):
    {
      Balance_Chassis.Right_Leg.Wheel_Motor.CAN_RxCpltCallback(CAN_RxMessage->Data);
      break;
    }
    case(0x67):
    {
      DaemonReload(Balance_Chassis.Supercap_Daemon);
      Balance_Chassis.Supercap.CAN_RxCpltCallback(CAN_RxMessage->Data);
      break;
    }
  }
}

void Chassis_Device_CAN3_Callback(Struct_CAN_Rx_Buffer *CAN_RxMessage){
    switch (CAN_RxMessage->Header.Identifier){
    case(0xA1): // Yaw轴DM4310反馈帧
    {
      Balance_Chassis.Motor_Yaw.CAN_RxCpltCallback(CAN_RxMessage->Data);
      break;
    }
    case(0x77):
    {
      Balance_Chassis.CAN_Chassis_Rx_Gimbal_Callback(CAN_RxMessage->Data);
      break;
    }
  }
}
float aaa;
uint32_t ccc;
void DR16_UART5_Callback(uint8_t *Buffer, uint16_t Length)
{
  Balance_Chassis.DR16.DR16_UART_RxCpltCallback(Buffer);
aaa=DWT_GetDeltaT(&ccc);
#ifdef UNFLLOW_ENABLE

Balance_Chassis.DR16_Control_Chasssis();
#endif
}

/**
 * @brief UART裁判系统回调函数
 *
 * @param Buffer UART收到的消息
 * @param Length 长度
 */
void Referee_UART10_Callback(uint8_t *Buffer, uint16_t Length)
{
  DaemonReload(Balance_Chassis.Referee_Daemon);
  Balance_Chassis.Referee.UART_RxCpltCallback(Buffer,Length);
}

void Device_SPI2_Callback(uint8_t *Tx_Buffer, uint8_t *Rx_Buffer, uint16_t Length){

}

/**
 * @brief I2C2 通信回调
 *
 * drv_i2c 当前使用阻塞式 HAL_I2C_Mem_Read/Write，回调接口预留。
 */
void Chassis_Device_I2C2_Callback(uint8_t *Tx_Buffer, uint8_t *Rx_Buffer, uint16_t Tx_Length, uint16_t Rx_Length)
{
}

/**
 * @brief SDM20 UART 模式接收回调
 */
void SDM20_1_UART_Callback(uint8_t *Buffer, uint16_t Length)
{
  SDM20_1.UART_RxCpltCallback(Buffer, Length);
}

void SDM20_2_UART_Callback(uint8_t *Buffer, uint16_t Length)
{
  SDM20_2.UART_RxCpltCallback(Buffer, Length);
}

/**
 * @brief DTS6012M UART 模式接收回调
 */
void DTS6012M_1_UART_Callback(uint8_t *Buffer, uint16_t Length)
{
  DTS6012M_1.UART_RxCpltCallback(Buffer, Length);
}

void DTS6012M_2_UART_Callback(uint8_t *Buffer, uint16_t Length)
{
  DTS6012M_2.UART_RxCpltCallback(Buffer, Length);
}

void Gimbal_Offline_CallbackFunction(void *Param){
  
}

void Robot_Init(){
  __disable_irq();

  DWT_Init(480);          //必须最先初始化

  CAN_Init(&hfdcan1, Chassis_Device_CAN1_Callback);
  CAN_Init(&hfdcan2, Chassis_Device_CAN2_Callback);
  CAN_Init(&hfdcan3, Chassis_Device_CAN3_Callback);

  SPI_Init(&hspi2, Device_SPI2_Callback);

  UART_Init(&huart5, DR16_UART5_Callback, 18);

  UART_Init(&huart10, Referee_UART10_Callback, 128);

  /* I2C2 初始化，四个测距模块共用该总线 */
  IIC_Init(&hi2c2, Chassis_Device_I2C2_Callback);

  /*
   * 四个测距模块的 7bit I2C 地址分配：
   *   DTS6012M_1 : 0x51（出厂默认）
   *   DTS6012M_2 : 0x50
   *   SDM20_1    : 0x52（出厂默认）
   *   SDM20_2    : 0x53
   * 同型号模块出厂地址相同，首次配置地址时需要逐个单独上电，通过
   * SDM20 的 0x0C 寄存器或 DTS6012M 的 UART 0x12 命令写入各自地址，
   * 避免多个模块同时以相同地址上电产生冲突。
   */
  SDM20_1.Init(SDM20_Mode_I2C, &hi2c2, 0x52, nullptr);
  SDM20_2.Init(SDM20_Mode_I2C, &hi2c2, 0x53, nullptr);
  DTS6012M_1.Init(DTS6012M_Mode_I2C, &hi2c2, 0x51, nullptr);
  DTS6012M_2.Init(DTS6012M_Mode_I2C, &hi2c2, 0x50, nullptr);
  // Ranging_Task 会周期调用四个模块的 Update()，自动完成首次开启测量和后续数据刷新

  Balance_Chassis.Init();

  osTaskCreate();             //任务创建    每个电机或者需要的外设应该在初始化的时候注册守护任务

  __enable_irq();

}

void osTaskCreate(){

  //当这个任务优先级2的时候，会由于被别的长时间任务冲突，导致它的执行时间间隔不稳定，同时它本身执行时间很短，可以提升优先级保证正常执行
  xTaskCreate(CanTransmit_Task, "CanTransmit_Task", 128, NULL, 3, &CanTransmit_TaskHandle);             
  xTaskCreate(Daemon_Task, "Daemon_Task", 128, NULL, 2, &Daemon_TaskHandle);
  xTaskCreate(Robot_Task, "Robot_Task", 512, NULL, 2, &Robot_TaskHandle);
  xTaskCreate(Ins_Task, "Ins_Task", 512, NULL, 2, &Ins_TaskHandle);
  xTaskCreate(CMDProcess_Task, "CMDProcess_Task", 128, NULL, 2, &CMD_TaskHandle); 
  xTaskCreate(UI_Task, "UI_Task", 512, NULL, 2, &UI_TaskHandle);

  //xTaskCreate(Printf_Task, "Printf_Task", 512, NULL, 1, &Printf_TaskHandle);
  xTaskCreate(Emergency_Stop_Task, "Emergency_Stop_Task", 128, NULL, 3, &Emergency_Stop_TaskHandle);
  xTaskCreate(Ranging_Task, "Ranging_Task", 256, NULL, 1, &Ranging_TaskHandle);

  CanTransmit_TaskCreate();

}