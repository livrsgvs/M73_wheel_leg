
#include "FreeRTOS.h"
#include "task.h"

#include "config.h"
#include "dvc_dwt.h"
#include "cantransmit_msg.h"
#include "robot_task.h"
#include "printf_task.h"
#include "emergency_stop.h"
#include "robot_cmd.h"
#include "ui_task.h"
#include "balance_chassis.h"
#include "robot.h"
#include "dvc_SDM20.h"
#include "dvc_DTS6012M.h"

TaskHandle_t CanTransmit_TaskHandle;
TaskHandle_t Daemon_TaskHandle;
TaskHandle_t Robot_TaskHandle;
TaskHandle_t CMD_TaskHandle;
TaskHandle_t Printf_TaskHandle;
TaskHandle_t Emergency_Stop_TaskHandle;
TaskHandle_t UI_TaskHandle;
TaskHandle_t Ranging_TaskHandle;

struct_DwtTime CanTransmit_dwt;
struct_DwtTime CMDProcess_dwt;
struct_DwtTime Daemon_dwt;
struct_DwtTime Robot_dwt;
struct_DwtTime Emergency_Stop_dwt;
struct_DwtTime UI_dwt;
struct_DwtTime Ranging_dwt;

void Printf_Task(void *Para){
  while (1)
  {

    PrintfTask();

    vTaskDelay(5);
  }
}

void CanTransmit_Task(void *Para){            //非一发一收模式的报文发送，怕达妙类型一发一收连续发送被仲裁
  while (1)
  {
    CanTransmit_dwt.dt = DWT_GetDeltaT(&CanTransmit_dwt.cnt_last);

    CAN_Send_Data(&hfdcan1, 0x200, CAN1_0x200_Tx_Data, 8);          
    CAN_Send_Data(&hfdcan2, 0x200, CAN2_0x200_Tx_Data, 8);
    CAN_Send_Data(&hfdcan3, 0x78, CAN_Chassis_Tx_Data, 8);
    CAN_Send_Data(&hfdcan2, 0x66, CAN_Supercap_Tx_Data, 8);

    //等待下一次发送：Robot_Task算完控制量后会立即唤醒本任务（零延时发送）；
    //超时则按原1ms周期发送，保证报文不断流
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CAN_TRANSMIT_TASK_DT));           //1000Hz
  }
}

/**
 * @brief 立即触发一帧CAN发送
 * @note  在Robot_Task算完控制量之后调用。发送任务优先级(3)高于Robot_Task(2)，
 *        xTaskNotifyGive会立刻切到发送任务，做完发送再切回来
 */
static void CanTransmit_TaskTrigger(void)
{
  if (CanTransmit_TaskHandle != NULL)
  {
    xTaskNotifyGive(CanTransmit_TaskHandle);
  }

  CanTransmit_TaskNotify();     //触发所有CanTransmit_TaskFunction任务
}

void CMDProcess_Task(void *Para){
  while (1)
  {
    CMDProcess_dwt.dt = DWT_GetDeltaT(&CMDProcess_dwt.cnt_last);

    CMDProcessTask();

    vTaskDelay(CMDProcess_TASK_DT);       //200Hz 
  }
}

void Emergency_Stop_Task(void *Para){
  while (1)
  {
    /* code */
    Emergency_Stop_dwt.dt = DWT_GetDeltaT(&Emergency_Stop_dwt.cnt_last);

    Emergency_StopTask();

    vTaskDelay(EMERGENCY_STOP_TASK_DT);       //200Hz 
  }
  
}

void Daemon_Task(void *Para){
  while (1)
  {
    Daemon_dwt.dt = DWT_GetDeltaT(&Daemon_dwt.cnt_last);

    DaemonTask();

    vTaskDelay(DAEMON_TASK_DT);
  }
}

void UI_Task(void *Para){
  while(1){
    UI_dwt.dt = DWT_GetDeltaT(&UI_dwt.cnt_last);

    UITask();

    vTaskDelay(UI_Task_DT);
  }
}

/**
 * @brief 测距模块周期更新任务
 *
 * 每 RANGING_TASK_DT(2ms) 顺序读取四个模块，更新各自内部距离数据。
 * 模块看门狗由驱动内部在成功通信时自动喂狗。
 */
void Ranging_Task(void *Para){
  while (1)
  {
    Ranging_dwt.dt = DWT_GetDeltaT(&Ranging_dwt.cnt_last);

    SDM20_1.Update();
    SDM20_2.Update();
    DTS6012M_1.Update();
    DTS6012M_2.Update();

    vTaskDelay(RANGING_TASK_DT);
  }
}

void Robot_Task(void *Para){

  while (1)
  {
    Robot_dwt.dt = DWT_GetDeltaT(&Robot_dwt.cnt_last);
    Balance_Chassis.TIM_Calculate_PeriodElapsedCallback();

    //控制量刚算完就立刻把CAN报文发出去，不等发送任务自己的1ms相位
    CanTransmit_TaskTrigger();

    vTaskDelay(ROBOT_TASK_DT);
  }

}