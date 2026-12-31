/**
 * @file drv_uart.cpp
 * @author cjw by yssickjgd
 * @brief UART通信初始化与配置流程
 * @version 0.1
 * @date 2025-07-1 0.1 26赛季定稿
 *
 * @copyright ZLLC 2026
 * 
 */

/* Includes ------------------------------------------------------------------*/

#include "drv_uart.h"
#include "string.h"
#include "dvc_dwt.h"
/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Struct_UART_Manage_Object UART1_Manage_Object = {0};
Struct_UART_Manage_Object UART2_Manage_Object = {0};
Struct_UART_Manage_Object UART3_Manage_Object = {0};
Struct_UART_Manage_Object UART4_Manage_Object = {0};
Struct_UART_Manage_Object UART5_Manage_Object = {0};
Struct_UART_Manage_Object UART6_Manage_Object = {0};
Struct_UART_Manage_Object UART7_Manage_Object = {0};
Struct_UART_Manage_Object UART8_Manage_Object = {0};
Struct_UART_Manage_Object UART9_Manage_Object = {0};
Struct_UART_Manage_Object UART10_Manage_Object = {0};

/* Private function declarations ---------------------------------------------*/

/* function prototypes -------------------------------------------------------*/

/**
  * @brief UART5(DBUS 遥控器)接收通道自恢复
  * @note  出现帧错误/噪声/溢出后 DMA 会停在半途且 RxState 不再回到 READY,
  *        必须清标志并重新武装接收, 否则 ReceiveToIdle 永远不再产生回调,
  *        表现就是"遥控器接收机亮灯但一个字节都收不到"。
  */
static void UART5_Rx_Recover(void)
{
    UART_HandleTypeDef *huart = UART5_Manage_Object.UART_Handler;

    if (huart == NULL)
    {
        return;
    }

    /* 先停掉卡住的接收并复位状态机, 否则重新武装会返回 HAL_BUSY */
    HAL_UART_AbortReceive(huart);
    huart->RxState = HAL_UART_STATE_READY;

    /* 清掉帧错误/噪声/溢出/校验标志 */
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_FEF);
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_NEF);
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF);
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_PEF);

    if (UART5_Manage_Object.Rx_Buffer_Length == 0)
    {
        return;
    }

    HAL_UARTEx_ReceiveToIdle_DMA(huart,
                                 UART5_Manage_Object.Rx_Buffer,
                                 UART5_Manage_Object.Rx_Buffer_Length * 2);
    __HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);
}

static void USART_RxDMA_MultiBufferStart(UART_HandleTypeDef *huart, uint32_t *SrcAddress, uint32_t *DstAddress, uint32_t *SecondMemAddress, uint32_t DataLength){


 huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;

 huart->RxEventType = HAL_UART_RXEVENT_TC;

 huart->RxXferSize    = DataLength;

 SET_BIT(huart->Instance->CR3,USART_CR3_DMAR);

 __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); 

 HAL_DMAEx_MultiBufferStart(&hdma_uart5_rx,(uint32_t)SrcAddress,(uint32_t)DstAddress,(uint32_t)SecondMemAddress,DataLength);
	

}
uint8_t Power_receive_data[32];
float temp_power = 0;
/**
 * @brief 初始化UART
 *
 * @param huart UART编号
 * @param Callback_Function 处理回调函数
 */
void UART_Init(UART_HandleTypeDef *huart, UART_Call_Back Callback_Function, uint16_t Rx_Buffer_Length)
{
    if (huart->Instance == USART1)
    {
        UART1_Manage_Object.UART_Handler = huart;
        UART1_Manage_Object.Callback_Function = Callback_Function;
        UART1_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART1_Manage_Object.Rx_Buffer, UART1_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART5)
    {
        UART5_Manage_Object.UART_Handler = huart;
        UART5_Manage_Object.Callback_Function = Callback_Function;
        UART5_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART5_Manage_Object.Rx_Buffer, UART5_Manage_Object.Rx_Buffer_Length*2);
			  __HAL_DMA_DISABLE_IT(&hdma_uart5_rx, DMA_IT_HT);
    }
    else if (huart->Instance == UART7)
    {

        //HAL_UART_Receive_DMA(huart, UART7_Manage_Object.Rx_Buffer, UART7_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART8)
    {
        UART8_Manage_Object.UART_Handler = huart;
        UART8_Manage_Object.Callback_Function = Callback_Function;
        UART8_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART8_Manage_Object.Rx_Buffer, UART8_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART9)
    {
        UART9_Manage_Object.UART_Handler = huart;
        UART9_Manage_Object.Callback_Function = Callback_Function;
        UART9_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART9_Manage_Object.Rx_Buffer, UART9_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART10)
    {
        UART10_Manage_Object.UART_Handler = huart;
        UART10_Manage_Object.Callback_Function = Callback_Function;
        UART10_Manage_Object.Rx_Buffer_Length = Rx_Buffer_Length;
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART10_Manage_Object.Rx_Buffer, UART10_Manage_Object.Rx_Buffer_Length);
    }
    
}

/**
 * @brief 发送数据帧
 *
 * @param huart UART编号
 * @param Data 被发送的数据指针
 * @param Length 长度
 * @return uint8_t 执行状态
 */
uint8_t UART_Send_Data(UART_HandleTypeDef *huart, uint8_t *Data, uint16_t Length)
{
    return 0;
}

/**
 * @brief UART的TIM定时器中断发送回调函数
 *
 */
void TIM_UART_PeriodElapsedCallback()
{
    
}

/**
 * @brief HAL库UART接收DMA空闲中断
 *
 * @param huart UART编号
 * @param Size 长度
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{    
    //停止DMA接收 保护处理过程
    //HAL_UART_DMAStop(huart);
    
    //选择回调函数
    if (huart->Instance == USART1)
    {
        UART1_Manage_Object.Rx_Length = Size;
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART1_Manage_Object.Rx_Buffer, UART1_Manage_Object.Rx_Buffer_Length*2);
        // if( UART1_Manage_Object.Rx_Length<=UART1_Manage_Object.Rx_Buffer_Length)
        //     UART1_Manage_Object.Callback_Function(UART1_Manage_Object.Rx_Buffer, Size);
        // else
        // memset( UART1_Manage_Object.Rx_Buffer, 0, UART1_Manage_Object.Rx_Buffer_Length);

    }
    else if (huart->Instance == UART5)
    {
        UART5_Manage_Object.Rx_Length = Size;

        /* 先把当前帧拷出来, 再立刻重新武装接收, 最后才处理数据。
           这样收帧和处理数据不会互相抢占窗口, 也避免处理耗时导致下一帧丢失。 */
        {
            uint16_t tmp_len = (Size <= UART_BUFFER_SIZE) ? Size : UART_BUFFER_SIZE;
            uint8_t tmp_buf[UART_BUFFER_SIZE];

            memcpy(tmp_buf, UART5_Manage_Object.Rx_Buffer, tmp_len);

            UART5_Rx_Recover();

            if (tmp_len <= UART5_Manage_Object.Rx_Buffer_Length)
            {
                UART5_Manage_Object.Callback_Function(tmp_buf, tmp_len);
            }
        }
    }
    else if (huart->Instance == UART7)
    {

        //HAL_UART_Receive_DMA(huart, UART7_Manage_Object.Rx_Buffer, UART7_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART8)
    {
        UART8_Manage_Object.Rx_Length = Size;
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART8_Manage_Object.Rx_Buffer, UART8_Manage_Object.Rx_Buffer_Length);
        if( UART8_Manage_Object.Rx_Length<=UART8_Manage_Object.Rx_Buffer_Length)
            UART8_Manage_Object.Callback_Function(UART8_Manage_Object.Rx_Buffer, Size);
        // else
        // memset( UART8_Manage_Object.Rx_Buffer, 0, UART8_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == UART9)
    {
        UART9_Manage_Object.Rx_Length = Size;
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART9_Manage_Object.Rx_Buffer, UART9_Manage_Object.Rx_Buffer_Length);
        if( UART9_Manage_Object.Rx_Length<=UART9_Manage_Object.Rx_Buffer_Length)
            UART9_Manage_Object.Callback_Function(UART9_Manage_Object.Rx_Buffer, Size);
        // else
        // memset( UART9_Manage_Object.Rx_Buffer, 0, UART9_Manage_Object.Rx_Buffer_Length);
    }
    else if (huart->Instance == USART10)
    {
        UART10_Manage_Object.Rx_Length = Size;        
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART10_Manage_Object.Rx_Buffer, UART10_Manage_Object.Rx_Buffer_Length);
        if( UART10_Manage_Object.Rx_Length<=UART10_Manage_Object.Rx_Buffer_Length)
            UART10_Manage_Object.Callback_Function(UART10_Manage_Object.Rx_Buffer, Size);
        // else
        // memset( UART10_Manage_Object.Rx_Buffer, 0, UART10_Manage_Object.Rx_Buffer_Length);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    //速率太快导致接收可能出现满中断
    if (huart->Instance == UART7)
    {

    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
    //速率太快导致接收可能出现满中断
    if (huart->Instance == UART7)
    {

    }
    if(huart->Instance == UART5){
        /* DBUS 是单线信号, 电机大电流时容易出现帧错误(FE)/噪声(NE)/溢出(ORE),
           这里必须自恢复, 否则接收通道一次错误就永久死掉。 */
        UART5_Rx_Recover();
    }
    if(huart->Instance == USART10){
        huart->ErrorCode = 0;     
        __HAL_UART_CLEAR_FLAG(huart, UART_FLAG_ORE);
        __HAL_UART_CLEAR_FLAG(huart, UART_FLAG_PE);
        __HAL_UART_CLEAR_FLAG(huart, UART_FLAG_FE);
        __HAL_UART_CLEAR_FLAG(huart, UART_FLAG_NE);

        UART10_Manage_Object.Rx_Length = 0;
        memset(UART10_Manage_Object.Rx_Buffer, 0, UART_BUFFER_SIZE);
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART10_Manage_Object.Rx_Buffer, UART10_Manage_Object.Rx_Buffer_Length);
    }
}


/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
