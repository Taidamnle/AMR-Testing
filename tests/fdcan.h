/* Host-only subset used by speed_test.c. No hardware or serial-port access. */
#pragma once
#include <stdint.h>

#define __DMB() ((void)0)
void mockResetCanPeripheral(void);
#define __HAL_RCC_FDCAN_FORCE_RESET() mockResetCanPeripheral()
#define __HAL_RCC_FDCAN_RELEASE_RESET() ((void)0)
#define HAL_OK 0
#define HAL_FDCAN_ERROR_NONE 0
#define FDCAN_NBTP_NBRP_Pos 16
#define FDCAN_NBTP_NTSEG1_Pos 8
#define FDCAN_NBTP_NTSEG2_Pos 0
#define FDCAN_NBTP_NSJW_Pos 25
#define FDCANCCU_CCFG_CDIV (15U << 16)
#define FDCAN_CCCR_INIT 1
#define RCC_PERIPHCLK_FDCAN 1
#define FDCAN_EXTENDED_ID 1
#define FDCAN_FILTER_MASK 2
#define FDCAN_FILTER_DUAL 1
#define FDCAN_FILTER_TO_RXFIFO0 1
#define FDCAN_RX_FIFO0 0
#define FDCAN_REJECT 2
#define FDCAN_REJECT_REMOTE 1
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE 1
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST 2
#define FDCAN_IT_BUS_OFF 4
#define FDCAN_IT_ERROR_PASSIVE 8
#define FDCAN_IT_ERROR_WARNING 16
#define FDCAN_IT_ARB_PROTOCOL_ERROR 32
#define FDCAN_IT_DATA_PROTOCOL_ERROR 64
#define FDCAN_IT_RAM_ACCESS_FAILURE 128
#define HAL_FDCAN_ERROR_PROTOCOL_ARBT FDCAN_IT_ARB_PROTOCOL_ERROR
#define HAL_FDCAN_ERROR_PROTOCOL_DATA FDCAN_IT_DATA_PROTOCOL_ERROR
#define HAL_FDCAN_ERROR_RAM_ACCESS FDCAN_IT_RAM_ACCESS_FAILURE
#define FDCAN_PROTOCOL_ERROR_ACK 3
#define FDCAN_DATA_FRAME 0
#define FDCAN_CLASSIC_CAN 0
#define FDCAN_DLC_BYTES_8 8
#define FDCAN_DLC_BYTES_4 4
#define FDCAN_DLC_BYTES_0 0
#define FDCAN_ESI_ACTIVE 0
#define FDCAN_BRS_OFF 0
#define FDCAN_NO_TX_EVENTS 0

typedef struct { uint32_t CCFG, NBTP, TXBRP, TXBTO, CCCR; } MockRegisters;
typedef struct { MockRegisters *Instance; uint32_t ErrorCode; } FDCAN_HandleTypeDef;
typedef struct { uint32_t IdType, FilterType, FilterConfig, FilterID1, FilterID2, FilterIndex; } FDCAN_FilterTypeDef;
typedef struct { uint32_t Identifier, IdType, RxFrameType, FDFormat, DataLength; } FDCAN_RxHeaderTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, FDFormat, DataLength, BitRateSwitch, ErrorStateIndicator, TxEventFifoControl;
} FDCAN_TxHeaderTypeDef;
typedef struct { uint32_t BusOff, Warning, ErrorPassive, LastErrorCode; } FDCAN_ProtocolStatusTypeDef;
typedef struct { uint32_t TxErrorCnt, RxErrorCnt; } FDCAN_ErrorCountersTypeDef;
extern MockRegisters mockCcu;
#define FDCAN_CCU (&mockCcu)
extern FDCAN_HandleTypeDef hfdcan1;
uint32_t HAL_GetTick(void);
uint32_t HAL_RCCEx_GetPeriphCLKFreq(int);
int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, FDCAN_FilterTypeDef *);
int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, int, int, int, int);
int HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *, int, int);
int HAL_FDCAN_Start(FDCAN_HandleTypeDef *);
unsigned HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, int);
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, int, FDCAN_RxHeaderTypeDef *, uint8_t *);
int HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *, uint32_t);
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(FDCAN_HandleTypeDef *);
int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, FDCAN_TxHeaderTypeDef *, uint8_t *);
void HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *, FDCAN_ProtocolStatusTypeDef *);
void HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *, FDCAN_ErrorCountersTypeDef *);
void HAL_FDCAN_DeInit(FDCAN_HandleTypeDef *);
int HAL_FDCAN_Init(FDCAN_HandleTypeDef *);
