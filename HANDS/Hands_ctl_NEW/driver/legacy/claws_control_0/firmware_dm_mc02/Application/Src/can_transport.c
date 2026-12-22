#include "can_transport.h"

#include <string.h>

#include "fdcan.h"

#define RX_QUEUE_CAPACITY 4U

static volatile uint8_t rx_queue[RX_QUEUE_CAPACITY][8];
static volatile uint8_t rx_write_index;
static volatile uint8_t rx_read_index;

static uint32_t irq_lock(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void irq_unlock(uint32_t primask)
{
  if (primask == 0U)
  {
    __enable_irq();
  }
}

void CanTransport_Init(void)
{
  FDCAN_FilterTypeDef filter = {0};
  rx_write_index = 0U;
  rx_read_index = 0U;

  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0U;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = CLAW_CAN_ID_COMMAND;
  filter.FilterID2 = 0x7FFU;
  if ((HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK) ||
      (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                    FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE,
                                    FDCAN_REJECT_REMOTE) != HAL_OK) ||
      (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) ||
      (HAL_FDCAN_ActivateNotification(&hfdcan1,
                                      FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                      0U) != HAL_OK))
  {
    Error_Handler();
  }
}

bool CanTransport_Send(uint16_t identifier, const uint8_t data[8])
{
  FDCAN_TxHeaderTypeDef header = {0};
  header.Identifier = identifier;
  header.IdType = FDCAN_STANDARD_ID;
  header.TxFrameType = FDCAN_DATA_FRAME;
  header.DataLength = FDCAN_DLC_BYTES_8;
  header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  header.BitRateSwitch = FDCAN_BRS_OFF;
  header.FDFormat = FDCAN_CLASSIC_CAN;
  header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  header.MessageMarker = 0U;
  return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, data) == HAL_OK;
}

bool CanTransport_GetCommand(ClawCommand *command)
{
  uint8_t data[8];
  uint32_t key;
  uint8_t index;
  if (command == NULL)
  {
    return false;
  }

  key = irq_lock();
  if (rx_read_index == rx_write_index)
  {
    irq_unlock(key);
    return false;
  }
  index = rx_read_index;
  rx_read_index = (uint8_t)((rx_read_index + 1U) % RX_QUEUE_CAPACITY);
  (void)memcpy(data, (const void *)rx_queue[index], sizeof(data));
  irq_unlock(key);
  return ClawProtocol_DecodeCommand(data, command);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *fdcan, uint32_t interrupts)
{
  (void)interrupts;
  if (fdcan == &hfdcan1)
  {
    while (HAL_FDCAN_GetRxFifoFillLevel(fdcan, FDCAN_RX_FIFO0) > 0U)
    {
      FDCAN_RxHeaderTypeDef header;
      uint8_t data[8];
      if (HAL_FDCAN_GetRxMessage(fdcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
      {
        break;
      }
      if ((header.IdType == FDCAN_STANDARD_ID) &&
          (header.Identifier == CLAW_CAN_ID_COMMAND) &&
          (header.RxFrameType == FDCAN_DATA_FRAME) &&
          (header.DataLength == FDCAN_DLC_BYTES_8))
      {
        uint8_t next = (uint8_t)((rx_write_index + 1U) % RX_QUEUE_CAPACITY);
        if (next != rx_read_index)
        {
          (void)memcpy((void *)rx_queue[rx_write_index], data, sizeof(data));
          rx_write_index = next;
        }
      }
    }
  }
}
