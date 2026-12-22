#include "usbd_cdc_if.h"

#include <string.h>

#include "console.h"
#include "usb_device.h"

#define USB_CDC_RX_PACKET_SIZE 64U
#define USB_CDC_TX_PACKET_SIZE 64U
#define USB_CDC_TX_RING_SIZE   2048U

static uint8_t receive_buffer[USB_CDC_RX_PACKET_SIZE];
static uint8_t transmit_packet[USB_CDC_TX_PACKET_SIZE];
static uint8_t transmit_ring[USB_CDC_TX_RING_SIZE];
static volatile uint16_t transmit_head;
static volatile uint16_t transmit_tail;

static int8_t CDC_Init_HS(void);
static int8_t CDC_DeInit_HS(void);
static int8_t CDC_Control_HS(uint8_t command, uint8_t *buffer, uint16_t length);
static int8_t CDC_Receive_HS(uint8_t *buffer, uint32_t *length);
static int8_t CDC_TransmitComplete_HS(uint8_t *buffer, uint32_t *length, uint8_t endpoint);

USBD_CDC_ItfTypeDef USBD_Interface_fops_HS =
{
  CDC_Init_HS,
  CDC_DeInit_HS,
  CDC_Control_HS,
  CDC_Receive_HS,
  CDC_TransmitComplete_HS
};

static int8_t CDC_Init_HS(void)
{
  (void)USBD_CDC_SetTxBuffer(&hUsbDeviceHS, transmit_packet, 0U);
  (void)USBD_CDC_SetRxBuffer(&hUsbDeviceHS, receive_buffer);
  return (int8_t)USBD_OK;
}

static int8_t CDC_DeInit_HS(void)
{
  return (int8_t)USBD_OK;
}

static int8_t CDC_Control_HS(uint8_t command, uint8_t *buffer, uint16_t length)
{
  (void)command;
  (void)buffer;
  (void)length;
  return (int8_t)USBD_OK;
}

static int8_t CDC_Receive_HS(uint8_t *buffer, uint32_t *length)
{
  uint32_t index;

  for (index = 0U; index < *length; ++index)
  {
    Console_ReceiveByte(buffer[index]);
  }
  (void)USBD_CDC_SetRxBuffer(&hUsbDeviceHS, receive_buffer);
  (void)USBD_CDC_ReceivePacket(&hUsbDeviceHS);
  return (int8_t)USBD_OK;
}

static int8_t CDC_TransmitComplete_HS(uint8_t *buffer, uint32_t *length, uint8_t endpoint)
{
  (void)buffer;
  (void)length;
  (void)endpoint;
  return (int8_t)USBD_OK;
}

uint32_t USB_CDC_Write(const uint8_t *data, uint32_t length)
{
  uint32_t written = 0U;

  if (data == NULL)
  {
    return 0U;
  }

  while (written < length)
  {
    uint16_t next = (uint16_t)((transmit_head + 1U) % USB_CDC_TX_RING_SIZE);
    if (next == transmit_tail)
    {
      break;
    }
    transmit_ring[transmit_head] = data[written++];
    transmit_head = next;
  }
  return written;
}

void USB_CDC_Process(void)
{
  USBD_CDC_HandleTypeDef *cdc;
  uint16_t count = 0U;
  uint16_t cursor;

  if ((hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED) ||
      (hUsbDeviceHS.pClassDataCmsit[hUsbDeviceHS.classId] == NULL))
  {
    return;
  }

  cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassDataCmsit[hUsbDeviceHS.classId];
  if ((cdc->TxState != 0U) || (transmit_tail == transmit_head))
  {
    return;
  }

  cursor = transmit_tail;
  while ((cursor != transmit_head) && (count < USB_CDC_TX_PACKET_SIZE))
  {
    transmit_packet[count++] = transmit_ring[cursor];
    cursor = (uint16_t)((cursor + 1U) % USB_CDC_TX_RING_SIZE);
  }

  (void)USBD_CDC_SetTxBuffer(&hUsbDeviceHS, transmit_packet, count);
  if (USBD_CDC_TransmitPacket(&hUsbDeviceHS) == USBD_OK)
  {
    transmit_tail = cursor;
  }
}
