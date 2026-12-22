#ifndef USB_DEVICE_H
#define USB_DEVICE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx_hal.h"
#include "usbd_def.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

void MX_USB_DEVICE_Init(void);
void USB_CDC_Process(void);
uint32_t USB_CDC_Write(const uint8_t *data, uint32_t length);

#ifdef __cplusplus
}
#endif

#endif /* USB_DEVICE_H */
