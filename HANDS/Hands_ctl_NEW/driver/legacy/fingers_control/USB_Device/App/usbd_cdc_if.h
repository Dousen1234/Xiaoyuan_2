#ifndef USBD_CDC_IF_H
#define USBD_CDC_IF_H

#ifdef __cplusplus
extern "C" {
#endif

#include "usbd_cdc.h"

extern USBD_CDC_ItfTypeDef USBD_Interface_fops_HS;

void USB_CDC_Process(void);
uint32_t USB_CDC_Write(const uint8_t *data, uint32_t length);

#ifdef __cplusplus
}
#endif

#endif /* USBD_CDC_IF_H */
