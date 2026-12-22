#ifndef CAN_TRANSPORT_H
#define CAN_TRANSPORT_H

#include <stdbool.h>
#include <stdint.h>

#include "claw_protocol.h"

void CanTransport_Init(void);
bool CanTransport_GetCommand(ClawCommand *command);
bool CanTransport_Send(uint16_t identifier, const uint8_t data[8]);

#endif /* CAN_TRANSPORT_H */
