#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdint.h>

void Console_Init(void);
void Console_Process(void);
void Console_PrintStatus(void);
void Console_Print(const char *text);
void Console_ReceiveByte(uint8_t byte);

#endif /* CONSOLE_H */
