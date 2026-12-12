#ifndef TEST_CONSOLE_H
#define TEST_CONSOLE_H

#include <stdbool.h>
#include <stdint.h>

void Console_Init(void);
bool Console_Service(void);
bool Console_Read(uint8_t *byte);
void Console_Write(const char *line);
void Console_FlushInput(void);

#endif
