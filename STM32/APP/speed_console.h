#ifndef __SPEED_CONSOLE_H__
#define __SPEED_CONSOLE_H__

#include <stdbool.h>

void SpeedConsole_Init(void);
void SpeedConsole_Task(void);
bool SpeedConsole_Printf(const char *format, ...);

#endif
