#ifndef VISION_APP_H
#define VISION_APP_H

/* L6 App: diagnostics-only K230 telemetry orchestration. */

void VisionApp_Init(void);
void VisionApp_Task(void);
void VisionApp_Telemetry_Task(void);
void VisionApp_Reset(void);
void VisionApp_SendStatus(void);

#endif
