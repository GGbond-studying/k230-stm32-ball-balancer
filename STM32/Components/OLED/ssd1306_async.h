#ifndef __SSD1306_ASYNC_H__
#define __SSD1306_ASYNC_H__

#include <stdbool.h>
#include <stdint.h>

void SSD1306_Init(void);
void SSD1306_Task(void);
bool SSD1306_IsOnline(void);
uint8_t SSD1306_Address(void);

void SSD1306_Clear(void);
void SSD1306_DrawString(uint8_t page, uint8_t column, const char *text);
/* Pixel-addressed scaled 5x7 text for the competition timer screen. */
void SSD1306_DrawStringScaled(uint8_t x, uint8_t y, const char *text, uint8_t scale);
void SSD1306_RequestRefresh(void);

#endif
