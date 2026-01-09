#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "stm32f3xx_hal.h"

/* ================= I2C ================= */

extern I2C_HandleTypeDef hi2c1;

void MX_I2C1_Init(void);
void MX_UI_GPIO_Init(void);

/* ================= Sensors ================= */

bool HDC3022_ReadTempHum(I2C_HandleTypeDef *hi2c,
                         float *temp_c,
                         float *rh);

/* ================= OLED ================= */

bool OLED_Init(I2C_HandleTypeDef *hi2c);
bool OLED_Clear(I2C_HandleTypeDef *hi2c);
void OLED_BufClear(void);
void OLED_DrawString(int x, int y, const char *s);
bool OLED_Update(I2C_HandleTypeDef *hi2c);

/* ================= Formatting ================= */

void format_temp_cf(char *buf, float tc);
void format_rh(char *buf, float rh);
void format_setpoint(char *buf, int c);

/* ================= UI / GPIO ================= */

void MX_UI_GPIO_Init(void);

/* Rotary encoder + buttons */
int read_knob_delta(void);
int btn_confirm(void);
int btn_back(void);
int btn_psh(void);
