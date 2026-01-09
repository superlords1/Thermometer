#include "I2C.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdint.h>
#include <string.h>

#define HDC3022_ADDR (0x44 << 1)
#define OLED_ADDR    (0x3C << 1)

/* Encoder + buttons on GPIOA */
#define ENC_GPIO GPIOA
#define ENC_A    GPIO_PIN_0   /* TRA */
#define ENC_B    GPIO_PIN_1   /* TRB */

#define BTN_GPIO GPIOA
#define BTN_PSH  GPIO_PIN_2
#define BTN_CON  GPIO_PIN_8
#define BTN_BAK  GPIO_PIN_10

I2C_HandleTypeDef hi2c1;

static uint8_t oled_buf[128 * 64 / 8];

/* 5x7 font (columns), bit0 = top pixel of the 7-pixel tall glyph */
typedef struct { char c; uint8_t col[5]; } Font5x7;

/* Minimal font set for your UI (space, punctuation, digits, needed letters).
   If a character is missing it will render as space. */
static const Font5x7 font[] = {
  {' ', {0x00,0x00,0x00,0x00,0x00}},
  {'>', {0x00,0x08,0x1C,0x3E,0x00}},
  {':', {0x00,0x36,0x36,0x00,0x00}},
  {'.', {0x00,0x60,0x60,0x00,0x00}},
  {'%', {0x62,0x64,0x08,0x13,0x23}},
  {'=', {0x14,0x14,0x14,0x14,0x14}},
  {'-', {0x08,0x08,0x08,0x08,0x08}},

  /* digits */
  {'0', {0x3E,0x51,0x49,0x45,0x3E}},
  {'1', {0x00,0x42,0x7F,0x40,0x00}},
  {'2', {0x42,0x61,0x51,0x49,0x46}},
  {'3', {0x21,0x41,0x45,0x4B,0x31}},
  {'4', {0x18,0x14,0x12,0x7F,0x10}},
  {'5', {0x27,0x45,0x45,0x45,0x39}},
  {'6', {0x3C,0x4A,0x49,0x49,0x30}},
  {'7', {0x01,0x71,0x09,0x05,0x03}},
  {'8', {0x36,0x49,0x49,0x49,0x36}},
  {'9', {0x06,0x49,0x49,0x29,0x1E}},

  /* uppercase */
  {'A', {0x7E,0x11,0x11,0x11,0x7E}},
  {'B', {0x7F,0x49,0x49,0x49,0x36}},
  {'C', {0x3E,0x41,0x41,0x41,0x22}},
  {'E', {0x7F,0x49,0x49,0x49,0x41}},
  {'F', {0x7F,0x09,0x09,0x09,0x01}},
  {'G', {0x3E,0x41,0x49,0x49,0x7A}},
  {'H', {0x7F,0x08,0x08,0x08,0x7F}},
  {'I', {0x00,0x41,0x7F,0x41,0x00}},
  {'M', {0x7F,0x02,0x0C,0x02,0x7F}},
  {'N', {0x7F,0x04,0x08,0x10,0x7F}},
  {'O', {0x3E,0x41,0x41,0x41,0x3E}},
  {'P', {0x7F,0x09,0x09,0x09,0x06}},
  {'R', {0x7F,0x09,0x19,0x29,0x46}},
  {'S', {0x46,0x49,0x49,0x49,0x31}},
  {'T', {0x01,0x01,0x7F,0x01,0x01}},
  {'U', {0x3F,0x40,0x40,0x40,0x3F}},
  {'V', {0x1F,0x20,0x40,0x20,0x1F}},

  /* lowercase needed */
  {'a', {0x20,0x54,0x54,0x54,0x78}},
  {'c', {0x38,0x44,0x44,0x44,0x28}},
  {'e', {0x38,0x54,0x54,0x54,0x18}},
  {'g', {0x08,0x54,0x54,0x54,0x3C}},
  {'h', {0x7F,0x08,0x08,0x08,0x70}},
  {'i', {0x00,0x48,0x7A,0x40,0x00}},
  {'m', {0x7C,0x04,0x18,0x04,0x78}},
  {'n', {0x7C,0x08,0x04,0x04,0x78}},
  {'o', {0x38,0x44,0x44,0x44,0x38}},
  {'p', {0x7C,0x14,0x14,0x14,0x08}},
  {'r', {0x7C,0x08,0x04,0x04,0x08}},
  {'s', {0x48,0x54,0x54,0x54,0x24}},
  {'t', {0x04,0x3F,0x44,0x40,0x20}},
  {'u', {0x3C,0x40,0x40,0x20,0x7C}},
  {'v', {0x1C,0x20,0x40,0x20,0x1C}},
  {'w', {0x3C,0x40,0x30,0x40,0x3C}},
  {'y', {0x0C,0x50,0x50,0x50,0x3C}},
  {'K', {0x7F,0x08,0x14,0x22,0x41}},
  {'W', {0x3F,0x40,0x38,0x40,0x3F}},
};

static const uint8_t* font_get(char ch)
{
  for (unsigned i = 0; i < sizeof(font) / sizeof(font[0]); i++) {
    if (font[i].c == ch) return font[i].col;
  }
  return font[0].col; /* space */
}

/* ---- I2C init (PB8 SCL, PB9 SDA) ---- */
void MX_I2C1_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C1_CLK_ENABLE();

  GPIO_InitStruct.Pin       = GPIO_PIN_8 | GPIO_PIN_9;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull      = GPIO_PULLUP;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  hi2c1.Instance              = I2C1;
  hi2c1.Init.Timing           = 0x2000090E;
  hi2c1.Init.OwnAddress1      = 0x0;
  hi2c1.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2      = 0;
  hi2c1.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;

  (void)HAL_I2C_Init(&hi2c1);
}

/* ---- UI GPIO init (PA0..PA4 inputs w/ pullups) ---- */
void MX_UI_GPIO_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Mode  = GPIO_MODE_INPUT;
  g.Pull  = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin   = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_8 | GPIO_PIN_10;

  HAL_GPIO_Init(GPIOA, &g);
}

/* ---- raw reads ---- */
static inline int enc_a_raw(void) { return (HAL_GPIO_ReadPin(ENC_GPIO, ENC_A) == GPIO_PIN_SET); }
static inline int enc_b_raw(void) { return (HAL_GPIO_ReadPin(ENC_GPIO, ENC_B) == GPIO_PIN_SET); }

int btn_psh(void)     { return (HAL_GPIO_ReadPin(BTN_GPIO, BTN_PSH) == GPIO_PIN_SET) ? 1 : 0; }
int btn_confirm(void) { return (HAL_GPIO_ReadPin(BTN_GPIO, BTN_CON) == GPIO_PIN_SET) ? 1 : 0; }
int btn_back(void)    { return (HAL_GPIO_ReadPin(BTN_GPIO, BTN_BAK) == GPIO_PIN_SET) ? 1 : 0; }

/* ---- rotary delta (simple quadrature) ---- */
int read_knob_delta(void)
{
  static uint8_t last = 0;
  uint8_t now = (uint8_t)((enc_a_raw() << 1) | enc_b_raw());
  int delta = 0;

  if ((last == 0b00 && now == 0b01) ||
      (last == 0b01 && now == 0b11) ||
      (last == 0b11 && now == 0b10) ||
      (last == 0b10 && now == 0b00)) {
    delta = +1;
  } else if ((last == 0b00 && now == 0b10) ||
             (last == 0b10 && now == 0b11) ||
             (last == 0b11 && now == 0b01) ||
             (last == 0b01 && now == 0b00)) {
    delta = -1;
  }

  last = now;
  return delta;
}

/* ---- HDC3022 ---- */
bool HDC3022_ReadTempHum(I2C_HandleTypeDef *hi2c, float *temp_c, float *rh)
{
  uint8_t cmd[2] = {0x24, 0x00};
  uint8_t rx[6]  = {0};

  if (HAL_I2C_Master_Transmit(hi2c, HDC3022_ADDR, cmd, 2, 100) != HAL_OK) return false;

  vTaskDelay(pdMS_TO_TICKS(15));

  if (HAL_I2C_Master_Receive(hi2c, HDC3022_ADDR, rx, 6, 100) != HAL_OK) return false;

  uint16_t raw_t  = (uint16_t)((rx[0] << 8) | rx[1]);
  uint16_t raw_rh = (uint16_t)((rx[3] << 8) | rx[4]);

  *temp_c = -45.0f + 175.0f * ((float)raw_t / 65535.0f);
  *rh     = 100.0f * ((float)raw_rh / 65535.0f);
  return true;
}

/* ---- OLED low-level ---- */
static bool OLED_WriteCommand(I2C_HandleTypeDef *hi2c, uint8_t cmd)
{
  uint8_t buf[2] = {0x00, cmd};
  return (HAL_I2C_Master_Transmit(hi2c, OLED_ADDR, buf, 2, 100) == HAL_OK);
}

static bool OLED_WriteData(I2C_HandleTypeDef *hi2c, const uint8_t *data, uint16_t len)
{
  uint8_t buf[17];
  buf[0] = 0x40;

  while (len) {
    uint16_t chunk = (len > 16) ? 16 : len;
    for (uint16_t i = 0; i < chunk; i++) buf[1 + i] = data[i];

    if (HAL_I2C_Master_Transmit(hi2c, OLED_ADDR, buf, 1 + chunk, 100) != HAL_OK) return false;

    data += chunk;
    len  -= chunk;
  }
  return true;
}

bool OLED_Init(I2C_HandleTypeDef *hi2c)
{
  if (!OLED_WriteCommand(hi2c, 0xAE)) return false;
  if (!OLED_WriteCommand(hi2c, 0xD5)) return false;
  if (!OLED_WriteCommand(hi2c, 0x80)) return false;
  if (!OLED_WriteCommand(hi2c, 0xA8)) return false;
  if (!OLED_WriteCommand(hi2c, 0x3F)) return false;
  if (!OLED_WriteCommand(hi2c, 0xD3)) return false;
  if (!OLED_WriteCommand(hi2c, 0x00)) return false;
  if (!OLED_WriteCommand(hi2c, 0x40)) return false;
  if (!OLED_WriteCommand(hi2c, 0x8D)) return false;
  if (!OLED_WriteCommand(hi2c, 0x14)) return false;
  if (!OLED_WriteCommand(hi2c, 0x20)) return false;
  if (!OLED_WriteCommand(hi2c, 0x00)) return false;
  if (!OLED_WriteCommand(hi2c, 0xA1)) return false;
  if (!OLED_WriteCommand(hi2c, 0xC8)) return false;
  if (!OLED_WriteCommand(hi2c, 0xDA)) return false;
  if (!OLED_WriteCommand(hi2c, 0x12)) return false;
  if (!OLED_WriteCommand(hi2c, 0x81)) return false;
  if (!OLED_WriteCommand(hi2c, 0xCF)) return false;
  if (!OLED_WriteCommand(hi2c, 0xD9)) return false;
  if (!OLED_WriteCommand(hi2c, 0xF1)) return false;
  if (!OLED_WriteCommand(hi2c, 0xDB)) return false;
  if (!OLED_WriteCommand(hi2c, 0x40)) return false;
  if (!OLED_WriteCommand(hi2c, 0xA4)) return false;
  if (!OLED_WriteCommand(hi2c, 0xA6)) return false;
  if (!OLED_WriteCommand(hi2c, 0xAF)) return false;
  return true;
}

bool OLED_Clear(I2C_HandleTypeDef *hi2c)
{
  uint8_t seq[] = {0x00, 0x21, 0x00, 0x7F, 0x22, 0x00, 0x07};
  if (HAL_I2C_Master_Transmit(hi2c, OLED_ADDR, seq, sizeof(seq), 200) != HAL_OK) return false;

  uint8_t zeros[16] = {0};
  for (int i = 0; i < (128 * 64 / 8) / 16; i++) {
    if (!OLED_WriteData(hi2c, zeros, 16)) return false;
  }
  return true;
}

void OLED_BufClear(void)
{
  memset(oled_buf, 0, sizeof(oled_buf));
}

/* maps a pixel into oled_buf[] */
static void OLED_DrawPixel(int x, int y, int on)
{
  if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
  uint16_t idx = (uint16_t)(x + (y / 8) * 128);
  uint8_t  bit = (uint8_t)(1U << (y % 8));
  if (on) oled_buf[idx] |= bit;
  else    oled_buf[idx] &= (uint8_t)~bit;
}

static void OLED_DrawChar(int x, int y, char ch)
{
  const uint8_t *cols = font_get(ch);
  for (int cx = 0; cx < 5; cx++) {
    uint8_t col = cols[cx];
    for (int cy = 0; cy < 7; cy++) {
      int on = (col >> cy) & 1U;
      OLED_DrawPixel(x + cx, y + cy, on);
    }
  }
  for (int cy = 0; cy < 7; cy++) OLED_DrawPixel(x + 5, y + cy, 0);
}

void OLED_DrawString(int x, int y, const char *s)
{
  while (*s && x < 128 - 6) {
    OLED_DrawChar(x, y, *s++);
    x += 6;
  }
}

bool OLED_Update(I2C_HandleTypeDef *hi2c)
{
  uint8_t seq[] = {0x00, 0x21, 0x00, 0x7F, 0x22, 0x00, 0x07};
  if (HAL_I2C_Master_Transmit(hi2c, OLED_ADDR, seq, sizeof(seq), 200) != HAL_OK) return false;
  return OLED_WriteData(hi2c, oled_buf, (uint16_t)sizeof(oled_buf));
}

/* ---- format helpers ---- */
void format_temp_cf(char *buf, float tc)
{
  int ci = (int)tc;
  int cf = (int)((tc - (float)ci) * 10.0f);
  if (cf < 0) cf = -cf;

  float tf = tc * 9.0f / 5.0f + 32.0f;
  int fi = (int)tf;
  int ff = (int)((tf - (float)fi) * 10.0f);
  if (ff < 0) ff = -ff;

  int idx = 0;
  buf[idx++] = 'T';
  buf[idx++] = ':';
  buf[idx++] = ' ';
  buf[idx++] = (ci / 10) + '0';
  buf[idx++] = (ci % 10) + '0';
  buf[idx++] = '.';
  buf[idx++] = cf + '0';
  buf[idx++] = 'C';
  buf[idx++] = ' ';
  buf[idx++] = (fi / 10) + '0';
  buf[idx++] = (fi % 10) + '0';
  buf[idx++] = '.';
  buf[idx++] = ff + '0';
  buf[idx++] = 'F';
  buf[idx] = '\0';
}

void format_rh(char *buf, float rh)
{
  int rhi = (int)rh;
  int rhf = (int)((rh - (float)rhi) * 10.0f);
  if (rhf < 0) rhf = -rhf;

  buf[0]  = 'R';
  buf[1]  = 'H';
  buf[2]  = ':';
  buf[3]  = ' ';
  buf[4]  = (rhi / 10) + '0';
  buf[5]  = (rhi % 10) + '0';
  buf[6]  = '.';
  buf[7]  = rhf + '0';
  buf[8]  = ' ';
  buf[9]  = '%';
  buf[10] = '\0';
}

void format_setpoint(char *buf, int c)
{
  buf[0] = 'T';
  buf[1] = ':';
  buf[2] = (c / 10) + '0';
  buf[3] = (c % 10) + '0';
  buf[4] = 'C';
  buf[5] = '\0';
}
