#include "main.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "I2C.h"

#include "stm32f3xx_hal.h"

#include <string.h>

void SystemClock_Config(void);

/* ---- app message ---- */
typedef struct {
  float t_c;
  float rh;
  uint8_t ok;
} sensor_msg_t;

/* ---- UI mode ---- */
typedef enum {
  UI_MENU = 0,     // main menu screen
  UI_VIEW,         // view temperature/humidity screen
  UI_SET_TEMP,     // change setpoint screen
} ui_mode_t;

typedef enum {
  EVT_NONE = 0,
  EVT_KNOB_DELTA,
  EVT_CONFIRM,
  EVT_BACK,
} ui_evt_type_t;

typedef struct {
  ui_evt_type_t type;
  int16_t delta;   // used for knob delta (e.g., +1, -1, +4...)
} ui_event_t;

typedef enum {
  MENU_VIEW = 0,
  MENU_SET,
  MENU_COUNT
} menu_item_t;

/* ---- RTOS objects ---- */
static QueueHandle_t sensorQueue;
static QueueHandle_t uiEventQueue;
static SemaphoreHandle_t i2cMutex;

/* ---- task prototypes ---- */
static void SensorTask(void *argument);
static void InputTask(void *argument);
static void UiTask(void *argument);

int main(void){
  HAL_Init();
  SystemClock_Config();

  /* Init peripherals BEFORE starting scheduler */
  MX_UI_GPIO_Init();
  MX_I2C1_Init();

  /* Create mutex + queue */
  i2cMutex = xSemaphoreCreateMutex();
  configASSERT(i2cMutex != NULL);

  sensorQueue = xQueueCreate(1, sizeof(sensor_msg_t)); /* length 1 = "latest sample" */
  uiEventQueue = xQueueCreate(8, sizeof(ui_event_t));
  configASSERT(sensorQueue != NULL);
  configASSERT(uiEventQueue != NULL);

  /* Create tasks */
  BaseType_t ok1 = xTaskCreate(
    SensorTask,
    "SensorTask",
    256,
    NULL,
    tskIDLE_PRIORITY + 2,
    NULL
  );

  BaseType_t ok3 = xTaskCreate(
      InputTask,
      "InputTask",
      256,
      NULL,
      tskIDLE_PRIORITY + 3,
      NULL
    );

  BaseType_t ok4 = xTaskCreate(
      UiTask,
      "UiTask",
      512,
      NULL,
      tskIDLE_PRIORITY + 1,
      NULL
    );

  configASSERT(ok1 == pdPASS);
  configASSERT(ok3 == pdPASS);
  configASSERT(ok4 == pdPASS);

  /* Start the scheduler */
  vTaskStartScheduler();

  /* Should never reach here */
  while (1) { }
}

/* ---- Sensor task ---- */
static void SensorTask(void *argument){
  (void)argument;
  sensor_msg_t msg;

  for (;;)
  {
    msg.t_c = 0.0f;
    msg.rh  = 0.0f;
    msg.ok  = 0;

    xSemaphoreTake(i2cMutex, portMAX_DELAY);
    msg.ok = HDC3022_ReadTempHum(&hi2c1, &msg.t_c, &msg.rh) ? 1 : 0;
    xSemaphoreGive(i2cMutex);

    /* Put newest sample; queue length 1 so we overwrite old */
    xQueueOverwrite(sensorQueue, &msg);

    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

/* ---- Input task ---- */
static void InputTask(void *argument)
{
    int last_confirm = 1;
    int last_back    = 1;
    int last_psh     = 1;

    for (;;)
    {
        int d = read_knob_delta();
        if (d != 0) {
            ui_event_t e = {.type = EVT_KNOB_DELTA, .delta = d};
            xQueueSend(uiEventQueue, &e, 0);
        }

        int c = btn_confirm();
        if (last_confirm == 1 && c == 0) {
            ui_event_t e = {.type = EVT_CONFIRM};
            xQueueSend(uiEventQueue, &e, 0);
        }
        last_confirm = c;

        int b = btn_back();
        if (last_back == 1 && b == 0) {
            ui_event_t e = {.type = EVT_BACK};
            xQueueSend(uiEventQueue, &e, 0);
        }
        last_back = b;

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}


/* ---- UITask ---- */
static void UiTask(void *argument)
{
    (void)argument;

    ui_mode_t mode = UI_MENU;
    int menu_idx = 0;

    sensor_msg_t s = {0};
    sensor_msg_t latest = {0};

    int setpoint_c = 22;
    int editing_c  = setpoint_c;

    xSemaphoreTake(i2cMutex, portMAX_DELAY);
    OLED_Init(&hi2c1);
    OLED_Clear(&hi2c1);
    xSemaphoreGive(i2cMutex);

    for (;;)
    {
        ui_event_t e;
        BaseType_t gotEvt = xQueueReceive(uiEventQueue, &e, pdMS_TO_TICKS(100));

        /* Always fetch latest sensor value (non-blocking) */
        while (xQueueReceive(sensorQueue, &latest, 0) == pdPASS) {
            s = latest;
        }

        /* ---------- STATE MACHINE ---------- */
        if (gotEvt == pdPASS) {

            /* ---- MAIN MENU ---- */
            if (mode == UI_MENU) {
                if (e.type == EVT_KNOB_DELTA) {
                    menu_idx += (e.delta > 0) ? 1 : -1;
                    if (menu_idx < 0) menu_idx = 0;
                    if (menu_idx > 1) menu_idx = 1;
                }
                else if (e.type == EVT_CONFIRM) {
                    if (menu_idx == 0) mode = UI_VIEW;
                    else               { mode = UI_SET_TEMP; editing_c = setpoint_c; }
                }
            }

            /* ---- VIEW SENSOR PAGE ---- */
            else if (mode == UI_VIEW) {
                if (e.type == EVT_BACK || e.type == EVT_CONFIRM) {
                    mode = UI_MENU;
                }
            }

            /* ---- CHANGE SETPOINT PAGE ---- */
            else if (mode == UI_SET_TEMP) {
                if (e.type == EVT_KNOB_DELTA) {
                    editing_c += e.delta;
                    if (editing_c < 10) editing_c = 10;
                    if (editing_c > 35) editing_c = 35;
                }
                else if (e.type == EVT_CONFIRM) {
                    setpoint_c = editing_c;   /* save */
                    mode = UI_MENU;
                }
                else if (e.type == EVT_BACK) {
                    mode = UI_MENU;           /* discard */
                }
            }
        }

        /* ---------- RENDER ---------- */
        xSemaphoreTake(i2cMutex, portMAX_DELAY);
        OLED_BufClear();

        if (mode == UI_MENU) {
            OLED_DrawString(0, 0, "MAIN MENU");
            OLED_DrawString(0, 16, menu_idx == 0 ? "> View Temperature" : "  View Temperature");
            OLED_DrawString(0, 32, menu_idx == 1 ? "> Change Temperature" : "  Change Temperature");
            //OLED_DrawString(0, 56, "OK=Select");

        }
        else if (mode == UI_VIEW) {
            char line1[24];
            char line2[24];
            char target[24];
            char sp[12];

            OLED_DrawString(0, 0, "VIEW");

            if (s.ok) {
                format_temp_cf(line1, s.t_c);
                format_rh(line2, s.rh);
            } else {
                strcpy(line1, "SENSOR FAIL");
                strcpy(line2, "");
            }

            format_setpoint(sp, setpoint_c);   // "T:22C"
            strcpy(target, "Target ");
            strcat(target, sp);                // "Target T:22C"

            OLED_DrawString(0, 16, line1);
            OLED_DrawString(0, 32, line2);
            OLED_DrawString(0, 48, target);
        }
        else if (mode == UI_SET_TEMP) {
            char sp[12];
            char target[24];

            format_setpoint(sp, editing_c);   // "T:22C"
            strcpy(target, "Target ");
            strcat(target, sp);               // "Target T:22C"

            OLED_DrawString(0, 0, "CHANGE TEMP");
            OLED_DrawString(0, 24, target);
        }

        OLED_Update(&hi2c1);
        xSemaphoreGive(i2cMutex);
    }
}


void SystemClock_Config(void){
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

void Error_Handler(void){
  __disable_irq();
  while (1) { }
}

