#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "main.h"
#include "main2.h"
#include "lcd.h"
#include "user_i2c.h"

#include "EngTrModel.h"

#define SERVO_TIMER_PSC         63U     /* 64 MHz / (63 + 1) = 1 MHz */
#define SERVO_TIMER_ARR         19999U  /* 20 ms period = 50 Hz */
#define SERVO_MIN_US            1000U
#define SERVO_NEUTRAL_US        1500U
#define SERVO_MAX_US            2275U

#define SERVO2_MIN_US           700U
#define SERVO2_NEUTRAL_US       1500U
#define SERVO2_MAX_US           2000U

#define VEH_SPEED_MAX           120U
#define VEH_SPEED_GAIN_PCT      250U

#define RX_BUF_SIZE             32U

/* FreeRTOS task handles used for strict task chaining */
static TaskHandle_t xInputTaskHandle = NULL;
static TaskHandle_t xControlTaskHandle = NULL;
static TaskHandle_t xOutputTaskHandle = NULL;

/* Shared dividers for slow human-facing outputs */
static volatile uint8_t g_lcd_divider = 0U;
static volatile uint8_t g_uart_divider = 0U;

/* Shared data between tasks */
static volatile uint32_t g_throttle_pct = 0U;
static volatile uint32_t g_engine_rpm = 0U;
static volatile uint32_t g_vehicle_speed = 0U;
static volatile uint32_t g_gear = 0U;
static volatile uint32_t g_brake_torque = 0U;

/* --- Variables de Control de Estado (Dashboard Override) --- */
static volatile uint8_t  g_control_mode = 0U;          /* 0 = Manual, 1 = Remoto */
static volatile uint32_t g_dashboard_throttle_pct = 0U; 
static volatile uint32_t g_dashboard_brake = 0U;        
static uint32_t          g_current_physical_pct = 0U;  /* Lectura en tiempo real */
static uint32_t          g_locked_pot_pct = 0U;        /* Foto de posición bloqueada */

/* Buffer de recepción para comandos USART1 */
static char    g_rx_buffer[RX_BUF_SIZE];
static uint8_t g_rx_index = 0U;

/* --- Hardware init functions --- */
static void Inputs_Init(void)
{
    RCC->APB2ENR |= (1U << 2U); /* GPIOA */
    RCC->APB2ENR |= (1U << 4U); /* GPIOC */

    /* PA1 analog input */
    GPIOA->CRL &= ~(0xFU << 4U);

    /* PC13 input pull-up */
    GPIOC->CRH &= ~(0xFU << 20U);
    GPIOC->CRH |=  (0x8U << 20U);
    GPIOC->BSRR = (1U << 13U);
}

static uint8_t BrakeButton_IsPressed(void)
{
    return ((GPIOC->IDR & (1U << 13U)) == 0U);
}

static void ADC1_LocalInit(void)
{
    RCC->APB2ENR |= (1U << 9U);

    ADC1->SQR1 &= ~(0xFUL << 20U);
    ADC1->SQR3 &= ~(0x1FUL << 0U);
    ADC1->SQR3 |=  (0x1UL << 0U);
    ADC1->SMPR2 &= ~(0x7UL << 3U);
    ADC1->SMPR2 |=  (0x7UL << 3U);

    ADC1->CR2 &= ~(1U << 11U); 
    ADC1->CR2 |= (1U << 0U);   

    for(volatile int i = 0; i < 10000; i++);

    ADC1->CR2 |= (1U << 3U);
    while(ADC1->CR2 & (1U << 3U));

    ADC1->CR2 |= (1U << 2U);
    while(ADC1->CR2 & (1U << 2U));
}

static uint32_t ADC1_ReadRaw(void)
{
    ADC1->CR2 |= (1U << 0U);

    for(volatile uint32_t timeout = 0U; timeout < 200000U; timeout++)
    {
        if(ADC1->SR & (1U << 1U))
        {
            return ADC1->DR & 0x0FFFU;
        }
    }
    return 0U;
}

static uint32_t ToPercentFromAdc(uint32_t adc)
{
    if(adc > 4095U) adc = 4095U;
    return (adc * 100U) / 4095U;
}

static void ServoOutputs_Init(void)
{
    RCC->APB2ENR |= (1U << 2U); 
    RCC->APB2ENR |= (1U << 3U); 
    RCC->APB1ENR |= (1U << 0U); 
    RCC->APB1ENR |= (1U << 1U); 

    GPIOA->CRL &= ~(0xFU << 0U);
    GPIOA->CRL |=  (0xBU << 0U);

    TIM2->CR1 = 0U;
    TIM2->PSC = SERVO_TIMER_PSC;
    TIM2->ARR = SERVO_TIMER_ARR;
    TIM2->CNT = 0U;
    TIM2->CCR1 = SERVO_NEUTRAL_US;
    TIM2->CCMR1 &= ~((0xFFU << 0U));
    TIM2->CCMR1 |=  ((0x6U << 4U) | (1U << 3U));
    TIM2->CCER |= (1U << 0U);
    TIM2->CR1 |= (1U << 7U);
    TIM2->EGR = 1U;
    TIM2->CR1 |= (1U << 0U);

    GPIOB->CRL &= ~(0xFU << 0U);
    GPIOB->CRL |=  (0xBU << 0U);

    TIM3->CR1 = 0U;
    TIM3->PSC = SERVO_TIMER_PSC;
    TIM3->ARR = SERVO_TIMER_ARR;
    TIM3->CNT = 0U;
    TIM3->CCR3 = SERVO2_NEUTRAL_US;
    TIM3->CCMR2 &= ~((0xFFU << 0U));
    TIM3->CCMR2 |=  ((0x6U << 4U) | (1U << 3U));
    TIM3->CCER |= (1U << 8U);
    TIM3->CR1 |= (1U << 7U);
    TIM3->EGR = 1U;
    TIM3->CR1 |= (1U << 0U);
}

static void FillSpaces(char *line, uint32_t length)
{
    for(uint32_t i = 0U; i < length; i++) line[i] = ' ';
}

static void BuildLcdLine1(char *line, uint32_t throttle_pct, uint32_t gear)
{
    FillSpaces(line, 16U);
    line[16] = '\0';
    line[0] = 'T'; line[1] = 'H'; line[2] = ':';
    line[6] = ' '; line[7] = 'G'; line[8] = ':';
    line[10] = ' '; line[11] = 'V'; line[12] = ':';
    line[3] = (char)('0' + ((throttle_pct / 100U) % 10U));
    line[4] = (char)('0' + ((throttle_pct / 10U) % 10U));
    line[5] = (char)('0' + (throttle_pct % 10U));
    line[9] = (char)('0' + (gear % 10U));
    line[13] = (char)('0' + ((g_vehicle_speed / 100U) % 10U));
    line[14] = (char)('0' + ((g_vehicle_speed / 10U) % 10U));
    line[15] = (char)('0' + (g_vehicle_speed % 10U));
}

static void BuildLcdLine2(char *line, uint32_t engine_rpm)
{
    FillSpaces(line, 16U);
    line[16] = '\0';
    if(engine_rpm > 99999U) engine_rpm = 99999U;
    line[0] = 'E'; line[1] = 'N'; line[2] = 'G'; line[3] = ':';
    line[4] = (char)('0' + ((engine_rpm / 10000U) % 10U));
    line[5] = (char)('0' + ((engine_rpm / 1000U) % 10U));
    line[6] = (char)('0' + ((engine_rpm / 100U) % 10U));
    line[7] = (char)('0' + ((engine_rpm / 10U) % 10U));
    line[8] = (char)('0' + (engine_rpm % 10U));
}

static void ServoSetPulse1(uint32_t pulse_us)
{
    if(pulse_us < SERVO_NEUTRAL_US) pulse_us = SERVO_NEUTRAL_US;
    if(pulse_us > SERVO_MAX_US) pulse_us = SERVO_MAX_US;
    TIM2->CCR1 = pulse_us;
}

static void ServoSetPulse2(uint32_t pulse_us)
{
    if(pulse_us < SERVO2_MIN_US) pulse_us = SERVO2_MIN_US;
    if(pulse_us > SERVO2_MAX_US) pulse_us = SERVO2_MAX_US;
    TIM3->CCR3 = pulse_us;
}

static uint32_t VehicleSpeedToPercent(uint32_t vehicle_speed)
{
    uint32_t speed_pct;
    if(vehicle_speed > VEH_SPEED_MAX) vehicle_speed = VEH_SPEED_MAX;
    speed_pct = (vehicle_speed * 100U) / VEH_SPEED_MAX;
    speed_pct = (speed_pct * VEH_SPEED_GAIN_PCT) / 100U;
    if(speed_pct > 100U) speed_pct = 100U;
    return speed_pct;
}

static uint32_t Servo1PulseFromVehicleSpeed(uint32_t vehicle_speed)
{
    uint32_t speed_pct = VehicleSpeedToPercent(vehicle_speed);
    return SERVO_NEUTRAL_US + ((speed_pct * (SERVO_MAX_US - SERVO_NEUTRAL_US)) / 100U);
}

static uint32_t Servo2PulseFromVehicleSpeed(uint32_t vehicle_speed)
{
    uint32_t speed_pct = VehicleSpeedToPercent(vehicle_speed);
    return SERVO2_NEUTRAL_US - ((speed_pct * (SERVO2_NEUTRAL_US - SERVO2_MIN_US)) / 100U);
}

/* --- Parseador de comandos enviados por el ESP8266 --- */
static void Parse_ESP_Command(const char *str)
{
    uint32_t val = 0U;
    uint8_t i = 2U;

    while(str[i] >= '0' && str[i] <= '9')
    {
        val = (val * 10U) + (uint32_t)(str[i] - '0');
        i++;
    }

    if(str[0] == 'A' && str[1] == ':')
    {
        g_dashboard_throttle_pct = val;
        /* Tomar "foto" del potenciómetro si venimos de modo manual */
        if(g_control_mode == 0U) {
            g_locked_pot_pct = g_current_physical_pct; 
        }
        g_control_mode = 1U; 
    }
    else if(str[0] == 'B' && str[1] == ':')
    {
        if(val == 1U)
        {
            g_dashboard_brake = 4500U;
        }
        else
        {
            g_dashboard_brake = 0U;
        }

        if(g_control_mode == 0U) {
            g_locked_pot_pct = g_current_physical_pct; 
        }
        g_control_mode = 1U; 
    }
}

/* --- Manejador Automático de Interrupciones del USART1 --- */
void USART1_IRQHandler(void)
{
    /* Si la interrupción fue porque llegó un dato nuevo (RXNE) */
    if(USART1->SR & (1U << 5U))
    {
        char c = (char)(USART1->DR & 0xFFU);

        if(c != '\r') 
        {
            if(c == '\n')
            {
                g_rx_buffer[g_rx_index] = '\0';
                if(g_rx_index >= 2U)
                {
                    Parse_ESP_Command(g_rx_buffer);
                }
                g_rx_index = 0U;
            }
            else
            {
                if(g_rx_index < (RX_BUF_SIZE - 1U)) g_rx_buffer[g_rx_index++] = c;
                else g_rx_index = 0U; 
            }
        }
    }

    /* Si ocurrió un error de Overrun, limpiarlo leyendo el registro de datos */
    if(USART1->SR & (1U << 3U))
    {
        volatile uint32_t dummy = USART1->DR;
        (void)dummy;
    }
}

/* --- Combined Task: Sensing + Control (runs every 40 ms) --- */
static void Task_Input_40ms(void)
{
    uint32_t adc_raw = ADC1_ReadRaw();
    g_current_physical_pct = ToPercentFromAdc(adc_raw);

    /* 1. Evaluar si el usuario movió el potenciómetro físico para recuperar control */
    if(g_control_mode == 1U)
    {
        int32_t delta = (int32_t)g_current_physical_pct - (int32_t)g_locked_pot_pct;
        if(delta < 0) delta = -delta;

        /* Si el humano mueve la perilla más de 6% desde donde se bloqueó, aborta remoto */
        if(delta > 6)
        {
            g_control_mode = 0U; 
        }
    }

    /* 2. Evaluar Prioridad del Botón de Freno Físico */
    if(BrakeButton_IsPressed())
    {
        g_control_mode = 0U; 
        EngTrModel_U.Throttle = 1.5;
        EngTrModel_U.BrakeTorque = 4500.0;
        g_brake_torque = 4500U;
        g_throttle_pct = 0U;
    }
    else
    {
        /* 3. Inyección de datos según el Modo */
        if(g_control_mode == 0U)
        {
            /* MANUAL */
            g_throttle_pct = g_current_physical_pct;
            EngTrModel_U.Throttle = 1.5 + ((double)g_throttle_pct * 98.5 / 100.0);
            EngTrModel_U.BrakeTorque = 0.0;
            g_brake_torque = 0U;
        }
        else
        {
            /* REMOTO */
            g_throttle_pct = g_dashboard_throttle_pct;
            EngTrModel_U.Throttle = 1.5 + ((double)g_throttle_pct * 98.5 / 100.0);
            
            if(g_dashboard_brake > 0U)
            {
                EngTrModel_U.BrakeTorque = (double)g_dashboard_brake;
                g_brake_torque = g_dashboard_brake;
            }
            else
            {
                EngTrModel_U.BrakeTorque = 0.0;
                g_brake_torque = 0U;
            }
        }
    }
}

static void Task_Control_40ms(void)
{
    EngTrModel_step();

    g_engine_rpm = (uint32_t)EngTrModel_Y.EngineSpeed;
    g_vehicle_speed = (uint32_t)EngTrModel_Y.VehicleSpeed;
    g_gear = (uint32_t)EngTrModel_Y.Gear;

    if(g_engine_rpm > 99999U) g_engine_rpm = 99999U;
    if(g_gear > 9U) g_gear = 9U;

    ServoSetPulse1(Servo1PulseFromVehicleSpeed(g_vehicle_speed));
    ServoSetPulse2(Servo2PulseFromVehicleSpeed(g_vehicle_speed));
}

static void Task_Output_40ms(void)
{
    g_lcd_divider++;
    if(g_lcd_divider >= 10U)
    {
        g_lcd_divider = 0U;
        char line1[17];
        char line2[17];
        BuildLcdLine1(line1, g_throttle_pct, g_gear);
        BuildLcdLine2(line2, g_engine_rpm);
        LCD_Clear();
        LCD_Print(line1, line2);
    }

    g_uart_divider++;
    if(g_uart_divider >= 5U)
    {
        g_uart_divider = 0U;
        USART1_print("ENG="); USART1_printNumber(g_engine_rpm);
        USART1_print(" VEH="); USART1_printNumber(g_vehicle_speed);
        USART1_print(" G="); USART1_printNumber(g_gear);
        USART1_print(" TH="); USART1_printNumber(g_throttle_pct);
        USART1_print(" BR="); USART1_printNumber(g_brake_torque);
        USART1_print("\r\n");
    }
}

void AppHardware_Init(void)
{
    Inputs_Init();
    ADC1_LocalInit();
    GPIOA_init();
    USART1_Init();
    ServoOutputs_Init();
    USER_I2C1_Init();
    LCD_Init();
    LCD_Clear();

    EngTrModel_initialize();
    g_lcd_divider = 0U;
    g_uart_divider = 0U;

    /* Inicializar variables para arrancar limpiamente en modo manual */
    g_current_physical_pct = ToPercentFromAdc(ADC1_ReadRaw());
    g_locked_pot_pct = g_current_physical_pct;
    g_control_mode = 0U;
    g_dashboard_throttle_pct = 0U;
    g_dashboard_brake = 0U;
    g_brake_torque = 0U;
}

static void InputTask_Entry(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(40U);

    (void)pvParameters;

    for(;;)
    {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        Task_Input_40ms();
        xTaskNotifyGive(xControlTaskHandle);
    }
}

static void ControlTask_Entry(void *pvParameters)
{
    (void)pvParameters;

    for(;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        Task_Control_40ms();
        xTaskNotifyGive(xOutputTaskHandle);
    }
}

static void OutputTask_Entry(void *pvParameters)
{
    (void)pvParameters;

    for(;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        Task_Output_40ms();
    }
}

BaseType_t AppTasks_Create(void)
{
    BaseType_t status;

    status = xTaskCreate(OutputTask_Entry, "Output40", 384U, NULL, tskIDLE_PRIORITY + 2U, &xOutputTaskHandle);
    if(status != pdPASS)
    {
        return pdFAIL;
    }

    status = xTaskCreate(ControlTask_Entry, "Control40", 512U, NULL, tskIDLE_PRIORITY + 2U, &xControlTaskHandle);
    if(status != pdPASS)
    {
        return pdFAIL;
    }

    status = xTaskCreate(InputTask_Entry, "Input40", 256U, NULL, tskIDLE_PRIORITY + 2U, &xInputTaskHandle);
    if(status != pdPASS)
    {
        return pdFAIL;
    }

    return pdPASS;
}