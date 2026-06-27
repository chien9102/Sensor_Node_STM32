/**
  * NODE 2: MQ2 GAS SENSOR + PMS DUST SENSOR + FAN CONTROL
  *
  * Features:
  * - Read gas concentration from MQ-2 sensor
  * - Read PM1.0 / PM2.5 / PM10 from PMS sensor
  * - Control fan before sampling
  * - Send data via LoRa SX1278
  *
  * LoRa Payload Format:
  * "2,<GAS_PPM>,<PM1>,<PM2.5>,<PM10>"
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// --- Cáº¤U HÃŒNH CHO Cáº¢M BIáº¾N MQ-2 GAS ---
#define ADC_MAX         4095.0f
#define VCC_VOLT        3.3f    // Giá»¯ nguyÃªn (ADC ref)
#define VCC_SENSOR      5.0f    // ThÃªm má»›i: nguá»“n cáº¥p cho MQ-2
#define R15_KOHM        5.6f    // ThÃªm má»›i: R15 trÃªn máº¡ch
#define R16_KOHM        10.0f   // ThÃªm má»›i: R16 trÃªn máº¡ch (RL thá»±c táº¿)
// --- Cáº¤U HÃŒNH Cáº¢M BIáº¾N Bá»¤I ---
#define PMS_BAUD        9600U

// --- Cáº¤U HÃŒNH LORA REGISTER ---
#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_PA_CONFIG            0x09
#define REG_FIFO_ADDR_PTR        0x0D
#define REG_FIFO_TX_BASE_ADDR    0x0E
#define REG_IRQ_FLAGS            0x12
#define REG_MODEM_CONFIG_1       0x1D
#define REG_MODEM_CONFIG_2       0x1E
#define REG_PAYLOAD_LENGTH       0x22
#define REG_MODEM_CONFIG_3       0x26
#define REG_VERSION              0x42

#define MODE_LONG_RANGE_MODE     0x80
#define MODE_SLEEP               0x00
#define MODE_STDBY               0x01
#define MODE_TX                  0x03
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart2;
RTC_HandleTypeDef hrtc;
/* USER CODE BEGIN PV */
// --- BIáº¾N TÃNH TOÃN GAS MQ-2 ---
float R0 = 10.0f;          // Sáº½ Ä‘Æ°á»£c calibrate láº¡i khi khá»Ÿi Ä‘á»™ng
const float b  = 1.614f;   // Há»‡ sá»‘ LPG curve MQ-2 Fig.3
const float m  = -0.544f;  // Há»‡ sá»‘ LPG curve MQ-2 Fig.3

volatile uint16_t adc_raw = 0;
volatile float vout = 0;
volatile float RS_RO = 0;
volatile float gas_ppm = 0;

// --- BIáº¾N Cáº¢M BIáº¾N Bá»¤I ---
volatile uint16_t pm1_atm=0, pm25_atm=0, pm10_atm=0;

// Buffer gá»­i tin
char tx_buffer[100]; // TÄƒng kÃ­ch thÆ°á»›c buffer Ä‘á»ƒ chá»©a Ä‘á»§ dá»¯ liá»‡u
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART2_UART_Init(void);

/* USER CODE BEGIN PFP */
// --- HÃ€M Äá»ŒC Cáº¢M BIáº¾N Bá»¤I (PMS) ---
// Tráº£ vá» 1 náº¿u Ä‘á»c thÃ nh cÃ´ng, 0 náº¿u tháº¥t báº¡i
static uint8_t PMS_Read(uint16_t timeout) {
    uint8_t d[32], b;
    uint32_t t = HAL_GetTick();

    // XÃ³a buffer DMA hoáº·c ngáº¯t cÅ© náº¿u cÃ³ (Ä‘áº£m báº£o sáº¡ch sáº½ - optional)
    __HAL_UART_FLUSH_DRREGISTER(&huart2);

    while((HAL_GetTick() - t) < timeout) {
        // TÃ¬m header 0x42
        if(HAL_UART_Receive(&huart2, &b, 1, 50) != HAL_OK || b != 0x42) continue;
        // TÃ¬m header 0x4D
        if(HAL_UART_Receive(&huart2, &b, 1, 50) != HAL_OK || b != 0x4D) continue;

        d[0] = 0x42; d[1] = 0x4D;
        // Äá»c 30 byte cÃ²n láº¡i
        if(HAL_UART_Receive(&huart2, d + 2, 30, 200) != HAL_OK) return 0;

        // TÃ­nh checksum
        uint16_t sum = 0;
        uint16_t check = (d[30] << 8) | d[31];
        for(int i = 0; i < 30; i++) sum += d[i];

        if(sum != check) return 0; // Checksum sai

        // Láº¥y dá»¯ liá»‡u (Chá»‰ láº¥y loáº¡i ATM - Atmospheric environment)
        // Cáº¥u trÃºc khung: Byte 10,11 lÃ  PM1.0(ATM); Byte 12,13 lÃ  PM2.5(ATM); Byte 14,15 lÃ  PM10(ATM)
        pm1_atm  = (d[10] << 8) | d[11];
        pm25_atm = (d[12] << 8) | d[13];
        pm10_atm = (d[14] << 8) | d[15];

        return 1; // Äá»c thÃ nh cÃ´ng
    }
    return 0; // Háº¿t thá»i gian timeout
}

// --- CÃC HÃ€M ÄIá»€U KHIá»‚N LORA ---
void LoRa_Write(uint8_t reg, uint8_t val) {
    uint8_t addr = reg | 0x80;
    HAL_GPIO_WritePin(LORA_NSS_GPIO_Port, LORA_NSS_Pin, 0);
    HAL_SPI_Transmit(&hspi1, &addr, 1, 100);
    HAL_SPI_Transmit(&hspi1, &val, 1, 100);
    HAL_GPIO_WritePin(LORA_NSS_GPIO_Port, LORA_NSS_Pin, 1);
}

uint8_t LoRa_Read(uint8_t reg) {
    uint8_t addr = reg & 0x7F;
    uint8_t val = 0;
    HAL_GPIO_WritePin(LORA_NSS_GPIO_Port, LORA_NSS_Pin, 0);
    HAL_SPI_Transmit(&hspi1, &addr, 1, 100);
    HAL_SPI_Receive(&hspi1, &val, 1, 100);
    HAL_GPIO_WritePin(LORA_NSS_GPIO_Port, LORA_NSS_Pin, 1);
    return val;
}

int LoRa_Init(void) {
    HAL_GPIO_WritePin(LORA_RESET_GPIO_Port, LORA_RESET_Pin, 0); HAL_Delay(10);
    HAL_GPIO_WritePin(LORA_RESET_GPIO_Port, LORA_RESET_Pin, 1); HAL_Delay(10);

    if (LoRa_Read(REG_VERSION) != 0x12) return 0;

    LoRa_Write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_SLEEP);
    LoRa_Write(REG_FRF_MSB, 0x6C); // 433 MHz
    LoRa_Write(REG_FRF_MID, 0x40);
    LoRa_Write(REG_FRF_LSB, 0x00);

    LoRa_Write(REG_PA_CONFIG, 0x8F);

    // Cáº¥u hÃ¬nh Modem
    LoRa_Write(REG_MODEM_CONFIG_1, 0x72);
    LoRa_Write(REG_MODEM_CONFIG_2, 0x74);
    LoRa_Write(REG_MODEM_CONFIG_3, 0x04);

    LoRa_Write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_STDBY);
    return 1;
}

void LoRa_Tx(char *data) {
    uint8_t len = strlen(data);
    LoRa_Write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_STDBY);
    LoRa_Write(REG_FIFO_ADDR_PTR, 0);
    LoRa_Write(REG_FIFO_TX_BASE_ADDR, 0);

    for (int i = 0; i < len; i++) LoRa_Write(REG_FIFO, data[i]);
    LoRa_Write(REG_PAYLOAD_LENGTH, len);

    LoRa_Write(REG_OP_MODE, MODE_LONG_RANGE_MODE | MODE_TX);

    uint32_t t = HAL_GetTick();
    while ((LoRa_Read(REG_IRQ_FLAGS) & 0x08) == 0) {
        if (HAL_GetTick() - t > 1000) break;
    }
    LoRa_Write(REG_IRQ_FLAGS, 0x08);
}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_ADC1_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  // Khá»Ÿi Ä‘á»™ng LoRa
  LoRa_Init();
	// Warm-up MQ-2 tá»‘i thiá»ƒu 30 giÃ¢y
HAL_Delay(30000);

// Calibrate R0 trong khÃ´ng khÃ­ sáº¡ch (trung bÃ¬nh 50 máº«u)
float adc_sum = 0;
for (int i = 0; i < 50; i++) {
    HAL_ADC_Start(&hadc1);
    if(HAL_ADC_PollForConversion(&hadc1, 20) == HAL_OK)
        adc_sum += HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    HAL_Delay(5);
}
float v_clean = (adc_sum / 50.0f) * VCC_VOLT / ADC_MAX;
if (v_clean < 0.01f) v_clean = 0.01f;

// TÃ­nh RS trong khÃ´ng khÃ­ sáº¡ch theo máº¡ch thá»±c táº¿
float RS_clean = (VCC_SENSOR * R16_KOHM / v_clean) - R15_KOHM - R16_KOHM;
if (RS_clean < 0.1f) RS_clean = 0.1f;

// MQ-2: RS/R0 â‰ˆ 9.8 trong khÃ´ng khÃ­ sáº¡ch (datasheet Fig.3)
R0 = RS_clean / 9.8f;
if (R0 < 0.001f) R0 = 0.001f;
  HAL_Delay(500); // Chá» á»•n Ä‘á»‹nh
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    // --- BÆ¯á»šC 0: QUY TRÃŒNH HÃšT GIÃ“ (ÄÆ°á»£c thÃªm vÃ o) ---
    // Báº­t quáº¡t (PB1 = 0) trong 5s
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_Delay(5000);

    // Táº¯t quáº¡t (PB1 = 1)
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);

    // Nghá»‰ 1s trÆ°á»›c khi Ä‘o
    HAL_Delay(1000);


// --- BÆ¯á»šC 1: ÄO Ná»’NG Äá»˜ GAS MQ-2 ---
   // --- BÆ¯á»šC 1: TEST ADC MQ2 TRá»°C TIáº¾P ---

// --- TEST ADC MQ2 ---

HAL_ADC_Start(&hadc1);

if(HAL_ADC_PollForConversion(&hadc1, 20) == HAL_OK)
{
    adc_raw = HAL_ADC_GetValue(&hadc1);
}

HAL_ADC_Stop(&hadc1);

// Äiá»‡n Ã¡p
vout = (adc_raw * 3.3f) / 4095.0f;

// Map tÆ°Æ¡ng Ä‘á»‘i sang ppm
gas_ppm = (vout / 3.3f) * 5000.0f;

    // --- BÆ¯á»šC 2: ÄO Bá»¤I (PMS) ---
    // Cho phÃ©p Ä‘á»c trong tá»‘i Ä‘a 2000ms (2s)
    PMS_Read(2000);

    // --- BÆ¯á»šC 3: Gá»¬I LORA ---
		HAL_Delay(1500); // delay 1.5s Ä‘á»ƒ trÃ¡nh xung Ä‘á»™t khi truyá»n tin vá»›i node 1
    memset(tx_buffer, 0, sizeof(tx_buffer));
sprintf(tx_buffer,
        "1,%.1f,%d,%d,%d",
        gas_ppm,
        pm1_atm,
        pm25_atm,
        pm10_atm);

    LoRa_Tx(tx_buffer);

    // --- BÆ¯á»šC 4: DELAY CHU Ká»² ---100s
    HAL_Delay(30000);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_8; // ChÃº Ã½: KÃªnh 8 thÆ°á»ng lÃ  PB0
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600; // Baudrate chuáº©n cá»§a PMS7003/5003
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE(); // Enable GPIOB

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LORA_NSS_GPIO_Port, LORA_NSS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LORA_RESET_GPIO_Port, LORA_RESET_Pin, GPIO_PIN_RESET);

  /* Cáº¤U HÃŒNH QUáº T: Máº·c Ä‘á»‹nh Táº®T (Má»©c cao) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);

  /*Configure GPIO pin : LORA_NSS_Pin */
  GPIO_InitStruct.Pin = LORA_NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LORA_NSS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LORA_RESET_Pin */
  GPIO_InitStruct.Pin = LORA_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LORA_RESET_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LORA_DIO0_Pin */
  GPIO_InitStruct.Pin = LORA_DIO0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LORA_DIO0_GPIO_Port, &GPIO_InitStruct);

  /* Cáº¤U HÃŒNH CHÃ‚N PB1 LÃ€ OUTPUT CHO QUáº T */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */


