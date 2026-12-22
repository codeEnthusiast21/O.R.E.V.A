/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c2;

/* USER CODE BEGIN PV */
volatile uint8_t oled_found = 0;
volatile uint8_t oled_address = 0;
volatile uint32_t i2c_error = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#define OLED_ADDR (0x3C << 1)

#define OLED_WIDTH  128
#define OLED_HEIGHT 64

uint8_t OLED_Buffer[OLED_WIDTH * OLED_HEIGHT / 8];

// Send a command to OLED
void OLED_Command(uint8_t cmd)
{
    uint8_t data[2] = {0x00, cmd};

    HAL_I2C_Master_Transmit(&hi2c2, OLED_ADDR,
                            data, 2, HAL_MAX_DELAY);
}

// Send OLED data
void OLED_Data(uint8_t *data, uint16_t size)
{
    uint8_t buffer[129];

    buffer[0] = 0x40;

    for(uint16_t i = 0; i < size; i++)
        buffer[i + 1] = data[i];

    HAL_I2C_Master_Transmit(&hi2c2, OLED_ADDR,
                            buffer, size + 1, HAL_MAX_DELAY);
}

// Initialize OLED
void OLED_Init(void)
{
    HAL_Delay(100);

    OLED_Command(0xAE); // Display OFF

    OLED_Command(0x20);
    OLED_Command(0x00); // Horizontal addressing

    OLED_Command(0xB0);
    OLED_Command(0xC8);

    OLED_Command(0x00);
    OLED_Command(0x10);

    OLED_Command(0x40);

    OLED_Command(0x81);
    OLED_Command(0x7F);

    OLED_Command(0xA1);
    OLED_Command(0xA6);

    OLED_Command(0xA8);
    OLED_Command(0x3F);

    OLED_Command(0xA4);

    OLED_Command(0xD3);
    OLED_Command(0x00);

    OLED_Command(0xD5);
    OLED_Command(0x80);

    OLED_Command(0xD9);
    OLED_Command(0xF1);

    OLED_Command(0xDA);
    OLED_Command(0x12);

    OLED_Command(0xDB);
    OLED_Command(0x40);

    OLED_Command(0x8D);
    OLED_Command(0x14); // Charge pump

    OLED_Command(0xAF); // Display ON
}

// Clear framebuffer
void OLED_Clear(void)
{
    for(int i = 0; i < sizeof(OLED_Buffer); i++)
        OLED_Buffer[i] = 0;
}

// Draw pixel
void OLED_DrawPixel(uint8_t x, uint8_t y)
{
    if(x >= OLED_WIDTH || y >= OLED_HEIGHT)
        return;

    OLED_Buffer[x + (y / 8) * OLED_WIDTH] |= (1 << (y % 8));
}

// 5x7 font for required characters
const uint8_t Font[][5] =
{
    // A
    {0x7E, 0x11, 0x11, 0x11, 0x7E},

    // B
    {0x7F, 0x49, 0x49, 0x49, 0x36},

    // H
    {0x7F, 0x08, 0x08, 0x08, 0x7F},

    // I
    {0x00, 0x41, 0x7F, 0x41, 0x00},

    // N
    {0x7F, 0x02, 0x04, 0x08, 0x7F},

    // V
    {0x1F, 0x20, 0x40, 0x20, 0x1F}
};

// Draw character
void OLED_DrawChar(uint8_t x, uint8_t y, char c, uint8_t scale)
{
    uint8_t index;

    switch(c)
    {
        case 'A': index = 0; break;
        case 'B': index = 1; break;
        case 'H': index = 2; break;
        case 'I': index = 3; break;
        case 'N': index = 4; break;
        case 'V': index = 5; break;
        default: return;
    }

    for(int col = 0; col < 5; col++)
    {
        for(int row = 0; row < 7; row++)
        {
            if(Font[index][col] & (1 << row))
            {
                for(int dx = 0; dx < scale; dx++)
                {
                    for(int dy = 0; dy < scale; dy++)
                    {
                        OLED_DrawPixel(
                            x + col * scale + dx,
                            y + row * scale + dy
                        );
                    }
                }
            }
        }
    }
}

// Send framebuffer to OLED
void OLED_Update(void)
{
    for(int page = 0; page < 8; page++)
    {
        OLED_Command(0xB0 + page);
        OLED_Command(0x00);
        OLED_Command(0x10);

        OLED_Data(&OLED_Buffer[page * 128], 128);
    }
}

// Display name
void OLED_ShowName(void)
{
    OLED_Clear();

    char name[] = "ABHINAV";

    uint8_t scale = 2;

    // 7 characters, 12 pixels per character
    uint8_t text_width = 7 * 12;

    uint8_t start_x = (128 - text_width) / 2;
    uint8_t start_y = (64 - 14) / 2;

    for(int i = 0; name[i] != '\0'; i++)
    {
        OLED_DrawChar(start_x + i * 12,
                      start_y,
                      name[i],
                      scale);
    }

    OLED_Update();
}

/* USER CODE END 0 */
/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  /* USER CODE BEGIN 2 */

  for (uint8_t addr = 0x08; addr <= 0x77; addr++)
  {
      if (HAL_I2C_IsDeviceReady(&hi2c2,
                                addr << 1,
                                3,
                                100) == HAL_OK)
      {
          oled_found = 1;
          oled_address = addr;
          break;
      }
  }

  i2c_error = HAL_I2C_GetError(&hi2c2);

  OLED_Init();

  HAL_Delay(100);

  OLED_ShowName();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x10707DBC;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
