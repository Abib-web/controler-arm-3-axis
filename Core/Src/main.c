/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include <string.h>
#include <stdio.h>
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SERVO_TICK_US 5
#define US_TO_TICKS(us) ((uint16_t)((us) / SERVO_TICK_US))

#define ANGLE_TOL_DEG 7

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
// ---------- TYPES ----------
typedef struct {
    int8_t cmd_base;
    int8_t cmd_a1;
    int8_t cmd_a2;
} Angles_t;

typedef struct {
    uint16_t ccr_base;
    uint16_t ccr_a1;
    uint16_t ccr_a2;
} ArmAnglesCCR_t;

// ---------- CONSTANTES ----------
#define FORCE_THRESHOLD   1020   // ADC value ≈ 1.65V simulée
#define DELAI_BUFFER_MS   20     // timer buffer en fin de superloop
#define BASE_TOLERANCE_DEG 10.0  // fail-operationnel
#define CCR_BASE_CHANNEL   TIM_CHANNEL_1
#define CCR_A1_CHANNEL     TIM_CHANNEL_2
#define CCR_A2_CHANNEL     TIM_CHANNEL_3

// ---------- ETATS ----------
typedef enum {
    MODE_OK = 0,
    MODE_FAIL_SAFE,
    MODE_ERROR,
    MODE_FAIL_OPERATIONNEL
} SystemMode_t;

typedef enum {
	ETAT_LECTURE,
    ETAT_DEPLACEMENT,
    ETAT_ATTENTE_PREHENSION,
    ETAT_RETOUR
} EtatCycle_t;




// ---------- GLOBALS ----------
static SystemMode_t systemMode = MODE_OK;
static EtatCycle_t etat = ETAT_LECTURE;
uint32_t nb_erreurs = 0;

// Positions alternées
double posX[2] = {30, 30};
double posY[2] = {65, -65};
double posZ[2] = {10, 10};
uint8_t pos_index = 0;

uint8_t rx_buf[3];
volatile uint8_t spi_rx_done = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI2_Init(void);
/* USER CODE BEGIN PFP */

Angles_t CoordToAngle(double x, double y, double z);
ArmAnglesCCR_t ArmAnglesCCR_centered(Angles_t a);
HAL_StatusTypeDef position_atteinte(int8_t cmd_base,
                          int8_t cmd_a1,
                          int8_t cmd_a2,
                          int8_t meas_base,
                          int8_t meas_a1,
                          int8_t meas_a2);

void lire_boutons();            // tâches rapides
void lire_spi_si_demande();
void task_deplacement();
void task_prehension();
void task_retour();
void stopAll();
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define DEBOUNCE_DELAY_MS 20

// ---- Paramètres physiques ----
const double L = 75.0;          // longueur des segments (mm)
const uint16_t CCR_MIN = 1000;  // CCR correspondant à -90°
const uint16_t CCR_MAX = 2000;  // CCR correspondant à +90°
const uint16_t CCR_CENTER = (CCR_MIN + CCR_MAX) / 2;
const double CCR_SCALE = (CCR_MAX - CCR_MIN) / 180.0; // µs par degré

uint32_t last_press_PA9  = 0;
uint32_t last_press_PA10 = 0;
uint32_t last_press_PA11 = 0;

volatile uint8_t flag_PA11=0, flag_PA10=0, flag_PA9=0;

Angles_t angles;
volatile uint8_t spi_ready = 0;
volatile uint8_t rx[3];
int8_t x = 0;int8_t y =0;int8_t z = 0;
uint8_t verifie_position=0;
ArmAnglesCCR_t ccr;
int8_t rx_base, rx_a1, rx_a2;
int8_t cmd_base, cmd_a1, cmd_a2;
static uint8_t nouvelle_consigne = 1;
Angles_t angleCmd ;
int8_t meas_base=0;   int8_t meas_a1   = 0;  int8_t meas_a2   = 0;
static uint8_t en_attente_SPI = 0;
static uint8_t demande_prehension_envoyee = 0;
uint16_t adc =0;
volatile uint8_t fail_safe_hold = 0;

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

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
  MX_TIM3_Init();
  MX_ADC1_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);

  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1500);
       __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 1500);
       __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 1500);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

while (1)
	  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
     lire_boutons();

     switch (etat)
     {
         case ETAT_LECTURE:
             lire_spi_si_demande();
             break;

         case ETAT_DEPLACEMENT:
             task_deplacement();
             break;

         case ETAT_ATTENTE_PREHENSION:
             task_prehension();
             break;

         case ETAT_RETOUR:
             task_retour();
             break;
     }


     if (systemMode == MODE_FAIL_SAFE)
     {
    	 // arret immédiat du bras
    	 	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, CCR_CENTER);
    	 	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, CCR_CENTER);
    	 	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, CCR_CENTER);

    	 	// Tant que le bouton est appuyé → bloqué ici
    	 	while (fail_safe_hold == 1)
    	 	    continue;

    	 	// Reprise
    	 	systemMode = MODE_OK;
     }



     //Active le flagPA10
     HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, flag_PA10 ? GPIO_PIN_SET : GPIO_PIN_RESET);

     /* ---------- 8) Timer buffer ---------- */
	  HAL_Delay(DELAI_BUFFER_MS);
	  }
	  /* USER CODE END WHILE */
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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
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

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_10B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_SLAVE;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES_RXONLY;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_HARD_INPUT;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 400;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 4000;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1|LD2_Pin|GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8|GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PA1 LD2_Pin PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|LD2_Pin|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PC8 PC9 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA9 PA10 PA11 */
  GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_13)
    {
    	fail_safe_hold = !fail_safe_hold;
    	systemMode = MODE_FAIL_SAFE;
    }

}



void lire_boutons(){
	uint32_t now = HAL_GetTick();

	/* Pull-up: bouton appuyé => RESET (0) */
	if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_11) == GPIO_PIN_RESET &&
	    (now - last_press_PA11) > DEBOUNCE_DELAY_MS)
	{
	    flag_PA11 = 1;                // évènement sporadique
	    last_press_PA11 = now;
	}
if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_10) == GPIO_PIN_RESET &&
	    (now - last_press_PA10) > DEBOUNCE_DELAY_MS)
	{
	    flag_PA10 ^= 1;
	    last_press_PA10 = now;
	}
if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_RESET &&
	    (now - last_press_PA9) > DEBOUNCE_DELAY_MS)
	{
	    flag_PA9 ^= 1;
	    last_press_PA9 = now;
	}

	/* ---------- 2) Calcul nouvelle consigne (une fois par cycle) ---------- */
	if (nouvelle_consigne)
	{
	    x = posX[pos_index];
	    y = posY[pos_index];
	    z = posZ[pos_index];
	    angleCmd = CoordToAngle(x, y, z);
	    nouvelle_consigne = 0;
	}
	if(flag_PA11){
	 flag_PA11 = 0;
	 en_attente_SPI = 1;
	}



}


void lire_spi_si_demande(void)
{
    if (!en_attente_SPI) return;

    en_attente_SPI = 0;

    // 1️⃣ Autoriser le master AVANT la réception
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);

    // 2️⃣ Attendre réellement les données
    if (HAL_SPI_Receive(&hspi2, rx, 3, HAL_MAX_DELAY) == HAL_OK)
    {
        meas_base = rx[0] - 90;
        meas_a1   = rx[1] - 90;
        meas_a2   = rx[2] - 90;

        spi_ready = 1;

        if (abs(angleCmd.cmd_base - meas_base) > BASE_TOLERANCE_DEG)
            systemMode = MODE_FAIL_OPERATIONNEL;
        else
            systemMode = MODE_OK;

        etat = ETAT_DEPLACEMENT;
    }

    // 3️⃣ Désactiver seulement APRÈS réception
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
}


void task_deplacement(void)
{
    if (!spi_ready) return;

    spi_ready = 0;
    if (systemMode == MODE_FAIL_OPERATIONNEL)
    {
        //int16_t err = (int16_t)(angleCmd.cmd_base - meas_base);
    	ccr.ccr_base = CCR_CENTER + (int16_t)(angleCmd.cmd_base * CCR_SCALE);
        if (ccr.ccr_base < 1000) ccr.ccr_base = 1000;
        if (ccr.ccr_base > 2000) ccr.ccr_base = 2000;
    }else{
    	ccr = ArmAnglesCCR_centered(angleCmd);
    }


    __HAL_TIM_SET_COMPARE(&htim3, CCR_BASE_CHANNEL, ccr.ccr_base);
    __HAL_TIM_SET_COMPARE(&htim3, CCR_A1_CHANNEL,   ccr.ccr_a1);
    __HAL_TIM_SET_COMPARE(&htim3, CCR_A2_CHANNEL,   ccr.ccr_a2);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    if (position_atteinte(angleCmd.cmd_base, angleCmd.cmd_a1, angleCmd.cmd_a2,
                          meas_base, meas_a1, meas_a2) == HAL_OK)
    {
        etat = ETAT_ATTENTE_PREHENSION;
    }else{
    	etat = ETAT_LECTURE;
    }
}

void task_prehension(){
	// 1️⃣ Envoyer la demande UNE SEULE FOIS
	if (!demande_prehension_envoyee)
	{
	    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET); // PA1 -> PA6 simulateur
	    demande_prehension_envoyee = 1;
	}
    // 2️⃣ Lire l’ADC (retour simulateur)
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
	adc = HAL_ADC_GetValue(&hadc1);
	HAL_ADC_Stop(&hadc1);

	// 3️⃣ Confirmation de préhension
	if (adc >= FORCE_THRESHOLD && flag_PA9 ==1)
	{
	 HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_SET);
	 HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET); // stop commande
     demande_prehension_envoyee = 0;
     flag_PA9 = 1;
     etat = ETAT_RETOUR;
	} else if (flag_PA9 == 1 && adc == 0)
	{
	    nb_erreurs++;
	    systemMode = MODE_ERROR;
	    etat = ETAT_RETOUR;
	}

}
void task_retour(){
     __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 1500);
     __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 1500);
     __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 1500);

     HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET); //  leed

     pos_index ^= 1;
     nouvelle_consigne = 1;
     etat = ETAT_LECTURE;

}
HAL_StatusTypeDef position_atteinte(int8_t cmd_base,
                          int8_t cmd_a1,
                          int8_t cmd_a2,
                          int8_t meas_base,
                          int8_t meas_a1,
                          int8_t meas_a2)
{
    if ( abs(cmd_base - meas_base) <= ANGLE_TOL_DEG &&
         abs(cmd_a1   - meas_a1)   <= ANGLE_TOL_DEG &&
         abs(cmd_a2   - meas_a2)   <= ANGLE_TOL_DEG )
    {
        return HAL_OK; // position atteinte
    }
    else
    {
        return HAL_ERROR; // pas encore atteinte
    }
}

Angles_t CoordToAngle(double x, double y, double z){
	const double L = 75.0;
    double b = atan2(y, x);
	double l = sqrt(x*x + y*y);
	double h = sqrt(l*l + z*z);
	double phi = atan2(z, l);
	double theta = acos(h / (2.0 * L));
   /* ====== Angles CONSIGNES (degrés) ====== */
	Angles_t angle ;
	angle.cmd_base = (int8_t)(b  * 180.0 / M_PI);
	angle.cmd_a1   = (int8_t)((phi + theta) * 180.0 / M_PI);
	angle.cmd_a2   = (int8_t)((phi - theta) * 180.0 / M_PI);
	return angle;
}

ArmAnglesCCR_t ArmAnglesCCR_centered(Angles_t a)
{
    ArmAnglesCCR_t result;

    // ---- Conversion en CCR centrés ----
    result.ccr_base = CCR_CENTER + (int16_t)(a.cmd_base * CCR_SCALE);
    result.ccr_a1   = CCR_CENTER + (int16_t)(a.cmd_a1   * CCR_SCALE);
    result.ccr_a2   = CCR_CENTER + (int16_t)(a.cmd_a2   * CCR_SCALE);


    return result;
}



/* USER CODE END 4 */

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
