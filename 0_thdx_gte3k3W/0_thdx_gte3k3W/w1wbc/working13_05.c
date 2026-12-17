/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file            : main.c
  * @Author       : Gaurav Kumar
  ******************************************************************************
  * @attention
  * ADC_Res --> 2^16
  * Timer 1 clock --> 200 Mhz with  prescalar of 0.
  * Timer8 Clock ---> 200 Mhz Mhz prescalar of 4.
  * Dc Offset  ----> 29790  for voltage sensor
  * Dc Offset --->  32770 for current sensor
  * Rev1: Modified with the some key word like enum, static const etc.7/11/2025
  * Rev2: Integrated the Boost and mppt code on 7/11/2025
  * Rev3: Make a header file for sogi pll on 08/12/2025.
  * Rev3: finalize park t/f matrices for sogi pll on 08/12/2025.
  * Rev4: Added communication Code.
  * Rev5: Added current loop in library.19/02/2026.
  * Rev6: Increased current controller bandwidth and implement thd correction
  * 		on 13_05_2026 cb 367Hz and pf 0.994, thd = 8.0%
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "spll_sogi.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    EVT_ADC1_DONE = (1U << 0),
    EVT_ADC3_DONE = (1U << 1),
} event_t;


typedef enum {
//    FLT_OVERVOLT  = (1U << 0),
	FLT_ADC3_WD = (1U << 0),
    FLT_OVERCURR = (1U << 1),
} fault_t;


enum {
	DC_DC_PERIOD = 960,
	MAX_TIM_COUNT = 2400, //4800
};

typedef enum
{
    MPPT_DIR_INC = 0,
    MPPT_DIR_DEC
} MPPT_Direction_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define 	FLT_OVR_RNG 	(1U << 0)


#define 	Request_VPV   	0x01  // Photovoltaic Voltage
#define 	Request_IPV   	0x02  // Photovoltaic Current
#define 	Request_VAC   	0x03  // AC Voltage
#define 	Request_IAC   	0x04  // AC Current
#define 	Request_TEMP1 	0x05  // Temperature 1
#define 	Request_TEMP2 	0x06  // Temperature 2

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define		 max(a, b) 	((a) > (b) ? (a) : (b))
#define		 min(a, b) 	((a) < (b) ? (a) : (b))
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
SpllSogi_t pll;

volatile bool cycleCnt_active = RESET;
bool relays_closed = RESET, test_flag = RESET;

//=====================Global const========================//
static const uint16_t gVgMax = 396, gVgMin = 254;
static const uint32_t fltMax = 0xFFFF;
static const uint16_t gDC_OffsetCurr = 32640, gDC_Offset = 29790;
static const uint16_t gSampleCount = 400;
static const uint16_t gTempCoff = 110, gTempIncpt = 178;
const static uint16_t kVpvMin = 110;
const static uint16_t kPrChgMax = 500;


static const float kAdcScale  = 0.0000503f;
const static float kAdcScCurr = 0.0016096f;
static const float kFmod_Max = 0.92f;
const static float kFmod_Min = 0.2f;
static const float kSqrt2 = 1.414f;


const static float gAC_SenGain = 325.0f;
const static float gDcScale = 0.010023281, gCal_Intcpt = -16.692f;
static const uint8_t pin_to_bit[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8,
						9, 10, 11, 12, 13, 14, 15 };
//=================global var=====================//
volatile uint32_t g_events = 0;
volatile uint32_t g_faults = 0;
volatile uint32_t k_faults = 0;
uint16_t gSampleCntr = 0, active_cycle = 0, duty_a = 0;

volatile uint16_t fltNum = 0, flt_active = 0;
volatile bool fault_state = 0;

float instVg = 0, inst_Igg = 0, instVi = 0;
float Vpv_R = 0, Vdc_R = 0;
float real_pv = 0, actVdc = 0;
float ema_Ipv = 0.0f, Ipv_R= 0.0f;
float Vg_rms = 0, Igg_rms = 0.0f, Vi_rms = 0.0f;

uint16_t real_vg = 0, real_vi = 0, real_Ig = 0;
uint16_t rvg_peak = 0, rvi_peak = 0, rIg_peak = 0;
uint16_t r_pv = 0, r_vdc = 0;
//=======================Elf&temp===================//
float elf1 = 0, temp = 0.0f;
uint16_t realTemp = 0;
//==================================================//
float theta_x = 0.0f, Sref = 0.0f, Sref_AT = 0.0f;
float phase_diff = 0.0f, f_mod = 0.0f, u_Id = 0.0f, u_Iq = 0.0f;
//===============theta_Pll================//
// 28, march, 2025.
const static float kNomFreq = 50.0f;
const static float kLpf_B0 = 223.4194f, kLpf_B1 = -220.901f;
static const uint16_t kSampFreq = 20000;
//=================Boost Converter Parameters==============//
static const uint16_t kVdcRef = 420;
uint16_t duty_boost = 0;
//float ki_boost = -0.1351, kp_boost = 0.00000995;
float erboost_p = 0.0f, duty_boostp = 0.0f;
float boost_duty = 0.0f, erboost_c = 0.0f;
//const float kp_boost = 0.00064, ki_boost = -0.0006382;
//const float  kp_boost = 0.00001008, ki_boost = -0.000009921;
const float  kp_voltage = 0.0001008f, ki_voltage = -0.00009921f;
static const float kp_nl = 0.0006390936f, ki_nl = 0.086364f;
static const float Kb = 0.3f,  KhalfTs = 0.000025f;
float duty_boostc_uclmp = 0.0f, duty_clamped = 0.0f;
float anti_windup = 0.0f;
//=================Current Controller Gains====================//
float err_u_Id = 0.0f, err_u_Iq = 0.0f, id_ref = 0.0f;
float iq_ref = 0.0f, pi_u_Id = 0.0f;
float pi_u_Iq = 0, pi_id_prv = 0, pi_iq_prv = 0.0f;
float err_id_prv = 0.0f, err_iq_prv = 0.0f;
float vdd = 0.0f, vqq = 0.0f, xl = 0.2f;
float sine_new = 0.0f, cosine_new = 0.0f;
float sine_3w = 0.0f, sine_5w = 0.0f;

float vgd = 0.0f, vgq = 0.0f;
float Id_mea = 0, Iq_mea = 0;
float ema_Id = 0.0f, ema_Iq = 0.0f, anti_windup_Vdc= 0.0f;
float pi_Vdc_unclmp = 0.0f, pi_Vdc_clamped = 0.0f;
float sinNew = 0.0f, cosNew = 0.0f;
//float id_n = 0.0f, iq_n = 0.0f; // temparary.
float e3_curr = 0.0f, e3_prev = 0.0f, e3_prev_prev = 0.0f;
float PR_3_curr = 0.0f, PR_3_prev = 0.0f, PR_3_prev_prev = 0.0f;
float e5_curr = 0.0f, e5_prev = 0.0f, e5_prev_prev = 0.0f;
float PR_5_curr = 0.0f, PR_5_prev = 0.0f, PR_5_prev_prev = 0.0f;
float Ig_ema =0.0f;
float e0_curr = 0.0f, e0_prev = 0.0f, e0_prev_prev = 0.0f;
float PR_0_curr = 0.0f, PR_0_prev = 0.0f, PR_0_prev_prev = 0.0f;
float e7_curr = 0.0f, e7_prev = 0.0f, e7_prev_prev = 0.0f;
float PR_7_curr = 0.0f, PR_7_prev = 0.0f, PR_7_prev_prev = 0.0f;
//=============Outer Voltage Controller Gains================//
float err_Vdc_c = 0, err_Vdc_prv, pi_Vdc_c = 0, pi_Vdc_prv = 0;
//===========================MPPT Variables=================//
static const float kDmin = 0.1f;
static const float kDmax = 0.8f;
static float dir = 1.0f;
//static const float del_V = 3;//5
static float del_V = 3;//5
float err_Vpv = 0, err_Vpv_prv = 0.0f, vref = 0.0f, Ppv = 0.0f;
float lpf_Vpvo1 = 0.0f, lpf_Ipvo1 = 0.0f;
float  lpf_Vdco1 = 0.0f, Vdc = 0.0f;
float PpvReal = 0.0f, lpf_Ppvo1 = 0.0f;
float dP = 0.0f;
//===========================LPF Variables======================//
float IpvReal = 0.0f, lpf_Ipv = 0.0f;
float dV = 0.0f, dI = 0.0f, V_prev = 0.0f, I_prev = 0.0f;
float kDnew = 0.0f, cond = 0.0f;
static float kDold = 0.05f; //0.1f
//==================mppP&O====================//
static const float kDvrefInit = 5.0f;
static MPPT_Direction_t direction = MPPT_DIR_INC;
static float Vref = 0.0f;
static float dVref = kDvrefInit;
static float P_prev = 0.0f;
static const float VrefMax = 342.0f;
static const float VrefMin = 190.0f;

  // Large step for tracking
static const float kDvrefMin =  0.5f;    // Minimum oscillation step
static const float PdeadBand = 5.0f;    // Noise tolerance (W)
static const float PchangeLarge = 150.0f;    //
//===================Communication=======================//
static char uartTxBuffer[50];
uint32_t data_hex = 0;
uint8_t id = 0;
uint8_t requestreceived = 0,isSent = 0;

float vpv_value   = 0.0f;  // Example: 230.5V
float ipv_value   = 0.0f;   // Example: 5.75A
float vac_value   = 0.0f;  // Example: 220.0V
float iac_value   = 0.0f;  // Example: 10.25A
float temp1_value = 0.0f;   // Example: 25.3°C
float temp2_value = 0.0f;   // Example: 28.7°C
//==========Temprature & Derating===================//
float Real_temp = 0.0f;
uint16_t Temprature = 0;
//====================================================//
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */
void gpio_pin_set(const char* name);
void gpio_pin_reset(const char* name);
//float mpp_Inc_cond(float V, float I);
float mpp_Inc_cond(float V, float P_now);
__attribute__((always_inline)) static inline void safety_shutdown(void);
static inline bool measurement_ok(uint32_t eventMflt);
static inline bool pwm_ok(uint32_t events_flt, uint32_t eventMflt);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

uint32_t floatToHex(float num) {
    uint32_t hex;
    *((float*)&hex) = num;
    return hex;
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	if (id == Request_VPV) {

		data_hex = floatToHex(vpv_value);
		int size = sprintf(uartTxBuffer, "VPV= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;
	} else if (id == Request_IPV) {
		data_hex = floatToHex(ipv_value);
		int size = sprintf(uartTxBuffer, "IPV= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	} else if (id == Request_VAC) {
		data_hex = floatToHex(vac_value);
		int size = sprintf(uartTxBuffer, "VAC= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	} else if (id == Request_IAC) {
		data_hex = floatToHex(iac_value);
		int size = sprintf(uartTxBuffer, "IAC= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	} else if (id == Request_TEMP1) {
		data_hex = floatToHex(temp1_value);
		int size = sprintf(uartTxBuffer, "TEMP1= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	} else if (id == Request_TEMP2) {

		data_hex = floatToHex(temp2_value);
		int size = sprintf(uartTxBuffer, "TEMP2= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	} else {
		data_hex = floatToHex(temp2_value);
		int size = sprintf(uartTxBuffer, "0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;
	}
	HAL_UART_Receive_IT(&huart1, &id, sizeof(id));
}


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	uint8_t bit_index = pin_to_bit[__builtin_ctz(GPIO_Pin)];
	fltNum |= (1U << bit_index);
	if((k_faults & FLT_OVR_RNG) == 0) {
		HAL_GPIO_WritePin(Relay1L_GPIO_Port, Relay1L_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(Relay4N_GPIO_Port, Relay4N_Pin, GPIO_PIN_RESET);
		__HAL_TIM_MOE_DISABLE(&htim1);
		HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
		HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
		HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
		HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
		k_faults |= FLT_OVR_RNG;
	}
}


void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
        g_events |= EVT_ADC1_DONE;
    else if (hadc->Instance == ADC3)
        g_events |= EVT_ADC3_DONE;
}


void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef* hadc)
{
	if(hadc->Instance == ADC3)	{
		g_faults |= FLT_ADC3_WD;
	}
}


static inline bool measurement_ok(uint32_t eventMflt)
{
    return (eventMflt == 0) &&
           (Vpv_R > kVpvMin) &&
           (rvg_peak <= gVgMax) &&
           (rvg_peak > gVgMin);
}


static inline bool pwm_ok(uint32_t events_flt, uint32_t eventMflt)
{
    return (events_flt == 0U) &&
    		measurement_ok(eventMflt) &&
           (f_mod < kFmod_Max) &&
           (f_mod > kFmod_Min);
}


static inline void pwm_start(void) {
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
	__HAL_TIM_MOE_ENABLE(&htim1);
}


static inline void stop_pwm(void) {
	__HAL_TIM_MOE_DISABLE(&htim1);
	HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
	HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
	HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);  // Includes boost stop
}


float boost_control(float vdc_ref, float vdc_val, float *duty_prv, float *erboost_prv,
                    float kp_n, float ki_n, float Kb_e) {

  float erboost_c = vdc_ref - vdc_val;
  float delta_e = erboost_c - *erboost_prv;
  float sum_e = erboost_c + *erboost_prv;
  float duty_boostc_uclmp = *duty_prv + kp_n * delta_e + KhalfTs * ki_n * sum_e;
  float duty_clamped = fmaxf(0.001f, fminf(0.9f, duty_boostc_uclmp));
  float anti_windup = Kb_e * (duty_clamped - duty_boostc_uclmp);
  *duty_prv = duty_clamped + anti_windup;
  *erboost_prv = erboost_c;

  return duty_clamped;
}


//=================02-01-2026===================//
float mpp_Inc_cond(float V, float I)
{
  dV = V - V_prev;
  dI = I - I_prev;
  if(dV == 0.0f)
  {
    if (dI == 0.0f)
    {
      vref = V_prev;
    }
    else if (dI > 0.0f)
    {
      vref = V_prev + del_V;
    }
    else
    {
      vref = V_prev - del_V;
    }
  }
  else
  {
    cond = (I/V) + (dI / dV);

    if (cond == 0.0f)
    {
      vref = V_prev;
    }
    else if (cond > 0.0f)
    {
      vref = V_prev + del_V;
    }
    else
    {
      vref = V_prev - del_V;
    }
  }

  err_Vpv = vref - V;
//  kDnew = kDold + 0.0002341215 * err_Vpv - 0.0002341 * err_Vpv_prv ;
  kDnew = kDold + 0.0003241215 * err_Vpv - 0.00032412 * err_Vpv_prv;


  if (kDnew > kDmax) kDnew = kDmax;
  if (kDnew < kDmin) kDnew = kDmin;


  V_prev = V;
  I_prev = I;
  kDold  = kDnew;
  err_Vpv_prv = err_Vpv;

  return kDnew;
}


//float mpp_Inc_cond(float V, float P_now)
//{
//    /* 2. Compute power change */
//    dP = P_now - P_prev;
//
//    /* 3. Noise deadband */
//    if ((dP < PdeadBand) && (dP > -PdeadBand))
//    {
//        dP = 0.0f;
//        test_flag = SET;
//    }
//
//    /* 4. Detect large irradiance/temperature change */
//    if ((dP > PchangeLarge) || (dP < -PchangeLarge))
//    {
//        /* Fast global change → reset step size */
//        dVref = kDvrefInit;
//    }
//    else
//    {
//        if (dP > 0.0f)
//        {
//
//        }
//        else if (dP < 0.0f)
//        {
//            if (direction == MPPT_DIR_INC)
//            {
//                direction = MPPT_DIR_DEC;
//            }
//            else
//            {
//                direction = MPPT_DIR_INC;
//            }
//
//            dVref = dVref * 0.5f;
//
//            //  if (dVref < kDvrefMin)
//            {
//                dVref = kDvrefMin;
//            }
//        }
//        else
//        {
//
//        }
//    }
//
//    if (direction == MPPT_DIR_INC)
//    {
//        Vref = V_prev + dVref;
//    }
//    else
//    {
//        Vref = V_prev - dVref;
//    }
//
////    if (Vref > VrefMax)
////    {
////        Vref = VrefMax;
////    }
////
////    if (Vref < VrefMin)
////    {
////        Vref = VrefMin;
////    }
//
//
//    err_Vpv = Vref - V;
//   //  kDnew = kDold + 0.0002341215 * err_Vpv - 0.0002341 * err_Vpv_prv ;
//    kDnew = kDold + 0.0003241215 * err_Vpv - 0.00032412 * err_Vpv_prv;
//
//
//    if (kDnew > kDmax) kDnew = kDmax;
//    if (kDnew < kDmin) kDnew = kDmin;
//
//
//    V_prev = V;
//    P_prev = P_now;
//    kDold  = kDnew;
//    err_Vpv_prv = err_Vpv;
//
//    return kDnew;
//}


//===============================================//
__attribute__((always_inline)) static inline void safety_shutdown(void) {
	HAL_GPIO_WritePin(Relay1L_GPIO_Port, Relay1L_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Relay4N_GPIO_Port, Relay4N_Pin, GPIO_PIN_RESET);
	stop_pwm();
//  test_flag = SET;
}


static inline void config_Timers(void) {
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
}



/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	float Vg_buff[gSampleCount], Vi_buff[gSampleCount];
	float Igg_buff[gSampleCount], Temp_buff[gSampleCount];
	float ema_vg = 0, ema_vi = 0;
	float vg_peak = 0, vi_peak = 0;
	float cast_const = 0.5f;
//	uint32_t events = 0;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC3_Init();
  MX_TIM1_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  config_adcs();
  config_Timers();
  spll_sogi_reset(&pll);
  spll_sogi_coeff_calc(&pll);
  spll_sogi_config(&pll, kNomFreq, kSampFreq, kLpf_B0, kLpf_B1);
  //  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET); // ELF_RELAY
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      //HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_SET);
      if ((g_events & (EVT_ADC1_DONE | EVT_ADC3_DONE)) !=
    	    (EVT_ADC1_DONE | EVT_ADC3_DONE))
    	   continue;


      g_events &= ~(EVT_ADC1_DONE | EVT_ADC3_DONE);

      //=============================Calibration==========================//
//      Vpv_R =  adc3Buffer[0] * gDcScale + gCal_Intcpt;
//      Vdc_R =  adc3Buffer[2] * gDcScale + gCal_Intcpt;
//      // Ipv_R = (adc3Buffer[1] - gDC_OffsetCurr) * kAdcScCurr;
//      Ipv_R = (adc3Buffer[1] - gDC_OffsetCurr) * 0.001006f;
//
//      instVg = (adc1Buffer[0]  - gDC_Offset) * kAdcScale ;
//  	  // inst_Igg = (adc1Buffer[1] - gDC_OffsetCurr) * kAdcScCurr;
//      inst_Igg = (adc1Buffer[1] - 29790) *  0.001006f;
//      instVi = (adc1Buffer[2] - gDC_Offset) * kAdcScale;
//      elf1 =  adc1Buffer[3] * kAdcScale;
//      temp = adc1Buffer[4] * kAdcScale;

      Vpv_R =  adc3Buffer[0] * 0.0101f - 20.0f;
	  Vdc_R =  adc3Buffer[2] * 0.0101f - 20.0f;
	  Ipv_R = adc3Buffer[1] * 0.00036f;


	   instVg = (adc1Buffer[0]  - 33960) * kAdcScale ;
	  // inst_Igg = (adc1Buffer[1] - gDC_OffsetCurr) * kAdcScCurr;
	   inst_Igg = (adc1Buffer[1] - 33960) *  0.000915f; //  0.0009f
	   instVi = (adc1Buffer[2] - 33960) * kAdcScale;
	   elf1 =  adc1Buffer[3] * kAdcScale;
	   temp = adc1Buffer[4] * kAdcScale;


      //============================= LPF ============================//
      real_pv = 0.9998 * lpf_Vpvo1 + 0.00019996 * Vpv_R;
      IpvReal = 0.9998 * lpf_Ipvo1 + 0.00019996 *Ipv_R;
      Vdc = 0.9998 * lpf_Vdco1 + 0.00019996 * Vdc_R;

      lpf_Vpvo1 =  real_pv;
      lpf_Ipvo1 = IpvReal;
      lpf_Vdco1 = Vdc;

      Ppv = Vpv_R * Ipv_R;
      PpvReal = real_pv * IpvReal;
      // PpvReal = 0.9998 * lpf_Ppvo1 + 0.00019996 *Ppv;
      // lpf_Ppvo1 = PpvReal;

      //=============================LPF==========================//
      actVdc = 0.9998 * Vdc_R + 0.00019996 * actVdc;


      r_pv = (uint16_t) (real_pv + cast_const);
      r_vdc = (uint16_t) (actVdc + cast_const);

      realTemp = (uint16_t)(temp * gTempCoff - gTempIncpt);


      Vg_buff[gSampleCntr] = pll.osg_u[0];
      Vi_buff[gSampleCntr] = instVi;
      Igg_buff[gSampleCntr] = pll.osg_ui[0];
      Temp_buff[gSampleCntr] = realTemp;
      gSampleCntr++;

      if(gSampleCntr >= gSampleCount) {
        if(!cycleCnt_active) {
          active_cycle++;
        }
        arm_rms_f32(Vg_buff, gSampleCount, &Vg_rms);
        ema_vg = (0.1 * Vg_rms + 0.9 * ema_vg);
        vg_peak = Vg_rms * kSqrt2 * gAC_SenGain;

        arm_rms_f32(Vi_buff, gSampleCount, &Vi_rms);
        ema_vi = 0.1 * Vi_rms + 0.9 * ema_vi;
        vi_peak = Vi_rms *  kSqrt2 * gAC_SenGain;

        arm_rms_f32(Igg_buff, gSampleCount, &Igg_rms);

        real_vg = (uint16_t)(ema_vg + cast_const);
        real_vi = (uint16_t)(ema_vi + cast_const);

        rvg_peak = (uint16_t)(vg_peak + cast_const);
        rvi_peak = (uint16_t)(vi_peak + cast_const);

        arm_mean_f32(Temp_buff, gSampleCount, &Real_temp);
        Temprature = (uint16_t)(Real_temp + cast_const);

        gSampleCntr = 0;
        vpv_value   = r_pv;
        ipv_value   = IpvReal;
        vac_value   = real_vg;
        iac_value   = Igg_rms;
        temp1_value = Temprature;
        //temp2_value = 28.7;
      }

      //====================Boost Converter=================//
      if(measurement_ok(k_faults))  {
//        if (active_cycle < 401)
//        {
//          boost_duty = boost_control(kVdcRef, r_vdc, &duty_boostp,
//                  &erboost_p, kp_nl, ki_nl, Kb);
//          Vref = real_pv;
//        } else {
//          boost_duty = mpp_Inc_cond(real_pv, IpvReal);
////          boost_duty = mpp_Inc_cond(real_pv, PpvReal);
//        }


        boost_duty = boost_control(kVdcRef, r_vdc, &duty_boostp,
                          &erboost_p, kp_nl, ki_nl, Kb);

        duty_boost = (uint16_t)(boost_duty * DC_DC_PERIOD);

        if(r_vdc >= kPrChgMax)  {
          HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);    //  To switch OFF the pre-charger circuit
        } else  {
          HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
          __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, duty_boost);
        }
      }

      if(!measurement_ok(k_faults)) { //&& active_cycle > 400
		 safety_shutdown();
	  }
      //=======================Alpha-beta domain Vg===============//
      spll_sogi_run(&pll, instVg);


      sinNew =  pll.sine;
      cosNew = pll.cosine;

      theta_x = pll.theta;
      //================Alpha-beta domain Ig===================//
      spll_sogi_runCurr(&pll, inst_Igg, sinNew, cosNew);
      //===================PLL_Theta=================//


      //sine_new = arm_sin_f32(theta_x - 0.098); //0.33
      //cosine_new = arm_cos_f32(theta_x - 0.098); //0.33

       sine_new = arm_sin_f32(theta_x); //0.33
       cosine_new = arm_cos_f32(theta_x); //0.33

      // ==================Current Loop Controller================//
	   vgd = pll.u_D[0] * 330;
	   vgq = pll.u_Q[0] * 330;

	   Id_mea = pll.u_iD[0];
	   Iq_mea = pll.u_iQ[0];


	   Ig_ema = inst_Igg *0.1 +  Ig_ema * 0.9;
	   e3_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- Ig_ema;

//	   PR_3_curr = 1.025 * e3_curr - 1.997 * e3_prev + 0.974 * e3_prev_prev +
//			   1.997 * PR_3_prev - 0.999 * PR_3_prev_prev;

	   PR_3_curr = 1.037 * e3_curr - 1.996 * e3_prev + 0.9611 * e3_prev_prev +
	   			   1.996 * PR_3_prev - 0.9985 * PR_3_prev_prev;

	   e3_prev_prev = e3_prev;
	   e3_prev = e3_curr ;
	   PR_3_prev_prev = PR_3_prev;
	   PR_3_prev = PR_3_curr;

	   e5_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- Ig_ema;

	   PR_5_curr = 1.037 * e5_curr - 1.992 * e5_prev + 0.9611 * e5_prev_prev +
			   1.992 * PR_5_prev - 0.9985 * PR_5_prev_prev;

	   e5_prev_prev = e5_prev;
	   e5_prev = e5_curr ;
	   PR_5_prev_prev = PR_5_prev;
	   PR_5_prev = PR_5_curr;


	   e0_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- Ig_ema;

	   PR_0_curr = 1.025 * e0_curr - 1.999 * e0_prev + 0.974 * e0_prev_prev +
	   			   1.999 * PR_0_prev - 0.999 * PR_0_prev_prev;

	   e0_prev_prev = e0_prev;
	   e0_prev = e0_curr ;
	   PR_0_prev_prev = PR_0_prev;
	   PR_0_prev = PR_0_curr;


	   err_Vdc_c = kVdcRef - Vdc;

	   pi_Vdc_unclmp = pi_Vdc_prv + 0.008342215 * err_Vdc_c - 0.0083421 * err_Vdc_prv ;  // working
       //pi_Vdc_c = pi_Vdc_prv + 0.009642215 * err_Vdc_c - 0.009641 * err_Vdc_prv ;  // working

	   pi_Vdc_clamped = fmaxf(-15.0f, fminf(15.0f, pi_Vdc_unclmp));
	   anti_windup_Vdc = 0.2 * (pi_Vdc_clamped - pi_Vdc_unclmp);
	   pi_Vdc_prv = pi_Vdc_clamped + anti_windup_Vdc;
	   err_Vdc_prv = err_Vdc_c;


	   if (active_cycle < 401){
		 id_ref = -0;
	   } else if (active_cycle < 801 && active_cycle > 401 ) {
//		id_ref = pi_Vdc_clamped;
         id_ref = -8;
	   }else{
	     id_ref = -16;
	   }


 	   //id_ref = -3;
	   iq_ref = -0.0f;
	   err_u_Id = id_ref - Id_mea;
	   //err_u_Id = id_ref - ema_Id;
	   err_u_Iq = iq_ref - Iq_mea;
	   //err_u_Iq = iq_ref - ema_Iq;

//	   pi_u_Id = pi_id_prv + 0.1541215 * err_u_Id - 0.1535104 * err_id_prv ;  //Working with Vdc 420
//	   pi_u_Iq = pi_iq_prv + 0.15412115 * err_u_Iq - 0.153510* err_iq_prv ;

//	   // Set-2
//	   pi_u_Id = pi_id_prv + 0.8761215 * err_u_Id - 0.8755104 * err_id_prv ;  //Working with Vdc 420
//	   pi_u_Iq = pi_iq_prv + 0.87612115 * err_u_Iq - 0.875510* err_iq_prv ;

	   // Set-3
	   pi_u_Id = pi_id_prv + 5.9961215 * err_u_Id - 5.9957104 * err_id_prv ;  //Working with Vdc 420
	   pi_u_Iq = pi_iq_prv + 5.99612115 * err_u_Iq - 5.995710* err_iq_prv ;

	   pi_id_prv = pi_u_Id;
	   pi_iq_prv = pi_u_Iq;
	   err_id_prv = err_u_Id;
	   err_iq_prv = err_u_Iq;
       //pi_Vdc_prv = pi_Vdc_c;


       //vdd = pi_u_Id + vgd - 0.8356 * Iq_mea + 0.5 * Id_mea ;
       //vqq = pi_u_Iq  + vgq + 0.8356 * Id_mea + 0.5 *Iq_mea ;

	   vdd = pi_u_Id + vgd;
	   vqq = pi_u_Iq  + vgq;

	  //============================================//
	  Sref =  (-cosine_new * vdd + sine_new * vqq) + PR_3_curr + PR_5_curr + PR_0_curr;
//	  Sref =  (-cosine_new * vdd + sine_new * vqq) ;
      // Sref =  (-cosine_new * vdd + sine_new * ema_Iq);
      Sref_AT = Sref/Vdc;
      //=====================run======================//
      // Bipolar PWM Generation
      duty_a = (uint16_t)((1 + Sref_AT) * MAX_TIM_COUNT);
      f_mod = vg_peak/Vdc;
      //================== Bipolar PWM ====================//
      if(pwm_ok(g_faults, k_faults) && active_cycle > 200) {
         pwm_start();

         __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty_a);
         __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty_a);

         //================== Relay ON code ====================//
          if(active_cycle >= 400) {
        	 HAL_GPIO_WritePin(Relay1L_GPIO_Port, Relay1L_Pin, GPIO_PIN_SET);
        	 HAL_GPIO_WritePin(Relay4N_GPIO_Port, Relay4N_Pin, GPIO_PIN_SET);

          	relays_closed = SET;
          }
        //==================================== ====================//
       } else {
         flt_active = (fltMax & fltNum);
       }
      //   HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);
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
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 64;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInitStruct.PLL2.PLL2M = 2;
  PeriphClkInitStruct.PLL2.PLL2N = 12;
  PeriphClkInitStruct.PLL2.PLL2P = 2;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
