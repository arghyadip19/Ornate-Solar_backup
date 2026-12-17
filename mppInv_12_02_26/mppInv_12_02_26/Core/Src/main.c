/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file            : main.c
  * @Author       : Gaurav Kumar
  ******************************************************************************
  * @attention
  * ADC_Res --> 2^16
  * Timer 1 clock --> 200 Mhz
  * Timer1Period ---> 10000
  * Adc offset --> 33364
  *
  *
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
#include "stdio.h"
#include <string.h>
#include "arm_math.h"
#include "stdbool.h"
#include "stdint.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    float V_curr_alpha[2], Vi_curr_alpha[2];
    float V_prev_alpha[2], Vi_prev_alpha[2];
    float V_curr_beta[2], Vi_curr_beta[2];
    float V_prev_beta[2], Vi_prev_beta[2];
    float I_curr_alpha[2], I_prev_alpha[2];
	float I_curr_beta[2], I_prev_beta[2];
} SOGI_State;


typedef struct {
	float v_alpha, vi_alpha;
	float v_beta, vi_beta;
	float i_alpha, i_beta;
    float ylf_prev, ylf_curr;
    float wo;
    float theta_curr, theta_prv;
} Sogi_PLL;


typedef struct {
    const char* name;
    GPIO_TypeDef* port;
    uint16_t pin;
} GPIO_PINs;



typedef struct {
	  float32_t ypd_curr;
	float32_t ypd_prev1;
	float32_t ypd_prev2;
    float32_t ylfIg_prev;
    float32_t ylfIg_curr;
    float32_t ynotch_prev1;
    float32_t ynotch_prev2;
    float32_t ynotch_curr;
  } Filter_State;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define  	ADC1_CHANNELS 		 		5
#define     ADC3_CHANNELS  		 		3
#define     ADC_BUFF_SIZE  		 		1
#define     MAX_TIM_COUNT 				4800
#define		DC_DC_PERIOD  		 		960
#define 	NOMINAL_FREQUENCY 		    50
#define 	SAMPLE_COUNT 				400
#define 	INV_SAMPLE_COUNT 			0.0025
#define     B0_LPF 						223.4194f  // 222.78f 166.877556
#define     B1_LPF 						-220.901f // 	-221.53f -166.322444
#define     LPF_MAX_LIM					-128
#define     LPF_MIN_LIM					128
#define     NUM_CONTROL_PINS			  7
#define 	VDC_MIN_THRESHOLD    		140
#define 	VDC_MAX_THRESHOLD    		400         //200
#define 	AC_SEN_GAIN					320.0f //320.0f
#define     DC_OFFSET					29790 //2000 // //33364 //29790
#define     DC_OFFSET_CURR				32770 //2000 // //33364 //29790
#define		ADC_MIN_THR					13940    // 120
#define		ADC_MAX_THR					48376   // 468  21570  200v
//#define		DC_SEN_GAIN				0.01f    // cnt to vol
//#define		DC_SEN_CONST			-19.122
#define		DC_SEN_GAIN					199.27f // sen vol to actual
#define		DC_SEN_CONST				-16.692
#define 	SOFT_START_CYCLES 			200
#define 	ADC_Scaled  	 			0.0000503f
#define  	ADC_ScaledCurr 	 			0.0016096f
#define 	Fmod_Max      	 			0.92f
#define  	Fmod_Min      	 			0.2f
#define  	kSqrt2           			1.414f
#define 	TMPcoff  				110
#define	TMP_incpt 				178


#define Request_VPV   			0x01  // Photovoltaic Voltage
#define Request_IPV   			0x02  // Photovoltaic Current
#define Request_VAC   			0x03  // AC Voltage
#define Request_IAC   			0x04  // AC Current
#define Request_TEMP1 			0x05  // Temperature 1
#define Request_TEMP2 			0x06  // Temperature 2

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define		 max(a, b)		    	    		((a) > (b) ? (a) : (b))
#define		 min(a, b) 				    		((a) < (b) ? (a) : (b))
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
Sogi_PLL sogiPLL = {0};
SOGI_State sogiOutput = {0};
Filter_State filterState = {0};

volatile bool adc_conv_complete = RESET, cycle_count_active = SET;
bool s_flag = RESET, phase_calculation = RESET;
bool cal_rms_vol = RESET, relay_open = RESET;

uint16_t adc1Buffer[ADC1_CHANNELS * ADC_BUFF_SIZE], adc3Buffer[ADC3_CHANNELS * ADC_BUFF_SIZE];
uint16_t sample_counter = 0, current_cycle = 0, Duty_A = 0, Duty_B= 0, Vdc_count = 0, realTemp = 0;

volatile uint16_t fault_status = 0, fault_active_name = 0;
volatile uint8_t pwm_stopped = 0;
uint16_t rvg_peak = 0, rvi_peak = 0, rIg_peak = 0;
uint16_t real_vg = 0, real_vi = 0, real_Ig = 0, r_vdc = 0;
float instant_vg = 0, inst_Igg = 0, instant_vi = 0, instant_Ipv = 0;
float instant_Vdc = 0, instant_Vpv = 0, IpvReal = 0;
float sens_Vdc = 0, ema_vgRms = 0, ema_viRms = 0, ema_IggRms = 0, ema_Ig = 0;
float Vpv_real = 0, Vdc_real = 0, ema_vdc = 0;
float sqr_vdd = 0.0f, sqr_vqq = 0.0f, thetaN = 0.0f;
//=======================E_fault===================//
float elf1 = 0.0f, temp = 0.0f;
float ema_Vpv = 0;
//==================================================//

float Vg_rms = 0, Vg_peak = 0, Igg_rms = 0.0f, Vi_rms = 0.0f, Vi_peak = 0, Igg_peak = 0;
float Ig_rms = 0, Ig_peak= 0;
float EMA_vg = 0.0f, EMA_vi= 0.0f;
float u_Vq = 0, u_Vd = 0, new_Vq_curr = 0, new_Vq_prv = 0, u_Id = 0, u_Iq = 0;
float theta_x = 0, Sref = 0.0f, Sref_AT = 0, phase_diff = 0;
float V_num = 0, f_mod = 0, vg_pk = 0;

static GPIO_PINs gpio_pin[] = {
	{"PWM_DC_LINK", GPIOD, GPIO_PIN_9},
    {"PWM_1", GPIOD, GPIO_PIN_3},
    {"PWM_2", GPIOD, GPIO_PIN_4},
    {"PWM_3", GPIOD, GPIO_PIN_5},
	{"PWM_4", GPIOD, GPIO_PIN_6},
	{"Relay1L", GPIOD, GPIO_PIN_0},
	{"Relay4N", GPIOD, GPIO_PIN_1}
};


static const uint8_t pin_to_bit[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 };
//===========================theta_Pll=====================================//
float freq = 0.0f, cos_theta = 0.99, sin_theta = 0;
// 28, march, 2025.
//static float qb0 = 4.3324E-05, qb1 = 8.6648E-05, qb2 = 4.3324E-05;
//static float a1  = 1.988716926, a2  = -0.98896204;
static float a1  = 1.98855601, a2  = -0.9888015;
//static float b0  = 0.00551898, b2  = -0.00551898;

//===========================Boost Converter Parameters=====================================//
uint16_t Vdref = 420;
uint16_t duty_boost = 0;
float erboost_p = 0, duty_boostp = 0; // ki_boost = -0.1351, kp_boost = 0.00000995;
float boost_duty = 0.0f;;
const float  kp_boost = 0.00064, ki_boost = -0.0006382;
//const float  kp_boost = 0.00006413, ki_boost = -0.00006369;
//const float ki_boost = -0.1351, kp_boost = 0.00000995, duty_boostc = 0;
//bool boost_completed = RESET, boost_needed = RESET, c_fault = RESET;
float kp_nl = 0.0006390936, ki_nl = 0.086364, Ts = 50E-6;
float Kb = 0.3f,  KhalfTs = 0.000025;
float duty_boostc_uclmp = 0.0f, duty_clamped = 0.0f;
//===========================MPPT Variables=================//
float dV = 0, dI = 0;
float delta_V =0.001f;   //0.0005f; 0.005f 0.008;
float kDmin = 0.1f;
float kDmax = 0.5f;
float Vref_PvNew = 0.0f,slope = 0;
float cond_prv = 0, cond_curr = 0;
float anti_windup_mppt = 0, Kb_mppt = 0.1, kDnew_clmp = 0;
float D_new = 0, D_old = 0.05, DELTA_D = 0.05, D_MAX = 0.8, D_MIN = 0.09;
float kp_mppt = 0.00006008, ki_mppt = -0.00005008;
float cond = 0;
//static float Vref_Pv = 0.0f;
/* MPPT persistent states */
float Vref_Pv = 0.0f;
float V_prev  = 0.0f;
float I_prev  = 0.0f;
float kDold   = 0.0f;
//===========================Current Controller Gains=====================================//
float err_u_Id = 0, err_u_Iq = 0,id_ref=0, iq_ref=0, pi_u_Id = 0;
float pi_u_Iq = 0, pi_id_prv = 0, pi_iq_prv = 0, err_id_prv = 0, err_iq_prv = 0;
float vdd = 0, vqq = 0, xl = 0.2 , Ig = 0;
float Vq_lim = 0, vq_min = 0;
float Vdx = 0, Vqx = 0;
float sin_theta_new = 0, cos_theta_new = 0;
float u_Viq = 0, u_Vid = 0;
float vgd = 0, vgq = 0;
float Id =0, Iq=0;
float Phase = 0, Id2 = 0, Iq2 = 0;
float Id_mea = 0.0f, Iq_mea = 0.0f;
float pi_Vdc_c = 0.0f, err_Vdc_prv = 0.0f, err_Vdc_c = 0.0f;
float pi_Vdc_prv = 0.0f;
float ema_Id = 0.0f, ema_Iq = 0.0f;
//===========================Outer Voltage Controller Gains=====================================//
float Vdc_ref =0, err_vdc_cur=0,err_vdc_prv=0;
float PI_dc_cur=0, PI_dc_prv=0;
//=====================================================================================//
float EqCurr = 0, sqrtEqCurr= 0;

//==============communication===============================//
static char uartTxBuffer[50];
 uint32_t data_hex = 0;
 uint8_t id = 0;
 uint8_t requestreceived = 0,isSent = 0;
 uint16_t countinterrupt = 0;
 uint16_t countloop = 0;


float vpv_value   = 0;  // Example: 230.5V
float ipv_value   = 0;   // Example: 5.75A
float vac_value   = 0;  // Example: 220.0V
float iac_value   = 0;  // Example: 10.25A
float temp1_value = 0;   // Example: 25.3°C
float temp2_value = 0;   // Example: 28.7°C
//==========================================================//
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */
float32_t SOGI_filter_alpha(float32_t V_info, float32_t* V_curr, float32_t* V_prev);
float32_t SOGI_filter_beta(float32_t V_info, float32_t* V_curr, float32_t* V_prev);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void gpio_pin_set(const char* name) {
    for (uint8_t i = 0; i < NUM_CONTROL_PINS; ++i) {
        if (strcmp(gpio_pin[i].name, name) == 0) {
            HAL_GPIO_WritePin(gpio_pin[i].port, gpio_pin[i].pin, GPIO_PIN_SET);
            break;
        }
    }
}


void gpio_pin_reset(const char* name) {
    for (uint8_t i = 0; i < NUM_CONTROL_PINS; ++i) {
        if (strcmp(gpio_pin[i].name, name) == 0) {
            HAL_GPIO_WritePin(gpio_pin[i].port, gpio_pin[i].pin, GPIO_PIN_RESET);
            break;
        }
    }
}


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
	}
	else if (id == Request_IPV) {
		data_hex = floatToHex(ipv_value);
		int size = sprintf(uartTxBuffer, "IPV= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	}
	else if (id == Request_VAC) {
		data_hex = floatToHex(vac_value);
		int size = sprintf(uartTxBuffer, "VAC= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	}
	else if (id == Request_IAC) {
		data_hex = floatToHex(iac_value);
		int size = sprintf(uartTxBuffer, "IAC= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	}
	else if (id == Request_TEMP1) {
		data_hex = floatToHex(temp1_value);
		int size = sprintf(uartTxBuffer, "TEMP1= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	}
	else if (id == Request_TEMP2) {

		data_hex = floatToHex(temp2_value);
		int size = sprintf(uartTxBuffer, "TEMP2= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	}
	else {
		data_hex = floatToHex(temp2_value);
		int size = sprintf(uartTxBuffer, "0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;
	}
	HAL_UART_Receive_IT(&huart1, &id, sizeof(id));
}


//==============================SOGI Filters=============================//
float32_t SOGI_filter_alpha(float32_t V_info, float32_t* V_curr, float32_t* V_prev) {

//	static float b0  = 0.00551898, b2  = -0.00551898;
	static float b0  = 0.00559926;


	float32_t V_alpha = b0 * (V_info - V_curr[1]) +
					a1 * V_prev[0] + a2 * V_prev[1];
	// Update buffers (circular behavior for performance)
	V_curr[1] = V_curr[0];
	V_curr[0] = V_info;
	V_prev[1] = V_prev[0];
	V_prev[0] = V_alpha;

	return V_alpha;
}


float32_t SOGI_filter_beta(float32_t V_info, float32_t* V_curr, float32_t* V_prev) {

//	static float qb0 = 4.3324E-05, qb1 = 8.6648E-05, qb2 = 4.3324E-05; // k=0.5
	static float qb0 = 4.3975E-05, qb1 = 8.795E-05, qb2 = 4.3975E-05; // k=0.5

	float32_t V_beta = qb0 * V_info + qb1 * V_curr[0] + qb2 * V_curr[1] +
						a1 * V_prev[0] + a2 * V_prev[1];

	// Update buffers (circular behavior for performance)

	V_curr[1] = V_curr[0];
	V_curr[0] = V_info;
	V_prev[1] = V_prev[0];
	V_prev[0] = V_beta;

	return V_beta;
}


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  uint8_t bit_index = pin_to_bit[__builtin_ctz(GPIO_Pin)];
  fault_status |= (1U << bit_index);
  if (!pwm_stopped)  {
	  gpio_pin_reset("Relay4N");
	  gpio_pin_reset("Relay1L");
	  __HAL_TIM_MOE_DISABLE(&htim1);
	  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
	  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
	  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
	  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
     pwm_stopped = 1;
  }
}


void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
	if(hadc->Instance == ADC1)
	{
		adc_conv_complete = SET;
	}
}


void close_system(void)
{
	  gpio_pin_reset("Relay4N");
	  gpio_pin_reset("Relay1L");
	  gpio_pin_reset("PWM_DC_LINK"); //PD9
	  gpio_pin_reset("PWM_1");     // PD3
	  gpio_pin_reset("PWM_2");    // PD4
	  gpio_pin_reset("PWM_3");   //PD5
	  gpio_pin_reset("PWM_4");   // PD6


	HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
	HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
	HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);

	HAL_TIM_Base_Stop_IT(&htim8);
	HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);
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



float mpp_Inc_cond(float V, float I)
{
	float Vref_PvNew = 0.0f, Vref_PvOld = V;
	float error_pvCurr = 0.0f, error_pvPrev = 0.0f;

    dV = V - V_prev;
    dI = I - I_prev;

    // Case 1: dV = 0
    if (dV == 0.0f)
    {
        if (dI > 0.0f)  {
            Vref_PvNew = Vref_PvOld + delta_V;
        }  else {
        	Vref_PvNew = Vref_PvOld - delta_V;
        }
    } else  {
    	float cond_prv = dI / dV,  cond_curr = I/V;
    	// Case 2: dV != 0
        cond = cond_curr + cond_prv;
        if (cond < 0.001f)   {
        	Vref_PvNew = Vref_PvOld;
        }  else if (cond_prv > (-cond_curr))   {
        	Vref_PvNew = Vref_PvOld + delta_V;
        }  else  {
        	Vref_PvNew = Vref_PvOld - delta_V;
        }
    }
    error_pvCurr = Vref_PvNew - V;
    D_new = D_old +kp_mppt * error_pvCurr + ki_mppt * error_pvPrev;

    // Limit duty cycle between min and max
    if (D_new > kDmax) D_new = kDmax;
    if (D_new < kDmin) D_new = D_MIN; //0.09;
    //if (D_new < D_MIN) D_new = D_MIN;

    V_prev = V;
    I_prev = I;
    Vref_PvOld=Vref_PvNew;
    error_pvPrev = error_pvCurr;
    D_old  = D_new;

    return D_new;
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	float sum_Vg = 0.0f,sum_Vi = 0.0f, sum_ig = 0.0f, sum_Temp = 0.0f;
	float Avg_vg = 0.0f, Avg_vi = 0.0f, Avg_iLf3 = 0.0f, Avg_temp = 0.0f;
	static const float kSampling_Time = 0.00005f, kTwo_Pi = 6.283f;
	float cast_const = 0.5f;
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
  gpio_pin_set("PWM_DC_LINK"); //PD9
  gpio_pin_set("PWM_1");     // PD3
  gpio_pin_set("PWM_2");    // PD4
  gpio_pin_set("PWM_3");   //PD5
  gpio_pin_set("PWM_4");   // PD6

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) !=
		  HAL_OK)   {
 	 Error_Handler();
  }

  if (HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) !=
  		  HAL_OK)   {
   	 Error_Handler();
  }

  if( HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc1Buffer, ADC1_CHANNELS * ADC_BUFF_SIZE) !=
		  HAL_OK)   {
	  Error_Handler();
  }

  if( HAL_ADC_Start_DMA(&hadc3, (uint32_t *)adc3Buffer, ADC3_CHANNELS * ADC_BUFF_SIZE) !=
		  HAL_OK)   {
   	   Error_Handler();
  }

  HAL_TIM_Base_Start(&htim1);
  HAL_TIM_Base_Start(&htim8);

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
//  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  if(adc_conv_complete)
	  {
		  adc_conv_complete = RESET;
//		  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_SET);
		 //=============================Calibration==========================//
		  instant_Vpv = adc3Buffer[0] *ADC_Scaled ;
		  Vpv_real =  instant_Vpv * DC_SEN_GAIN + DC_SEN_CONST;

		  instant_Vdc = adc3Buffer[2]  * ADC_Scaled ;  // 0.215 //344
		  Vdc_real = instant_Vdc * DC_SEN_GAIN + DC_SEN_CONST;

    	  instant_Ipv = (adc3Buffer[1]- DC_OFFSET_CURR) * ADC_ScaledCurr;


		  instant_vg = (adc1Buffer[0]  - DC_OFFSET) *  ADC_Scaled ;
		  inst_Igg = (adc1Buffer[1] - DC_OFFSET_CURR) *  ADC_ScaledCurr;
//		  inst_Igg = (adc1Buffer[1] - DC_OFFSET) *  ADC_ScaledCurr;
		  instant_vi = (adc1Buffer[2] - DC_OFFSET) * ADC_Scaled ;

		  temp = adc1Buffer[4] * ADC_Scaled;
		  elf1 =  (adc1Buffer[3] - DC_OFFSET) * ADC_Scaled ;

		  ema_Vpv = 0.9998 * Vpv_real + 0.00019996 * ema_Vpv;
		  ema_vdc = 0.9998 * Vdc_real + 0.00019996 * ema_vdc;
		  IpvReal = 0.9998 * IpvReal + 0.00019996 * instant_Ipv;

//		  realTemp = (uint16_t)(temp * TMPcoff - TMP_incpt);
		  r_vdc = (uint16_t) (ema_vdc + cast_const);


		  if(Vpv_real <= 110 || f_mod >  Fmod_Max || pwm_stopped || f_mod <   Fmod_Min)  {
				phase_calculation = RESET;

				gpio_pin_reset("Relay4N");
				gpio_pin_reset("Relay1L");
				__HAL_TIM_MOE_DISABLE(&htim1);
				HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
				HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
				HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
				HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
		  }

		  //====================Boost Converter=================//
//		 if(ema_Vpv > 110)  {
//			 if (current_cycle < 401)
//			 {
//				 boost_duty = boost_control(Vdref, r_vdc, &duty_boostp,
//							  &erboost_p, kp_nl, ki_nl, Kb);
//			 }
//			 else {
//				 boost_duty = mpp_Inc_cond(ema_Vpv, IpvReal);
//			 }
//
//			 duty_boost = (uint16_t)(boost_duty * DC_DC_PERIOD);
//
//			if(ema_vdc >= 500)  {
//				gpio_pin_reset("PWM_DC_LINK"); //PD9
//				HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);    //  To switch OFF the pre-charger circuit
//			} else  {
//				gpio_pin_set("PWM_DC_LINK"); //PD9
//				HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
//				__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, duty_boost);
//			}
//		 }


		  //=======================PU conversion of Igg====================//
		  Ig = inst_Igg ;
		  //=============================Alpha-beta domain Vg=========================================//
		  sogiPLL.v_alpha = SOGI_filter_alpha(instant_vg, sogiOutput.V_curr_alpha,
								   sogiOutput.V_prev_alpha);

		  sogiPLL.v_beta = SOGI_filter_beta(instant_vg, sogiOutput.V_curr_beta,
								   sogiOutput.V_prev_beta);

		  //==============================Alpha-beta domain Vi============================//
		  sogiPLL.vi_alpha = SOGI_filter_alpha(instant_vi, sogiOutput.Vi_curr_alpha,
								   sogiOutput.Vi_prev_alpha);

		  sogiPLL.vi_beta = SOGI_filter_beta( instant_vi, sogiOutput.Vi_curr_beta,
								   sogiOutput.Vi_prev_beta);
		  //=============================Alpha-beta domain ILf==========================//

		  sogiPLL.i_alpha = SOGI_filter_alpha(Ig,
								   sogiOutput.I_curr_alpha, sogiOutput.I_prev_alpha);

		 sogiPLL.i_beta = SOGI_filter_beta(Ig,
								   sogiOutput.I_curr_beta, sogiOutput.I_prev_beta);

	   //=============== Park Tranformation=================//
	   //====================Vd-Vq========================//
		u_Vd = sin_theta * sogiPLL.v_beta - sogiPLL.v_alpha * cos_theta;
		u_Vq = sogiPLL.v_beta * cos_theta + sogiPLL.v_alpha * sin_theta;
		new_Vq_curr = 0 - u_Vq;
		//===========================Vd-Vq=============================//
		u_Vid = sin_theta * sogiPLL.vi_beta - sogiPLL.vi_alpha * cos_theta;
		u_Viq = sogiPLL.vi_beta * cos_theta + sogiPLL.vi_alpha * sin_theta;

		//======================Without SOGI Id-Iq=====================//
		u_Id = sin_theta_new * sogiPLL.i_beta - sogiPLL.i_alpha * cos_theta_new;
		u_Iq = sogiPLL.i_beta * cos_theta_new + sogiPLL.i_alpha * sin_theta_new;

		//==============================PLL-PI==========================//
		sogiPLL.ylf_curr = sogiPLL.ylf_prev + B0_LPF * new_Vq_curr +
				B1_LPF * new_Vq_prv;

		sogiPLL.ylf_curr = max(sogiPLL.ylf_curr, LPF_MAX_LIM);
		sogiPLL.ylf_curr = min(sogiPLL.ylf_curr, LPF_MIN_LIM);

		sogiPLL.wo = NOMINAL_FREQUENCY + sogiPLL.ylf_curr;

		freq = sogiPLL.wo;

		sogiPLL.theta_curr = sogiPLL.theta_prv + (sogiPLL.wo * kSampling_Time);
		if (sogiPLL.theta_curr >= 1)   {
			sogiPLL.theta_curr = 0;
		}

		theta_x = (kTwo_Pi * sogiPLL.theta_curr);

		new_Vq_prv = new_Vq_curr;
		sogiPLL.ylf_prev = sogiPLL.ylf_curr;
		sogiPLL.theta_prv = sogiPLL.theta_curr;

		sin_theta = arm_sin_f32(theta_x);
		cos_theta = arm_cos_f32(theta_x);

//		sin_theta_new = arm_sin_f32(theta_x-0.095); //0.33
//		cos_theta_new = arm_cos_f32(theta_x-0.095); //0.33
		sin_theta_new = arm_sin_f32(theta_x); //0.33
		cos_theta_new = arm_cos_f32(theta_x); //0.33
//========================Current Loop Controller==========================//
		vgd = u_Vd * 330;
		vgq = u_Vq * 330;

		Id_mea = u_Id;
		Iq_mea = u_Iq;

//		ema_Id = 0.000166 * Id_mea + 0.999833 * ema_Id;
//		ema_Iq = 0.000166 * Iq_mea + 0.999833 * ema_Iq;

		ema_Id = 0.999833 * Id_mea + 0.000166 * ema_Id;
		ema_Iq = 0.999833 * Iq_mea + 0.000166 * ema_Iq;


		err_Vdc_c = 420 - ema_vdc;
//		pi_Vdc_c = pi_Vdc_prv + 0.001341215 * err_Vdc_c - 0.00134121 * err_Vdc_prv ;
		pi_Vdc_c = pi_Vdc_prv + 0.007341215 * err_Vdc_c - 0.007341 * err_Vdc_prv ;


//		id_ref = pi_Vdc_c;
		id_ref = -0;
//		id_ref = 0;
		iq_ref = 0;
		err_u_Id = id_ref - Id_mea;
		err_u_Iq = iq_ref - ema_Iq;

		pi_u_Id = pi_id_prv + 0.1341215 * err_u_Id - 0.1341104 * err_id_prv ;  //5A with CC
		pi_u_Iq = pi_iq_prv + 0.13412115 * err_u_Iq - 0.13411 * err_iq_prv ;

		pi_id_prv = pi_u_Id;
		pi_iq_prv = pi_u_Iq;
		err_id_prv = err_u_Id;
		err_iq_prv = err_u_Iq;
		pi_Vdc_prv = pi_Vdc_c;
		err_Vdc_prv = err_Vdc_c;

		vdd = pi_u_Id + vgd;
		vqq = pi_u_Iq  + vgq;
//		vdd = (0.25 *  u_Id) + vgd + pi_u_Id;
//		vqq = 0;
      //============================derating========================================//
//		if(realTemp > 65) {
//			id_ref = id_ref * 0.8;
//		}
		 //======================================================//
		//======================removed id=======================//
		//		sqr_vdd = vdd * vdd;
		//		sqr_vqq = vqq * vqq;
		//		float mag  = sqrtf(sqr_vdd + sqr_vqq);
		////		thetaN = arm_sin_f32(theta_x - 0.098 + atan(vqq/vdd));
		//		thetaN = arm_sin_f32(theta_x - 0.098 + asinf(vqq / mag));
		//		Sref = mag * thetaN;
				//===================vdd<0=================//
		//		float mag_inv = (mag > 1e-6f) ? 1.0f / mag : 1.0f;
		//
		//		thetaN = arm_sin_f32(theta_x - 0.098f) * (vdd * mag_inv) +
		//		         arm_cos_f32(theta_x - 0.098f) * (vqq * mag_inv);
	//==========================================//
		Sref =  (-cos_theta_new * vgd + sin_theta_new * vgq);
 //   	Sref =  (-cos_theta_new * vdd + sin_theta_new * vqq);
		Sref_AT = Sref / ema_vdc; //Vdc_real

		//=====================run================================//
		// Bipolar PWM Generation
		Duty_A = (uint16_t)((1 + Sref_AT) * MAX_TIM_COUNT);
		f_mod = rvg_peak/ema_vdc;
		if(ema_vdc >= 500) {
			close_system();
		}

		//==================================================================//
		 if(Vpv_real >= 110 && current_cycle > 100 &&
				 !pwm_stopped &&
				 f_mod < Fmod_Max && f_mod >  Fmod_Min)
		 {
			//================== Bipolar PWM ====================//
			HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
			HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
			HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
			HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
			__HAL_TIM_MOE_ENABLE(&htim1);

			__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, Duty_A);
			__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, Duty_A);
			phase_calculation = SET;
			//================== Relay ON code ====================//
//			if(current_cycle >= 400) {
//				gpio_pin_set("Relay1L");
//				gpio_pin_set("Relay4N");
//
//				s_flag = SET;
//			 }

			//========================================================//
		}
		 if (++sample_counter >= SAMPLE_COUNT) {
			sample_counter = 0;

			Avg_vg = sum_Vg * INV_SAMPLE_COUNT;
			Avg_vi = sum_Vi * INV_SAMPLE_COUNT;
			Avg_iLf3 = sum_ig * INV_SAMPLE_COUNT;
			Avg_temp = sum_Temp * INV_SAMPLE_COUNT;
			arm_sqrt_f32(Avg_vg, &Vg_rms);
			arm_sqrt_f32(Avg_vi, &Vi_rms);
			arm_sqrt_f32(Avg_iLf3, &Igg_rms);

			// Calculate EMA and peak values
			EMA_vg = 0.1f * Vg_rms + 0.9f * EMA_vg;
			Vg_peak = EMA_vg * 1.414 * 325.0f;
			EMA_vi = 0.1f * Vi_rms + 0.9f * EMA_vi;
			Vi_peak = EMA_vi * 1.414f * 325.0f;

			real_vg = (uint16_t)(EMA_vg + cast_const);
			real_vi = (uint16_t)(EMA_vi + cast_const);
//				real_ig = (uint16_t)(ema_ig + cast_const);

			rvg_peak = (uint16_t)(Vg_peak + cast_const);
			rvi_peak = (uint16_t)(Vi_peak + cast_const);
//				rig_peak = (uint16_t)(ig_peak + cast_const);

			 realTemp = (uint16_t)(Avg_temp * TMPcoff - TMP_incpt);

			sum_Vg = 0.0f;
			sum_Vi = 0.0f;
			sum_ig = 0.0f;
			sum_Temp = 0.0f;
			if(cycle_count_active) {
				current_cycle++;
			}

			vpv_value   = Vpv_real;  // Example: 230.5V
			ipv_value   = r_vdc;   // Example: 5.75A
			vac_value   = rvg_peak;  // Example: 220.0V
			iac_value   = Igg_rms;  // Example: 10.25A
			temp1_value = realTemp;   // Example: 25.3°C
			temp2_value = 28.7;
		} else {
			sum_Vg += instant_vg * instant_vg;
			sum_Vi += instant_vi * instant_vi;
			sum_ig += sogiPLL.i_alpha * sogiPLL.i_alpha;
			sum_Temp += temp;
		}
	  }

	 if(phase_calculation) {
//		phase_diff = (sogiPLL.v_alpha * sogiPLL.i_beta -
//						sogiPLL.v_beta * sogiPLL.i_alpha)
//						/ (Vg_peak * sqrtEqCurr);
	 }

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
