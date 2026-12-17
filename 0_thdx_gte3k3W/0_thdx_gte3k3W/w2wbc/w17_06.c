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
#include "spll_sogi.h"
#include "sys_const.h"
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

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define 	FLT_OVR_RNG 	(1U << 0)

#define 		NO_FLTS              	0
#define 		MEAS_FAULT_EVT_MFLT  	1
#define 		MEAS_FAULT_VPV_LOW   	2
#define 		MEAS_FAULT_RVG_HIGH  	3
#define 		MEAS_FAULT_RVG_LOW   	4
#define 		PWM_FAULT_FMOD_HIGH     5
#define 		PWM_FAULT_FMOD_LOW      6

#define 	Request_VPV   	0x01  // Photovoltaic Voltage
#define 	Request_IPV   	0x02  // Photovoltaic Current
#define 	Request_VAC   	0x03  // AC Voltage
#define 	Request_IAC   	0x04  // AC Current
#define 	Request_TEMP1 	0x05  // Temperature 1
#define 	CNNT_TO_GRID 	0x06  // grid connection
#define 	FLT_ACTIVE		0x07  // flt active
#define		FLT_ACTIVE_SW	0x08  // sw faut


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
static uint8_t boost_req = 0, flt_live = 0;
uint8_t  system_state = 0, fault_code = 0;
uint32_t startup_ms_accum = 0;
//=====================Global const========================//
static const uint16_t gVgMax = 396, gVgMin = 254;
static const uint32_t fltMax = 0xFFFF;
static const uint16_t gDC_Offset = 33960;
static const uint16_t gSampleCount = 400;
static const float gTempCoff = 0.0016f, gTempIncpt = -25.0f;
const static uint16_t kVpvMin = 50;
const static uint16_t kPrChgMax = 500;


static const float kAdcScale  = 0.0000503f;
const static float kAdcScIg = 0.000915f, kAdcScIpv = 0.00036f;
static const float kFmod_Max = 0.92f;
const static float kFmod_Min = 0.2f;
static const float kSqrt2 = 1.414f;


const static float gAC_SenGain = 322.0f;
const static float gDcScale = 0.0101f, gCal_Intcpt = -20.0f;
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
float ilk_c = 0, temp = 0.0f, ilkg = 0.0f;
float realTemp = 0;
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
//static const float kp_nl = 0.0006390936f, ki_nl = 0.086364f;
//static const float Kb = 0.3f,  KhalfTs = 0.000025f;
static const float kp_nl = 0.0006390936f, ki_nl = 0.086364f;
static const float Kb = 0.8f,  KhalfTs = 0.000025f;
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
float ea_curr = 0.0f, ea_prev = 0.0f, ea_prev_prev = 0.0f;
float PR_a_curr = 0.0f, PR_a_prev = 0.0f, PR_a_prev_prev = 0.0f;
float eb_curr = 0.0f, eb_prev = 0.0f, eb_prev_prev = 0.0f;
float PR_b_curr = 0.0f, PR_b_prev = 0.0f, PR_b_prev_prev = 0.0f;
//float Ig_ema =0.0f;
float ec_curr = 0.0f, ec_prev = 0.0f, ec_prev_prev = 0.0f;
float PR_c_curr = 0.0f, PR_c_prev = 0.0f, PR_c_prev_prev = 0.0f;
float ed_curr = 0.0f, ed_prev = 0.0f, ed_prev_prev = 0.0f;
float PR_d_curr = 0.0f, PR_d_prev = 0.0f, PR_d_prev_prev = 0.0f;
float ef_curr = 0.0f, ef_prev = 0.0f, ef_prev_prev = 0.0f;
float PR_f_curr = 0.0f, PR_f_prev = 0.0f, PR_f_prev_prev = 0.0f;
float eg_curr = 0.0f, eg_prev = 0.0f, eg_prev_prev = 0.0f;
float PR_g_curr = 0.0f, PR_g_prev = 0.0f, PR_g_prev_prev = 0.0f;
float eh_curr = 0.0f, eh_prev = 0.0f, eh_prev_prev = 0.0f;
float PR_h_curr = 0.0f, PR_h_prev = 0.0f, PR_h_prev_prev = 0.0f;
float Pold = 0.0f, Pnew = 0.0f;
float dead_d = 0.0f;

float id_comp = 0.0f, id_comp_prv = 0.0f, iq_comp = 0.0f,iq_comp_prv = 0.0f;
float err_Id_comp = 0.0f, err_Iq_comp = 0.0f, pi_id_est = 0.0f;
float pi_id_est_prv = 0.0f, pi_iq_est = 0.0f;
float pi_u_Iq_new = 0.0f, pi_iq_prv_new = 0.0f,pi_iq_est_prv= 0.0f;
float pi_id_prv_new = 0.0f, pi_u_Id_new = 0.0f;
float err_Id_comp_prv = 0.0f, err_Iq_comp_prv = 0.0f;
//=============Outer Voltage Controller Gains================//
float err_Vdc_c = 0, err_Vdc_prv, pi_Vdc_c = 0, pi_Vdc_prv = 0;
//===========================MPPT Variables=================//
static const float kDmin = 0.1f;
static const float kDmax = 0.95f;
static const float del_V = 0.8f; // 0.5f

//float err_Vpv = 0;
float err_Vpv_prv = 0.0f, vref_x = 0.0f, Ppv = 0.0f;
float lpf_Vpvo1 = 0.0f, lpf_Ipvo1 = 0.0f;
float  lpf_Vdco1 = 0.0f, Vdc = 0.0f;
float PpvReal = 0.0f, lpf_Ppvo1 = 0.0f;
//float dP = 0.0f;
//===========================LPF Variables======================//
float IpvReal = 0.0f, lpf_Ipv = 0.0f;
//float dV = 0.0f, dI = 0.0f;
float V_prev = 0.0f, I_prev = 0.0f;
float kDnew = 0.0f, cond = 0.0f;
static float kDold = 0.05f; //0.1f
//===================Communication=======================//
static char uartTxBuffer[50];
uint32_t data_hex = 0;
uint8_t id = 0;
uint8_t requestreceived = 0,isSent = 0;

float vpv_value   = 0.0f;  // Example: 230.5V
float ipv_value   = 0.0f;  // Example: 5.75A
float vac_value   = 0.0f;  // Example: 220.0V
float iac_value   = 0.0f;  // Example: 10.25A
float temp1_value = 0.0f;  // Example: 25.3°C
float temp2_value = 0.0f;  // Example: 28.7°C
//==========Temprature & Derating===================//
float Real_temp = 0.0f;
uint16_t Temprature = 0;
//====================================================//
//====================================================//
uint8_t stbl_cnt = 0, mppt_en =0, vref_en = 0;
uint8_t mpp_en = 0, meas_stbl = 0;
uint16_t hld_stbl = 0;

//=========================new======================//
static uint8_t  therm_state   = 0;
static uint16_t temp_timer    = 0;
static float    applied_duty  = 0.0f;
static float    derate_target = 0.0f;


uint16_t pk_srch = 0;
uint8_t cnnt_grd = 0, pwm_strt = 0;

//===========================================//
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */
void gpio_pin_set(const char* name);
void gpio_pin_reset(const char* name);
//float mpp_Inc_cond(float V, float I);
//float mppt_cb(float V, float I, float duty);
float mppt_cb(float V, float I);
__attribute__((always_inline)) static inline void safety_shutdown(void);
//static inline bool measurement_ok(uint32_t eventMflt);
//static inline bool pwm_ok(uint32_t events_flt, uint32_t eventMflt);
static inline uint8_t meas_ok(uint32_t eventMflt);
static inline uint8_t pwm_ok(uint32_t events_flt, uint32_t eventMflt);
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

	} else if (id == CNNT_TO_GRID) {

		data_hex = relays_closed;
		int size = sprintf(uartTxBuffer, "CNNT_TO_GRID= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;

	} else if (id == FLT_ACTIVE) {
		data_hex = flt_active;
		int size = sprintf(uartTxBuffer, "FLT_ACTIVE= 0x%1X\n", (unsigned int) data_hex);
		HAL_UART_Transmit_IT(&huart1, (uint8_t*)uartTxBuffer, (size_t)size);
		data_hex = 0;
	} else if (id == FLT_ACTIVE_SW) {
			data_hex = flt_active;
			int size = sprintf(uartTxBuffer, "FLT_ACTIVE= 0x%1X\n", (unsigned int) data_hex);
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


//static inline bool measurement_ok(uint32_t eventMflt)
//{
//    return (eventMflt == 0) &&
//           (Vpv_R > kVpvMin) &&
//           (rvg_peak <= gVgMax) &&
//           (rvg_peak > gVgMin);
//}


static inline uint8_t meas_ok(uint32_t eventMflt)
{
    if (eventMflt != 0)
        return MEAS_FAULT_EVT_MFLT;

    if (Vpv_R <= kVpvMin)
        return MEAS_FAULT_VPV_LOW;

    if (rvg_peak > gVgMax)
        return MEAS_FAULT_RVG_HIGH;

    if (rvg_peak <= gVgMin)
        return MEAS_FAULT_RVG_LOW;

    return NO_FLTS;
}


//static inline bool pwm_ok(uint32_t events_flt, uint32_t eventMflt)
//{
//    return (events_flt == 0U) &&
//    		measurement_ok(eventMflt) &&
//           (f_mod < kFmod_Max) &&
//           (f_mod > kFmod_Min);
//}


static inline uint8_t pwm_ok(uint32_t events_flt, uint32_t eventMflt)
{
    if (events_flt != 0U)
        return MEAS_FAULT_EVT_MFLT;

    uint8_t meas_result = meas_ok(eventMflt);
    if (meas_result != NO_FLTS)
        return meas_result;

    if (f_mod >= kFmod_Max)
        return PWM_FAULT_FMOD_HIGH;

    if (f_mod <= kFmod_Min)
        return PWM_FAULT_FMOD_LOW;

    return NO_FLTS;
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


float boost_cb(float vdc_ref, float vdc_val, float *duty_prv, float *erboost_prv,
                    float kp_n, float ki_n, float Kb_e) {

  float erboost_c = vdc_ref - vdc_val;
  float delta_e = erboost_c - *erboost_prv;
  float sum_e = erboost_c + *erboost_prv;
  float duty_boostc_uclmp = *duty_prv + kp_n * delta_e + KhalfTs * ki_n * sum_e;
  float duty_clamped = fmaxf(0.001f, fminf(0.5f, duty_boostc_uclmp));
  float anti_windup = Kb_e * (duty_clamped - duty_boostc_uclmp);
  *duty_prv = duty_clamped + anti_windup;
  *erboost_prv = erboost_c;

  return duty_clamped;
}

//===============New=================================//
//static inline uint8_t pwr_up(float V, float I)
//{
//    Pnew = V * I;
//    Pold = V_prev * I_prev;
//    dP   = Pnew - Pold;
//
//    if (Pnew < 200.0f)
//    {
//        kDnew += 0.0001f;
//        return 1U;
//    }
//    return 0U;
//}


//static inline void run_inc_cond(float V, float I)
//{
//    if (dP == 0.0f)
//    {
//    	vref_x = (dI > 0.0f) ? (V_prev + del_V) : (V_prev - del_V);
//    }
//    else
//    {
//        float cond = (I / V) + (dI / dV);
//
//        if      (cond == 0.0f) { vref_x = V_prev;         }
//        else if (cond >  0.0f) { vref_x = V_prev + del_V; }
//        else                   { vref_x = V_prev - del_V; }
//    }
//}


//float mppt_cb(float V, float I)
//{
//    dV = V - V_prev;
//    dI = I - I_prev;
//
//    if (!pwr_up(V, I))
//    {
//    	run_inc_cond(V, I);
//
////    	if (pk_srch >= 2000 && pk_srch < (2000 + 3U))
////        {
////    		vref_x      = 0.8f * V;
////        } else {
////        	 run_inc_cond(V, I);
////        }
//
//        err_Vpv = vref_x - V;
//        kDnew   = kDold + b1 * err_Vpv + b2 * err_Vpv_prv;
//    }
//
//    if (kDnew > kDmax) kDnew = kDmax;
//    if (kDnew < kDmin) kDnew = kDmin;
//
//
//    V_prev      = V;
//    I_prev      = I;
//    kDold       = kDnew;
//    err_Vpv_prv = err_Vpv;
//
//    return kDnew;
//}


static inline uint8_t pwr_up(float V, float I,
                              float Vprev, float Iprev,
                              float *dP_out)
{
    const float P_new = V * I;
    const float P_old = Vprev * Iprev;

    *dP_out = P_new - P_old;

    if (P_new < MPPT_P_THRESH)
    {
        kDnew += kDinit;
        return 1U;
    }
    return 0U;
}


float run_inc_cond(float V, float I,
                   float Vprev, float Iprev,
                   float dP, float dV, float dI)
{
    float vref;

    if (dP == 0.0f)
    {
    	vref = (dI > 0.0f) ? (V_prev + del_V) : (V_prev - del_V);
    } else {
	   float cond = (I / V) + (dI / dV);

	   if      (cond == 0.0f) { vref = V_prev;         }
	   else if (cond >  0.0f) { vref = V_prev + del_V; }
	   else                   { vref = V_prev - del_V; }
   }

    return vref;
}


float mppt_cb(float V, float I)
{
    float dP = 0.0f;
    float dV = V - V_prev;
    float dI = I - I_prev;

    uint8_t pwr_lw = pwr_up(V, I, V_prev, I_prev, &dP);

    if (!pwr_lw)
    {
        vref_x = run_inc_cond(V, I, V_prev, I_prev, dP, dV, dI);

        const float err = vref_x - V;
        kDnew       = kDold + b1 * err + b2 * err_Vpv_prv;
        err_Vpv_prv = err;
    }

    if (kDnew > kDmax) kDnew = kDmax;
    if (kDnew < kDmin) kDnew = kDmin;

    V_prev = V;
    I_prev = I;
    kDold  = kDnew;
//    err_Vpv_prv = (vref_x - V);

    return kDnew;
}
//=======================================================//
//===============================================//
__attribute__((always_inline)) static inline void safety_shutdown(void) {
	HAL_GPIO_WritePin(Relay1L_GPIO_Port, Relay1L_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(Relay4N_GPIO_Port, Relay4N_Pin, GPIO_PIN_RESET);
	stop_pwm();
	flt_active = (fltMax & fltNum);
	test_flag = SET;
	cnnt_grd = 0;
	pwm_strt = 0;
	mppt_en = 0;
	stbl_cnt = 0;
}


static inline void config_Timers(void) {
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
}

static inline void rst_sys(void) {
	cnnt_grd = 0;
	pwm_strt = 0;
	mppt_en = 0;
	stbl_cnt = 0;
	startup_ms_accum = 0;
	boost_duty = 0.0f;
	erboost_p = 0.0f;
	duty_boostp = 0.0f;
	spll_sogi_reset(&pll);
	boost_req = 0;
	kDold = 0.0f;
	relays_closed = 0;
	duty_a = 0.0f;
	pi_Vdc_clamped = 0.0f;
	vdd = 0.0f;
	vqq = 0.0f;
	k_faults = 0, g_faults = 0;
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
	float Ilk_buff[gSampleCount];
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
  HAL_UART_Receive_IT(&huart1, &id, sizeof(id));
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
      Vpv_R =  adc3Buffer[0] * gDcScale + gCal_Intcpt;
      Vdc_R =  adc3Buffer[2] * gDcScale + gCal_Intcpt;
      Ipv_R = adc3Buffer[1] * kAdcScIpv;
      ilk_c = adc3Buffer[3] * 0.0165f - 550;

      instVg = (adc1Buffer[0]  - gDC_Offset) * kAdcScale ;
      inst_Igg = (adc1Buffer[1] - gDC_Offset) * kAdcScIg; //  0.0009f
      instVi = (adc1Buffer[2] - gDC_Offset) * kAdcScale;

      temp = adc1Buffer[4] * gTempCoff + gTempIncpt;

      //============================= LPF ============================//
      real_pv = 0.9998 * lpf_Vpvo1 + 0.00019996 * Vpv_R;
      IpvReal = 0.9998 * lpf_Ipvo1 + 0.00019996 *Ipv_R;
      Vdc = 0.9998 * lpf_Vdco1 + 0.00019996 * Vdc_R;

      lpf_Vpvo1 =  real_pv;
      lpf_Ipvo1 = IpvReal;
      lpf_Vdco1 = Vdc;

      //=============================LPF==========================//
      actVdc = 0.9998 * Vdc_R + 0.00019996 * actVdc;


      r_pv = (uint16_t) (real_pv + cast_const);
      r_vdc = (uint16_t) (actVdc + cast_const);


      Vg_buff[gSampleCntr] = instVg;
      Vi_buff[gSampleCntr] = instVi;
      Igg_buff[gSampleCntr] = inst_Igg;
      Temp_buff[gSampleCntr] = temp;
      Ilk_buff[gSampleCntr] = ilk_c;
      gSampleCntr++;

      if(gSampleCntr >= gSampleCount) {
    	  meas_stbl = 1;

        if(!cycleCnt_active && meas_stbl) {
          active_cycle++;
          if(active_cycle >= 200) {
        	  pwm_strt = 1;
          }

          if(active_cycle >= 400) {
        	  cnnt_grd = 1;
          }
        }

        if (system_state == 1) {
			startup_ms_accum += 20;
		}

        if(relays_closed) {
		 if(!stbl_cnt) { hld_stbl++;}
		 if(hld_stbl >= 400) {
		   mppt_en = 1;
		   stbl_cnt = 1;
		 }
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
        arm_mean_f32(Ilk_buff, gSampleCount, &ilkg);

        gSampleCntr = 0;
        vpv_value   = r_pv;
        ipv_value   = IpvReal;
        vac_value   = rvg_peak * 0.707;
        iac_value   = Igg_rms;
        temp1_value = Real_temp;
      }

      uint8_t result = meas_ok(k_faults);
      fault_code = result;


      if (system_state == 0) {
      		   if (meas_stbl && result == NO_FLTS) {
      			   system_state = 1;
      			   startup_ms_accum = 0;
      		   }
      	   }
      	   else if (system_state == 1) {
      		   if (result != NO_FLTS) {
      			   safety_shutdown();
      			   system_state = 0;
      			   rst_sys();
      		   }

      		   if (startup_ms_accum > 10000) {
      			   system_state = 2;
//      			   cycleCnt_active = 1;
      			   active_cycle = 0;
      			   cnnt_grd = 0;
      			   pwm_strt = 0;
      		   }
      	   }
      	   else if (system_state == 2)
      	   {
      		   if (result != NO_FLTS)  {
      			   safety_shutdown();
      			   spll_sogi_reset(&pll);
      			   system_state = 3;
      		   } else  {
      			  //====================Boost Converter=================//
				  if(real_pv <= 415) {boost_req = 1;}
				  //==================new=============================//
				  if (!mppt_en && boost_req)
				  {
					  boost_duty  = boost_cb(kVdcRef, r_vdc, &duty_boostp,
											 &erboost_p, kp_nl, ki_nl, Kb);
					  kDnew       = boost_duty;
					  therm_state = 0;
					  temp_timer  = 0;
				  } else {
					  boost_req = 0;

					  if (therm_state == 0)
					  {
						  applied_duty = mppt_cb(real_pv, IpvReal);

						  if (Real_temp > TEMP_HIGH)
						  {
							  if (++temp_timer >= TEMP_COUNT)
							  {
								  derate_target = applied_duty * 0.5f;
								  therm_state   = 1;
								  temp_timer    = 0;
							  }
						  } else {temp_timer = 0;}
					  } else if (therm_state == 1) {
						  applied_duty -= STEP_DOWN;
						  if (applied_duty <= derate_target)
						  {
							  applied_duty = derate_target;
							  therm_state  = 2;
						  }
						  if (Real_temp <= TEMP_LOW)
							  therm_state = 3;
					  } else if (therm_state == 2) {
						  if (Real_temp <= TEMP_LOW)
							  therm_state = 3;
					  } else {
						  float mppt_target = mppt_cb(real_pv, IpvReal);
						  applied_duty += STEP_UP;

						  if (applied_duty >= mppt_target)
						  {
							  applied_duty = mppt_target;
							  therm_state  = 0;
							  temp_timer   = 0;
						  }
						  if (Real_temp > TEMP_HIGH)
						  {
							  derate_target = applied_duty * 0.5f;
							  therm_state   = 1;
						  }
					  }

					  boost_duty = applied_duty;
					  kDnew = boost_duty;
				  }

				  //====================================================//
				   duty_boost = (uint16_t)(boost_duty * DC_DC_PERIOD);
				   if(Vdc >= kPrChgMax)  {
					 HAL_TIM_PWM_Stop(&htim8, TIM_CHANNEL_1);    //  To switch OFF the pre-charger circuit
				   } else  {
					 HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
					 __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, duty_boost);
				   }

				  if(result != NO_FLTS) {
					 safety_shutdown();
					 fault_code = result;
				  }
				  //=======================Alpha-beta domain Vg===============//
				  spll_sogi_coeff_calc(&pll);
				  spll_sogi_run(&pll, instVg);

				  sinNew =  pll.sine;
				  cosNew = pll.cosine;

				  theta_x = pll.theta;
				  //================Alpha-beta domain Ig===================//
				  spll_sogi_runCurr(&pll, inst_Igg, sinNew, cosNew);
				  //===================PLL_Theta=================//

				   sine_new = arm_sin_f32(theta_x); //0.33
				   cosine_new = arm_cos_f32(theta_x); //0.33

				  // ==================Current Loop Controller================//
				   vgd = pll.u_D[0] * 328;
				   vgq = pll.u_Q[0] * 328;

				   Id_mea = pll.u_iD[0];
				   Iq_mea = pll.u_iQ[0];


				   ea_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- inst_Igg;

				   PR_a_curr = a11 * ea_curr + a12 * ea_prev + a13 * ea_prev_prev +
								   a14 * PR_a_prev + a15 * PR_a_prev_prev;

				   ea_prev_prev = ea_prev;
				   ea_prev = ea_curr;
				   PR_a_prev_prev = PR_a_prev;
				   PR_a_prev = PR_a_curr;

				   eb_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- inst_Igg;

				   PR_b_curr = b11 * eb_curr + b12 * eb_prev + b13 * eb_prev_prev +
							   b14 * PR_b_prev + b15 * PR_b_prev_prev;

				   eb_prev_prev = eb_prev;
				   eb_prev = eb_curr ;
				   PR_b_prev_prev = PR_b_prev;
				   PR_b_prev = PR_b_curr;


				   ec_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- inst_Igg;

				   PR_c_curr = c11 * ec_curr + c12 * ec_prev + c13 * ec_prev_prev +
								   c14 * PR_c_prev + c15 * PR_c_prev_prev;

				   ec_prev_prev = ec_prev;
				   ec_prev = ec_curr ;
				   PR_c_prev_prev = PR_c_prev;
				   PR_c_prev = PR_c_curr;

				   ef_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- inst_Igg;

				   PR_f_curr = f11 * ef_curr + f12 * ef_prev + f13 * ef_prev_prev +
							   f14 * PR_f_prev + f15 * PR_f_prev_prev;

				   ef_prev_prev = ef_prev;
				   ef_prev = ef_curr ;
				   PR_f_prev_prev = PR_f_prev;
				   PR_f_prev = PR_f_curr;

				   ed_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- inst_Igg;


				   PR_d_curr = d11 * ed_curr + d12 * ed_prev + d13 * ed_prev_prev +
							   d14 * PR_d_prev + d15 * PR_d_prev_prev;

				   ed_prev_prev = ed_prev;
				   ed_prev = ed_curr ;
				   PR_d_prev_prev = PR_d_prev;
				   PR_d_prev = PR_d_curr;

				   eg_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- inst_Igg;

				   PR_g_curr = g11 * eg_curr + g12 * eg_prev + g13 * eg_prev_prev +
							   g14 * PR_g_prev + g15 * PR_g_prev_prev;

				   eg_prev_prev = eg_prev;
				   eg_prev = eg_curr ;
				   PR_g_prev_prev = PR_g_prev;
				   PR_g_prev = PR_g_curr;

				   eh_curr = (-Id_mea*cosine_new + Iq_mea * sine_new)- inst_Igg;

				   PR_h_curr = h11 * eh_curr + h12 * eh_prev + h13 * eh_prev_prev +
							   h14 * PR_h_prev + h15 * PR_h_prev_prev;

				   eh_prev_prev = eh_prev;
				   eh_prev = eh_curr ;
				   PR_h_prev_prev = PR_h_prev;
				   PR_h_prev = PR_h_curr;

//				   float PR_aa_curr = kN1 * PR_a_curr;
//				   float PR_bb_curr = kN1 * PR_b_curr;
//				   float PR_ff_curr = kN2 * PR_f_curr;
//				   float PR_dd_curr = kN2 * PR_d_curr;
//				   float PR_gg_curr = kN2 * PR_g_curr;
//				   float PR_hh_curr = kN2 * PR_h_curr;

				   err_Vdc_c = kVdcRef - Vdc;
				   pi_Vdc_unclmp = pi_Vdc_prv + b7 * err_Vdc_c + b8 * err_Vdc_prv;

				   pi_Vdc_clamped = fmaxf(-20.0f, fminf(20.0f, pi_Vdc_unclmp));
				   anti_windup_Vdc = 0.9 * (pi_Vdc_clamped - pi_Vdc_unclmp);
				   pi_Vdc_prv = pi_Vdc_clamped + anti_windup_Vdc;
				   err_Vdc_prv = err_Vdc_c;


				   if(relays_closed){
					  id_ref = pi_Vdc_clamped;
				   } else {
					 id_ref = -0;
				   }


				   iq_ref = -0.0f;
				   err_u_Id = id_ref - Id_mea;
				   //err_u_Id = id_ref - ema_Id;
				   err_u_Iq = iq_ref - Iq_mea;
				   //err_u_Iq = iq_ref - ema_Iq;

				   pi_u_Id = pi_id_prv + b3 * err_u_Id +  b4 * err_id_prv ;  //Working with Vdc 420
				   pi_u_Iq = pi_iq_prv + b5 * err_u_Iq + b6 * err_iq_prv ;


				   id_comp = ob1 * id_comp_prv + ob2 * pi_u_Id +  ob3 * pi_id_prv ;
				   iq_comp = ob1 * iq_comp_prv + ob2 * pi_u_Iq +  ob3 * pi_iq_prv ;

				   err_Id_comp = id_comp - Id_mea;
				   err_Iq_comp = iq_comp - iq_ref;

				   if(mppt_en) {
					  pi_id_est =  pi_id_est_prv + ob7 * err_Id_comp + ob8 * err_Id_comp_prv ;
					  pi_iq_est =  pi_iq_est_prv + ob7 * err_Iq_comp + ob8 * err_Iq_comp_prv;
				   } else {
					  pi_id_est = -0;
					  pi_iq_est = -0;
				   }

				   pi_id_prv = pi_u_Id;
				   pi_iq_prv = pi_u_Iq;
				   err_id_prv = err_u_Id;
				   err_iq_prv = err_u_Iq;

				   id_comp_prv  = id_comp;
				   iq_comp_prv  = iq_comp;
				   pi_id_est_prv  = pi_id_est;
				   pi_iq_est_prv  = pi_iq_est;
				   err_Id_comp_prv = err_Id_comp;
				   err_Iq_comp_prv = err_Iq_comp;

				   dead_d = Vdc * cmp;

				   vdd = pi_u_Id + vgd + lw1 * Iq_mea + lw2 * Id_mea +
						   pi_id_est - dead_d;
				   vqq = pi_u_Iq  + vgq + lw1 * Id_mea + lw2 *Iq_mea +
						   pi_iq_est + dead_d;


				  //============================================//
//				  Sref =  (-cosine_new * vdd + sine_new * vqq) +
//						  	  	  kN1 * PR_a_curr + kN1 * PR_b_curr +
//						  	  	  	   PR_c_curr + kN2 * PR_f_curr + kN2 * PR_d_curr +
//									 kN2 * PR_g_curr + kN2 * PR_h_curr;

				   Sref =  (-cosine_new * vdd + sine_new * vqq) +
							  kN1 * (PR_a_curr + PR_b_curr) +
							 PR_c_curr + kN2 * (PR_f_curr + PR_d_curr +
							  PR_g_curr +  PR_h_curr);

				  Sref_AT = Sref/Vdc;
				  //=====================run======================//
				  // Bipolar PWM Generation
				  duty_a = (uint16_t)((1 + Sref_AT) * MAX_TIM_COUNT);
				  f_mod = vg_peak/Vdc;
				  uint8_t pwmok = pwm_ok(g_faults, k_faults);
				  flt_live = pwmok;

				  //================== Bipolar PWM ====================//
				  if(pwmok == NO_FLTS && pwm_strt) {
					 pwm_start();

					 __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty_a);
					 __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty_a);

					 //================== Relay ON code ====================//
					  if(cnnt_grd) {
						 HAL_GPIO_WritePin(Relay1L_GPIO_Port, Relay1L_Pin, GPIO_PIN_SET);
						 HAL_GPIO_WritePin(Relay4N_GPIO_Port, Relay4N_Pin, GPIO_PIN_SET);

						relays_closed = 1;
					  }
					//==================================== ====================//
				   }
//				  else {
//					 safety_shutdown();
//					 fault_code = pwmok;
//
//				   }
      		   }
      	   } else {
      		   safety_shutdown();
			   system_state = 0;
			   startup_ms_accum = 0;
			   rst_sys();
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
