/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

DAC_HandleTypeDef hdac3;
DAC_HandleTypeDef hdac4;

OPAMP_HandleTypeDef hopamp3;
OPAMP_HandleTypeDef hopamp5;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim8;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM8_Init(void);
static void MX_DAC3_Init(void);
static void MX_OPAMP3_Init(void);
static void MX_DAC4_Init(void);
static void MX_OPAMP5_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#include<math.h>
#include "stdio.h"
#include <string.h>
#include "arm_math.h"
#define MAX_Sample 4000
#define ADC_CHANNELS 5
#define ADC_BUFFER_SIZE 1
#define num_intersection 400
#define Inductor_L 0.00219
//#define DC_offset_cnt 1834.2 //52.885 //1837
#define DC_offset_cnt 1836.2 //~0 phase
#define number_sample 4000
#define Carrier_Period 0.00005 //0.00005
#define K 0.355 //0.568
#define freq 314
#define MC_freq 170000000
#define extra_delta 0.001308000
#define X1 0.011147   //2*K*freq*Carrier_Period
#define Y1 0.00024649 //(freq*Carrier_Period)*(freq*Carrier_Period)

//********************************* Safety***********************************
#define Vpv_Safety 80
#define Vdc_Safety 510
//********************************* Safety***********************************

#define duty_ratio 0.9
#define Vg_calibr 0.6890004296875 //   1.15
//#define Notch_calibr 0.6963654296875     // 0 amp 10ohm
#define NotchVg_calibr 0.5989904296875//0.681000//0.681900096875//0.6900004296875//0.6771000096875 //0.6900004296875 //0.70189004296875//0.6999004296875
#define  NotchVi_calibr 0.682999// 0.683069//0.69012004296875 //0.665169//0.65421004296875   // 0 amp 2.53ohm
//#define Notch_calibr 0.7113654296875
#define Vi_measurement 200
#define synch_time 200
#define Current_measurement 1500
#define Current_calib 19.804
//#define f1_cycle_spwm 30
#define f2_cycl_spwm 32
#define Vdc_ref 450
#define M 0.01
#define Relay_turn_on 3000
#define current_alpha (2/400)
#define Current_iter 2000
#define phase_time_max 0.00002
#define DC_DC_Itr 1150

volatile float Vg_buffer[2] = {0.0, 0.0};
volatile float V_alpha_buffer[2] = {0.0, 0.0};
volatile float Vi_buffer[2] = {0.0, 0.0};
volatile float V_i_fil_buffer[2] = {0.0, 0.0};

float b501 = (X1/(X1+Y1+4));
//float b2 = (-1)*b1;
float a501 = 2*(4-Y1)/(X1+Y1+4);
float a502 = (X1-Y1-4)/(X1+Y1+4);

float Ig_buffer[2] = {0, 0}, Ig_fil_buffer[2] = {0, 0}, V_alpha = 0;

float MPI_2 = 2*M_PI, carrier_freq, carrier_count, omega_grid, diff_time = 0;
float grid_time, frequency;
int start_spwm = 1, third_cycle = 0, stop_third = 0, relay_on = 0, inv_time_count = 0, v_grid_i = 0;
float uwIC2Value_20, uwIC2Value_20_old = 0, uwIC2Value_8, total_freq, time_Vg_1, time_Vi_2, time1;
uint16_t adcBuffer[ADC_CHANNELS * ADC_BUFFER_SIZE], Vpv, Vg, Iac, Ipv, zcd_sum_Vg = 0;

float V_peek, V_dc, I_grid, V_pv, I_pv;
float Avg_V_dc= 0, Avg_V_grid = 0, peek_grid, peek_inv, V_inv_ins;
float add, V_grid_vol, Vi, initial_time = 0, initial_time1 = 0;
float V_grid_vol, V_inv_vol, Notch_Vi_peak;

float sum_vi_notch = 0, Avg_Vi_Notch, Avg_vol, max_Notch_Vi = 0;

int sample = 0, first_time_zcd = 1, first_tm = 0,  Vg_zcd = 0, for_current = 0, zcd_current = 0, crrnt_count = 0;
float sum_vg = 0, sum_vi = 0, Avg_vi, Notch_Vg_count, duty_cycle, duty_cycle1, duty_cycle2, duty_cycle3, delta_time_new, prev_delta, difference_delta;
float Vg_inst, delta_degree, delta_time_us = 0;

int i = 0, first_time, first_zcd = 0;
int w = 0, q = 1, notch = 0;
float sum_valpha = 0, Avg_valpha, Vg_peak, Avg_Vg, Avg_Vi, sintime, time_diff = 0, V_i_Insta, Vi_inst, Vi_current, Vi_prev;
int Notch_fuck_d_Noise = 0, Notch_clean_me = 0, notch_start = 0, notch_1st_tm = 1, start_gen_Vi = 0;
int zcd_first = 1, number_zcd, find_delta = 0, index_Vi = 0, correct_delta = 0, stop_vi_mes = 1, num_currt = 0, for_one_time = 1, siddi_vab = 0;
float cuu_vol, MAX_curr, max_current = 0, current_RMS, idx_current = 0, Req_current = 3.5, ms_crrnt = 0, check_Ig = 0, MuL_fac = 2.65;
uint32_t dacBuffer_grid[ADC_BUFFER_SIZE], dac_vg, dac_vi;
int Vg_zdc = 1, for_1st_current = 1, for_2nd_current = 0, num_current = 0, current = 0, stop_current = 1, aaksh = 0;
float I_g_peak, Ig_inst, I_g_insta, I_g_alpha, Ig_inst_prev = 0, sum_Ig_inst = 0, Vg_rms, Volt_alpha_Insta, Volt_alpha, Volt_alpha_dc_off, Volt_Vi_dc_off, Vi_rms, Vi_peak, diff_vol, I_RMS, current_Max;
float diff_curr, final_time, initial_delta = 0, initial_delta1, diffvol, Mod_Vg, delta, future_duty[400], square_Vi, sum_sogy_Vi = 0;
int for_3rd_current = 1, mod_vg_flag = 0, chamunda = 0, ema_fil = 0, fixed_d, index_d = 30;
float harm_Vg = 0, Sogy_Vg, Act_Vg, ADC_Vg[3] = {0,0,0}, Avg_harm_Vg_offset = 0, sum_harm_Vg_offset = 0, Vg_data, Notch_Vg_peak, Notch_rms, max_Notch_Vol = -10;

int harm_flag = 0, kallu = 0, lallu = 0, phase_diff = 0;
int Dc_1st = 0, measure_phase = 0, no_chnage = 1, total_intersection;
float ab,phase_Vg_Vi_dgr, Vi_value_old, Vi_value, new_index, delta__time_correction, delta_corr_time, f_mod, f_mod_norm;

int DC_DC_ON = 1, initial_DC = 1, increase_delta_V = 0, Vi_meas = 0, chnage_time = 0, Relay_inc = 0, notch_come = 0;

float Old_Vdc_Duty, Nach_DC_Nach = 1, NEW_DC_Link_Vol = 0, diff_Vdc_vol, Vdc_eddfective, time_chnage = 0, delta_time_us_old = 0;
int Make_Relay_on_DC = 0, Make_Relay_on = 0, dc_dc_counter = 0, duty_Tim3, initialize_spwm = 0, fduty = 1, last_Vdc = 1, Vg_stop_timer = 1;
int counter1 = 0, palu = 0, VG_ZCD = 0, DC_DC_Turn_ON = 1, Turn_ON_Relay, initial_VDC = 1, change_nextPhase = 0, F_DELTA = 1, ballu = 0, call_DC_DC_frm_VI = 0;
int dc_on = 0, ZCD = 0, current_change = 0, change_phase = 0, crnt_ph_Itr = 0, current_on = 1, DC_DC_Perfect = 0, check_phase = 0, NO_Turn = 1, NO_Turn_vol = 1, check_Vol_diff = 0;
float avg_current, sum_current = 0, sum_sogy = 0, square_Volt, Avg_sogy, phase_time = 0, Actual_phase_Vg_Vi, diff_degree, zero_degree, diff_peak = 0, diff_VG_Vi_vol = 0;


//int _write(int file, char *ptr, int len)
//{
//	for(int i = 0;i<len;i++)
//	{
//		ITM_SendChar((*ptr++));
//	}
//	return len;
//}

float sum_Vdc = 0, Avg_Vdc, VDC2, New_Vdc_duty, Vdc_Old, do_nothing = 1, dc_dc1_counter = 0, Last_Vdc, initial_cycle, V_pv12, Ki = 0.0082, Kp = 0.00001;;//, K11 = 0.001, 0.001
int DC_Relay_on = 0, z = 0, extra_time = 0, Gen_SPWM = 0, f_1st = 1, average_lelia = 0, integral;
float KI_output, min_duty = 0.15, max_duty = 0.85, error, DC_DC_Avg_limit, Last_Vdc;
int meg = 0, meg1 = 0, meg2 = 0;

int DC_DC_Chalu_ho(float V_pv1, float V_dc1)
{
	sum_Vdc += V_dc1;
	V_pv12 = V_pv1;

	DC_DC_Avg_limit = 500;
	average_lelia++;

	if(average_lelia == DC_DC_Avg_limit)
	{
		Avg_Vdc = sum_Vdc/average_lelia;
		sum_Vdc = 0;
		average_lelia = 0;
		KI_output = 0;
	}

	if(fduty == 1)
	{
		New_Vdc_duty = 0.05; //0.15;//1 - (V_pv1/Vdc_ref); //0.2;//1 - (V_pv1/Vdc_ref);//0.0916431844; //0.0001;
		Old_Vdc_Duty = New_Vdc_duty;

		VDC2 = V_pv1;
		initial_cycle = DC_DC_Itr;//500;//70; //550;
		fduty = 0;
	}
	else
		VDC2 = V_dc1;

	diff_Vdc_vol = fabs((Vdc_ref - VDC2));

	if(diff_Vdc_vol >= 1)
	{
		if(dc_dc_counter >= initial_cycle)
		{
			New_Vdc_duty = New_Vdc_duty + (Kp*(Vdc_ref - Avg_Vdc)) + Ki*KI_output;

			if(New_Vdc_duty < min_duty)
			{
				New_Vdc_duty = min_duty;
				KI_output -= error*0.00002;
			}
			else if(New_Vdc_duty > max_duty)
			{
				New_Vdc_duty = max_duty;
				KI_output -= error*0.00002;
			}
			else
				TIM3->CCR1 = (New_Vdc_duty*3399);

			dc_dc_counter = 1;
		}
		else
		{
			error = (Vdc_ref - VDC2);
			KI_output = KI_output + (Vdc_ref - VDC2)*0.00002;
			dc_dc_counter++;
		}
		return 1;
	}
	else
		return 0;
}

float generate_sweetest_duty_cycle(float time1, float Sogy_Vg1, float harm_Vg1, float V_dc1, float Notch_Vg_peak1)
{
//	duty_cycle = (carrier_freq/2)* (1 + ((Sogy_Vg1)/V_dc1));

	duty_cycle = (carrier_freq/2)*(1 + ((Notch_Vg_peak1*sin(omega_grid*time1))/V_dc1));

	duty_cycle1  = (duty_cycle/carrier_freq);                         // Find the % of Duty Cycle

	if(duty_cycle1 > duty_ratio)
		duty_cycle2  = duty_ratio * carrier_count;

	else if(duty_cycle1 < (1-duty_ratio))
	{
		duty_cycle2  = (1-duty_ratio) * carrier_count;
	}
	else
		duty_cycle2  = duty_cycle1 * carrier_count;                  // Convert the Duty Cycle to count

//	time1 = time1 + Carrier_Period;

	return duty_cycle2;
}

int Off_Vdc_switch;
void close_d_fucking_switches(int Off_Vdc_switch1)
{
	if(Off_Vdc_switch1 == 1)
		HAL_TIM_Base_Stop(&htim3);

	Last_Vdc = Avg_Vdc;

	HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_RESET); // GPIO_PIN_RESET sets the pin low
	HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6, GPIO_PIN_RESET);

	HAL_TIM_Base_Stop_IT(&htim1);      // Stop the timer interrupts
	HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);   // Stop PWM for channel 1
	HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);  // Stop complementary PWM for channel 1
	HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);   // Stop PWM for channel 2
	HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);  // Stop complementary PWM for channel 2

//	third_cycle = 0;
}

float SOGI_filter(float V_info, float *V_curr, float *V_prev)
{
	V_alpha = (b501 * V_info) - (b501 * (*(V_curr + 1))) + (a501 * (*(V_prev+ 0))) + (a502 * (*(V_prev+ 1)));

	*(V_curr + 1) = *(V_curr + 0);
	*(V_curr + 0) = V_info;

	*(V_prev + 1) = *(V_prev + 0);
	*(V_prev + 0) = V_alpha;

	Volt_alpha_Insta = V_alpha + DC_offset_cnt;

	return Volt_alpha_Insta;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if(htim == &htim8)
	{
		uwIC2Value_8 = (float)TIM8->CCR1;

		if(uwIC2Value_8 < 19047)
		{
			total_freq = uwIC2Value_20_old + uwIC2Value_8;
		}
		else
			total_freq = uwIC2Value_8;

		if(uwIC2Value_8 >= 19047 && uwIC2Value_8 <= 21052)
		{
//*********************************** DC DC Part **********************************
			grid_time = total_freq/1000000;
			frequency = 1/grid_time;

			carrier_freq = (grid_time/num_intersection);
			carrier_count = (int)(MC_freq * carrier_freq);

			if(Turn_ON_Relay == 1 && third_cycle == Relay_turn_on)
			{
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_SET);
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_SET);
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6, GPIO_PIN_SET);

				Notch_clean_me = 1;
				change_phase = 1;

				Turn_ON_Relay = 0;

				current_change = 1;
				check_phase = 1;
				check_Vol_diff = 1;
			}

			if(change_nextPhase == 1)
			{
				measure_phase = 1;
			}

			total_intersection = 0;

			if(NEW_DC_Link_Vol == 1)
			{
				NEW_DC_Link_Vol = 0;

				Gen_SPWM = 1;
				Turn_ON_Relay = 1;

				if(stop_third != 1)
					third_cycle++;

				DC_DC_Perfect = 1;
			}


			if(check_phase == 1 && NO_Turn == 1)
			{
				diff_degree = fabs(Actual_phase_Vg_Vi);
				if(diff_degree > 0.00005)
				{
					zero_degree = delta_degree - Actual_phase_Vg_Vi;
					delta_time_us_old = zero_degree*0.000055;
				}
				else
				{
					check_phase = 0;
					NO_Turn = 0;
				}
			}


			if(check_Vol_diff == 1 && NO_Turn_vol == 1)
			{
				diff_VG_Vi_vol = fabs(Notch_Vg_peak - Vi_peak);

				if(diff_VG_Vi_vol >= 0.1)
				{
					diff_peak = diff_peak + (1/Notch_Vg_peak)*(Notch_Vg_peak - Vi_peak);
				}
				else
				{
					check_Vol_diff = 0;
				}
			}
//******************************************** Current_Phase_chnage ********************************
//			if(current_change == 1 && DC_DC_Perfect == 1)
//			{
//				if(crnt_ph_Itr == Current_iter && phase_time <= phase_time_max)
//				{
////					phase_time += 0.000001;
//					crnt_ph_Itr = 0;
//					DC_DC_Perfect = 0;
//
//					current_on = 0;
//
////**************************************** Increase VI Voltage ************************************
//
//				}
//				else
//				{
//					current_on = 1;
//					crnt_ph_Itr++;
//				}
//			}

			sintime = delta_time_us_old + phase_time;

//******************************************** Current_Phase_chnage ********************************

			if(Vg_stop_timer == 1 && VG_ZCD == 1 && Volt_alpha >= DC_offset_cnt && V_i_Insta <= DC_offset_cnt && for_1st_current == 1 && (third_cycle >= 15))
			{
				HAL_TIM_Base_Start(&htim2);
				time_Vg_1 = (float)TIM2->CNT; //(float)__HAL_TIM_GET_COUNTER(&htim2);
				find_delta = 1;
				for_2nd_current = 1;
			}

			if(third_cycle == 3000)
			{
				third_cycle = 3000;
				stop_third = 1;
			}

//			Vi_value_old = Vi_value;

//			if(ms_crrnt == 1 && stop_current == 1)
//			{
//				num_current++;
//				diff_curr = (Req_current - current_Max);
//				if(fabs(diff_curr) >= 0.17)
//				{
//					//difference_delta = fabs((prev_delta - delta_time_new));
//
//					time_diff = time_diff + (0.000001*diff_curr);
//				}
//				else
//				{
//					ms_crrnt = 0;
//					//check_Ig = 0;
//					stop_current = 0;
//				}
//			}



			uwIC2Value_20_old = 0;

			omega_grid = MPI_2*frequency;

			total_freq = 0;

			i = 0;
		}
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
//*********************************** Start DC DC Converter ***************************************
	if(htim == &htim3)
	{
		V_dc = HAL_ADCEx_InjectedGetValue(&hadc1, LL_ADC_INJ_RANK_1)*0.1755;
		V_pv = (HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2) - 55)*0.1755;
		I_pv = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3);

		if(dc_on == 10000)
		{
			if(DC_DC_ON == 1)
			{
	//			if(fabs(Vdc_ref - V_dc) > 0.5 && Nach_DC_Nach == 1)
				if(Nach_DC_Nach == 1)
				{
					Nach_DC_Nach = DC_DC_Chalu_ho(V_pv, V_dc);
				}
				else
				{
	//				Nach_DC_Nach = 0;
					NEW_DC_Link_Vol = 1;
					Nach_DC_Nach = 1;
				}
			}
			dc_on = 10000;
		}
		else
			dc_on++;
	}

	if(htim == &htim1)
	{
//		if(V_pv < Vpv_Safety && Notch_clean_me == 1)
//		{
//			Off_Vdc_switch = 1;
//			close_d_fucking_switches(Off_Vdc_switch);
//		}
//
		if(Vi_rms > 280)
		{
			Off_Vdc_switch = 1;
			close_d_fucking_switches(Off_Vdc_switch);
		}
		if(V_dc > Vdc_Safety && Notch_clean_me == 1)
		{
			Off_Vdc_switch = 1;
			close_d_fucking_switches(Off_Vdc_switch);
		}

		if(third_cycle < 10)
			__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (htim1.Init.Period + 1) * 0.3);

		if(third_cycle > 10 && Dc_1st == 0)
		{
			HAL_TIM_Base_Stop(&htim1);
			__HAL_TIM_SET_COUNTER(&htim1, 0);

			HAL_TIM_Base_Start_IT(&htim1);
			HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
			HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
			HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
			HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);

			Dc_1st = 1;
		}

		if(ema_fil == (number_sample - 1))
		{
			Notch_fuck_d_Noise = 1;
			ema_fil = 0;
		}
		else
			ema_fil++;

		if(Notch_fuck_d_Noise == 1)
		{
			// Convert the ADC value to a float if needed
			Vg_inst = (float)(adcBuffer[1] );

//			Vg_inst_dc_offst = (Vg_inst - 1840.32);
//			sum_vg += Vg_inst_dc_offst*Vg_inst_dc_offst;

			Volt_alpha = SOGI_filter(Vg_inst, Vg_buffer, V_alpha_buffer);
			Volt_alpha_dc_off = (Volt_alpha - DC_offset_cnt);
			square_Volt = Volt_alpha_dc_off*Volt_alpha_dc_off;
			sum_sogy += square_Volt;

//***********************************************************************************************

			if(notch_start == 799)//(number_sample - 1))
			{
//				Avg_Vg = sum_vg/400;
//				Vg_rms = sqrt(Avg_Vg)*0.6830601;
//				Vg_peak = Vg_rms*1.414;

				Avg_sogy = sum_sogy/800; //(number_sample - 1);
				Notch_rms = sqrt(Avg_sogy)*(NotchVg_calibr);
				Notch_Vg_peak = (Notch_rms*1.414);

				sum_sogy = 0;
//				sum_vg = 0;

				notch_start = 0;
				first_zcd = 1;

				notch_come = 1;

				VG_ZCD = 1;
			}
			else
				notch_start++;

	// ****************************** Work For Zero Crossing ***************************************
			Notch_Vg_count = Volt_alpha;

			if(Notch_Vg_count > DC_offset_cnt && first_zcd == 1)
			{
				dac_vg = Volt_alpha;
				start_spwm = Gen_SPWM;
			}
			else {dac_vg = 0;}

			HAL_DAC_SetValue(&hdac3, DAC_CHANNEL_2, DAC_ALIGN_12B_R, dac_vg);

	// ****************************** Generate duty Cycle***************************************
			if(notch_come == 1 && start_spwm == 1)      // After 10 cycle of DC_DC start, third_cycle will be 10.
			{
//				Sogy_Vg = (Volt_alpha - DC_offset_cnt)*Notch_calibr; //0.7017000;//0.6990654296875;//(Vg_calibr);

//				duty_cycle3 = generate_sweetest_duty_cycle(sintime, Sogy_Vg, harm_Vg, Vdc_eddfective, Notch_Vg_peak);


//				duty_cycle = (carrier_freq/2)* (1 + ((((Notch_peak/V_dc))*sin(omega_grid*time))));

				f_mod = (Notch_Vg_peak + diff_peak)/Avg_Vdc;
				f_mod_norm = f_mod*(Vdc_ref/Avg_Vdc);

				duty_cycle = (carrier_freq/2)*(1 + (f_mod_norm*sin(omega_grid*sintime)));


				duty_cycle1  = (duty_cycle/carrier_freq);                         // carrier_freq = 50us Find the % of Duty Cycle

				if(duty_cycle1 > duty_ratio)
					duty_cycle3  = duty_ratio * carrier_count;

				else if(duty_cycle1 < (1-duty_ratio))
				{
					duty_cycle3  = (1-duty_ratio) * carrier_count;
				}
				else
					duty_cycle3  = duty_cycle1 * carrier_count;                  // Convert the Duty Cycle to count


				TIM1->CCR1 = duty_cycle3;
				TIM1->CCR2 = duty_cycle3;

				sintime = sintime + Carrier_Period;

				if(total_intersection == num_intersection)
				{
					Vi_meas = 1;
				}

				total_intersection++;
	//******************************************** (ADC_1st - 3rd_Sogy) ********************************
	/*
				ADC_Vg[k] = Vg_data;

				if(k == 2)
				{
					harm_Vg = (ADC_Vg[0] - Sogy_Vg);
					k = 0;
					harm_flag = 1;
				}
				else if(harm_flag == 1 && k < 2)
				{
					k++;
					harm_Vg = (ADC_Vg[k] - Sogy_Vg);
				}
				else
					k++;
	*/
			}

//			if(Vi_meas > Vi_measurement && find_delta == 1 && for_one_time == 1)

			if(Vi_meas == 1 && find_delta == 1)
			{
				kallu++;

				Vi_inst = (float)(adcBuffer[2]);

//******************************** Apply the notch filter equation *************************************
				V_i_Insta = SOGI_filter(Vi_inst, Vi_buffer, V_i_fil_buffer);


//				if(third_cycle > 500 && V_i_Insta >= (DC_offset_cnt) && for_2nd_current == 1)

				if(V_i_Insta >= (DC_offset_cnt) && for_2nd_current == 1)
				{
					lallu++;
					time_Vi_2 = (float)TIM2->CNT;

					HAL_TIM_Base_Stop(&htim2);

					__HAL_TIM_SET_COUNTER(&htim2, 0);

					diff_time = (time_Vi_2 - time_Vg_1);

					time_diff = diff_time/MC_freq;

					delta_degree = (18000*time_diff);

					if(third_cycle > 400 && (delta_degree > 0 && delta_degree < 45) && for_3rd_current == 1)
					{
						delta_time_us = time_diff;

						Vg_stop_timer = 0;
						change_nextPhase = 1;
						for_3rd_current = 0;
					}

					for_2nd_current = 0;
					delta_time_us_old = delta_time_us;
				}

//				if(measure_phase == 1 && phase_change_karo == 1)
//				if(measure_phase == 1 && change_phase == 1 && current_on == 1)

//				if(third_cycle >= Current_measurement && measure_phase == 1 && change_phase == 1)
				if(third_cycle >= Current_measurement && measure_phase == 1)
				{
					ab = ((V_i_Insta - DC_offset_cnt)*NotchVi_calibr)/Vi_peak;
					phase_Vg_Vi_dgr = asin(ab)*180/3.14;
					Actual_phase_Vg_Vi = phase_Vg_Vi_dgr;
//					delta_corr_time = (phase_Vg_Vi_dgr*0.000055);

					if(phase_Vg_Vi_dgr > 0)
						phase_Vg_Vi_dgr = (-1)*phase_Vg_Vi_dgr;

					delta_corr_time = (phase_Vg_Vi_dgr*0.000055);

//					if(delta_corr_time > 0 && no_chnage == 1)
//					if(delta_corr_time < 0 && no_chnage == 1)
//					{
//						delta__time_correction = delta_time_us_old;
//
//						delta_time_us = delta__time_correction;
//						no_chnage = 0;
//					}

					measure_phase = 0;
				}

				Volt_Vi_dc_off = (V_i_Insta - DC_offset_cnt);
				square_Vi = Volt_Vi_dc_off*Volt_Vi_dc_off;
				sum_sogy_Vi += square_Vi;

				if(index_Vi == 799)
				{
					Avg_Vi = sum_sogy_Vi/800; //(number_sample - 1);
					Vi_rms = sqrt(Avg_Vi)*NotchVi_calibr;
					Vi_peak = (Vi_rms*1.414);

//					Notch_Vi_peak = (max_Notch_Vi - DC_offset_cnt)*Notch_calibr;//;Vg_calibr; //0.6809 //0.629;
//					Vi_rms = (Notch_Vi_peak/1.414);

					sum_sogy_Vi = 0;
					index_Vi = 0;
					stop_vi_mes = 0;
				}
				else
					index_Vi++;

				check_Ig = 1;
			}
			if(third_cycle >= Current_measurement)      //relay_on = 0
			{
				current++;
				Ig_inst = (float)(adcBuffer[0]);

				I_g_insta = SOGI_filter(Ig_inst, Ig_buffer, Ig_fil_buffer);

				if(third_cycle >= (Current_measurement + 50))
				{
					if(max_current < I_g_insta)
						max_current = I_g_insta;

					if(crrnt_count == (799))
					{
						MAX_curr = max_current;
						current_Max = ((max_current - DC_offset_cnt)*0.0071391);    //0.0159);

						I_RMS = current_Max*1.414;
						max_current = 0;
	//					ms_crrnt = 1;
						crrnt_count = 0;
					}
					else
						crrnt_count++;
				}
			}
		}
	}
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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM8_Init();
  MX_DAC3_Init();
  MX_OPAMP3_Init();
  MX_DAC4_Init();
  MX_OPAMP5_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  HAL_TIM_Base_Start_IT(&htim1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);

  HAL_DAC_Start(&hdac3, DAC_CHANNEL_2);
  HAL_OPAMP_Start(&hopamp3);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_Base_Start_IT(&htim3);

	if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK)
	{
	  // ADC calibration failed
		Error_Handler();
	}

	HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcBuffer, ADC_CHANNELS * ADC_BUFFER_SIZE);

	HAL_ADCEx_InjectedStart(&hadc1);

	if (HAL_TIM_IC_Start_IT(&htim8, TIM_CHANNEL_2) != HAL_OK)
	{
	/* Starting Error */
		Error_Handler();
	}

	if (HAL_TIM_IC_Start_IT(&htim8, TIM_CHANNEL_1) != HAL_OK)
	{
		 /* Starting Error */
		Error_Handler();
	}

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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV8;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV8;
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
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 5;
  hadc1.Init.DiscontinuousConvMode = ENABLE;
  hadc1.Init.NbrOfDiscConversion = 5;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T1_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.DMAContinuousRequests = ENABLE;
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

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_14;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_3;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 3;
  sConfigInjected.InjectedDiscontinuousConvMode = ENABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T3_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_4;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_2;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_9;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_3;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief DAC3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC3_Init(void)
{

  /* USER CODE BEGIN DAC3_Init 0 */

  /* USER CODE END DAC3_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC3_Init 1 */

  /* USER CODE END DAC3_Init 1 */

  /** DAC Initialization
  */
  hdac3.Instance = DAC3;
  if (HAL_DAC_Init(&hdac3) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_T1_TRGO;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_DISABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_INTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac3, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC3_Init 2 */

  /* USER CODE END DAC3_Init 2 */

}

/**
  * @brief DAC4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC4_Init(void)
{

  /* USER CODE BEGIN DAC4_Init 0 */

  /* USER CODE END DAC4_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC4_Init 1 */

  /* USER CODE END DAC4_Init 1 */

  /** DAC Initialization
  */
  hdac4.Instance = DAC4;
  if (HAL_DAC_Init(&hdac4) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_DISABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_INTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac4, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC4_Init 2 */

  /* USER CODE END DAC4_Init 2 */

}

/**
  * @brief OPAMP3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP3_Init(void)
{

  /* USER CODE BEGIN OPAMP3_Init 0 */

  /* USER CODE END OPAMP3_Init 0 */

  /* USER CODE BEGIN OPAMP3_Init 1 */

  /* USER CODE END OPAMP3_Init 1 */
  hopamp3.Instance = OPAMP3;
  hopamp3.Init.PowerMode = OPAMP_POWERMODE_HIGHSPEED;
  hopamp3.Init.Mode = OPAMP_PGA_MODE;
  hopamp3.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_DAC;
  hopamp3.Init.InternalOutput = DISABLE;
  hopamp3.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp3.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_NO;
  hopamp3.Init.PgaGain = OPAMP_PGA_GAIN_4_OR_MINUS_3;
  hopamp3.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP3_Init 2 */

  /* USER CODE END OPAMP3_Init 2 */

}

/**
  * @brief OPAMP5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OPAMP5_Init(void)
{

  /* USER CODE BEGIN OPAMP5_Init 0 */

  /* USER CODE END OPAMP5_Init 0 */

  /* USER CODE BEGIN OPAMP5_Init 1 */

  /* USER CODE END OPAMP5_Init 1 */
  hopamp5.Instance = OPAMP5;
  hopamp5.Init.PowerMode = OPAMP_POWERMODE_HIGHSPEED;
  hopamp5.Init.Mode = OPAMP_PGA_MODE;
  hopamp5.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_DAC;
  hopamp5.Init.InternalOutput = DISABLE;
  hopamp5.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp5.Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_NO;
  hopamp5.Init.PgaGain = OPAMP_PGA_GAIN_4_OR_MINUS_3;
  hopamp5.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  if (HAL_OPAMP_Init(&hopamp5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OPAMP5_Init 2 */

  /* USER CODE END OPAMP5_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 8499;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 120;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 849999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 3399;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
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
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 169;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sSlaveConfig.TriggerFilter = 0;
  if (HAL_TIM_SlaveConfigSynchro(&htim8, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim8, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim8, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13|GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0|GPIO_PIN_2|GPIO_PIN_4|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 PC14 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PD0 PD2 PD4 PD6 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_2|GPIO_PIN_4|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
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

#ifdef  USE_FULL_ASSERT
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
