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
#define ADC_CHANNELS 6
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
#define DC_carrier_count 3400
//********************************* Safety***********************************
#define Vpv_Safety 80
#define Vdc_Safety 650
//********************************* Safety***********************************
#define duty_ratio 0.9
#define Vg_calibr 0.699599762// 44.5 //0.699599762   //   1.15
#define NotchVg_calibr 0.742 // 47.9 // //0.818 //0.85   // (Perfect = 0.6999991) //0.70050997871//0.681000//0.681900096875//0.6900004296875//0.6771000096875 //0.6900004296875 //0.70189004296875//0.6999004296875
#define  NotchVi_calibr 0.6785 //(Perfect = 0.6999991)// 0.683069//0.69012004296875 //0.665169//0.65421004296875   // 0 amp 2.53ohm
#define Vi_measurement 1400
#define synch_time 200
#define Current_measurement 1500
#define Vdc_ref 480 // 480
#define M 0.01
#define Relay_turn_on 2500
#define Current_iter 2000
#define phase_time_max 0.00007
#define DC_DC_Itr 1150

float Vg_buffer[2] = {0.0, 0.0};
float V_alpha_buffer[2] = {0.0, 0.0};
float Vi_buffer[2] = {0.0, 0.0};
float V_i_fil_buffer[2] = {0.0, 0.0};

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

float V_peek, V_dc, I_grid, V_pv = 0.0f, I_pv;
float Avg_V_dc= 0, Avg_V_grid = 0, peek_grid, peek_inv, V_inv_ins;
float add, V_grid_vol, Vi, initial_time = 0, initial_time1 = 0;
float V_grid_vol, V_inv_vol, Notch_Vi_peak;

float sum_vi_notch = 0, Avg_Vi_Notch, Avg_vol, max_Notch_Vi = 0;

int sample = 0, first_time_zcd = 1, first_tm = 0,  Vg_zcd = 0, for_current = 0, zcd_current = 0, crrnt_count = 0;
float sum_vg = 0, Avg_Vg_1, sum_vg_1 = 0, Avg_Vg_Rl, sum_Vg_Rl = 0, Vg_Rl_dc_offst, Vg_inst_dc_offst, sum_vi = 0, Avg_vi, Notch_Vg_count, duty_cycle, duty_cycle1, duty_cycle2, duty_cycle3, delta_time_new, prev_delta, difference_delta;
float Vg_inst, Vgrelay, sum_vg_relay = 0, Avgvg_relay, Vg_Relay_rms, delta_degree, delta_time_us = 0;

int i = 0, first_time, first_zcd = 0;
int w = 0, q = 1, notch = 0;
float sum_valpha = 0, Avg_valpha, Vg_peak, Avg_Vg, Avg_Vi, sintime, time_diff = 0, V_i_Insta, Vi_inst, Vi_current, Vi_prev;
int Notch_fuck_d_Noise = 0, Notch_clean_me = 0, notch_start = 0, notch_1st_tm = 1, start_gen_Vi = 0;
int zcd_first = 1, number_zcd, find_delta = 0, index_Vi = 0, correct_delta = 0, stop_vi_mes = 1, num_currt = 0, for_one_time = 1, siddi_vab = 0;
float MAX_curr, max_current = 0, current_RMS, idx_current = 0, Req_current = 3.5, ms_crrnt = 0, check_Ig = 0, MuL_fac = 2.65;
uint32_t dacBuffer_grid[ADC_BUFFER_SIZE], dac_vg, dac_vi;
int Vg_zdc = 1, for_1st_current = 1, for_2nd_current = 0, num_current = 0, current = 0, stop_current = 1, aaksh = 0;
float I_g_peak, Ig_inst, I_g_insta, I_g_alpha, Ig_inst_prev = 0, sum_Ig_inst = 0, Vg_rms = 0.0f, last_Vg, last_Vi, Volt_alpha_Insta, Volt_alpha, Volt_alpha_dc_off, Volt_Vi_dc_off, Vi_rms, diff_rms = 0, Vi_peak, diff_vol, I_RMS, current_Max;
float diff_curr, final_time, initial_delta = 0, initial_delta1, diffvol, Mod_Vg, delta, future_duty[400], square_Vi, sum_sogy_Vi = 0;
int for_3rd_current = 1, mod_vg_flag = 0, chamunda = 0, ema_fil = 0, fixed_d, index_d = 30;
float harm_Vg = 0, Sogy_Vg, Act_Vg, ADC_Vg[3] = {0,0,0}, Avg_harm_Vg_offset = 0, sum_harm_Vg_offset = 0, Vg_data, Notch_Vg_peak, Notch_rms = 0.0f, delta_Vg = 0, total_delta_Vg = 0, last_Vg_sogy, max_Notch_Vol = -10;

int harm_flag = 0, phase_diff = 0;
int Dc_1st = 0, measure_phase = 0, no_chnage = 1, total_intersection;
float ab,phase_Vg_Vi_dgr, Vi_value_old, Vi_value, new_index, delta__time_correction, delta_corr_time, f_mod, f_mod_norm, Avg_phase = 0;

int DC_DC_ON = 1, initial_DC = 1, increase_delta_V = 0, Vi_meas = 1, chnage_time = 0, Relay_inc = 0, notch_come = 0;
// Nach_DC_Nach changed from 1 to 0 for off dcdc

float Old_Vdc_Duty, Nach_DC_Nach = 1, NEW_DC_Link_Vol = 0, diff_Vdc_vol, Vdc_eddfective, time_chnage = 0, delta_time_us_old = 0;   //TO run dc dc Nanch_DC_Nach=1
int Make_Relay_on_DC = 0, Make_Relay_on = 0, dc_dc_counter = 0, duty_Tim3, initialize_spwm = 0, fduty = 1, last_Vdc = 1, Vg_stop_timer = 1;
int counter1 = 0, palu = 0, VG_ZCD = 0, DC_DC_Turn_ON = 1, Turn_ON_Relay, Relay_close = 0, change_nextPhase = 0, call_DC_DC_frm_VI = 0;
int dc_on = 0, ZCD = 0, current_change = 0, stop_phase_meas = 1, change_phase = 0, crnt_ph_Itr = 0, current_on = 1, DC_DC_Perfect = 0, check_phase = 0, NO_Turn_phase = 0, NO_Turn_vol = 1, check_Vol_diff = 0, Relay_On_flag = 0;
float avg_current, sum_current = 0, sum_sogy = 0, square_Volt, Avg_sogy, phase_time = 0, total_time = 0, Actual_phase_Vg_Vi, diff_degree, zero_degree = 0, diff_peak = 0, diff_VG_Vi_vol = 0, EMA_phase = 0, scnd_EMA_phase = 0;

float sum_Ig = 0, Ig_DC_Offset, Avg_crrnt, Ig_RMS, last_curr, Ig_peak, constant_Vdc = 480;
int initial_case = 1;
int kallu = 0, lallu = 0, ballu = 0;
int Off_Vdc_switch, mbl = 0, mbl1 = 0, mbl2 = 0, stop_in = 1, stop_out = 1, stop_out1 = 1, Initial_degree = 1;
float VI_Volt[10], Vg_Volt[10], Vdc_vol[10], Ig_Volt[10], initial_phase = 1, scnd_phase = 1, fst_Avg_phase, fst_sum_phase = 0, fst_phase_10 = 0, Avg_phase, sum_phase = 0, phase_10 = 0;

float sum_Vdc = 0, Avg_Vdc, VDC2, New_Vdc_duty, Vdc_Old, do_nothing = 1, dc_dc1_counter = 0, initial_cycle, V_pv12, Ki = 0.0082, Kp = 0.00001;//Kp = 0.00001;//, K11 = 0.001, 0.001
int DC_Relay_on = 0, z = 0, extra_time = 0, Gen_SPWM = 0, f_1st = 1, average_lelia = 0, integral;
float KI_output = 0, min_duty = 0.23, max_duty = 0.77, error, DC_DC_Avg_limit, Last_Vdc, Last_d1, Last_d2, Vdc_prev = 0, Vdc_ema;
int meg = 0, meg1 = 0, meg2 = 0, turn_on_Vdc = 0, never_cm_bck = 1, Next_Relay_2 = 0, Next_Relay_3 = 0, Next_Relay_4 = 0, current_zero = 0;
float EMA_DC, sum_dc = 0, Avg_Dc = 110, ema_on_on = 1, ema_on = 1, dc_avg = 0, diff_degree_prev = -10, extra_phase = 0;
int crnt_flw = 0, stop_inc_crnt = 1, crnt_ph_Itr_limt = 250, third_cycle_max = 6000, last_delta_degree;


int run_Dc_DC(float V_dc1, float V_pv1)
{
	if(ema_on_on == 1)
	{
		EMA_DC = 0.18 * V_dc1 + 0.82 * Avg_Dc;
		Avg_Dc = EMA_DC;

		if(duty_Tim3 <= 3400)
		{
			if(fduty == 1)
			{
	//			New_Vdc_duty = 1 - (V_pv1/Vdc_Ref);

				New_Vdc_duty = 0.05;
				fduty = 0;
			}

			diff_Vdc_vol = fabs((Vdc_ref - (EMA_DC + 2)));
	//********************************** Perfect Code *****************************
			if(diff_Vdc_vol >= 0.3)
			{
	//			if(New_Vdc_duty > 0.09 && New_Vdc_duty < 0.8)
				if(New_Vdc_duty < 0.8) // 0.78
				{
//					if(dc_dc_counter == 0)
//					{
	//					New_Vdc_duty = New_Vdc_duty + 0.000001*(Vdc_ref - V_dc1);
	//					TIM3->CCR1 = (New_Vdc_duty*3400);

					//Perfect Kp = 0.00000008   0.0000000077, perfect_PI = 0.0112(R = 50)                         //(perfect_PI = 0.009)

//					0.000000082
					// kp = 0.0000000083 // ki = 0.009
					//New_Vdc_duty = New_Vdc_duty +  0.00000001*(Vdc_ref - EMA_DC) + 0.009*(Vdc_ref - EMA_DC)*0.00002;// + 0.00008*(Vdc_ref - V_dc1)*0.00002;// + 0.00001*(Vdc_ref - EMA_DC)*0.00002;// + 0.00008*(Vdc_ref - V_dc1)*0.00002; // Correct_One 0.0000008
					//New_Vdc_duty = New_Vdc_duty + 0.00000001*(Vdc_ref - EMA_DC);
					//==================================================================================//


					New_Vdc_duty = New_Vdc_duty + 0.0000001 * (Vdc_ref - EMA_DC); //(diff_Vdc_vol);// 0.00000001
					//New_Vdc_duty = 0;
					//TIM3->CCR1 = (New_Vdc_duty*carrier_count);

					//==================================================================================//


//					New_Vdc_duty = New_Vdc_duty + 0.0000008*(Vdc_ref - V_dc1) + 0.00008*(Vdc_ref - V_dc1)*0.00002;
					TIM3->CCR1 = (New_Vdc_duty * DC_carrier_count);
	//					dc_dc_counter++;
//					}
	//				else
	//				{
	//					dc_dc_counter = 0;
	//					New_Vdc_duty = New_Vdc_duty + 0.00002*(Vdc_ref - V_dc1); //(diff_Vdc_vol);  //0.00002 = 80inter
	//				}
				}
				else
					return 1;
			}
			else
				return 0;
	//********************************** Perfect Code *****************************
		}
	}

}

void close_d_fucking_switches(int Off_Vdc_switch1)
{
	if(Off_Vdc_switch1 == 1)
		HAL_TIM_Base_Stop(&htim3);

	Last_d2 = New_Vdc_duty;
	Last_Vdc = EMA_DC;
	last_Vg = Vg_rms;
	last_Vi = Vi_rms;
	last_Vg_sogy = Notch_rms;
	last_curr = Ig_RMS;
	last_delta_degree = delta_degree;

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
			grid_time = uwIC2Value_8 / 1000000;
			frequency = 1/grid_time;

			if(frequency >= 49.80 && frequency <= 50.05)
			{
				grid_time = 0.02;
				carrier_freq = (grid_time/num_intersection); // 50 micro second
				frequency = 50;
			}
			else
				carrier_freq = (grid_time/num_intersection);


			carrier_count = (int)(MC_freq * carrier_freq);  // 3.4

			if(Turn_ON_Relay == 1 && third_cycle == Relay_turn_on)
			{
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_SET);
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6, GPIO_PIN_SET);
				Last_d1 = New_Vdc_duty;
				Notch_clean_me = 1;
				Turn_ON_Relay = 0;
				Relay_close = 1;
				//Relay_close = 0;
				Next_Relay_2 = 1;

				third_cycle_max = third_cycle_max + extra_time;
			}

			else if(third_cycle > (Relay_turn_on + extra_time + 100) && Next_Relay_2 == 1 && Relay_close == 1) // 100
			{
				//HAL_GPIO_WritePin(GPIOD, GPIO_PIN_6, GPIO_PIN_SET);
				//Next_Relay_2 = 0;
				Next_Relay_2 = 0;
				Next_Relay_3 = 1;
			}
			else if(third_cycle > (Relay_turn_on + extra_time + 200) && Next_Relay_3 == 1 && Relay_close == 1)// 200
			{
				//HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);
				//Next_Relay_3 = 0;
				Next_Relay_3 = 0;
				Next_Relay_4 = 1;
			}
			else if(third_cycle > (Relay_turn_on + extra_time + 500) && Next_Relay_4 == 1 && Relay_close == 1)
			{
				HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_SET);
				Next_Relay_4 = 0;
				//Next_Relay_4 = 1;

				current_change = 1;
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

			if(third_cycle > 600)
			{
				if(NO_Turn_phase == 1  && initial_case == 1)
				{
					lallu++;
					diff_degree = fabs(phase_Vg_Vi_dgr);

					if(diff_degree > 0.1)
					{
						zero_degree = delta_degree + scnd_EMA_phase;
						delta_time_us_old = zero_degree * 0.000055;
					}
				}
				if(NO_Turn_vol == 1)
				{
					diff_VG_Vi_vol = fabs(Notch_rms - Vi_rms);

					if(diff_VG_Vi_vol >= 0.15)
					{
						diff_rms = diff_rms + (20/Notch_rms)*(Notch_rms - Vi_rms); // change value 20  to accordingly
					}
				}
			}

//******************************************** Current_Phase_chnage *******************************
			if(current_change == 1 && DC_DC_Perfect == 1 && stop_inc_crnt == 1)
			{
				initial_case = 0;

				if(crnt_ph_Itr == crnt_ph_Itr_limt)
				{
					phase_time += 0.000005;
					crnt_ph_Itr = 0;

					DC_DC_Perfect = 0;

					if(Ig_RMS > 1.5)
						//crnt_ph_Itr_limt = 1000;
						crnt_ph_Itr_limt = 800; // changed
				}
				else
					crnt_ph_Itr++;
			}

			total_time = delta_time_us_old + phase_time;
			sintime = total_time;

//******************************************** Current_Phase_chnage ********************************

			if(Vg_stop_timer == 1 && VG_ZCD == 1 && Volt_alpha >= DC_offset_cnt && V_i_Insta <= DC_offset_cnt && for_1st_current == 1 && (third_cycle >= 15))
			{
				HAL_TIM_Base_Start(&htim2);
				time_Vg_1 = (float)TIM2->CNT; //(float)__HAL_TIM_GET_COUNTER(&htim2);
				find_delta = 1;
				for_2nd_current = 1;
			}

			if(third_cycle == third_cycle_max)
			{
				third_cycle = third_cycle_max;
				stop_third = 1;
			}

			uwIC2Value_20_old = 0;

			omega_grid = MPI_2 * frequency;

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
		V_dc = HAL_ADCEx_InjectedGetValue(&hadc1, LL_ADC_INJ_RANK_1) * 0.1755;
		V_pv = (HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2) - 55) * 0.1755;
		I_pv = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3);

		if(dc_on == 10000)
		{
			if(DC_DC_ON == 1)
			{
	//			if(fabs(Vdc_ref - V_dc) > 0.5 && Nach_DC_Nach == 1)
				if(Nach_DC_Nach == 1)
				{
					if(V_pv != 753766720)
						Nach_DC_Nach = run_Dc_DC(V_dc, V_pv); //DC_DC_Chalu_ho(V_pv, V_dc);run_Dc_DC(
				}
				else
				{
	//				Nach_DC_Nach = 0;
					NEW_DC_Link_Vol = 1;
					 Nach_DC_Nach = 1;  //to on the dC-dc uncommment the line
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
		if(Vi_rms > 290)
		{
			Off_Vdc_switch = 1;
			close_d_fucking_switches(Off_Vdc_switch);
		}
		if(V_dc > Vdc_Safety && Notch_clean_me == 1)
		{
			Off_Vdc_switch = 1;
			close_d_fucking_switches(Off_Vdc_switch);
		}

		if(V_dc < 200 && Notch_clean_me == 1)
		{
			Off_Vdc_switch = 1;
			close_d_fucking_switches(Off_Vdc_switch);
		}

		if(third_cycle < 10)
			__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (htim1.Init.Period + 1) * 0.3);

		if(third_cycle > 100 && Dc_1st == 0)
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

		Vg_inst = (float)(adcBuffer[1]);
		sum_vg_1 += Vg_inst;

		Vgrelay = (float)(adcBuffer[4]);
		sum_vg_relay += Vgrelay;

		if(ema_fil == 399)
		{
			Avg_Vg_1 = sum_vg_1/400;
			sum_vg_1 = 0;

			Avg_Vg_Rl = sum_vg_relay/400;
			sum_vg_relay = 0;

			Notch_fuck_d_Noise = 1;
			ema_fil = 0;
		}
		else
			ema_fil++;

		if(Notch_fuck_d_Noise == 1)
		{
			// Convert the ADC value to a float if needed

			Vg_inst_dc_offst = (Vg_inst - Avg_Vg_1);
			sum_vg += Vg_inst_dc_offst*Vg_inst_dc_offst;

			Vg_Rl_dc_offst = (Vgrelay - Avg_Vg_Rl);
			sum_Vg_Rl += Vg_Rl_dc_offst*Vg_Rl_dc_offst;
//			Vg_peak = Vg_rms*1.414;

			Volt_alpha = SOGI_filter(Vg_inst, Vg_buffer, V_alpha_buffer);
			Volt_alpha_dc_off = (Volt_alpha - DC_offset_cnt);

			square_Volt = Volt_alpha_dc_off*Volt_alpha_dc_off;
			sum_sogy += square_Volt;

//***********************************************************************************************
			if(notch_start == 399)//(number_sample - 1))
			{
				Avg_Vg = sum_vg/400;
				//Vg_rms = 0;
				Vg_rms = sqrt(Avg_Vg)*(Vg_calibr);//*Vg_calibr;
				Vg_peak = (Vg_rms*1.414);

				if(Vg_rms < 180)
				{
					Off_Vdc_switch = 1;
					close_d_fucking_switches(Off_Vdc_switch);
				}

				Avgvg_relay = sum_Vg_Rl/400;
				Vg_Relay_rms = sqrt(Avgvg_relay)*(Vg_calibr);//*Vg_calibr;
//				Vg_peak = Vg_rms*1.414;

				Avg_sogy = sum_sogy/400; //(number_sample - 1);
				total_delta_Vg = NotchVg_calibr;// + delta_Vg;
				Notch_rms = sqrt(Avg_sogy)*(total_delta_Vg);
				Notch_Vg_peak = (Notch_rms*1.414) ; // Dcrease vlue

				sum_sogy = 0;
				sum_Vg_Rl = 0;
				sum_vg = 0;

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

//				f_mod = (Notch_Vg_peak + diff_peak) / 480;//480;  //EMA_DC
				f_mod = (Notch_Vg_peak + 0) / constant_Vdc;//480;  //EMA_DC
				f_mod_norm = f_mod*(Vdc_ref / constant_Vdc);

				if(f_mod_norm < 1)
				{
					duty_cycle = (carrier_freq/2)*(1 + (f_mod_norm*sin(omega_grid*sintime)));

					duty_cycle1  = (duty_cycle/carrier_freq);                         // Find the % of Duty Cycle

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
				}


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
			if(third_cycle > 90 && Vi_meas == 1 && find_delta == 1)
//			if(find_delta == 1)
			{
				Vi_inst = (float)(adcBuffer[2]);
//******************************** Apply the notch filter equation *************************************
				V_i_Insta = SOGI_filter(Vi_inst, Vi_buffer, V_i_fil_buffer);

				if(third_cycle > 1200 && V_i_Insta >= (DC_offset_cnt) && for_2nd_current == 1)
				{
					time_Vi_2 = (float)TIM2->CNT;

					HAL_TIM_Base_Stop(&htim2);

					__HAL_TIM_SET_COUNTER(&htim2, 0);

					diff_time = (time_Vi_2 - time_Vg_1);

					time_diff = diff_time/MC_freq;

					delta_degree = (18000*time_diff);

					if(initial_phase == 1)
					{
						if(fst_phase_10 < 100)
						{
							fst_sum_phase += delta_degree;
							fst_phase_10++;
						}
						else
						{
							fst_Avg_phase = fst_sum_phase/100;
							initial_phase = 0;
							fst_sum_phase = 0;
							fst_phase_10 = 0;
						}
					}

					EMA_phase = 0.18*delta_degree + 0.82*fst_Avg_phase;
					fst_Avg_phase = EMA_phase;

//					if(third_cycle > 1300 && (EMA_phase > 22.5 && EMA_phase < 24) && for_3rd_current == 1)
					if(third_cycle > 1300 && (EMA_phase > 22.5 && EMA_phase < 24.5) && for_3rd_current == 1)  //EMA_phase < 24
					{
						delta_time_us = EMA_phase*0.000055; //- extra_phase;
						Vg_stop_timer = 0;
						change_nextPhase = 1;
						for_3rd_current = 0;

						NO_Turn_phase = 1;
					}
					else
						extra_time = extra_time + 5;

					for_2nd_current = 0;
					delta_time_us_old = delta_time_us;
				}

				if(third_cycle >= (Vi_measurement + extra_time) && measure_phase == 1)
				{
					ab = ((V_i_Insta - DC_offset_cnt)*NotchVi_calibr) / Vi_peak;
					phase_Vg_Vi_dgr = (-1)*asin(ab)*180/3.14;

					if(scnd_phase == 1)
					{
						if(phase_10 < 100)
						{
							sum_phase += phase_Vg_Vi_dgr;
							phase_10++;
						}
						else
						{
							Avg_phase = sum_phase/100;
							scnd_phase = 0;

							sum_phase = 0;
							phase_10 = 0;
						}
					}

					scnd_EMA_phase = 0.18*phase_Vg_Vi_dgr + 0.82*Avg_phase;
					Avg_phase = scnd_EMA_phase;
					measure_phase = 0;
				}

				Volt_Vi_dc_off = (V_i_Insta - DC_offset_cnt); //1836.2, 0.689999

				square_Vi = Volt_Vi_dc_off*Volt_Vi_dc_off;
				sum_sogy_Vi += square_Vi;

				if(index_Vi == 399)
				{
					Avg_Vi = sum_sogy_Vi/400; //(number_sample - 1);
					Vi_rms = (sqrt(Avg_Vi)*(NotchVi_calibr)) + diff_rms;
					Vi_peak = (Vi_rms*1.414);

					sum_sogy_Vi = 0;
					index_Vi = 0;
					stop_vi_mes = 0;
				}
				else
					index_Vi++;

				check_Ig = 1;
			}
			if(third_cycle >= (Current_measurement + extra_time))      //relay_on = 0
			{
				current++;
				Ig_inst = (float)(adcBuffer[0]);

				I_g_insta = SOGI_filter(Ig_inst, Ig_buffer, Ig_fil_buffer);

				if(third_cycle >= ((Current_measurement + extra_time) + 50))
				{
					if(max_current < I_g_insta)
						max_current = I_g_insta;

					if(crrnt_count == (399))
					{
						MAX_curr = max_current;
						current_Max = ((max_current - DC_offset_cnt)*0.01572);    //perfect = 0.00786);

						Ig_RMS = current_Max / 1.414;
						max_current = 0;
	//					ms_crrnt = 1;
						crrnt_count = 0;
					}
					else
						crrnt_count++;
				}
				if(Ig_RMS > 14.9 && Notch_clean_me == 1)  // changed 3 to 15
				{
					stop_inc_crnt = 0;

					if(current_Max > 22)
					{
						Off_Vdc_switch = 1;
						close_d_fucking_switches(Off_Vdc_switch);
					}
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
  hadc1.Init.NbrOfConversion = 6;
  hadc1.Init.DiscontinuousConvMode = ENABLE;
  hadc1.Init.NbrOfDiscConversion = 6;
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
  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_6;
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
