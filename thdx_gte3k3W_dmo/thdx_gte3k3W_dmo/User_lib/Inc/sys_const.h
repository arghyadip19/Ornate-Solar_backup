/*
 * sys_const.h
 *
 *  Created on: May 18, 2026
 *      Author: Gaurav
 */

#ifndef SYS_CONST_H_
#define SYS_CONST_H_


#define TEMP_HIGH   	60.0f   // 60.0f
#define TEMP_LOW    	50.0f
#define TEMP_COUNT  	100U
#define STEP_DOWN   	0.002f
#define STEP_UP     	0.001f



static const float b1 = -0.003261215f, b2 = 0.003257104f;
static const float b3 = 1.9961215f, b4 = -1.9957104f;
static const float b5 = 1.99612115f, b6= -1.995710f;
static const float b7 = 0.9961215f, b8 = -0.9957104f;


//// for kp = 1
//static const float a11 = 1.037f, a12 = -1.996f, a13 = 0.9611f; // for kp = 1
//static const float a14 = 1.996f, a15 = -0.9985f;
//static const float b11 = 1.015f, b12 = -1.992f, b13 = 0.9835f;
//static const float b14 = 1.992f, b15 = -0.9985;
//static const float f11 = 1.025f, f12 = -1.998f, f13 = 0.974f;
//static const float f14 = 1.998f, f15 = -0.999f;
//static const float d11 = 1.037f, d12 = -1.986f, d13 = 0.9611f;
//static const float d14 = 1.986f, d15 = -0.9985f;
//static const float g11 = 1.002f, g12 = -1.98f, g13 = 0.9974f;
//static const float g14 = 1.98f, g15 = -0.9999f;


// kp = 2
//static const float a11 = 2.025f, a12 = -3.994f, a13 = 1.973f; // for kp = 1
//static const float a14 = 1.997f, a15 = -0.999f;
//
//static const float b11 =  2.025f, b12 =  -3.996f, b13 =1.973f;
//static const float b14 = 1.998f, b15 = -0.999f;
//
//static const float f11 = 2.025f, f12 = -3.986f, f13 = 1.973f;
//static const float f14 = 1.993f, f15 = -0.999f;
//
//static const float d11 = 2.025f, d12 = -3.974f, d13 = 1.973f;
//static const float d14 = 1.987f, d15 = -0.999f;
//
//
//static const float g11 = 2.025f, g12 =-3.958f, g13 = 1.973f;
//static const float g14 = 1.987f, g15 = -0.999f;

//kp = 3
//static const float a11 = 3.125f, a12 = -5.99f, a13 = 2.972f; // for kp = 1
//static const float a14 = 1.997f, a15 = -0.999f;
//
//static const float b11 =  3.125f, b12 =  -5.994f, b13 =2.972f;
//static const float b14 = 1.998f, b15 = -0.999f;
//
//static const float f11 = 3.125f, f12 = -5.979f, f13 = 2.972f;
//static const float f14 = 1.993f, f15 = -0.999f;
//
//static const float d11 = 3.125f, d12 = -5.961f, d13 = 2.972f;
//static const float d14 = 1.987f, d15 = -0.999f;
//
//static const float g11 = 3.125f, g12 =-5.937f, g13 = 2.972f;
//static const float g14 = 1.979f, g15 = -0.999f;


//kp = 4
//static const float a11 = 4.125f, a12 = -7.987f, a13 = 3.971f; // for kp = 1
//static const float a14 = 1.997f, a15 = -0.999f;
//
//static const float b11 =  4.125f, b12 =  -7.992f, b13 =3.971f;
//static const float b14 = 1.998f, b15 = -0.999f;
//
//static const float f11 = 4.125f, f12 = -7.971f, f13 = 3.971f;
//static const float f14 = 1.993f, f15 = -0.999f;
//
//static const float d11 = 4.125f, d12 = -7.948f, d13 = 3.971f;
//static const float d14 = 1.987f, d15 = -0.999f;
//
//static const float g11 = 4.125f, g12 =-7.948f, g13 = 3.971f;
//static const float g14 = 1.987f, g15 = -0.999f;

// kp = 5
static const float a11 = 5.125f, a12 = -9.984f, a13 = 4.97f;
static const float a14 = 1.997f, a15 = -0.999f;

static const float b11 =  5.125f, b12 =  -9.99f, b13 =4.97f;
static const float b14 = 1.998f, b15 = -0.999f;

static const float f11 = 5.125f, f12 = -9.964f, f13 = 4.97f;
static const float f14 = 1.993f, f15 = -0.999f;

static const float d11 = 5.125f, d12 = -9.935f, d13 = 4.97f;
static const float d14 = 1.987f, d15 = -0.999f;

static const float g11 = 5.125f, g12 =-9.896f, g13 = 4.97f;
static const float g14 = 1.987f, g15 = -0.999f;


#endif /* SYS_CONST_H_ */
