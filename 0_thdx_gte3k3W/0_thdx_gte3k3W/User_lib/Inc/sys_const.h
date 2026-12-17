/*
 * sys_const.h
 *
 *  Created on: May 18, 2026
 *      Author: Gaurav
 */

//#ifndef GAURAV
//#error "GAURAV must be defined"
//#else
#ifndef SYS_CONST_H_
#define SYS_CONST_H_


#define MPPT_P_THRESH   200U
#define TEMP_HIGH   	70.0f   // 60.0f
#define TEMP_LOW    	65.0f
#define TEMP_COUNT  	100U
#define STEP_DOWN   	0.002f
#define STEP_UP     	0.001f


//static const float b1 = -0.003261215, b2 = 0.003257104;
//static const float b3 = 4.9961215, b4 = -4.9957104;
//static const float b5 = 4.99612115, b6= -4.995710;
//static const float b7 = 2.9961215, b8 = -2.9957104;

static const float bx11 = -0.003261215, bx22 = 0.003257104;
static const float b1 = -0.0002261215, b2 = 0.0002257104;
static const float b3 = 4.9961215, b4 = -4.9957104;
static const float b5 = 4.99612115, b6= -4.995710;
static const float b7 = 2.9961215, b8 = -2.9957104;


//--------------Working----------------------//
//static const float b1 = -0.003261215f, b2 = 0.003257104f;
//static const float b3 = 4.9961215f, b4 = -4.9957104f;
//static const float b5 = 4.99612115f, b6= -4.995710f;
//static const float b7 = 2.9961215f, b8 = -2.9957104f;

static const float a11 = 1.037f, a12 = -1.996f, a13 = 0.9611f;
static const float a14 = 1.996f, a15 = -0.9985f;
static const float b11 = 1.015f, b12 = -1.992f, b13 = 0.9835f;
static const float b14 = 1.992f, b15 = -0.9985;
static const float c11 = 1.025f, c12 = -1.999f, c13 = 0.974f;
static const float c14 = 1.999f, c15 = -0.999f;
static const float f11 = 1.025f, f12 = -1.998f, f13 = 0.974f;
static const float f14 = 1.998f, f15 = -0.999f;
static const float d11 = 1.037f, d12 = -1.986f, d13 = 0.9611f;
static const float d14 = 1.986f, d15 = -0.9985f;
static const float g11 = 1.002f, g12 = -1.98f, g13 = 0.9974f;
static const float g14 = 1.98f, g15 = -0.9999f;
static const float h11 = 1.002f, h12 = -1.97f, h13 = 0.9974f;
static const float h14 = 1.97f, h15 = -0.9999f;
static const float ob1 = 0.9878f, ob2 = 0.01886f, ob3 = 0.01886f;
// static const float ob4 = 0.9878f, ob5 = 0.01886f, ob6 = 0.01886f;
static const float ob7 = 1.0641215f, ob8 = -1.0635215f;
// static const float ob9 = 1.0641215f, ob10 = -1.0635215f;
static const float cmp = 0.005f, kN1 = 3, kN2 = 2;
static const float lw1 = -0.8356f, lw2 = 0.5f;
//static const float lw3 = -0.8356f, lw4 = 0.5f;
static const float kDinit = 0.0001f;


#endif /* SYS_CONST_H_ */
//#endif /* GAURAV_NOT_DEF_ */
