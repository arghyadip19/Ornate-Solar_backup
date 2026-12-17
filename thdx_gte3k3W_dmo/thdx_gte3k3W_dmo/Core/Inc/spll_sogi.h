/*
 * spll_sogi.h
 *
 *  Created on: Jul 10, 2025
 *  Author: Gaurav Kumar
 */

#ifndef INC_SPLL_SOGI_H_
#define INC_SPLL_SOGI_H_

#ifdef __cplusplus
    extern "C" {
#endif

#include "stdio.h"
#include <string.h>
#include "stdbool.h"
#include <stdint.h>
#include <arm_math.h>

typedef struct{
    float32_t osg_k;
    float32_t osg_x, osg_y;
    float32_t osg_b0, osg_b2;
    float32_t osg_a1, osg_a2;
    float32_t osg_qb0, osg_qb1, osg_qb2;
} SpllSogiOsgCoeff_t;

typedef struct{
    float32_t b1, b0;
} SpllSogiLpfCoeff_t;

typedef struct{
    float32_t u[3];
    float32_t ui[3];
    float32_t osg_u[3];
    float32_t osg_ui[3];
    float32_t osg_qu[3];
    float32_t osg_qui[3];
    float32_t u_Q[1];
    float32_t u_iQ[1];
    float32_t u_Qnew[2];
    float32_t u_iQnew[2];
    float32_t u_D[2];
    float32_t u_iD[2];
    float32_t ylf[2];
    float32_t fo;
    float32_t fn;
    float32_t theta;
    float32_t cosine;
    float32_t sine;
    float32_t delta_t;
    SpllSogiOsgCoeff_t osg_coeff;
    SpllSogiLpfCoeff_t lpf_coeff;
} SpllSogi_t;

static const float32_t kTwoPI = 6.282f;


static inline void spll_sogi_reset(SpllSogi_t *spll_obj) {
    spll_obj->u[0] = 0.0f;
    spll_obj->u[1] = 0.0f;
    spll_obj->u[2] = 0.0f;

    spll_obj->osg_u[0] = 0.0f;
    spll_obj->osg_u[1] = 0.0f;
    spll_obj->osg_u[2] = 0.0f;

    spll_obj->osg_qu[0] = 0.0f;
    spll_obj->osg_qu[1] = 0.0f;
    spll_obj->osg_qu[2] = 0.0f;

    spll_obj->u_Q[0] = 0.0f;
    spll_obj->u_Q[1] = 0.0f;

    spll_obj->u_D[0] = 0.0f;
    spll_obj->u_D[1] = 0.0f;

    spll_obj->ylf[0] = 0.0f;
    spll_obj->ylf[1] = 0.0f;

    spll_obj->fo = 0.0f;

    spll_obj->theta = 0.0f;

    spll_obj->sine = 0.0f;
    spll_obj->cosine = 0.0f;
}

static inline void spll_sogi_coeff_calc(SpllSogi_t *spll_obj) {
    float32_t osgx,osgy, temp, wn;
    wn = spll_obj->fn * kTwoPI;
    spll_obj->osg_coeff.osg_k = (float32_t)(0.5);
    osgx = (float32_t)(2.0f*0.5f * wn * spll_obj->delta_t);
    spll_obj->osg_coeff.osg_x = (float32_t)(osgx);
    osgy = (float32_t)(wn * spll_obj->delta_t * wn * spll_obj->delta_t);
    spll_obj->osg_coeff.osg_y = (float32_t)(osgy);
    temp = (float32_t)1.0/(osgx+osgy + 4.0f);
    spll_obj->osg_coeff.osg_b0 = ((float32_t)osgx * temp);
    spll_obj->osg_coeff.osg_b2 = ((float32_t)(-1.0f) * spll_obj->osg_coeff.osg_b0);
    spll_obj->osg_coeff.osg_a1 = ((float32_t)(2.0 * (4.0f-osgy)) * temp);
    spll_obj->osg_coeff.osg_a2 = ((float32_t)(osgx-osgy-4) * temp);
    spll_obj->osg_coeff.osg_qb0 = ((float32_t)(0.5f*osgy) * temp);
    spll_obj->osg_coeff.osg_qb1 = (spll_obj->osg_coeff.osg_qb0 * (float32_t)(2.0f));
    spll_obj->osg_coeff.osg_qb2 = spll_obj->osg_coeff.osg_qb0;
}

static inline void spll_sogi_config(SpllSogi_t *spll_obj,
                        float32_t acFreq,
                        float32_t isrFrequency,
                        float32_t lpf_b0,
                        float32_t lpf_b1) {

    spll_obj->fn = acFreq;
    spll_obj->delta_t = ((1.0f)/isrFrequency);

    spll_sogi_coeff_calc(spll_obj);

    spll_obj->lpf_coeff.b0 = lpf_b0;
    spll_obj->lpf_coeff.b1 = lpf_b1;
}

static inline void spll_sogi_run(SpllSogi_t *spll_obj,
                                    float32_t acValue) {
    // Update the spll_obj->u[0] with the grid value
    spll_obj->u[0] = acValue;
    // Orthogonal Signal Generator
    spll_obj->osg_u[0] = (spll_obj->osg_coeff.osg_b0 *
                    (spll_obj->u[0]-spll_obj->u[2])) +
                    (spll_obj->osg_coeff.osg_a1 * spll_obj->osg_u[1]) +
                    (spll_obj->osg_coeff.osg_a2 * spll_obj->osg_u[2]);

    spll_obj->osg_u[2] = spll_obj->osg_u[1];
    spll_obj->osg_u[1] = spll_obj->osg_u[0];

    spll_obj->osg_qu[0] = (spll_obj->osg_coeff.osg_qb0 * spll_obj->u[0]) +
                        (spll_obj->osg_coeff.osg_qb1 * spll_obj->u[1]) +
                        (spll_obj->osg_coeff.osg_qb2 * spll_obj->u[2]) +
                        (spll_obj->osg_coeff.osg_a1 * spll_obj->osg_qu[1]) +
                        (spll_obj->osg_coeff.osg_a2 * spll_obj->osg_qu[2]);

    spll_obj->osg_qu[2] = spll_obj->osg_qu[1];
    spll_obj->osg_qu[1] = spll_obj->osg_qu[0];

    spll_obj->u[2] = spll_obj->u[1];
    spll_obj->u[1] = spll_obj->u[0];

    // Park Transform from alpha beta to d-q axis
    spll_obj->u_Q[0]=(spll_obj->sine * spll_obj->osg_u[0]) +
                         (spll_obj->cosine * spll_obj->osg_qu[0]);
    spll_obj->u_D[0]=(spll_obj->sine * spll_obj->osg_qu[0]) -
                         (spll_obj->cosine * spll_obj->osg_u[0]);

	 spll_obj->u_Qnew[0] =  0 - spll_obj->u_Q[0] ;

    // Loop Filter
    spll_obj->ylf[0]=spll_obj->ylf[1] +
                    (spll_obj->lpf_coeff.b0 * spll_obj->u_Qnew[0]) +
                    (spll_obj->lpf_coeff.b1 * spll_obj->u_Qnew[1]);

    spll_obj->ylf[1] = spll_obj->ylf[0];

    spll_obj->u_Qnew[1] = spll_obj->u_Qnew[0];


    // VCO
    spll_obj->fo = spll_obj->fn + spll_obj->ylf[0];

    spll_obj->theta = spll_obj->theta + (spll_obj->fo * spll_obj->delta_t) *
            kTwoPI;

    if(spll_obj->theta > kTwoPI)
    {
        spll_obj->theta = spll_obj->theta - kTwoPI;
    }


    spll_obj->sine = arm_sin_f32(spll_obj->theta);
    spll_obj->cosine = arm_cos_f32(spll_obj->theta);
}


static inline void spll_sogi_runCurr(SpllSogi_t *spll_obj,
                          float32_t acCurrent,  float32_t sinVal,
						  float32_t cosVal) {
    // Update the spll_obj->u[0] with the grid value
    spll_obj->ui[0] = acCurrent;
    // Orthogonal Signal Generator
    spll_obj->osg_ui[0] = (spll_obj->osg_coeff.osg_b0 *
                    (spll_obj->ui[0]-spll_obj->ui[2])) +
                    (spll_obj->osg_coeff.osg_a1 * spll_obj->osg_ui[1]) +
                    (spll_obj->osg_coeff.osg_a2 * spll_obj->osg_ui[2]);

    spll_obj->osg_ui[2] = spll_obj->osg_ui[1];
    spll_obj->osg_ui[1] = spll_obj->osg_ui[0];

    spll_obj->osg_qui[0] = (spll_obj->osg_coeff.osg_qb0 * spll_obj->ui[0]) +
                        (spll_obj->osg_coeff.osg_qb1 * spll_obj->ui[1]) +
                        (spll_obj->osg_coeff.osg_qb2 * spll_obj->ui[2]) +
                        (spll_obj->osg_coeff.osg_a1 * spll_obj->osg_qui[1]) +
                        (spll_obj->osg_coeff.osg_a2 * spll_obj->osg_qui[2]);

    spll_obj->osg_qui[2] = spll_obj->osg_qui[1];
    spll_obj->osg_qui[1] = spll_obj->osg_qui[0];

    spll_obj->ui[2] = spll_obj->ui[1];
    spll_obj->ui[1] = spll_obj->ui[0];


    // Park Transform from alpha beta to d-q axis
    spll_obj->u_iQ[0]=(sinVal * spll_obj->osg_ui[0]) +
                         (cosVal * spll_obj->osg_qui[0]);
    spll_obj->u_iD[0]=(sinVal * spll_obj->osg_qui[0]) -
                         (cosVal * spll_obj->osg_ui[0]);
}


#ifdef __cplusplus
}
#endif // extern "C"

#endif /* INC_SPLL_SOGI_H_ */
