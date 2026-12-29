#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef enum {
    PID_MODE_POSITION = 0,
    PID_MODE_ADD
} PID_MODE_TypeDef;

typedef struct {
    PID_MODE_TypeDef mode;
    float kp;
    float ki;
    float kd;
    float iOutMax;
    float outMax;
    float dAlpha;     /* D-term low-pass coefficient; <=0 or >=1 disables it. */
    float iSepThres;  /* Integrate only below this error; <=0 disables separation. */
} PID_InitTypeDef;

typedef struct {
    PID_MODE_TypeDef mode;

    float set;
    float desired;
    float measured;
    float err3[3];

    float kp;
    float ki;
    float kd;

    float pOut;
    float iOut;
    float dOut;
    float out;

    float iOutMax;
    float outMax;
    float last_meas;
    float dFilt;
    float dAlpha;
    float iSepThres;
    uint8_t primed;
} PID_HandleTypeDef;

/* dt is in seconds. Invalid dt returns the previous output unchanged. */
float PID_calc(PID_HandleTypeDef *pid, float exp_data, float real_data, float dt);
void PID_init(PID_HandleTypeDef *pid, const PID_InitTypeDef *init);
void PID_cleardata(PID_HandleTypeDef *pid);
void PID_loadparam(PID_HandleTypeDef *pid, float kp, float ki, float kd);

#endif /* PID_H */
