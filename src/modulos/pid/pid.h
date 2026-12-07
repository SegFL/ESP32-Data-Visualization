
#include "../../modulos/adc/adc.h"




void pid_control_step(void) ;
float getDCPID(float referencia_mA,int index);
void setPIDParams(float kp, float ki, float kd);
void setPIDTs(float ts);
void getPIDParams(int index, float* kp, float* ki, float* kd) ;
float getPIDTs(int index) ;
void PID_Init(int index, float kp, float ki, float kd, float ts);
void setPIDParams(int index, float kp, float ki, float kd);

float feedforward(float referencia_mA, int index);
bool resetPID(int index);
void PID_EnableFeedforward(int index);

bool setPIDMode(int index, char mode);
char getPIDMode(int index);

// Carga virtual 5: declaracion que faltaba (la funcion existe en pid.cpp con indice)
void setPIDTs(int index, float ts);
// Resetea SOLO el estado interno (integral, error previo, duty, feedforward pendiente,
// filtro de medicion). NO toca Kp/Ki/Kd/Ts (a diferencia de resetPID()).
bool PID_ResetState(int index);
