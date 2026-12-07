#ifndef ADC_H
#define ADC_H
#include "ADCData.h"
#include <Arduino.h>
#include <modulos/serialCom/serialCom.h>
#include <modulos/ina219/ina219.h>
#include "../queueCom/queueCom.h"
#include "../../config.h"
#include <freertos/semphr.h>


void adcInit() ;
void  leerADC();
float getLastCurrentData(int index);
float getLastBusVoltage(int index);
float getLastPowerData(int index);
// Lectura atomica de I, V y P de un sensor (misma muestra). false si no se obtuvo el mutex.
bool getLastMeasurement(int index, float* current_mA, float* busVoltage_V, float* power_mW);
bool ADCEmpty();
bool setSensorState(uint8_t index, bool state);
bool getSensorState(uint8_t index);
#endif // ADC_H
