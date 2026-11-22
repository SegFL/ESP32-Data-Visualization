#ifndef CARGA_ELECTRONICA_H
#define CARGA_ELECTRONICA_H

#include <esp32-hal-ledc.h>
#include <esp32-hal.h>
#include <HardwareSerial.h>
#include <modulos/serialCom/serialCom.h>
#include "../../modulos/pid/pid.h"
#include "../../modulos/adc/adc.h"
#include "../../modulos/nvs/nvs.h"
#include "../../config.h"

#define MODO_CURVA "modo_curva" // Clave NVS para modo curva




//selecciona si se usa un PID o un lazo abierto de control
typedef enum {
    PID,
    NONE
} modoFuncionamiento_t;
//selecciona de donde viene la referencia
typedef enum {
    interface_state,//Interfaz de usuario(manual)
    curve_state//Simulador de curvas
    //mixto: Podria agregar un mix de los 2 modos anteriores: Le hago caso a la curva
    //Pero dejo la posibilidad de setear el valor actual al usuario
} referenceMode_t;

typedef enum {
    ON_t,
    OFF_t
} curve_mode_t;

// Resultado procesado de un punto del barrido
typedef struct {
    float duty_percent;   // duty aplicado en este punto
    float corriente_mA;   // promedio calculado al procesar (se llena en procesarYGuardar)
} PuntoIdentificado_t;

void CargaElectronicaInit();
void CargaElectronicaUpdate();
float PWMSetDC(float dc);
bool PWMSetFrequency(int frecuencies,int index);
bool PWMSetMaxDC(float dc,int index);
void PWMSetCurveMode(curve_mode_t state, int index);
curve_mode_t getCurveMode(int index);
void printCargaElectronica(); 
bool setControlMode(modoFuncionamiento_t mode, int index);
float PWMGetMaxDC(int index);
bool setMaxCurrent(float current);
modoFuncionamiento_t getModoFuncionamiento(int index);
bool setCurrentReference_mA(float current_mA,int index);
bool getPWMConfig(char index, int *channel, int *freq, int *resolution);
float getCurrentReference_mA(int index);
bool setFeedforwardEnabled(bool enabled, int index);
bool getFeedforwardEnabled(bool *enabled, int index);
bool identificacionInit(int pin, int numPuntos, int tiempo_por_punto_s);
void cargarEImprimirIdentificacionNVS(int pin);
bool isIdentificacionRunning(int pin);
PuntoIdentificado_t* getIdentificacionNVS(int pin, int* numPuntos);
bool borrarIdentificacionNVS(int pin);
bool isIdentificacionStoredNVS(int pin);
int getDutyCycle(int index);
float getDutyAplicadoPct(int index);
#endif
