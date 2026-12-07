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

// ============================================================
// CARGA VIRTUAL 5: cargas 2 y 3 en paralelo (solo modo corriente)
// ============================================================
// El indice 5 NO existe en hardware. Nunca debe usarse para indexar arrays
// dimensionados con NUMBER_OF_SENSORS / NUMBER_OF_ELECTRONIC_LOADS.
// Las funciones publicas de este modulo lo interceptan antes de indexar.
#define CARGA_VIRTUAL_PARALELO   5
#define CARGA5_ESCLAVA_A         2   // maestra de parametros PID (se copian de esta)
#define CARGA5_ESCLAVA_B         3   // recibe la copia; sus parametros se restauran al desactivar

static_assert(CARGA_VIRTUAL_PARALELO >= NUMBER_OF_ELECTRONIC_LOADS &&
              CARGA_VIRTUAL_PARALELO >= NUMBER_OF_SENSORS,
              "CARGA_VIRTUAL_PARALELO no puede coincidir con un canal fisico");
static_assert(CARGA5_ESCLAVA_A < NUMBER_OF_SENSORS && CARGA5_ESCLAVA_B < NUMBER_OF_SENSORS,
              "Las cargas esclavas deben tener sensor");

bool  carga5SolicitarActivacion();      // valida precondiciones y pide la activacion a la tarea de control
bool  carga5SolicitarDesactivacion();
bool  carga5Activa();                   // true si esta activa o con activacion pendiente
bool  carga5BloqueaCanal(int index);    // true (e imprime aviso) si index es 2/3 y la carga 5 esta activa
float carga5GetMaxRef_mA();
void  carga5ImprimirEstado();

// ============================================================
// PROTECCIONES POR CANAL (limites fijos por firmware, con latch)
// ============================================================
// Se evaluan en cada ciclo de control (CargaElectronicaUpdate), en cualquier modo
// (manual, curva, PID, NONE, carga 5, identificacion, calibracion), con V, I y P
// medidos y calibrados. Al superar un limite: duty = 0 inmediato en la/s carga/s
// asociada/s, referencia a -1 y latch hasta reset desde el menu.
//   Sensor 0/1 (INA219)          -> carga 0/1 : 12 V, 1.5 A, 12 W
//   Sensor 2/3 (INA219)          -> carga 2/3 : 22 V, 5.5 A, 65 W
//   Sensor 4 (ADS1115+ACS712)    -> cargas 0-3: 40 V, 11 A, 400 W (entrada)
// Con la carga 5 activa, un disparo en 2 o 3 apaga ambas.
#define PROT_RESET_TODOS   (-1)
bool proteccionSolicitarReset(int sensor);  // sensor 0..NUMBER_OF_SENSORS-1 o PROT_RESET_TODOS. Se aplica en el proximo ciclo de control
bool proteccionCargaBloqueada(int index);   // true si la carga (0..4, o 5 = 2|3) esta apagada por proteccion
bool proteccionHayDisparos();
void proteccionImprimirEstado();
#endif
