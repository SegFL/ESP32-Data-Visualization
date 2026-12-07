#ifndef SIMULADORCURVAS_H
#define SIMULADORCURVAS_H
#include <stdint.h>
#include "../../modulos/time/time.h"

#include <stdio.h>
#include <modulos/serialCom/serialCom.h>
#include "nvs.h"
#include "../../config.h"
typedef enum {
    STEP,
    LINEAR,
    S_CURVE //Sin implementar


}aproximation_point_type_t;

// Definición del typedef para un punto con dos enteros
typedef struct {
    int tiempo;        // centesimas de segundo (antes: segundos). Ver TIME_UNIT_MS
    float value;
    aproximation_point_type_t type; 
} point_t;

typedef struct {
 int index_pasos,numero_pasos=0; //Contador de pasos dentro del segmento
 float delta_v,delta_t,pendiente,incremento=0.0f;
} linear_parameters_t;
// Definición del typedef para una estructura que contiene un puntero a point_t 
// y seis variables enteras
typedef struct {
    int id;
    point_t *point;   // Puntero al tipo point_t
    float Imax;
    float Imin;
    float Vmax;
    float Vmin;
    float Pmax;
    float Pmin;
    int contador;
    int currentIndex;  
    int size;
    int pin;
    uint32_t timestamp;
    bool enabled;
    linear_parameters_t linear_parameters;//Parametros
    uint16_t repeticiones;      // Cantidad total de veces que se ejecuta la curva (1 = una sola vez)
    uint16_t repeticionActual;  // Repeticion en curso, 0 .. repeticiones-1
} curve_t;

// Rango admitido para la cantidad de repeticiones (entra en uint16_t)
#define CURVE_REPETICIONES_MIN 1
#define CURVE_REPETICIONES_MAX 10000



int createCurve(int pin);
int addPointToCurve(int curveId, float tiempo_s, float value,aproximation_point_type_t type); // tiempo_s en segundos, admite decimales
void UpdateCurve(curve_t *curve) ;
curve_t** newCurveArray(int size);
void printCurves();
float getCurveValue(int curveId, bool* isNewStep);
bool validateCurve(curve_t *curve); // NUEVA: Función de validación
void sendCurves();
void simuladorCurvasInit(int size);
bool deleteCurve(int curveId); // NUEVA: Función para eliminar curva
int getCurveCount(); // NUEVA: Función para obtener cantidad de curvas
bool enableCurve(int curveId, int pin);
void saveCurveNVS(const char* key, int curveId);
bool loadCurveNVS(const char* key);
bool deleteCurveNVS(const char* key);
void printCurve(curve_t* c) ;
bool printCurveFromNvs(const char* key);
void printPinToCurve();
bool asociarCurvaAPin(int curveId, int pin, long repeticiones = 1); // repeticiones en [CURVE_REPETICIONES_MIN, CURVE_REPETICIONES_MAX]
int getCurveArraySize();
int loadIDsavedNVS(void);
bool checkLimits(int pin, float I, float V, float P);
bool setLimits(int curveId, float Imax, float Imin, float Vmax, float Vmin, float Pmax, float Pmin);
void printAllCurvesNvs();
int getPosWithId(int curveId);
void printLimits(int curveId);
void printAllLimits();
void desasociarCurvaDePin(int pin);
#endif // SIMULADORCURVAS_H
