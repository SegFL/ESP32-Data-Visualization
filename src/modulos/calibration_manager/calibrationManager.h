#pragma once
#include <stdint.h>
#include <stdbool.h>

// ════════════════════════════════════════════════════════════════════════════
//  calibrationManager.h
//
//  Módulo de calibración por interpolación lineal por tramos.
//  Soporta calibración absoluta (sensor vs instrumento externo) y
//  calibración relativa: el sensor 4 (ADS1115+ACS712, entrada del DUT) se
//  corrige contra UN INA219 (0-3) de referencia. Los INA219 quedan fijos y
//  solo llevan absoluta. Hay una sola tabla relativa por magnitud.
//
//  Lógica no bloqueante: calibracionUpdate() se llama desde
//  CargaElectronicaUpdate() en cada tick, igual que guardarPuntoIdentificado.
// ════════════════════════════════════════════════════════════════════════════

#define CALIB_MAX_POINTS        10      // máximo de puntos por tabla
#define CALIB_NVS_NAMESPACE     "calib" // namespace NVS dedicado
#define CALIB_MUESTRAS_POR_SEG  20      // debe coincidir con la frecuencia de leerADC()
#define CALIB_STANDBY_S         3       // segundos de estabilización antes de acumular


// ── Tipos de calibración ──────────────────────────────────────────────────
typedef enum {
    CALIB_IDLE,             // sin rutina activa
    CALIB_ACUMULANDO,       // acumulando muestras del punto actual
    CALIB_ESPERANDO_USUARIO,// muestras congeladas, esperando input UART
    CALIB_FINALIZANDO       // procesando y guardando
} CalibEstado_t;

typedef enum {
    CALIB_ABSOLUTA,
    CALIB_RELATIVA
} CalibTipo_t;

// ── Par de calibración ────────────────────────────────────────────────────
typedef struct {
    float measured;     // lo que leyó el sensor
    float real;         // lo que midió el instrumento externo (o el INA219 de referencia en la relativa)
} CalibPar_t;

// ── Tabla de calibración (corriente o tensión) ────────────────────────────
typedef struct {
    CalibPar_t puntos[CALIB_MAX_POINTS];
    int        count;
    bool       activa;  // true = se aplica en applyCurrentCalib / applyVoltageCalib
} CalibTabla_t;


// ════════════════════════════════════════════════════════════════════════════
//  API pública
// ════════════════════════════════════════════════════════════════════════════

// ── Init del módulo (llamar una vez en setup) ─────────────────────────────
void calibrationManagerInit();

// ── Calibración absoluta ──────────────────────────────────────────────────

// Inicia la rutina de calibración absoluta de corriente para un sensor.
// Configura PID en modo corriente, distribuye numPuntos setpoints entre
// 0 y I_max del sensor, y arranca la acumulación de muestras.
// segundosPorPunto: tiempo de estabilización + acumulación por punto.

bool calibracionAbsolutaInit(int sensor, int numPuntos, int segundosPorPunto);
// Llamar desde CargaElectronicaUpdate() en cada tick.
// Acumula muestras; al completar un punto congela el promedio y espera al usuario.
void calibracionUpdate(int sensor, float muestra_mA);

// El parser UART llama a esta función cuando el usuario ingresa el valor real.
// Guarda el par (valorCongelado, valorReal), avanza al siguiente punto o finaliza.
bool calibracionRecibirValorReal(int sensor, float valorReal_mA);

// Aborta la rutina en curso, restaura el modo previo y libera memoria.
void calibracionAbortar(int sensor);


// ── Calibración relativa ──────────────────────────────────────────────────

// Inicia calibración relativa del sensor 4 contra el INA219 'sensor' (0-3).
// INA219 y sensor 4 en serie, sin DUT; la carga del canal 'sensor' impone la
// corriente por PID. No bloqueante: usa el mismo mecanismo de calibracionUpdate().
// El usuario NO ingresa valores: el valor real es la lectura del INA219.
// Reemplaza entera la tabla relativa anterior del sensor 4.
bool calibracionRelativaInit(int sensor,
                              int numPuntos, int segundosPorPunto);

// ── NVS ──────────────────────────────────────────────────────────────────
bool guardarCalibracionAbsoluta(int sensor);
bool guardarCalibracionRelativa(int sensor);  // sensor = 4 (única tabla relativa)
bool cargarCalibracionNVS(int sensor);     // carga absoluta + relativa si existen


// ── Aplicación de calibración (llamar desde getData()) ───────────────────
float applyCurrentCalib(int sensor, float current_mA);
float applyVoltageCalib(int sensor, float voltage_V);


// ── Estado y diagnóstico ──────────────────────────────────────────────────
bool calibracionActiva(int sensor);                 // rutina en curso
bool calibracionDisponible(int sensor);             // tabla cargada y activa
void setCalibracionFlag(int sensor, bool activa);   // activar/desactivar aplicación
bool getCalibracionFlag(int sensor);
CalibEstado_t getCalibEstado(int sensor);

void imprimirCalibracionAbsoluta(int sensor);
void imprimirCalibracionRelativa(int sensor);
void imprimirCalibracionTodas();
float applyCurrentCalibAbsOnly(int sensor, float current_mA);

// Flags independientes. La relativa solo existe para el sensor 4; set* devuelve
// false si el sensor no es el 4 o si se quiere activar sin tabla. No persisten.
void  setAbsoluteCalibFlag(int sensor, bool activa);
bool  getAbsoluteCalibFlag(int sensor);
bool  setRelativeCalibFlag(int sensor, bool activa);
bool  getRelativeCalibFlag(int sensor);
bool  persistirFlagAbsoluta(int sensor);
bool  persistirFlagRelativa(int sensor);

bool calibracionTensionAbsolutaInit(int sensor, int numPuntos, int segundosPorPunto);
bool calibracionTensionRelativaInit(int sensor, int numPuntos, int segundosPorPunto); // sensor = INA219 de referencia (0-3); corrige al 4
bool calibracionTensionRecibirValor(int sensor, float valor);
int  calibracionTensionEsperando();
void calibracionTensionUpdate(const float* v);
void calibracionTensionAbortar(int sensor);
void imprimirCalibracionTensionAbsoluta(int sensor);
void imprimirCalibracionTensionRelativa(int sensor);
bool getAbsoluteTensionFlag(int sensor);
void setAbsoluteTensionFlag(int sensor, bool activa);
bool getRelativeTensionFlag(int sensor);
bool setRelativeTensionFlag(int sensor, bool activa);
bool persistirFlagTensionAbsoluta(int sensor);
bool persistirFlagTensionRelativa(int sensor);
