// ════════════════════════════════════════════════════════════════════════════
//  calibrationManager.cpp
//
//  Calibración no bloqueante por interpolación lineal por tramos.
//
//  Convención de la calibración RELATIVA (corriente y tensión):
//    - La REFERENCIA es SIEMPRE el CALIB_SENSOR_REL (4: ACS712+ADS1115), que
//      mide la entrada del DUT. Al sensor 4 solo se le aplica su absoluta.
//    - Cada INA219 (0-3) tiene su propia tabla relativa contra el sensor 4
//      (tablaRelativa[k] / tablaTensionRel[k]) con flag propio; todas pueden
//      estar activas a la vez.
//    - Par guardado: measured = lectura del INA219 k, real = lectura del
//      sensor 4. Ambas con la absoluta aplicada y sin relativa.
//    - En corriente, el canal k es el que impone la corriente por PID durante
//      la rutina (INA219 k y sensor 4 en serie, sin DUT).
//    - Claves NVS: relI_* / relV_*. Las claves viejas (rel_*, vrel_*, con la
//      convención invertida) se migran una vez invirtiendo los pares y quedan
//      DESACTIVADAS hasta que el usuario las active.
// ════════════════════════════════════════════════════════════════════════════

#include "calibrationManager.h"
#include <Arduino.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// Headers del sistema — ajustar paths según tu proyecto
#include <modulos/serialCom/serialCom.h>
#include <modulos/ina219/ina219.h>          // getLastCurrentData, getLastBusVoltage
#include <modulos/carga_electronica/carga_electronica.h>  // setControlMode, setCurrentReference_mA
#include <modulos/pid/pid.h>                // setPIDMode, PID_Init, getDCPID

// Sensor que se corrige en la calibración relativa (ACS712 + ADS1115)
#define CALIB_SENSOR_REL 4

// Clave NVS legacy de la referencia relativa activa (convención vieja, solo se borra)
#define CALIB_NVS_KEY_REF "rel_ref"

// Corriente máxima por sensor — debe coincidir con INA219_MAX_CURRENT_A
// y con el rango real del ACS712 para el sensor 4
static const float CALIB_IMAX_mA[NUMBER_OF_SENSORS] = {
    1500.0f,    // sensor 0 — INA219, R=0.12Ω, PGA_4_160MV
    1500.0f,    // sensor 1 — INA219, R=0.10Ω
    5000.0f,    // sensor 2 — INA219, R=0.10Ω
    5000.0f,    // sensor 3 — INA219, R=0.05Ω, PGA_8_320MV deberia ser 6000
    5000.0f,   // sensor 4 — ADS1115 + ACS712 20A Lo modifique poruqe no tengo como caibar algo a 20A
};


// ════════════════════════════════════════════════════════════════════════════
//  Estructura interna de una calibración en curso
//  Espejo exacto del patrón Identificacion_t
// ════════════════════════════════════════════════════════════════════════════
typedef struct {
    // Configuración
    int           sensor;               // sensor calibrado; también el canal que impone
                                        // la carga por PID (en relativa: el INA219 k)
    int           numPuntos;
    int           muestras_por_punto;   // segundosPorPunto * CALIB_MUESTRAS_POR_SEG
    CalibTipo_t   tipo;

    // Solo para calibración relativa
    double        sumaS4;               // acumulador del sensor 4 = referencia (2ª mitad del punto)
    int           nS4;                  // cantidad de muestras acumuladas

    // Flags previas del sensor calibrado, para restaurar al abortar
    bool          prev_flagAbs;
    bool          prev_flagRel;

    // Vectores dinámicos (mismo patrón que Identificacion_t)
    float*        setpoints_mA;         // [numPuntos] corrientes a imponer
    float**       mediciones;           // [numPuntos][muestras_por_punto]
    CalibPar_t*   resultados;           // [numPuntos] pares (measured, real)

    // Estado de avance
    int           puntoActual;
    int           muestraActual;
    int           llamadasTotales;      // para ignorar el standby inicial
    float         valorCongelado_mA;    // promedio calculado, esperando usuario
    CalibEstado_t estado;

    // Estado previo para restaurar al finalizar
    modoFuncionamiento_t prev_modo;
    curve_mode_t         prev_curve;
    bool                 prev_ff;

} Calibracion_t;


// ════════════════════════════════════════════════════════════════════════════
//  Estado global
// ════════════════════════════════════════════════════════════════════════════

// Rutinas en curso (una por sensor)
static Calibracion_t* calibraciones[NUMBER_OF_SENSORS] = {nullptr};

// Tablas de calibración activas — se cargan desde NVS al init
// o se escriben al finalizar una rutina
static CalibTabla_t tablaCorreinte[NUMBER_OF_SENSORS];  // absoluta
static CalibTabla_t tablaRelativa[NUMBER_OF_SENSORS];   // relativa de cada INA219 (0-3) contra el sensor 4


// ════════════════════════════════════════════════════════════════════════════
//  Helpers privados
// ════════════════════════════════════════════════════════════════════════════

// Construye la clave NVS igual que makeKey() en carga_electronica
static void makeCalibKey(char* out, size_t outSize,
                          const char* base, int sensor) {
    snprintf(out, outSize, "%s_%d", base, sensor);
}

// Promedio de la segunda mitad del vector — igual que calcularPromedio()
static float promediarSegundaMitad(float* muestras, int total) {
    if (muestras == nullptr || total <= 0) return 0.0f;
    int inicio = total / 2;
    float suma = 0.0f;
    for (int i = inicio; i < total; i++) {
        suma += muestras[i];
    }
    return suma / (float)(total - inicio);
}

// Interpolación lineal por tramos sobre una CalibTabla_t
// Si el valor cae fuera del rango, extrapola con el segmento extremo
static float interpolate(const CalibTabla_t& tabla, float value) {
    const int n = tabla.count;
    if (n <= 0) return value;
    if (n == 1) return tabla.puntos[0].real;

    // Extrapolación por debajo
    if (value <= tabla.puntos[0].measured) {
        float dx = tabla.puntos[1].measured - tabla.puntos[0].measured;
        if (dx == 0.0f) return tabla.puntos[0].real;
        float slope = (tabla.puntos[1].real - tabla.puntos[0].real) / dx;
        return tabla.puntos[0].real + slope * (value - tabla.puntos[0].measured);
    }

    // Extrapolación por encima
    if (value >= tabla.puntos[n-1].measured) {
        float dx = tabla.puntos[n-1].measured - tabla.puntos[n-2].measured;
        if (dx == 0.0f) return tabla.puntos[n-1].real;
        float slope = (tabla.puntos[n-1].real - tabla.puntos[n-2].real) / dx;
        return tabla.puntos[n-1].real + slope * (value - tabla.puntos[n-1].measured);
    }

    // Interpolación dentro del rango
    for (int i = 0; i < n - 1; i++) {
        if (value >= tabla.puntos[i].measured &&
            value <= tabla.puntos[i+1].measured) {
            float dx = tabla.puntos[i+1].measured - tabla.puntos[i].measured;
            if (dx == 0.0f) return tabla.puntos[i].real;
            float t = (value - tabla.puntos[i].measured) / dx;
            return tabla.puntos[i].real + t * (tabla.puntos[i+1].real - tabla.puntos[i].real);
        }
    }

    return value; // no debería llegar acá
}

// Libera toda la memoria dinámica de una calibración en curso
static void liberarCalibracion(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    Calibracion_t* c = calibraciones[sensor];
    if (c == nullptr) return;

    if (c->setpoints_mA != nullptr) {
        free(c->setpoints_mA);
        c->setpoints_mA = nullptr;
    }

    if (c->mediciones != nullptr) {
        for (int i = 0; i < c->numPuntos; i++) {
            if (c->mediciones[i] != nullptr) {
                free(c->mediciones[i]);
                c->mediciones[i] = nullptr;
            }
        }
        free(c->mediciones);
        c->mediciones = nullptr;
    }

    if (c->resultados != nullptr) {
        free(c->resultados);
        c->resultados = nullptr;
    }

    free(c);
    calibraciones[sensor] = nullptr;

    writeSerialComln(String("[CALIB] Memoria liberada — sensor ") + String(sensor));
}

// Restaura el modo de funcionamiento previo a la calibración y las flags
// (absoluta y relativa) del sensor calibrado. Al finalizar con éxito se llama
// ANTES de escribir la tabla nueva, que después pisa la flag correspondiente.
static void restaurarModo(int sensor) {
    Calibracion_t* c = calibraciones[sensor];
    if (c == nullptr) return;
    PWMSetCurveMode(c->prev_curve, sensor);
    setControlMode(c->prev_modo, sensor);
    setFeedforwardEnabled(c->prev_ff, sensor);
    tablaCorreinte[sensor].activa = c->prev_flagAbs;
    if (sensor != CALIB_SENSOR_REL) {
        tablaRelativa[sensor].activa = c->prev_flagRel;
    }
}

// Calcula los setpoints distribuidos uniformemente entre 0 e I_max
static void calcularSetpoints(float* setpoints, int numPuntos, float imax_mA) {
    if (numPuntos == 1) {
        setpoints[0] = imax_mA;
        return;
    }
    float paso = imax_mA / (float)(numPuntos - 1);
    for (int i = 0; i < numPuntos; i++) {
        setpoints[i] = i * paso;
    }
}

// Impone el setpoint del punto actual vía PID
static void imponerSetpoint(int sensor, float setpoint_mA) {
    setCurrentReference_mA(setpoint_mA, sensor);
}
// ════════════════════════════════════════════════════════════════════════════
//  CALIBRACIÓN DE TENSIÓN (absoluta y relativa)
//
//  PEGAR en calibrationManager.cpp justo DESPUÉS de la función imponerSetpoint()
//  y ANTES de la sección "Procesado final y guardado en NVS".
//
//  - La tensión no la impone el equipo (depende de la fuente externa), así que
//    la rutina espera al usuario en cada punto:
//        valor >= 0 : el usuario ya ajustó la fuente. Absoluta: es la tensión
//                     real medida con el tester. Relativa: tensión nominal
//                     (solo informativa; la real sale del sensor 4).
//        valor = -1 : SALTEAR el punto (no se guarda; la curva interpola o
//                     extrapola con los puntos que sí se guardaron).
//        valor = -2 : ABORTAR la rutina.
//  - Absoluta: par (lectura del sensor, valor del usuario).
//  - Relativa: par (lectura del INA219 k, lectura del sensor 4 = referencia).
//    Las dos usan la tensión ya corregida por firmware y por la absoluta.
// ════════════════════════════════════════════════════════════════════════════

#define V_CAL_MUESTRAS_POR_SEG 20          // leerADC() corre cada 50 ms
#define CALIB_NVS_KEY_VREF     "vrel_ref"          // legacy: solo se borra

typedef enum {
    VCAL_ESPERA_USUARIO,
    VCAL_ESTABILIZANDO,
    VCAL_ACUMULANDO
} VCalFase_t;

typedef struct {
    int         sensor;               // sensor calibrado (en relativa: INA219 k, 0-3)
    CalibTipo_t tipo;
    int         numPuntos;
    int         muestras_por_punto;
    int         puntoActual;
    int         muestraActual;
    int         llamadas;
    int         guardados;            // puntos válidos (no salteados)
    int         nMuestras;
    double      sumaMed;              // acumulador del sensor que se corrige
    double      sumaRef;              // acumulador del sensor 4 = referencia (solo relativa)
    float       valorIngresado;       // tensión ingresada por el usuario (absoluta)
    bool        prev_flagAbs;
    bool        prev_flagRel;
    VCalFase_t  fase;
    CalibPar_t  resultados[CALIB_MAX_POINTS];
} CalibV_t;

static CalibV_t*    calibV[NUMBER_OF_SENSORS] = {nullptr};
static CalibTabla_t tablaTension[NUMBER_OF_SENSORS];      // absoluta
static CalibTabla_t tablaTensionRel[NUMBER_OF_SENSORS];   // relativa de cada INA219 (0-3) contra el sensor 4

// ── NVS ─────────────────────────────────────────────────────────────────────
static bool guardarTensionAbs(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;
    CalibTabla_t* t = &tablaTension[sensor];
    nvs_handle_t h;
    if (nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        writeSerialComln(String("[CALIB V] Error al abrir NVS (absoluta)"));
        return false;
    }
    char key[32];
    makeCalibKey(key, sizeof(key), "vabs_npts", sensor);
    nvs_set_i32(h, key, t->count);
    makeCalibKey(key, sizeof(key), "vabs_data", sensor);
    nvs_set_blob(h, key, t->puntos, sizeof(CalibPar_t) * t->count);
    makeCalibKey(key, sizeof(key), "vabs_flag", sensor);
    nvs_set_i32(h, key, (int32_t)t->activa);
    nvs_commit(h);
    nvs_close(h);
    writeSerialComln(String("[CALIB V] Absoluta guardada - sensor ") + String(sensor));
    return true;
}

static bool guardarTensionRel(int ref) {
    if (ref < 0 || ref >= NUMBER_OF_SENSORS || ref == CALIB_SENSOR_REL) return false;
    CalibTabla_t* t = &tablaTensionRel[ref];
    nvs_handle_t h;
    if (nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        writeSerialComln(String("[CALIB V] Error al abrir NVS (relativa)"));
        return false;
    }
    char key[32];
    makeCalibKey(key, sizeof(key), "relV_npts", ref);
    nvs_set_i32(h, key, t->count);
    makeCalibKey(key, sizeof(key), "relV_data", ref);
    nvs_set_blob(h, key, t->puntos, sizeof(CalibPar_t) * t->count);
    makeCalibKey(key, sizeof(key), "relV_flag", ref);
    nvs_set_i32(h, key, (int32_t)t->activa);
    nvs_commit(h);
    nvs_close(h);
    writeSerialComln(String("[CALIB V] Relativa guardada - sensor ") + String(ref) +
                     String(" vs sensor ") + String(CALIB_SENSOR_REL));
    return true;
}

static void cargarTensionNVS(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    nvs_handle_t h;
    if (nvs_open(CALIB_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) return;

    char key[32];
    int32_t npts = 0;
    int32_t flag = 0;

    // Absoluta
    makeCalibKey(key, sizeof(key), "vabs_npts", sensor);
    if (nvs_get_i32(h, key, &npts) == ESP_OK && npts > 0 && npts <= CALIB_MAX_POINTS) {
        size_t blobSize = sizeof(CalibPar_t) * npts;
        makeCalibKey(key, sizeof(key), "vabs_data", sensor);
        if (nvs_get_blob(h, key, tablaTension[sensor].puntos, &blobSize) == ESP_OK) {
            tablaTension[sensor].count = npts;
            flag = 0;
            makeCalibKey(key, sizeof(key), "vabs_flag", sensor);
            if (nvs_get_i32(h, key, &flag) == ESP_OK) tablaTension[sensor].activa = (bool)flag;
            writeSerialComln(String("[CALIB V] Absoluta cargada - sensor ") + String(sensor) +
                             String(" | ") + String((int)npts) + String(" puntos"));
        }
    }

    // Relativa (solo INA219 0-3; el sensor 4 es la referencia)
    npts = 0;
    makeCalibKey(key, sizeof(key), "relV_npts", sensor);
    if (sensor != CALIB_SENSOR_REL &&
        nvs_get_i32(h, key, &npts) == ESP_OK && npts > 0 && npts <= CALIB_MAX_POINTS) {
        size_t blobSize = sizeof(CalibPar_t) * npts;
        makeCalibKey(key, sizeof(key), "relV_data", sensor);
        if (nvs_get_blob(h, key, tablaTensionRel[sensor].puntos, &blobSize) == ESP_OK) {
            tablaTensionRel[sensor].count = npts;
            flag = 0;
            makeCalibKey(key, sizeof(key), "relV_flag", sensor);
            nvs_get_i32(h, key, &flag);
            tablaTensionRel[sensor].activa = (bool)flag;
            writeSerialComln(String("[CALIB V] Relativa cargada - sensor ") + String(sensor) +
                             String(" | ") + String((int)npts) + String(" puntos"));
        }
    }
    nvs_close(h);
}

// ── Helpers ─────────────────────────────────────────────────────────────────
// interpolate() necesita 'measured' creciente: ordeno por si el usuario no
// aplicó las tensiones en orden ascendente
static void ordenarPares(CalibPar_t* p, int n) {
    for (int i = 1; i < n; i++) {
        CalibPar_t k = p[i];
        int j = i - 1;
        while (j >= 0 && p[j].measured > k.measured) {
            p[j + 1] = p[j];
            j--;
        }
        p[j + 1] = k;
    }
}

static void liberarCalibV(int s) {
    if (s < 0 || s >= NUMBER_OF_SENSORS || calibV[s] == nullptr) return;
    free(calibV[s]);
    calibV[s] = nullptr;
}

// Devuelve las flags al estado previo a la rutina (aborto o fin)
static void restaurarV(int s) {
    CalibV_t* c = calibV[s];
    if (c == nullptr) return;
    tablaTension[s].activa = c->prev_flagAbs;
    if (s != CALIB_SENSOR_REL) tablaTensionRel[s].activa = c->prev_flagRel;
}

static void promptPuntoV(int s) {
    CalibV_t* c = calibV[s];
    if (c == nullptr) return;
    String msg = String("[CALIB V] Punto ") + String(c->puntoActual + 1) + String("/") +
                 String(c->numPuntos) + String(" | Ajusta la fuente y espera que estabilice. ");
    if (c->tipo == CALIB_ABSOLUTA) {
        msg += "Ingresa la tension REAL (V), -1 para saltear el punto, -2 para abortar:";
    } else {
        msg += "Ingresa la tension nominal (V, solo informativa; la real sale del sensor 4), -1 para saltear, -2 para abortar:";
    }
    writeSerialComln(msg);
}

static void finalizarV(int s) {
    CalibV_t* c = calibV[s];
    if (c == nullptr) return;

    const int n = c->guardados;
    if (n < 2) {
        writeSerialComln(String("[CALIB V] Menos de 2 puntos validos: no se guarda nada"));
        calibracionTensionAbortar(s);
        return;
    }

    ordenarPares(c->resultados, n);
    restaurarV(s);

    if (c->tipo == CALIB_ABSOLUTA) {
        tablaTension[s].count  = n;
        tablaTension[s].activa = true;
        for (int i = 0; i < n; i++) tablaTension[s].puntos[i] = c->resultados[i];
        guardarTensionAbs(s);

        // Las relativas se calcularon sobre las absolutas vigentes: si cambia la base, quedan invalidas
        if (s == CALIB_SENSOR_REL) {
            // Cambio la referencia: todas las relativas pierden validez
            for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
                if (i == CALIB_SENSOR_REL) continue;
                if (tablaTensionRel[i].activa) {
                    tablaTensionRel[i].activa = false;
                    if (tablaTensionRel[i].count > 0) guardarTensionRel(i);
                }
            }
            writeSerialComln(String("[CALIB V] Absoluta del sensor 4 cambio: relativas de 0-3 invalidadas"));
        } else if (tablaTensionRel[s].activa) {
            tablaTensionRel[s].activa = false;
            if (tablaTensionRel[s].count > 0) guardarTensionRel(s);
            writeSerialComln(String("[CALIB V] Absoluta del sensor ") + String(s) +
                             String(" cambio: su relativa fue invalidada"));
        }

        writeSerialComln(String("[CALIB V] === ABSOLUTA SENSOR ") + String(s) + String(" ==="));
        for (int i = 0; i < n; i++) {
            char buf[64];
            snprintf(buf, sizeof(buf), "  [%d] sensor=%.3f V  real=%.3f V",
                     i, c->resultados[i].measured, c->resultados[i].real);
            writeSerialComln(String(buf));
        }
        writeSerialComln(String("[CALIB V] === FIN ==="));
        liberarCalibV(s);

    } else {
        tablaTensionRel[s].count  = n;
        tablaTensionRel[s].activa = true;
        for (int i = 0; i < n; i++) tablaTensionRel[s].puntos[i] = c->resultados[i];
        guardarTensionRel(s);

        writeSerialComln(String("[CALIB V] === RELATIVA sensor ") + String(s) +
                         String(" vs ref sensor ") + String(CALIB_SENSOR_REL) + String(" ==="));
        for (int i = 0; i < n; i++) {
            char buf[64];
            snprintf(buf, sizeof(buf), "  [%d] sensor%d=%.3f V  ref%d=%.3f V",
                     i, s, c->resultados[i].measured, CALIB_SENSOR_REL, c->resultados[i].real);
            writeSerialComln(String(buf));
        }
        writeSerialComln(String("[CALIB V] === FIN ==="));
        liberarCalibV(s);
    }
}

static void cerrarPuntoV(int s) {
    CalibV_t* c = calibV[s];
    if (c == nullptr) return;

    const int   nm   = (c->nMuestras > 0) ? c->nMuestras : 1;
    const float med  = (float)(c->sumaMed / (double)nm);
    const float real = (c->tipo == CALIB_ABSOLUTA) ? c->valorIngresado
                                                   : (float)(c->sumaRef / (double)nm);

    c->resultados[c->guardados].measured = med;
    c->resultados[c->guardados].real     = real;
    c->guardados++;

    writeSerialComln(String("[CALIB V] Punto ") + String(c->puntoActual + 1) +
                     String(" | sensor=") + String(med, 3) +
                     String(" V | ") + String(c->tipo == CALIB_ABSOLUTA ? "real=" : "ref4=") +
                     String(real, 3) + String(" V"));

    c->puntoActual++;
    c->muestraActual = 0;
    c->llamadas      = 0;

    if (c->puntoActual >= c->numPuntos) {
        finalizarV(s);
    } else {
        c->fase = VCAL_ESPERA_USUARIO;
        promptPuntoV(s);
    }
}

// ── API pública de la calibración de tensión ────────────────────────────────
static CalibV_t* allocCalibV(int sensor, int numPuntos, int segundosPorPunto, CalibTipo_t tipo) {
    CalibV_t* c = (CalibV_t*)malloc(sizeof(CalibV_t));
    if (c == nullptr) {
        writeSerialComln(String("[CALIB V] Sin memoria"));
        return nullptr;
    }
    memset(c, 0, sizeof(CalibV_t));
    c->sensor             = sensor;
    c->tipo               = tipo;
    c->numPuntos          = numPuntos;
    c->muestras_por_punto = segundosPorPunto * V_CAL_MUESTRAS_POR_SEG;
    c->prev_flagAbs       = tablaTension[sensor].activa;
    c->prev_flagRel       = tablaTensionRel[sensor].activa;
    c->fase               = VCAL_ESPERA_USUARIO;
    return c;
}

bool calibracionTensionAbsolutaInit(int sensor, int numPuntos, int segundosPorPunto) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) {
        writeSerialComln(String("[CALIB V] sensor invalido"));
        return false;
    }
    if (numPuntos < 2 || numPuntos > CALIB_MAX_POINTS) {
        writeSerialComln(String("[CALIB V] numPuntos debe estar entre 2 y ") + String(CALIB_MAX_POINTS));
        return false;
    }
    if (segundosPorPunto <= 0 || segundosPorPunto > 60) {
        writeSerialComln(String("[CALIB V] segundosPorPunto invalido (1-60)"));
        return false;
    }
    if (calibV[sensor] != nullptr) calibracionTensionAbortar(sensor);

    CalibV_t* c = allocCalibV(sensor, numPuntos, segundosPorPunto, CALIB_ABSOLUTA);
    if (c == nullptr) return false;

    // Para calibrar uso la tension cruda (solo firmware): apago la absoluta de este
    // sensor y su relativa (si es un INA219). Se restauran en restaurarV().
    tablaTension[sensor].activa = false;
    if (sensor != CALIB_SENSOR_REL) tablaTensionRel[sensor].activa = false;

    calibV[sensor] = c;
    writeSerialComln(String("[CALIB V] Absoluta iniciada - sensor=") + String(sensor) +
                     String(" puntos=") + String(numPuntos) +
                     String(" seg/punto=") + String(segundosPorPunto));
    promptPuntoV(sensor);
    return true;
}

// sensor = INA219 (0-3) que se corrige contra el sensor 4 (referencia fija).
bool calibracionTensionRelativaInit(int sensor, int numPuntos, int segundosPorPunto) {
    const int sensorRef = sensor;   // nombre historico del parametro; ahora es el sensor calibrado
    if (sensorRef < 0 || sensorRef >= NUMBER_OF_SENSORS || sensorRef == CALIB_SENSOR_REL) {
        writeSerialComln(String("[CALIB V] Sensor invalido: la relativa se calibra en un INA219 (0-3)"));
        return false;
    }
    if (numPuntos < 2 || numPuntos > CALIB_MAX_POINTS) {
        writeSerialComln(String("[CALIB V] numPuntos debe estar entre 2 y ") + String(CALIB_MAX_POINTS));
        return false;
    }
    if (segundosPorPunto <= 0 || segundosPorPunto > 60) {
        writeSerialComln(String("[CALIB V] segundosPorPunto invalido (1-60)"));
        return false;
    }
    if (calibV[CALIB_SENSOR_REL] != nullptr) {
        writeSerialComln(String("[CALIB V] Hay una absoluta del sensor 4 en curso: terminala o abortala antes"));
        return false;
    }
    for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
        if (i != sensorRef && calibV[i] != nullptr && calibV[i]->tipo == CALIB_RELATIVA) {
            writeSerialComln(String("[CALIB V] Ya hay una relativa en curso (sensor ") + String(i) +
                             String("): terminala o abortala antes"));
            return false;
        }
    }
    if (!tablaTension[CALIB_SENSOR_REL].activa)
        writeSerialComln(String("[CALIB V] AVISO: el sensor 4 no tiene absoluta de tension activa"));
    if (calibV[sensorRef] != nullptr) calibracionTensionAbortar(sensorRef);

    CalibV_t* c = allocCalibV(sensorRef, numPuntos, segundosPorPunto, CALIB_RELATIVA);
    if (c == nullptr) return false;

    // El INA219 se lee solo con su absoluta: apago su relativa mientras calibro
    // (se restaura en restaurarV si se aborta)
    tablaTensionRel[sensorRef].activa = false;

    calibV[sensorRef] = c;
    writeSerialComln(String("[CALIB V] Relativa iniciada - sensor ") + String(sensorRef) +
                     String(" vs ref sensor ") + String(CALIB_SENSOR_REL) +
                     String(" puntos=") + String(numPuntos) +
                     String(" seg/punto=") + String(segundosPorPunto));
    promptPuntoV(sensorRef);
    return true;
}

// Indice de la rutina que espera un valor del usuario (-1 si ninguna)
int calibracionTensionEsperando() {
    for (int s = 0; s < NUMBER_OF_SENSORS; s++) {
        if (calibV[s] != nullptr && calibV[s]->fase == VCAL_ESPERA_USUARIO) return s;
    }
    return -1;
}

bool calibracionTensionRecibirValor(int sensor, float valor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;
    CalibV_t* c = calibV[sensor];
    if (c == nullptr || c->fase != VCAL_ESPERA_USUARIO) {
        writeSerialComln(String("[CALIB V] No hay rutina esperando valor en el sensor ") + String(sensor));
        return false;
    }

    if (valor <= -1.5f) {                       // -2: abortar
        calibracionTensionAbortar(sensor);
        return true;
    }

    if (valor <= -0.5f) {                       // -1: saltear el punto
        writeSerialComln(String("[CALIB V] Punto ") + String(c->puntoActual + 1) +
                         String(" salteado (no se guarda)"));
        c->puntoActual++;
        if (c->puntoActual >= c->numPuntos) {
            finalizarV(sensor);
        } else {
            promptPuntoV(sensor);
        }
        return true;
    }

    c->valorIngresado = valor;
    c->fase           = VCAL_ESTABILIZANDO;
    c->llamadas       = 0;
    c->muestraActual  = 0;
    c->nMuestras      = 0;
    c->sumaMed        = 0.0;
    c->sumaRef        = 0.0;
    writeSerialComln(String("[CALIB V] Midiendo punto ") + String(c->puntoActual + 1) +
                     String(" (no muevas la fuente)..."));
    return true;
}

// v[i] = tension de cada sensor [V], ya corregida por firmware.
// Llamar una vez por ciclo desde leerADC().
void calibracionTensionUpdate(const float* v) {
    if (v == nullptr) return;
    for (int s = 0; s < NUMBER_OF_SENSORS; s++) {
        CalibV_t* c = calibV[s];
        if (c == nullptr || c->fase == VCAL_ESPERA_USUARIO) continue;

        if (c->fase == VCAL_ESTABILIZANDO) {
            c->llamadas++;
            if (c->llamadas >= CALIB_STANDBY_S * V_CAL_MUESTRAS_POR_SEG) {
                c->fase          = VCAL_ACUMULANDO;
                c->muestraActual = 0;
                c->nMuestras     = 0;
                c->sumaMed       = 0.0;
                c->sumaRef       = 0.0;
            }
            continue;
        }

        // VCAL_ACUMULANDO: promedio de la segunda mitad de la ventana
        if (c->muestraActual >= c->muestras_por_punto / 2) {
            if (c->tipo == CALIB_ABSOLUTA) {
                c->sumaMed += (double)v[s];
            } else {
                c->sumaMed += (double)v[s];                  // INA219 que se corrige
                c->sumaRef += (double)v[CALIB_SENSOR_REL];   // referencia (sensor 4)
            }
            c->nMuestras++;
        }
        c->muestraActual++;

        if (c->muestraActual >= c->muestras_por_punto) {
            cerrarPuntoV(s);                    // puede liberar calibV[s]
        }
    }
}

void calibracionTensionAbortar(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    if (calibV[sensor] == nullptr) return;
    writeSerialComln(String("[CALIB V] Abortando calibracion de tension - sensor ") + String(sensor));
    restaurarV(sensor);
    liberarCalibV(sensor);
}

// ── Flags, referencia activa e impresión ────────────────────────────────────
bool getAbsoluteTensionFlag(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;
    return tablaTension[sensor].activa;
}

void setAbsoluteTensionFlag(int sensor, bool activa) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    tablaTension[sensor].activa = activa;
}

bool getRelativeTensionFlag(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS || sensor == CALIB_SENSOR_REL) return false;
    return tablaTensionRel[sensor].activa;
}

// Activa/desactiva la relativa de tension de un INA219 (0-3). No se puede
// activar sin tabla. No persiste: usar persistirFlagTensionRelativa().
bool setRelativeTensionFlag(int sensor, bool activa) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS || sensor == CALIB_SENSOR_REL) return false;
    if (activa && tablaTensionRel[sensor].count <= 0) return false;
    tablaTensionRel[sensor].activa = activa;
    return true;
}

bool persistirFlagTensionRelativa(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS || sensor == CALIB_SENSOR_REL) return false;
    nvs_handle_t h;
    esp_err_t e = nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (e == ESP_OK) {
        char key[32];
        makeCalibKey(key, sizeof(key), "relV_flag", sensor);
        e = nvs_set_i32(h, key, (int32_t)tablaTensionRel[sensor].activa);
        if (e == ESP_OK) e = nvs_commit(h);
        nvs_close(h);
    }
    return e == ESP_OK;
}

bool persistirFlagTensionAbsoluta(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;
    nvs_handle_t h;
    esp_err_t e = nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (e == ESP_OK) {
        char key[32];
        makeCalibKey(key, sizeof(key), "vabs_flag", sensor);
        e = nvs_set_i32(h, key, (int32_t)tablaTension[sensor].activa);
        if (e == ESP_OK) e = nvs_commit(h);
        nvs_close(h);
    }
    return e == ESP_OK;
}

void imprimirCalibracionTensionAbsoluta(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    CalibTabla_t* t = &tablaTension[sensor];
    writeSerialComln(String("[CALIB V] === Absoluta sensor ") + String(sensor) + String(" ==="));
    writeSerialComln(String("  Activa: ") + String(t->activa ? "SI" : "NO"));
    writeSerialComln(String("  Puntos: ") + String(t->count));
    for (int i = 0; i < t->count; i++) {
        char buf[64];
        snprintf(buf, sizeof(buf), "  [%d] sensor=%.3f V  real=%.3f V",
                 i, t->puntos[i].measured, t->puntos[i].real);
        writeSerialComln(String(buf));
    }
}

void imprimirCalibracionTensionRelativa(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS || sensor == CALIB_SENSOR_REL) return;
    CalibTabla_t* t = &tablaTensionRel[sensor];
    writeSerialComln(String("[CALIB V] === Relativa sensor ") + String(sensor) +
                     String(" vs ref sensor ") + String(CALIB_SENSOR_REL) + String(" ==="));
    writeSerialComln(String("  Activa: ") + String(t->activa ? "SI" : "NO"));
    writeSerialComln(String("  Puntos: ") + String(t->count));
    for (int i = 0; i < t->count; i++) {
        char buf[64];
        snprintf(buf, sizeof(buf), "  [%d] sensor%d=%.3f V  ref%d=%.3f V",
                 i, sensor, t->puntos[i].measured, CALIB_SENSOR_REL, t->puntos[i].real);
        writeSerialComln(String(buf));
    }
}

// ════════════════════════════════════════════════════════════════════════════
//  Procesado final y guardado en NVS — equivalente a procesarYGuardar()
// ════════════════════════════════════════════════════════════════════════════

static void procesarYGuardarAbsoluta(int sensor) {
    Calibracion_t* c = calibraciones[sensor];
    if (c == nullptr) return;

    // Primero devolver modo y flags previas (incluida la relativa del sensor,
    // que se apagó durante la rutina); después se pisan con lo nuevo.
    restaurarModo(sensor);

    // Copiar resultados a la tabla activa
    int n = c->numPuntos;
    tablaCorreinte[sensor].count  = n;
    tablaCorreinte[sensor].activa = true;
    for (int i = 0; i < n; i++) {
        tablaCorreinte[sensor].puntos[i] = c->resultados[i];
    }

    // Guardar en NVS
    guardarCalibracionAbsoluta(sensor);

    // Las tablas relativas se calcularon sobre las absolutas vigentes en ese
    // momento. Si cambia la base, quedan inválidas.
    if (sensor == CALIB_SENSOR_REL) {
        // Cambió la referencia (sensor 4): todas las relativas pierden validez
        for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
            if (i == CALIB_SENSOR_REL) continue;
            if (tablaRelativa[i].activa) {
                tablaRelativa[i].activa = false;
                if (tablaRelativa[i].count > 0) guardarCalibracionRelativa(i);
            }
        }
        writeSerialComln(String("[CALIB] Absoluta del sensor 4 cambió: relativas de 0-3 invalidadas"));
    } else if (tablaRelativa[sensor].activa) {
        // Cambió la base del INA219 'sensor': solo su tabla pierde validez
        tablaRelativa[sensor].activa = false;
        if (tablaRelativa[sensor].count > 0) guardarCalibracionRelativa(sensor);
        writeSerialComln(String("[CALIB] Absoluta del sensor ") + String(sensor) +
                         String(" cambió: su relativa fue invalidada"));
    }

    // Imprimir resumen — con heap aún válido
    writeSerialComln(String("[CALIB] === CALIBRACIÓN ABSOLUTA SENSOR ") + String(sensor) + String(" ==="));
    for (int i = 0; i < n; i++) {
        char buf[64];
        snprintf(buf, sizeof(buf), "  [%d] sensor=%.2f mA  real=%.2f mA",
                 i,
                 c->resultados[i].measured,
                 c->resultados[i].real);
        writeSerialComln(String(buf));
    }
    writeSerialComln(String("[CALIB] === FIN ==="));

    setCurrentReference_mA(0.0f, sensor);  // ← apagar la carga al terminar
    liberarCalibracion(sensor);
}

static void procesarYGuardarRelativa(int sensor) {
    const int sensorRef = sensor;   // INA219 calibrado (nombre histórico)
    Calibracion_t* c = calibraciones[sensorRef];
    if (c == nullptr) return;

    // Devolver modo y flags previas antes de escribir la tabla nueva
    restaurarModo(sensorRef);

    int n = c->numPuntos;
    ordenarPares(c->resultados, n);    // interpolate() necesita measured creciente

    // Tabla del INA219 'sensorRef' contra el sensor 4; se aplica al INA219
    tablaRelativa[sensorRef].count  = n;
    tablaRelativa[sensorRef].activa = true;
    for (int i = 0; i < n; i++) {
        tablaRelativa[sensorRef].puntos[i] = c->resultados[i];
    }

    guardarCalibracionRelativa(sensorRef);

    writeSerialComln(String("[CALIB] === CALIBRACIÓN RELATIVA sensor ") + String(sensorRef) +
                     String(" vs ref sensor ") + String(CALIB_SENSOR_REL) + String(" ==="));
    for (int i = 0; i < n; i++) {
        char buf[64];
        snprintf(buf, sizeof(buf), "  [%d] sensor%d=%.2f mA  ref%d=%.2f mA",
                 i,
                 sensorRef,
                 c->resultados[i].measured,
                 CALIB_SENSOR_REL,
                 c->resultados[i].real);
        writeSerialComln(String(buf));
    }
    writeSerialComln(String("[CALIB] === FIN ==="));

    setCurrentReference_mA(0.0f, sensorRef);
    liberarCalibracion(sensorRef);
}

// ════════════════════════════════════════════════════════════════════════════
//  Alocación y configuración común a absoluta y relativa
// ════════════════════════════════════════════════════════════════════════════

static Calibracion_t* allocCalibracion(int sensor, int numPuntos, int segundosPorPunto) {
    Calibracion_t* c = (Calibracion_t*)malloc(sizeof(Calibracion_t));
    if (c == nullptr) {
        writeSerialComln(String("[CALIB] Sin memoria para estructura"));
        return nullptr;
    }
    memset(c, 0, sizeof(Calibracion_t));

    c->sensor             = sensor;
    c->numPuntos          = numPuntos;
    c->muestras_por_punto = segundosPorPunto * CALIB_MUESTRAS_POR_SEG;
    c->puntoActual        = 0;
    c->muestraActual      = 0;
    c->llamadasTotales    = 0;
    c->valorCongelado_mA  = 0.0f;
    c->sumaS4             = 0.0;
    c->nS4                = 0;
    c->prev_flagAbs       = tablaCorreinte[sensor].activa;
    c->prev_flagRel       = tablaRelativa[sensor].activa;
    c->estado             = CALIB_ACUMULANDO;

    // Setpoints
    c->setpoints_mA = (float*)malloc(sizeof(float) * numPuntos);
    if (c->setpoints_mA == nullptr) {
        free(c);
        writeSerialComln(String("[CALIB] Sin memoria para setpoints"));
        return nullptr;
    }
    calcularSetpoints(c->setpoints_mA, numPuntos, CALIB_IMAX_mA[sensor]);

    // Matriz de mediciones
    c->mediciones = (float**)malloc(sizeof(float*) * numPuntos);
    if (c->mediciones == nullptr) {
        free(c->setpoints_mA);
        free(c);
        writeSerialComln(String("[CALIB] Sin memoria para mediciones[]"));
        return nullptr;
    }
    memset(c->mediciones, 0, sizeof(float*) * numPuntos);

    for (int i = 0; i < numPuntos; i++) {
        c->mediciones[i] = (float*)malloc(sizeof(float) * c->muestras_por_punto);
        if (c->mediciones[i] == nullptr) {
            for (int j = 0; j < i; j++) free(c->mediciones[j]);
            free(c->mediciones);
            free(c->setpoints_mA);
            free(c);
            writeSerialComln(String("[CALIB] Sin memoria para mediciones[") + String(i) + String("]"));
            return nullptr;
        }
        memset(c->mediciones[i], 0, sizeof(float) * c->muestras_por_punto);
    }

    // Vector de resultados
    c->resultados = (CalibPar_t*)malloc(sizeof(CalibPar_t) * numPuntos);
    if (c->resultados == nullptr) {
        for (int i = 0; i < numPuntos; i++) free(c->mediciones[i]);
        free(c->mediciones);
        free(c->setpoints_mA);
        free(c);
        writeSerialComln(String("[CALIB] Sin memoria para resultados"));
        return nullptr;
    }
    memset(c->resultados, 0, sizeof(CalibPar_t) * numPuntos);

    return c;
}


// ════════════════════════════════════════════════════════════════════════════
//  API pública — Init
// ════════════════════════════════════════════════════════════════════════════

// ── Migración de las relativas con la convención vieja ───────────────────
// Antes: tabla[k] corregía al sensor 4 con pares (measured=sensor4, real=INA k).
// Ahora: tabla[k] corrige al INA k con pares (measured=INA k, real=sensor4).
// Para una curva lineal por tramos monótona la inversa es intercambiar los
// pares y reordenar. Se guarda con las claves nuevas DESACTIVADA (el usuario
// la verifica y la activa) y se borran las claves viejas.
static void migrarRelativaLegacy(const char* baseOld, const char* baseNew, const char* tag) {
    nvs_handle_t h;
    if (nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    bool cambios = false;
    char kOld[24], kNew[24];
    for (int s = 0; s < NUMBER_OF_SENSORS; s++) {
        snprintf(kOld, sizeof(kOld), "%s_npts_%d", baseOld, s);
        int32_t npts = 0;
        if (nvs_get_i32(h, kOld, &npts) != ESP_OK) continue;   // no hay tabla vieja

        snprintf(kNew, sizeof(kNew), "%s_npts_%d", baseNew, s);
        int32_t dummy = 0;
        const bool yaHayNueva = (nvs_get_i32(h, kNew, &dummy) == ESP_OK);

        if (!yaHayNueva && s != CALIB_SENSOR_REL && npts >= 2 && npts <= CALIB_MAX_POINTS) {
            CalibPar_t p[CALIB_MAX_POINTS];
            size_t sz = sizeof(CalibPar_t) * npts;
            snprintf(kOld, sizeof(kOld), "%s_data_%d", baseOld, s);
            if (nvs_get_blob(h, kOld, p, &sz) == ESP_OK) {
                for (int i = 0; i < npts; i++) {
                    float tmp = p[i].measured;
                    p[i].measured = p[i].real;
                    p[i].real     = tmp;
                }
                ordenarPares(p, npts);
                nvs_set_i32(h, kNew, npts);
                snprintf(kNew, sizeof(kNew), "%s_data_%d", baseNew, s);
                nvs_set_blob(h, kNew, p, sz);
                snprintf(kNew, sizeof(kNew), "%s_flag_%d", baseNew, s);
                nvs_set_i32(h, kNew, 0);
                writeSerialComln(String("[CALIB] Relativa ") + String(tag) + String(" vieja del sensor ") +
                                 String(s) + String(" migrada (pares invertidos). Queda DESACTIVADA: "
                                 "verificala y activala o recalibra"));
            }
        }
        // Borrar las claves viejas en todos los casos
        snprintf(kOld, sizeof(kOld), "%s_npts_%d", baseOld, s); nvs_erase_key(h, kOld);
        snprintf(kOld, sizeof(kOld), "%s_data_%d", baseOld, s); nvs_erase_key(h, kOld);
        snprintf(kOld, sizeof(kOld), "%s_flag_%d", baseOld, s); nvs_erase_key(h, kOld);
        cambios = true;
    }
    if (cambios) nvs_commit(h);
    nvs_close(h);
}

static void migrarCalibracionLegacy() {
    migrarRelativaLegacy("rel",  "relI", "I");
    migrarRelativaLegacy("vrel", "relV", "V");
    nvs_handle_t h;
    if (nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        esp_err_t e1 = nvs_erase_key(h, CALIB_NVS_KEY_REF);    // ya no hay "referencia activa"
        esp_err_t e2 = nvs_erase_key(h, CALIB_NVS_KEY_VREF);
        if (e1 == ESP_OK || e2 == ESP_OK) nvs_commit(h);
        nvs_close(h);
    }
}

void calibrationManagerInit() {
    migrarCalibracionLegacy();

    // Inicializar tablas a identidad (sin corrección)
    for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
        memset(&tablaCorreinte[i], 0, sizeof(CalibTabla_t));
        memset(&tablaRelativa[i],  0, sizeof(CalibTabla_t));
        calibraciones[i] = nullptr;

        // Intentar cargar desde NVS
        cargarCalibracionNVS(i);
        imprimirCalibracionAbsoluta(i);
        memset(&tablaTension[i],    0, sizeof(CalibTabla_t));
        memset(&tablaTensionRel[i], 0, sizeof(CalibTabla_t));
        calibV[i] = nullptr;
        cargarTensionNVS(i);

    }

    String rI, rV;
    for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
        if (i == CALIB_SENSOR_REL) continue;
        rI += String(i) + (tablaRelativa[i].activa   && tablaRelativa[i].count   > 0 ? ":ON " : ":OFF ");
        rV += String(i) + (tablaTensionRel[i].activa && tablaTensionRel[i].count > 0 ? ":ON " : ":OFF ");
    }
    writeSerialComln(String("[CALIB] calibrationManager inicializado | ref relativa = sensor ") +
                     String(CALIB_SENSOR_REL) + String(" | rel I: ") + rI + String("| rel V: ") + rV);
}


// ════════════════════════════════════════════════════════════════════════════
//  Calibración absoluta — Init
// ════════════════════════════════════════════════════════════════════════════

bool calibracionAbsolutaInit(int sensor, int numPuntos, int segundosPorPunto) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) {
        writeSerialComln(String("[CALIB] sensor invalido"));
        return false;
    }
    if (numPuntos < 2 || numPuntos > CALIB_MAX_POINTS) {
        writeSerialComln(String("[CALIB] numPuntos debe estar entre 2 y ") + String(CALIB_MAX_POINTS));
        return false;
    }
    if (segundosPorPunto <= 0 || segundosPorPunto > 60) {
        writeSerialComln(String("[CALIB] segundosPorPunto invalido"));
        return false;
    }

    // Si ya había una calibración activa, abortarla
    if (calibraciones[sensor] != nullptr) {
        calibracionAbortar(sensor);
    }

    Calibracion_t* c = allocCalibracion(sensor, numPuntos, segundosPorPunto);
    if (c == nullptr) return false;

    c->tipo = CALIB_ABSOLUTA;

    // Guardar estado previo
    c->prev_modo  = getModoFuncionamiento(sensor);
    c->prev_curve = getCurveMode(sensor);
    bool ff;
    getFeedforwardEnabled(&ff, sensor);
    c->prev_ff = ff;

    // Configurar canal: PID en modo corriente, FF desactivado
    // (el feedforward se supone ya desactivado, pero lo forzamos igual)
    setFeedforwardEnabled(false, sensor);
    PWMSetCurveMode(OFF_t, sensor);
    setControlMode(PID, sensor);
    setPIDMode(sensor, 'i');

    calibraciones[sensor] = c;
    // Para calibrar uso los datos crudos del sensor: apago su absoluta y, si es
    // un INA219, también su relativa. Se restauran en restaurarModo().
    setAbsoluteCalibFlag(sensor, false);
    if (sensor != CALIB_SENSOR_REL) tablaRelativa[sensor].activa = false;

    // Imponer primer setpoint
    imponerSetpoint(sensor, c->setpoints_mA[0]);

    writeSerialComln(
        String("[CALIB] Calibración absoluta iniciada — sensor=") + String(sensor) +
        String(" puntos=") + String(numPuntos) +
        String(" seg/punto=") + String(segundosPorPunto) +
        String(" I_max=") + String(CALIB_IMAX_mA[sensor]) + String(" mA")
    );

    return true;
}


// ════════════════════════════════════════════════════════════════════════════
//  Calibración relativa — Init
//
//  INA219 'sensor' (0-3) corregido contra el sensor 4 (ACS712+ADS1115), que es
//  la referencia fija. Los dos deben estar en serie (sin DUT en el medio) para
//  que circule la misma corriente. La carga del canal 'sensor' impone la
//  corriente por PID. Las absolutas de ambos deben estar vigentes.
// ════════════════════════════════════════════════════════════════════════════

bool calibracionRelativaInit(int sensor, int numPuntos, int segundosPorPunto) {
    const int sensorRef = sensor;   // nombre histórico: ahora es el INA219 calibrado
    if (sensorRef < 0 || sensorRef >= NUMBER_OF_SENSORS || sensorRef == CALIB_SENSOR_REL) {
        writeSerialComln(String("[CALIB] Sensor invalido: la relativa se calibra en un INA219 (0-3)"));
        return false;
    }
    if (numPuntos < 2 || numPuntos > CALIB_MAX_POINTS) {
        writeSerialComln(String("[CALIB] numPuntos invalido"));
        return false;
    }
    if (segundosPorPunto <= 0 || segundosPorPunto > 60) {
        writeSerialComln(String("[CALIB] segundosPorPunto invalido"));
        return false;
    }

    if (calibraciones[CALIB_SENSOR_REL] != nullptr) {
        writeSerialComln(String("[CALIB] Hay una calibracion del sensor 4 en curso: terminala o abortala antes"));
        return false;
    }
    for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
        if (i != sensorRef && calibraciones[i] != nullptr && calibraciones[i]->tipo == CALIB_RELATIVA) {
            writeSerialComln(String("[CALIB] Ya hay una relativa en curso (sensor ") + String(i) +
                             String("): el sensor 4 solo puede estar en serie con un canal"));
            return false;
        }
    }
    if (!tablaCorreinte[CALIB_SENSOR_REL].activa)
        writeSerialComln(String("[CALIB] AVISO: el sensor 4 no tiene absoluta de corriente activa"));
    if (!tablaCorreinte[sensorRef].activa)
        writeSerialComln(String("[CALIB] AVISO: el sensor ") + String(sensorRef) +
                         String(" no tiene absoluta de corriente activa"));

    if (calibraciones[sensorRef] != nullptr) {
        calibracionAbortar(sensorRef);
    }

    Calibracion_t* c = allocCalibracion(sensorRef, numPuntos, segundosPorPunto);
    if (c == nullptr) return false;

    c->tipo = CALIB_RELATIVA;

    // Setpoints: hasta el menor de los dos rangos (INA219 k y sensor 4)
    const float imax = fminf(CALIB_IMAX_mA[sensorRef], CALIB_IMAX_mA[CALIB_SENSOR_REL]);
    calcularSetpoints(c->setpoints_mA, numPuntos, imax);

    // Guardar estado previo del canal de carga y de la referencia activa
    c->prev_modo      = getModoFuncionamiento(sensorRef);
    c->prev_curve     = getCurveMode(sensorRef);
    bool ff;
    getFeedforwardEnabled(&ff, sensorRef);
    c->prev_ff        = ff;

    // Apagar la relativa de este INA219 mientras se calibra: debe leerse solo
    // con su absoluta, si no "measured" (y el lazo PID) se contaminan con una
    // tabla vieja. Se restaura en restaurarModo() (fin o aborto).
    tablaRelativa[sensorRef].activa = false;

    setFeedforwardEnabled(false, sensorRef);
    PWMSetCurveMode(OFF_t, sensorRef);
    setControlMode(PID, sensorRef);
    setPIDMode(sensorRef, 'i');

    calibraciones[sensorRef] = c;

    imponerSetpoint(sensorRef, c->setpoints_mA[0]);

    writeSerialComln(
        String("[CALIB] Calibración relativa iniciada — sensor ") + String(sensorRef) +
        String(" vs ref sensor ") + String(CALIB_SENSOR_REL) +
        String(" puntos=") + String(numPuntos) +
        String(" seg/punto=") + String(segundosPorPunto) +
        String(" I_max=") + String(imax) + String(" mA")
    );

    return true;
}


// ════════════════════════════════════════════════════════════════════════════
//  calibracionUpdate — llamar desde CargaElectronicaUpdate() cada tick
//
//  'sensor' es el canal que impone la carga y 'muestra_mA' su lectura.
//  En la relativa ese canal es el INA219 que se corrige.
//
//  Equivalente exacto de guardarPuntoIdentificado()
// ════════════════════════════════════════════════════════════════════════════

void calibracionUpdate(int sensor, float muestra_mA) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    Calibracion_t* c = calibraciones[sensor];
    if (c == nullptr || c->estado == CALIB_IDLE) return;

    // Si estamos esperando al usuario no acumular muestras
    if (c->estado == CALIB_ESPERANDO_USUARIO) return;

    // Ignorar las llamadas del standby inicial de estabilización
    int llamadasStandby = CALIB_STANDBY_S * CALIB_MUESTRAS_POR_SEG;
    if (c->llamadasTotales < llamadasStandby) {
        c->llamadasTotales++;
        return;
    }

    // Acumular muestra
    if (c->puntoActual < c->numPuntos &&
        c->muestraActual < c->muestras_por_punto) {
        c->mediciones[c->puntoActual][c->muestraActual] = muestra_mA;

        // Relativa: acumular el sensor 4 (referencia) en la misma ventana
        // (2ª mitad) que usa promediarSegundaMitad() para el INA219
        if (c->tipo == CALIB_RELATIVA &&
            c->muestraActual >= c->muestras_por_punto / 2) {
            c->sumaS4 += (double)getLastCurrentData(CALIB_SENSOR_REL);
            c->nS4++;
        }

        c->muestraActual++;
    }
    c->llamadasTotales++;

    // ¿Completamos las muestras del punto actual?
    if (c->muestraActual >= c->muestras_por_punto) {

        // Promedio de la segunda mitad (igual que calcularPromedio())
        c->valorCongelado_mA = promediarSegundaMitad(
            c->mediciones[c->puntoActual],
            c->muestras_por_punto
        );

        if (c->tipo == CALIB_ABSOLUTA) {
            // Pedir valor al usuario
            c->estado = CALIB_ESPERANDO_USUARIO;
            writeSerialComln(
                String("[CALIB] Punto ") + String(c->puntoActual) +
                String("/") + String(c->numPuntos - 1) +
                String(" | Sensor midió: ") + String(c->valorCongelado_mA, 2) +
                String(" mA | Ingresá el valor real (mA):")
            );

        } else {
            // Relativa: INA219 (solo absoluta) vs sensor 4 = referencia (solo absoluta)
            float ina = c->valorCongelado_mA;
            float s4  = (c->nS4 > 0) ? (float)(c->sumaS4 / (double)c->nS4) : 0.0f;

            c->resultados[c->puntoActual] = {
                .measured = ina,    // lo que lee el sensor que se corrige
                .real     = s4      // lo que lee la referencia (sensor 4)
            };

            writeSerialComln(
                String("[CALIB REL] Punto ") + String(c->puntoActual) +
                String(" | sensor") + String(sensor) + String("=") + String(ina, 2) +
                String(" mA | ref4=") + String(s4, 2) + String(" mA")
            );

            c->puntoActual++;
            c->muestraActual   = 0;
            c->llamadasTotales = 0;     // resetear standby para el próximo punto
            c->sumaS4          = 0.0;
            c->nS4             = 0;

            if (c->puntoActual >= c->numPuntos) {
                c->estado = CALIB_FINALIZANDO;
                procesarYGuardarRelativa(sensor);
            } else {
                // Avanzar al siguiente setpoint
                imponerSetpoint(sensor, c->setpoints_mA[c->puntoActual]);
            }
        }
    }
}


// ════════════════════════════════════════════════════════════════════════════
//  calibracionRecibirValorReal — llamar desde el parser UART (solo absoluta)
// ════════════════════════════════════════════════════════════════════════════

bool calibracionRecibirValorReal(int sensor, float valorReal_mA) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;

    Calibracion_t* c = calibraciones[sensor];
    if (c == nullptr || c->estado != CALIB_ESPERANDO_USUARIO) {
        writeSerialComln(String("[CALIB] No hay calibración esperando valor en sensor ") + String(sensor));
        return false;
    }
    if (valorReal_mA < 0.0f) {
        writeSerialComln(String("[CALIB] Valor real inválido"));
        return false;
    }

    // Guardar el par
    c->resultados[c->puntoActual] = {
        .measured = c->valorCongelado_mA,
        .real     = valorReal_mA
    };

    writeSerialComln(
        String("[CALIB] Par guardado [") + String(c->puntoActual) + String("]") +
        String(" sensor=") + String(c->valorCongelado_mA, 2) +
        String(" real=")   + String(valorReal_mA, 2)
    );

    c->puntoActual++;
    c->muestraActual   = 0;
    c->llamadasTotales = 0; // resetear standby para el próximo punto
    c->estado          = CALIB_ACUMULANDO;

    if (c->puntoActual >= c->numPuntos) {
        // Último punto completado
        c->estado = CALIB_FINALIZANDO;
        procesarYGuardarAbsoluta(sensor);
    } else {
        // Avanzar al siguiente setpoint
        imponerSetpoint(sensor, c->setpoints_mA[c->puntoActual]);
        writeSerialComln(
            String("[CALIB] Avanzando al punto ") + String(c->puntoActual) +
            String(" — setpoint: ") + String(c->setpoints_mA[c->puntoActual], 1) + String(" mA")
        );
    }

    return true;
}


// ════════════════════════════════════════════════════════════════════════════
//  Abortar
// ════════════════════════════════════════════════════════════════════════════

void calibracionAbortar(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    if (calibraciones[sensor] == nullptr) return;

    writeSerialComln(String("[CALIB] Abortando calibración sensor ") + String(sensor));
    restaurarModo(sensor);              // también restaura las flags abs/rel previas
    setCurrentReference_mA(0.0f, sensor);
    liberarCalibracion(sensor);
}


// ════════════════════════════════════════════════════════════════════════════
//  NVS — guardar y cargar
// ════════════════════════════════════════════════════════════════════════════

bool guardarCalibracionAbsoluta(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;

    CalibTabla_t* t = &tablaCorreinte[sensor];
    nvs_handle_t handle;

    if (nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        writeSerialComln(String("[CALIB] Error al abrir NVS para escritura absoluta"));
        return false;
    }

    char key[32];
    makeCalibKey(key, sizeof(key), "abs_npts", sensor);
    nvs_set_i32(handle, key, t->count);

    makeCalibKey(key, sizeof(key), "abs_data", sensor);
    nvs_set_blob(handle, key, t->puntos, sizeof(CalibPar_t) * t->count);

    makeCalibKey(key, sizeof(key), "abs_flag", sensor);
    nvs_set_i32(handle, key, (int32_t)t->activa);

    nvs_commit(handle);
    nvs_close(handle);

    writeSerialComln(String("[CALIB] Calibración absoluta guardada — sensor ") + String(sensor));
    return true;
}

bool guardarCalibracionRelativa(int sensorRef) {
    if (sensorRef < 0 || sensorRef >= NUMBER_OF_SENSORS || sensorRef == CALIB_SENSOR_REL) return false;

    CalibTabla_t* t = &tablaRelativa[sensorRef];
    nvs_handle_t handle;

    if (nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        writeSerialComln(String("[CALIB] Error al abrir NVS para escritura relativa"));
        return false;
    }

    char key[32];
    makeCalibKey(key, sizeof(key), "relI_npts", sensorRef);
    nvs_set_i32(handle, key, t->count);

    makeCalibKey(key, sizeof(key), "relI_data", sensorRef);
    nvs_set_blob(handle, key, t->puntos, sizeof(CalibPar_t) * t->count);

    makeCalibKey(key, sizeof(key), "relI_flag", sensorRef);
    nvs_set_i32(handle, key, (int32_t)t->activa);

    nvs_commit(handle);
    nvs_close(handle);

    writeSerialComln(String("[CALIB] Calibración relativa guardada — sensor ") + String(sensorRef) +
                     String(" vs sensor ") + String(CALIB_SENSOR_REL));
    return true;
}

bool cargarCalibracionNVS(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;

    nvs_handle_t handle;
    if (nvs_open(CALIB_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false; // namespace vacío, es normal al primer arranque
    }

    char key[32];
    bool cargadaAlguna = false;

    int32_t flagAbs = 0;
    makeCalibKey(key, sizeof(key), "abs_flag", sensor);
    if (nvs_get_i32(handle, key, &flagAbs) == ESP_OK) {
        tablaCorreinte[sensor].activa = (bool)flagAbs;
    }

    // ── Absoluta ──────────────────────────────────────────────────────────
    {
        int32_t flagAbs = 0;
        makeCalibKey(key, sizeof(key), "abs_flag", sensor);
        if (nvs_get_i32(handle, key, &flagAbs) == ESP_OK) {
            tablaCorreinte[sensor].activa = (bool)flagAbs;
        }

        int32_t npts = 0;
        makeCalibKey(key, sizeof(key), "abs_npts", sensor);
        if (nvs_get_i32(handle, key, &npts) == ESP_OK &&
            npts > 0 && npts <= CALIB_MAX_POINTS) {

            size_t blobSize = sizeof(CalibPar_t) * npts;
            makeCalibKey(key, sizeof(key), "abs_data", sensor);
            if (nvs_get_blob(handle, key, tablaCorreinte[sensor].puntos, &blobSize) == ESP_OK) {
                tablaCorreinte[sensor].count = npts;



                writeSerialComln(
                    String("[CALIB] Calibración absoluta cargada — sensor ") + String(sensor) +
                    String(" | ") + String(npts) + String(" puntos")
                );
                cargadaAlguna = true;
            }
        }
    }

    // ── Relativa (solo INA219 0-3; el sensor 4 es la referencia) ──────────
    if (sensor != CALIB_SENSOR_REL) {
        int32_t npts = 0;
        makeCalibKey(key, sizeof(key), "relI_npts", sensor);
        if (nvs_get_i32(handle, key, &npts) == ESP_OK &&
            npts > 0 && npts <= CALIB_MAX_POINTS) {

            size_t blobSize = sizeof(CalibPar_t) * npts;
            makeCalibKey(key, sizeof(key), "relI_data", sensor);
            if (nvs_get_blob(handle, key, tablaRelativa[sensor].puntos, &blobSize) == ESP_OK) {
                tablaRelativa[sensor].count = npts;

                int32_t flag = 0;
                makeCalibKey(key, sizeof(key), "relI_flag", sensor);
                nvs_get_i32(handle, key, &flag);
                tablaRelativa[sensor].activa = (bool)flag;

                writeSerialComln(
                    String("[CALIB] Calibración relativa cargada — sensor ") + String(sensor) +
                    String(" | ") + String(npts) + String(" puntos")
                );
                cargadaAlguna = true;
            }
        }
    }

    nvs_close(handle);
    return cargadaAlguna;
}


// ════════════════════════════════════════════════════════════════════════════
//  Aplicación de calibración — llamar desde getData()
//
//  Se aplica primero la calibración absoluta y luego, solo a los INA219
//  (0-3), su propia relativa contra el sensor 4. El sensor 4 es la
//  referencia: solo lleva absoluta.
//  Nota: getLastCurrentData(k) incluye la relativa, así que con la relativa
//  activa el PID del canal k regula en la escala del sensor 4.
// ════════════════════════════════════════════════════════════════════════════

float applyCurrentCalib(int sensor, float current_mA) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return current_mA;

    float result = current_mA;

    // Calibración absoluta — aplica a todos los sensores
    if (tablaCorreinte[sensor].activa && tablaCorreinte[sensor].count > 0) {
        result = interpolate(tablaCorreinte[sensor], result);
    }

    // Calibración relativa — cada INA219 contra el sensor 4
    if (sensor != CALIB_SENSOR_REL) {
        const CalibTabla_t& rel = tablaRelativa[sensor];
        if (rel.activa && rel.count > 0) {
            result = interpolate(rel, result);
        }
    }

    return result;
}

float applyVoltageCalib(int sensor, float voltage_V) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return voltage_V;
    float result = voltage_V;
    if (tablaTension[sensor].activa && tablaTension[sensor].count > 0) {
        result = interpolate(tablaTension[sensor], result);
    }
    if (sensor != CALIB_SENSOR_REL) {
        const CalibTabla_t& rel = tablaTensionRel[sensor];
        if (rel.activa && rel.count > 0) result = interpolate(rel, result);
    }
    return result;
}


// ════════════════════════════════════════════════════════════════════════════
//  Estado y diagnóstico
// ════════════════════════════════════════════════════════════════════════════

bool calibracionActiva(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;
    return (calibraciones[sensor] != nullptr &&
            calibraciones[sensor]->estado != CALIB_IDLE);
}

bool calibracionDisponible(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;
    return (tablaCorreinte[sensor].activa && tablaCorreinte[sensor].count > 0);
}

// Atención: afecta a AMBAS tablas. Para tocar solo una usar
// setAbsoluteCalibFlag() / setRelativeCalibFlag().
void setCalibracionFlag(int sensor, bool activa) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    tablaCorreinte[sensor].activa = activa;
    if (sensor != CALIB_SENSOR_REL) tablaRelativa[sensor].activa = activa;
}

bool getCalibracionFlag(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;
    return tablaCorreinte[sensor].activa;
}

CalibEstado_t getCalibEstado(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return CALIB_IDLE;
    if (calibraciones[sensor] == nullptr) return CALIB_IDLE;
    return calibraciones[sensor]->estado;
}

void imprimirCalibracionAbsoluta(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    CalibTabla_t* t = &tablaCorreinte[sensor];

    writeSerialComln(String("[CALIB] === Calibración absoluta sensor ") + String(sensor) + String(" ==="));
    writeSerialComln(String("  Activa: ") + String(t->activa ? "SI" : "NO"));
    writeSerialComln(String("  Puntos: ") + String(t->count));
    for (int i = 0; i < t->count; i++) {
        char buf[64];
        snprintf(buf, sizeof(buf), "  [%d] sensor=%.2f mA  real=%.2f mA",
                 i, t->puntos[i].measured, t->puntos[i].real);
        writeSerialComln(String(buf));
    }
    writeSerialComln(String("[CALIB] ==================================="));
}

void imprimirCalibracionRelativa(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS || sensor == CALIB_SENSOR_REL) return;
    CalibTabla_t* t = &tablaRelativa[sensor];

    writeSerialComln(String("[CALIB] === Calibración relativa sensor ") + String(sensor) +
                     String(" vs ref sensor ") + String(CALIB_SENSOR_REL) + String(" ==="));
    writeSerialComln(String("  Activa: ") + String(t->activa ? "SI" : "NO"));
    writeSerialComln(String("  Puntos: ") + String(t->count));
    for (int i = 0; i < t->count; i++) {
        char buf[64];
        snprintf(buf, sizeof(buf), "  [%d] sensor%d=%.2f mA  ref%d=%.2f mA",
                 i, sensor, t->puntos[i].measured, CALIB_SENSOR_REL, t->puntos[i].real);
        writeSerialComln(String(buf));
    }
    writeSerialComln(String("[CALIB] ==================================="));
}

void imprimirCalibracionTodas() {
    for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
        imprimirCalibracionAbsoluta(i);
        imprimirCalibracionRelativa(i);
    }
}


float applyCurrentCalibAbsOnly(int sensor, float current_mA) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return current_mA;
    if (tablaCorreinte[sensor].activa && tablaCorreinte[sensor].count > 0) {
        return interpolate(tablaCorreinte[sensor], current_mA);
    }
    return current_mA;
}


// ════════════════════════════════════════════════════════════════════════════
//  Flags independientes (absoluta / relativa)
// ════════════════════════════════════════════════════════════════════════════

void setAbsoluteCalibFlag(int sensor, bool activa) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return;
    tablaCorreinte[sensor].activa = activa;
}

bool getAbsoluteCalibFlag(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;
    return tablaCorreinte[sensor].activa;
}

// Activa/desactiva la relativa de corriente de un INA219 (0-3). No se puede
// activar sin tabla. No persiste: usar persistirFlagRelativa().
bool setRelativeCalibFlag(int sensor, bool activa) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS || sensor == CALIB_SENSOR_REL) return false;
    if (activa && tablaRelativa[sensor].count <= 0) return false;
    tablaRelativa[sensor].activa = activa;
    return true;
}

bool getRelativeCalibFlag(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS || sensor == CALIB_SENSOR_REL) return false;
    return tablaRelativa[sensor].activa;
}

bool persistirFlagRelativa(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS || sensor == CALIB_SENSOR_REL) return false;
    nvs_handle_t h;
    esp_err_t e = nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (e == ESP_OK) {
        char key[32];
        makeCalibKey(key, sizeof(key), "relI_flag", sensor);
        e = nvs_set_i32(h, key, (int32_t)tablaRelativa[sensor].activa);
        if (e == ESP_OK) e = nvs_commit(h);
        nvs_close(h);
    }
    return e == ESP_OK;
}


bool persistirFlagAbsoluta(int sensor) {
    if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) return false;
    nvs_handle_t h;
    esp_err_t e = nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (e == ESP_OK) {
        char key[32];
        makeCalibKey(key, sizeof(key), "abs_flag", sensor);
        e = nvs_set_i32(h, key, (int32_t)tablaCorreinte[sensor].activa);
        if (e == ESP_OK) e = nvs_commit(h);
        nvs_close(h);
    }
    writeSerialComln(String("[CALIB] persist abs_flag sensor ") + String(sensor) +
                     String(" err=") + String((int)e));
    return e == ESP_OK;
}