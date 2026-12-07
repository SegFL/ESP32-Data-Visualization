


#include "carga_electronica.h"
//#define PRUEBA_CURVAS 0 //Si se define como 1 se habilita la prueba de curvas, si no se deja como 0
#include "driver/ledc.h"
#include <modulos/calibration_manager/calibrationManager.h>
#include <modulos/simuladorCurvas/simuladorCurvas.h>




#define TIEMPO_STANDBY_SEGUNDOS 10
#define MUESTRAS_POR_SEGUNDO 10

float convertirCorrienteADc(float reference_current);
void cargarConfiguracionNvs();
float getDCDirecto(float ref);
static int calcularMaxDuty(int resolution);
#define MAX_DC_NVS_KEY  "max_dc_value"
#define MODO_FUNCIONAMIENTO_NVS_KEY  "MODO_FUNC"



// ============================================================
// IDENTIFICACIÓN DE PLANTA
// ============================================================
#define IDENT_DUTY_MIN              10.0f   // duty mínimo del barrido (%)
#define IDENT_DUTY_MAX              95.0f   // duty máximo del barrido (%)
#define IDENT_TIEMPO_STANDBY_S      10      // segundos en duty=0 antes de arrancar
#define IDENT_MUESTRAS_POR_SEGUNDO  20      // coincide con la frecuencia de leerADC()
#define IDENT_NVS_NAMESPACE         "ident" // namespace NVS dedicado a identificaciones



// Estado completo de una identificación en curso para un canal
typedef struct {
    float*               dutyValues;          // vector de N duties [DUTY_MIN..DUTY_MAX]
    float**              mediciones;          // mediciones[i] → vector de muestras del punto i
    PuntoIdentificado_t* resultados;          // resultados[i] → promedio procesado (se llena al final)
    int                  numPuntos;           // N puntos definidos por el usuario
    int                  muestras_por_punto;  // tiempo_por_punto_s * IDENT_MUESTRAS_POR_SEGUNDO
    int                  puntoActual;         // índice del punto que se está midiendo ahora (0..N-1)
    int                  muestraActual;       // índice dentro de mediciones[puntoActual]
    int                  llamadasTotales;     // contador global de llamadas a guardarPuntoIdentificado
    int                  curveId;             // id de la curva creada en simuladorCurvas
    bool                 activa;              // true mientras el barrido está en curso
    unsigned long        timestampInicio;     // epoch al momento de iniciar
    int                  pin;                 // canal al que pertenece esta identificación
} Identificacion_t;

// Array global de identificaciones, una por canal
static Identificacion_t* identificaciones[NUMBER_OF_SENSORS] = {nullptr};
bool identificacionEnCurso[NUMBER_OF_SENSORS] = {false};
//Arreglo de corrientes maximas permitidas por carga. Solo se usa para mostrar el esto en los leds
float maxCurrent_mA[NUMBER_OF_ELECTRONIC_LOADS] = {2000.0f, 2000.0f, 6000.0f, 6000.0f, 6000.0f}; // AJUSTAR por canal


typedef struct {
    int   channel;
    int   timer;
    int   freq;
    int   resolution;
    int   pin;
    int   max_duty;         // fondo de escala en cuentas (según resolución)
    float max_duty_hw_pct;  // tope hardcodeado en %, no va a NVS
} PWM_Config_t;

PWM_Config_t pwmConfig[NUMBER_OF_ELECTRONIC_LOADS] = {
    { .channel=0, .timer=0, .freq=78125, .resolution=10, .pin=PWM_0_PIN, .max_duty=0, .max_duty_hw_pct=60.0f },
    { .channel=1, .timer=1, .freq=78125, .resolution=10, .pin=PWM_1_PIN, .max_duty=0, .max_duty_hw_pct=60.0f },
    { .channel=2, .timer=2, .freq=78125, .resolution=10, .pin=PWM_2_PIN, .max_duty=0, .max_duty_hw_pct=9.0f },
    { .channel=3, .timer=2, .freq=78125, .resolution=10, .pin=PWM_3_PIN, .max_duty=0, .max_duty_hw_pct=9.0f },
    { .channel=4, .timer=3, .freq=78125, .resolution=10, .pin=PWM_4_PIN, .max_duty=0, .max_duty_hw_pct=100.0f }
};
static int pwmValue[NUMBER_OF_ELECTRONIC_LOADS] = {0};

//La resolucion maxima depende de la frecuecnia utilizada, si se quiere mas frecuencia se tiene que
//sacrificar resolucion

static volatile float dutyAplicadoPct[NUMBER_OF_ELECTRONIC_LOADS] = {0};


// Variables globales
float DC = 0;  // Duty cycle actual (0-100%)

float max_dc_value[NUMBER_OF_ELECTRONIC_LOADS]={100.0f}; // Valor máximo del duty cycle (0-100%)
int valorSensado = 0; // Valor sensado de la corriente (mA) por el INA219
float currentReference_mA[NUMBER_OF_ELECTRONIC_LOADS] = {
    -1.0f, -1.0f, -1.0f, -1.0f, -1.0f
};
modoFuncionamiento_t modoFuncionamiento[NUMBER_OF_ELECTRONIC_LOADS]={NONE} ; // Modo de funcionamiento inicial (PID o directo/NONE)
bool feedforwardEnabled[NUMBER_OF_ELECTRONIC_LOADS] = {false}; // Indica si el feedforward está habilitado para cada canal
//referenceMode_t referenceMode = interface_state; // Modo de referencia inicial (interfaz o curva)

curve_mode_t curveMode[NUMBER_OF_ELECTRONIC_LOADS] ={OFF_t}; // Decide si le hace caso a los datos de la curva o a los del usuario

bool arraySelected=false;
int arraySelectedPos=-1;




static void makeKey(char *out, const char *base, int index) ;
static void guardarPuntoIdentificado(int pin, float corriente_mA);
static void abortarIdentificacion(int pin);
static void procesarYGuardar(int pin);
static float promediarSegundaMitad(float* muestras, int total);
static void liberarIdentificacion(int pin);
void PWMSetCurveMode(curve_mode_t state, int index);
static float calcularPromedio(float* muestras, int total);
static float getMaxDutyEfectivo(int i);


// ============================================================
// CARGA VIRTUAL 5 — ESTADO
// ============================================================
// Toda la transicion (copia de PID, reset, restauracion) se ejecuta dentro de la
// tarea de control (CargaElectronicaUpdate), nunca desde la tarea de UI, para que
// el lazo no lea parametros a medio copiar. La UI solo deja un pedido.
typedef enum { CARGA5_SIN_PEDIDO = 0, CARGA5_PEDIDO_ACTIVAR, CARGA5_PEDIDO_DESACTIVAR } carga5Pedido_t;

typedef struct {
    volatile bool           activa;
    volatile carga5Pedido_t pedido;
    volatile float          refTotal_mA;     // referencia manual total (-1 = apagada)
    volatile bool           ffPendiente;     // cambio de referencia manual -> feedforward en ambas
    volatile curve_mode_t   curveMode;       // solo RAM, no se persiste
    // Backup de la carga B (se restaura al desactivar). No se guarda nada en NVS.
    float                   bkKp, bkKi, bkKd, bkTs;
    char                    bkPidMode;
    modoFuncionamiento_t    bkModo;
    bool                    bkFF;
    // Deteccion de saturacion
    int                     ciclosSat[2];
    unsigned long           ultimoAvisoSatMs;
} Carga5_t;

static Carga5_t carga5 = {};

static inline bool esCargaEsclava(int i) {
    return (i == CARGA5_ESCLAVA_A || i == CARGA5_ESCLAVA_B);
}
static void  carga5ProcesarPedido();
static float carga5CalcularRefMitad();
static void  carga5DetectarSaturacion(int i, float dutyPedido, float maxDuty, float refMitad);

#define CARGA5_CICLOS_SAT_AVISO   20      // ~1 s con TaskSensors a 50 ms
#define CARGA5_PERIODO_AVISO_MS   5000UL


// ============================================================
// PROTECCIONES POR CANAL — ESTADO
// ============================================================
// Limites fijos por firmware (no configurables por el usuario, no van a NVS).
// La evaluacion, el latch y el reset se ejecutan SOLO en la tarea de control
// (core 1). La UI (core 0) solo deja un pedido de reset (bitmask atomico) y lee
// el estado para imprimirlo.
#define PROT_CICLOS_DISPARO  1   // muestras consecutivas fuera de limite para disparar (1 = inmediato, 50 ms c/u)

#define PROT_CAUSA_V  0x01
#define PROT_CAUSA_I  0x02
#define PROT_CAUSA_P  0x04

typedef struct {
    float       Vmax_V;
    float       Imax_mA;
    float       Pmax_W;
    uint32_t    mascaraCargas;   // bit i = carga i que se apaga si dispara este sensor
    const char* nombre;
} ProtLimite_t;

static_assert(NUMBER_OF_SENSORS == 5, "Revisar la tabla protLimites[] si cambia la cantidad de sensores");

static const ProtLimite_t protLimites[NUMBER_OF_SENSORS] = {
    { 12.0f,  2000.0f,  12.0f, (1u << 0), "Sensor 0 (INA219 0x40, carga 0)" },
    { 12.0f,  2000.0f,  12.0f, (1u << 1), "Sensor 1 (INA219 0x41, carga 1)" },
    { 22.0f,  5500.0f,  65.0f, (1u << 2), "Sensor 2 (INA219 0x44, carga 2)" },
    { 22.0f,  5500.0f,  65.0f, (1u << 3), "Sensor 3 (INA219 0x45, carga 3)" },
    { 40.0f, 11000.0f, 400.0f, 0x0Fu,     "Sensor 4 (ADS1115+ACS712 0x48, entrada)" },
};

typedef struct {
    volatile bool     disparado;
    volatile uint8_t  causa;          // PROT_CAUSA_*
    volatile float    V_V, I_mA, P_W; // valores medidos al disparar
    volatile uint32_t cargas;         // cargas apagadas por este disparo
    volatile uint32_t t_ms;
} ProtEstado_t;

static ProtEstado_t      protEstado[NUMBER_OF_SENSORS] = {};
static uint8_t           protCiclos[NUMBER_OF_SENSORS] = {0};
static volatile uint32_t protCargasBloqueadas = 0;  // bit i = carga i con duty forzado a 0
static volatile uint32_t protPedidoReset      = 0;  // bit s = reset pedido para el sensor s

static void proteccionesUpdate(bool carga5On);

void CargaElectronicaInit(){

  // Configuración del canal PWM con frecuencia y resolución
  //ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
/*
  for(int i=0;i<NUMBER_OF_ELECTRONIC_LOADS;i++){
    ledcSetup(
        pwmConfig[i].channel,
        pwmConfig[i].freq,
        pwmConfig[i].resolution
    );
  }

  // Asociar el canal PWM al pin de salida
  ledcAttachPin(pwmConfig[0].pin, pwmConfig[0].channel);
  ledcAttachPin(pwmConfig[1].pin, pwmConfig[1].channel);
*/

    for(int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS; i++) {  
        // Calcular max_duty ANTES de configurar
        pwmConfig[i].max_duty = calcularMaxDuty(pwmConfig[i].resolution);

        // CONFIGURAR TIMER
        ledc_timer_config_t timer = {};
        timer.speed_mode = LEDC_HIGH_SPEED_MODE;
        timer.timer_num = (ledc_timer_t)pwmConfig[i].timer;
        timer.freq_hz = (uint32_t)pwmConfig[i].freq;
        timer.duty_resolution = (ledc_timer_bit_t)pwmConfig[i].resolution;
        timer.clk_cfg = LEDC_AUTO_CLK;

        ledc_timer_config(&timer);

        // CONFIGURAR CANAL
        ledc_channel_config_t channel = {};
        channel.gpio_num = pwmConfig[i].pin;
        channel.channel = (ledc_channel_t)pwmConfig[i].channel;
        channel.timer_sel = (ledc_timer_t)pwmConfig[i].timer;
        channel.duty = 0;
        channel.speed_mode = LEDC_HIGH_SPEED_MODE;

        ledc_channel_config(&channel);
    }

  DC = 0.0f; // Inicializar el duty cycle a 0 (%)
  for(int i=0;i<NUMBER_OF_ELECTRONIC_LOADS;i++){
    max_dc_value[i] = 100.0f; // Inicializar el valor máximo del duty cycle a 100% (sin recorte)
    ledcWrite(pwmConfig[i].channel,0); // Inicializar el PWM a 0 (apagado)
    dutyAplicadoPct[i] = (pwmConfig[i].max_duty > 0)
                       ? (pwmValue[i] * 100.0f / (float)pwmConfig[i].max_duty)
                       : 0.0f; 
    setCurrentReference_mA(-1.0f,i); // referencia manual en mA
    writeSerialComln(String("Reference set to : ") + String(getCurrentReference_mA(i)) + String(" mA for channel ") + String(i));

  }
  
  simuladorCurvasInit(4);//Son 4 curvas porque la HV son 2 en una

        //Crear la curva usando la nueva función encapsulada
        /*
        int curveId = createCurve(1);
        if(curveId == -1){
            writeSerialComln(String("Error al crear la curva"));
            return;
        }
*/

        //Agregar puntos a la curva usando la nueva función encapsulada
        //addPointToCurve(curveId, 10, 30.0f,STEP);

        
        // Las funciones sendCurves y printCurves ahora usan el array interno
        sendCurves();
        printCurves();
 
        for(int i=0; i<NUMBER_OF_ELECTRONIC_LOADS; i++){
            currentReference_mA[i] = -1.0f;
            max_dc_value[i] = 100.0f;
            ledcWrite(pwmConfig[i].channel, 0);
            
            // ⚠️ NO USAR setCurrentReference_mA aquí, asignación directa
            writeSerialComln(String("Canal ") + String(i) + 
                            String(" inicializado: ") + String(currentReference_mA[i]) + String(" mA"));
        }

        cargarConfiguracionNvs();
        calibrationManagerInit();

        //Inicilizo los pid
        PID_Init(0, 0.3,  0.90, 0.0, 0.05);
        PID_Init(1, 0.30, 0.90, 0.0, 0.05);

        PID_Init(2, 0.02, 0.080, 0.0, 0.05);
        PID_Init(3, 0.02, 0.080, 0.0, 0.05);


        PID_Init(4, 0.10, 0.10, 0.0, 0.05);



    
}
void cargarConfiguracionNvs() {

    char key[32];

    for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS; i++) {

        /* ===== MODO DE FUNCIONAMIENTO ===== */
        makeKey(key, MODO_FUNCIONAMIENTO_NVS_KEY, i);
        char mode;
        bool error = readValueNVS(key,&mode);// si falla devuelve false y se iniciliza en NONE
        if(error==true){
          if((modoFuncionamiento_t)mode == PID){
            modoFuncionamiento[i] = PID;
          } else {
            modoFuncionamiento[i] = NONE;
          }
        } else {
          modoFuncionamiento[i] = NONE;
        }

        /* ===== MAX DC ===== */
        makeKey(key, MAX_DC_NVS_KEY, i);
        int value = 0;
        if(readValueNVSint32_t(key,&value)==0){
            writeSerialComln(String("Error al leer el valor max dc de NVS para el canal ") + String(i));
            value = -1;
        }

        if (value != -1) {
            if (value < 0) value = 0;
            if (value > 100) value = 100;
            max_dc_value[i] = (float)value;
        } else {
            max_dc_value[i] = 100.0f;
        }

        /* ===== CURVE MODE ===== */
        char aux;
        makeKey(key, MODO_CURVA, i);
        error = readValueNVS(key, &aux);
        if(error==true){
          if((curve_mode_t)aux == ON_t){
            curveMode[i] = ON_t;
          } else {
            curveMode[i] = OFF_t;
          }
        } else {
          curveMode[i] = OFF_t;
        }
    }
}

void CargaElectronicaUpdate(){

  // Carga virtual 5: aplicar activacion/desactivacion pendiente y calcular la
  // referencia de cada mitad UNA vez por ciclo, antes del lazo, para que las
  // cargas 2 y 3 reciban el mismo setpoint en el mismo ciclo.
  carga5ProcesarPedido();
  // Protecciones por canal: antes de calcular referencias, para que un disparo
  // apague la carga en este mismo ciclo (duty 0 inmediato + latch).
  proteccionesUpdate(carga5.activa);
  const bool  carga5On       = carga5.activa;
  const float carga5RefMitad = carga5On ? carga5CalcularRefMitad() : -1.0f;

  for(int i=0;i<NUMBER_OF_ELECTRONIC_LOADS;i++){

    // Carga apagada por proteccion (latch): duty 0 sin pasar por el PID, asi
    // el integrador no acumula error mientras la carga esta forzada a 0.
    if (protCargasBloqueadas & (1u << i)) {
        pwmValue[i] = 0;
        ledcWrite(pwmConfig[i].channel, 0);
        dutyAplicadoPct[i] = 0.0f;
        continue;
    }

    float dutyCycleAux = 0.0f;
    float referenceCurrent = 0.0f; // mA
    float aux = 0.0f;
    char parameter = '0';
    
    // Selección de referencia
    if (carga5On && esCargaEsclava(i)) {
        // Esclava de la carga 5: ignora su curveMode y su referencia manual propia
        referenceCurrent = carga5RefMitad;
    } else
    switch(curveMode[i]){
      // Usar siempre valor manual
      case OFF_t:
        // En modo OFF la referencia de corriente viene de la referencia manual (mA)
        referenceCurrent = getCurrentReference_mA(i);
        //if(i==3) writeSerialComln(String("Modo OFF - Referencia manual: ") + String(referenceCurrent) + String(" mA"));
        break;
        case ON_t: {
          {
              // Limites de usuario de la curva, con V, I y P reales (antes V=P=0)
              float I_mA = 0.0f, V_V = 0.0f, P_mW = 0.0f;
              if (getLastMeasurement(i, &I_mA, &V_V, &P_mW)) {
                  checkLimits(i, I_mA / 1000.0f, V_V, P_mW / 1000.0f);
              }
          }


          //Esta variable solo cambia cuando el nuevo punto de la curva es del tipo step
          bool isNewStep = false;
          float curveVal = getCurveValue(i, &isNewStep);  // float, nombre distinto a aux
          //(i==3   )writeSerialComln(String("Canal ") + String(i) + String(" - Valor de curva: ") + String(curveVal) + String(" mA ") );
          if(feedforwardEnabled[i] && isNewStep){
              PID_EnableFeedforward(i);
          }




          if (curveVal != -1) {
              referenceCurrent = curveVal;
          } else {
              referenceCurrent = 0.0f;
          }
          break;
      }
      default:
        referenceCurrent = 0.0f;
        break;
    }

    // Selección de modo de funcionamiento
    if (referenceCurrent == -1.0f) {
        dutyCycleAux = MIN_DUTY;
        // Carga apagada (-1): getDCPID() no se llama en esta rama, asi que su propio
        // reset nunca corria. Se limpia el estado del PID (integral, error previo,
        // duty, feedforward pendiente, filtro) para que al reencender no arrastre error.
        PID_ResetState(i);
    } else {
        switch(modoFuncionamiento[i]){
        case PID:  
        //El segundo argumento es el indice del pid que se quiere usar
            dutyCycleAux = getDCPID(referenceCurrent,i);

            //writeSerialComln(String("Modo PID - Referencia: ") + String(referenceCurrent) + 
            //                String(" -> Duty Cycle: ") + String(dutyCycleAux));
            break;
        case NONE: 

        //Todo valor que reciva de referenceCurrent termina siendo un porcentaje de Duty Cycle directo
        //dutyCycleAux = getDCDirecto(referenceCurrent); // Duty cycle directo
        //Uso el valor predecido de dutycycle para la referencia dada porelusuario
            if (feedforwardEnabled[i]) {
                dutyCycleAux = feedforward(referenceCurrent, i);
            } else {
                dutyCycleAux = getDCDirecto(referenceCurrent); // valor ingresado = duty en % (2,3 -> 3%)
            }
            break;
        default:   
            dutyCycleAux = MIN_DUTY; 
            break;
        }
    }


    //Clamp del duty para asegurar que esté dentro de los límites permitidos 
    float maxDuty = getMaxDutyEfectivo(i);
    if (carga5On && esCargaEsclava(i)) {
        carga5DetectarSaturacion(i, dutyCycleAux, maxDuty, carga5RefMitad);
    }
    if (dutyCycleAux > maxDuty) dutyCycleAux = maxDuty;
    if (dutyCycleAux < 0.0f)    dutyCycleAux = 0.0f;



    // Aplicar el duty cycle actual (invertido)
    // Aplicar el duty cycle actual
    pwmValue[i] = (int)(dutyCycleAux * pwmConfig[i].max_duty / 100.0f);
    ledcWrite(pwmConfig[i].channel, pwmValue[i]);
    dutyAplicadoPct[i] = (float)pwmValue[i] * 100.0f / (float)pwmConfig[i].max_duty;

    
}


  


    //Luego de actualizar el PWM, hago elprocesamiento pesado para evitar un posible delay
    //Seccion de calibracion y de identificacion de planta
    for(int i = 0; i < NUMBER_OF_SENSORS; i++){
        if(identificaciones[i] != nullptr && identificaciones[i]->activa){
            guardarPuntoIdentificado(i, getLastCurrentData(i));
        }
    }

    for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
        if (calibracionActiva(i)) {
            calibracionUpdate(i, getLastCurrentData(i));
        }
    }




    // Sección de manejo de leds

    for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS; i++) {

        float ref_mA = getCurrentReference_mA(i);

        float medida_mA = getLastCurrentData(i);

        //Cuando la refrencia es 0, o sea se apaga la carga espero a tener corrientes casi 0 para apagar el led
        //de esta forma sigo representando la corriente residual antes de apagar por completo el led
        if (ref_mA <= 0.0f && medida_mA<200.0f) {
            led_set_duty((led_state_t)(LED_STATE_LOAD_0 + i), 0); // canal apagado -> led apagado, ignora ruido/fuga
            continue;
        }

        

        float duty = 0.0f;

        if (ref_mA > 0.0f && maxCurrent_mA[i] > 0.0f) {
            duty = (medida_mA / maxCurrent_mA[i]) * 100.0f;
            if (duty > 100.0f) duty = 100.0f;
            if (duty < 0.0f) duty = 0.0f;
            led_set_duty((led_state_t)(LED_STATE_LOAD_0 + i), (uint8_t)duty);    
        }
    }

}


//Cambia elvalor del duty cycle
// Se espera un valor entre 0 y 100, si el valor es mayor al máximo permitido se limita al máximo permitido
// Se espera un valor entre 0 y 100 (corrige comportamiento previo)
// Ahora recorta (clamp) usando max_dc_value

float PWMSetDC(float currentRef,int index) {
    if(index<0 || index>=NUMBER_OF_ELECTRONIC_LOADS) return -1.0f;
    if (currentRef < 0.0f) return -1.0f;
    // aplicar límite máximo configurado
    float limited = currentRef;
    float lim = getMaxDutyEfectivo(index);
    if (limited > lim) limited = lim;
    DC = limited;
    return DC;
}


void PWMSetCurveMode(curve_mode_t state, int index){
  if(index == CARGA_VIRTUAL_PARALELO){
      // Solo RAM: al reiniciar la carga 5 arranca desactivada y en modo manual
      if(!carga5.activa){
          writeSerialComln("CARGA5: no esta activa. Activela antes de cambiar su modo de curva");
          return;
      }
      if(state == OFF_t) carga5.refTotal_mA = -1.0f; // al salir de curva queda apagada
      carga5.curveMode = state;
      return;
  }
  if(index<0 || index>=NUMBER_OF_ELECTRONIC_LOADS) return;
  if(carga5BloqueaCanal(index)) return;
  // Guardar en NVS
  char key[32];
  makeKey(key, MODO_CURVA, index);
  // saveValueNVS retorna 0 en éxito
  if(saveValueNVS(key, (char)state) == 0){
      // Éxito: actualizar variable local
      curveMode[index] = state;
  } else {
      // Error al guardar
      writeSerialComln(String("Error al guardar el modo de curva en NVS"));
  }
}

void printCargaElectronica(){
    // Ahora usa el array interno del módulo simuladorCurvas
    printCurves();
}


bool PWMSetFrequency(int frecuencies, int index){
    if(index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return false;
    if(carga5BloqueaCanal(index)) return false;
    // Los canales 2 y 3 comparten timer: cambiar la frecuencia de otro canal con
    // el mismo timer tambien afectaria a las esclavas.
    if(carga5.activa && (pwmConfig[index].timer == pwmConfig[CARGA5_ESCLAVA_A].timer ||
                         pwmConfig[index].timer == pwmConfig[CARGA5_ESCLAVA_B].timer)){
        writeSerialComln("CARGA5 activa: ese canal comparte timer con las cargas 2/3. Comando ignorado");
        return false;
    }

    int timer = pwmConfig[index].timer;
    
    // Calcular nueva resolución óptima según frecuencia
    // Fórmula: freq_pwm = clk_source / (2^resolution)
    // Para 80MHz: resolution_max ≈ log2(80000000 / freq)
    int nueva_resolucion = pwmConfig[index].resolution;
    
    // Ajuste automático si la frecuencia es muy alta
    if(frecuencies > 100000) {
        nueva_resolucion = 8;  // Menor resolución para alta frecuencia
    } else if(frecuencies > 50000) {
        nueva_resolucion = 10;
    } else {
        nueva_resolucion = 12; // Máxima resolución para baja frecuencia
    }

    // Actualizar timer con nueva configuración
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = LEDC_HIGH_SPEED_MODE;
    timer_cfg.timer_num = (ledc_timer_t)timer;
    timer_cfg.freq_hz = frecuencies;
    timer_cfg.duty_resolution = (ledc_timer_bit_t)nueva_resolucion;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    
    if(ledc_timer_config(&timer_cfg) != ESP_OK) {
        return false;
    }

    // Actualizar todos los canales que usan ese timer
    for(int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS; i++){
        if(pwmConfig[i].timer == timer){
            pwmConfig[i].freq = frecuencies;
            pwmConfig[i].resolution = nueva_resolucion;
            pwmConfig[i].max_duty = calcularMaxDuty(nueva_resolucion);  // ← RECALCULAR
        }
    }

    return true;
}
bool PWMSetMaxDC(float dc,int index){
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return false;
    if (carga5BloqueaCanal(index)) return false;
    if (dc < 0.0f || dc > pwmConfig[index].max_duty_hw_pct) return false;
    max_dc_value[index] = dc;

    // Guardar en NVS
    nvs_handle_t handle;
    if (nvs_open("storage", NVS_READWRITE, &handle) == ESP_OK) {
        int to_store = (int)dc;
        char key[32];
        makeKey(key, MAX_DC_NVS_KEY, index);
        nvs_set_i32(handle, key, to_store);
        nvs_commit(handle);
        nvs_close(handle);
    }

    return true;
}

bool setControlMode(modoFuncionamiento_t mode, int index){
  if(index<0 || index>=NUMBER_OF_ELECTRONIC_LOADS) return false;
  if(carga5BloqueaCanal(index)) return false;
  // Guardar en NVS
  char key[32];
  makeKey(key, MODO_FUNCIONAMIENTO_NVS_KEY, index);
  if(saveValueNVS(key, (char)mode) == 0){  // ← Verificar que sea 0 (éxito)
        modoFuncionamiento[index] = mode;     // Actualizar solo si fue exitoso
        setCurrentReference_mA(0.0f,index);
        // Establecer duty cycle a 0 para evitar picos de corriente al cambiar de modo
        ledcWrite(pwmConfig[index].channel, 0);
        pwmValue[index] = 0;
        dutyAplicadoPct[index] = 0.0f;
      return true;
  }
  return false;  // Error al guardar
}

float PWMGetMaxDC(int index){
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return -1;
    return getMaxDutyEfectivo(index);
}





modoFuncionamiento_t getModoFuncionamiento(int index){
    if(index<0 || index>=NUMBER_OF_ELECTRONIC_LOADS) return NONE;
    return modoFuncionamiento[index];
}


// Nuevo: setter para referencia manual de corriente (mA) usada por PID y curva en modo OFF
bool setCurrentReference_mA(float reference, int index){
    // Carga bloqueada por proteccion: se rechaza cualquier referencia >= 0 (-1 = apagar se acepta)
    if (reference >= 0.0f && proteccionCargaBloqueada(index)) {
        writeSerialComln(String("PROTECCION: la carga ") + String(index) +
                         String(" esta bloqueada. Resetee desde Configuracion manual -> 6"));
        return false;
    }
    if(index == CARGA_VIRTUAL_PARALELO) {
        if(!carga5.activa) {
            writeSerialComln("CARGA5: no esta activa. Activela desde el menu de configuracion manual");
            return false;
        }
        if(reference < -1.0f || (reference > -1.0f && reference < 0.0f) || reference > carga5GetMaxRef_mA()) {
            writeSerialComln(String("CARGA5: referencia invalida. Use -1 o 0..") + String(carga5GetMaxRef_mA(), 0) + String(" mA"));
            return false;
        }
        if(reference >= 0.0f && reference != carga5.refTotal_mA) carga5.ffPendiente = true;
        carga5.refTotal_mA = reference;   // la tarea de control la divide entre 2 y 3
        return true;
    }
    if(carga5BloqueaCanal(index)) return false;
    if(index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) {
        writeSerialComln(String("ERROR: Index fuera de rango: ") + String(index));
        return false;
    }
    if (reference < -1.0f) {
        writeSerialComln("ERROR: Referencia invalida. Use -1 o 0..6000 mA");
        return false;
    }
    
    // Si el setpoint cambió y el modo es PID, activar feedforward
    // Solo activar feedforward si está habilitado para este canal y estoa en modocorriente
    if (reference >= 0.0f &&
        reference != currentReference_mA[index] &&
        feedforwardEnabled[index] &&
        getPIDMode(index) == 'i') {
        PID_EnableFeedforward(index);
    }

    currentReference_mA[index] = reference;
    return true;
}


//Mapea la referencia de corriente directa al duty cycle
float getDCDirecto(float ref){
  if(ref<0.0f) return 0.0f;
    return ref; // En modo NONE sin feedforward el valor ingresado es directamente duty en %
}


bool getPWMConfig(char index, int *channel, int *freq, int *resolution) {
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) {
        return false;   // índice inválido
    }

    if (channel)    *channel    = pwmConfig[index].channel;
    if (freq)       *freq       = pwmConfig[index].freq;
    if (resolution) *resolution = pwmConfig[index].resolution;

    return true;
}

static void makeKey(char *out, const char *base, int index) {
    sprintf(out, "%s_%d", base, index);
}



curve_mode_t getCurveMode(int index){
    if(index == CARGA_VIRTUAL_PARALELO) return carga5.curveMode;
    if(index<0 || index>=NUMBER_OF_ELECTRONIC_LOADS) return OFF_t;
    return curveMode[index];
}

float getCurrentReference_mA(int index){
    if(index == CARGA_VIRTUAL_PARALELO) return carga5.refTotal_mA;
    if(index<0 || index>=NUMBER_OF_ELECTRONIC_LOADS) return 0.0f;
    return currentReference_mA[index];
}


// Calcula el valor máximo de duty según la resolución
static int calcularMaxDuty(int resolution) {
    return (1 << resolution) - 1;  // 2^resolution - 1
    // Ejemplos:
    // resolution 10 → (1 << 10) - 1 = 1023
    // resolution 12 → (1 << 12) - 1 = 4095
    // resolution 8  → (1 << 8)  - 1 = 255
}


bool setFeedforwardEnabled(bool enabled, int index) {
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return false;
    if (carga5BloqueaCanal(index)) return false;
    feedforwardEnabled[index] = enabled;
    return true;
}

bool getFeedforwardEnabled(bool *enabled, int index) {
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return false;
    *enabled = feedforwardEnabled[index];
    return feedforwardEnabled[index];
}




// ============================================================
// IDENTIFICACIÓN DE PLANTA — FUNCIONES PRIVADAS
// ============================================================


curve_mode_t  prev_curve_mode ;
modoFuncionamiento_t prev_control_mode ;
bool prev_feedforward_enabled ;

// Libera toda la memoria dinámica de una identificación y anula el puntero global
static void liberarIdentificacion(int pin) {
    if(pin < 0 || pin >= NUMBER_OF_SENSORS) {
        writeSerialComln(String("Error: pin inválido en procesarYGuardar: ") + String(pin));
        return;
    }

    Identificacion_t* id = identificaciones[pin];
    if (id == nullptr) return;

    if (id->dutyValues != nullptr) {
        free(id->dutyValues);
        id->dutyValues = nullptr;
    }
    
writeSerialComln(String("Liberando identificacion del canal ") + String(pin));
    if (id->mediciones != nullptr) {
        for (int i = 0; i < id->numPuntos; i++) {
            if (id->mediciones[i] != nullptr) {
                free(id->mediciones[i]);
                id->mediciones[i] = nullptr;
            }
        }
        free(id->mediciones);
        id->mediciones = nullptr;
    }

    if (id->resultados != nullptr) {
        free(id->resultados);
        id->resultados = nullptr;
    }

    free(id);
    identificaciones[pin] = nullptr;
}

// Procesa las mediciones crudas, guarda en NVS e imprime por consola.
// Por ahora los promedios se dejan en 0 — el cálculo se implementará después.
static void procesarYGuardar(int pin) {
    if (pin < 0 || pin >= NUMBER_OF_SENSORS) return;

    Identificacion_t* id = identificaciones[pin];
    if (id == nullptr) return;

    // Calcular promedios
    for (int i = 0; i < id->numPuntos; i++) {
        id->resultados[i].duty_percent = id->dutyValues[i];
        id->resultados[i].corriente_mA = calcularPromedio(id->mediciones[i], id->muestras_por_punto);
    }

    // Guardar en NVS con char[] para no fragmentar heap
    nvs_handle_t handle;
    char key[48];

    esp_err_t err = nvs_open(IDENT_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        writeSerialComln(String("Error NVS identificacion canal ") + String(pin));
        liberarIdentificacion(pin);
        return;
    }

    snprintf(key, sizeof(key), "ident_%d_pin",  pin); nvs_set_i32(handle, key, pin);
    snprintf(key, sizeof(key), "ident_%d_npts", pin); nvs_set_i32(handle, key, id->numPuntos);
    snprintf(key, sizeof(key), "ident_%d_ts",   pin); nvs_set_u32(handle, key, (uint32_t)id->timestampInicio);
    snprintf(key, sizeof(key), "ident_%d_mxpt", pin); nvs_set_i32(handle, key, id->muestras_por_punto);
    snprintf(key, sizeof(key), "ident_%d_data", pin);
    nvs_set_blob(handle, key, id->resultados, sizeof(PuntoIdentificado_t) * id->numPuntos);
    nvs_commit(handle);
    nvs_close(handle);

    // Restaurar modo antes de liberar
    PWMSetCurveMode(prev_curve_mode, pin);
    setControlMode(prev_control_mode, pin);
    setFeedforwardEnabled(prev_feedforward_enabled, pin);

    // Copiar resultados antes de liberar heap
    int numPuntos = id->numPuntos;
    float* dutyCopy      = (float*)malloc(sizeof(float) * numPuntos);
    float* resultadosCopy = (float*)malloc(sizeof(float) * numPuntos);
    if (dutyCopy && resultadosCopy) {
        for (int i = 0; i < numPuntos; i++) {
            dutyCopy[i]       = id->resultados[i].duty_percent;
            resultadosCopy[i] = id->resultados[i].corriente_mA;
        }
    }

    liberarIdentificacion(pin);

    // Imprimir con heap ya liberado
    writeSerialComln(String("=== IDENTIFICACION CANAL ") + String(pin) + String(" ==="));
    writeSerialComln(String("Puntos: ") + String(numPuntos));
    if (dutyCopy && resultadosCopy) {
        for (int i = 0; i < numPuntos; i++) {
            char buf[48];
            snprintf(buf, sizeof(buf), "  duty=%.1f%% -> %.2f mA", dutyCopy[i], resultadosCopy[i]);
            writeSerialComln(String(buf));
        }
    }
    writeSerialComln(String("=== FIN IDENTIFICACION CANAL ") + String(pin) + String(" ==="));

    if (dutyCopy)        free(dutyCopy);
    if (resultadosCopy)  free(resultadosCopy);
}
// Recibe una muestra de corriente, la almacena en el vector del punto actual
// e ignora las llamadas correspondientes al standby inicial.
static void guardarPuntoIdentificado(int pin, float corriente_mA) {
    Identificacion_t* id = identificaciones[pin];
    if (id == nullptr || !id->activa) return;

    // Ignorar las llamadas del standby inicial (duty=0, IDENT_TIEMPO_STANDBY_S segundos)
    int llamadasStandby = IDENT_TIEMPO_STANDBY_S * IDENT_MUESTRAS_POR_SEGUNDO;
    if (id->llamadasTotales < llamadasStandby) {
        id->llamadasTotales++;
        return;
    }

    // Guardar la muestra en el punto actual
    if (id->puntoActual < id->numPuntos &&
        id->muestraActual < id->muestras_por_punto) {

        id->mediciones[id->puntoActual][id->muestraActual] = corriente_mA;
        id->muestraActual++;
    }

    id->llamadasTotales++;

    // ¿Completamos todas las muestras del punto actual?
    if (id->muestraActual >= id->muestras_por_punto) {
        id->muestraActual = 0;
        id->puntoActual++;

        // ¿Era el último punto?
        if (id->puntoActual >= id->numPuntos) {
            writeSerialComln(String("Todas las muestras capturadas en canal ") + String(pin) + String(". Procesando..."));
            procesarYGuardar(pin);
            return;
            // procesarYGuardar llama a liberarIdentificacion al final
        }
    }
}

bool borrarIdentificacionNVS(int pin) {
    if (pin < 0 || pin >= NUMBER_OF_SENSORS) return false;

    nvs_handle_t handle;
    if (nvs_open(IDENT_NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) return false;

    static const char* sufijos[] = {"pin", "npts", "ts", "mxpt", "data"};
    char key[48];
    for (size_t i = 0; i < sizeof(sufijos)/sizeof(sufijos[0]); i++) {
        snprintf(key, sizeof(key), "ident_%d_%s", pin, sufijos[i]);
        esp_err_t e = nvs_erase_key(handle, key);
        if (e != ESP_OK && e != ESP_ERR_NVS_NOT_FOUND) {
            nvs_close(handle);
            return false;
        }
    }
    esp_err_t err = nvs_commit(handle);
    nvs_close(handle);
    return err == ESP_OK;
}
bool isIdentificacionStoredNVS(int pin) {
    if (pin < 0 || pin >= NUMBER_OF_SENSORS) return false;

    nvs_handle_t handle;
    if (nvs_open(IDENT_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) return false;

    char key[48];
    int32_t npts = 0;
    snprintf(key, sizeof(key), "ident_%d_npts", pin);
    esp_err_t err = nvs_get_i32(handle, key, &npts);
    nvs_close(handle);

    return (err == ESP_OK && npts > 0 && npts <= 100);
}
// ============================================================
// IDENTIFICACIÓN DE PLANTA — FUNCIÓN PÚBLICA
// ============================================================

bool identificacionInit(int pin, int numPuntos, int tiempo_por_punto_s) {



    // Validaciones
    if (pin < 0 || pin >= NUMBER_OF_SENSORS) {
        writeSerialComln(String("identificacionInit: pin invalido"));
        return false;
    }
    if (carga5BloqueaCanal(pin)) return false;
    if (numPuntos < 2) {
        writeSerialComln(String("identificacionInit: se necesitan al menos 2 puntos"));
        return false;
    }
    if (tiempo_por_punto_s <= 0 || tiempo_por_punto_s > 60) {
        writeSerialComln(String("identificacionInit: tiempo por punto invalido"));
        return false;
    }

    // Si ya había una identificación activa en este canal, liberarla
    if (identificaciones[pin] != nullptr) {
        writeSerialComln(String("identificacionInit: liberando identificacion previa en canal ") + String(pin));
        liberarIdentificacion(pin);
    }
    // Límite de duty para el barrido (se valida antes de tocar nada)
    float dutyMax = getMaxDutyEfectivo(pin);
    if (dutyMax > IDENT_DUTY_MAX) dutyMax = IDENT_DUTY_MAX;
    if (dutyMax <= IDENT_DUTY_MIN) {
        writeSerialComln(String("identificacionInit: limite de duty <= DUTY_MIN"));
        return false;
    }

    // Si ya había una identificación activa en este canal, liberarla
    if (identificaciones[pin] != nullptr) {
        writeSerialComln(String("identificacionInit: liberando identificacion previa en canal ") + String(pin));
        liberarIdentificacion(pin);
    }

    // Guardar el estado previo del canal (una sola vez)
    prev_curve_mode   = getCurveMode(pin);
    prev_control_mode = getModoFuncionamiento(pin);
    bool estado;
    prev_feedforward_enabled = (getFeedforwardEnabled(&estado, pin) == true) ? estado : false;

    // ── 2. Crear y poblar la estructura de identificación ─────────────────
    Identificacion_t* id = (Identificacion_t*)malloc(sizeof(Identificacion_t));
    if (id == nullptr) {
        writeSerialComln(String("identificacionInit: sin memoria para estructura"));
        return false;
    }
    memset(id, 0, sizeof(Identificacion_t));

    id->numPuntos          = numPuntos;
    id->muestras_por_punto = tiempo_por_punto_s * IDENT_MUESTRAS_POR_SEGUNDO;
    id->puntoActual        = 0;
    id->muestraActual      = 0;
    id->llamadasTotales    = 0;
    id->activa             = false; // se activa al final, una vez todo listo
    id->pin                = pin;
    id->timestampInicio    = getCurrentEpoch();

    // ── 3. Calcular vector de duties ──────────────────────────────────────
    // N puntos entre IDENT_DUTY_MIN y IDENT_DUTY_MAX, ambos extremos incluidos
    id->dutyValues = (float*)malloc(sizeof(float) * numPuntos);
    if (id->dutyValues == nullptr) {
        free(id);
        writeSerialComln(String("identificacionInit: sin memoria para dutyValues"));
        return false;
    }
    float intervalo = (dutyMax - IDENT_DUTY_MIN) / (float)(numPuntos - 1);
    for (int i = 0; i < numPuntos; i++) {
        id->dutyValues[i] = IDENT_DUTY_MIN + i * intervalo;
    }

    // ── 4. Crear matriz de mediciones ─────────────────────────────────────
    id->mediciones = (float**)malloc(sizeof(float*) * numPuntos);
    if (id->mediciones == nullptr) {
        free(id->dutyValues);
        free(id);
        writeSerialComln(String("identificacionInit: sin memoria para mediciones[]"));
        return false;
    }
    memset(id->mediciones, 0, sizeof(float*) * numPuntos);

    for (int i = 0; i < numPuntos; i++) {
        id->mediciones[i] = (float*)malloc(sizeof(float) * id->muestras_por_punto);
        if (id->mediciones[i] == nullptr) {
            for (int j = 0; j < i; j++) free(id->mediciones[j]);
            free(id->mediciones);
            free(id->dutyValues);
            free(id);
            writeSerialComln(String("identificacionInit: sin memoria para mediciones[") + String(i) + String("]"));
            return false;
        }
        memset(id->mediciones[i], 0, sizeof(float) * id->muestras_por_punto);
    }

    // ── 5. Crear vector de resultados ─────────────────────────────────────
    id->resultados = (PuntoIdentificado_t*)malloc(sizeof(PuntoIdentificado_t) * numPuntos);
    if (id->resultados == nullptr) {
        for (int i = 0; i < numPuntos; i++) free(id->mediciones[i]);
        free(id->mediciones);
        free(id->dutyValues);
        free(id);
        writeSerialComln(String("identificacionInit: sin memoria para resultados"));
        return false;
    }
    memset(id->resultados, 0, sizeof(PuntoIdentificado_t) * numPuntos);

    // ── 6. Crear la curva de identificación en simuladorCurvas ───────────
    // IDs 100..104 reservados para identificación (uno por canal)
    int curveId = createCurve(100 + pin);
    if (curveId < 0) {
        for (int i = 0; i < numPuntos; i++) free(id->mediciones[i]);
        free(id->mediciones);
        free(id->dutyValues);
        free(id->resultados);
        free(id);
        writeSerialComln(String("identificacionInit: error al crear curva en simuladorCurvas"));
        return false;
    }
    id->curveId = curveId;

    // Punto 0: standby en duty=0 durante IDENT_TIEMPO_STANDBY_S segundos
    // getDCDirecto hace duty = ref (en %) → para duty=0, ref=0
    addPointToCurve(curveId, IDENT_TIEMPO_STANDBY_S, 0.0f, STEP);

    // Puntos 1..N: un punto por cada duty del vector
    // getDCDirecto hace duty = ref (en %) → ref = duty
    int tiempoAcumulado = IDENT_TIEMPO_STANDBY_S;
    for (int i = 0; i < numPuntos; i++) {
        tiempoAcumulado += tiempo_por_punto_s;
        float refValue = id->dutyValues[i]; // getDCDirecto ya interpreta el valor como duty en %
        addPointToCurve(curveId, tiempoAcumulado, refValue, STEP);
    }
    // ── 7a. Asociar la curva al canal ──
    if (!asociarCurvaAPin(curveId, pin)) {
        deleteCurve(curveId);
        for (int i = 0; i < numPuntos; i++) free(id->mediciones[i]);
        free(id->mediciones);
        free(id->dutyValues);
        free(id->resultados);
        free(id);
        writeSerialComln(String("identificacionInit: error al asociar curva al pin ") + String(pin));
        return false;
    }

    // ── 7b. Preparar el canal: PID off, FF off, curva on ──
    if (!setControlMode(NONE, pin)) {
        deleteCurve(curveId);
        for (int i = 0; i < numPuntos; i++) free(id->mediciones[i]);
        free(id->mediciones);
        free(id->dutyValues);
        free(id->resultados);
        free(id);
        writeSerialComln(String("identificacionInit: error al guardar modo NONE en canal ") + String(pin));
        return false;
    }
    setFeedforwardEnabled(false, pin);
    PWMSetCurveMode(ON_t, pin);
    writeSerialComln(String("Canal ") + String(pin) + String(": PID off, FF off, curva on"));
    // ── 8. Registrar y activar ────────────────────────────────────────────
    id->activa          = true;
    identificaciones[pin] = id;

    writeSerialComln(
        String("Identificacion iniciada: canal=") + String(pin) +
        String(" | puntos=") + String(numPuntos) +
        String(" | tiempo/punto=") + String(tiempo_por_punto_s) + String("s") +
        String(" | muestras/punto=") + String(id->muestras_por_punto) +
        String(" | standby=") + String(IDENT_TIEMPO_STANDBY_S) + String("s")
    );

    return true;
}
 
void cargarEImprimirIdentificacionNVS(int pin) {
    if (pin < 0 || pin >= NUMBER_OF_SENSORS) {
        writeSerialComln(String("cargarEImprimirIdentificacionNVS: pin invalido"));
        return;
    }

    nvs_handle_t handle;
    char nsKey[32];
    snprintf(nsKey, sizeof(nsKey), "ident_%d", pin);

    esp_err_t err = nvs_open(IDENT_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        writeSerialComln(String("No hay identificacion guardada para canal ") + String(pin));
        return;
    }

    // Leer metadatos
    int32_t npts = 0, mxpt = 0;
    uint32_t ts = 0;
    nvs_get_i32(handle, (String(nsKey) + "_npts").c_str(), &npts);
    nvs_get_u32(handle, (String(nsKey) + "_ts").c_str(),   &ts);
    nvs_get_i32(handle, (String(nsKey) + "_mxpt").c_str(), &mxpt);

    if (npts <= 0 || npts > 100) {
        writeSerialComln(String("Datos de identificacion invalidos en NVS para canal ") + String(pin));
        nvs_close(handle);
        return;
    }

    // Leer blob de resultados
    size_t blobSize = sizeof(PuntoIdentificado_t) * npts;
    PuntoIdentificado_t* resultados = (PuntoIdentificado_t*)malloc(blobSize);
    if (resultados == nullptr) {
        writeSerialComln(String("Sin memoria para leer identificacion de NVS"));
        nvs_close(handle);
        return;
    }

    err = nvs_get_blob(handle, (String(nsKey) + "_data").c_str(), resultados, &blobSize);
    nvs_close(handle);

    if (err != ESP_OK) {
        writeSerialComln(String("Error al leer blob de identificacion canal ") + String(pin));
        free(resultados);
        return;
    }

    // Imprimir
    writeSerialComln(String("=============================="));
    writeSerialComln(String("IDENTIFICACION CANAL ") + String(pin));
    writeSerialComln(String("Timestamp: ") + String(ts));
    writeSerialComln(String("Puntos: ") + String(npts));
    writeSerialComln(String("Muestras/punto: ") + String(mxpt));
    writeSerialComln(String("duty(%) -> corriente(mA)"));
    writeSerialComln(String("------------------------------"));
    for (int i = 0; i < npts; i++) {
        char buf[48];
        snprintf(buf, sizeof(buf), "  %.1f%% -> %.2f mA",
                 resultados[i].duty_percent,
                 resultados[i].corriente_mA);
        writeSerialComln(String(buf));
    }
    writeSerialComln(String("=============================="));

    free(resultados);
}


 bool isIdentificacionRunning(int pin) {
    if (pin < 0 || pin >= NUMBER_OF_SENSORS) return false;
    Identificacion_t* id = identificaciones[pin];
    return (id != nullptr && id->activa);
}

static float calcularPromedio(float* muestras, int total) {
    if (muestras == nullptr || total <= 0) return 0.0f;
    int inicio = total / 2;
    float suma = 0.0f;
    for (int i = inicio; i < total; i++) {
        suma += muestras[i];
    }
    return suma / (float)(total - inicio);
}




PuntoIdentificado_t* getIdentificacionNVS(int pin, int* numPuntos) {
    if (pin < 0 || pin >= NUMBER_OF_SENSORS || numPuntos == nullptr) return nullptr;

    nvs_handle_t handle;
    char key[48];

    esp_err_t err = nvs_open(IDENT_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) return nullptr;

    int32_t npts = 0;
    snprintf(key, sizeof(key), "ident_%d_npts", pin);
    if (nvs_get_i32(handle, key, &npts) != ESP_OK || npts <= 0 || npts > 100) {
        nvs_close(handle);
        return nullptr;
    }

    PuntoIdentificado_t* datos = (PuntoIdentificado_t*)malloc(sizeof(PuntoIdentificado_t) * npts);
    if (datos == nullptr) {
        nvs_close(handle);
        return nullptr;
    }

    size_t blobSize = sizeof(PuntoIdentificado_t) * npts;
    snprintf(key, sizeof(key), "ident_%d_data", pin);
    if (nvs_get_blob(handle, key, datos, &blobSize) != ESP_OK) {
        free(datos);
        nvs_close(handle);
        return nullptr;
    }

    nvs_close(handle);
    *numPuntos = npts;
    return datos;
}


static float getMaxDutyEfectivo(int i) {
    if (i < 0 || i >= NUMBER_OF_ELECTRONIC_LOADS) return 0.0f;

    float lim = pwmConfig[i].max_duty_hw_pct;       // hardcode
    if (max_dc_value[i] < lim) lim = max_dc_value[i];  // usuario (NVS)

    if (lim > 100.0f) lim = 100.0f;                 // tope físico
    if (lim < 0.0f)   lim = 0.0f;
    return lim;
}

int getDutyCycle(int index) {
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return -1;

    return pwmValue[index];
}


float getDutyAplicadoPct(int index) {
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return -1.0f;
    return dutyAplicadoPct[index];
}


// ============================================================
// CARGA VIRTUAL 5 — IMPLEMENTACION
// ============================================================

float carga5GetMaxRef_mA() {
    return maxCurrent_mA[CARGA5_ESCLAVA_A] + maxCurrent_mA[CARGA5_ESCLAVA_B];
}

bool carga5Activa() {
    return carga5.activa || carga5.pedido == CARGA5_PEDIDO_ACTIVAR;
}

bool carga5BloqueaCanal(int index) {
    if (!esCargaEsclava(index) || !carga5Activa()) return false;
    writeSerialComln(String("CARGA5 activa: comando para la carga ") + String(index) +
                     String(" ignorado. Desactive la carga 5 primero"));
    return true;
}

// Se ejecuta en la tarea de UI: solo valida y deja el pedido.
bool carga5SolicitarActivacion() {
    const int A = CARGA5_ESCLAVA_A, B = CARGA5_ESCLAVA_B;
    if (carga5Activa()) {
        writeSerialComln("CARGA5: ya esta activa");
        return false;
    }
    bool ok = true;
    for (int k = 0; k < 2; k++) {
        int c = (k == 0) ? A : B;
        if (curveMode[c] == ON_t) {
            writeSerialComln(String("CARGA5: la carga ") + String(c) + String(" esta en modo curva. Desactivelo primero"));
            ok = false;
        }
        if (isIdentificacionRunning(c)) {
            writeSerialComln(String("CARGA5: identificacion en curso en la carga ") + String(c));
            ok = false;
        }
        if (calibracionActiva(c)) {
            writeSerialComln(String("CARGA5: calibracion en curso en la carga ") + String(c));
            ok = false;
        }
    }
    if (proteccionCargaBloqueada(A) || proteccionCargaBloqueada(B)) {
        writeSerialComln("CARGA5: la carga 2 o 3 esta bloqueada por proteccion. Resetee la proteccion primero");
        ok = false;
    }
    // Solo modo corriente con PID: en NONE la referencia se interpreta como duty
    // y dividirla por 2 no reparte corriente.
    if (modoFuncionamiento[A] != PID || getPIDMode(A) != 'i') {
        writeSerialComln(String("CARGA5: la carga ") + String(A) +
                         String(" debe estar en modo PID y variable corriente ('i'). Sus parametros se copian a la ") + String(B));
        ok = false;
    }
    if (!ok) return false;

    if (getMaxDutyEfectivo(A) != getMaxDutyEfectivo(B)) {
        writeSerialComln(String("CARGA5 AVISO: duty maximo distinto entre carga ") + String(A) + String(" (") +
                         String(getMaxDutyEfectivo(A), 1) + String("%) y ") + String(B) + String(" (") +
                         String(getMaxDutyEfectivo(B), 1) + String("%). Pueden saturar a distinta corriente"));
    }
    carga5.pedido = CARGA5_PEDIDO_ACTIVAR;
    return true;
}

bool carga5SolicitarDesactivacion() {
    if (!carga5Activa()) {
        writeSerialComln("CARGA5: no esta activa");
        return false;
    }
    carga5.pedido = CARGA5_PEDIDO_DESACTIVAR;
    return true;
}

// Se ejecuta en la tarea de control, al inicio de CargaElectronicaUpdate().
static void carga5ProcesarPedido() {
    const int A = CARGA5_ESCLAVA_A, B = CARGA5_ESCLAVA_B;
    carga5Pedido_t pedido = carga5.pedido;
    if (pedido == CARGA5_SIN_PEDIDO) return;
    carga5.pedido = CARGA5_SIN_PEDIDO;

    if (pedido == CARGA5_PEDIDO_ACTIVAR && !carga5.activa) {
        // Backup de B (solo RAM)
        getPIDParams(B, &carga5.bkKp, &carga5.bkKi, &carga5.bkKd);
        carga5.bkTs      = getPIDTs(B);
        carga5.bkPidMode = getPIDMode(B);
        carga5.bkModo    = modoFuncionamiento[B];
        carga5.bkFF      = feedforwardEnabled[B];

        // Copia A -> B sin pasar por setters que escriben NVS
        float kp, ki, kd;
        getPIDParams(A, &kp, &ki, &kd);
        setPIDParams(B, kp, ki, kd);
        setPIDTs(B, getPIDTs(A));
        setPIDMode(B, 'i');
        modoFuncionamiento[B] = PID;                    // RAM, no NVS
        feedforwardEnabled[B] = feedforwardEnabled[A];  // RAM (nunca se persiste)

        // Arranque limpio: ambas apagadas y sin integral acumulada
        carga5.refTotal_mA      = -1.0f;
        carga5.curveMode        = OFF_t;
        carga5.ffPendiente      = false;
        carga5.ciclosSat[0]     = carga5.ciclosSat[1] = 0;
        carga5.ultimoAvisoSatMs = 0;
        currentReference_mA[A]  = -1.0f;
        currentReference_mA[B]  = -1.0f;
        PID_ResetState(A);
        PID_ResetState(B);
        carga5.activa = true;

        writeSerialComln(String("CARGA5 ACTIVADA: cargas ") + String(A) + String(" y ") + String(B) +
                         String(" en paralelo. PID de ") + String(A) + String(" copiado a ") + String(B) +
                         String(" (Kp=") + String(kp, 3) + String(" Ki=") + String(ki, 3) + String(" Kd=") + String(kd, 3) + String(")"));
        return;
    }

    if (pedido == CARGA5_PEDIDO_DESACTIVAR && carga5.activa) {
        carga5.activa = false;   // a partir de aca el lazo vuelve a tratar 2 y 3 por separado

        // Terminar la curva asociada a la 5, si la hay
        desasociarCurvaDePin(CARGA_VIRTUAL_PARALELO);
        carga5.curveMode   = OFF_t;
        carga5.refTotal_mA = -1.0f;
        carga5.ffPendiente = false;

        // Apagar ambas cargas
        currentReference_mA[A] = -1.0f;
        currentReference_mA[B] = -1.0f;

        // Restaurar B
        setPIDParams(B, carga5.bkKp, carga5.bkKi, carga5.bkKd);
        setPIDTs(B, carga5.bkTs);
        setPIDMode(B, carga5.bkPidMode);
        modoFuncionamiento[B] = carga5.bkModo;
        feedforwardEnabled[B] = carga5.bkFF;
        PID_ResetState(A);
        PID_ResetState(B);

        writeSerialComln(String("CARGA5 DESACTIVADA: cargas ") + String(A) + String(" y ") + String(B) +
                         String(" apagadas (-1). Parametros originales de la ") + String(B) + String(" restaurados"));
    }
}

// Devuelve la referencia de cada mitad (mA) o -1 si la 5 esta apagada.
// Tambien escribe currentReference_mA[2/3] para que LEDs y getCurrentReference_mA()
// reflejen la referencia real de cada canal.
static float carga5CalcularRefMitad() {
    const int A = CARGA5_ESCLAVA_A, B = CARGA5_ESCLAVA_B;
    float total;
    bool  dispararFF = false;

    if (carga5.curveMode == ON_t) {
        // Limites de usuario de la curva de la carga 5: I y P suman, V promedio (misma fuente)
        float Ia = 0, Va = 0, Pa = 0, Ib = 0, Vb = 0, Pb = 0;
        if (getLastMeasurement(A, &Ia, &Va, &Pa) && getLastMeasurement(B, &Ib, &Vb, &Pb)) {
            checkLimits(CARGA_VIRTUAL_PARALELO, (Ia + Ib) / 1000.0f, 0.5f * (Va + Vb), (Pa + Pb) / 1000.0f);
        }
        bool isNewStep = false;
        float v = getCurveValue(CARGA_VIRTUAL_PARALELO, &isNewStep);
        total = (v != -1) ? v : 0.0f;          // misma semantica que los canales reales
        if (total < 0.0f) total = 0.0f;
        dispararFF = isNewStep;
    } else {
        total = carga5.refTotal_mA;
        if (carga5.ffPendiente) {
            carga5.ffPendiente = false;
            dispararFF = (total >= 0.0f);
        }
    }

    float mitad = (total == -1.0f) ? -1.0f : total * 0.5f;
    currentReference_mA[A] = mitad;
    currentReference_mA[B] = mitad;

    // Feedforward en ambas en el mismo ciclo (B tiene copiado el flag de A)
    if (dispararFF && mitad >= 0.0f && feedforwardEnabled[A]) {
        PID_EnableFeedforward(A);
        PID_EnableFeedforward(B);
    }
    return mitad;
}

// Avisa (con limite de frecuencia) si una esclava queda en duty maximo sin alcanzar
// su mitad: en ese caso la otra NO compensa y la corriente total queda corta.
static void carga5DetectarSaturacion(int i, float dutyPedido, float maxDuty, float refMitad) {
    int k = (i == CARGA5_ESCLAVA_A) ? 0 : 1;
    if (refMitad <= 0.0f) { carga5.ciclosSat[k] = 0; return; }

    bool saturada = (dutyPedido >= maxDuty) && (getLastCurrentData(i) < 0.95f * refMitad);
    carga5.ciclosSat[k] = saturada ? carga5.ciclosSat[k] + 1 : 0;

    if (carga5.ciclosSat[k] >= CARGA5_CICLOS_SAT_AVISO) {
        unsigned long ahora = millis();
        if (carga5.ultimoAvisoSatMs == 0 || (ahora - carga5.ultimoAvisoSatMs) >= CARGA5_PERIODO_AVISO_MS) {
            carga5.ultimoAvisoSatMs = ahora;
            writeSerialComln(String("CARGA5 AVISO: carga ") + String(i) + String(" saturada (duty ") +
                             String(maxDuty, 1) + String("%), mide ") + String(getLastCurrentData(i), 0) +
                             String(" mA de ") + String(refMitad, 0) + String(" mA. La corriente total queda por debajo de la referencia"));
        }
    }
}

void carga5ImprimirEstado() {
    const int A = CARGA5_ESCLAVA_A, B = CARGA5_ESCLAVA_B;
    if (!carga5Activa()) {
        writeSerialComln(String("Carga 5 (paralelo ") + String(A) + String("+") + String(B) + String("): DESACTIVADA                                        "));
        return;
    }
    writeSerialComln(String("Carga 5 (paralelo ") + String(A) + String("+") + String(B) + String("): ACTIVA") +
                     String(carga5.curveMode == ON_t ? " - Modo Curva" : " - Modo Manual") +
                     String(" - Ref total: ") + String(carga5.refTotal_mA, 0) + String(" mA") +
                     String(" - Medida: ") + String(getLastCurrentData(A) + getLastCurrentData(B), 0) + String(" mA          "));
}


// ============================================================
// PROTECCIONES POR CANAL — IMPLEMENTACION
// ============================================================

static String protCausaStr(uint8_t c) {
    String r;
    if (c & PROT_CAUSA_V) r += " V>Vmax";
    if (c & PROT_CAUSA_I) r += " I>Imax";
    if (c & PROT_CAUSA_P) r += " P>Pmax";
    return r;
}

static String protCargasStr(uint32_t m) {
    String r;
    for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS; i++) {
        if (m & (1u << i)) { r += " "; r += String(i); }
    }
    return r;
}

// Se ejecuta en la tarea de control, una vez por ciclo, antes del lazo.
static void proteccionesUpdate(bool carga5On) {
    const uint32_t m5 = (1u << CARGA5_ESCLAVA_A) | (1u << CARGA5_ESCLAVA_B);

    // 1) Reset pedido desde la UI
    uint32_t pedido = __atomic_exchange_n(&protPedidoReset, 0u, __ATOMIC_ACQ_REL);
    uint32_t liberadas = 0;
    if (pedido) {
        uint32_t antes = protCargasBloqueadas;
        for (int s = 0; s < NUMBER_OF_SENSORS; s++) {
            if (!(pedido & (1u << s)) || !protEstado[s].disparado) continue;
            protEstado[s].disparado = false;
            protCiclos[s] = 0;
            writeSerialComln(String("PROTECCION: reset de ") + String(protLimites[s].nombre));
        }
        uint32_t ahora = 0;
        for (int s = 0; s < NUMBER_OF_SENSORS; s++) {
            if (protEstado[s].disparado) ahora |= protEstado[s].cargas;
        }
        liberadas = antes & ~ahora;
        protCargasBloqueadas = ahora;
        // Las cargas liberadas arrancan apagadas (-1) y con el PID limpio
        for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS; i++) {
            if (!(liberadas & (1u << i))) continue;
            currentReference_mA[i] = -1.0f;
            PID_ResetState(i);
        }
        if (carga5On && (liberadas & m5)) {
            carga5.refTotal_mA = -1.0f;
            carga5.ffPendiente = false;
        }
        if (liberadas) {
            writeSerialComln(String("PROTECCION: cargas liberadas:") + protCargasStr(liberadas) +
                             String(". Quedan apagadas (ref -1): vuelva a fijar la referencia"));
            for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS; i++) {
                if ((liberadas & (1u << i)) && curveMode[i] == ON_t && !(carga5On && esCargaEsclava(i))) {
                    writeSerialComln(String("PROTECCION AVISO: la carga ") + String(i) +
                                     String(" sigue en modo curva y retoma la curva en curso"));
                }
            }
            if (carga5On && (liberadas & m5) && carga5.curveMode == ON_t) {
                writeSerialComln("PROTECCION AVISO: la carga 5 sigue en modo curva y retoma la curva en curso");
            }
        }
    }

    // 2) Evaluacion de limites con la ultima muestra calibrada de cada sensor
    uint32_t nuevas = 0;
    bool     disparoNuevo[NUMBER_OF_SENSORS] = {false};
    for (int s = 0; s < NUMBER_OF_SENSORS; s++) {
        float I_mA, V_V, P_mW;
        if (!getLastMeasurement(s, &I_mA, &V_V, &P_mW)) continue;   // sin dato: conserva el contador

        const ProtLimite_t& L = protLimites[s];
        const float I_abs = fabsf(I_mA);          // sobrecorriente en cualquier sentido
        const float P_W   = fabsf(P_mW) / 1000.0f;
        uint8_t causa = 0;
        if (V_V   > L.Vmax_V)  causa |= PROT_CAUSA_V;
        if (I_abs > L.Imax_mA) causa |= PROT_CAUSA_I;
        if (P_W   > L.Pmax_W)  causa |= PROT_CAUSA_P;

        if (!causa) { protCiclos[s] = 0; continue; }
        if (protCiclos[s] < 255) protCiclos[s]++;
        if (protEstado[s].disparado || protCiclos[s] < PROT_CICLOS_DISPARO) continue;

        uint32_t m = L.mascaraCargas;
        if (carga5On && (m & m5)) m |= m5;       // carga 5: 2 y 3 se apagan juntas

        protEstado[s].causa  = causa;
        protEstado[s].V_V    = V_V;
        protEstado[s].I_mA   = I_mA;
        protEstado[s].P_W    = P_mW / 1000.0f;
        protEstado[s].cargas = m;
        protEstado[s].t_ms   = millis();
        protEstado[s].disparado = true;
        disparoNuevo[s] = true;
        nuevas |= m;
    }
    if (!nuevas) return;

    // 3) Accion inmediata: duty 0 en hardware ANTES de imprimir, referencia -1 y PID limpio
    for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS; i++) {
        if (!(nuevas & (1u << i))) continue;
        ledcWrite(pwmConfig[i].channel, 0);
        pwmValue[i] = 0;
        dutyAplicadoPct[i] = 0.0f;
        currentReference_mA[i] = -1.0f;
        PID_ResetState(i);
    }
    if (carga5On && (nuevas & m5)) {
        carga5.refTotal_mA = -1.0f;
        carga5.ffPendiente = false;
    }
    protCargasBloqueadas = protCargasBloqueadas | nuevas;

    // 4) Mensaje de error
    for (int s = 0; s < NUMBER_OF_SENSORS; s++) {
        if (!disparoNuevo[s]) continue;
        const ProtLimite_t& L = protLimites[s];
        const ProtEstado_t& E = protEstado[s];
        writeSerialComln("");
        writeSerialComln(String("!!! ERROR: PROTECCION DISPARADA - ") + String(L.nombre) + String(" !!!"));
        writeSerialComln(String("  MEDIDO : V=") + String(E.V_V, 2) + String(" V | I=") + String(E.I_mA / 1000.0f, 3) +
                         String(" A | P=") + String(E.P_W, 2) + String(" W"));
        writeSerialComln(String("  LIMITE : Vmax=") + String(L.Vmax_V, 1) + String(" V | Imax=") + String(L.Imax_mA / 1000.0f, 2) +
                         String(" A | Pmax=") + String(L.Pmax_W, 1) + String(" W"));
        writeSerialComln(String("  CAUSA  :") + protCausaStr(E.causa));
        writeSerialComln(String("  ACCION : duty=0 en carga/s") + protCargasStr(E.cargas) +
                         ((carga5On && (E.cargas & m5)) ? String(" (carga 5 activa: 2 y 3 juntas)") : String("")) +
                         String(". Bloqueado hasta reset (Configuracion manual -> 6)"));
        for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
            if (!(E.cargas & (1u << i))) continue;
            if (isIdentificacionRunning(i))
                writeSerialComln(String("  AVISO  : identificacion en curso en la carga ") + String(i) + String(": sus datos quedan invalidos"));
            if (calibracionActiva(i))
                writeSerialComln(String("  AVISO  : calibracion en curso en el sensor ") + String(i) + String(": abortela"));
        }
    }
}

bool proteccionSolicitarReset(int sensor) {
    uint32_t m;
    if (sensor == PROT_RESET_TODOS) {
        m = (1u << NUMBER_OF_SENSORS) - 1u;
    } else if (sensor >= 0 && sensor < NUMBER_OF_SENSORS) {
        m = (1u << sensor);
    } else {
        return false;
    }
    __atomic_fetch_or(&protPedidoReset, m, __ATOMIC_ACQ_REL);
    return true;
}

bool proteccionCargaBloqueada(int index) {
    if (index == CARGA_VIRTUAL_PARALELO)
        return (protCargasBloqueadas & ((1u << CARGA5_ESCLAVA_A) | (1u << CARGA5_ESCLAVA_B))) != 0;
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return false;
    return (protCargasBloqueadas & (1u << index)) != 0;
}

bool proteccionHayDisparos() {
    return protCargasBloqueadas != 0;
}

// Se llama desde la UI: solo lectura (los valores pueden ser de un disparo en curso).
void proteccionImprimirEstado() {
    writeSerialComln("Estado de protecciones (limites fijos por firmware):");
    for (int s = 0; s < NUMBER_OF_SENSORS; s++) {
        const ProtLimite_t& L = protLimites[s];
        String lin = String("  ") + String(s) + String(": ") + String(L.nombre) +
                     String(" [") + String(L.Vmax_V, 0) + String(" V, ") + String(L.Imax_mA / 1000.0f, 1) +
                     String(" A, ") + String(L.Pmax_W, 0) + String(" W] -> ");
        if (protEstado[s].disparado) {
            lin += String("DISPARADA (") + protCausaStr(protEstado[s].causa) + String(" ) V=") +
                   String(protEstado[s].V_V, 2) + String(" V I=") + String(protEstado[s].I_mA / 1000.0f, 3) +
                   String(" A P=") + String(protEstado[s].P_W, 2) + String(" W, cargas") + protCargasStr(protEstado[s].cargas);
        } else {
            lin += "OK";
        }
        writeSerialComln(lin);
    }
    uint32_t b = protCargasBloqueadas;
    writeSerialComln(b ? String("  Cargas bloqueadas:") + protCargasStr(b) : String("  Ninguna carga bloqueada"));
}
