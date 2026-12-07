#include <string>
#include <ctype.h>
#include <errno.h>
#include <stdlib.h>


#include "userInterface.h"
#include <ADCData.h>
#include "modulos/queueCom/queueCom.h"
#include <modulos/calibration_manager/calibrationManager.h>
#include <modulos/carga_electronica/carga_electronica.h>
#include <modulos/time/time.h>
#include <modulos/simuladorCurvas/simuladorCurvas.h>
#include <modulos/pid/pid.h>
#include <modulos/estructura_datos/estructura_datos.h>


#define ARRAY_SIZE 3 // Tamaño del arreglo de curvas

#define MAX_DATA_BUFFER 30
#define SEND_DATA true
#define NOT_SEND_DATA false
#define MAX_SENSORS 3   //Cantidad de sensores a imprimir en el menu se sensores analogicos

#define MAX_APP_BUFFER 1024
char app_buffer[MAX_APP_BUFFER];
int app_index = 0;

bool APP_MODE = false;


static MenuNode *menu = nullptr;
char data_buffer[MAX_DATA_BUFFER] ; //Variable para almacenar los datos recibidos
unsigned char buffer_index = 0; //Índice para el buffer de datos
bool aceptandoDatos=false;
bool updateScreen=false;

static int lastMenuId = -1;


// Estado de transferencia de curva por chunks
bool curvaEnProgreso = false;
int curvaIdEnProgreso = -1;
int puntosEsperadosTotal = 0;
int puntosRecibidos = 0;
unsigned long ultimoChunkMillis = 0;

const unsigned long CURVE_CHUNK_TIMEOUT_MS = 10000;
const int MAX_PUNTOS_POR_CHUNK = 10;

TimerHandle_t curveTimeoutTimer;





void moveCursor(int row, int col);
void procesarDatos(String data);
void printSensorData();
void handleAppMode(char c);
bool loadConfiguration();
bool procesarComandoApp(String cmd);
void printSensor(ADCData data);
void  cleanBufferApp();
bool parseStringToPoint(String str, int* curve, float* tiempo, float* value, aproximation_point_type_t *type); // tiempo en segundos, admite decimales

static void onEnterNode(MenuNode* n);
static void onUpdateNode(MenuNode* n);
static bool nodeRequiresInput(int id);

bool parseStringToInts(String str, int *num1, int *num2);
bool parseStringToFloats(String str, int *index, float *num1, float *num2, float *num3);
void printSavedCurves();
void printSensorInfo();
void refrescarMenuActual();
static float filterCurrentS4(float newSample);
static bool  parametroManualEsDuty(int index);
static String descripcionParametroManual(int index);
// --- Transferencia de curvas por chunks (CURVE / CURVEC) ---

// Callback del timer de timeout (10s sin recibir el siguiente chunk)
void curveTimeoutCallback(TimerHandle_t xTimer);

// Aborta la transferencia en curso: detiene el timer, borra la curva parcial
// y notifica el error por serial. motivo se incluye en el mensaje ERROR,ABORT,<motivo>
void abortarTransferenciaCurva(const char* motivo);

// Limpia el estado de transferencia tras una finalización exitosa
// (NO borra la curva, solo detiene el timer y resetea las variables de estado)
void resetEstadoTransferencia();

// Parsea una lista de puntos "t,v,tipo;t,v,tipo;..." y los agrega a la curva curveId.
// Retorna: cantidad de puntos agregados (>=0), -1 si hay error de formato
// o se excede maxPuntos, -2 si falla addPointToCurve (error estructural)
int parsearYAgregarPuntos(String puntos, int curveId, int maxPuntos);

// Procesa el primer chunk: "CURVE,<id>,<total>,<puntos...>,<checksum>"
// Crea la curva, valida checksum/formato, carga los primeros puntos
// e inicia el timer de timeout
bool procesarChunkInicial(String cmd);

// Procesa chunks de continuación: "CURVEC,<id>,<puntos...>,<checksum>"
// Valida checksum/id/formato, agrega los puntos restantes
// y resetea el timer de timeout
bool procesarChunkContinuacion(String cmd);

// Parsea hasta maxArgs enteros separados por coma ("a,b,c") en out[].
// Usa strtol con control de errno para detectar overflow (sscanf("%d") tiene
// comportamiento indefinido si el numero no entra en int). Rechaza campos vacios,
// caracteres no numericos y argumentos de mas. Los valores de out[] que no se
// reciben quedan sin modificar (sirve para valores por defecto).
// Retorna la cantidad de enteros leidos, o -1 ante error de formato/rango.
static int parsearEnterosCSV(const char* str, long* out, int maxArgs)
{
    if (str == NULL || out == NULL || maxArgs <= 0) return -1;
    const char* p = str;
    int n = 0;
    while (true) {
        while (*p == ' ') p++;
        if (n >= maxArgs) return -1;                 // argumentos de mas
        char* end = NULL;
        errno = 0;
        long v = strtol(p, &end, 10);
        if (end == p) return -1;                     // campo vacio o no numerico
        if (errno == ERANGE) return -1;              // overflow de long
        out[n++] = v;
        p = end;
        while (*p == ' ') p++;
        if (*p == '\0' || *p == '\r' || *p == '\n') return n;
        if (*p != ',') return -1;                    // caracter inesperado
        p++;
    }
}

void userInterfaceInit(){
    serialComInit();
    clearScreen();//Borra mensajes del ESP32 al iniciar el programa
    menu=menuInit();
    if(menu){
        writeSerialComln(String("Menu inicializado"));
    }else{
        writeSerialComln(String("Menu no inicializado"));
    }
    if(loadConfiguration()){
        writeSerialComln(String("Configuracion cargada correctamente"));
    } else{
        writeSerialComln(String("Error al cargar la configuracion"));
    }

    // CORRECCIÓN CRÍTICA: NO inicializar simuladorCurvas aquí
    // Ya se inicializa en CargaElectronicaInit() y causar heap corruption
    // simuladorCurvasInit(ARRAY_SIZE); // DESHABILITADO - CAUSABA HEAP CORRUPTION

    //Timer de timeout para cuando se estan enviandos curvas desde la APP
    curveTimeoutTimer = xTimerCreate(
    "CurveTimeout",                  // nombre (debug)
    pdMS_TO_TICKS(10000),            // periodo: 10 segundos
    pdFALSE,                         // pdFALSE = one-shot (no se repite)
    NULL,                            // parametro extra (no usamos)
    curveTimeoutCallback             // funcion a ejecutar
);
}



void userInterfaceUpdate() {
  
    //Variables para contar cuanto tiempo tengo disponible para procesar datos de la terminal
    //Con esto evito que si llegan muchos datos de golpe se bloquee la tarea y salte el WTD
    TickType_t inicio = xTaskGetTickCount();
    const TickType_t timeout = pdMS_TO_TICKS(30);//Luego de 30ms salgo del while para ceder CPU a otras tareas

    if (menu == nullptr) return;

    char charReceived;
    while ((charReceived = readSerialChar()) != '\0') {

        if (charReceived == '@') {
            if (curvaEnProgreso) abortarTransferenciaCurva("CANCELADO_POR_USUARIO");
            APP_MODE = true;
            app_index = 0;
            memset(app_buffer, 0, sizeof(app_buffer));
            while(Serial.available()) Serial.read();
            writeSerialComlnAPP("APP_MODE_ON");
            continue;   // <- antes era return, ahora seguimos vaciando el while
        }

        if (charReceived == '#') {
            if (curvaEnProgreso) abortarTransferenciaCurva("CANCELADO_POR_USUARIO");
            APP_MODE = false;
            writeSerialComlnAPP("APP_MODE_OFF");
            cleanBufferApp();
            clearScreen();
            printNode(menu);
            onEnterNode(menu);
            continue;
        }

        if (APP_MODE) {
            handleAppMode(charReceived);
            continue;
        }

        if (charReceived == GO_BACK || charReceived == '<') {
            charReceived = GO_BACK;
            menuUpdate(charReceived, &menu);
            if (lastMenuId != menu->id) clearScreenAndHistory();  // menu distinto
            else clearScreen();                                    // mismo menu (ESC en raiz)
            printNode(menu);
            onEnterNode(menu);
            lastMenuId = menu->id;
            aceptandoDatos = nodeRequiresInput(menu->id);
            continue;
        }
        if (charReceived == '\r') {
            continue;
        }
        //Con este if manejo el backspace y el delete, para borrar caracteres del buffer de datos
        if (charReceived == '\b' || charReceived == 127) {
            if (aceptandoDatos && buffer_index > 0) {
                buffer_index--;
                data_buffer[buffer_index] = '\0';
                writeSerialCom("\b \b");
            }
            continue;
        }

        if (charReceived == '\n') {
            if (aceptandoDatos && buffer_index > 0) {
                data_buffer[buffer_index] = '\0';
                procesarDatos(data_buffer);
                memset(data_buffer, 0, sizeof(data_buffer));
                buffer_index = 0;
                aceptandoDatos = nodeRequiresInput(menu->id);
            }
            continue;
        }

        if (!aceptandoDatos) {
            menuUpdate(charReceived, &menu);
            if (lastMenuId != menu->id) {
                clearScreenAndHistory();  // menu distinto: borra tambien el historial
                printNode(menu);
                onEnterNode(menu);
                lastMenuId = menu->id;
            }
            aceptandoDatos = nodeRequiresInput(menu->id);

        } else {
            if (buffer_index < MAX_DATA_BUFFER - 1) {
                if (isdigit(charReceived) || isalpha(charReceived) ||
                    charReceived == ',' || charReceived == '.' ||
                    charReceived == '-' || isspace(charReceived)) {
                    data_buffer[buffer_index++] = charReceived;
                    writeSerialCom(String(charReceived)); // loopback
                }
            }
        }
        
        //Si procese muchos datos y se acerca al timeout, salgo del while para ceder CPU a otras tareas
        //if ((xTaskGetTickCount() - inicio) >= timeout) break;
        break;
    }

    // Se ejecuta siempre, una vez por llamada, haya o no habido datos
    onUpdateNode(menu);
}
bool loadConfiguration() {

    char mode = 0;

    // Intentar leer el valor desde NVS
    if (!readValueNVS("mode", &mode)) {
        // No existe la clave o error → estado por defecto
        changeMode(NOT_SEND_DATA);
        writeSerialComln("Modo SEND DATA desactivado (valor por defecto)");
        return false;   // falló la carga desde NVS
    }

    // Interpretar el valor leído
    if (mode == SEND_DATA) {
        changeMode(SEND_DATA);
        writeSerialComln("Modo SEND DATA activado");
    } else {
        changeMode(NOT_SEND_DATA);
        writeSerialComln("Modo SEND DATA desactivado");
    }

    return true;    // carga exitosa
}







static bool procesarEntradaTension(const String& data, bool relativa) {
    int esperando = calibracionTensionEsperando();
    if (esperando >= 0) {
        float valor;
        if (sscanf(data.c_str(), "%f", &valor) == 1) {
            calibracionTensionRecibirValor(esperando, valor);
        } else {
            writeSerialComln("Formato invalido. Ingresa la tension en V, -1 para saltear el punto o -2 para abortar");
        }
        return true;
    }
    if (data.length() > 2 && (data[0] == 'v' || data[0] == 'V') && data[1] == ',') {
        int s, p, seg;
        if (sscanf(data.c_str() + 2, "%d,%d,%d", &s, &p, &seg) != 3) {
            writeSerialComln("Formato invalido. Use: v,<sensor>,<puntos>,<seg_por_punto> (ej: v,4,6,10)");
            return true;
        }
        if (carga5BloqueaCanal(s)) return true;
        bool ok = relativa ? calibracionTensionRelativaInit(s, p, seg)
                           : calibracionTensionAbsolutaInit(s, p, seg);
        if (!ok) writeSerialComln("Error al iniciar la calibracion de tension. Revisa sensor, puntos y seg/punto (1-60)");
        return true;
    }
    return false;
}

void procesarDatos(String data) {
        

    if(data.isEmpty()){
        return;
    }
    if (data.isEmpty() || menu == nullptr) { // Mejor forma de validar String vacío
        return;
    }
    

    if(menu->id==1){
        writeSerialComln(String("Datos de sensores"));
        printSensorData();
    }
    

    if (menu->id == 3) {
        setSSID(data); // Cambiar el SSID
        writeSerialComln(String("SSID cambiado a: ") + data);
    }
    if (menu->id == 4) {
        setPassWord(data); // Cambiar el PASSWORD
        writeSerialComln(String("SSID cambiado a *** "));
    }
    if (menu->id == 7) {
        if (data.equalsIgnoreCase("y")) { // Comparación más eficiente
            changeMode(SEND_DATA); // Cambiar el modo a SEND_DATA
            saveValueNVS("mode", SEND_DATA); // Guardar el modo en NVS
            refrescarMenuActual();
            writeSerialComln(String("Modo SEND DATA activado"));
        }
        
        if (data.equalsIgnoreCase("n")) { 
            changeMode(NOT_SEND_DATA); 
            saveValueNVS("mode", NOT_SEND_DATA); 
            refrescarMenuActual();
            writeSerialComln(String("Modo SEND DATA desactivado"));
        }

    }
    

    if (menu->id == 8) {

        int index = -1;
        float current = -1.0f;

        // Parsear "index,corriente"
        if (sscanf(data.c_str(), "%d,%f", &index, &current) == 2) {

            // Validaciones
            if (index != CARGA_VIRTUAL_PARALELO &&
                (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS-1)) {
                writeSerialComln("Indice de carga invalido");
                return;
            }
            if (carga5BloqueaCanal(index)) return;
            if (index == CARGA_VIRTUAL_PARALELO && !carga5Activa()) {
                writeSerialComln("CARGA5: no esta activa. Activela desde Configuracion manual -> 5");
                return;
            }

            if (getCurveMode(index) == ON_t) {
                writeSerialComln(
                    String("Error: La carga ") + String(index) +
                    " esta en modo Curva. No se puede modificar manualmente."
                );
                return;
            }

            const bool esDuty = parametroManualEsDuty(index);
            if (esDuty) {
                if (current < -1.0f || (current > -1.0f && current < 0.0f) || current > 100.0f) {
                    writeSerialComln("Duty invalido (-1 o 0..100 %). PID OFF: el valor es duty directo en %");
                    return;
                }
            } else {
                float imax_mA = (index == CARGA_VIRTUAL_PARALELO) ? carga5GetMaxRef_mA() : 6000.0f;
                if (current < -1.0f || (current > -1.0f && current > imax_mA)) {
                    writeSerialComln(String("Corriente invalida (-1 o 0..") + String(imax_mA, 0) + String(" mA)"));
                    return;
                }
            }

            // OK
            if(setCurrentReference_mA(current, index)){
                refrescarMenuActual();

                getCurrentReference_mA(index); // Para imprimir el valor actualizado en consola
                if (current < 0.0f) {
                    writeSerialComln(String("Carga ") + String(index) + String(" -> APAGADA (-1)"));
                } else if (esDuty) {
                    float maxDC = PWMGetMaxDC(index);
                    writeSerialComln(
                        String("PID OFF - Duty directo cambiado: Carga ") + String(index) +
                        String(" -> ") + String(current, 2) + String(" %")
                    );
                    if (current > maxDC) {
                        writeSerialComln(String("Aviso: se recorta al duty maximo efectivo de ") +
                                         String(maxDC, 2) + String(" %"));
                    }
                } else {
                    writeSerialComln(
                        String("Referencia cambiada: ") + descripcionParametroManual(index) +
                        String(" -> ") + String(current)
                    );
                }
            } else {
                writeSerialComln("Error al cambiar la corriente de referencia");
            }


        } else {
            writeSerialComln(
                "Formato invalido. Use: <indice>,<valor>  (duty % si PID OFF, mA si PID ON)"
            );
        }
    }
    
    if (menu->id == 9) {

        int index = -1;
        int frequency = 0;

        // Formato esperado: index,frecuencia
        if (sscanf(data.c_str(), "%d,%d", &index, &frequency) != 2) {
            writeSerialComln("Error: formato invalido. Use index,frecuencia");
            return;
        }
        if (carga5BloqueaCanal(index)) return;
        // Validar frecuencia
        if (frequency <= 0) {
            writeSerialComln("Error: la frecuencia debe ser mayor que 0");
            return;
        }

        // Aplicar cambio
        if (PWMSetFrequency(frequency,index)) {
            refrescarMenuActual();
            writeSerialComln(
                String("PWM ") + index +
                String(" -> Frecuencia cambiada a: ") +
                String(frequency) + " Hz"
            );
        } else {
            writeSerialComln("Error al configurar la frecuencia PWM");
        }
    }
    

    if (menu->id == 10) {

        int index = -1;
        float duty = -1.0f;

        // Espera formato: index,valor
        if (sscanf(data.c_str(), "%d,%f", &index, &duty) != 2) {
            writeSerialComln("Error: formato invalido. Use index,duty (ej: 0,75.5)");
            return;
        }
        if (carga5BloqueaCanal(index)) return;

        // Validar duty
        if (duty < 0.0f || duty > 100.0f) {
            writeSerialComln("Error: duty invalido (0..100%)");
            return;
        }

        // Aplicar
        if (PWMSetMaxDC( duty,index)) {
            float maxDC = PWMGetMaxDC(index); // Para imprimir el valor actualizado en consola
            refrescarMenuActual();
            writeSerialComln(
                String("Curva ") + String(index) +
                String(" -> Max duty cycle: ") + String(maxDC) + "%"
            );
        } else {
            writeSerialComln("Error al configurar max duty cycle");
        }
    }

    



    
    if(menu->id ==17){



    }

    
    if(menu->id==18){

        int num1;
        writeSerialComln(String("Creando curva para el pin: ") + data);
        if(sscanf(data.c_str(), "%d", &num1) == 1){
            int id =createCurve(num1);
            if(id>0){
                writeSerialComln(String("Curva creada con id: ") + String(id) );
            }else{
                writeSerialComln(String("Error al crear la curva en el pin: ") + String(num1) );

            }
        }else{
            writeSerialComln(String("Error: Formato inválido. Introduze numero de pin"));
        }

    }

if(menu->id == 19) {
    // Debug: imprimir el string raw caracter por caracter

    int curveId;
    float Imin, Imax, Vmin, Vmax, Pmin, Pmax;
    
    int parsed = sscanf(data.c_str(), "%d,%f,%f,%f,%f,%f,%f", 
                        &curveId, &Imin, &Imax, &Vmin, &Vmax, &Pmin, &Pmax);

    writeSerialComln(String("Parsed: ") + String(parsed));
    writeSerialComln(String("CurveId=") + String(curveId) + 
                     String(" Imin=") + String(Imin) + 
                     String(" Imax=") + String(Imax) +
                     String(" Vmin=") + String(Vmin) + 
                     String(" Vmax=") + String(Vmax) +
                     String(" Pmin=") + String(Pmin) + 
                     String(" Pmax=") + String(Pmax));

    if(parsed == 7) {
        if(!setLimits(curveId, Imin, Imax, Vmin, Vmax, Pmin, Pmax)) {
            writeSerialComln(String("Error al setear limites en curva: ") + String(curveId));
        }else{

            refrescarMenuActual();
            writeSerialComln(String("Limites seteados en curva: ") + String(curveId) + 
                           String(" Imin=") + String(Imin) + 
                           String(" Imax=") + String(Imax) +
                           String(" Vmin=") + String(Vmin) + 
                           String(" Vmax=") + String(Vmax) +
                           String(" Pmin=") + String(Pmin) + 
                           String(" Pmax=") + String(Pmax));
        }
    } else {
        writeSerialComln(String("Error: Formato invalido. Introduzca: CurveId,Imin,Imax,Vmin,Vmax,Pmin,Pmax"));
        writeSerialComln(String("Ejemplo: 1,-1,10.0,-1,30.0,-1,100.0 (-1 para ignorar un limite)"));
    }
}

    if(menu->id ==20){
        int curve;
        float tiempo;   // segundos, admite decimales
        float value;
        aproximation_point_type_t type=STEP; //Por defecto es STEP
        if (parseStringToPoint(data.c_str(), &curve, &tiempo, &value,&type)) {
            if (addPointToCurve(curve, tiempo, value,type) == 0) {
                refrescarMenuActual();
                writeSerialComln(String("Punto agregado a la curva ") + String(curve) + String(": [Tiempo: ") + String(tiempo, 2) + String(", Valor: ") + String(value) + String(", Tipo: ") + (type == LINEAR ? "LINEAR" : (type == STEP ? "STEP" : "S_CURVE")) + String("]"));
            }
        } else {
            writeSerialComln(String("Formato inválido. Use [curve,tiempo,value]"));
        }
    }
    


    if(menu->id ==15){
        int curveId = data.toInt();
        writeSerialComln(String("Curvas actuales:"));
        printCargaElectronica();
    }

    if(menu->id == 16){

        // Formato: ID,pin[,repeticiones]  (sin tercer argumento -> 1 repeticion)
        long args[3] = {-1, -1, 1};
        int n = parsearEnterosCSV(data.c_str(), args, 3);
        if (n < 2) {
            writeSerialComln("Error: formato esperado ID,pin[,repeticiones] (enteros)");
            return;
        }
        long curveId = args[0], pin = args[1], repeticiones = args[2];
        if (curveId < 0 || curveId > 255 || pin < 0 || pin > 255) {
            writeSerialComln("Error: ID o pin fuera de rango");
            return;
        }
        if(asociarCurvaAPin((int)curveId,(int)pin,repeticiones)==true){
            writeSerialComln(String("Curva ") + String(curveId) + String(" asociada al pin: ") + String(pin) +
                             String(" (") + String(repeticiones) + String(" repeticion/es)"));
        }else{
            writeSerialComln(String("No se pudo ascociar la curva ") + String(curveId) + String(" al pin: ") + String(pin));
        }
        

    }
    if (menu->id == 21) {

        int index = -1;
        if (sscanf(data.c_str(), "%d", &index) != 1) {
            writeSerialComln("Error: debe ingresar un numero de curva");
            return;
        }
        if (carga5BloqueaCanal(index)) return;
        if (index == CARGA_VIRTUAL_PARALELO && !carga5Activa()) {
            writeSerialComln("CARGA5: no esta activa. Activela desde Configuracion manual -> 5");
            return;
        }
        // Toggle
        if(getCurveMode(index)==ON_t){
            PWMSetCurveMode(OFF_t, index);
        }else{
            PWMSetCurveMode(ON_t, index);
        }
        refrescarMenuActual();
        writeSerialComln(String("Modo de curva para indice ") + String(index) + String(" cambiado a ") + (getCurveMode(index) == ON_t ? "ON" : "OFF"));
    }

    if(menu->id ==22){
        int curveId = data.toInt();
        saveCurveNVS(("curve" + String(curveId)).c_str(), curveId);

    }
    if(menu->id ==23){
        int curveId = data.toInt();

        loadCurveNVS(("curve" + String(curveId)).c_str());

    }

    if(menu->id == 25){
        // Formato esperado: "DD/MM/AAAA HH:MM"
        int day, month, year, hour, minute;
        if (sscanf(data.c_str(), "%d/%d/%d %d:%d", &day, &month, &year, &hour, &minute) == 5) {
            if (setDateTime(day, month, year, hour, minute)) {
                refrescarMenuActual();
                writeSerialComln(String("Fecha y hora actualizadas a: ") + data);
            } else {
                writeSerialComln(String("Error: Fecha u hora inválida."));
            }
        } else {
            writeSerialComln(String("Error: Formato inválido. Use DD/MM/AAAA HH:MM"));
        }
    }
    if (menu->id == 30) {

        int index = -1;
        char modeStr[8];   // suficiente para "PID" o "NONE"


        if (sscanf(data.c_str(), "%d,%7s", &index, modeStr) != 2) {
            writeSerialComln("Error: formato invalido. Use index,PID o index,NONE");
            return;
        }
        if (carga5BloqueaCanal(index)) return;
        // Interpretar modo
        if (strcasecmp(modeStr, "PID") == 0) {
            if(setControlMode(PID,index)==false){
                writeSerialComln(String("Error al cambiar el modo de control. Index invalido: ") + String(index));
                return;
            }
            refrescarMenuActual();
            writeSerialComln(String("Curva ") + index + " -> Modo de control PID");
            writeSerialComln(descripcionParametroManual(index));
        }
        else if (strcasecmp(modeStr, "NONE") == 0) {
            if(setControlMode(NONE,index)==false){
                writeSerialComln(String("Error al cambiar el modo de control. Index invalido: ") + String(index));
                return;
            }
            refrescarMenuActual();
            writeSerialComln(String("Curva ") + index + " -> Modo de control NONE");
            writeSerialComln(descripcionParametroManual(index));
        }else {
            writeSerialComln("Error: modo invalido ( < index > , < PID / NONE> )");
        }
    }

    if(menu->id ==28){
        
        int curveId = data.toInt();
        writeSerialComln("Eliminando curva"+String(curveId));
        if(deleteCurve(curveId)==true){
            writeSerialComln(String("Curva ") + String(curveId) + String(" eliminada correctamente"));
        }else{
            writeSerialComln(String("Error al eliminar la curva ") + String(curveId));
        }
    }
    if(menu->id ==29){
        int curveId = data.toInt();
        if(( deleteCurveNVS(("curve" + String(curveId)).c_str()))){
            writeSerialComln(String("Curva ") + String(curveId) + String(" eliminada correctamente de la flash"));
        }else{
            writeSerialComln(String("Error al eliminar la curva de la flash") + String(curveId));
        }
    }
    if (menu->id == 31) {

        int index = -1;

        // Verificar que data sea un número entero > 0
        if (sscanf(data.c_str(), "%d", &index) == 1 && index > 0) {
            if (carga5BloqueaCanal(index)) return;

            if(resetPID(index)!=true){
                writeSerialComln(
                    String("Error al resetear el PID. Index invalido: ") + String(index)
                );
                return;
            }
            refrescarMenuActual();
            writeSerialComln(
                String("PID reseteado correctamente. Index: ") + String(index)
            );

        } else {
            writeSerialComln(
                "Valor invalido. Ingrese un numero mayor a 0"
            );
        }
    }

    if(menu->id == 32){
        int index = -1;
        float kp, ki, kd;
        if (parseStringToFloats(data,&index, &kp, &ki, &kd)) {
            if (carga5BloqueaCanal(index)) return;
            if(index < 0){
                writeSerialComln("Index inválido. Debe ser mayor o igual a 0.");
                return;
            }
            if(kp < 0 || ki < 0 || kd < 0){
                writeSerialComln("Parámetros PID inválidos. Kp, Ki y Kd deben ser mayores o iguales a 0.");
                return;
            }
            setPIDParams(index,kp, ki, kd);
            refrescarMenuActual();
            writeSerialComln("Parámetros PID actualizados:");
            writeSerialComln(String("Index: ") + String(index));
            writeSerialComln(String("Kp: ") + String(kp, 3));
            writeSerialComln(String("Ki: ") + String(ki, 3));
            writeSerialComln(String("Kd: ") + String(kd, 3));
        } else {
            writeSerialComln("Formato inválido. Use: Kp,Ki,Kd (ejemplo: 1.5,0.2,0.1)");
        }
    }
    if(menu->id ==33){
            if(getWiFiStatus()==true){
                writeSerialComln(String("Estado de WiFi: Conectado"));
            }else{
                writeSerialComln(String("Estado de WiFi: Desconectado"));
            }
        
    }

    if (menu->id == 34) {
        int index = -1;
        int value = -1;

        if (sscanf(data.c_str(), "%d,%d", &index, &value) != 2) {
            writeSerialComln("Error: formato invalido. Use <index>,<0/1>");
            return;
        }
        if (carga5BloqueaCanal(index)) return;

        if (value != 0 && value != 1) {
            writeSerialComln("Error: valor invalido. Use 0 (deshabilitar) o 1 (habilitar)");
            return;
        }

        if (!setFeedforwardEnabled((bool)value, index)) {
            writeSerialComln(String("Error al modificar feedforward. Index invalido: ") + String(index));
            return;
        }

        bool enabled = false;
        getFeedforwardEnabled(&enabled, index);
        refrescarMenuActual();
        writeSerialComln(
            String("Curva ") + String(index) +
            String(": Feedforward ") +
            (enabled ? "HABILITADO" : "DESHABILITADO")
        );
        writeSerialComln(descripcionParametroManual(index));
    }

    if (menu->id == 35) {
        int index;
        char mode;
        if (sscanf(data.c_str(), "%d,%c", &index, &mode) == 2) {
            if (carga5BloqueaCanal(index)) return;
            mode = tolower(mode);
            if(setPIDMode(index, mode)) {
                refrescarMenuActual();
                writeSerialComln(String("Modo PID para pin ") + String(index) + String(" cambiado a ") + mode);
            } else {
                writeSerialComln(String("Error al cambiar el modo PID. Index invalido: ") + String(index));
            }
        } else {
            writeSerialComln("Formato invalido. Use: <index>,<letra> (ej: <3,c>, <3,v> o <3,p>)");
        }
    }

    if (menu->id == 37) {
        // Ver identificacion guardada en NVS de un canal
        int pin = -1;
        if (sscanf(data.c_str(), "%d", &pin) != 1) {
            writeSerialComln("Error: formato esperado: <pin>");
            return;
        }
        cargarEImprimirIdentificacionNVS(pin);
    }

    if (menu->id == 38) {
        // Iniciar identificacion: pin,numPuntos,tiempo_por_punto_s
        int pin = -1, numPuntos = -1, tiempo = -1;
        if (sscanf(data.c_str(), "%d,%d,%d", &pin, &numPuntos, &tiempo) != 3) {
            writeSerialComln("Error: formato esperado: <pin>,<numPuntos>,<tiempo_por_punto_s>");
            return;
        }
        if (carga5BloqueaCanal(pin)) return;
        if (identificacionInit(pin, numPuntos, tiempo)) {
            writeSerialComln(String("Identificacion iniciada en canal ") + String(pin));
        } else {
            writeSerialComln(String("Error al iniciar identificacion en canal ") + String(pin));
        }
    }
    if(menu->id == 45){
        int pin = -1;
        if (sscanf(data.c_str(), "%d", &pin) != 1) {
            writeSerialComln("Error: formato esperado: <pin>");
            return;
        }
        if(pin < 0 || pin >= NUMBER_OF_SENSORS){
            writeSerialComln(String("Error: pin invalido. Use 0-") + String(NUMBER_OF_SENSORS - 1));
            return;
        }
        if (carga5BloqueaCanal(pin)) return;
        if(borrarIdentificacionNVS(pin)){
            writeSerialComln(String("Identificacion del canal ") + String(pin) + String(" borrada correctamente"));
        }else{
            writeSerialComln(String("Error al borrar la identificacion del canal ") + String(pin));
        }
    }


    if (menu->id == 40) {
        bool esperandoAlguno = false;
        for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
            if (getCalibEstado(i) == CALIB_ESPERANDO_USUARIO) {
                float valorReal;
                if (sscanf(data.c_str(), "%f", &valorReal) == 1) {
                    calibracionRecibirValorReal(i, valorReal);
                } else {
                    writeSerialComln("Formato invalido. Ingresa el valor en mA (ej: 487.3)");
                }
                esperandoAlguno = true;
                break;
            }
        }

        if (!esperandoAlguno) {
            if (procesarEntradaTension(data, false)) return;
            int sensor, numPuntos, segundosPorPunto;
            if (sscanf(data.c_str(), "%d,%d,%d", &sensor, &numPuntos, &segundosPorPunto) == 3) {
                if (carga5BloqueaCanal(sensor)) return;
                if (!calibracionAbsolutaInit(sensor, numPuntos, segundosPorPunto)) {
                
                    writeSerialComln(String("Error al iniciar calibracion. Verifica: sensor(0-") +
                                    String(NUMBER_OF_SENSORS - 1) + String("), puntos(2-") +
                                    String(CALIB_MAX_POINTS) + String("), seg/punto(1-60)"));
                }else{
                    refrescarMenuActual();
                }
            } else {
                writeSerialComln("Formato invalido. Use: <sensor>,<puntos>,<seg_por_punto> (ej: 0,6,10)");
            }
        }
    }


    if (menu->id == 41) {
        if (procesarEntradaTension(data, true)) return;
        int sensorRef, numPuntos, segundosPorPunto;
        if (sscanf(data.c_str(), "%d,%d,%d", &sensorRef, &numPuntos, &segundosPorPunto) == 3) {
            if (carga5BloqueaCanal(sensorRef)) return;
            if (!calibracionRelativaInit(sensorRef, numPuntos, segundosPorPunto)) {
                writeSerialComln(String("Error al iniciar calibracion relativa. Verifica:"));
                writeSerialComln(String("  sensor = INA219 de referencia (0-3); se corrige el 4"));
                writeSerialComln(String("  puntos(2-")       + String(CALIB_MAX_POINTS)       + String(")"));
                writeSerialComln(String("  seg/punto(1-60)"));
            } else {
                refrescarMenuActual();
            }
        } else {
            writeSerialComln("Formato invalido. Use: <sensor>,<puntos>,<seg_por_punto>");
            writeSerialComln("Ejemplo: 1,6,10  (sensor 4 vs ref INA219 1, 6 puntos, 10seg c/u)");
        }
    }
if (menu->id == 43) {
    int sensor;
    char tipoStr[8];
    if (sscanf(data.c_str(), "%d,%7s", &sensor, tipoStr) == 2) {
        for (char* p = tipoStr; *p; ++p) *p = tolower(*p);
        if (sensor < 0 || sensor >= NUMBER_OF_SENSORS) {
            writeSerialComln(String("Sensor invalido. Use 0-") + String(NUMBER_OF_SENSORS - 1));
            return;
        }
        if (carga5BloqueaCanal(sensor)) return;
        if (strcmp(tipoStr, "a") == 0) {
            bool nuevo = !getAbsoluteCalibFlag(sensor);
            setAbsoluteCalibFlag(sensor, nuevo);
            if (!persistirFlagAbsoluta(sensor)) writeSerialComln("Flag NO persistido (sin tabla o error NVS)");
            writeSerialComln(String("Calibracion absoluta sensor ") + String(sensor) +
                            String(nuevo ? ": ACTIVADA" : ": DESACTIVADA"));
        } else if (strcmp(tipoStr, "r") == 0) {
            if (sensor != NUMBER_OF_SENSORS - 1) {
                writeSerialComln("Los INA219 (0-3) son la referencia: la relativa solo existe en el sensor 4 (use 4,r)");
                return;
            }
            bool nuevo = !getRelativeCalibFlag(sensor);
            if (!setRelativeCalibFlag(sensor, nuevo)) {
                writeSerialComln(String("El sensor ") + String(sensor) + String(" no tiene tabla relativa de corriente"));
                return;
            }
            if (!persistirFlagRelativa(sensor)) writeSerialComln("Flag NO persistido (error NVS)");
            writeSerialComln(String("Relativa de corriente sensor ") + String(sensor) +
                            String(nuevo ? ": ACTIVADA" : ": DESACTIVADA"));
            refrescarMenuActual();
        } else if (strcmp(tipoStr, "va") == 0) {
            bool nuevo = !getAbsoluteTensionFlag(sensor);
            setAbsoluteTensionFlag(sensor, nuevo);
            if (!persistirFlagTensionAbsoluta(sensor)) writeSerialComln("Flag NO persistido");
            writeSerialComln(String("Tension absoluta sensor ") + String(sensor) +
                            String(nuevo ? ": ACTIVADA" : ": DESACTIVADA"));
        } else if (strcmp(tipoStr, "vr") == 0) {
            if (sensor != NUMBER_OF_SENSORS - 1) {
                writeSerialComln("Los INA219 (0-3) son la referencia: la relativa solo existe en el sensor 4 (use 4,vr)");
                return;
            }
            bool nuevo = !getRelativeTensionFlag(sensor);
            if (!setRelativeTensionFlag(sensor, nuevo)) {
                writeSerialComln(String("El sensor ") + String(sensor) + String(" no tiene tabla relativa de tension"));
                return;
            }
            if (!persistirFlagTensionRelativa(sensor)) writeSerialComln("Flag NO persistido (error NVS)");
            writeSerialComln(String("Relativa de tension sensor ") + String(sensor) +
                            String(nuevo ? ": ACTIVADA" : ": DESACTIVADA"));
        } else {
            writeSerialComln("Tipo invalido. Use a, r (corriente) o va, vr (tension)");
        }
    } else {
        writeSerialComln("Formato invalido. Use: <sensor>,<tipo> (ej: 0,a | 4,a | 4,r | 4,va | 4,vr)");
    }
}

if(menu->id==44){

        int index, state;
        if (sscanf(data.c_str(), "%d,%d", &index, &state) != 2){
            writeSerialComln("Error: formato invalido. Use <index>,<0/1>");
            return;
        }
        if (index < 0 || index >= NUMBER_OF_SENSORS) {
            writeSerialComln(String("Sensor invalido. Use 0-") + String(NUMBER_OF_SENSORS - 1));
            return;
        }
        if (carga5BloqueaCanal(index)) return;


        setSensorState((uint8_t)index, state != 0);
        refrescarMenuActual();

        writeSerialComln(
            String("\n\rSensor") + String(index) +
            
            (state ? "HABILITADO" : "DESHABILITADO")
        );
        
}

    if (menu->id == 47) {
        // Reset de protecciones: <sensor 0..N-1> o -1 (todas). Se aplica en la tarea de control.
        int sensor = -2;
        if (sscanf(data.c_str(), "%d", &sensor) != 1 ||
            !(sensor == PROT_RESET_TODOS || (sensor >= 0 && sensor < NUMBER_OF_SENSORS))) {
            writeSerialComln(String("Formato invalido. Use 0-") + String(NUMBER_OF_SENSORS - 1) + String(" o -1 (todas)"));
            return;
        }
        if (!proteccionHayDisparos()) {
            writeSerialComln("PROTECCION: no hay protecciones disparadas");
            return;
        }
        if (proteccionSolicitarReset(sensor)) {
            writeSerialComln("PROTECCION: reset solicitado (se aplica en el proximo ciclo de control)");
        }
    }

    if (menu->id == 46) {
        // Carga virtual 5: 1 = activar paralelo 2+3, 0 = desactivar
        int value = -1;
        if (sscanf(data.c_str(), "%d", &value) != 1 || (value != 0 && value != 1)) {
            writeSerialComln("Formato invalido. Use 1 (activar) o 0 (desactivar)");
            return;
        }
        bool ok = (value == 1) ? carga5SolicitarActivacion() : carga5SolicitarDesactivacion();
        if (ok) {
            writeSerialComln(value == 1 ? "CARGA5: activacion solicitada (se aplica en el proximo ciclo de control)"
                                        : "CARGA5: desactivacion solicitada (se aplica en el proximo ciclo de control)");
        }
    }

    












    
}





void printSensor(ADCData data){
    writeSerialComln(String("Pin: ") + String(data.pin));
    writeSerialComln(String("\tBus Voltage: ") + String(data.busVoltage_V) + String(" V"));
    writeSerialComln(String("\tShunt Voltage: ") + String(data.shuntVoltage_mV) + String(" mV"));
    writeSerialComln(String("\tCurrent: ") + String(data.current_mA) + String(" mA"));
    writeSerialComln(String("\tPower: ") + String(data.power_mW) + String(" mW"));
    //writeSerialComln(String("\tTiempo: ") + getFormattedDateTime());
}

bool parseStringToInts(String str, int *num1, int *num2) {

    // Convertir el String de Arduino a un const char* para sscanf
    if (sscanf(str.c_str(), "%d,%d", num1, num2) == 2) {
        return true;  // Se leyeron correctamente ambos números
    }
    return false;     // No se leyeron correctamente
}

bool parseStringToFloats(String str, int *index, float *num1, float *num2, float *num3) {

    // Convertir el String de Arduino a un const char* para sscanf
    if (sscanf(str.c_str(), "%d,%f,%f,%f", index, num1, num2, num3) == 4) {
        return true;  // Se leyeron correctamente los tres números
    }
    return false;     // No se leyeron correctamente
}
    



void printSensorInfo(){

    moveCursor(2,1);
    writeSerialComln(String("Pin: ") );
    writeSerialComln(String("\tBus Voltage: ") + String("    ") + String(" V"));
    writeSerialComln(String("\tShunt Voltage: ") + String("      ") + String(" mV"));
    writeSerialComln(String("\tCurrent: ") + String("      ") + String(" mA"));
    writeSerialComln(String("\tPower: ") + String("      ") + String(" mW"));

}
// ── Filtro de media móvil SOLO para mostrar la corriente del sensor 4 ─────
#define CURRENT_FILTER_SIZE 100
// ─── Interpretacion del parametro manual (menu 8) segun el modo de control ───
// PID OFF (NONE) + feedforward OFF  -> el valor es duty directo en % (2,3 -> 3%)
// PID OFF (NONE) + feedforward ON   -> el valor es corriente (mA), duty por LUT (lazo abierto)
// PID ON                            -> el valor es la referencia del PID (mA / V / mW segun modo)
static bool parametroManualEsDuty(int index) {
    if (index == CARGA_VIRTUAL_PARALELO) return false;   // carga 5 siempre por PID de corriente
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return false;
    if (getModoFuncionamiento(index) != NONE) return false;
    bool ff = false;
    getFeedforwardEnabled(&ff, index);
    return !ff;
}

static String descripcionParametroManual(int index) {
    String pre = String("Carga ") + String(index) + String(": ");
    if (index == CARGA_VIRTUAL_PARALELO)
        return pre + "PID ON  -> el valor ingresado es la REFERENCIA DE CORRIENTE total (mA)";
    if (index < 0 || index >= NUMBER_OF_ELECTRONIC_LOADS) return pre + "indice invalido";
    if (getModoFuncionamiento(index) == NONE) {
        bool ff = false;
        getFeedforwardEnabled(&ff, index);
        if (!ff) return pre + "PID OFF -> el valor ingresado es el DUTY DIRECTO (%)  (ej: " + String(index) + ",3 = 3%)";
        return pre + "PID OFF + FF -> el valor ingresado es CORRIENTE (mA), duty por tabla FF (lazo abierto)";
    }
    switch (getPIDMode(index)) {
        case 'v': return pre + "PID ON  -> el valor ingresado es la REFERENCIA DE TENSION (V)";
        case 'p': return pre + "PID ON  -> el valor ingresado es la REFERENCIA DE POTENCIA (mW)";
        default:  return pre + "PID ON  -> el valor ingresado es la REFERENCIA DE CORRIENTE (mA)";
    }
}

static float currentBuffer_S4[CURRENT_FILTER_SIZE] = {0};
static uint8_t currentBufferIdx_S4 = 0;

static float filterCurrentS4(float newSample) {
    currentBuffer_S4[currentBufferIdx_S4] = newSample;
    currentBufferIdx_S4 = (currentBufferIdx_S4 + 1) % CURRENT_FILTER_SIZE;

    float sum = 0.0f;
    for (int i = 0; i < CURRENT_FILTER_SIZE; i++) {
        sum += currentBuffer_S4[i];
    }
    return sum / CURRENT_FILTER_SIZE;
}

void printSensorData() {

    ADCData data[NUMBER_OF_SENSORS];

    if(SEND_DATA == false){
        writeSerialComln("Modo SEND DATA desactivado. No se enviarán datos de sensores.");
        return;
    }
    if (!receiveSensorDataToUserInterface(data)) {
        return;
    }

    const int LINES_PER_SENSOR = 6;

    for (int pin = 0; pin < NUMBER_OF_SENSORS; pin++) {

        ADCData sensor = data[pin];

        // Solo para el pin 4, promediar la corriente antes de mostrarla
        float currentToShow = sensor.current_mA;
        if (pin == 4) {
            currentToShow = filterCurrentS4(sensor.current_mA);
        }

        int baseRow = 2 + pin * LINES_PER_SENSOR;

        moveCursor(baseRow + 0, 1);
        writeSerialCom(String("Pin ") + String(sensor.pin) + "              ");

        moveCursor(baseRow + 1, 8);
        writeSerialCom("Bus Voltage: " + String(sensor.busVoltage_V) + " V     ");

        moveCursor(baseRow + 2, 8);
        writeSerialCom("Shunt Voltage: " + String(sensor.shuntVoltage_mV) + " mV   ");

        moveCursor(baseRow + 3, 8);
        writeSerialCom("Current: " + String(currentToShow) + " mA     ");

        moveCursor(baseRow + 4, 8);
        writeSerialCom("Power: " + String(sensor.power_mW) + " mW     ");
    }
}



bool parseStringToPoint(String str, int *curve, float *tiempo, float *value, aproximation_point_type_t *type) {

    int typeInt = 0;


    if (sscanf(str.c_str(), "%d,%f,%f,%d", curve, tiempo, value, &typeInt) == 4) {
        switch (typeInt) {
            case 0: *type = STEP; break;
            case 1: *type = LINEAR; break;
            case 2: *type = S_CURVE; break;
            default: return false;
        }
        return true;
    }
    return false;
}






static bool nodeRequiresInput(int id) {
    switch (id) {
        case 3:  // Entre SSID
        case 4:  // Entre contraseña
        case 7:  // Activar/desactivar SEND DATA (y/n)
        case 8:  // Duty cycle
        case 9:  // Frecuencia
        case 10: // Max current reference
        case 16: // Asociar curva a pin -> requiere ID,pin[,repeticiones]
        case 18: // Crear curva -> requiere pin
        case 19: // Modificar limites -> requiere CurveId,Imin,Imax,Vmin,Vmax,Pmin,Pmax
        case 20: // Agregar punto [curva,tiempo,valor]
        case 21: // Activar modo 
        case 22: // Guardar curva -> requiere ID
        case 23: // Cargar curva -> requiere ID
        case 25: // Modificar fecha
        case 28: // Eliminar curva de RAM 
        case 29: // Eliminar curva de nvs
        case 30: // Cambiar modo de control (PID/NONE)
        case 31: // Resetear parámetros PID
        case 32: // Modificar parámetros PID
        case 34: //
        case 35: // Cambiar variable a estabilizar (ej: voltaje, corriente)
        case 38: // Iniciar identificación -> requiere pin,numPuntos,tiempo_por_punto_s
        case 40: // Iniciar calibración -> requiere pin,numPuntos,tiempo_por_punto_s
        case 41: // Iniciar calibración relativa -> requiere pin,numPuntos,tiempo_por_punto_s
        case 43: // Activar/desactivar calibración absoluta/relativa -> requiere pin,tipo(a/r)
        case 44: // Seleccionar sensores activos
        case 45: // Borrar identificación de un canal
        case 46: // Carga virtual 5: activar/desactivar paralelo 2+3
        case 47: // Reset de protecciones -> requiere sensor o -1
        return true;
        default:
            return false;
    }
}

static void onEnterNode(MenuNode* n) {
    if (!n) return;

    if (nodeRequiresInput(n->id)) {
        aceptandoDatos = false;
        memset(data_buffer, 0, sizeof(data_buffer));
        buffer_index = 0;
        //sendUartDataln("Nodo requiere entrada. Presiona 'ENTER' para comenzar.");


    } 

    // Acciones inmediatas (sin pedir datos) y automaticas en elupdate
    switch (n->id) {
        case 1:  // Entradas analógicas
            printSensorInfo();
            //updateScreen = true; // ya lo usabas para refrescar periódicamente
            break;
        case 8:
            for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS-1; i++) {

                if (getCurveMode(i) == ON_t) {
                    writeSerialComln(String("Carga ") + String(i) + ": Modo Curva                    ");
                } else {
                    int ch, freq, resolution;
                    getPWMConfig(i, &ch, &freq, &resolution);

                    float dutyPercent = (float)getDutyCycle(i) * 100.0f /
                                        ((1 << resolution) - 1);

                    writeSerialComln(
                        String("Carga ") + String(i) +
                        ": Modo Manual - Duty: " +
                        String(dutyPercent, 2) + "%                    "
                    );
                }
            }
            carga5ImprimirEstado();
        break;
        case 9:  // Frecuencia PWM
            for (char i = 0; i < 2; i++) {
                int ch, f, res;
                if (getPWMConfig(i, &ch, &f, &res)) {
                    writeSerialComln(
                        String("Canal: ") + ch +
                        "  Frecuencia: " + f + " Hz" +
                        "  Resolucion: " + res + " bits"
                    );
                }
                break;

            }

            break;
        case 10:
            for(int i=0;i<getCurveArraySize();i++){
                writeSerialComln(String("Curva ") + String(i) + String(" Valor maximo actual del PWM: ") + String(PWMGetMaxDC(i)) + String(" %"));
            }
            writeSerialComln("Ingrese nuevo valor (0..100) y presione 'ENTER'");
            break;
        case 15: // Ver curvas
            writeSerialComln("Curvas guardadas en RAM");
            printCurves();
            break;
        case 16:
            printCurves();
            break;
        case 19: 
            printAllLimits();
            break;
        case 21: //Imprimir el modo de las curvas
            for(int i=0;i<getCurveArraySize();i++){
                writeSerialComln(String("Curva ") + String(i) + String(": Modo ") + (getCurveMode(i)==ON_t ? "CURVA" : "MANUAL"));
            }
            break;
        case 22:
            writeSerialComln(String("Selecciona la curva a guardar (ID):"));
            printCargaElectronica();
            break;
        case 23: 
            printAllCurvesNvs();
            
            break;
       case 26:
            printPinToCurve();
            break;
        case 30:
            for(int i=0;i<getCurveArraySize();i++){
                writeSerialComln(String("Modo de control actual: ") + (getModoFuncionamiento(i) == PID ? "PID" : "NONE"));
            }
            break;
        case 28:
            printCurves();
            break;
        case 29:
            printAllCurvesNvs();
            break;
        case 31: // Resetear parámetros PID
            {
                for(int i=0;i<2;i++){
                    float kp, ki, kd;
                    getPIDParams(i, &kp, &ki, &kd);
                    writeSerialComln(String("Parámetros PID actuales del index ") + String(i) + String(":"));
                    writeSerialComln(String("Kp: ") + String(kp, 3));
                    writeSerialComln(String("Ki: ") + String(ki, 3));
                    writeSerialComln(String("Kd: ") + String(kd, 3));
                }
            }
            break;
        case 32: // Modificar parámetros PID
            {
                for(int i=0;i<NUMBER_OF_SENSORS;i++){
                    float kp, ki, kd;
                    getPIDParams(i, &kp, &ki, &kd);
                    writeSerialComln(String("Parámetros PID actuales del index ") + String(i) + String(":"));
                    writeSerialComln(String("Kp: ") + String(kp, 3));
                    writeSerialComln(String("Ki: ") + String(ki, 3));
                    writeSerialComln(String("Kd: ") + String(kd, 3));
                }
            }
            break;
        case 33:
        {
            //Intenta realizar una conexion a wifi sin esperar el tiempo de espera
            connectWiFi();
            
        }
        break;

        case 34: // Feedforward
        {
            for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS; i++) {
                bool enabled = false;
                getFeedforwardEnabled(&enabled, i);
                writeSerialComln(
                    String("Curva ") + String(i) +
                    String(": Feedforward ") +
                    (enabled ? "HABILITADO" : "DESHABILITADO")
                );
            }
        }
        break;
        case 35: // Variable a estabilizar
        {
            for(int i=0;i<NUMBER_OF_ELECTRONIC_LOADS;i++){
                char var = getPIDMode(i);
                String varStr;
                switch(var){
                    case 'v': varStr = "Voltaje"; break;
                    case 'i': varStr = "Corriente"; break;
                    case 'p': varStr = "Potencia"; break;
                    default: varStr = "Desconocida"; break;
                }
                writeSerialComln(String("Curva ") + String(i) + String(": Variable estabilizada: ") + varStr);
            }
  
        }
        break;

        case 38: // Identificación
        {

            for(int i=0;i<NUMBER_OF_SENSORS;i++){
                if(isIdentificacionRunning(i)){
                    writeSerialComln(String("Identificación en curso en canal ") + String(i));
                }else{
                    cargarEImprimirIdentificacionNVS(i);
                }
            }
            
        }
        break;
        
        case 40:{
            for(int i=0;i<NUMBER_OF_SENSORS;i++){
                imprimirCalibracionAbsoluta(i);          // corriente (ya estaba)
                imprimirCalibracionTensionAbsoluta(i);   // tension (nuevo)
            }
        }break;
        case 41:{
            for(int i=0;i<NUMBER_OF_SENSORS;i++){
                imprimirCalibracionRelativa(i);          // corriente (ya estaba)
                imprimirCalibracionTensionRelativa(i);   // tension (nuevo)
            }
        }break;
        case 43: {
            writeSerialComln("Estado de calibraciones (I = corriente, V = tension). La relativa corrige al sensor 4");
            for (int i = 0; i < NUMBER_OF_SENSORS; i++) {
                String li = String("Sensor ") + String(i) + String(" | I abs(a): ") +
                            (getAbsoluteCalibFlag(i) ? "ON" : "OFF");
                String lv = String("         | V abs(va): ") +
                            (getAbsoluteTensionFlag(i) ? "ON" : "OFF");
                if (i == NUMBER_OF_SENSORS - 1) {
                    li += String(" | rel(r): ") + (getRelativeCalibFlag(i) ? "ON" : "OFF");
                    lv += String(" | rel(vr): ") + (getRelativeTensionFlag(i) ? "ON" : "OFF");
                } else {
                    li += String(" | rel: REFERENCIA");
                    lv += String(" | rel: REFERENCIA");
                }
                writeSerialComln(li);
                writeSerialComln(lv);
            }
        }

        break;
        case 44: {
            writeSerialComln("Seleccionar sensores activos");
            for(int i=0; i<NUMBER_OF_SENSORS;i++){
                writeSerialComln(String("Sensor ")+String(i)+String(":")+(getSensorState(i) ? "ACTIVADO" : "DESACTIVADO") );
            }
        }break;
        case 46:
            carga5ImprimirEstado();
            break;
        case 47:
            proteccionImprimirEstado();
            break;
        case 45: {
            writeSerialComln("Borrar identificacion de un canal");
            for(int i=0; i<NUMBER_OF_SENSORS;i++){
                writeSerialComln(String("Sensor ")+String(i)+String(":")+(isIdentificacionStoredNVS(i) ? "IDENTIFICACION GUARDADA" : "SIN IDENTIFICACION") );
            }
        }

        



            
        default:
            break;
    }

    // Nodos que requieren datos: activar captura y mostrar prompt
    if (nodeRequiresInput(n->id)) {
        aceptandoDatos = true;
        memset(data_buffer, 0, sizeof(data_buffer));
        buffer_index = 0;

        switch (n->id) {
            case 3:  writeSerialComln("Ingrese SSID y presione 'ENTER' para confirmar"); break;
            case 4:  writeSerialComln("Ingrese PASSWORD y presione 'ENTER'"); break;
            case 7:  writeSerialComln("Para activar/desactivar el modo SEND DATA ingrese y/n y presione 'ENTER'"); break;
            case 8:
                writeSerialComln("Ingrese <indice>,<valor> (-1 para apagar) y presione 'ENTER'. Indice 5 = cargas 2+3 en paralelo");
                writeSerialComln("El significado de <valor> depende del modo de control de cada carga:");
                for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS - 1; i++) {
                    writeSerialComln(String("  ") + descripcionParametroManual(i));
                }
                writeSerialComln(String("  ") + descripcionParametroManual(CARGA_VIRTUAL_PARALELO));
                break;
            case 9:  writeSerialComln("Ingrese frecuencia <0-78125> y presione 'ENTER'"); break;
            case 16: writeSerialComln("Ingrese <ID,pin> o <ID,pin,repeticiones> (repeticiones 1-" + String(CURVE_REPETICIONES_MAX) + ", por defecto 1) y presione 'ENTER'"); break;
            case 18: writeSerialComln("Introduzca el id deseado de la curva y presione 'ENTER'"); break;
            case 19: writeSerialComln("Ingrese los limites en formato: CurveId,Imin,Imax,Vmin,Vmax,Pmin,Pmax y presione 'ENTER'"); break;
            case 20: writeSerialComln("Formato: [curva,tiempo,valor,tipo] (tiempo en segundos, admite decimales: 2.5) y presione 'ENTER'"); break;
            case 21: writeSerialComln("Presione el numero de curva para cambiar de modo CURVA / MANUAL y luego presione 'ENTER'"); break;
            case 22: writeSerialComln("ID de curva a GUARDAR y presione 'ENTER'"); break;
            case 23: writeSerialComln("Ingrese el ID de la curva a CARGAR y presione 'ENTER'");break;
            case 25: writeSerialComln("Ingrese nueva fecha en formato DD/MM/AAAA HH:MM y presione 'ENTER'"); break;
            case 30: writeSerialComln("Ingrese  < index > , < PID / NONE>  y presione 'ENTER'"); break;
            case 28: writeSerialComln("Ingrese el ID de la curva a eliminar y presione 'ENTER'"); break;
            case 29: writeSerialComln("Ingrese el ID de la curva a eliminar de la flash y presione 'ENTER");break;
            case 31: writeSerialComln("Para resetear los parametros del PID presione y-"); break;
            case 32: writeSerialComln("Ingrese parámetros PID en formato index,Kp,Ki,Kd y presione 'ENTER'"); break;
            case 34: writeSerialComln("Ingrese <index>,<0/1> para deshabilitar/habilitar feedforward y presione 'ENTER'"); break;
            case 35: writeSerialComln("Ingrese el numero de curva y la variable a estabilizar (V para voltaje, I para corriente) en formato index,variable y presione 'ENTER'"); break;
            case 38: writeSerialComln("Ingrese <pin>,<numPuntos>,<tiempo_por_punto_s> y presione 'ENTER'"); break;
case 40: writeSerialComln("ABSOLUTA: corrige un sensor contra el valor real medido con el tester.\r\n"
                          "  Corriente: <sensor>,<puntos>,<seg>     (ej: 4,6,10)\r\n"
                          "  Tension:   v,<sensor>,<puntos>,<seg>   (ej: v,4,6,10)\r\n"
                          "En tension, por cada punto ajuste la fuente y escriba la tension real en V.\r\n"
                          "  -1 = saltear el punto   -2 = abortar\r\n"
                          "Escriba y presione 'ENTER'"); break;

case 41: writeSerialComln("RELATIVA: corrige el sensor 4 (ACS712+ADS1115) contra un INA219 (0-3), que es la referencia.\r\n"
                          "  Corriente: <sensor>,<puntos>,<seg>     (ej: 1,6,10)  INA219 y sensor 4 en serie, sin DUT\r\n"
                          "  Tension:   v,<sensor>,<puntos>,<seg>   (ej: v,1,6,10)\r\n"
                          "<sensor> es el INA219 de referencia (0-3). Una tabla nueva reemplaza la anterior.\r\n"
                          "En tension escriba la tension nominal por punto\r\n"
                          "  (solo informativa)  -1 = saltear el punto   -2 = abortar\r\n"
                          "Escriba y presione 'ENTER'"); break;

case 43: writeSerialComln("Cada orden ALTERNA entre ACTIVADA y DESACTIVADA: <sensor>,<tipo>\r\n"
                          "  a  = absoluta  de corriente      va = absoluta  de tension\r\n"
                          "  r  = relativa  de corriente      vr = relativa  de tension\r\n"
                          "r y vr solo para el sensor 4 (los INA219 0-3 son la referencia).\r\n"
                          "La relativa lleva el sensor 4 a la escala del INA219 usado al calibrar. Ej: 0,a  4,a  4,va  4,r  4,vr\r\n"
                          "Escriba y presione 'ENTER'"); break;
            case 44: writeSerialComln("Ingrese <sensor>,<0/1> para desactivar/activar el envio de datos del sensor");break;
            case 45: writeSerialComln("Ingrese <pin> para borrar la identificacion del canal y presione 'ENTER'"); break;
            case 46: writeSerialComln("Ingrese 1 para ACTIVAR la carga 5 (2 y 3 en paralelo, solo corriente) o 0 para DESACTIVAR y presione 'ENTER'.\r\n"
                                      "Al activar: se copian los PID de la 2 a la 3 y ambas arrancan apagadas. Al desactivar: ambas se apagan y la 3 recupera sus PID.\r\n"
                                      "Con la carga 5 activa se ignoran todos los comandos a las cargas 2 y 3."); break;
            case 47: writeSerialComln("Ingrese el sensor cuya proteccion desea resetear (0-4) o -1 para resetear todas y presione 'ENTER'.\r\n"
                                      "Las cargas liberadas quedan apagadas (referencia -1). Si la condicion persiste, la proteccion vuelve a disparar."); break;
            default: break;
        }
    }
}

//Ejecuto acciones periódicas al estar en ciertos nodos
static void onUpdateNode(MenuNode* n) {
    if (!n) return;

    switch (n->id) {
        case 1: // Menú de sensores
            //clearScreen();
            //printNode(n);
            //printSensorInfo();
            printSensorData(); // refrescar siempre
            break;
        case 8:
            for (int i = 0; i < NUMBER_OF_ELECTRONIC_LOADS-1; i++) {

                int row = 2 + i;

                moveCursor(row, 1);

                if (getCurveMode(i) == ON_t) {
                    writeSerialCom(
                        String("Carga ") + String(i) + ": Modo Curva          "
                    );
                } else {
                    int ch, freq, resolution;
                    getPWMConfig(i, &ch, &freq, &resolution);

                    float dutyPercent = (float)getDutyCycle(i) * 100.0f /
                                        ((1 << resolution) - 1);

                    float corriente_mA = getLastCurrentData(i);

                    writeSerialCom(
                        String("Carga ") + String(i) +
                        ": Modo Manual - Duty: " +
                        String(dutyPercent, 2) + "%" +
                        " - Corriente: " +
                        String(corriente_mA, 0) + " mA          "
                    );
                }
            }
            moveCursor(2 + (NUMBER_OF_ELECTRONIC_LOADS - 1), 1);
            carga5ImprimirEstado();
            moveCursor(10, 1);
            break;
        case 24: // Ver fecha
            clearScreen();
            printNode(n);
            writeSerialComln(String("Fecha actual: ") + getFormattedDateTime());
            break;

        default:
            // Otros menús no se refrescan constantemente
            break;
    }
}

void printSavedCurves(){

    /*
    bool aux= true;
    char i=0;
    while(aux){
        aux=loadCurveNVS(("curve" + String(i++)).c_str());
    }
    */

}

/*
//Imprime todas las curvas guardadas en NVS
void printAllCurvesNvs() {
    int id = 0;
    while (true) {
        String key = String("curve") + String(id);
        writeSerialComln(String(key));
        if (printCurveFromNvs(key.c_str())==false) {
            break; // cuando ya no existe más, corta
        }
        id++;
    }
}
*/

void handleAppMode(char c) {

    
    if (c == '\r') return;

    if (c == '\n') {
        app_buffer[app_index] = '\0';

        if (app_index == 0) return;  // ignorar líneas vacías
        writeSerialComln(String("APP_MODE cadena recivida:") + String(" (") + String(app_buffer) + String(")"));
        bool ok = procesarComandoApp(String(app_buffer));
        if (!ok) {
            
            writeSerialComlnAPP("ERROR");
        }
        memset(app_buffer, 0, sizeof(app_buffer));
        app_index = 0;
        return;
    }

    if (app_index < MAX_APP_BUFFER - 1) {
        app_buffer[app_index++] = c;
    }
}

bool procesarComandoApp(String cmd)
{
    cmd.trim();

    //writeSerialComlnAPP(String("CMD:[") + cmd + String("]"));
    // ==============================
    // Detecta el comando batch
    if (cmd.startsWith("CURVE,")) {
        return procesarChunkInicial(cmd);
    }
    if (cmd.startsWith("CURVEC,")) {
        return procesarChunkContinuacion(cmd);
    }
    writeSerialComlnAPP(String(cmd)+" no reconocido");
    return false;
}

void cleanBufferApp(){
   memset(app_buffer, 0, sizeof(app_buffer));
    app_index = 0;
}




void curveTimeoutCallback(TimerHandle_t xTimer) {
    // Esto se ejecuta cuando el timer expira
    abortarTransferenciaCurva("TIMEOUT");
}

void abortarTransferenciaCurva(const char* motivo) {
    xTimerStop(curveTimeoutTimer, 0);   

    if (curvaEnProgreso) {
        deleteCurve(curvaIdEnProgreso);
        writeSerialComlnAPP(String("ERROR,ABORT,") + motivo);
    }
    curvaEnProgreso = false;
    curvaIdEnProgreso = -1;
    puntosEsperadosTotal = 0;
    puntosRecibidos = 0;
}



int parsearYAgregarPuntos(String puntos, int curveId, int maxPuntos) {
    float tArr[MAX_PUNTOS_POR_CHUNK];   // segundos, admite decimales
    float vArr[MAX_PUNTOS_POR_CHUNK];
    aproximation_point_type_t typeArr[MAX_PUNTOS_POR_CHUNK];
    int count = 0;

    while (puntos.length() > 0) {
        if (count >= maxPuntos) return -1; // mas puntos de los esperados

        int sep = puntos.indexOf(';');
        String pt = (sep >= 0) ? puntos.substring(0, sep) : puntos;
        puntos    = (sep >= 0) ? puntos.substring(sep + 1) : "";

        int a = pt.indexOf(','), b = pt.lastIndexOf(',');
        if (a < 0 || b < 0 || a == b) return -1; // formato invalido

        float t  = pt.substring(0, a).toFloat();
        float v  = pt.substring(a + 1, b).toFloat();
        int tipo = pt.substring(b + 1).toInt();

        if (tipo != 0 && tipo != 1 && tipo != 2) return -1;

        tArr[count] = t;
        vArr[count] = v;
        typeArr[count] = (tipo == 1) ? LINEAR : (tipo == 2 ? S_CURVE : STEP);
        count++;
    }

    if (count == 0) return -1;

    for (int i = 0; i < count; i++) {
        if (addPointToCurve(curveId, tArr[i], vArr[i], typeArr[i]) != 0) {
            return -2;
        }
    }
    return count;
}


bool procesarChunkInicial(String cmd) {
    if (curvaEnProgreso) {
        abortarTransferenciaCurva("NUEVA_CURVA");
    }

    int lastComma = cmd.lastIndexOf(',');
    String checksumStr = cmd.substring(lastComma + 1);
    String payload     = cmd.substring(0, lastComma);

    uint8_t cs = 0;
    for (int i = 0; i < payload.length(); i++) cs ^= payload[i];
    if (strtoul(checksumStr.c_str(), nullptr, 16) != cs) {
        writeSerialComlnAPP("ERROR,CHECKSUM");
        return false;
    }

    // payload = "CURVE,id,total,puntos"
    int c1 = payload.indexOf(',');
    int c2 = payload.indexOf(',', c1 + 1);
    int c3 = payload.indexOf(',', c2 + 1);
    int id        = payload.substring(c1 + 1, c2).toInt();
    int total     = payload.substring(c2 + 1, c3).toInt();
    String puntos = payload.substring(c3 + 1);

    if (total <= 0) {
        writeSerialComlnAPP("ERROR,TOTAL_INVALIDO");
        return false;
    }

    int idElejido = createCurve(id);
    if (idElejido < 0) {
        writeSerialComlnAPP("ERROR,CREATE");
        return false;
    }
    if (idElejido != id) {
        deleteCurve(idElejido);
        writeSerialComlnAPP("ERROR,ID_ASIGNADO_" + String(idElejido));
        return false;
    }

    int maxEsperados = min(total, MAX_PUNTOS_POR_CHUNK);
    int agregados = parsearYAgregarPuntos(puntos, id, maxEsperados);

    if (agregados == -1) {
        deleteCurve(id);
        writeSerialComlnAPP("ERROR,FORMATO");
        return false;
    }
    if (agregados == -2) {
        deleteCurve(id);
        writeSerialComlnAPP("ERROR,ADD_POINT");
        return false;
    }

    curvaEnProgreso      = true;
    curvaIdEnProgreso    = id;
    puntosEsperadosTotal = total;
    puntosRecibidos      = agregados;

    xTimerStart(curveTimeoutTimer, 0);   

    writeSerialComlnAPP("ACK," + String(puntosRecibidos) + "," + String(puntosEsperadosTotal));

    if (puntosRecibidos == puntosEsperadosTotal) {
        writeSerialComlnAPP("OK," + String(id));
        resetEstadoTransferencia(); // reset silencioso (curvaEnProgreso=false sin borrar la curva)
    }

    return true;
}
void resetEstadoTransferencia() {
    xTimerStop(curveTimeoutTimer, 0);   // ← ACA

    curvaEnProgreso = false;
    curvaIdEnProgreso = -1;
    puntosEsperadosTotal = 0;
    puntosRecibidos = 0;
}

bool procesarChunkContinuacion(String cmd) {
    if (!curvaEnProgreso) {
        writeSerialComlnAPP("ERROR,SIN_TRANSFERENCIA");
        return false;
    }

    int lastComma = cmd.lastIndexOf(',');
    String checksumStr = cmd.substring(lastComma + 1);
    String payload     = cmd.substring(0, lastComma);

    uint8_t cs = 0;
    for (int i = 0; i < payload.length(); i++) cs ^= payload[i];
    if (strtoul(checksumStr.c_str(), nullptr, 16) != cs) {
        writeSerialComlnAPP("ERROR,CHECKSUM");
        writeSerialComlnAPP("ACK," + String(puntosRecibidos) + "," + String(puntosEsperadosTotal));
        return false;
    }

    // payload = "CURVEC,id,puntos"
    int c1 = payload.indexOf(',');
    int c2 = payload.indexOf(',', c1 + 1);
    int id = payload.substring(c1 + 1, c2).toInt();
    String puntos = payload.substring(c2 + 1);

    if (id != curvaIdEnProgreso) {
        writeSerialComlnAPP("ERROR,ID_INESPERADO");
        writeSerialComlnAPP("ACK," + String(puntosRecibidos) + "," + String(puntosEsperadosTotal));
        return false;
    }

    int restantes    = puntosEsperadosTotal - puntosRecibidos;
    int maxEsperados = min(restantes, MAX_PUNTOS_POR_CHUNK);

    int agregados = parsearYAgregarPuntos(puntos, id, maxEsperados);

    if (agregados == -1) {
        writeSerialComlnAPP("ERROR,FORMATO");
        writeSerialComlnAPP("ACK," + String(puntosRecibidos) + "," + String(puntosEsperadosTotal));
        return false;
    }
    if (agregados == -2) {
        abortarTransferenciaCurva("ADD_POINT");
        return false;
    }

    puntosRecibidos += agregados;
    xTimerReset(curveTimeoutTimer, 0);  

    writeSerialComlnAPP("ACK," + String(puntosRecibidos) + "," + String(puntosEsperadosTotal));

    if (puntosRecibidos == puntosEsperadosTotal) {
        writeSerialComlnAPP("OK," + String(curvaIdEnProgreso));
        resetEstadoTransferencia();
    }

    return true;
}

//Vuelve a impimir elmenu actual
void refrescarMenuActual() {
    clearScreen();
    printNode(menu);
    onEnterNode(menu);
}


