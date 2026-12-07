

#include "simuladorCurvas.h"
#include "../../modulos/time/time.h"
#include <modulos/carga_electronica/carga_electronica.h>  // CARGA_VIRTUAL_PARALELO, carga5BloqueaCanal
curve_t** curveArray=NULL;
int curveArraySize=0;

// point_t.tiempo se guarda en centesimas de segundo (resolucion 10 ms).
// La entrada (menu/app/identificacion) y la salida por serie siguen en segundos.
#define TIME_UNIT_MS    10UL    // ms por unidad de point_t.tiempo
#define TIME_UNITS_X_S  100     // unidades de point_t.tiempo por segundo
#define CURVE_TU_ACTUAL 100     // valor guardado en NVS (<key>_tu); sin clave = formato viejo (segundos)

// Formatea un tiempo (centesimas) en segundos: "5" si es entero, "5.25" si tiene fraccion.
// Asi una curva sin fracciones se imprime igual que antes del cambio.
static void fmtTiempo(char* out, size_t n, int t) {
    if (t % TIME_UNITS_X_S == 0) snprintf(out, n, "%d", t / TIME_UNITS_X_S);
    else                         snprintf(out, n, "%d.%02d", t / TIME_UNITS_X_S, abs(t % TIME_UNITS_X_S));
}

// Curvas guardadas con otra unidad (o sin clave _tu = segundos): escalar a centesimas en RAM
static void migrarUnidadTiempo(point_t* pts, int n, uint8_t tu) {
    if (pts == NULL || tu == 0 || tu == CURVE_TU_ACTUAL) return;
    for (int j = 0; j < n; j++) pts[j].tiempo *= (TIME_UNITS_X_S / tu);
}

#define NUMERO_PASOS_XSEG 10//Cantidad de veces que se llamaa getcurvevalue por segundo t=200ms==>5 veces por segundo
#define PERIODO_INTERRUPCION 0.1f // segundos (200ms)


//Numeros de ID guardados en NVS
// POR EJEMPLO [1,10,13,0,0,0,0] donde 0 es un valor no permitido
char idGuardadosEnNVS[100]={};



// Slots de pin: canales fisicos 0..NUMBER_OF_SENSORS-1 + slot de la carga virtual 5.
// Las posiciones entre NUMBER_OF_SENSORS y CARGA_VIRTUAL_PARALELO (si las hubiera) no se usan.
#define CURVE_PIN_SLOTS (CARGA_VIRTUAL_PARALELO + 1)
curve_t* pinToCurve[CURVE_PIN_SLOTS];

// Pin valido para curvas: canal fisico con sensor o carga virtual 5.
static inline bool pinCurvaValido(int pin) {
    return (pin >= 0 && pin < NUMBER_OF_SENSORS) || pin == CARGA_VIRTUAL_PARALELO;
}
void calcular_incrementos(curve_t* curve);
int getAvailableId(int id);
void startCurve(curve_t* curve,int pin);
void endCurve(curve_t* curve,int pin);
curve_t* loadCurveFromNVS(const char* key);

curve_t** newCurveArray(int size){
    curve_t** newArray=(curve_t**)malloc(sizeof(curve_t*)*size);
    if (newArray == NULL) {
        // Manejar error: No se pudo asignar memoria
        return NULL;
    }
    for(int i=0;i<size;i++){
        newArray[i]=NULL;
    }
    for(int i=0;i<CURVE_PIN_SLOTS;i++){
        pinToCurve[i]=NULL;
    }
    return newArray;
}

//Acepta el id con el que se quiere crear la curva, devuelve el valor id elejidos
int createCurve(int id) {
    // Verificar que el array esté inicializado
    if(curveArray == NULL) {
        writeSerialComln(String("Error: Array de curvas no inicializado"));
        return -1;
    }
    // Buscar la próxima posición disponible
    int nextPosition = -1;
    for(int i = 0; i < curveArraySize; i++) {
        if(curveArray[i] == NULL) {
            nextPosition = i;
            break;
        }
    }
    
    

    // Si no hay posición disponible, agrandar el array
    if(nextPosition == -1) {
        if(curveArraySize > 10)
            return -1; // Limitar el tamaño máximo del array para evitar problemas de memoria
        int newSize = curveArraySize + 5; // agrandar de a 5
        
        curve_t** newArray = (curve_t**)malloc(sizeof(curve_t*) * newSize);
        if(newArray == NULL) {
            writeSerialComln(String("Error: No se pudo agrandar el array de curvas"));
            return -1;
        }
        
        // Copiar punteros existentes
        for(int i = 0; i < curveArraySize; i++) {
            newArray[i] = curveArray[i];
        }
        
        // Inicializar las nuevas posiciones en NULL
        for(int i = curveArraySize; i < newSize; i++) {
            newArray[i] = NULL;
        }
        
        // Liberar array viejo y actualizar globales
        free(curveArray);
        curveArray = newArray;
        nextPosition = curveArraySize; // primera posición nueva
        curveArraySize = newSize;
        
        writeSerialComln(String("Array agrandado a: ") + String(curveArraySize));
    }
    
    // CORRECCIÓN: Verificar memoria disponible antes de crear
    if(ESP.getFreeHeap() < 2048) { // Necesitamos al menos 2KB libres
        writeSerialComln(String("Error: Memoria insuficiente para crear curva"));
        return -1;
    }
    
    curve_t *curve = (curve_t *)malloc(sizeof(curve_t));
    if (curve == NULL) {
        writeSerialComln(String("Error al crear la curva"));
        return -1;
    }
    curve->id=getAvailableId(id); // Asignar un ID único
    if(curve->id<=0){
            writeSerialComln(String("No se pudo encontrar un id valido"));
            free(curve);
            return -1;
    }

    curve->point = (point_t *)malloc( sizeof(point_t)*10);
    if (curve->point == NULL) {
        free(curve);
        writeSerialComln(String("Error al crear los puntos de la curva"));
        return -1;
    }
    curve->size = 10;
    curve->Imax = -1.0f;
    curve->Imin = -1.0f;
    curve->Vmax = -1.0f;
    curve->Vmin = -1.0f;
    curve->Pmax = -1.0f;
    curve->Pmin = -1.0f;
    curve->enabled = false;
    curve->pin = -1;
    curve->timestamp =0; // CORRECCIÓN: Inicializar con tiempo actual
    curve->point[0].tiempo = 0;
    curve->point[0].value = 0.0f;
    curve->point[0].type = STEP; // o LINEAR, pero definido
    curve->contador = 1;
    curve->currentIndex=0;  
    curve->repeticiones = 1;
    curve->repeticionActual = 0;
    curve->linear_parameters.index_pasos=0;
    curve->linear_parameters.numero_pasos=0;
    curve->linear_parameters.delta_v=0.0f;
    curve->linear_parameters.delta_t=0.0f;
    curve->linear_parameters.pendiente=0.0f;
    curve->linear_parameters.incremento=0.0f;
    
    // CORRECCIÓN: Inicializar todos los puntos restantes para evitar valores basura
    for(int i = 1; i < curve->size; i++) {
        curve->point[i].tiempo = 0;
        curve->point[i].value = 0.0f;
        curve->point[i].type = STEP;
    }
    
    // Asignar la curva a la posición disponible en el array
    curveArray[nextPosition] = curve;
    
    writeSerialComln(String("Curva creada correctamente con id ") + String(curve->id) + 
                     String(" - Size: ") + String(curve->size) + String(", Contador: ") + String(curve->contador));
    return curve->id; // Devolver el ID de la curva (posición en el array)
}

bool validateCurve(curve_t *curve) {
    // NUEVA: Función para validar la integridad de una curva
    if(!curve) {
        writeSerialComln(String("VALIDACIÓN: curve es NULL"));
        return false;
    }
    
    if(!curve->point) {
        writeSerialComln(String("VALIDACIÓN: curve->point es NULL"));
        return false;
    }
    
    if(curve->size <= 0) {
        writeSerialComln(String("VALIDACIÓN: size inválido: ") + String(curve->size));
        return false;
    }
    
    if(curve->contador < 0 || curve->contador > curve->size) {
        writeSerialComln(String("VALIDACIÓN: contador fuera de límites: ") + String(curve->contador) + "/" + String(curve->size));
        return false;
    }
    
    return true;
}

bool initCurve(curve_t *curve) {
    if (!curve) return false;
    curve->enabled = true;
    curve->timestamp = millis();
    return true;
}

//Devuelve el valor del punto actual de la curva
//Si no hay puntos, devuelve -1
//Recive comoparametro el pin asociado a la curva, no el id de la curva

//   LINEAR -> v(t) = v0 + (v1 - v0) * (t - t0) / (t1 - t0)
//   STEP   -> mantiene v0 hasta t1 y salta a v1
float getCurveValue(int pin, bool* isNewStep) {
    if (curveArray == NULL) {
        writeSerialComln("Error: Array de curvas no inicializado");
        return -1;
    }
    if (!pinCurvaValido(pin)) {
        writeSerialComln("Error: Curva no válida");
        return -1;
    }
 
    curve_t* curve = pinToCurve[pin];
    if (!curve || !curve->point || curve->contador <= 0) return -1;
    if (!curve->enabled) return -1;
 
    const int last = curve->contador - 1;
 
    // Ya se aplicó el último punto un ciclo -> repetir o finalizar
    if (curve->currentIndex >= last) {
        // Comparacion en uint32 para no desbordar repeticionActual + 1 (uint16_t)
        if ((uint32_t)curve->repeticionActual + 1u < (uint32_t)curve->repeticiones) {
            curve->repeticionActual++;
            // Se corre el origen de tiempo un periodo exacto (tiempo del ultimo punto)
            // en lugar de usar millis(), para no acumular deriva entre repeticiones.
            // La resta millis() - timestamp en uint32 sigue siendo valida ante overflow.
            uint32_t periodo = (uint32_t)curve->point[last].tiempo * TIME_UNIT_MS;
            curve->timestamp = (uint32_t)curve->timestamp + periodo;
            curve->currentIndex = 0;
            if (isNewStep != NULL) *isNewStep = true;   // re-dispara feedforward al reiniciar
        } else {
            endCurve(curve, pin);
            return 0.0f;
        }
    }
 
    // Tiempo transcurrido en ms (uint32: seguro ante overflow de millis())
    uint32_t elapsed = millis() - (uint32_t)curve->timestamp;
 
    // Avanzar índice; while por si se perdió más de un punto (jitter/bloqueo)
    while (curve->currentIndex < last &&
           elapsed >= (uint32_t)curve->point[curve->currentIndex + 1].tiempo * TIME_UNIT_MS) {
        curve->currentIndex++;
        if (isNewStep != NULL && curve->point[curve->currentIndex].type == STEP) {
            *isNewStep = true;
        }
    }
 
    const point_t* p0 = &curve->point[curve->currentIndex];
 
    // Se llegó al último punto: se devuelve su valor este ciclo
    if (curve->currentIndex >= last) return p0->value;
 
    const point_t* p1 = p0 + 1;
 
    // STEP: mantener valor
    if (p1->type != LINEAR) return p0->value;
 
    // LINEAR: interpolación por tiempo real
    uint32_t t0 = (uint32_t)p0->tiempo * TIME_UNIT_MS;
    uint32_t t1 = (uint32_t)p1->tiempo * TIME_UNIT_MS;
    if (t1 <= t0) return p0->value;   // protección división por cero
 
    float frac = (float)(elapsed - t0) / (float)(t1 - t0);   // elapsed >= t0 garantizado
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;
 
    return p0->value + (p1->value - p0->value) * frac;
}

void calcular_incrementos(curve_t *curve) {



            //Seleccion del tipo de punto (LINEAL o STEP)
            if(curve->point[curve->currentIndex+1].type==LINEAR){
                //Si elpunto es nuevo calculo los incrementos
                curve->linear_parameters.index_pasos=0;//Reinicio el contador de pasos
                curve->linear_parameters.delta_v=(curve->point[curve->currentIndex+1].value - curve->point[curve->currentIndex ].value);
                curve->linear_parameters.delta_t=(curve->point[curve->currentIndex+1].tiempo - curve->point[curve->currentIndex ].tiempo);
                curve->linear_parameters.numero_pasos=curve->linear_parameters.delta_t*NUMERO_PASOS_XSEG;
                if(curve->linear_parameters.delta_t!=0){
                    curve->linear_parameters.pendiente=curve->linear_parameters.delta_v/curve->linear_parameters.delta_t;
                }else{
                    curve->linear_parameters.pendiente=0;
                }
                curve->linear_parameters.incremento=curve->linear_parameters.pendiente*PERIODO_INTERRUPCION; //Valor a incrementar en cada ciclo
                      writeSerialComln(String("[LIN-INIT] idx=") + String(curve->currentIndex) +
                         String(" | v0=") + String(curve->point[curve->currentIndex].value, 2) +
                         String(" -> v1=") + String(curve->point[curve->currentIndex+1].value, 2) +
                         String(" | dt=") + String(curve->linear_parameters.delta_t) +
                         String("s | dv=") + String(curve->linear_parameters.delta_v, 2) +
                         String(" | pend=") + String(curve->linear_parameters.pendiente, 4) +
                         String(" | inc=") + String(curve->linear_parameters.incremento, 4) +
                         String(" | pasos=") + String(curve->linear_parameters.numero_pasos));


            }else{
                //Si es STEP no hay incrementos
                curve->linear_parameters.incremento=0;
            }

}






curve_t* addPoint(curve_t *curve, int tiempo, float value,aproximation_point_type_t type=STEP) {
    // Verifica que curve y curve->point no sean NULL
    if (!curve || !curve->point) return NULL;

    // Punto en t = 0: reemplaza el valor del punto 0 implicito (0 mA) que crea
    // createCurve(). Solo se admite como primer punto. Asi la curva arranca en el
    // valor pedido desde el primer ciclo, y en cada repeticion vuelve a ese valor.
    if (tiempo == 0) {
        if (curve->contador != 1) {
            writeSerialComln(String("Error: t = 0 solo se admite como primer punto"));
            return NULL;
        }
        curve->point[0].value = value;
        curve->point[0].type  = type;
        return curve;
    }

    // El tiempo debe ser mayor al último punto agregado
    // Ademas: tope para que tiempo * TIME_UNIT_MS no desborde uint32 (49,7 dias)
    if (tiempo <= curve->point[curve->contador - 1].tiempo ||
        (uint32_t)tiempo > (UINT32_MAX / TIME_UNIT_MS)) {
        writeSerialComln(String("Error: Tiempo invalido"));
        return NULL;
    }

    // Si se llena el array, realoca espacio
    if (curve->contador >= curve->size) {
        point_t* new_points = (point_t*)realloc(curve->point, sizeof(point_t) * (curve->size + 10));
        if (new_points == NULL) {
            writeSerialComln(String("Error: No se pudo realocar memoria para puntos"));
            return NULL;
        }
        curve->point = new_points;
        curve->size += 10;
        
    }

    // Asigna el valor del nuevo punto
    curve->point[curve->contador].tiempo = tiempo;
    curve->point[curve->contador].value = value;
    curve->point[curve->contador].type = type;
    curve->contador++;

    return curve;
}

// NUEVA: Función encapsulada para agregar puntos por ID de curva
// tiempo_s en segundos, admite decimales (resolucion 0,01 s)
int addPointToCurve(int curveId, float tiempo_s, float value,aproximation_point_type_t type) {
    if(curveArray == NULL) {
        writeSerialComln(String("Error: Array de curvas no inicializado"));
        return -1;
    }
    
    if (curveId <= 0 ) {
        writeSerialComln(String("Error: Curva no valida"));
        return -1;
    }

    int aux=getPosWithId(curveId);
    if(aux<0 || aux>=getCurveArraySize()){
        writeSerialComln(String("Error: Curva no existe"));
        return -1;
    }
    curve_t *curve = curveArray[aux];

    // !(x >= 0) tambien descarta NaN. t = 0 redefine el valor inicial (ver addPoint)
    if (!(tiempo_s >= 0.0f) || tiempo_s > (float)(UINT32_MAX / 1000UL)) {
        writeSerialComln(String("Error: Tiempo invalido"));
        return -1;
    }
    int tiempo = (int)lroundf(tiempo_s * (float)TIME_UNITS_X_S);   // segundos -> centesimas

    curve_t* result = addPoint(curve, tiempo, value,type);
    if (result == NULL) {
        return -1;
    }
    
    writeSerialComln(String("Punto agregado a curva ") + String(curveId) + String(": [") + String(tiempo_s, 2) + String(",") + String(value) + String("]"));
    return 0; // Éxito
}

//Imprime por consola todas las curvas guardadas en RAM(curveArray)
//La app no toma como valida una curva enviada por esta funcion
void printCurves() { 
    if (curveArray == NULL) {
        writeSerialComln("Error: Array de curvas es NULL");
        return;
    }

    writeSerialComln(String("curveArraySize: ") + String(curveArraySize));
    for (int i = 0; i < curveArraySize; i++) {
        if (curveArray[i] != NULL) {
            printCurve(curveArray[i]);
        }
    }
}




//Envia por puerto serie las curvas en un formato entendible por la App
void sendCurves(){
    // CORRECCIÓN: Optimizada para reducir uso de memoria con String
    if(curveArray == NULL) {
        writeSerialComln(String("Error: Array de curvas es NULL"));
        return;
    }

    /*Para envio de dato a la App*/
    for(int i=0;i<curveArraySize;i++){
        if(curveArray[i]!=NULL){
            //3=Indicador de que se esta enviando una curva
            //"3,pin,contador,[tiempo,valor],[tiempo,valor],..."
            writeSerialCom( String('3')+','+String(curveArray[i]->pin)+','+String(curveArray[i]->contador));

            // Limitar la cantidad de puntos a imprimir para evitar overflow
            int maxPrint = min(curveArray[i]->contador, 20); // Máximo 20 puntos
            for(int j=0;j<maxPrint;j++){
                char buffer[50];
                char ts[16];
                fmtTiempo(ts, sizeof(ts), curveArray[i]->point[j].tiempo);
                snprintf(buffer, sizeof(buffer), ",[%s,%.3f]", ts, curveArray[i]->point[j].value);
                writeSerialCom(String(buffer));
            }
            writeSerialComln(""); // Nueva línea al final

                
        }else{
            writeSerialComln(String("Curva ") + String(i) + String(": VACIA"));
        }

    }
    /* Esto es para mostrar para el usuario
    for(int i=0;i<size;i++){
        if(curveArray[i]!=NULL){
            writeSerialComln(String("Curva ") + String(i));
            writeSerialComln(String("Pin: ") + String(curveArray[i]->pin));
            writeSerialComln(String("Cantidad de puntos: ") + String(curveArray[i]->contador));           
            writeSerialComln(String("Puntos:[Tiempo, Valor]"));
            
            // Limitar la cantidad de puntos a imprimir para evitar overflow
            int maxPrint = min(curveArray[i]->contador, 20); // Máximo 20 puntos
            for(int j=0;j<maxPrint;j++){
                char buffer[50];
                char ts[16];
                fmtTiempo(ts, sizeof(ts), curveArray[i]->point[j].tiempo);
                snprintf(buffer, sizeof(buffer), "\t[%s,%.3f]", ts, curveArray[i]->point[j].value);
                writeSerialComln(String(buffer));
            }
            if(curveArray[i]->contador > 20) {
                writeSerialComln(String("... y ") + String(curveArray[i]->contador - 20) + String(" puntos más"));
            }
                
        }
            
    }
        */
}

void simuladorCurvasInit(int size) {
    curveArray = newCurveArray(size);
    if (curveArray == NULL) {
        writeSerialComln(String("Error al crear el arreglo de curvas"));
        
    }else{
        writeSerialComln(String("Arreglo de curvas inicializado correctamente"));
        curveArraySize = size;
    }
    
    return;
}

// NUEVA: Función para eliminar una curva por ID
bool deleteCurve(int curveId) {
    if(curveArray == NULL) {
        writeSerialComln(String("Error: Array de curvas no inicializado"));
        return false;
    }
    
    if (curveId < 0) {
        writeSerialComln(String("Error: Curva no valida"));
        return false;
    }
    int pos = getPosWithId(curveId);
    if(pos<0){
        writeSerialComln(String("Error: Curva no existe"));
        return false;
    }
    curve_t *curve = curveArray[pos];

    if(curve==NULL){
        writeSerialComln("Curva invalida");
        return false;
    }
    
    // Desasociar la curva de cualquier pin ANTES de liberarla: si no, pinToCurve
    // queda apuntando a memoria liberada y getCurveValue() la sigue leyendo.
    for (int i = 0; i < CURVE_PIN_SLOTS; i++) {
        if (pinToCurve[i] == curve) pinToCurve[i] = NULL;
    }

    // Liberar memoria de los puntos
    if (curve->point != NULL) {
        free(curve->point);
    }
    
    // Liberar memoria de la curva
    free(curve);
    
    // Marcar la posición como disponible
    curveArray[pos] = NULL;
    
    writeSerialComln(String("Curva ") + String(curveId) + String(" eliminada correctamente"));
    return true;
}

// NUEVA: Función para obtener la cantidad de curvas activas
int getCurveCount() {
    if(curveArray == NULL) {
        return 0;
    }
    
    int count = 0;
    for(int i = 0; i < curveArraySize; i++) {
        if(curveArray[i] != NULL) {
            count++;
        }
    }
    
    return count;
}


bool asociarCurvaAPin(int curveId, int pin, long repeticiones){


    if(curveId<0){
        writeSerialComln(String("ID de curva no válido"));
        return false;
    }
    if(!pinCurvaValido(pin)){
        writeSerialComln(String("Pin no válido"));
        return false;
    }
    if(repeticiones < CURVE_REPETICIONES_MIN || repeticiones > CURVE_REPETICIONES_MAX){
        writeSerialComln(String("Repeticiones fuera de rango [") + String(CURVE_REPETICIONES_MIN) +
                         String(",") + String(CURVE_REPETICIONES_MAX) + String("]"));
        return false;
    }
    if(carga5BloqueaCanal(pin)) return false;
    if(pin == CARGA_VIRTUAL_PARALELO && !carga5Activa()){
        writeSerialComln(String("CARGA5: no esta activa. Activela antes de asociarle una curva"));
        return false;
    }

    int pos = getPosWithId(curveId);
    if(pos<0){
        writeSerialComln("No se encontro una curva con ese ID");
        return false;
    }
    curve_t *curve = curveArray[pos];
    if (curve == NULL) {
        writeSerialComln("Error: Curva no existe");
        return false;
    }


    //Elimino la curva anterior si es que existiay la doy por finalizada
    if(pinToCurve[pin]!=NULL){
        writeSerialComln(String("Deshabilitando curva:"+String(pinToCurve[pin]->id)+" asociada al pin: ")+String(pin));
        endCurve(pinToCurve[pin],pin);
    }
    //Si no tenia una curva asocida a ese pint la asocio
    pinToCurve[pin]=curve;
    curve->repeticiones = (uint16_t)repeticiones;   // rango ya validado
    startCurve(pinToCurve[pin],pin);

    return true;


}
void startCurve(curve_t* curve, int pin) {
    if (curve == NULL) return;
    if (!pinCurvaValido(pin)) return;
 
    curve->enabled      = true;
    curve->timestamp    = millis();     // <-- antes: getCurrentEpoch()
    curve->currentIndex = 0;
    curve->repeticionActual = 0;
 
    const int SENSOR_ENTRADA = 4;
    writeSerialComlnCOMMAND(
        "START_CURVE," + String((int)(curve->id)) +
        ",2," + String(pin) + "," + String(SENSOR_ENTRADA)
    );
}

void endCurve(curve_t* curve,int pin){
    curve->enabled = false;
    curve->timestamp = 0;
    curve->currentIndex = 0;
    curve->repeticionActual = 0;
    writeSerialComlnCOMMAND("END_CURVE," + String((int)(curve->id)) + "," + String(pin));
}



//Nombre de la curva (key)<curveX> y el ID de la curva en el array
void saveCurveNVS(const char* key, int curveId){
    nvs_handle_t handle;

    if (curveArray == NULL) {
        writeSerialComln("Error: Array de curvas no inicializado");
        return;
    }

    if (curveId <=0) {
        writeSerialComln("Error: Curva no valida");
        return;
    }

    int aux = getPosWithId(curveId);
    if(aux<0){
        writeSerialComln("No se encontro una curva con ese ID");
        return;
    }
    curve_t *curve = curveArray[aux];
    if (curve == NULL) {
        writeSerialComln("Error: Curva no existe");
        return;
    }

    esp_err_t err = nvs_open("storage", NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        writeSerialComln("Error al abrir NVS");
        return;
    }

    /* -------- GUARDAR ID -------- */
    nvs_set_u8(handle, (String(key) + "_id").c_str(), curve->id);

    /* -------- PARAMETROS -------- */
    nvs_set_i32(handle, (String(key) + "_Imax").c_str(), curve->Imax);
    nvs_set_i32(handle, (String(key) + "_Imin").c_str(), curve->Imin);
    nvs_set_i32(handle, (String(key) + "_Vmax").c_str(), curve->Vmax);
    nvs_set_i32(handle, (String(key) + "_Vmin").c_str(), curve->Vmin);
    nvs_set_i32(handle, (String(key) + "_Pmax").c_str(), curve->Pmax);
    nvs_set_i32(handle, (String(key) + "_Pmin").c_str(), curve->Pmin);
    nvs_set_i32(handle, (String(key) + "_cont").c_str(), curve->contador);   // max 15 caracteres por clave NVS
    nvs_erase_key(handle, (String(key) + "_contador").c_str());               // borra clave vieja si existia (error ignorado)
    nvs_set_i32(handle, (String(key) + "_size").c_str(), curve->size);
    nvs_set_i32(handle, (String(key) + "_pin").c_str(), curve->pin);
    nvs_set_u32(handle, (String(key) + "_timestamp").c_str(), curve->timestamp);
    nvs_set_u8(handle, (String(key) + "_enabled").c_str(), curve->enabled ? 1 : 0);
    nvs_set_u8(handle, (String(key) + "_tu").c_str(), CURVE_TU_ACTUAL);   // unidad de point_t.tiempo

    if (curve->point && curve->contador > 0) {
        nvs_set_blob(handle,
                     (String(key) + "_points").c_str(),
                     curve->point,
                     sizeof(point_t) * curve->contador);
    }

    err = nvs_commit(handle);
    if (err != ESP_OK) {
        writeSerialComln("Error al hacer commit en NVS");
    }


    nvs_close(handle);
    writeSerialComln("Se guardo la curva"+String(curve->id)+" correctamente");
}

//Carga una curva de NVS al vector curveArray
//No agranda el arreglo curveArray
bool loadCurveNVS(const char* key) {
    if(curveArray == NULL) {
        writeSerialComln(String("Error: Array de curvas no inicializado"));
        return false;
    }
    
    // ========== PASO 1: Cargar en TEMPORAL (NO en curveArray) ==========
    curve_t* tempCurve = loadCurveFromNVS(key);
    if(tempCurve == NULL) {
        writeSerialComln(String("Error al cargar de NVS"));
        return false;
    }
    
    // ========== PASO 2: Verificar ID (curva AÚN NO está en curveArray) ==========
    int aux = getAvailableId(tempCurve->id);
    writeSerialComln("ID disponible:" + String(aux));
    
    if(aux <= 0) {
        writeSerialComln("No se encontró ID válido");
        if(tempCurve->point) free(tempCurve->point);
        free(tempCurve);
        return false;
    }
    
    // Actualizar ID si es necesario
    if(aux != tempCurve->id) {
        tempCurve->id = aux;
        writeSerialComln("Se modifico el id de la curva a :" + String(aux));
    } else {
        writeSerialComln("Se guardo la curva con id:" + String(tempCurve->id));
    }
    
    // ========== PASO 3: AHORA SÍ buscar posición libre y asignar ==========
    for(int i=0; i<curveArraySize; i++) {
        if(curveArray[i] == NULL) {
            writeSerialComln(String("Cargando curva en posición ") + String(i));
            curveArray[i] = tempCurve;  // ← RECIÉN ACÁ se agrega al array
            return true;
        }
    }
    
    // No había espacio
    writeSerialComln("No hay espacio disponible");
    if(tempCurve->point) free(tempCurve->point);
    free(tempCurve);
    return false;
}



// Elimina de NVS una curva previamente guardada (key = "curveX")

bool deleteCurveNVS(const char* key) {
    if (key == nullptr) {
        writeSerialComln("deleteCurveNVS: clave NULL");
        return false;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open("storage", NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        writeSerialComln("Error al abrir NVS para borrado");
        return false;
    }

    // Leer el tamaño para comprobar existencia (NO pasar nullptr)
    int tmpSize = 0;
    esp_err_t res = nvs_get_i32(handle, (String(key) + "_size").c_str(), &tmpSize);
    if (res == ESP_ERR_NVS_NOT_FOUND) {
        writeSerialComln(String("Clave no encontrada en NVS: ") + String(key));
        nvs_close(handle);
        return false;
    } else if (res != ESP_OK) {
        writeSerialComln(String("Error al leer clave ") + String(key) + String(" : ") + String(res));
        nvs_close(handle);
        return false;
    }

    // Lista de sufijos a borrar
    const char* suffixes[] = {
        "_id","_Imax","_Imin","_Vmax","_Vmin","_Pmax","_Pmin",
        "_cont","_contador","_size","_pin","_timestamp","_enabled","_points","_tu"
    };

    for (size_t i = 0; i < sizeof(suffixes)/sizeof(suffixes[0]); ++i) {
        String fullKey = String(key) + String(suffixes[i]);
        esp_err_t e = nvs_erase_key(handle, fullKey.c_str());
        if (e == ESP_ERR_NVS_NOT_FOUND) {
            // ignorar
        } else if (e != ESP_OK) {
            writeSerialComln(String("Error al borrar clave ") + fullKey + String(" : ") + String(e));
            // continuar con los demás intentos
        } else {
            writeSerialComln(String("Borrada clave NVS: ") + fullKey);
        }
    }

    err = nvs_commit(handle);
    if (err != ESP_OK) {
        writeSerialComln(String("Error al confirmar borrado en NVS: ") + String(err));
        nvs_close(handle);
        return false;
    }

    nvs_close(handle);
    writeSerialComln(String("Curva borrada de NVS: ") + String(key));
    return true;
}



void printCurve(curve_t* c) {
    if (c == NULL) {
        writeSerialComln("Curva NULL");
        return;
    }

    writeSerialComln("==============================");
    writeSerialComln("curve"+String((int)c->id));
    writeSerialComln(String("Pin asociado: ") + String(c->pin));
    writeSerialComln(String("Estado: ") + String(c->enabled ? "Habilitada" : "Deshabilitada"));
    writeSerialComln(String("Timestamp: ") + String(c->timestamp));
    writeSerialComln(String("Cantidad de puntos: ") + String(c->contador));
    writeSerialComln(String("Repeticion: ") + String((unsigned)c->repeticionActual + 1u) + String("/") + String((unsigned)c->repeticiones));
    writeSerialComln("Puntos: [Tiempo, Valor, Tipo]");

    int lastIndex = c->contador - 1;
    bool first = true;

    for (int j = 0; j <= lastIndex; j++) {
        int t = c->point[j].tiempo;
        float v = c->point[j].value;
        aproximation_point_type_t type = c->point[j].type;

        char typeChar = '?';
        switch (type) {
            case LINEAR:  typeChar = 'L'; break;
            case STEP:    typeChar = 'S'; break;
            case S_CURVE: typeChar = 'C'; break;
        }

        if (j == 0 || j == lastIndex || (t != 0 || v != 0)) {
            char buffer[60];
            char ts[16];
            fmtTiempo(ts, sizeof(ts), t);
            snprintf(buffer, sizeof(buffer), "[%s,%.2f,%c]", ts, v, typeChar);

            if (!first) {
                writeSerialCom(",");
            }
            writeSerialCom(String(buffer));
            first = false;
        }
    }
    writeSerialComln("");
}


bool printCurveFromNvs(const char* key) {
    curve_t tempCurve;
    memset(&tempCurve, 0, sizeof(curve_t));

    nvs_handle_t handle;
    esp_err_t err = nvs_open("storage", NVS_READONLY, &handle);
    if (err != ESP_OK) {
        writeSerialComln("Error al abrir NVS para lectura");
        return false;
    }

    // Verificar si existe la clave "_size" → si no existe, la curva no está guardada
    int size = 0;
    err = nvs_get_i32(handle, (String(key) + "_size").c_str(), &size);
    if (err != ESP_OK || size <= 0) {
        nvs_close(handle);
        return false;
    }


    int32_t tmp = 0;
    nvs_get_i32(handle, (String(key) + "_Imax").c_str(), &tmp); tempCurve.Imax = (float)tmp;
    nvs_get_i32(handle, (String(key) + "_Imin").c_str(), &tmp); tempCurve.Imin = (float)tmp;
    nvs_get_i32(handle, (String(key) + "_Vmax").c_str(), &tmp); tempCurve.Vmax = (float)tmp;
    nvs_get_i32(handle, (String(key) + "_Vmin").c_str(), &tmp); tempCurve.Vmin = (float)tmp;
    nvs_get_i32(handle, (String(key) + "_Pmax").c_str(), &tmp); tempCurve.Pmax = (float)tmp;
    nvs_get_i32(handle, (String(key) + "_Pmin").c_str(), &tmp); tempCurve.Pmin = (float)tmp;
    if (nvs_get_i32(handle, (String(key) + "_cont").c_str(), &tempCurve.contador) != ESP_OK)
        nvs_get_i32(handle, (String(key) + "_contador").c_str(), &tempCurve.contador);   // formato viejo
    nvs_get_i32(handle, (String(key) + "_size").c_str(), &tempCurve.size);
    nvs_get_i32(handle, (String(key) + "_pin").c_str(), &tempCurve.pin);
    nvs_get_u32(handle, (String(key) + "_timestamp").c_str(), &tempCurve.timestamp);

    uint8_t enabled = 0;
    nvs_get_u8(handle, (String(key) + "_enabled").c_str(), &enabled);
    tempCurve.enabled = (enabled != 0);

    // Leer puntos si existen
    if (tempCurve.size > 0) {
        size_t blob_size = sizeof(point_t) * tempCurve.size;
        tempCurve.point = (point_t*) malloc(blob_size);
        if (tempCurve.point != NULL) {
            err = nvs_get_blob(handle, (String(key) + "_points").c_str(),
                               tempCurve.point, &blob_size);
            if (err != ESP_OK) {
                free(tempCurve.point);
                tempCurve.point = NULL;
            } else {
                uint8_t tu = 0;
                if (nvs_get_u8(handle, (String(key) + "_tu").c_str(), &tu) != ESP_OK) tu = 1;
                migrarUnidadTiempo(tempCurve.point, tempCurve.size, tu);
            }
        }
    } else {
        tempCurve.point = NULL;
    }

    nvs_close(handle);

    // Imprimir curva
    writeSerialComln("===================================");
    writeSerialComln(String("Curva ") + key);
    writeSerialComln(String("Pin asociado: ") + String(tempCurve.pin));
    writeSerialComln(String("Estado: ") + (tempCurve.enabled ? "Habilitada" : "Deshabilitada"));
    writeSerialComln(String("Timestamp: ") + String(tempCurve.timestamp));
    writeSerialComln(String("Cantidad de puntos: ") + String(tempCurve.size));
    writeSerialComln("Puntos: [Tiempo, Valor, Tipo]");

    if (tempCurve.point != NULL) {
        for (int i = 0; i < tempCurve.size; i++) {
            char ts[16];
            fmtTiempo(ts, sizeof(ts), tempCurve.point[i].tiempo);
            writeSerialComln("[" + String(ts) + "," +
                             String(tempCurve.point[i].value, 2) + "," +
                             String(tempCurve.point[i].type) + "]");
        }
        free(tempCurve.point);
    }

    return true;
}



void printPinToCurve(){
    writeSerialComln("Pines y curvas asociadas:");
    for(int i=0;i<CURVE_PIN_SLOTS;i++){
        if(!pinCurvaValido(i)) continue;
        if(pinToCurve[i]!=NULL){
            writeSerialComln(String("Pin ") + String(i) + String(" -> Curva asociada ") + String(pinToCurve[i]->id)+String(pinToCurve[i]->enabled?" (Habilitada)":" (Deshabilitada) ")
                             + String(" rep ") + String((unsigned)pinToCurve[i]->repeticionActual + 1u) + String("/") + String((unsigned)pinToCurve[i]->repeticiones));
        }else{
            writeSerialComln(String("Pin ") + String(i) + String(" -> -"));
        }
    }
}

int getAvailableId(int requestedId)
{
    if (curveArray == NULL)
        return -1;

    const int MAX_ID = 255;
    bool idOcupado=false;

    writeSerialComln("Buscando con id:"+String(requestedId));
    if(requestedId>0 && requestedId<MAX_ID){
        for(int i=0; i<getCurveArraySize();i++){
            if(curveArray[i]!=NULL){
                writeSerialComln("Id ocupado"+String(curveArray[i]->id));
                if(curveArray[i]->id==requestedId){
                    idOcupado=true;
                    break;
                }

            }
        
        }
    }

    if(idOcupado==false)
        return requestedId;
        
    writeSerialComln("El id estaba ocupado");
        

    for(int i=1;i<MAX_ID;i++){
        idOcupado=false;
        for(int k=0;k<getCurveArraySize();k++){
            if(curveArray[k]!=NULL){
                if(curveArray[k]->id==i)
                    idOcupado=true;
            }

        }
        if(idOcupado==false)
            return i;

    }


        return -1;
}





int getCurveArraySize() {
    return curveArraySize;
}



//Hace un barrido buscando todas las curvas guardadas en NVS
//deja los IDs guardados en elvector de direcciones para poder buscar luego. 
//Ademas devuelve la cantidad de curvas encontradas.
int loadIDsavedNVS(void)
{
    nvs_handle_t handle;
    esp_err_t err;

    /* Limpiar vector */
    memset(idGuardadosEnNVS, 0, sizeof(idGuardadosEnNVS));

    err = nvs_open("storage", NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return 0;
    }

    int count = 0;
    char key[32];
    uint8_t id;

    for (int i = 1; i <= 255 && count < 100; i++) {

        snprintf(key, sizeof(key), "curve%d_id", i);

        if (nvs_get_u8(handle, key, &id) == ESP_OK) {

            /* ID 0 prohibido */
            if (id != 0) {
                idGuardadosEnNVS[count] = (char)id;
                count++;
            }
        }
    }

    nvs_close(handle);
    return count;
}


//Imprime todas las curvas guardadas en nvs
void printAllCurvesNvs()
{
    int cantidad = loadIDsavedNVS();

    if (cantidad == 0) {
        writeSerialComln("No hay curvas guardadas en NVS");
        return;
    }

    for (int i = 0; i < cantidad; i++)
    {
        int id = idGuardadosEnNVS[i];

        if (id == 0)
            continue;

        char key[32];
        snprintf(key, sizeof(key), "curve%d", id);

        curve_t* curve = loadCurveFromNVS(key);

        if (curve != NULL){
            writeSerialComln(String(key));
            printCurve(curve);

            /* Liberar memoria correctamente */
            if (curve->point)
                free(curve->point);

            free(curve);
        }else
        {
            writeSerialComln(String("Error cargando ") + String(key));
        }
    }
}



//Lee una curva de NVS con una cierta key y la devuelve comoparametro,ante cualquier error devuelve NULL.
curve_t* loadCurveFromNVS(const char* key)
{
    nvs_handle_t handle;
    esp_err_t err;

    err = nvs_open("storage", NVS_READONLY, &handle);
    if (err != ESP_OK)
        return NULL;

    curve_t* curve = (curve_t*)calloc(1, sizeof(curve_t));
    if (!curve) {
        nvs_close(handle);
        return NULL;
    }

    char fullKey[64];

    // ---- Leer size ----
    snprintf(fullKey, sizeof(fullKey), "%s_size", key);
    if (nvs_get_i32(handle, fullKey, &curve->size) != ESP_OK) {
        free(curve);
        nvs_close(handle);
        return NULL;
    }

    if (curve->size < 0 || curve->size > 1000) {
        free(curve);
        nvs_close(handle);
        return NULL;
    }

    // ---- Leer otros parámetros ----
// REEMPLAZAR en loadCurveFromNVS:
    int32_t tmpF = 0;
    nvs_get_i32(handle, (String(key) + "_Imax").c_str(), &tmpF); curve->Imax = (float)tmpF;
    nvs_get_i32(handle, (String(key) + "_Imin").c_str(), &tmpF); curve->Imin = (float)tmpF;
    nvs_get_i32(handle, (String(key) + "_Vmax").c_str(), &tmpF); curve->Vmax = (float)tmpF;
    nvs_get_i32(handle, (String(key) + "_Vmin").c_str(), &tmpF); curve->Vmin = (float)tmpF;
    nvs_get_i32(handle, (String(key) + "_Pmax").c_str(), &tmpF); curve->Pmax = (float)tmpF;
    nvs_get_i32(handle, (String(key) + "_Pmin").c_str(), &tmpF); curve->Pmin = (float)tmpF;
    if (nvs_get_i32(handle, (String(key) + "_cont").c_str(), &curve->contador) != ESP_OK)
        nvs_get_i32(handle, (String(key) + "_contador").c_str(), &curve->contador);   // formato viejo
    nvs_get_i32(handle, (String(key) + "_pin").c_str(), &curve->pin);
    nvs_get_u32(handle, (String(key) + "_timestamp").c_str(), &curve->timestamp);
    
    uint8_t enabled;
    nvs_get_u8(handle, (String(key) + "_enabled").c_str(), &enabled);
    curve->enabled = (enabled != 0);

    // Extraer ID
    int id = 0;
    if (sscanf(key, "curve%d", &id) == 1)
        curve->id = (char)id;

    // ---- Validación ----
    if (curve->contador > curve->size || curve->contador < 0) {
        writeSerialComln("Datos corruptos: contador inválido");
        free(curve);
        nvs_close(handle);
        return NULL;
    }

    // ---- Leer puntos ----
    if (curve->contador > 0) {
        size_t blob_size = sizeof(point_t) * curve->contador;
        curve->point = (point_t*)malloc(blob_size);
        
        if (!curve->point) {
            free(curve);
            nvs_close(handle);
            return NULL;
        }
        
        // ========== CONSTRUIR KEY CORRECTA ==========
        snprintf(fullKey, sizeof(fullKey), "%s_points", key);
        // ============================================
        
        if (nvs_get_blob(handle, fullKey, curve->point, &blob_size) != ESP_OK) {
            writeSerialComln("Error al leer blob de puntos");
            free(curve->point);
            free(curve);
            nvs_close(handle);
            return NULL;
        }
        
        curve->size = curve->contador;

        // Migracion: sin clave _tu la curva fue guardada en segundos
        uint8_t tu = 0;
        if (nvs_get_u8(handle, (String(key) + "_tu").c_str(), &tu) != ESP_OK) tu = 1;
        migrarUnidadTiempo(curve->point, curve->contador, tu);
    } else {
        curve->point = NULL;
    }

    nvs_close(handle);
    return curve;
}

int getPosWithId(int curveId){

    if(curveId<=0)
        return -1;
    for(int i=0;i<getCurveArraySize();i++){
        if(curveArray[i]!=NULL){
            if(curveArray[i]->id==curveId)
                return i;
        }
    }
    return -1;
}






// ============================================================
// GETTERS DE PARÁMETROS POR PIN
// ============================================================

float getImax(int pin) {
    if (!pinCurvaValido(pin)) return -1.0f;
    curve_t* curve = pinToCurve[pin];
    if (curve == NULL) return -1.0f;
    return curve->Imax;
}
float getImin(int pin) {
    if (!pinCurvaValido(pin)) return -1.0f;
    curve_t* curve = pinToCurve[pin];
    if (curve == NULL) return -1.0f;
    return curve->Imin;
}
float getVmax(int pin) {
    if (!pinCurvaValido(pin)) return -1.0f;
    curve_t* curve = pinToCurve[pin];
    if (curve == NULL) return -1.0f;
    return curve->Vmax;
}
float getVmin(int pin) {
    if (!pinCurvaValido(pin)) return -1.0f;
    curve_t* curve = pinToCurve[pin];
    if (curve == NULL) return -1.0f;
    return curve->Vmin;
}
float getPmax(int pin) {
    if (!pinCurvaValido(pin)) return -1.0f;
    curve_t* curve = pinToCurve[pin];
    if (curve == NULL) return -1.0f;
    return curve->Pmax;
}
float getPmin(int pin) {
    if (!pinCurvaValido(pin)) return -1.0f;
    curve_t* curve = pinToCurve[pin];
    if (curve == NULL) return -1.0f;
    return curve->Pmin;
}

// ============================================================
// VERIFICACIÓN DE LÍMITES
// ============================================================
bool checkLimits(int pin, float I, float V, float P) {
    if (!pinCurvaValido(pin)) return false;

    //writeSerialComln(String("Pin ") + String(pin) + String("  I=") + String(I,2) + String("A, V=") + String(V,2) + String("V, P=") + String(P,2) + String("W"));
    curve_t* curve = pinToCurve[pin];
    if (curve == NULL || !curve->enabled) return false;

    // Si el límite es < 0 se ignora (no se compara)
    bool iOverMax  = (curve->Imax >= 0) && (I > getImax(pin));
    bool iUnderMin = (curve->Imin >= 0) && (I < getImin(pin));
    bool vOverMax  = (curve->Vmax >= 0) && (V > getVmax(pin));
    bool vUnderMin = (curve->Vmin >= 0) && (V < getVmin(pin));
    bool pOverMax  = (curve->Pmax >= 0) && (P > getPmax(pin));
    bool pUnderMin = (curve->Pmin >= 0) && (P < getPmin(pin));

    bool failed = iOverMax || iUnderMin || vOverMax || vUnderMin || pOverMax || pUnderMin;

    if (!failed) return false;

    endCurve(curve, pin);

    writeSerialComln(String("⚠ LIMITE SUPERADO [Pin ") + String(pin) + String("] - Curva detenida"));
    writeSerialComln(String("  VALORES  : I=") + String(I,2) + String("A | V=") + String(V,2) + String("V | P=") + String(P,2) + String("W"));
    writeSerialComln(String("  LIMITES  : Imin=") + (curve->Imin >= 0 ? String(curve->Imin,2) + String("A") : String("(ignorado)")) +
                                        String(" | Imax=") + (curve->Imax >= 0 ? String(curve->Imax,2) + String("A") : String("(ignorado)")));
    writeSerialComln(String("             Vmin=") + (curve->Vmin >= 0 ? String(curve->Vmin,2) + String("V") : String("(ignorado)")) +
                                        String(" | Vmax=") + (curve->Vmax >= 0 ? String(curve->Vmax,2) + String("V") : String("(ignorado)")));
    writeSerialComln(String("             Pmin=") + (curve->Pmin >= 0 ? String(curve->Pmin,2) + String("W") : String("(ignorado)")) +
                                        String(" | Pmax=") + (curve->Pmax >= 0 ? String(curve->Pmax,2) + String("W") : String("(ignorado)")));
    writeSerialComln(String("  CAUSA    :") +
        (iOverMax  ? String(" I supera IMAX")        : String("")) +
        (iUnderMin ? String(" I por debajo de IMIN")  : String("")) +
        (vOverMax  ? String(" V supera VMAX")         : String("")) +
        (vUnderMin ? String(" V por debajo de VMIN")  : String("")) +
        (pOverMax  ? String(" P supera PMAX")         : String("")) +
        (pUnderMin ? String(" P por debajo de PMIN")  : String("")));

    return true;
}

bool setLimits(int curveId, float Imin, float Imax, float Vmin, float Vmax, float Pmin, float Pmax) {
    int pos = getPosWithId(curveId);
    if(pos < 0) return false;
    curve_t* curve = curveArray[pos];
    if(curve == NULL) return false;

    // Normalizar: cualquier valor negativo se convierte en -1 (ignorado)
    Imax = (Imax < 0) ? -1.0f : Imax;
    Imin = (Imin < 0) ? -1.0f : Imin;
    Vmax = (Vmax < 0) ? -1.0f : Vmax;
    Vmin = (Vmin < 0) ? -1.0f : Vmin;
    Pmax = (Pmax < 0) ? -1.0f : Pmax;
    Pmin = (Pmin < 0) ? -1.0f : Pmin;

    if (Imin >= 0 && Imax >= 0 && Imin >= Imax) {
        writeSerialComln(String("Error setLimits: Imin debe ser menor a Imax"));
        return false;
    }
    if (Vmin >= 0 && Vmax >= 0 && Vmin >= Vmax) {
        writeSerialComln(String("Error setLimits: Vmin debe ser menor a Vmax"));
        return false;
    }
    if (Pmin >= 0 && Pmax >= 0 && Pmin >= Pmax) {
        writeSerialComln(String("Error setLimits: Pmin debe ser menor a Pmax"));
        return false;
    }

    curve->Imax = Imax;
    curve->Imin = Imin;
    curve->Vmax = Vmax;
    curve->Vmin = Vmin;
    curve->Pmax = Pmax;
    curve->Pmin = Pmin;

    writeSerialComln(String("Limites actualizados [Curva ") + String(curveId) + String("]"));
    writeSerialComln(String("  Imin=") + (curve->Imin >= 0 ? String(curve->Imin,2) + String("A") : String("(ignorado)")) +
                     String(" | Imax=") + (curve->Imax >= 0 ? String(curve->Imax,2) + String("A") : String("(ignorado)")));
    writeSerialComln(String("  Vmin=") + (curve->Vmin >= 0 ? String(curve->Vmin,2) + String("V") : String("(ignorado)")) +
                     String(" | Vmax=") + (curve->Vmax >= 0 ? String(curve->Vmax,2) + String("V") : String("(ignorado)")));
    writeSerialComln(String("  Pmin=") + (curve->Pmin >= 0 ? String(curve->Pmin,2) + String("W") : String("(ignorado)")) +
                     String(" | Pmax=") + (curve->Pmax >= 0 ? String(curve->Pmax,2) + String("W") : String("(ignorado)")));

    return true;
}
bool resetLimits(int pin) {
    return setLimits(pin, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f);
}
void printLimits(int curveId) {
    int pos = getPosWithId(curveId);
    if(pos < 0) {
        writeSerialComln(String("Error: No existe curva con id: ") + String(curveId));
        return;
    }
    curve_t* curve = curveArray[pos];
    if(curve == NULL) {
        writeSerialComln(String("Error: Curva invalida"));
        return;
    }

    writeSerialComln(String("=============================="));
    writeSerialComln(String("Limites curva ") + String(curveId));
    writeSerialComln(String("  Imin=") + (curve->Imin >= 0 ? String(curve->Imin,2) + String("A") : String("(ignorado)")) +
                     String(" | Imax=") + (curve->Imax >= 0 ? String(curve->Imax,2) + String("A") : String("(ignorado)")));
    writeSerialComln(String("  Vmin=") + (curve->Vmin >= 0 ? String(curve->Vmin,2) + String("V") : String("(ignorado)")) +
                     String(" | Vmax=") + (curve->Vmax >= 0 ? String(curve->Vmax,2) + String("V") : String("(ignorado)")));
    writeSerialComln(String("  Pmin=") + (curve->Pmin >= 0 ? String(curve->Pmin,2) + String("W") : String("(ignorado)")) +
                     String(" | Pmax=") + (curve->Pmax >= 0 ? String(curve->Pmax,2) + String("W") : String("(ignorado)")));
    writeSerialComln(String("=============================="));
}

void printAllLimits() {
    if(curveArray == NULL) {
        writeSerialComln(String("Error: Array de curvas no inicializado"));
        return;
    }

    int count = getCurveCount();
    if(count == 0) {
        writeSerialComln(String("No hay curvas cargadas en el sistema"));
        return;
    }

    writeSerialComln(String("=============================="));
    writeSerialComln(String("LIMITES DE TODAS LAS CURVAS (") + String(count) + String(" curvas)"));
    writeSerialComln(String("=============================="));

    for(int i = 0; i < curveArraySize; i++) {
        if(curveArray[i] != NULL) {
            printLimits(curveArray[i]->id);
        }
    }
}


// Termina y desasocia la curva del pin (usado al desactivar la carga virtual 5).
void desasociarCurvaDePin(int pin) {
    if (!pinCurvaValido(pin)) return;
    if (pinToCurve[pin] != NULL) {
        endCurve(pinToCurve[pin], pin);
        pinToCurve[pin] = NULL;
    }
}
