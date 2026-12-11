
// libreria de manejo de LEDS



// definición de los nucleos en el esp32

#define CORE_0 0   // nucleo base usado por algunas tareas procesador
#define CORE_1 1   // nucleo para el usuario, poner aqui las tareas críticas





/* *************************************************************************
*      FUNCIONES DUMMY DEL SENSOR Y DEL ACTUADOR (reemplazar por las reales)
*
* Permiten compilar y correr el lazo de control sin el hardware. No leen
* ningun sensor ni mueven corriente por la bobina.
***************************************************************************/

// distancia simulada: valor nominal mas una oscilacion lenta, para ver
// actuar la parte proporcional y la derivativa del controlador
const float DUMMY_DISTANCE_MM  = 25.0;  // distancia nominal en mm
const float DUMMY_AMPLITUDE_MM = 1.0;   // amplitud de la oscilacion en mm (0 = distancia constante)
const float DUMMY_FREQ_HZ      = 1.0;   // frecuencia de la oscilacion en Hz

// ultima corriente que pidio el controlador, para poder imprimirla al depurar
volatile float dummyLastCurrent = 0;


// DUMMY: aqui van la configuracion del sensor de distancia y del driver de corriente
void setupPeripherals(void){
    Serial.begin(115200);
    delay(500);
    Serial.println("ATENCION: sensor y actuador simulados (funciones dummy de definitions.h)");
}


// DUMMY: debe devolver la distancia medida en mm. Recibe la corriente actual
// en mA porque asi la llama el lazo de control; el dummy no la usa.
float readDistance(float current_mA){
    (void) current_mA;
    float t = micros() * 1e-6;  // tiempo en segundos
    return DUMMY_DISTANCE_MM + DUMMY_AMPLITUDE_MM * sin(TWO_PI * DUMMY_FREQ_HZ * t);
}


// DUMMY: debe fijar la corriente de la bobina en mA. El dummy solo la guarda.
void writeCurrent(float current_mA){
    dummyLastCurrent = current_mA;
}
