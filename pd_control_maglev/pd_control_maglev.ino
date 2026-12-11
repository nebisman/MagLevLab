#include <definitions.h>


// Parametros del lazo de  control

const float h = 0.002;  // tiempo de muestreo en segundos
const float op_current = 200;  // corriente de operación mA, ud sabe cual es
const float delta = 100; //que tanto nos vamos a mover en corriente desde el punto de operación en mA, para que el controlador no pida corrientes negativas ni muy altas
const float max_current = op_current  + delta; // valor máximo de la señal de control
const float min_current  = op_current  - delta; // valor mínimo de la señal de control




// variables del lazo de control
float reference = 25; // distancia en mm
float y; // distancia
float current; //accion de control corriente
float current_sat; // señal de control en corriente saturadaa
float beta =1; // ganancia de la referencia, dejar en 1. 

// constantes del controlador PID continuas
//
//   C(s) = kp + kd*s / ((kd/N)*s + 1)
//
// El usuario define el margen de fase phi_m, la frecuencia de cruce de ganancia
// frec_cruce_wg y kp; kd y N se calculan solos para que el PD aporte su fase
// maxima, igual a phi_m, justo en frec_cruce_wg.


// ---- parametros que define el usuario ----
constexpr float phi_m = 50.0;          // margen de fase deseado, dejar fijo
constexpr float frec_cruce_wg = 53.0;  // (AJUSTAR) alrededor de 1.7*sqrt(2g/x0) = 1.7*31.3 = 53 rad/s, con g = 9.81 m/s^2 y x0 = 0.020 m (20 mm, el punto de operación)
constexpr float kp = 1.0;              // constante proporcional (AJUSTAR)




static_assert(phi_m > 0.0 && phi_m < 90.0, "phi_m debe estar entre 0 y 90 grados");
static_assert(frec_cruce_wg > 0.0, "frec_cruce_wg debe ser positiva");
static_assert(kp > 0.0, "kp debe ser positiva");

// ---- calculados a partir de phi_m, frec_cruce_wg y kp (no modificar) ----
const float phi_rad = phi_m * DEG_TO_RAD;
float kd = 2.0 * kp * tan(phi_rad) / frec_cruce_wg;           // constante derivativa
float N  = 2.0 * kp * sin(phi_rad) / (1.0 - sin(phi_rad));    // N = kp*(a - 1); polo del filtro en N/kd = wg*sqrt(a)
float ki = 0.0; // No poner solo cuando ya le tengamos el tiro





void setup() {
    // iniciamos los perifericos (encoder, led, pwm)
    setupPeripherals();
    
    // Asi definimos la tarea de control, de la máxima prioridad en el nucleo 1
    xTaskCreatePinnedToCore(
            controlTask, // nombre de la rutina
            "simple PID controller",
            8192,
            NULL,
            23, // prioridad de la tarea (0-24) , siendo 24 la prioridad más critica      
            NULL,
            CORE_1
    );  
    

}


/* *************************************************************************
*                     FUNCION CRITICA DE CONTROL
***************************************************************************/ 


static void controlTask(void *pvParameters) {

    // Aqui configuro cada cuanto se repite la tarea

    const TickType_t taskInterval = 1000*h;  // repetimos la tarea cada tiempo de muestreo en milisegundos = 1000*0.002 = 2 ms
     


  // constantes del controlador PID discretas
    float bi = ki*h;
    float ad = kd/(N*(kd/N + h));
    float bd = kd/(kd/N + h);;      //scaled integral constant
    const float br = 1/0.99; //antiwindup constant
    float P;       //  proportional action
    float D = 0;       //  derivative action


 /** state variables for the PID */
    static float y_ant = 0;      //  past output
    //static float I = 0;          // Integral action
    bool primera = true;         // primera iteracion del lazo

    TickType_t xLastWakeTime = xTaskGetTickCount();

    // prototipo de una tarea repetitiva
    for (;;) {

       // leemos el cambio en el encoder y lo sumamos a la referencia
       // reference = readPot(); hacer una función que retorne la distancia en mm medida desde un slider cuando ya haya funcionado

       // leemos la distancia actual
       y = readDistance(current_sat);

       // arranque sin salto: y_ant = y[0], asi la accion derivativa empieza en cero; con y_ant = 0
       // la primera muestra daria D = -bd*y[0], unos -127 mA con los valores por defecto
       if (primera) {
           y_ant = y;
           primera = false;
       }

       P = kp*(beta*reference - y); // proportional actions
       D =  ad*D - bd*(y - y_ant); // derivative action
       current =  P + D  + op_current; // control signal
        
       //saturated control signal
       current_sat =  constrain(current, min_current, max_current);
       writeCurrent(current_sat);

        // updating integral action    
        //I = I + bi * (reference - y) + br * (usat - u); No poner solo cuando ya le tengamos el tiro
        
        // updating output
        y_ant = y;

       // la tarea es crítica entonces esperamos exactamente taskInterval ms antes de activarla nuevamente
       vTaskDelayUntil(&xLastWakeTime, taskInterval);
    }

}





void loop() {
    vTaskDelete(NULL);
}
