#include <definitions.h>

/* *************************************************************************
*  Control de adelanto del levitador magnetico, discretizado con Tustin
*
*  Controlador continuo:   C'(s) = k (a T s + 1) / (T s + 1)
*  Controlador discreto (transformacion bilineal, ver documentos/pd_adelanto):
*      w[n]   = Cd x[n] + Dd y[n]        salida del controlador
*      x[n+1] = Ad x[n] + Bd y[n]        estado (y filtrada, ganancia 1 en continua)
*  Senal de control:
*      u[n] = k beta r[n] - w[n]         desviacion respecto al punto de operacion
*      i[n] = op_current + u[n]          corriente de la bobina, saturada
***************************************************************************/


// Parametros del lazo de control

const float h = 0.002;                          // tiempo de muestreo en segundos
const float op_current = 200;                   // corriente de operacion en mA
const float delta = 100;                        // cuanto se mueve la corriente desde el punto de operacion
const float max_current = op_current + delta;   // valor maximo de la senal de control
const float min_current = op_current - delta;   // valor minimo de la senal de control


// variables del lazo de control
float reference = 25;   // distancia de referencia en mm
float beta = 1;         // peso de la referencia, dejar en 1
float y;                // distancia medida en mm
float w;                // salida del controlador w[n]
float u;                // senal de control u[n] en mA (desviacion)
float current;          // corriente pedida en mA
float current_sat;      // corriente saturada en mA


// ---- parametros que define el usuario ----
constexpr float phi_m = 50.0;          // margen de fase deseado, dejar fijo
constexpr float frec_cruce_wg = 53.0;  // (AJUSTAR) alrededor de 1.7*sqrt(2g/x0) = 1.7*31.3 = 53 rad/s, con g = 9.81 m/s^2 y x0 = 0.020 m (20 mm, el punto de operacion)
constexpr float k = 1.0;               // constante proporcional (AJUSTAR)

static_assert(k > 0.0, "k debe ser positiva");
static_assert(phi_m > 0.0 && phi_m < 90.0, "phi_m debe estar entre 0 y 90 grados");
static_assert(frec_cruce_wg > 0.0, "frec_cruce_wg debe ser positiva");


// ---- calculados a partir de k, phi_m y frec_cruce_wg (no modificar) ----
// adelanto continuo
const float sin_phi = sin(phi_m * DEG_TO_RAD);
const float a = (1 + sin_phi) / (1 - sin_phi);           // cociente del adelanto
const float T = 1 / (frec_cruce_wg * sqrt(a));           // constante de tiempo en s
// representacion de estado discreta (Tustin):
//   Ad = (2T - h)/(2T + h), Bd = 2h/(2T + h), Cd = -2kT(a - 1)/(2T + h), Dd = k(2aT + h)/(2T + h)
// Bd y Dd se calculan como 1 - Ad y k - Cd, que es lo mismo, para que en float se cumpla
// exactamente la ganancia en continua (x = y y w = k*y en estado estacionario)
const float Ad = (2*T - h) / (2*T + h);
const float Bd = 1 - Ad;
const float Cd = -2*k*T*(a - 1) / (2*T + h);
const float Dd = k - Cd;


void setup() {
    // iniciamos los perifericos (sensor de distancia y driver de corriente)
    setupPeripherals();


    // tarea de control de la maxima prioridad en el nucleo 1
    xTaskCreatePinnedToCore(
            controlTask,         // nombre de la rutina
            "adelanto controller",
            8192,
            NULL,
            23,                  // prioridad de la tarea (0-24), siendo 24 la mas critica
            NULL,
            CORE_1
    );
}


/* *************************************************************************
*                     FUNCION CRITICA DE CONTROL
***************************************************************************/

static void controlTask(void *pvParameters) {

    // periodo de la tarea: h en milisegundos (un tick de FreeRTOS es 1 ms)
    const TickType_t taskInterval = pdMS_TO_TICKS(lroundf(1000*h));

    float x = 0;              // estado del controlador x[n]
    bool primera = true;

    TickType_t xLastWakeTime = xTaskGetTickCount();

    for (;;) {
        // leemos la distancia actual
        y = readDistance(current_sat);

        // arranque sin salto: x[0] = y[0], asi la primera salida es w[0] = k*y[0]
        if (primera) {
            x = y;
            primera = false;
        }

        // controlador de adelanto discreto; w[n] depende de y[n], por eso va antes de actualizar x
        w = Cd*x + Dd*y;                      // salida del controlador w[n]
        u = k*beta*reference - w;             // senal de control u[n]

        // corriente de la bobina: punto de operacion mas la desviacion, saturada
        current = op_current + u;
        current_sat = constrain(current, min_current, max_current);
        writeCurrent(current_sat);

        // actualizamos el estado; x solo depende de y, asi que la saturacion no produce windup
        x = Ad*x + Bd*y;                      // estado x[n+1]

        // la tarea es critica: esperamos exactamente taskInterval antes de repetirla
        vTaskDelayUntil(&xLastWakeTime, taskInterval);
    }
}


void loop() {
    vTaskDelete(NULL);
}
