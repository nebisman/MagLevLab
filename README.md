# MagLevLab

Firmware de control para el levitador magnético del laboratorio, con una ESP32-S3, y el documento
que explica cómo se diseña y discretiza el controlador.

> **Estado:** el sensor de distancia y el driver de corriente todavía son **funciones simuladas**
> (`definitions.h`). El firmware compila, corre el lazo cada 2 ms e imprime un aviso por el puerto
> serie, pero no lee la distancia real ni mueve corriente por la bobina. Antes de conectarlo a la
> planta hay que reemplazar `setupPeripherals()`, `readDistance()` y `writeCurrent()` por las
> funciones reales.

## Contenido

```
MagLevLab/
├── pd_control_maglev/            PD con filtro derivativo (derivada discretizada con Euler hacia atrás)
│   ├── pd_control_maglev.ino
│   ├── definitions.h             sensor y actuador simulados (reemplazar por los reales)
│   ├── compile_upload_lev.sh     compilar y subir en Linux
│   ├── compile_upload_lev.ps1    compilar y subir en Windows
│   └── compile_upload_lev.bat    lanzador del .ps1 para cmd o doble clic
├── adelanto_control_maglev/      compensador de adelanto discretizado con Tustin
│   └── (los mismos archivos)
└── documentos/pd_adelanto/
    ├── equivalencia_pd_adelanto.tex / .pdf   documento del diseño
    ├── verificacion_pd_adelanto.py           cálculos y verificación numérica
    └── valores.tex, bode_*.dat               generados por el script de Python
```

## Los dos controladores

Los dos firmwares tienen el mismo lazo de control:
- **Lazo:** una tarea de FreeRTOS de prioridad 23 en el núcleo 1, repetida cada $h = 2$ ms.
- **Corriente de la bobina:** el punto de operación (200 mA) más la acción de control, saturada a ±100 mA alrededor de él.
- **Referencia:** 25 mm.

En los dos, el usuario define tres parámetros al comienzo del `.ino` y el resto se calcula solo:

| Parámetro       | Significado                               | Valor por defecto |
|-----------------|-------------------------------------------|-------------------|
| `phi_m`         | margen de fase deseado, en grados         | 50 (dejar fijo)   |
| `frec_cruce_wg` | frecuencia de cruce de ganancia, en rad/s | 53 (ajustar)      |
| `kp` / `k`      | ganancia proporcional                     | 1 (ajustar)       |

El controlador pone su fase máxima, igual a `phi_m`, justo en `frec_cruce_wg`. Para eso se supone
que la planta tiene fase de −180° en esa frecuencia, como el levitador linealizado
$G(s) = K/(s^2 - p^2)$. La ganancia `kp` (o `k`) se ajusta para que el cruce de ganancia caiga en
`frec_cruce_wg`. El valor por defecto es 53 rad/s ≈ 1.7·√(2g/x₀), con x₀ = 20 mm el punto de
operación. Cumple la condición de estabilidad deducida en el documento (ωgc > 41.4 rad/s).

**`pd_control_maglev`**: PD con filtro derivativo

$$C(s) = k_p + \frac{k_d\, s}{(k_d/N)\, s + 1},\qquad
k_d = \frac{2 k_p \tan\varphi_m}{\omega_{gc}},\qquad
N = \frac{2 k_p \sin\varphi_m}{1 - \sin\varphi_m}$$

La parte proporcional actúa sobre `beta*reference - y` y la derivativa solo sobre `y`. La derivada
se discretiza con Euler hacia atrás.

**`adelanto_control_maglev`**: compensador de adelanto equivalente

$$C'(s) = k\,\frac{aTs + 1}{Ts + 1},\qquad a = \frac{1 + \sin\varphi_m}{1 - \sin\varphi_m},\qquad
T = \frac{1}{\omega_{gc}\sqrt a}$$

Se discretiza con la transformación bilineal (Tustin) en forma de estado, con entrada $y[n]$ y
salida $w[n]$:

$$x[n+1] = A_d\, x[n] + B_d\, y[n],\qquad w[n] = C_d\, x[n] + D_d\, y[n],\qquad
u[n] = k\beta\, r[n] - w[n]$$

Tustin conserva la fase en el cruce (50° en ωgc = 53 rad/s), mientras que Euler hacia atrás pierde
unos 2.3°. Como el estado solo depende de $y$, la saturación de la corriente no produce windup.

## Compilar y subir

Los scripts usan [arduino-cli](https://arduino.github.io/arduino-cli/). Si falta, lo instalan junto
con el core `esp32:esp32` 3.3.7 y las librerías del sketch; luego compilan, suben y abren el
monitor serie a 115200 baud. Cada carpeta tiene sus propios scripts, que compilan el sketch de esa
carpeta.

**Linux**

```bash
cd adelanto_control_maglev
./compile_upload_lev.sh              # detecta el puerto automáticamente
./compile_upload_lev.sh /dev/ttyACM0 # usa el puerto indicado
./compile_upload_lev.sh -c           # solo compila
./compile_upload_lev.sh -i           # solo instala arduino-cli, el core y las librerías
```

**Windows**: doble clic en `compile_upload_lev.bat`, o desde `cmd`:

```bat
cd adelanto_control_maglev
compile_upload_lev.bat
```

Acepta las mismas opciones que en Linux: un puerto (`compile_upload_lev.bat COM3`), `-c`, `-i` y
`-h`. En Windows, arduino-cli se instala en `%LOCALAPPDATA%\Programs\arduino-cli`. Si ya está instalado
Arduino IDE 2, se usa el arduino-cli que trae el IDE.

**Placa.** Por defecto la placa es la **Waveshare ESP32-S3-Zero**
(`esp32:esp32:waveshare_esp32_s3_zero`), que envía `Serial` por el USB nativo. Para una ESP32-S3
con conversor USB-serie (CH340, CP2102) se cambia la placa con la variable `FQBN`:

```bash
FQBN=esp32:esp32:esp32s3 ./compile_upload_lev.sh
```

En Windows (cmd):

```bat
set FQBN=esp32:esp32:esp32s3
compile_upload_lev.bat
```

**Si la subida falla**:
1. Cierre cualquier otro monitor serie que tenga el puerto abierto.
2. Ponga la placa en modo descarga a mano: mantenga presionado BOOT, presione y suelte RESET, suelte BOOT, y vuelva a intentar.

En Windows, si la placa con CH340 no aparece como puerto COM, falta el driver del conversor.

**Librerías.** Cuando se agreguen el sensor y el actuador reales, sus librerías se declaran en la
lista `LIBRERIAS` del `.sh` y `$Librerias` del `.ps1` (formato `"Nombre@version"`). Los scripts
las instalan si faltan.


