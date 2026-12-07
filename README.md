# Termostato con consola UART — STM32 Nucleo-L476RG

Proyecto final de **Estructuras Computacionales** (Universidad Nacional de Colombia, Sede Manizales).
Autor: Santiago Vanegas Yépez · Diciembre de 2026

Firmware bare-metal (acceso directo a registros, sin HAL) que mide la temperatura, controla un
ventilador con PWM y se configura desde el computador por UART.

## 1\. Problema y funcionamiento

Mantener una temperatura objetivo exige medir, decidir y actuar de forma continua, y poder cambiar los
parámetros sin recompilar. El sistema:

1. **Mide** la temperatura con un LM35 (ADC de 12 bits, promedio de 16 lecturas) o con el sensor interno del chip.
2. **Controla** un ventilador de 5 V por PWM, en modo **AUTO** (todo o nada con histéresis) o **MANUAL** (ciclo útil fijo).
3. **Se configura por UART** con comandos de texto y responde con el estado completo.
4. **Reacciona a eventos**: el botón B1 alterna AUTO y MANUAL; si el sensor da una lectura imposible tres veces seguidas, entra en **FAULT** y pone el ventilador al 100 %.

```
LM35 (A0) → ADC1 → Control (AUTO/MAN + histéresis) → TIM3 PWM (D12) → transistor NPN → ventilador 5 V
                                  ↕ USART2 (115200 8N1, USB ST-LINK) ↕ PC (YAT)
                  Botón B1 (PC13)      LED verde (PA8)      LED rojo (PA9)      LD2 (PA5)
```

## 2\. Hardware

|Componente|Conexión|
|-|-|
|LM35, pata + / salida / pata −|5V / **A0 (PA0)** / GND|
|Resistencia 1 kΩ|de **D12 (PA6)** a la base del transistor NPN|
|Transistor NPN|emisor a GND, colector al cable negro del ventilador|
|Ventilador 5 V (100 mA)|cable rojo a 5V, cable negro al colector|
|Diodo 1N4007|en paralelo con el ventilador (raya hacia 5V)|
|LED verde + 330 Ω|**D7 (PA8)** (encendido = modo AUTO)|
|LED rojo + 330 Ω|**D8 (PA9)** (ventilador activo; parpadea en FAULT)|
|Botón de usuario B1|PC13 (en la placa)|
|LD2|PA5 (latido del superloop)|

## 3\. Arquitectura del firmware

Estructura de la plantilla del curso: **SysTick a 1 ms**, **superloop** y **máquinas de estados sin bloqueos**,
en tres capas.

|Capa|Contenido|
|-|-|
|`APP\_`|`APP\_Cmd\_Update`, `APP\_Button\_Update`, `APP\_Temp\_Update`, `APP\_Control\_Update`, `APP\_Report\_Update`, `APP\_Heartbeat\_Update`, `APP\_Indicators\_Update`|
|`DRV\_`|`DRV\_STK\_\*` (SysTick), `DRV\_UART2\_\*`, `DRV\_ADC1\_\*`, `DRV\_PWM\_\*` (TIM3)|
|`BSP\_`|`BSP\_GPIO\_Init`, `BSP\_LD2/LedGreen/LedRed\_Write`, `BSP\_Button\_Pressed`, `BSP\_RawToDeciC`|

### Reloj y tick

* Tras el reset el micro corre con el **MSI a 4 MHz**; `SYSCLK\_HZ = 4000000`.
* SysTick: `LOAD = 3999`, fuente = reloj del procesador, interrupción activa. Cuenta hacia abajo:
f = 4 MHz / (3999 + 1) = **1 kHz** (una interrupción por milisegundo).
* La ISR solo incrementa `systick\_ms`.

### Periféricos

|Periférico|Configuración|Pines|
|-|-|-|
|SysTick|LOAD = 3999, interrupción|—|
|USART2|115200 8N1, BRR = 35 (error ≈ 0,8 %), interrupción de recepción (RXNE)|PA2 (TX), PA3 (RX)|
|ADC1|12 bits, canal 5 (LM35) o canal 17 (sensor interno), 247,5 ciclos, promedio de 16|PA0 (A0)|
|TIM3|PSC = 3 (1 MHz), ARR = 999 (1 kHz), PWM modo 1 en CH1|PA6 (D12)|
|GPIO|salidas con BSRR; B1 como entrada|PA5, PA8, PA9, PC13|

Detalle propio de la serie L4: para leer un pin analógico hay que activar `GPIOA\_ASCR`.

### Concurrencia

* Cada tarea compara `now - last\_tick` con su período (resta sin signo: correcta aunque el contador se desborde).
* **Transmisión sin bloqueo**: `DRV\_UART2\_Write` encola en un buffer circular y `DRV\_UART2\_TxService` envía un byte por vuelta del superloop.
* **Recepción por interrupción**: `USART2\_IRQHandler` guarda cada byte en un buffer circular de 64 bytes; `APP\_Cmd\_Update` arma las líneas.
* **ADC sin bloqueo**: se arranca la conversión en una vuelta y se revisa `EOC` en la siguiente.
* **Decisión técnica**: con recepción por polling se perdían bytes (el programa compilado sin optimizar tardaba más por vuelta que un byte a 115200) y `SENSOR INT` llegaba incompleto. Se pasó a interrupción RXNE con buffer circular.

## 4\. Comandos por UART (115200 8N1, fin de línea CR o LF; no distingue mayúsculas)

|Comando|Efecto|
|-|-|
|`GET`|Estado completo|
|`SET v`|Temperatura objetivo, 0.0 a 100.0 °C|
|`HYST v`|Histéresis, 0.1 a 10.0 °C|
|`MODE AUTO` / `MODE MAN`|Modo de operación|
|`FAN n`|Ciclo útil manual, 0 a 100 % (pasa a MANUAL)|
|`PERIOD ms`|Período de medición, 100 a 5000 ms|
|`REPORT ms`|Período del reporte, 0 a 10000 ms (0 = apagado)|
|`SENSOR LM35` / `SENSOR INT`|Fuente de temperatura|
|`HELP`|Lista de comandos|

Cada comando válido responde `OK`; uno inválido responde `ERR ...`.
Línea de estado: `T=27.4 SP=30.0 H=1.0 MODE=AUTO FAN=0 SRC=LM35 PER=500`.

## 5\. Parámetros que se pueden modificar (arriba de `main.c`)

`UART\_BAUD`, `PWM\_HZ`, `AVG\_SAMPLES`, `AUTO\_DUTY`, `FAULT\_DUTY`, `FAULT\_LIMIT`, `TEMP\_MIN\_VALID`,
`TEMP\_MAX\_VALID`, `BTN\_DEBOUNCE\_MS`, `LED\_PERIOD\_MS`. En tiempo de ejecución: setpoint, histéresis,
modo, ciclo útil y períodos, por comandos.

## 6\. Cómo compilar y probar

1. En STM32CubeIDE: *File → New → STM32 Project*, placa **NUCLEO-L476RG**, tipo **Empty**.
2. Reemplazar todo `Core/Src/main.c` por el `main.c` de este repositorio y compilar.
Si aparece `multiple definition of SysTick\_Handler`, borrar esa función en `stm32l4xx\_it.c`.
No llamar a `HAL\_Init` ni a `SystemClock\_Config`: el código asume el reloj de 4 MHz.
3. Cargar en la placa y abrir una terminal serial (YAT) en el puerto de la ST-LINK, 115200 8N1.
4. Debe aparecer `Termostato listo. Escribe HELP`.

## 7\. Pruebas y resultados

|N.º|Prueba|Entrada|Esperado|Resultado|
|-|-|-|-|-|
|1|Sensor interno|`SENSOR INT`, `GET`|`OK` y línea de estado|Pasó: T = 19,3 °C estable|
|2|Modo manual|`FAN 50`, `FAN 0`|`MODE=MAN`, `FAN=50`, luego 0|Pasó|
|3|AUTO enciende|`MODE AUTO`, `SET 20`|`FAN=100`|Pasó|
|4|AUTO apaga|`SET 40`|`FAN=0`|Pasó|
|5|Evento: botón|pulsar B1|alterna AUTO y MAN|Pasó|
|6|Límite: sensor sin señal|A0 desconectado|`MODE=FAULT`, `FAN=100`|Pasó: T = 0,0|
|7|Límite: comando inválido|`modo auto`|`ERR comando desconocido`|Pasó|

Evidencia (capturas de YAT) en la carpeta `docs/`.

## 8\. Limitaciones conocidas

* La lectura del LM35 tiene ruido de unos ±1,5 °C. Con una histéresis de 1 °C el ventilador conmuta con el ruido; se recomienda `HYST 3` o un condensador de 100 nF entre A0 y GND.
* El LM35 mostró lecturas inestables, atribuidas a ruido y a la tierra compartida con el ventilador. Se usó el sensor interno como respaldo. Mejoras: condensador de 100 nF en A0 y GND independiente para el sensor.
* Control todo o nada (sin PID).

