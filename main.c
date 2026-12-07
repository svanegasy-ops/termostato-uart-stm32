/* ===========================================================================
 * PROYECTO : Termostato con consola UART (Estructuras Computacionales)
 * Placa    : STM32 Nucleo-L476RG, reloj por defecto MSI = 4 MHz
 * Función  : mide temperatura (LM35 en ADC o sensor interno), controla un
 *            ventilador con PWM (AUTO con histéresis o MANUAL) y se configura
 *            por UART con comandos de texto.
 * Estilo   : bare-metal por registros, SysTick 1 ms, superloop, FSM sin
 *            bloqueos, capas BSP_ / DRV_ / APP_.
 *
 * CONEXIONES (Nucleo-64, conectores Arduino):
 *   LM35  : pata + a 5V, pata - a GND, salida (centro) a A0 (PA0)
 *   Ventilador: + a 5V ; - al colector del NPN ; emisor a GND
 *               PA6 (D12) -> resistencia 1 kOhm -> base del NPN
 *               diodo 1N4007 en paralelo con el ventilador (raya hacia +5V)
 *   LED verde : PA8 (D7) -> 330 Ohm -> LED -> GND   (encendido = modo AUTO)
 *   LED rojo  : PA9 (D8) -> 330 Ohm -> LED -> GND   (ventilador activo / falla)
 *   LD2 (PA5) : latido del superloop      B1 (PC13): cambia AUTO <-> MANUAL
 *   UART      : USART2 (PA2/PA3) -> USB de la ST-LINK, 115200 8N1
 * =========================================================================== */

#include <stdint.h>                                    /* tipos de ancho fijo: uint32_t, int32_t, ... */

/* ---------------------------- Utilidades de registro ---------------------- */
#define REG32(addr)   (*(volatile uint32_t *)(addr))   /* acceso a un registro de 32 bits en la dirección addr */
#define REG16(addr)   (*(volatile uint16_t *)(addr))   /* acceso a una posición de 16 bits (calibración de fábrica) */

/* ---------------------------- Parámetros del sistema ---------------------- */
#define SYSCLK_HZ        4000000UL                     /* reloj del sistema tras el reset: MSI = 4 MHz */
#define TICK_HZ          1000UL                        /* frecuencia deseada del tick: 1 kHz = 1 ms */
#define STK_RELOAD_1MS   ((SYSCLK_HZ / TICK_HZ) - 1UL) /* recarga del SysTick: 4000 - 1 = 3999 */

/* ---------------------------- Parámetros modificables --------------------- */
#define UART_BAUD         115200UL                     /* velocidad de la UART en baudios */
#define PWM_HZ            1000UL                       /* frecuencia del PWM del ventilador en Hz */
#define AVG_SAMPLES       16U                          /* conversiones del ADC que se promedian en cada medición */
#define VDDA_MV           3300UL                       /* tensión analógica real de la Nucleo en mV */
#define AUTO_DUTY         100U                         /* ciclo útil (%) del ventilador cuando AUTO lo enciende */
#define FAULT_DUTY        100U                         /* ciclo útil (%) de seguridad si falla el sensor */
#define FAULT_LIMIT       3U                           /* lecturas inválidas seguidas para declarar falla */
#define TEMP_MIN_VALID    50                           /* temperatura mínima válida en décimas de grado (5.0 C) */
#define TEMP_MAX_VALID    1100                         /* temperatura máxima válida en décimas de grado (110.0 C) */
#define BTN_DEBOUNCE_MS   20UL                         /* tiempo de antirrebote del botón en ms */
#define LED_PERIOD_MS     500UL                        /* medio período del latido de LD2 en ms */

/* ---------------------------- Mapa de registros: SysTick ------------------ */
#define STK_BASE         0xE000E010UL                  /* base del SysTick (núcleo Cortex-M4) */
#define STK_CTRL         REG32(STK_BASE + 0x00UL)      /* control: habilitar, interrupción, fuente de reloj */
#define STK_LOAD         REG32(STK_BASE + 0x04UL)      /* valor de recarga del contador */
#define STK_VAL          REG32(STK_BASE + 0x08UL)      /* valor actual del contador */

/* ---------------------------- Mapa de registros: RCC ---------------------- */
#define RCC_BASE         0x40021000UL                  /* base del controlador de reloj y reset */
#define RCC_AHB2ENR      REG32(RCC_BASE + 0x4CUL)      /* reloj de periféricos del bus AHB2 (GPIO, ADC) */
#define RCC_APB1ENR1     REG32(RCC_BASE + 0x58UL)      /* reloj de periféricos del bus APB1 (TIM3, USART2) */
#define RCC_CCIPR        REG32(RCC_BASE + 0x88UL)      /* selección de reloj de periféricos (ADC, UART) */

/* ---------------------------- Mapa de registros: GPIO --------------------- */
#define GPIOA_BASE       0x48000000UL                  /* base del puerto A */
#define GPIOA_MODER      REG32(GPIOA_BASE + 0x00UL)    /* modo de pin: 00 entrada, 01 salida, 10 alterna, 11 analógico */
#define GPIOA_BSRR       REG32(GPIOA_BASE + 0x18UL)    /* set/reset atómico: bits 0-15 a 1, bits 16-31 a 0 */
#define GPIOA_AFRL       REG32(GPIOA_BASE + 0x20UL)    /* función alterna de los pines 0 a 7 (4 bits por pin) */
#define GPIOA_ASCR       REG32(GPIOA_BASE + 0x2CUL)    /* conecta el pin analógico al ADC (propio de la serie L4) */
#define GPIOC_BASE       0x48000800UL                  /* base del puerto C */
#define GPIOC_MODER      REG32(GPIOC_BASE + 0x00UL)    /* modo de pin del puerto C */
#define GPIOC_IDR        REG32(GPIOC_BASE + 0x10UL)    /* lectura de las entradas del puerto C */

/* ---------------------------- Mapa de registros: USART2 ------------------- */
#define USART2_BASE      0x40004400UL                  /* base de la USART2 (conectada a la ST-LINK) */
#define USART2_CR1       REG32(USART2_BASE + 0x00UL)   /* control 1: UE, RE, TE */
#define USART2_BRR       REG32(USART2_BASE + 0x0CUL)   /* divisor de baudios */
#define USART2_ISR       REG32(USART2_BASE + 0x1CUL)   /* estado: ORE, RXNE, TXE */
#define USART2_ICR       REG32(USART2_BASE + 0x20UL)   /* limpieza de banderas */
#define USART2_RDR       REG32(USART2_BASE + 0x24UL)   /* dato recibido */
#define USART2_TDR       REG32(USART2_BASE + 0x28UL)   /* dato a transmitir */
#define NVIC_ISER1       REG32(0xE000E104UL)           /* habilita interrupciones 32 a 63 del NVIC (USART2 es la 38) */

/* ---------------------------- Mapa de registros: ADC1 --------------------- */
#define ADC1_BASE        0x50040000UL                  /* base del ADC1 */
#define ADC1_ISR         REG32(ADC1_BASE + 0x00UL)     /* estado: ADRDY (listo), EOC (fin de conversión) */
#define ADC1_CR          REG32(ADC1_BASE + 0x08UL)     /* control: ADEN, ADSTART, ADCAL, ADVREGEN, DEEPPWD */
#define ADC1_SMPR1       REG32(ADC1_BASE + 0x14UL)     /* tiempo de muestreo de los canales 0 a 9 */
#define ADC1_SMPR2       REG32(ADC1_BASE + 0x18UL)     /* tiempo de muestreo de los canales 10 a 18 */
#define ADC1_SQR1        REG32(ADC1_BASE + 0x30UL)     /* secuencia: longitud y primer canal */
#define ADC1_DR          REG32(ADC1_BASE + 0x40UL)     /* resultado de la conversión (leerlo limpia EOC) */
#define ADC_COMMON_CCR   REG32(0x50040300UL + 0x08UL)  /* config. común de los ADC: TSEN habilita el sensor interno */

/* ---------------------------- Mapa de registros: TIM3 (PWM) --------------- */
#define TIM3_BASE        0x40000400UL                  /* base del temporizador TIM3 (16 bits) */
#define TIM3_CR1         REG32(TIM3_BASE + 0x00UL)     /* control 1: CEN (habilitar), ARPE (recarga con buffer) */
#define TIM3_EGR         REG32(TIM3_BASE + 0x14UL)     /* generación de eventos: UG fuerza la actualización */
#define TIM3_CCMR1       REG32(TIM3_BASE + 0x18UL)     /* modo del canal 1: PWM modo 1 */
#define TIM3_CCER        REG32(TIM3_BASE + 0x20UL)     /* habilitación de la salida del canal 1 */
#define TIM3_PSC         REG32(TIM3_BASE + 0x28UL)     /* preescalador del temporizador */
#define TIM3_ARR         REG32(TIM3_BASE + 0x2CUL)     /* valor de recarga: fija el período del PWM */
#define TIM3_CCR1        REG32(TIM3_BASE + 0x34UL)     /* valor de comparación: fija el ciclo útil */

/* ---------------------------- Calibración de fábrica del sensor interno --- */
#define TS_CAL1_ADDR     0x1FFF75A8UL                  /* lectura a 30 C con VDDA = 3.0 V (grabada en fábrica) */
#define TS_CAL2_ADDR     0x1FFF75CAUL                  /* lectura a 130 C con VDDA = 3.0 V (grabada en fábrica) */

/* ---------------------------- Variables globales -------------------------- */
static volatile uint32_t systick_ms = 0;               /* milisegundos transcurridos; volatile porque la ISR lo modifica */

/* ---------------------------- Interrupción del SysTick -------------------- */
void SysTick_Handler(void)                             /* se ejecuta cada 1 ms */
{
    systick_ms++;                                      /* única tarea de la ISR: contar un milisegundo */
}

/* ---------------------------- SystemInit vacío ---------------------------- */
__attribute__((weak)) void SystemInit(void)            /* lo llama el arranque antes de main; débil (weak) para no chocar con el de CubeIDE; vacío para no tocar el reloj */
{
}

/* ---------------------------- Tipos y estado de la aplicación ------------- */
typedef enum { MODE_AUTO = 0, MODE_MANUAL } Mode_t;    /* modos de operación pedidos por el usuario */
typedef enum { SRC_LM35 = 0, SRC_INTERNAL } Source_t;  /* fuente de temperatura: LM35 externo o sensor interno */

static Mode_t   user_mode      = MODE_AUTO;            /* modo actual (cambia con B1 o con el comando MODE) */
static Source_t temp_source    = SRC_LM35;             /* sensor en uso (cambia con el comando SENSOR) */
static int32_t  setpoint_dc    = 300;                  /* temperatura objetivo en décimas de grado (30.0 C) */
static int32_t  hyst_dc        = 10;                   /* histéresis en décimas de grado (1.0 C) */
static uint32_t manual_duty    = 50;                   /* ciclo útil (%) en modo MANUAL */
static uint32_t sample_ms      = 500;                  /* período de medición en ms */
static uint32_t report_ms      = 1000;                 /* período del reporte por UART en ms (0 = apagado) */
static int32_t  temp_deci_c    = 0;                    /* última temperatura medida en décimas de grado */
static uint8_t  temp_valid     = 0;                    /* 1 cuando ya existe al menos una medición */
static uint8_t  temp_new       = 0;                    /* 1 cuando hay una medición nueva sin procesar */
static uint8_t  fault_cnt      = 0;                    /* lecturas inválidas consecutivas */
static uint8_t  fan_on_auto    = 0;                    /* estado del ventilador decidido por el modo AUTO */
static uint32_t fan_duty       = 0;                    /* ciclo útil (%) aplicado al ventilador */

/* =========================== Funciones puras (texto y números) ============ */
/* BEGIN_PURE */
static uint8_t str_eq(const char *a, const char *b)    /* compara dos cadenas; devuelve 1 si son iguales */
{
    while ((*a != '\0') && (*b != '\0'))               /* mientras ninguna termine */
    {
        if (*a != *b) { return 0; }                    /* un carácter distinto: no son iguales */
        a++;                                           /* siguiente carácter de a */
        b++;                                           /* siguiente carácter de b */
    }
    return (uint8_t)(*a == *b);                        /* iguales solo si ambas terminaron a la vez */
}

static char *put_str(char *p, const char *s)           /* copia s al final de p y devuelve la nueva posición */
{
    while (*s != '\0') { *p++ = *s++; }                /* copia carácter por carácter */
    return p;                                          /* posición donde seguir escribiendo */
}

static char *put_uint(char *p, uint32_t v)             /* escribe un entero sin signo en decimal */
{
    char tmp[10];                                      /* dígitos en orden inverso */
    uint8_t n = 0;                                     /* cantidad de dígitos */
    do { tmp[n++] = (char)('0' + (v % 10U)); v /= 10U; } while (v > 0U); /* extrae dígitos del menos al más significativo */
    while (n > 0U) { *p++ = tmp[--n]; }                /* los escribe en el orden correcto */
    return p;                                          /* posición donde seguir escribiendo */
}

static char *put_deci(char *p, int32_t d)              /* escribe décimas como "27.4" o "-3.5" */
{
    uint32_t m;                                        /* valor absoluto en décimas */
    if (d < 0) { *p++ = '-'; m = (uint32_t)(-d); }     /* con signo negativo */
    else       { m = (uint32_t)d; }                    /* sin signo */
    p = put_uint(p, m / 10U);                          /* parte entera */
    *p++ = '.';                                        /* punto decimal */
    *p++ = (char)('0' + (m % 10U));                    /* una décima */
    return p;                                          /* posición donde seguir escribiendo */
}

static uint8_t parse_uint(const char *s, uint32_t *out) /* convierte "123" a entero; devuelve 1 si es válido */
{
    uint32_t v = 0;                                    /* acumulador */
    if (*s == '\0') { return 0; }                      /* cadena vacía: inválido */
    while (*s != '\0')                                 /* recorre la cadena */
    {
        if ((*s < '0') || (*s > '9')) { return 0; }    /* carácter no numérico: inválido */
        v = (v * 10U) + (uint32_t)(*s - '0');          /* agrega el dígito */
        if (v > 100000UL) { return 0; }                /* evita desbordes con números absurdos */
        s++;                                           /* siguiente carácter */
    }
    *out = v;                                          /* entrega el resultado */
    return 1;                                          /* válido */
}

static uint8_t parse_deci(const char *s, int32_t *out) /* convierte "30" o "30.5" o "-2.0" a décimas */
{
    int32_t  sign = 1;                                 /* signo del número */
    uint32_t ip = 0;                                   /* parte entera */
    uint32_t fp = 0;                                   /* parte decimal (un dígito) */
    uint8_t  digits = 0;                               /* cantidad de dígitos enteros leídos */
    if (*s == '-') { sign = -1; s++; }                 /* signo negativo opcional */
    while ((*s >= '0') && (*s <= '9'))                 /* dígitos de la parte entera */
    {
        ip = (ip * 10U) + (uint32_t)(*s - '0');        /* agrega el dígito */
        digits++;                                      /* cuenta el dígito */
        s++;                                           /* siguiente carácter */
        if (ip > 10000U) { return 0; }                 /* número demasiado grande */
    }
    if (*s == '.')                                     /* parte decimal opcional */
    {
        s++;                                           /* salta el punto */
        if ((*s >= '0') && (*s <= '9')) { fp = (uint32_t)(*s - '0'); s++; } /* un solo dígito decimal */
        else { return 0; }                             /* punto sin dígito: inválido */
    }
    if ((*s != '\0') || (digits == 0U)) { return 0; }  /* sobra texto o no había dígitos: inválido */
    *out = sign * (int32_t)((ip * 10U) + fp);          /* resultado en décimas */
    return 1;                                          /* válido */
}
/* END_PURE */

/* =========================== DRV: SysTick ================================= */
static void DRV_STK_Init_1ms_Interrupt(void)           /* configura el SysTick para interrumpir cada 1 ms */
{
    STK_LOAD = STK_RELOAD_1MS;                         /* cuenta de 3999 a 0: 4000 ciclos de 0.25 us = 1 ms */
    STK_VAL  = 0UL;                                    /* limpia el contador */
    STK_CTRL = (1UL << 2) | (1UL << 1) | (1UL << 0);   /* CLKSOURCE=1 (procesador), TICKINT=1, ENABLE=1 */
}

static void DRV_STK_WaitOneTick(void)                  /* espera al menos 1 tick (solo para usar durante la inicialización) */
{
    uint32_t t0 = systick_ms;                          /* valor actual del tick */
    while (systick_ms == t0) { }                       /* espera a que la ISR lo incremente */
}

/* =========================== BSP: pines digitales ========================= */
static void BSP_GPIO_Init(void)                        /* configura LD2, LEDs externos y botón B1 */
{
    RCC_AHB2ENR |= (1UL << 0) | (1UL << 2);            /* reloj de GPIOA (bit 0) y GPIOC (bit 2) */
    GPIOA_MODER &= ~((3UL << (5 * 2)) | (3UL << (8 * 2)) | (3UL << (9 * 2))); /* borra el modo de PA5, PA8 y PA9 */
    GPIOA_MODER |=  ((1UL << (5 * 2)) | (1UL << (8 * 2)) | (1UL << (9 * 2))); /* modo 01 = salida */
    GPIOC_MODER &= ~(3UL << (13 * 2));                 /* PC13 como entrada (B1 ya tiene resistencia externa) */
}

static void BSP_LD2_Write(uint8_t on)                  /* enciende o apaga LD2 (PA5) */
{
    GPIOA_BSRR = on ? (1UL << 5) : (1UL << (5 + 16));  /* bit bajo pone a 1, bit alto pone a 0 */
}

static void BSP_LedGreen_Write(uint8_t on)             /* LED verde en PA8 */
{
    GPIOA_BSRR = on ? (1UL << 8) : (1UL << (8 + 16));  /* set o reset atómico */
}

static void BSP_LedRed_Write(uint8_t on)               /* LED rojo en PA9 */
{
    GPIOA_BSRR = on ? (1UL << 9) : (1UL << (9 + 16));  /* set o reset atómico */
}

static uint8_t BSP_Button_Pressed(void)                /* devuelve 1 si B1 está presionado */
{
    return (uint8_t)(((GPIOC_IDR >> 13) & 1UL) == 0UL);/* B1 es activo en bajo: 0 = presionado */
}

/* =========================== DRV: USART2 ================================== */
#define TX_BUF_SIZE 256U                               /* tamaño del buffer circular de transmisión */
static char     tx_buf[TX_BUF_SIZE];                   /* buffer circular de bytes por enviar */
static uint16_t tx_head = 0;                           /* índice de escritura */
static uint16_t tx_tail = 0;                           /* índice de lectura */

static void DRV_UART2_Init(void)                       /* USART2 a 115200 8N1 en PA2 (TX) y PA3 (RX) */
{
    RCC_APB1ENR1 |= (1UL << 17);                       /* reloj de la USART2 */
    GPIOA_MODER  &= ~((3UL << (2 * 2)) | (3UL << (3 * 2))); /* borra el modo de PA2 y PA3 */
    GPIOA_MODER  |=  ((2UL << (2 * 2)) | (2UL << (3 * 2))); /* modo 10 = función alterna */
    GPIOA_AFRL   &= ~((0xFUL << (2 * 4)) | (0xFUL << (3 * 4))); /* borra la función alterna */
    GPIOA_AFRL   |=  ((7UL << (2 * 4)) | (7UL << (3 * 4)));     /* AF7 = USART2 */
    USART2_BRR    = (SYSCLK_HZ + (UART_BAUD / 2UL)) / UART_BAUD; /* 4 MHz / 115200 = 34.7 -> 35 (error ~0.8 %) */
    USART2_CR1    = (1UL << 5) | (1UL << 3) | (1UL << 2) | (1UL << 0); /* RXNEIE (interrupción al recibir), TE, RE y UE */
    NVIC_ISER1    = (1UL << (38UL - 32UL));                      /* habilita la interrupción de la USART2 en el NVIC */
}

static void DRV_UART2_Write(const char *s)             /* encola una cadena para enviarla sin bloquear */
{
    while (*s != '\0')                                 /* hasta el terminador */
    {
        uint16_t next = (uint16_t)((tx_head + 1U) % TX_BUF_SIZE); /* posición siguiente */
        if (next == tx_tail) { return; }               /* buffer lleno: se descarta el resto (no se bloquea) */
        tx_buf[tx_head] = *s;                          /* guarda el carácter */
        tx_head = next;                                /* avanza la escritura */
        s++;                                           /* siguiente carácter */
    }
}

static void DRV_UART2_TxService(void)                  /* se llama en cada vuelta: envía un byte si el hardware está libre */
{
    if ((tx_tail != tx_head) && ((USART2_ISR & (1UL << 7)) != 0UL)) /* hay datos y TXE = 1 */
    {
        USART2_TDR = (uint32_t)(uint8_t)tx_buf[tx_tail];/* escribir TDR inicia el envío */
        tx_tail = (uint16_t)((tx_tail + 1U) % TX_BUF_SIZE); /* avanza la lectura */
    }
}

#define RX_BUF_SIZE 64U                                /* tamaño del buffer circular de recepción */
static volatile uint8_t  rx_buf[RX_BUF_SIZE];          /* bytes recibidos; volatile porque lo escribe la ISR */
static volatile uint16_t rx_head = 0;                  /* índice de escritura (solo la ISR lo cambia) */
static volatile uint16_t rx_tail = 0;                  /* índice de lectura (solo el superloop lo cambia) */

void USART2_IRQHandler(void)                           /* ISR de la USART2: guarda cada byte recibido sin perderlo */
{
    uint8_t  b;                                        /* byte recibido */
    uint16_t next;                                     /* posición siguiente de escritura */
    if ((USART2_ISR & (1UL << 3)) != 0UL) { USART2_ICR = (1UL << 3); } /* ORE: limpia el desborde para no bloquear la recepción */
    if ((USART2_ISR & (1UL << 5)) != 0UL)              /* RXNE = 1: hay un byte */
    {
        b = (uint8_t)(USART2_RDR & 0xFFUL);            /* leer RDR limpia RXNE */
        next = (uint16_t)((rx_head + 1U) % RX_BUF_SIZE); /* posición siguiente */
        if (next != rx_tail) { rx_buf[rx_head] = b; rx_head = next; } /* si hay espacio lo guarda; si no, lo descarta */
    }
}

static int16_t DRV_UART2_GetChar(void)                 /* devuelve un byte recibido o -1 si no hay */
{
    uint8_t b;                                         /* byte a entregar */
    if (rx_tail == rx_head) { return -1; }             /* buffer vacío: nada recibido */
    b = rx_buf[rx_tail];                               /* toma el byte más antiguo */
    rx_tail = (uint16_t)((rx_tail + 1U) % RX_BUF_SIZE);/* avanza la lectura */
    return (int16_t)b;                                 /* lo entrega */
}

/* =========================== DRV: ADC1 ==================================== */
static void DRV_ADC1_Init(void)                        /* deja el ADC1 listo para PA0 (canal 5) y sensor interno (canal 17) */
{
    RCC_AHB2ENR |= (1UL << 13);                        /* reloj del ADC */
    RCC_CCIPR   |= (3UL << 28);                        /* ADCSEL = 11: el ADC usa SYSCLK (con 00 no tendría reloj) */
    GPIOA_MODER |= (3UL << (0 * 2));                   /* PA0 en modo analógico */
    GPIOA_ASCR  |= (1UL << 0);                         /* conecta PA0 al ADC (obligatorio en la serie L4) */
    ADC1_CR     &= ~(1UL << 29);                       /* DEEPPWD = 0: sale del ahorro profundo */
    ADC1_CR     |=  (1UL << 28);                       /* ADVREGEN = 1: enciende el regulador del ADC */
    DRV_STK_WaitOneTick();                             /* espera a que el regulador se estabilice (>= 20 us) */
    ADC_COMMON_CCR |= (1UL << 23);                     /* TSEN = 1: habilita el sensor de temperatura interno */
    ADC1_CR     |=  (1UL << 31);                       /* ADCAL = 1: inicia la calibración */
    while ((ADC1_CR & (1UL << 31)) != 0UL) { }         /* espera el fin de la calibración (solo en init) */
    ADC1_ISR     =  (1UL << 0);                        /* limpia ADRDY */
    ADC1_CR     |=  (1UL << 0);                        /* ADEN = 1: activa el ADC */
    while ((ADC1_ISR & (1UL << 0)) == 0UL) { }         /* espera ADRDY = 1 */
    ADC1_SMPR1   =  (6UL << 15);                       /* canal 5: 247.5 ciclos de muestreo (62 us a 4 MHz) */
    ADC1_SMPR2   =  (6UL << 21);                       /* canal 17: 247.5 ciclos (el sensor interno exige >= 5 us) */
}

static void DRV_ADC1_Start(uint8_t channel)            /* inicia una conversión del canal indicado (no espera) */
{
    ADC1_SQR1 = ((uint32_t)channel << 6);              /* L = 0 (una conversión), primer canal = channel */
    ADC1_CR  |= (1UL << 2);                            /* ADSTART = 1: arranca la conversión */
}

static uint8_t DRV_ADC1_Done(void)                     /* 1 si la conversión terminó */
{
    return (uint8_t)((ADC1_ISR >> 2) & 1UL);           /* bit 2 = EOC */
}

static uint16_t DRV_ADC1_Read(void)                    /* lee el resultado de 12 bits */
{
    return (uint16_t)ADC1_DR;                          /* leer DR entrega el dato y limpia EOC */
}

/* =========================== DRV: PWM del ventilador (TIM3 CH1, PA6) ====== */
static void DRV_PWM_Init(void)                         /* PWM de PWM_HZ en PA6 */
{
    RCC_APB1ENR1 |= (1UL << 1);                        /* reloj del TIM3 */
    GPIOA_MODER  &= ~(3UL << (6 * 2));                 /* borra el modo de PA6 */
    GPIOA_MODER  |=  (2UL << (6 * 2));                 /* función alterna */
    GPIOA_AFRL   &= ~(0xFUL << (6 * 4));               /* borra la función alterna de PA6 */
    GPIOA_AFRL   |=  (2UL << (6 * 4));                 /* AF2 = TIM3_CH1 */
    TIM3_PSC   = (SYSCLK_HZ / 1000000UL) - 1UL;        /* 4 MHz / 4 = 1 MHz: cada cuenta dura 1 us */
    TIM3_ARR   = (1000000UL / PWM_HZ) - 1UL;           /* período = (ARR + 1) us: 1000 us para 1 kHz */
    TIM3_CCR1  = 0UL;                                  /* ciclo útil inicial 0 % */
    TIM3_CCMR1 = (6UL << 4) | (1UL << 3);              /* OC1M = 110 (PWM modo 1), OC1PE = 1 (precarga) */
    TIM3_CCER  = (1UL << 0);                           /* CC1E = 1: saca la señal por el pin */
    TIM3_EGR   = (1UL << 0);                           /* UG: carga los registros de precarga */
    TIM3_CR1   = (1UL << 7) | (1UL << 0);              /* ARPE = 1 y CEN = 1: el contador arranca */
}

static void DRV_PWM_SetDuty(uint32_t percent)          /* fija el ciclo útil de 0 a 100 % */
{
    if (percent > 100UL) { percent = 100UL; }          /* limita al máximo */
    TIM3_CCR1 = (percent * (TIM3_ARR + 1UL)) / 100UL;  /* CCR1 = porcentaje del período */
}

/* =========================== BSP: conversión a temperatura ================ */
static int32_t BSP_RawToDeciC(uint16_t raw, Source_t src) /* convierte la lectura del ADC a décimas de grado */
{
    int32_t cal1;                                      /* calibración a 30 C */
    int32_t cal2;                                      /* calibración a 130 C */
    int32_t data;                                      /* lectura normalizada a 3.0 V */
    if (src == SRC_LM35)                               /* LM35: 10 mV por grado */
    {
        return (int32_t)(((uint32_t)raw * VDDA_MV) / 4095UL); /* mV = décimas de grado (10 mV/C = 1 mV por 0.1 C) */
    }
    cal1 = (int32_t)REG16(TS_CAL1_ADDR);               /* lectura de fábrica a 30 C */
    cal2 = (int32_t)REG16(TS_CAL2_ADDR);               /* lectura de fábrica a 130 C */
    data = ((int32_t)raw * (int32_t)VDDA_MV) / 3000;   /* normaliza a la VDDA de la calibración (3.0 V) */
    return 300 + (((data - cal1) * 1000) / (cal2 - cal1)); /* 30.0 + 100.0 * (d - c1) / (c2 - c1) en décimas */
}

/* =========================== APP: FSM de medición ========================= */
typedef enum { TEMP_IDLE = 0, TEMP_CONVERTING } TempState_t; /* esperando período / convirtiendo */

static void APP_Temp_Update(void)                      /* se llama en cada vuelta del superloop */
{
    static TempState_t state = TEMP_IDLE;              /* estado actual (se conserva entre llamadas) */
    static uint32_t last_tick = 0;                     /* instante de la última medición iniciada */
    static uint32_t acc = 0;                           /* suma de las conversiones */
    static uint8_t  count = 0;                         /* conversiones acumuladas */
    uint32_t now = systick_ms;                         /* copia local del tiempo */
    uint8_t  ch = (temp_source == SRC_LM35) ? 5U : 17U;/* canal 5 = PA0 (LM35), canal 17 = sensor interno */

    switch (state)                                     /* según el estado */
    {
    case TEMP_IDLE:                                    /* esperando el período */
        if ((now - last_tick) >= sample_ms)            /* resta sin signo: correcta aunque el contador se desborde */
        {
            last_tick = now;                           /* recuerda el instante */
            acc = 0; count = 0;                        /* reinicia el promedio */
            DRV_ADC1_Start(ch);                        /* lanza la primera conversión */
            state = TEMP_CONVERTING;                   /* pasa a esperar */
        }
        break;                                         /* fin del caso */
    case TEMP_CONVERTING:                              /* conversión en curso */
        if (DRV_ADC1_Done())                           /* si terminó ... */
        {
            acc += DRV_ADC1_Read();                    /* suma el resultado */
            count++;                                   /* una conversión más */
            if (count >= AVG_SAMPLES)                  /* ya están todas */
            {
                temp_deci_c = BSP_RawToDeciC((uint16_t)(acc / AVG_SAMPLES), temp_source); /* promedio y conversión */
                temp_valid = 1; temp_new = 1;          /* hay dato nuevo para el control */
                state = TEMP_IDLE;                     /* vuelve a esperar */
            }
            else { DRV_ADC1_Start(ch); }               /* si faltan, lanza otra conversión */
        }
        break;                                         /* fin del caso */
    default:                                           /* estado inesperado */
        state = TEMP_IDLE;                             /* recupera la FSM */
        break;                                         /* fin del caso */
    }
}

/* =========================== APP: control del ventilador ================== */
static void APP_Control_Update(void)                   /* decide el ciclo útil; se llama en cada vuelta */
{
    uint32_t duty;                                     /* ciclo útil deseado */
    if (temp_new)                                      /* solo cuando hay una medición nueva */
    {
        temp_new = 0;                                  /* la consume */
        if ((temp_deci_c < TEMP_MIN_VALID) || (temp_deci_c > TEMP_MAX_VALID)) /* lectura fuera de rango */
        {
            if (fault_cnt < FAULT_LIMIT) { fault_cnt++; } /* cuenta la lectura inválida */
        }
        else { fault_cnt = 0; }                        /* una lectura buena borra la falla */
        if ((user_mode == MODE_AUTO) && (fault_cnt < FAULT_LIMIT)) /* control con histéresis */
        {
            if (temp_deci_c >= (setpoint_dc + hyst_dc)) { fan_on_auto = 1; }      /* sube del umbral alto: enciende */
            else if (temp_deci_c <= (setpoint_dc - hyst_dc)) { fan_on_auto = 0; } /* baja del umbral bajo: apaga */
        }                                              /* entre ambos umbrales mantiene el estado anterior */
    }
    if (fault_cnt >= FAULT_LIMIT) { duty = FAULT_DUTY; }       /* falla del sensor: ventilador de seguridad */
    else if (user_mode == MODE_AUTO) { duty = fan_on_auto ? AUTO_DUTY : 0U; } /* AUTO: todo o nada */
    else { duty = manual_duty; }                       /* MANUAL: valor del usuario */
    if (duty != fan_duty)                              /* solo toca el hardware si cambió */
    {
        fan_duty = duty;                               /* recuerda el valor aplicado */
        DRV_PWM_SetDuty(fan_duty);                     /* actualiza el PWM */
    }
}

/* =========================== APP: botón B1 (antirrebote) ================== */
typedef enum { BTN_IDLE = 0, BTN_DEB_PRESS, BTN_HELD, BTN_DEB_RELEASE } BtnState_t; /* estados del botón */

static void APP_Button_Update(void)                    /* se llama en cada vuelta */
{
    static BtnState_t state = BTN_IDLE;                /* estado actual */
    static uint32_t last_tick = 0;                     /* instante del último cambio */
    uint32_t now = systick_ms;                         /* tiempo actual */
    uint8_t  pressed = BSP_Button_Pressed();           /* lectura instantánea */

    switch (state)                                     /* según el estado */
    {
    case BTN_IDLE:                                     /* esperando una pulsación */
        if (pressed) { last_tick = now; state = BTN_DEB_PRESS; } /* posible pulsación: empieza el antirrebote */
        break;                                         /* fin del caso */
    case BTN_DEB_PRESS:                                /* confirmando la pulsación */
        if (!pressed) { state = BTN_IDLE; }            /* fue un rebote: descarta */
        else if ((now - last_tick) >= BTN_DEBOUNCE_MS) /* se mantuvo el tiempo mínimo */
        {
            user_mode = (user_mode == MODE_AUTO) ? MODE_MANUAL : MODE_AUTO; /* evento: alterna el modo */
            state = BTN_HELD;                          /* espera a que lo suelten */
        }
        break;                                         /* fin del caso */
    case BTN_HELD:                                     /* botón sostenido */
        if (!pressed) { last_tick = now; state = BTN_DEB_RELEASE; } /* lo soltaron: antirrebote de liberación */
        break;                                         /* fin del caso */
    case BTN_DEB_RELEASE:                              /* confirmando la liberación */
        if (pressed) { state = BTN_HELD; }             /* rebote: sigue sostenido */
        else if ((now - last_tick) >= BTN_DEBOUNCE_MS) { state = BTN_IDLE; } /* liberado de verdad */
        break;                                         /* fin del caso */
    default:                                           /* estado inesperado */
        state = BTN_IDLE;                              /* recupera la FSM */
        break;                                         /* fin del caso */
    }
}

/* =========================== APP: reporte y comandos por UART ============= */
static void APP_SendStatus(void)                       /* envía una línea con el estado completo */
{
    char line[112];                                    /* espacio para el texto */
    char *p = line;                                    /* posición de escritura */
    p = put_str(p, "T=");   p = put_deci(p, temp_deci_c);   /* temperatura medida */
    p = put_str(p, " SP="); p = put_deci(p, setpoint_dc);   /* temperatura objetivo */
    p = put_str(p, " H=");  p = put_deci(p, hyst_dc);       /* histéresis */
    p = put_str(p, (fault_cnt >= FAULT_LIMIT) ? " MODE=FAULT" : ((user_mode == MODE_AUTO) ? " MODE=AUTO" : " MODE=MAN")); /* modo efectivo */
    p = put_str(p, " FAN="); p = put_uint(p, fan_duty);     /* ciclo útil aplicado */
    p = put_str(p, (temp_source == SRC_LM35) ? " SRC=LM35" : " SRC=INT"); /* sensor en uso */
    p = put_str(p, " PER="); p = put_uint(p, sample_ms);    /* período de medición */
    p = put_str(p, "\r\n");                            /* fin de línea */
    *p = '\0';                                         /* terminador */
    DRV_UART2_Write(line);                             /* encola para enviar */
}

static void APP_ProcessCommand(char *line)             /* interpreta una línea ya completa */
{
    char *arg = line;                                  /* apuntará al argumento */
    int32_t  dv;                                       /* valor decimal leído */
    uint32_t uv;                                       /* valor entero leído */
    while ((*arg != '\0') && (*arg != ' ')) { arg++; } /* busca el primer espacio */
    if (*arg == ' ') { *arg = '\0'; arg++; }           /* separa comando y argumento */

    if (str_eq(line, "GET")) { APP_SendStatus(); }     /* GET: estado completo */
    else if (str_eq(line, "SET"))                      /* SET v: temperatura objetivo */
    {
        if (parse_deci(arg, &dv) && (dv >= 0) && (dv <= 1000)) { setpoint_dc = dv; DRV_UART2_Write("OK\r\n"); } /* 0.0 a 100.0 C */
        else { DRV_UART2_Write("ERR rango 0.0-100.0\r\n"); } /* valor inválido */
    }
    else if (str_eq(line, "HYST"))                     /* HYST v: histéresis */
    {
        if (parse_deci(arg, &dv) && (dv >= 1) && (dv <= 100)) { hyst_dc = dv; DRV_UART2_Write("OK\r\n"); } /* 0.1 a 10.0 C */
        else { DRV_UART2_Write("ERR rango 0.1-10.0\r\n"); } /* valor inválido */
    }
    else if (str_eq(line, "MODE"))                     /* MODE AUTO | MAN */
    {
        if (str_eq(arg, "AUTO")) { user_mode = MODE_AUTO; DRV_UART2_Write("OK\r\n"); }        /* modo automático */
        else if (str_eq(arg, "MAN")) { user_mode = MODE_MANUAL; DRV_UART2_Write("OK\r\n"); }  /* modo manual */
        else { DRV_UART2_Write("ERR use AUTO o MAN\r\n"); }                                   /* argumento inválido */
    }
    else if (str_eq(line, "FAN"))                      /* FAN n: ciclo útil manual */
    {
        if (parse_uint(arg, &uv) && (uv <= 100UL)) { manual_duty = uv; user_mode = MODE_MANUAL; DRV_UART2_Write("OK\r\n"); } /* pasa a manual */
        else { DRV_UART2_Write("ERR rango 0-100\r\n"); } /* valor inválido */
    }
    else if (str_eq(line, "PERIOD"))                   /* PERIOD ms: período de medición */
    {
        if (parse_uint(arg, &uv) && (uv >= 100UL) && (uv <= 5000UL)) { sample_ms = uv; DRV_UART2_Write("OK\r\n"); } /* 100 a 5000 ms */
        else { DRV_UART2_Write("ERR rango 100-5000\r\n"); } /* valor inválido */
    }
    else if (str_eq(line, "REPORT"))                   /* REPORT ms: período del reporte (0 = apagado) */
    {
        if (parse_uint(arg, &uv) && (uv <= 10000UL)) { report_ms = uv; DRV_UART2_Write("OK\r\n"); } /* 0 a 10000 ms */
        else { DRV_UART2_Write("ERR rango 0-10000\r\n"); } /* valor inválido */
    }
    else if (str_eq(line, "SENSOR"))                   /* SENSOR LM35 | INT */
    {
        if (str_eq(arg, "LM35")) { temp_source = SRC_LM35; DRV_UART2_Write("OK\r\n"); }          /* LM35 externo */
        else if (str_eq(arg, "INT")) { temp_source = SRC_INTERNAL; DRV_UART2_Write("OK\r\n"); }  /* sensor interno */
        else { DRV_UART2_Write("ERR use LM35 o INT\r\n"); }                                      /* argumento inválido */
    }
    else if (str_eq(line, "HELP"))                     /* HELP: lista de comandos */
    {
        DRV_UART2_Write("GET | SET v | HYST v | MODE AUTO/MAN | FAN 0-100 | PERIOD ms | REPORT ms | SENSOR LM35/INT\r\n"); /* ayuda */
    }
    else { DRV_UART2_Write("ERR comando desconocido (HELP)\r\n"); } /* comando no reconocido */
}

#define RX_LINE_MAX 32U                                /* longitud máxima de una línea de comando */

static void APP_Cmd_Update(void)                       /* arma líneas con los bytes recibidos; se llama en cada vuelta */
{
    static char     line[RX_LINE_MAX];                 /* línea en construcción */
    static uint8_t  len = 0;                           /* caracteres acumulados */
    int16_t c = DRV_UART2_GetChar();                   /* intenta leer un byte */
    if (c < 0) { return; }                             /* no llegó nada */
    if ((c == '\r') || (c == '\n'))                    /* fin de línea */
    {
        if (len > 0U) { line[len] = '\0'; APP_ProcessCommand(line); } /* procesa si hay texto */
        len = 0;                                       /* empieza una línea nueva */
    }
    else if (len < (RX_LINE_MAX - 1U))                 /* hay espacio */
    {
        if ((c >= 'a') && (c <= 'z')) { c = (int16_t)(c - 32); } /* pasa a mayúscula para aceptar cualquier caso */
        line[len++] = (char)c;                         /* guarda el carácter */
    }
}

static void APP_Report_Update(void)                    /* envía el estado periódicamente; se llama en cada vuelta */
{
    static uint32_t last_tick = 0;                     /* instante del último reporte */
    uint32_t now = systick_ms;                         /* tiempo actual */
    if ((report_ms > 0UL) && ((now - last_tick) >= report_ms) && temp_valid) /* toca reportar y hay dato */
    {
        last_tick = now;                               /* recuerda el instante */
        APP_SendStatus();                              /* envía el estado */
    }
}

/* =========================== APP: latido e indicadores ==================== */
static void APP_Heartbeat_Update(void)                 /* LD2 alterna cada LED_PERIOD_MS */
{
    static uint8_t  on = 0;                            /* estado del LED */
    static uint32_t last_tick = 0;                     /* instante del último cambio */
    uint32_t now = systick_ms;                         /* tiempo actual */
    if ((now - last_tick) >= LED_PERIOD_MS)            /* pasó el medio período */
    {
        last_tick = now;                               /* recuerda el instante */
        on = (uint8_t)!on;                             /* alterna */
        BSP_LD2_Write(on);                             /* aplica al LED */
    }
}

static void APP_Indicators_Update(void)                /* LEDs externos según el estado del sistema */
{
    BSP_LedGreen_Write((uint8_t)(user_mode == MODE_AUTO)); /* verde encendido en modo AUTO */
    if (fault_cnt >= FAULT_LIMIT) { BSP_LedRed_Write((uint8_t)(((systick_ms / 100UL) & 1UL) != 0UL)); } /* rojo parpadea a 5 Hz en falla */
    else { BSP_LedRed_Write((uint8_t)(fan_duty > 0UL)); } /* rojo encendido si el ventilador trabaja */
}

/* =========================== main ========================================= */
int main(void)                                         /* punto de entrada tras el arranque */
{
    DRV_STK_Init_1ms_Interrupt();                      /* 1) tick de 1 ms */
    BSP_GPIO_Init();                                   /* 2) LEDs y botón */
    DRV_UART2_Init();                                  /* 3) UART */
    DRV_PWM_Init();                                    /* 4) PWM del ventilador */
    DRV_ADC1_Init();                                   /* 5) ADC (usa el tick para esperar) */
    DRV_UART2_Write("Termostato listo. Escribe HELP\r\n"); /* 6) mensaje de arranque */

    for (;;)                                           /* superloop */
    {
        APP_Cmd_Update();                              /* recibe y ejecuta comandos */
        APP_Button_Update();                           /* FSM del botón */
        APP_Temp_Update();                             /* FSM de medición */
        APP_Control_Update();                          /* decide el ventilador */
        APP_Report_Update();                           /* reporte periódico */
        APP_Heartbeat_Update();                        /* latido de LD2 */
        APP_Indicators_Update();                       /* LEDs externos */
        DRV_UART2_TxService();                         /* envía el siguiente byte pendiente */
    }
}
