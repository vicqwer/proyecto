/*
 * ================================================================
 * CONTROL PID DE DOS MOTORES CON ESP32 Y DOS POTENCIOMETROS
 * ESP-IDF PARA VISUAL STUDIO CODE
 * ================================================================
 *
 * Conexiones:
 *
 * Potenciometro de referencia:
 *   Extremo 1 -> 3.3 V
 *   Cursor    -> GPIO 33
 *   Extremo 2 -> GND
 *
 * Potenciometro de posicion de 1 kohm:
 *   Extremo 1 -> 3.3 V
 *   Cursor    -> GPIO 32
 *   Extremo 2 -> GND
 *
 * Motores o ESC:
 *   Motor 1 -> GPIO 4
 *   Motor 2 -> GPIO 25
 *   GND de ESC y ESP32 en comun
 *
 * Potenciometro de posicion:
 *   0 ohm    -> posicion minima
 *   500 ohm  -> punto medio, 0 grados
 *   1000 ohm -> posicion maxima
 *
 * Planta identificada:
 *
 *                 7.964e-7 z^-1 + 7.926e-7 z^-2
 *   Gd(z) = --------------------------------------------
 *                 1 - 1.999 z^-1 + 0.9991 z^-2
 *
 * Ecuacion en diferencias:
 *
 *   y[k] = 1.999 y[k-1] - 0.9991 y[k-2]
 *          + 7.964e-7 u[k-1] + 7.926e-7 u[k-2]
 *
 * Tiempo de muestreo:
 *   Ts = 0.01 s = 10 ms
 *
 * La planta Gd(z) sirve para diseñar y validar el controlador.
 * En el sistema fisico, la posicion real se obtiene del potenciómetro.
 */

#include <math.h>
#include <stdint.h>
#include <stdbool.h>

#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/*
 * Atenuación ADC compatible con la versión actual de ESP-IDF.
 * Se utiliza directamente ADC_ATTEN_DB_12.
 */

/* ================================================================
 * CONFIGURACION DE PINES
 * ================================================================ */

#define GPIO_POT_REFERENCIA        33
#define GPIO_POT_POSICION          32

#define CANAL_ADC_REFERENCIA       ADC_CHANNEL_5
#define CANAL_ADC_POSICION         ADC_CHANNEL_4

#define GPIO_PWM_MOTOR_1           4
#define GPIO_PWM_MOTOR_2           25

/* ================================================================
 * CONFIGURACION DE LOS POTENCIOMETROS
 * ================================================================ */

#define POT_RESISTENCIA_TOTAL_OHM  1000.0f
#define POT_RESISTENCIA_CENTRO_OHM 500.0f

/*
 * Calibracion inicial del ADC.
 *
 * Aunque el punto medio fisico es 500 ohm, el ESP32 mide voltaje.
 * Con el pot conectado entre 3.3 V y GND:
 *
 * 0 ohm    -> ADC cercano a 0
 * 500 ohm  -> ADC cercano a 2048
 * 1000 ohm -> ADC cercano a 4095
 *
 * Cambia estos valores por las mediciones reales de tu sistema.
 */
#define ADC_REFERENCIA_MIN         0
#define ADC_REFERENCIA_CENTRO      2048
#define ADC_REFERENCIA_MAX         4095

#define ADC_POSICION_MIN           0
#define ADC_POSICION_CENTRO        2048
#define ADC_POSICION_MAX           4095

/*
 * Cambia a 1 si el angulo de posicion aparece invertido.
 */
#define INVERTIR_POSICION          0

/* Rango mecanico de la planta. */
#define ANGULO_MIN_GRADOS          (-25.0f)
#define ANGULO_CENTRO_GRADOS       0.0f
#define ANGULO_MAX_GRADOS          25.0f

/* ================================================================
 * CONFIGURACION DEL CONTROL
 * ================================================================ */

#define PERIODO_CONTROL_MS         10
#define TIEMPO_MUESTREO_S          0.010f
#define PERIODO_IMPRESION_MS       100

/*
 * Ganancias iniciales heredadas del programa anterior.
 * Deben ajustarse para la planta identificada.
 *
 * Para una primera prueba segura se recomienda comenzar con:
 * KI = 0 y KD = 0.
 */
#define KP_INICIAL                 2.0f
#define KI_INICIAL                 0.0f
#define KD_INICIAL                 0.0f

#define LIMITE_INTEGRAL            100.0f
#define ZONA_MUERTA_GRADOS         0.10f

/* ================================================================
 * CONFIGURACION DEL PWM
 * ================================================================ */

/*
 * Periodo aproximado original: 6000 us
 * Frecuencia: 1 / 0.006 = 166.67 Hz
 */
#define FRECUENCIA_PWM_HZ          50

#define MODO_LEDC                  LEDC_LOW_SPEED_MODE
#define TIMER_LEDC                 LEDC_TIMER_0
#define RESOLUCION_LEDC            LEDC_TIMER_16_BIT

#define CANAL_MOTOR_1              LEDC_CHANNEL_0
#define CANAL_MOTOR_2              LEDC_CHANNEL_1

#define DUTY_MAXIMO                65535UL

#define PULSO_MINIMO_US            1000
#define PULSO_BASE_US              1250
#define PULSO_MAXIMO_US            1500

/*
 * 0: solamente arma los ESC con 1000 us durante 3 segundos.
 * 1: calibra enviando 2000 us durante 5 s y 1000 us durante 5 s.
 */
#define CALIBRAR_ESC_AL_INICIO     0

/* ================================================================
 * FILTRO DE MEDIA MOVIL
 * ================================================================ */

#define TAMANO_FILTRO              10

typedef struct
{
    int muestras[TAMANO_FILTRO];
    int64_t suma;
    uint8_t indice;
} filtro_media_t;

/* ================================================================
 * ESTRUCTURA DEL PID
 * ================================================================ */

typedef struct
{
    float kp;
    float ki;
    float kd;

    float integral;
    float error_anterior;
} controlador_pid_t;

/* ================================================================
 * VARIABLES GLOBALES
 * ================================================================ */

static const char *TAG = "PID_BALANCIN";

static adc_oneshot_unit_handle_t adc1_handle;

static filtro_media_t filtro_referencia;
static filtro_media_t filtro_posicion;

static controlador_pid_t pid =
{
    .kp = KP_INICIAL,
    .ki = KI_INICIAL,
    .kd = KD_INICIAL,
    .integral = 0.0f,
    .error_anterior = 0.0f
};

static int pulso_motor_1_us = PULSO_MINIMO_US;
static int pulso_motor_2_us = PULSO_MINIMO_US;

/* ================================================================
 * FUNCIONES AUXILIARES
 * ================================================================ */

static int limitar_entero(int valor, int minimo, int maximo)
{
    if (valor < minimo)
    {
        return minimo;
    }

    if (valor > maximo)
    {
        return maximo;
    }

    return valor;
}

static float limitar_float(float valor, float minimo, float maximo)
{
    if (valor < minimo)
    {
        return minimo;
    }

    if (valor > maximo)
    {
        return maximo;
    }

    return valor;
}

static float mapear_float(float valor,
                          float entrada_min,
                          float entrada_max,
                          float salida_min,
                          float salida_max)
{
    if (fabsf(entrada_max - entrada_min) < 0.000001f)
    {
        return salida_min;
    }

    return salida_min
           + (valor - entrada_min)
           * (salida_max - salida_min)
           / (entrada_max - entrada_min);
}

/* ================================================================
 * FILTRO
 * ================================================================ */

static void inicializar_filtro(filtro_media_t *filtro, int valor_inicial)
{
    filtro->suma = 0;
    filtro->indice = 0;

    for (int i = 0; i < TAMANO_FILTRO; i++)
    {
        filtro->muestras[i] = valor_inicial;
        filtro->suma += valor_inicial;
    }
}

static int actualizar_filtro(filtro_media_t *filtro, int nueva_muestra)
{
    filtro->suma -= filtro->muestras[filtro->indice];

    filtro->muestras[filtro->indice] = nueva_muestra;
    filtro->suma += nueva_muestra;

    filtro->indice++;

    if (filtro->indice >= TAMANO_FILTRO)
    {
        filtro->indice = 0;
    }

    return (int)(filtro->suma / TAMANO_FILTRO);
}

/* ================================================================
 * ADC
 * ================================================================ */

static void inicializar_adc(void)
{
    adc_oneshot_unit_init_cfg_t configuracion_unidad =
    {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(
            &configuracion_unidad,
            &adc1_handle
        )
    );

    adc_oneshot_chan_cfg_t configuracion_canal =
    {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc1_handle,
            CANAL_ADC_REFERENCIA,
            &configuracion_canal
        )
    );

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc1_handle,
            CANAL_ADC_POSICION,
            &configuracion_canal
        )
    );

    ESP_LOGI(
        TAG,
        "ADC configurado: referencia GPIO%d, posicion GPIO%d",
        GPIO_POT_REFERENCIA,
        GPIO_POT_POSICION
    );
}

static int leer_adc(adc_channel_t canal)
{
    int lectura = 0;

    esp_err_t resultado =
        adc_oneshot_read(
            adc1_handle,
            canal,
            &lectura
        );

    if (resultado != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "Error al leer ADC: %s",
            esp_err_to_name(resultado)
        );

        return 0;
    }

    return lectura;
}

/* ================================================================
 * CONVERSIONES DEL POTENCIOMETRO
 * ================================================================ */

static float adc_a_resistencia_ohm(int adc)
{
    adc = limitar_entero(adc, 0, 4095);

    return ((float)adc / 4095.0f)
           * POT_RESISTENCIA_TOTAL_OHM;
}

static float adc_a_angulo(int adc,
                          int adc_min,
                          int adc_centro,
                          int adc_max)
{
    adc = limitar_entero(adc, adc_min, adc_max);

    /*
     * Mapeo separado para garantizar que el centro medido
     * corresponda exactamente a 0 grados.
     */
    if (adc <= adc_centro)
    {
        return mapear_float(
            (float)adc,
            (float)adc_min,
            (float)adc_centro,
            ANGULO_MIN_GRADOS,
            ANGULO_CENTRO_GRADOS
        );
    }

    return mapear_float(
        (float)adc,
        (float)adc_centro,
        (float)adc_max,
        ANGULO_CENTRO_GRADOS,
        ANGULO_MAX_GRADOS
    );
}

static float obtener_referencia_grados(int adc)
{
    return adc_a_angulo(
        adc,
        ADC_REFERENCIA_MIN,
        ADC_REFERENCIA_CENTRO,
        ADC_REFERENCIA_MAX
    );
}

static float obtener_posicion_grados(int adc)
{
    float posicion =
        adc_a_angulo(
            adc,
            ADC_POSICION_MIN,
            ADC_POSICION_CENTRO,
            ADC_POSICION_MAX
        );

#if INVERTIR_POSICION
    posicion = -posicion;
#endif

    return posicion;
}

/* ================================================================
 * PWM LEDC
 * ================================================================ */

static uint32_t pulso_us_a_duty(int pulso_us)
{
    pulso_us =
        limitar_entero(
            pulso_us,
            PULSO_MINIMO_US,
            PULSO_MAXIMO_US
        );

    const float periodo_pwm_us =
        1000000.0f / (float)FRECUENCIA_PWM_HZ;

    float duty =
        ((float)pulso_us / periodo_pwm_us)
        * (float)DUTY_MAXIMO;

    duty =
        limitar_float(
            duty,
            0.0f,
            (float)DUTY_MAXIMO
        );

    return (uint32_t)lroundf(duty);
}

static void inicializar_pwm(void)
{
    ledc_timer_config_t timer =
    {
        .speed_mode = MODO_LEDC,
        .duty_resolution = RESOLUCION_LEDC,
        .timer_num = TIMER_LEDC,
        .freq_hz = FRECUENCIA_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(
        ledc_timer_config(&timer)
    );

    ledc_channel_config_t motor_1 =
    {
        .gpio_num = GPIO_PWM_MOTOR_1,
        .speed_mode = MODO_LEDC,
        .channel = CANAL_MOTOR_1,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = TIMER_LEDC,
        .duty = 0,
        .hpoint = 0,
        .flags =
        {
            .output_invert = 0
        }
    };

    ledc_channel_config_t motor_2 =
    {
        .gpio_num = GPIO_PWM_MOTOR_2,
        .speed_mode = MODO_LEDC,
        .channel = CANAL_MOTOR_2,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = TIMER_LEDC,
        .duty = 0,
        .hpoint = 0,
        .flags =
        {
            .output_invert = 0
        }
    };

    ESP_ERROR_CHECK(
        ledc_channel_config(&motor_1)
    );

    ESP_ERROR_CHECK(
        ledc_channel_config(&motor_2)
    );

    ESP_LOGI(
        TAG,
        "PWM configurado a %d Hz",
        FRECUENCIA_PWM_HZ
    );
}

static void escribir_motores(int pulso_1_us, int pulso_2_us)
{
    pulso_motor_1_us =
        limitar_entero(
            pulso_1_us,
            PULSO_MINIMO_US,
            PULSO_MAXIMO_US
        );

    pulso_motor_2_us =
        limitar_entero(
            pulso_2_us,
            PULSO_MINIMO_US,
            PULSO_MAXIMO_US
        );

    uint32_t duty_motor_1 =
        pulso_us_a_duty(pulso_motor_1_us);

    uint32_t duty_motor_2 =
        pulso_us_a_duty(pulso_motor_2_us);

    ESP_ERROR_CHECK(
        ledc_set_duty(
            MODO_LEDC,
            CANAL_MOTOR_1,
            duty_motor_1
        )
    );

    ESP_ERROR_CHECK(
        ledc_update_duty(
            MODO_LEDC,
            CANAL_MOTOR_1
        )
    );

    ESP_ERROR_CHECK(
        ledc_set_duty(
            MODO_LEDC,
            CANAL_MOTOR_2,
            duty_motor_2
        )
    );

    ESP_ERROR_CHECK(
        ledc_update_duty(
            MODO_LEDC,
            CANAL_MOTOR_2
        )
    );
}

static void inicializar_esc(void)
{
#if CALIBRAR_ESC_AL_INICIO

    ESP_LOGW(
        TAG,
        "Calibracion completa de ESC habilitada"
    );

    ESP_LOGW(
        TAG,
        "Enviando 2000 us durante 5 segundos"
    );

    escribir_motores(
        PULSO_MAXIMO_US,
        PULSO_MAXIMO_US
    );

    vTaskDelay(pdMS_TO_TICKS(5000));

    ESP_LOGW(
        TAG,
        "Enviando 1000 us durante 5 segundos"
    );

    escribir_motores(
        PULSO_MINIMO_US,
        PULSO_MINIMO_US
    );

    vTaskDelay(pdMS_TO_TICKS(5000));

#else

    ESP_LOGI(
        TAG,
        "Armando ESC con 1000 us durante 5 segundos"
    );

    escribir_motores(
        PULSO_MINIMO_US,
        PULSO_MINIMO_US
    );

    vTaskDelay(pdMS_TO_TICKS(5000));

    ESP_LOGI(
        TAG,
        "Arranque suave: 1250 us durante 1 segundo"
    );

    escribir_motores(
        PULSO_BASE_US,
        PULSO_BASE_US
    );

    vTaskDelay(pdMS_TO_TICKS(1000));

#endif
}

/* ================================================================
 * CONTROL PID
 * ================================================================ */

static float actualizar_pid(controlador_pid_t *controlador,
                            float referencia,
                            float posicion,
                            float *error_actual)
{
    float error = referencia - posicion;

    /*
     * Zona muerta para evitar cambios continuos por ruido
     * cuando el error es muy pequeño.
     */
    if (fabsf(error) < ZONA_MUERTA_GRADOS)
    {
        error = 0.0f;
    }

    controlador->integral +=
        error * TIEMPO_MUESTREO_S;

    controlador->integral =
        limitar_float(
            controlador->integral,
            -LIMITE_INTEGRAL,
            LIMITE_INTEGRAL
        );

    float derivada =
        (error - controlador->error_anterior)
        / TIEMPO_MUESTREO_S;

    float salida =
        controlador->kp * error
        + controlador->ki * controlador->integral
        + controlador->kd * derivada;

    controlador->error_anterior = error;

    *error_actual = error;

    return salida;
}

/* ================================================================
 * TAREA DE CONTROL
 * ================================================================ */

static void tarea_control(void *argumento)
{
    (void)argumento;

    int adc_ref_inicial =
        leer_adc(CANAL_ADC_REFERENCIA);

    int adc_pos_inicial =
        leer_adc(CANAL_ADC_POSICION);

    inicializar_filtro(
        &filtro_referencia,
        adc_ref_inicial
    );

    inicializar_filtro(
        &filtro_posicion,
        adc_pos_inicial
    );

    TickType_t siguiente_ejecucion =
        xTaskGetTickCount();

    const TickType_t periodo =
        pdMS_TO_TICKS(PERIODO_CONTROL_MS);

    int tiempo_impresion_ms = 0;

    while (true)
    {
        vTaskDelayUntil(
            &siguiente_ejecucion,
            periodo
        );

        /* 1. Leer los dos potenciómetros. */

        int adc_ref_crudo =
            leer_adc(CANAL_ADC_REFERENCIA);

        int adc_pos_crudo =
            leer_adc(CANAL_ADC_POSICION);

        int adc_ref =
            actualizar_filtro(
                &filtro_referencia,
                adc_ref_crudo
            );

        int adc_pos =
            actualizar_filtro(
                &filtro_posicion,
                adc_pos_crudo
            );

        /* 2. Convertir las lecturas. */

        float referencia =
            obtener_referencia_grados(adc_ref);

        float posicion =
            obtener_posicion_grados(adc_pos);

        float resistencia_posicion =
            adc_a_resistencia_ohm(adc_pos);

        /* 3. Ejecutar el PID. */

        float error = 0.0f;

        float salida_pid =
            actualizar_pid(
                &pid,
                referencia,
                posicion,
                &error
            );

        /* 4. Convertir la salida a pulsos. */

        int pulso_1 =
            (int)lroundf(
                (float)PULSO_BASE_US - salida_pid
            );

        int pulso_2 =
            (int)lroundf(
                (float)PULSO_BASE_US + salida_pid
            );

        escribir_motores(
            pulso_1,
            pulso_2
        );

        /* 5. Mostrar resultados cada 100 ms. */

        tiempo_impresion_ms += PERIODO_CONTROL_MS;

        if (tiempo_impresion_ms >= PERIODO_IMPRESION_MS)
        {
            tiempo_impresion_ms = 0;

            ESP_LOGI(
                TAG,
                "ADC_ref=%d | ADC_pos=%d | R_pos=%.1f ohm | "
                "SP=%.2f deg | POS=%.2f deg | ERR=%.2f | "
                "PID=%.2f | M1=%d us | M2=%d us",
                adc_ref,
                adc_pos,
                resistencia_posicion,
                referencia,
                posicion,
                error,
                salida_pid,
                pulso_motor_1_us,
                pulso_motor_2_us
            );
        }
    }
}

/* ================================================================
 * PROGRAMA PRINCIPAL
 * ================================================================ */

void app_main(void)
{
    ESP_LOGI(
        TAG,
        "Inicio del control PID con ESP-IDF"
    );

    ESP_LOGI(
        TAG,
        "Pot referencia: GPIO%d",
        GPIO_POT_REFERENCIA
    );

    ESP_LOGI(
        TAG,
        "Pot posicion de 1 kohm: GPIO%d",
        GPIO_POT_POSICION
    );

    ESP_LOGI(
        TAG,
        "Punto medio: %.0f ohm, ADC aproximado %d",
        POT_RESISTENCIA_CENTRO_OHM,
        ADC_POSICION_CENTRO
    );

    ESP_LOGW(
        TAG,
        "Realiza las primeras pruebas sin helices y con la planta asegurada"
    );

    inicializar_adc();
    inicializar_pwm();
    inicializar_esc();

    BaseType_t resultado =
        xTaskCreate(
            tarea_control,
            "tarea_control",
            4096,
            NULL,
            5,
            NULL
        );

    if (resultado != pdPASS)
    {
        ESP_LOGE(
            TAG,
            "No se pudo crear la tarea de control"
        );

        escribir_motores(
            PULSO_MINIMO_US,
            PULSO_MINIMO_US
        );
    }
}