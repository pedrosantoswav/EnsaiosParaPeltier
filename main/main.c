
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

// =====================================================
// CONFIGURACOES DO ENSAIO
// =====================================================

// Setpoints (graus Celsius)
#define SP_STAGE_1             20.0f
#define SP_STAGE_2             15.0f
#define SP_STAGE_3             10.0f

// Duracao de cada patamar (segundos)
#define STAGE_1_DURATION_S     120
#define STAGE_2_DURATION_S     120
#define STAGE_3_DURATION_S     120

// =====================================================
// CONFIGURACOES DO CONTROLADOR PID
// =====================================================

// Ganhos do controlador
#define PID_KP                 4.00f
#define PID_KI                 0.00f
#define PID_KD                 0.00f

/*

#define PID_KP                 0.10f
#define PID_KI                 0.00f
#define PID_KD                 0.00f

*/

// Limites da tensao aplicada ao Peltier
#define PID_VOLTAGE_MIN        0.0f
#define PID_VOLTAGE_MAX        12.0f

// =====================================================
// CONFIGURACOES DO PWM
// =====================================================

#define PWM_GPIO               GPIO_NUM_5
#define PWM_FREQUENCY          500
#define PWM_RESOLUTION         LEDC_TIMER_10_BIT
#define PWM_MAX_DUTY           1023

#define PWM_TIMER              LEDC_TIMER_0
#define PWM_MODE               LEDC_LOW_SPEED_MODE
#define PWM_CHANNEL            LEDC_CHANNEL_0

// =====================================================
// CONFIGURACOES DO MAX6675
// =====================================================

#define PIN_SCK                4
#define PIN_CS                 2
#define PIN_SO                 15

// =====================================================
// CONFIGURACOES DA AQUISICAO
// =====================================================

// Periodo entre amostras (ms)
#define SAMPLE_PERIOD_MS       1000

// =====================================================
// VARIAVEIS GLOBAIS
// =====================================================

static const char *TAG = "CONTROLE";

static spi_device_handle_t max6675;

// Setpoint compartilhado
static volatile float current_setpoint = SP_STAGE_1;

// Indica se o ensaio esta em execucao
static volatile bool experiment_active = false;

// =====================================================
// ESTRUTURA DO CONTROLADOR PID
// =====================================================

typedef struct
{
    float integral;
    float previous_temperature;
    bool initialized;

} pid_controller_t;

static pid_controller_t pid = {
    .integral = 0.0f,
    .previous_temperature = 0.0f,
    .initialized = false
};

// =====================================================
// FUNCOES DO PWM
// =====================================================

static void pwm_init(void)
{
    ledc_timer_config_t timer_config = {
        .speed_mode       = PWM_MODE,
        .timer_num        = PWM_TIMER,
        .duty_resolution  = PWM_RESOLUTION,
        .freq_hz          = PWM_FREQUENCY,
        .clk_cfg          = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(
        ledc_timer_config(&timer_config)
    );

    ledc_channel_config_t channel_config = {
        .gpio_num       = PWM_GPIO,
        .speed_mode     = PWM_MODE,
        .channel        = PWM_CHANNEL,
        .intr_type      = LEDC_INTR_DISABLE,
        .timer_sel      = PWM_TIMER,
        .duty           = 0,
        .hpoint          = 0
    };

    ESP_ERROR_CHECK(
        ledc_channel_config(&channel_config)
    );
}

// =====================================================
// DEFINICAO DO DUTY CYCLE
// =====================================================

static void pwm_set_duty(float duty_percent)
{
    if (duty_percent < 0.0f)
        duty_percent = 0.0f;

    if (duty_percent > 100.0f)
        duty_percent = 100.0f;

    uint32_t duty = (uint32_t)(
        (duty_percent / 100.0f) * PWM_MAX_DUTY + 0.5f
    );

    ESP_ERROR_CHECK(
        ledc_set_duty(PWM_MODE, PWM_CHANNEL, duty)
    );

    ESP_ERROR_CHECK(
        ledc_update_duty(PWM_MODE, PWM_CHANNEL)
    );
}


// =====================================================
// CONVERSAO DE TENSAO PARA PWM
// =====================================================

static void pwm_set_voltage(float voltage)
{
    if (voltage < PID_VOLTAGE_MIN)
        voltage = PID_VOLTAGE_MIN;

    if (voltage > PID_VOLTAGE_MAX)
        voltage = PID_VOLTAGE_MAX;

    float duty_percent =
        (voltage / PID_VOLTAGE_MAX) * 100.0f;

    pwm_set_duty(duty_percent);
}

// =====================================================
// REINICIALIZACAO DO PID
// =====================================================

static void pid_reset(void)
{
    pid.integral = 0.0f;
    pid.previous_temperature = 0.0f;
    pid.initialized = false;
}

// =====================================================
// CONTROLADOR PID
// =====================================================

static float pid_compute(float temperature, float setpoint)
{
    const float dt = SAMPLE_PERIOD_MS / 1000.0f;

    // Erro positivo quando T > SP
    float error = temperature - setpoint;

    // Acao proporcional
    float proportional = PID_KP * error;

    // Acao derivativa sobre a temperatura medida
    float derivative = 0.0f;

    if (pid.initialized)
    {
        derivative = -PID_KD *
            (temperature - pid.previous_temperature) / dt;
    }

    // Saida preliminar
    float raw_output =
        proportional +
        PID_KI * pid.integral +
        derivative;

    // Anti-windup
    if ((raw_output >= PID_VOLTAGE_MIN &&
         raw_output <= PID_VOLTAGE_MAX) ||

        (raw_output > PID_VOLTAGE_MAX && error < 0.0f) ||

        (raw_output < PID_VOLTAGE_MIN && error > 0.0f))
    {
        pid.integral += error * dt;
    }

    // Calculo da saida atualizada
    float output =
        proportional +
        PID_KI * pid.integral +
        derivative;

    // Limitacao da saida
    if (output > PID_VOLTAGE_MAX)
        output = PID_VOLTAGE_MAX;

    if (output < PID_VOLTAGE_MIN)
        output = PID_VOLTAGE_MIN;

    // Atualizacao do estado anterior
    pid.previous_temperature = temperature;
    pid.initialized = true;

    return output;
}

// =====================================================
// INICIALIZACAO DO MAX6675
// =====================================================

static esp_err_t max6675_init(void)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = -1,
        .miso_io_num = PIN_SO,
        .sclk_io_num = PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 2
    };

    ESP_ERROR_CHECK(
        spi_bus_initialize(
            SPI2_HOST,
            &buscfg,
            SPI_DMA_DISABLED
        )
    );

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 1000000,
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
        .flags = SPI_DEVICE_HALFDUPLEX
    };

    return spi_bus_add_device(
        SPI2_HOST,
        &devcfg,
        &max6675
    );
}

// =====================================================
// LEITURA DA TEMPERATURA
// =====================================================

static esp_err_t max6675_read_temperature(float *temperature)
{
    uint8_t rx[2] = {0};

    spi_transaction_t trans = {
        .length = 16,
        .rxlength = 16,
        .rx_buffer = rx
    };

    esp_err_t err = spi_device_transmit(
        max6675,
        &trans
    );

    if (err != ESP_OK)
        return err;

    uint16_t data =
        ((uint16_t)rx[0] << 8) | rx[1];

    // Bit D2: termopar desconectado
    if (data & (1U << 2))
        return ESP_ERR_INVALID_RESPONSE;

    // Bits D14-D3: temperatura
    uint16_t raw_temperature =
        (data >> 3) & 0x0FFF;

    *temperature = raw_temperature * 0.25f;

    return ESP_OK;
}

// =====================================================
// TAREFA DE AQUISICAO E CONTROLE PID
// =====================================================

static void temperature_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "Iniciando aquisicao e controle PID");

    ESP_LOGI(
        TAG,
        "Periodo de amostragem: %d ms",
        SAMPLE_PERIOD_MS
    );

    while (1)
    {
        float temperature;

        esp_err_t err =
            max6675_read_temperature(&temperature);

        if (err == ESP_OK)
        {
            uint32_t timestamp_ms =
                (uint32_t)(esp_timer_get_time() / 1000);

            float setpoint = current_setpoint;

            float voltage = 0.0f;

            // PID somente durante o ensaio
            if (experiment_active)
            {
                voltage = pid_compute(
                    temperature,
                    setpoint
                );
            }
            else
            {
                voltage = 0.0f;
            }

            // Acionamento do Peltier
            pwm_set_voltage(voltage);

            float error = temperature - setpoint;

            float duty =
                (voltage / PID_VOLTAGE_MAX) * 100.0f;

            ESP_LOGI(
                TAG,
                "T=%.2f C | SP=%.2f C | Erro=%.2f C | V=%.2f V | Duty=%.2f%%",
                temperature,
                setpoint,
                error,
                voltage,
                duty
            );

            // Formato:
            // DATA,tempo_ms,T,SP,Erro,V,Duty

            printf(
                "DATA,%lu,%.2f,%.2f,%.2f,%.3f,%.2f\n",
                (unsigned long)timestamp_ms,
                temperature,
                setpoint,
                error,
                voltage,
                duty
            );
        }

        else if (err == ESP_ERR_INVALID_RESPONSE)
        {
            ESP_LOGE(
                TAG,
                "Termopar desconectado!"
            );

            // Desliga a saida por seguranca
            pwm_set_voltage(0.0f);
        }

        else
        {
            ESP_LOGE(
                TAG,
                "Erro SPI: %s",
                esp_err_to_name(err)
            );

            pwm_set_voltage(0.0f);
        }

        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(SAMPLE_PERIOD_MS)
        );
    }
}

// =====================================================
// EXECUCAO DE UM PATAMAR
// =====================================================

static void execute_stage(
    uint8_t stage,
    float setpoint,
    uint32_t duration_s
)
{
    uint32_t timestamp_ms =
        (uint32_t)(esp_timer_get_time() / 1000);

    // Atualiza a referencia
    current_setpoint = setpoint;

    // Reinicia os estados do PID
    pid_reset();

    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "INICIO DO PATAMAR %d", stage);
    ESP_LOGI(TAG, "Setpoint: %.2f C", setpoint);
    ESP_LOGI(
        TAG,
        "Duracao: %lu s",
        (unsigned long)duration_s
    );
    ESP_LOGI(TAG, "================================");

    printf(
        "EVENTO,INICIO_PATAMAR_%d,%lu,%.2f,%lu\n",
        stage,
        (unsigned long)timestamp_ms,
        setpoint,
        (unsigned long)duration_s
    );

    vTaskDelay(
        pdMS_TO_TICKS(duration_s * 1000)
    );
}

// =====================================================
// TAREFA DE EXECUCAO DO ENSAIO
// =====================================================

static void experiment_task(void *pvParameters)
{
    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "CONFIGURACAO DO CONTROLADOR PID");
    ESP_LOGI(TAG, "Kp = %.4f", PID_KP);
    ESP_LOGI(TAG, "Ki = %.4f", PID_KI);
    ESP_LOGI(TAG, "Kd = %.4f", PID_KD);
    ESP_LOGI(TAG, "Vmin = %.2f V", PID_VOLTAGE_MIN);
    ESP_LOGI(TAG, "Vmax = %.2f V", PID_VOLTAGE_MAX);
    ESP_LOGI(TAG, "================================");

    // Habilita o ensaio
    experiment_active = true;

    // Primeiro patamar: 20 graus
    execute_stage(
        1,
        SP_STAGE_1,
        STAGE_1_DURATION_S
    );

    // Segundo patamar: 15 graus
    execute_stage(
        2,
        SP_STAGE_2,
        STAGE_2_DURATION_S
    );

    // Terceiro patamar: 10 graus
    execute_stage(
        3,
        SP_STAGE_3,
        STAGE_3_DURATION_S
    );

    // =================================================
    // FINALIZACAO DO ENSAIO
    // =================================================

    uint32_t timestamp_ms =
        (uint32_t)(esp_timer_get_time() / 1000);

    // Desabilita o controle antes de desligar o PWM
    experiment_active = false;

    pwm_set_voltage(0.0f);

    printf(
        "EVENTO,FIM_ENSAIO,%lu,0.0\n",
        (unsigned long)timestamp_ms
    );

    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "ENSAIO FINALIZADO");
    ESP_LOGI(TAG, "PWM DESLIGADO");
    ESP_LOGI(TAG, "================================");

    while (1)
    {
        vTaskDelay(
            pdMS_TO_TICKS(1000)
        );
    }
}

// =====================================================
// APP MAIN
// =====================================================

void app_main(void)
{
    ESP_LOGI(TAG, "Inicializando sistema...");

    // =================================================
    // CONFIGURACAO DO PWM
    // =================================================

    pwm_init();

    // PWM inicialmente desligado
    pwm_set_duty(0.0f);

    ESP_LOGI(
        TAG,
        "PWM configurado: %d Hz",
        PWM_FREQUENCY
    );

    // =================================================
    // INICIALIZACAO DO MAX6675
    // =================================================

    ESP_ERROR_CHECK(max6675_init());

    ESP_LOGI(TAG, "MAX6675 inicializado!");

    // =================================================
    // CRIACAO DA TAREFA DE TEMPERATURA
    // =================================================

    BaseType_t result = xTaskCreate(
        temperature_task,
        "temperature_task",
        4096,
        NULL,
        5,
        NULL
    );

    if (result != pdPASS)
    {
        ESP_LOGE(
            TAG,
            "Falha ao criar tarefa PID!"
        );

        return;
    }

    // =================================================
    // CRIACAO DA TAREFA DO ENSAIO
    // =================================================

    result = xTaskCreate(
        experiment_task,
        "experiment_task",
        4096,
        NULL,
        6,
        NULL
    );

    if (result != pdPASS)
    {
        ESP_LOGE(
            TAG,
            "Falha ao criar tarefa do ensaio!"
        );

        experiment_active = false;
        pwm_set_voltage(0.0f);
    }
}
