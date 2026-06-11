/**
 * ============================================================================
 * CONTROLE TRAFFIC RIDER  -  v1 + SMP (multicore)
 * ----------------------------------------------------------------------------
 * Raspberry Pi Pico 2 (RP2350) + FreeRTOS em modo SMP (2 cores).
 * MPU6050 (I2C) + 4 botoes (IRQ) + LED status + audio buzina (PWM) + USB-CDC (datagrama).
 *
 * Estrutura RTOS (sem variaveis globais de estado; toda comunicacao por
 * fila/semaforo):
 *
 *   MPU6050 --I2C--> imu_task --xQueueMPU--> fusion_task --xQueueSteer--\
 *                                                                        +-> uart_task --USB--> PC
 *   4 botoes --IRQ--> btn_isr --xSemBtn--> button_task --xQueueButtons--/
 *
 *   stdio_usb_connected() --(polling)--> led_task --GPIO--> LED status
 *
 * SMP - afinidade de core (igual a logica do lab de RTOS):
 *   Core 0: imu, button, uart, led   -> pipeline de I/O, baixa latencia
 *   Core 1: fusion                   -> AHRS/FPU pesado, core dedicado
 *   (quando a ai_task do Edge Impulse entrar, ela vai para o Core 1 tambem.)
 *
 * Requer no FreeRTOSConfig.h (voce ja tem, pois o lab de SMP compila):
 *   configNUMBER_OF_CORES        = 2   (vem do CMakeLists)
 *   configUSE_CORE_AFFINITY      = 1
 *   configRUN_MULTIPLE_PRIORITIES= 1   (essencial: deixa fusion rodar no Core 1
 *                                       em paralelo com tasks de prio diferente
 *                                       no Core 0)
 * ============================================================================
 */

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <queue.h>

#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "pico/time.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/irq.h"
#include "hardware/clocks.h"
#include "mpu6050.h"

#include "buzina.h"

#include "Fusion.h"
#include <math.h>

// ============================================================================
// HARDWARE
// ============================================================================
#define MPU_ADDRESS    0x68
#define I2C_SDA_GPIO   4
#define I2C_SCL_GPIO   5
#define I2C_BAUD       (400 * 1000)

// LED unico de status (digital): aceso = USB ok, piscando = sem PC,
// 3 piscadas rapidas = calibrou. (GP17 e' o audio e divide o slice de PWM
// com o GP16, entao o LED NAO pode ser PWM - fica em GPIO digital.)
#define LED_PIN        16

// Audio (buzina) por PWM + IRQ, mesmo esquema do lab de audio.
#define AUDIO_PIN        17
#define AUDIO_PWM_WRAP   250   // amostras 0..250 (formato do lab)
// 1 = toca a buzina por 1s no boot (teste de driver+hardware, antes do RTOS).
// Bipou no boot = audio OK, problema esta em outro lugar. Volte p/ 0 depois.
#define AUDIO_BOOT_BEEP  1

// Botoes: ativos em nivel BAIXO (pull-up interno). Pressionado => gpio_get==0.
#define BTN_ACCEL_PIN  15
#define BTN_BRAKE_PIN  14
#define BTN_HORN_PIN   12
#define BTN_CALIB_PIN  13    // calibrar: zera inclinacao (roll) e altura

// Pinos de instrumentacao para o Saleae (lab RTOS).
#define IMU_TASK_PIN     6
#define FUSION_TASK_PIN  7
#define LED_TASK_PIN     8
#define UART_TASK_PIN    9

// ============================================================================
// INSTRUMENTACAO DE STACK
//   0 = build "joga" (stream limpo, SEM printf). USE ESTE para jogar.
//   1 = imprime high-water-mark das stacks (so para o lab). O printf SUJA o
//       stream do datagrama, entao o jogo nao funciona com isto ligado.
//       Requer configUSE_TRACE_FACILITY=1 e INCLUDE_uxTaskGetStackHighWaterMark=1.
// ============================================================================
#define ENABLE_STACK_MONITOR 0

// ============================================================================
// SMP / AFINIDADE
// ============================================================================
#define CORE_0 (1 << 0)
#define CORE_1 (1 << 1)

// ============================================================================
// PROTOCOLO  (datagrama de 4 bytes - formato SYNC-first, igual ao seu main.py)
//   ordem na serial:  SYNC(0xFF)  AXIS  VAL_0(LSB)  VAL_1(MSB)
//   VAL = inteiro de 16 bits COM sinal (little-endian, complemento de dois).
// ============================================================================
#define SYNC_BYTE      0xFF
#define AXIS_STEER     0     // canal 0: estercamento (-255..+255)
#define AXIS_BUTTONS   1     // canal 1: bitmask de botoes/gestos

// Bits do canal 1 (devem casar com o script Python).
// Bit 3 (antigo pause) ficou livre: o botao de calibrar e LOCAL, nao vai pro PC.
#define BIT_ACCEL    0   // -> tecla UP
#define BIT_BRAKE    1   // -> tecla DOWN
#define BIT_HORN     2   // -> tecla H (audio/buzina)
#define BIT_WHEELIE  4   // -> wheelie por ALTURA (sobe >30cm da calibracao)

// ============================================================================
// ESTERCAMENTO (roll do IMU)
// ============================================================================
#define STEER_MAX_DEG    40.0f
#define STEER_LIMIT      255
#define STEER_DEADZONE   8
#define STEER_INVERT     0     // 1 inverte o sentido se virar pro lado errado

// ============================================================================
// WHEELIE - dois modos, escolhidos por WHEELIE_BY_LIFT:
//
//  1 = LEVANTAR o guidao ~10 cm (gesto de subida).
//      Integra a aceleracao vertical (frame da Terra) -> velocidade ->
//      deslocamento. Deslocamento absoluto por IMU DERIVA, entao a
//      referencia e' re-zerada continuamente quando o controle esta parado
//      (ZUPT tambem decai alt_z). Cada deteccao vira uma integracao CURTA
//      e fresca: "subiu 10cm agora" / "desceu 8cm agora" - o drift nao
//      acumula enquanto voce segura no alto. Limitacao honesta: o gesto
//      precisa ser deliberado (~0.3 a 1s); subir devagar demais (>2s) o
//      filtro come. Esterco continua no roll (o guidao fica nivelado).
//
//  0 = GIRAR pra tras (pitch > 25 graus) - modo validado, zero drift.
//      Durante o wheelie o esterco troca pro delta de yaw.
// ============================================================================
#define WHEELIE_BY_LIFT      0

// -- modo LIFT --
#define WHEELIE_UP_M         0.10f    // subiu 10 cm -> empina
#define WHEELIE_DOWN_M       0.08f    // desceu 8 cm -> solta
#define GRAVITY_MS2          9.80665f
#define VEL_LEAK             0.999f   // vazamento leve da velocidade
#define ZUPT_ACC_G           0.04f    // |acel terra| < 0.04g => parado
#define ZUPT_VEL_DECAY       0.85f    // parado: mata a velocidade...
#define ZUPT_ALT_DECAY       0.98f    // ...e re-zera a referencia (tau ~0.5s)

// -- modo PITCH --
#define WHEELIE_ON_DEG       25.0f
#define WHEELIE_OFF_DEG      18.0f
#define WHEELIE_PITCH_SIGN   (-1.0f)  // sentido: girar pra TRAS empina
#define WHEELIE_STEER_INVERT 1        // 1 inverte a curva durante o wheelie

// ============================================================================
// PERIODOS (multiplos de 10ms; tick = 100 Hz)
// ============================================================================
#define IMU_PERIOD_MS    10    // 100 Hz
#define UART_PERIOD_MS   20    // 50 Hz
#define LED_PERIOD_MS    100   // 10 Hz
#define DEBOUNCE_MS      20

// ============================================================================
// TIPOS
// ============================================================================
typedef struct mpu_data {
    int16_t  accel[3];
    int16_t  gyro[3];
    uint64_t timestamp_us;
} mpu_data_t;

// ============================================================================
// HANDLES RTOS (escopo de arquivo - sao handles, nao "estado global")
// ============================================================================
static QueueHandle_t     xQueueMPU;       // imu_task    -> fusion_task
static QueueHandle_t     xQueueSteer;     // fusion_task  -> uart_task  (mailbox)
static QueueHandle_t     xQueueButtons;   // button_task  -> uart_task  (mailbox)
static QueueHandle_t     xQueueWheelie;   // fusion_task  -> uart_task  (mailbox)
static QueueHandle_t     xQueueDebug;     // fusion_task  -> uart_task  (mailbox, so debug)
static QueueHandle_t     xQueueLedEvent;  // fusion_task  -> led_task   (mailbox)
static SemaphoreHandle_t xSemaphoreBtn;   // ISR          -> button_task
static SemaphoreHandle_t xSemaphoreCalib; // button_task  -> fusion_task

// ============================================================================
// HELPERS
// ============================================================================
static inline void instrument_pin_init(uint pin) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
}

static void mpu6050_init(void) {
    i2c_init(i2c_default, I2C_BAUD);
    gpio_set_function(I2C_SDA_GPIO, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_GPIO, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_GPIO);
    gpio_pull_up(I2C_SCL_GPIO);

    uint8_t buf[] = {MPUREG_PWR_MGMT_1, 0x00};  // tira do sleep
    i2c_write_blocking(i2c_default, MPU_ADDRESS, buf, 2, false);
}

static void mpu6050_read_raw(int16_t accel[3], int16_t gyro[3], int16_t *temp) {
    uint8_t buffer[14];
    uint8_t reg = MPUREG_ACCEL_XOUT_H;  // 0x3B

    i2c_write_blocking(i2c_default, MPU_ADDRESS, &reg, 1, true);
    i2c_read_blocking(i2c_default, MPU_ADDRESS, buffer, 14, false);

    for (int i = 0; i < 3; i++)
        accel[i] = (int16_t)((buffer[i * 2] << 8) | buffer[(i * 2) + 1]);
    *temp = (int16_t)((buffer[6] << 8) | buffer[7]);
    for (int i = 0; i < 3; i++)
        gyro[i] = (int16_t)((buffer[8 + i * 2] << 8) | buffer[8 + (i * 2) + 1]);
}

// 1 datagrama: SYNC, AXIS, LSB, MSB  (mesmo formato do main.py do mouse).
static void send_datagram(uint8_t axis, int16_t value) {
    putchar_raw(SYNC_BYTE);
    putchar_raw(axis);
    putchar_raw((uint8_t)(value & 0xFF));          // VAL_0 (LSB)
    putchar_raw((uint8_t)((value >> 8) & 0xFF));   // VAL_1 (MSB)
}

// ============================================================================
// DRIVER DE AUDIO (buzina) - mesmo esquema do lab de audio (PWM_IRQ_WRAP),
// porem SEM variaveis globais (regra 4_4 do checker):
//   - liga/desliga = habilitar/desabilitar a IRQ do slice (estado no hardware)
//   - posicao do sample = static LOCAL da ISR (escopo de funcao)
// A unica interface p/ as tasks e' audio_horn_set().
// ============================================================================
static void audio_horn_set(bool on);   // usada no auto-teste do audio_init

static void pwm_audio_irq_handler(void) {
    static uint32_t pos = 0;   // estado local da ISR, nao e' var global
    pwm_clear_irq(pwm_gpio_to_slice_num(AUDIO_PIN));

    // repete cada amostra 8 ciclos (>>3), igual ao lab; LOOP continuo
    pwm_set_gpio_level(AUDIO_PIN, BUZINA_DATA[pos >> 3]);
    pos++;
    if (pos >= ((uint32_t)BUZINA_DATA_LENGTH << 3))
        pos = 0;
}

static void audio_init(void) {
    gpio_set_function(AUDIO_PIN, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(AUDIO_PIN);

    pwm_clear_irq(slice);
    pwm_set_irq_enabled(slice, false);   // buzina comeca desligada
    irq_set_exclusive_handler(PWM_IRQ_WRAP, pwm_audio_irq_handler);
    irq_set_enabled(PWM_IRQ_WRAP, true);

    // NAO usamos set_sys_clock_khz(176 MHz) como no lab: mudar o clock depois
    // do FreeRTOS configurado quebraria o tick (configCPU_CLOCK_HZ) e o baud
    // do I2C. Em vez disso, o clkdiv e' calculado p/ o clock REAL do sistema:
    //   taxa de IRQ desejada = 8 * sample_rate (cada amostra repete 8x)
    float div = (float)clock_get_hz(clk_sys) /
                ((float)(AUDIO_PWM_WRAP + 1) * (float)(BUZINA_SAMPLE_RATE * 8));

    pwm_config config = pwm_get_default_config();
    pwm_config_set_clkdiv(&config, div);
    pwm_config_set_wrap(&config, AUDIO_PWM_WRAP);
    pwm_init(slice, &config, true);

    pwm_set_gpio_level(AUDIO_PIN, 0);

#if AUDIO_BOOT_BEEP
    // Auto-teste: 1s de buzina no boot, sem depender de task/botao/PC.
    audio_horn_set(true);
    sleep_ms(1000);
    audio_horn_set(false);
#endif
}

// Chamada pela button_task: liga/desliga a buzina (toca enquanto pressionado).
// O "estado" e' o proprio enable da IRQ do slice - nada de variavel global.
static void audio_horn_set(bool on) {
    uint slice = pwm_gpio_to_slice_num(AUDIO_PIN);
    if (on) {
        pwm_clear_irq(slice);
        pwm_set_irq_enabled(slice, true);    // ISR volta a streamar o sample
    } else {
        pwm_set_irq_enabled(slice, false);   // ISR para de rodar
        pwm_set_gpio_level(AUDIO_PIN, 0);    // silencio
    }
}

// ============================================================================
// ISR DOS BOTOES (uma callback p/ os 4 GPIOs; so acorda a task)
// ============================================================================
static void btn_isr(uint gpio, uint32_t events) {
    (void)gpio;
    (void)events;
    BaseType_t hpw = pdFALSE;
    xSemaphoreGiveFromISR(xSemaphoreBtn, &hpw);
    portYIELD_FROM_ISR(hpw);
}

// ============================================================================
// TASKS
// ============================================================================

void imu_task(void *p) {
    (void)p;
    instrument_pin_init(IMU_TASK_PIN);
    mpu6050_init();

    TickType_t xLastWake = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(IMU_PERIOD_MS);

    while (true) {
        gpio_put(IMU_TASK_PIN, 1);

        mpu_data_t data;
        int16_t temp;
        mpu6050_read_raw(data.accel, data.gyro, &temp);
        data.timestamp_us = time_us_64();
        xQueueSend(xQueueMPU, &data, 0);

        gpio_put(IMU_TASK_PIN, 0);
        vTaskDelayUntil(&xLastWake, xPeriod);
    }
}

void fusion_task(void *p) {
    (void)p;
    instrument_pin_init(FUSION_TASK_PIN);

    FusionAhrs ahrs;
    FusionAhrsInitialise(&ahrs);

    mpu_data_t data;
    uint64_t last_ts_us = 0;
    bool first_dt = true;

    // Estado LOCAL da task (nao e global): calibracao e wheelie.
    float   roll_offset  = 0.0f;
    uint8_t wheelie      = 0;
    uint8_t wheelie_last = 0xFF;   // forca 1o envio
#if WHEELIE_BY_LIFT
    float   vel_z = 0.0f;          // m/s   (integracao c/ ZUPT)
    float   alt_z = 0.0f;          // m, relativo a referencia auto-zerada
#else
    float   pitch_offset = 0.0f;
    float   yaw_ref      = 0.0f;   // yaw no instante em que empinou
#endif

    while (true) {
        if (xQueueReceive(xQueueMPU, &data, portMAX_DELAY)) {
            gpio_put(FUSION_TASK_PIN, 1);

            float dt;
            if (first_dt) { dt = (float)IMU_PERIOD_MS / 1000.0f; first_dt = false; }
            else          { dt = (float)(data.timestamp_us - last_ts_us) / 1e6f; }
            last_ts_us = data.timestamp_us;

            FusionVector gyro = {
                .axis.x = data.gyro[0] / 131.0f,
                .axis.y = data.gyro[1] / 131.0f,
                .axis.z = data.gyro[2] / 131.0f,
            };
            FusionVector accel = {
                .axis.x = data.accel[0] / 16384.0f,
                .axis.y = data.accel[1] / 16384.0f,
                .axis.z = data.accel[2] / 16384.0f,
            };

            FusionAhrsUpdateNoMagnetometer(&ahrs, gyro, accel, dt);
            FusionEuler e = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&ahrs));

            // ---- CALIBRACAO: captura referencias neutras ----
            if (xSemaphoreTake(xSemaphoreCalib, 0) == pdTRUE) {
                roll_offset  = e.angle.roll;
#if WHEELIE_BY_LIFT
                vel_z = 0.0f;
                alt_z = 0.0f;
#else
                pitch_offset = e.angle.pitch;
#endif
                uint8_t evt = 1;
                xQueueOverwrite(xQueueLedEvent, &evt);  // feedback no LED
            }

#if WHEELIE_BY_LIFT
            // ---- WHEELIE: levantou o guidao ~10 cm ----
            FusionVector ea = FusionAhrsGetEarthAcceleration(&ahrs); // em g
            vel_z = vel_z * VEL_LEAK + (ea.axis.z * GRAVITY_MS2) * dt;
            if (fabsf(ea.axis.z) < ZUPT_ACC_G) {
                vel_z *= ZUPT_VEL_DECAY;   // parado: mata velocidade
                alt_z *= ZUPT_ALT_DECAY;   // e traz a referencia p/ ca
            }
            alt_z += vel_z * dt;

            if (!wheelie && alt_z > WHEELIE_UP_M) {
                wheelie = 1;
                alt_z = 0.0f; vel_z = 0.0f;   // proxima deteccao parte do alto
            } else if (wheelie && alt_z < -WHEELIE_DOWN_M) {
                wheelie = 0;
                alt_z = 0.0f; vel_z = 0.0f;   // e desta parte de baixo
            }
#else
            // ---- WHEELIE: girou o guidao pra tras (pitch), com histerese ----
            float pitch = WHEELIE_PITCH_SIGN * (e.angle.pitch - pitch_offset);
            if (!wheelie && pitch > WHEELIE_ON_DEG) {
                wheelie = 1;
                yaw_ref = e.angle.yaw;   // referencia p/ estercar durante o wheelie
            } else if (wheelie && pitch < WHEELIE_OFF_DEG) {
                wheelie = 0;
            }
#endif
            if (wheelie != wheelie_last) {
                wheelie_last = wheelie;
                xQueueOverwrite(xQueueWheelie, &wheelie);
            }

#if DEBUG_PITCH && !WHEELIE_BY_LIFT
            int16_t dbg = (int16_t)pitch;
            xQueueOverwrite(xQueueDebug, &dbg);
#elif DEBUG_PITCH && WHEELIE_BY_LIFT
            int16_t dbg = (int16_t)(alt_z * 100.0f);   // telemetria em cm
            xQueueOverwrite(xQueueDebug, &dbg);
#endif

            // ---- ESTERCO ----
#if WHEELIE_BY_LIFT
            // Guidao fica nivelado no lift: roll vale sempre.
            float roll = e.angle.roll - roll_offset;
#else
            // Modo pitch: durante o wheelie o eixo de virar muda -> delta de yaw.
            float roll;
            if (wheelie) {
                float dyaw = e.angle.yaw - yaw_ref;
                if (dyaw >  180.0f) dyaw -= 360.0f;   // wrap -180..180
                if (dyaw < -180.0f) dyaw += 360.0f;
#if WHEELIE_STEER_INVERT
                dyaw = -dyaw;
#endif
                roll = dyaw;
            } else {
                roll = e.angle.roll - roll_offset;
            }
#endif
            int32_t steer = (int32_t)(roll / STEER_MAX_DEG * STEER_LIMIT);
#if STEER_INVERT
            steer = -steer;
#endif
            if (steer >  STEER_LIMIT) steer =  STEER_LIMIT;
            if (steer < -STEER_LIMIT) steer = -STEER_LIMIT;
            if (steer > -STEER_DEADZONE && steer < STEER_DEADZONE) steer = 0;

            int16_t steer16 = (int16_t)steer;
            xQueueOverwrite(xQueueSteer, &steer16);

            gpio_put(FUSION_TASK_PIN, 0);
        }
    }
}

void button_task(void *p) {
    (void)p;
    uint16_t last_mask  = 0xFFFF;  // forca o 1o envio
    bool     calib_last = false;

    while (true) {
        if (xSemaphoreTake(xSemaphoreBtn, portMAX_DELAY) == pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_MS));

            uint16_t mask = 0;
            if (!gpio_get(BTN_ACCEL_PIN)) mask |= (1u << BIT_ACCEL);
            if (!gpio_get(BTN_BRAKE_PIN)) mask |= (1u << BIT_BRAKE);
            if (!gpio_get(BTN_HORN_PIN))  mask |= (1u << BIT_HORN);

            // Buzina toca no proprio controle (audio PWM) enquanto pressionada.
            audio_horn_set((mask >> BIT_HORN) & 1u);

            // Calibrar e LOCAL: nao entra no mask, vira evento p/ fusion_task.
            bool calib_now = !gpio_get(BTN_CALIB_PIN);
            if (calib_now && !calib_last) xSemaphoreGive(xSemaphoreCalib);
            calib_last = calib_now;

            if (mask != last_mask) {
                last_mask = mask;
                xQueueOverwrite(xQueueButtons, &mask);
            }
        }
    }
}

void uart_task(void *p) {
    (void)p;
    instrument_pin_init(UART_TASK_PIN);

    TickType_t xLastWake = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(UART_PERIOD_MS);

    int16_t  steer   = 0;
    uint16_t btns    = 0;
    uint8_t  wheelie = 0;

    while (true) {
        gpio_put(UART_TASK_PIN, 1);

        xQueuePeek(xQueueSteer,   &steer,   0);
        xQueuePeek(xQueueButtons, &btns,    0);
        xQueuePeek(xQueueWheelie, &wheelie, 0);

        uint16_t mask = btns | ((uint16_t)wheelie << BIT_WHEELIE);

        send_datagram(AXIS_STEER,   steer);
        send_datagram(AXIS_BUTTONS, (int16_t)mask);
#if DEBUG_PITCH
        int16_t dbg = 0;
        xQueuePeek(xQueueDebug, &dbg, 0);
        send_datagram(AXIS_DEBUG, dbg);
#endif

        gpio_put(UART_TASK_PIN, 0);
        vTaskDelayUntil(&xLastWake, xPeriod);
    }
}

void led_task(void *p) {
    (void)p;
    instrument_pin_init(LED_TASK_PIN);

    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_put(LED_PIN, 0);

    const TickType_t xPeriod = pdMS_TO_TICKS(LED_PERIOD_MS);
    bool blink = false;

    while (true) {
        gpio_put(LED_TASK_PIN, 1);

        // O receive com timeout substitui o vTaskDelay (mesmo periodo).
        uint8_t evt;
        if (xQueueReceive(xQueueLedEvent, &evt, xPeriod) == pdTRUE) {
            // Calibrou: 3 piscadas rapidas.
            gpio_put(LED_TASK_PIN, 0);
            for (int i = 0; i < 3; i++) {
                gpio_put(LED_PIN, 1); vTaskDelay(pdMS_TO_TICKS(80));
                gpio_put(LED_PIN, 0); vTaskDelay(pdMS_TO_TICKS(80));
            }
            continue;
        }

        if (stdio_usb_connected()) {
            gpio_put(LED_PIN, 1);          // aceso fixo = conectado
        } else {
            blink = !blink;                // pisca = sem PC
            gpio_put(LED_PIN, blink);
        }

        gpio_put(LED_TASK_PIN, 0);
    }
}

#if ENABLE_STACK_MONITOR
void stack_monitor_task(void *p) {
    (void)p;
    static TaskStatus_t tasks[16];
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        UBaseType_t n = uxTaskGetSystemState(tasks, 16, NULL);
        printf("+------------------+-------+\n");
        printf("| %-16s | %5s |\n", "task", "free");
        printf("+------------------+-------+\n");
        for (UBaseType_t i = 0; i < n; i++)
            printf("| %-16s | %5u |\n", tasks[i].pcTaskName,
                   (unsigned)tasks[i].usStackHighWaterMark);
        printf("+------------------+-------+\n");
        printf("| heap livre min   | %5u |\n",
               (unsigned)xPortGetMinimumEverFreeHeapSize());
        printf("+------------------+-------+\n\n");
    }
}
#endif

// ============================================================================
// MAIN
// ============================================================================
int main() {
    stdio_init_all();

    // Audio da buzina (PWM + IRQ no Core 0, configurado antes do scheduler).
    audio_init();


    // Botoes: entrada com pull-up + IRQ nas duas bordas (press e release).
    const uint btn_pins[] = {BTN_ACCEL_PIN, BTN_BRAKE_PIN, BTN_HORN_PIN, BTN_CALIB_PIN};
    for (int i = 0; i < 4; i++) {
        gpio_init(btn_pins[i]);
        gpio_set_dir(btn_pins[i], GPIO_IN);
        gpio_pull_up(btn_pins[i]);
    }
    gpio_set_irq_enabled_with_callback(btn_pins[0],
        GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE, true, &btn_isr);
    for (int i = 1; i < 4; i++)
        gpio_set_irq_enabled(btn_pins[i],
            GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE, true);

    // Filas e semaforo.
    xQueueMPU      = xQueueCreate(16, sizeof(mpu_data_t));
    xQueueSteer    = xQueueCreate(1,  sizeof(int16_t));    // mailbox
    xQueueButtons  = xQueueCreate(1,  sizeof(uint16_t));   // mailbox
    xQueueWheelie  = xQueueCreate(1,  sizeof(uint8_t));    // mailbox
    xQueueDebug    = xQueueCreate(1,  sizeof(int16_t));    // mailbox (debug)
    xQueueLedEvent = xQueueCreate(1,  sizeof(uint8_t));    // mailbox
    xSemaphoreBtn   = xSemaphoreCreateBinary();
    xSemaphoreCalib = xSemaphoreCreateBinary();

    // Tasks.
    TaskHandle_t hImu, hFusion, hButton, hUart, hLed;
    xTaskCreate(imu_task,    "imu",    256, NULL, 3, &hImu);
    xTaskCreate(fusion_task, "fusion", 512, NULL, 2, &hFusion);
    xTaskCreate(button_task, "button", 256, NULL, 3, &hButton);
    xTaskCreate(uart_task,   "uart",   256, NULL, 3, &hUart);
    xTaskCreate(led_task,    "led",    256, NULL, 1, &hLed);
#if ENABLE_STACK_MONITOR
    TaskHandle_t hMonitor;
    xTaskCreate(stack_monitor_task, "monitor", 512, NULL, 1, &hMonitor);
#endif

    // ---- SMP: afinidade de core (igual ao lab de RTOS) ----
    // Core 0 = pipeline de I/O; Core 1 = fusion (FPU pesado, dedicado).
    vTaskCoreAffinitySet(hImu,    CORE_0);
    vTaskCoreAffinitySet(hButton, CORE_0);
    vTaskCoreAffinitySet(hUart,   CORE_0);
    vTaskCoreAffinitySet(hLed,    CORE_0);
    vTaskCoreAffinitySet(hFusion, CORE_1);
#if ENABLE_STACK_MONITOR
    vTaskCoreAffinitySet(hMonitor, CORE_0);
#endif

    vTaskStartScheduler();

    while (true) { ; }
    return 0;
}