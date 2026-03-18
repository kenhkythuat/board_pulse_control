#include <stdio.h>
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

// ===== PIN CONFIG =====
#define ENC_A GPIO_NUM_32
#define ENC_B GPIO_NUM_33

#define OUT_A GPIO_NUM_22
#define OUT_B GPIO_NUM_23

#define ML_PER_PULSE 5
int total_ml = 0;

// ===== SCALE =====
#define SCALE_FACTOR 100
#define SCALE_BASE 100
// timer reset pulse

#define TIMEOUT_MS 5000
TickType_t last_pulse_tick = 0;

// ===== STRUCT EVENT =====
typedef struct
{
    int dir;
} enc_event_t;

static QueueHandle_t enc_queue;

// ===== QUADRATURE =====
static uint8_t quad_state = 0;

const uint8_t quad_table[4][2] = {
    {0, 0}, {1, 0}, {1, 1}, {0, 1}};

static inline void quad_step(int dir)
{
    if (dir > 0)
        quad_state = (quad_state + 1) & 3;
    else
        quad_state = (quad_state + 3) & 3;

    gpio_set_level(OUT_A, quad_table[quad_state][0]);
    gpio_set_level(OUT_B, quad_table[quad_state][1]);
}

// ===== ISR =====
static int last_A = 0;
static int last_B = 0;

void IRAM_ATTR encoder_isr(void *arg)
{
    int A = gpio_get_level(ENC_A);
    int B = gpio_get_level(ENC_B);

    int dir = 0;

    if (A != last_A)
    {
        dir = (A == B) ? 1 : -1;
        last_A = A;
    }
    else if (B != last_B)
    {
        dir = (A != B) ? 1 : -1;
        last_B = B;
    }

    if (dir != 0)
    {
        enc_event_t evt = {.dir = dir};
        xQueueSendFromISR(enc_queue, &evt, NULL);
    }
}

// ===== TASK =====
void encoder_task(void *arg)
{
    enc_event_t evt;

    int acc = 0;
    int in_count = 0;
    int out_count = 0;

while (1)
{
    if (xQueueReceive(enc_queue, &evt, pdMS_TO_TICKS(100)))
    {
        // có xung → xử lý như trên

        last_pulse_tick = xTaskGetTickCount();

        in_count += evt.dir;
        total_ml += evt.dir * ML_PER_PULSE;

        acc += evt.dir * SCALE_FACTOR;

        if (acc >= SCALE_BASE)
        {
            quad_step(1);
            acc -= SCALE_BASE;
            out_count++;
        }
        else if (acc <= -SCALE_BASE)
        {
            quad_step(-1);
            acc += SCALE_BASE;
            out_count--;
        }

        printf("IN: %d | OUT: %d | Volume: %.3f L\n",
               in_count,
               out_count,
               total_ml / 1000.0);
    }

    // kiểm tra timeout 5s
    if ((xTaskGetTickCount() - last_pulse_tick) > pdMS_TO_TICKS(TIMEOUT_MS))
    {
        if (in_count != 0 || out_count != 0)
        {
            printf("=== NEW SESSION (timeout 5s) ===\n");

            in_count = 0;
            out_count = 0;
            total_ml = 0;
            acc = 0;
        }

        // tránh reset liên tục
        last_pulse_tick = xTaskGetTickCount();
    }
}
}

// ===== INIT =====
void gpio_init_all()
{
    // input
    gpio_config_t in = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << ENC_A) | (1ULL << ENC_B),
        .intr_type = GPIO_INTR_ANYEDGE};
    gpio_config(&in);

    // output
    gpio_config_t out = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << OUT_A) | (1ULL << OUT_B),
    };
    gpio_config(&out);

    last_A = gpio_get_level(ENC_A);
    last_B = gpio_get_level(ENC_B);

    gpio_install_isr_service(0);
    gpio_isr_handler_add(ENC_A, encoder_isr, NULL);
    gpio_isr_handler_add(ENC_B, encoder_isr, NULL);
}

// ===== MAIN =====
void app_main(void)
{
    enc_queue = xQueueCreate(100, sizeof(enc_event_t));

    gpio_init_all();

    xTaskCreate(encoder_task, "encoder_task", 4096, NULL, 5, NULL);
}