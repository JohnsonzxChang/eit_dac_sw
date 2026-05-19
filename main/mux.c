#include "mux.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "mux";

static void init_pin(gpio_num_t pin)
{
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    gpio_set_level(pin, 0);
}

esp_err_t mux_init(void)
{
    /* MUX A */
    init_pin(MUXA_PIN_DEC_A);
    init_pin(MUXA_PIN_DEC_B);
    init_pin(MUXA_PIN_A0);
    init_pin(MUXA_PIN_A1);
    init_pin(MUXA_PIN_A2);
    ESP_LOGI(TAG, "MUX_A init: DEC=GPIO%d,%d  ADDR=GPIO%d,%d,%d",
             MUXA_PIN_DEC_A, MUXA_PIN_DEC_B,
             MUXA_PIN_A0, MUXA_PIN_A1, MUXA_PIN_A2);

    /* MUX B */
    init_pin(MUXB_PIN_DEC_A);
    init_pin(MUXB_PIN_DEC_B);
    init_pin(MUXB_PIN_A0);
    init_pin(MUXB_PIN_A1);
    init_pin(MUXB_PIN_A2);
    ESP_LOGI(TAG, "MUX_B init: DEC=GPIO%d,%d  ADDR=GPIO%d,%d,%d",
             MUXB_PIN_DEC_A, MUXB_PIN_DEC_B,
             MUXB_PIN_A0, MUXB_PIN_A1, MUXB_PIN_A2);

    return ESP_OK;
}

static esp_err_t mux_select_impl(uint8_t n,
                                  gpio_num_t dec_a, gpio_num_t dec_b,
                                  gpio_num_t a0, gpio_num_t a1, gpio_num_t a2)
{
    if (n >= MUX_TOTAL_CH) return ESP_ERR_INVALID_ARG;

    uint8_t chip = n / MUX_CH_PER_CHIP;
    uint8_t ch   = n % MUX_CH_PER_CHIP;

    gpio_set_level(dec_a, (chip >> 0) & 1);
    gpio_set_level(dec_b, (chip >> 1) & 1);

    gpio_set_level(a0, (ch >> 0) & 1);
    gpio_set_level(a1, (ch >> 1) & 1);
    gpio_set_level(a2, (ch >> 2) & 1);

    return ESP_OK;
}

esp_err_t muxa_select(uint8_t n)
{
    return mux_select_impl(n,
        MUXA_PIN_DEC_A, MUXA_PIN_DEC_B,
        MUXA_PIN_A0, MUXA_PIN_A1, MUXA_PIN_A2);
}

esp_err_t muxb_select(uint8_t n)
{
    return mux_select_impl(n,
        MUXB_PIN_DEC_A, MUXB_PIN_DEC_B,
        MUXB_PIN_A0, MUXB_PIN_A1, MUXB_PIN_A2);
}

void mux_all_off(void)
{
    /* 译码器选 Y3 (A=1,B=1), Y3 悬空 → Y0~Y2 全 HIGH → 所有 EN̄=HIGH → 全 OFF */
    gpio_set_level(MUXA_PIN_DEC_A, 1);
    gpio_set_level(MUXA_PIN_DEC_B, 1);
    gpio_set_level(MUXB_PIN_DEC_A, 1);
    gpio_set_level(MUXB_PIN_DEC_B, 1);
    ESP_LOGI(TAG, "MUX all OFF (Y3 selected, no chip connected)");
}
