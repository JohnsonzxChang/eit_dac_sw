/*
 * ad9959.c — AD9959 4-channel DDS driver (GPIO bit-bang, 1-bit serial mode)
 *
 * 1-bit 2-wire mode (POR 默认):
 *   - 写: instruction + data 均在 SDIO_0, rising edge 采样
 *   - 读: instruction 在 SDIO_0, data 从 SDIO_0 回读 (falling edge 输出)
 *   - 不切换 2-bit 模式, 避免 RESET 未接时无法恢复
 */

#include "ad9959.h"

#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "rom/ets_sys.h"

static const char *TAG = "AD9959";

/* =========================================================================
 *  GPIO bit-bang 基础操作
 * ========================================================================= */
static inline void bb_sclk_high(void) { gpio_set_level(AD9959_PIN_SCLK, 1); }
static inline void bb_sclk_low(void)  { gpio_set_level(AD9959_PIN_SCLK, 0); }
static inline void bb_cs_low(void)    { gpio_set_level(AD9959_PIN_CS, 0); }
static inline void bb_cs_high(void)   { gpio_set_level(AD9959_PIN_CS, 1); }

static void bb_sdio0_set_input(void)
{
    gpio_set_direction(AD9959_PIN_SDIO0, GPIO_MODE_INPUT);
    gpio_set_pull_mode(AD9959_PIN_SDIO0, GPIO_FLOATING);
}

static void bb_sdio0_set_output(void)
{
    gpio_set_direction(AD9959_PIN_SDIO0, GPIO_MODE_OUTPUT);
}

/* ── 1-bit 写: 1 字节 SDIO_0, MSB first, 8 SCLK ─────────────── */
static void bb_send_byte_1bit(uint8_t byte)
{
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(AD9959_PIN_SDIO0, (byte >> i) & 1);
        bb_sclk_high();   /* rising edge → AD9959 采样 */
        bb_sclk_low();
    }
}

/* ── 2-bit 写: 1 字节, SDIO_0+SDIO_1, MSB first, 4 SCLK ─────── */
/*  仅用于启动时模式恢复 (从 2-bit 切回 1-bit)                     */
static void bb_send_byte_2bit(uint8_t byte)
{
    for (int i = 3; i >= 0; i--) {
        gpio_set_level(AD9959_PIN_SDIO1, (byte >> (2 * i + 1)) & 1);
        gpio_set_level(AD9959_PIN_SDIO0, (byte >> (2 * i))     & 1);
        bb_sclk_high();
        bb_sclk_low();
    }
}

/* ── 1-bit 读: 1 字节, MSB first, 8 SCLK ─────────────────────── */
/*  调用前: instruction 已发完, SCLK=LOW, SDIO_0 已切 input.
 *  Figure 42/46: AD9959 在 falling edge 驱动数据.
 *  instruction 最后一个 falling edge 已经驱动了 D7 (MSB),
 *  所以第一次应该先 sample 再 clock.                              */
static uint8_t bb_recv_byte_1bit(void)
{
    uint8_t byte = 0;
    for (int i = 7; i >= 0; i--) {
        ets_delay_us(1);                             /* t_DV ≥ 12 ns */
        int b = gpio_get_level(AD9959_PIN_SDIO0);
        byte |= (b << i);
        bb_sclk_high();
        bb_sclk_low();   /* falling edge → AD9959 驱动下一位 */
    }
    return byte;
}

/* ── 带 debug 的 1-bit 读 ─────────────────────────────────────── */
static uint8_t bb_recv_byte_1bit_dbg(const char *label, int byte_idx)
{
    uint8_t byte = 0;
    for (int i = 7; i >= 0; i--) {
        ets_delay_us(1);
        int b = gpio_get_level(AD9959_PIN_SDIO0);
        byte |= (b << i);
        ESP_LOGI(TAG, "  [%s] byte%d bit%d: SDIO0=%d",
                 label, byte_idx, 7 - i, b);
        bb_sclk_high();
        bb_sclk_low();
    }
    ESP_LOGI(TAG, "  [%s] byte%d = 0x%02X", label, byte_idx, byte);
    return byte;
}

/* =========================================================================
 *  GPIO 初始化
 * ========================================================================= */
static void ad9959_gpio_init(void)
{
    uint64_t pin_mask = (1ULL << AD9959_PIN_SCLK)      |
                        (1ULL << AD9959_PIN_SDIO0)      |
                        (1ULL << AD9959_PIN_SDIO1)      |
                        (1ULL << AD9959_PIN_CS)         |
                        (1ULL << AD9959_PIN_IO_UPDATE);
#if AD9959_PIN_RESET >= 0
    pin_mask |= (1ULL << AD9959_PIN_RESET);
#endif

    gpio_config_t out = {
        .pin_bit_mask = pin_mask,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&out));

    bb_sclk_low();
    bb_cs_high();
    gpio_set_level(AD9959_PIN_IO_UPDATE, 0);
    gpio_set_level(AD9959_PIN_SDIO0, 0);
    gpio_set_level(AD9959_PIN_SDIO1, 0);
#if AD9959_PIN_RESET >= 0
    gpio_set_level(AD9959_PIN_RESET, 0);
#endif
}

/* =========================================================================
 *  IO_UPDATE / RESET
 * ========================================================================= */
void ad9959_io_update(void)
{
    gpio_set_level(AD9959_PIN_IO_UPDATE, 1);
    ets_delay_us(1);
    gpio_set_level(AD9959_PIN_IO_UPDATE, 0);
}

esp_err_t ad9959_hw_reset(void)
{
#if AD9959_PIN_RESET >= 0
    gpio_set_level(AD9959_PIN_RESET, 1);
    ets_delay_us(5);
    gpio_set_level(AD9959_PIN_RESET, 0);
    ets_delay_us(5);
    ESP_LOGI(TAG, "Hardware reset complete");
#else
    ESP_LOGW(TAG, "RESET pin not connected, relying on power-on reset");
    vTaskDelay(pdMS_TO_TICKS(5));
#endif
    return ESP_OK;
}

/* =========================================================================
 *  写入 — 1-bit mode only
 * ========================================================================= */
esp_err_t ad9959_write_reg(uint8_t reg, const uint8_t *data, size_t len)
{
    if (len == 0 || len > 8) return ESP_ERR_INVALID_ARG;

    bb_sdio0_set_output();
    bb_cs_low();

    uint8_t instr = reg & 0x1F;   /* R/W=0 (write) */
    bb_send_byte_1bit(instr);

    for (size_t i = 0; i < len; i++)
        bb_send_byte_1bit(data[i]);

    bb_cs_high();
    return ESP_OK;
}

/* =========================================================================
 *  读取 — 1-bit mode, SDIO_0 bidirectional
 *  Figure 42: data valid on falling edge, t_DV ≥ 12 ns
 *  instruction 最后的 sclk_low (falling edge) 即驱动 D7 (MSB),
 *  所以 recv 从 sample 开始, 不是从 clock 开始.
 * ========================================================================= */
esp_err_t ad9959_read_reg(uint8_t reg, uint8_t *data, size_t len)
{
    if (len == 0 || len > 8) return ESP_ERR_INVALID_ARG;

    bb_sdio0_set_output();
    bb_cs_low();

    uint8_t instr = 0x80 | (reg & 0x1F);   /* R/W=1 (read) */
    bb_send_byte_1bit(instr);
    /* SCLK 现在是 LOW, 最后的 falling edge 已驱动 D7 */

    bb_sdio0_set_input();

    for (size_t i = 0; i < len; i++)
        data[i] = bb_recv_byte_1bit();

    bb_cs_high();
    bb_sdio0_set_output();
    return ESP_OK;
}

/* ── 带 debug 的读取 ─────────────────────────────────────────── */
static esp_err_t ad9959_read_reg_dbg(uint8_t reg, uint8_t *data,
                                      size_t len, const char *label)
{
    if (len == 0 || len > 8) return ESP_ERR_INVALID_ARG;

    uint8_t instr = 0x80 | (reg & 0x1F);
    ESP_LOGI(TAG, "  [%s] READ reg=0x%02X, instr=0x%02X, len=%d",
             label, reg, instr, (int)len);

    bb_sdio0_set_output();
    bb_cs_low();

    /* Instruction — 逐 bit 打印 */
    for (int i = 7; i >= 0; i--) {
        int b = (instr >> i) & 1;
        gpio_set_level(AD9959_PIN_SDIO0, b);
        ESP_LOGI(TAG, "  [%s] instr bit%d: SDIO0=%d", label, 7 - i, b);
        bb_sclk_high();
        bb_sclk_low();
    }
    /* SCLK=LOW, D7 已被 AD9959 驱动到 SDIO_0 */

    bb_sdio0_set_input();
    ets_delay_us(1);

    /* 翻转后立即看 D7 */
    int pre = gpio_get_level(AD9959_PIN_SDIO0);
    ESP_LOGI(TAG, "  [%s] after turnaround: SDIO0=%d (D7 preview)", label, pre);

    /* 读取 — 逐 bit 打印 */
    for (size_t i = 0; i < len; i++)
        data[i] = bb_recv_byte_1bit_dbg(label, (int)i);

    bb_cs_high();
    bb_sdio0_set_output();
    return ESP_OK;
}

/* =========================================================================
 *  Channel select
 * ========================================================================= */
esp_err_t ad9959_select_channels(uint8_t channel_mask)
{
    uint8_t csr = (channel_mask & AD9959_CSR_CH_ALL) | AD9959_CSR_MODE_1BIT;
    return ad9959_write_reg(AD9959_REG_CSR, &csr, 1);
}

/* =========================================================================
 *  PLL (FR1, 3 bytes)
 * ========================================================================= */
static esp_err_t ad9959_configure_pll(void)
{
    const uint8_t mult     = AD9959_PLL_MULT & 0x1F;
    const uint8_t vco_gain = (AD9959_SYSCLK_HZ > 255000000U) ? 1 : 0;

    uint8_t fr1[3] = {
        (uint8_t)((vco_gain << 7) | (mult << 2)),
        0x00,
        0x00,
    };
    ESP_LOGI(TAG, "PLL: FR1 = [0x%02X, 0x%02X, 0x%02X] (mult=%d, vco_gain=%d)",
             fr1[0], fr1[1], fr1[2], mult, vco_gain);
    esp_err_t err = ad9959_write_reg(AD9959_REG_FR1, fr1, 3);
    if (err != ESP_OK) return err;
    ad9959_io_update();
    vTaskDelay(pdMS_TO_TICKS(2));
    return ESP_OK;
}

/* =========================================================================
 *  CFR 默认值
 * ========================================================================= */
static esp_err_t ad9959_write_default_cfr(void)
{
    uint8_t cfr[3] = { 0x00, 0x03, 0x00 };
    ESP_LOGI(TAG, "CFR = [0x%02X, 0x%02X, 0x%02X]", cfr[0], cfr[1], cfr[2]);
    return ad9959_write_reg(AD9959_REG_CFR, cfr, 3);
}

/* ─── Amplitude / Phase / Frequency ─────────────────────────── */

esp_err_t ad9959_set_amplitude(uint16_t asf_10bit)
{
    if (asf_10bit > 0x3FF) asf_10bit = 0x3FF;
    uint8_t acr[3] = {
        0x00,
        (uint8_t)(0x10 | ((asf_10bit >> 8) & 0x03)),
        (uint8_t)(asf_10bit & 0xFF),
    };
    esp_err_t err = ad9959_write_reg(AD9959_REG_ACR, acr, 3);
    if (err == ESP_OK) ad9959_io_update();
    return err;
}

esp_err_t ad9959_set_phase(uint16_t pow_14bit)
{
    pow_14bit &= 0x3FFF;
    uint8_t pow[2] = {
        (uint8_t)((pow_14bit >> 8) & 0x3F),
        (uint8_t)(pow_14bit & 0xFF),
    };
    esp_err_t err = ad9959_write_reg(AD9959_REG_CPOW0, pow, 2);
    if (err == ESP_OK) ad9959_io_update();
    return err;
}

esp_err_t ad9959_set_frequency(double hz)
{
    if (hz < 0) return ESP_ERR_INVALID_ARG;
    if (hz > AD9959_SYSCLK_HZ / 2.0) return ESP_ERR_INVALID_ARG;

    double   ftw_d = hz * 4294967296.0 / (double)AD9959_SYSCLK_HZ;
    uint32_t ftw   = (uint32_t)(ftw_d + 0.5);

    uint8_t bytes[4] = {
        (uint8_t)((ftw >> 24) & 0xFF),
        (uint8_t)((ftw >> 16) & 0xFF),
        (uint8_t)((ftw >>  8) & 0xFF),
        (uint8_t)( ftw        & 0xFF),
    };
    esp_err_t err = ad9959_write_reg(AD9959_REG_CFTW0, bytes, 4);
    if (err != ESP_OK) return err;
    ad9959_io_update();

    double actual = (double)ftw * (double)AD9959_SYSCLK_HZ / 4294967296.0;
    ESP_LOGI(TAG, "Set freq: req=%.6f Hz, FTW=0x%08lX, actual=%.6f Hz",
             hz, (unsigned long)ftw, actual);
    return ESP_OK;
}

/* =========================================================================
 *  自检 — 1-bit 模式, 写 CFTW0 → 读回比对
 * ========================================================================= */
esp_err_t ad9959_self_test(void)
{
    ESP_LOGI(TAG, "=== Self-test: CFTW0 write/read-back (1-bit mode) ===");

    /* 选 CH0 做测试 */
    esp_err_t err = ad9959_select_channels(AD9959_CSR_CH0);
    if (err != ESP_OK) return err;

    /* 读 CSR 确认 */
    uint8_t csr_read = 0;
    ad9959_read_reg_dbg(AD9959_REG_CSR, &csr_read, 1, "CSR");

    /* 写测试值 */
    const uint8_t test_val[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
    ESP_LOGI(TAG, "Writing CFTW0 = 0x%02X%02X%02X%02X ...",
             test_val[0], test_val[1], test_val[2], test_val[3]);
    err = ad9959_write_reg(AD9959_REG_CFTW0, test_val, 4);
    if (err != ESP_OK) return err;
    ad9959_io_update();

    /* 读回 */
    uint8_t read_buf[4] = {0};
    ad9959_read_reg_dbg(AD9959_REG_CFTW0, read_buf, 4, "CFTW0");

    ESP_LOGI(TAG, "  wrote 0x%02X%02X%02X%02X, read 0x%02X%02X%02X%02X",
             test_val[0], test_val[1], test_val[2], test_val[3],
             read_buf[0], read_buf[1], read_buf[2], read_buf[3]);

    /* 清零 */
    const uint8_t zero[4] = {0};
    ad9959_write_reg(AD9959_REG_CFTW0, zero, 4);
    ad9959_io_update();

    if (memcmp(test_val, read_buf, 4) != 0) {
        ESP_LOGE(TAG, "Self-test FAILED: read-back mismatch!");
        return ESP_ERR_INVALID_RESPONSE;
    }

    ESP_LOGI(TAG, "Self-test PASSED !!!");
    return ESP_OK;
}

/* =========================================================================
 *  顶层初始化 — 纯 1-bit 模式, 不切 2-bit
 * ========================================================================= */
esp_err_t ad9959_init(void)
{
    ad9959_gpio_init();
    ESP_LOGI(TAG, "GPIO init done");

    /* 1. 等 POR */
    ad9959_hw_reset();
    vTaskDelay(pdMS_TO_TICKS(1));

    /* 2. 模式恢复: RESET 未接时, AD9959 可能残留在 2-bit 模式 (上次运行).
     *    用 2-bit 协议发一次 CSR, 再用 1-bit 发一次, 覆盖所有情况.
     *    - 如果芯片在 2-bit 模式: 第一次写成功 → 切回 1-bit
     *    - 如果芯片在 1-bit 模式: 第一次写被截断 (8 SCLK 只够 instruction,
     *      CS↑ 终止, 无副作用), 第二次写成功                              */
    uint8_t csr = AD9959_CSR_CH_ALL | AD9959_CSR_MODE_1BIT;  /* 0xF0 */

    /* 2a. 用 2-bit 协议写 CSR=0xF0 (万一芯片在 2-bit 模式) */
    gpio_set_direction(AD9959_PIN_SDIO1, GPIO_MODE_OUTPUT);
    bb_sdio0_set_output();
    bb_cs_low();
    bb_send_byte_2bit(0x00);   /* instruction: write CSR (4 SCLK) */
    bb_send_byte_2bit(csr);    /* data: 0xF0 (4 SCLK) */
    bb_cs_high();
    ESP_LOGI(TAG, "Mode recovery: sent CSR=0x%02X via 2-bit protocol", csr);

    /* 2b. 用 1-bit 协议写 CSR=0xF0 (正常情况 or 刚从 2-bit 恢复) */
    bb_cs_low();
    bb_send_byte_1bit(0x00);   /* instruction: write CSR (8 SCLK) */
    bb_send_byte_1bit(csr);    /* data: 0xF0 (8 SCLK) */
    bb_cs_high();
    ESP_LOGI(TAG, "Mode recovery: sent CSR=0x%02X via 1-bit protocol", csr);

    /* 3. 读回 CSR 验证 SPI 通路 */
    uint8_t csr_check = 0;
    ad9959_read_reg_dbg(AD9959_REG_CSR, &csr_check, 1, "CSR-verify");
    ESP_LOGI(TAG, "CSR read-back: 0x%02X (wrote 0x%02X)", csr_check, csr);
    if (csr_check == csr) {
        ESP_LOGI(TAG, "CSR verified OK — SPI read/write working!");
    } else {
        ESP_LOGW(TAG, "CSR mismatch (wrote 0x%02X, read 0x%02X)", csr, csr_check);
    }

    /* 4. PLL */
    esp_err_t err = ad9959_configure_pll();
    if (err != ESP_OK) return err;

    /* 5. CFR */
    err = ad9959_write_default_cfr();
    if (err != ESP_OK) return err;

    /* 6. 静音 */
    err = ad9959_set_amplitude(0);
    if (err != ESP_OK) return err;
    err = ad9959_set_frequency(0.0);
    if (err != ESP_OK) return err;
    err = ad9959_set_phase(0);
    if (err != ESP_OK) return err;
    ad9959_io_update();

    ESP_LOGI(TAG, "Init OK: SYSCLK=%lu Hz, PLL=x%d, 1-bit mode",
             (unsigned long)AD9959_SYSCLK_HZ, AD9959_PLL_MULT);
    return ESP_OK;
}
