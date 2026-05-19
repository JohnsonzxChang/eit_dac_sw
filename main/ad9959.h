/*
 * ad9959.h — AD9959 4-channel DDS driver for ESP32 (ESP-IDF)
 *
 * 输出频率公式 / Output frequency formula:
 *     F_OUT = FTW * SYSCLK / 2^32
 *
 * 通信协议 / Serial protocol (2-bit serial, SPI Mode 0, MSB first):
 *   1) Instruction byte:
 *        bit7 = R/W (0=write, 1=read)
 *        bit6:5 = don't care
 *        bit4:0 = register address (5-bit)
 *        1-bit 模式: 8 SCLK, SDIO_0 only
 *        2-bit 模式: 4 SCLK, SDIO_0 + SDIO_1 (Figure 44)
 *   2) Data phase: 与 instruction 同模式传输
 *   3) 写入后 pulse IO_UPDATE 锁存到工作寄存器
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ===========================================================
 *  寄存器地址 (5-bit, 见 datasheet Table 26)
 * =========================================================== */
#define AD9959_REG_CSR        0x00   /* 1 byte  — Channel Select Register     */
#define AD9959_REG_FR1        0x01   /* 3 bytes — Function Register 1 (PLL)   */
#define AD9959_REG_FR2        0x02   /* 2 bytes — Function Register 2         */
#define AD9959_REG_CFR        0x03   /* 3 bytes — Channel Function Register   */
#define AD9959_REG_CFTW0      0x04   /* 4 bytes — Channel Frequency Tuning W0 */
#define AD9959_REG_CPOW0      0x05   /* 2 bytes — Channel Phase Offset Word 0 */
#define AD9959_REG_ACR        0x06   /* 3 bytes — Amplitude Control Register  */
#define AD9959_REG_LSRR       0x07   /* 2 bytes — Linear Sweep Ramp Rate      */
#define AD9959_REG_RDW        0x08   /* 4 bytes — Rising Delta Word           */
#define AD9959_REG_FDW        0x09   /* 4 bytes — Falling Delta Word          */

/* CSR bit fields ----------------------------------------------------------- */
#define AD9959_CSR_CH0        (1 << 4)
#define AD9959_CSR_CH1        (1 << 5)
#define AD9959_CSR_CH2        (1 << 6)
#define AD9959_CSR_CH3        (1 << 7)
#define AD9959_CSR_CH_ALL     (AD9959_CSR_CH0 | AD9959_CSR_CH1 | \
                               AD9959_CSR_CH2 | AD9959_CSR_CH3)

/* CSR bits[2:1] = serial I/O mode select, bit0 = LSB-first (Table 31)       */
#define AD9959_CSR_MODE_1BIT  0x00   /* 00 = single-bit 2-wire (POR 默认)    */
#define AD9959_CSR_MODE_2BIT  0x04   /* 10 = 2-bit (SDIO_0 + SDIO_1)        */
#define AD9959_CSR_MODE_4BIT  0x06   /* 11 = 4-bit (SDIO_0..3)              */

/* ===========================================================
 *  硬件引脚 / Hardware pin assignments
 *  ESP32-WROOM 模块引脚 → GPIO 映射:
 *    模块 Pin 37 = GPIO23 → SDIO_0 (2-bit 模式: 双向数据线 0)
 *    模块 Pin 31 = GPIO19 → SDIO_1 (2-bit 模式: 双向数据线 1)
 *    模块 Pin 30 = GPIO18 → SCLK
 *    模块 Pin 29 = GPIO5  → CS (active low)
 *    模块 Pin 14 = GPIO12 → IO_UPDATE
 * =========================================================== */
#define AD9959_PIN_SCLK       18    /* GPIO18 — SPI clock                     */
#define AD9959_PIN_SDIO0      23    /* GPIO23 — SDIO_0 (双向, ESP-IDF 的 MOSI) */
#define AD9959_PIN_SDIO1      19    /* GPIO19 — SDIO_1 (双向, ESP-IDF 的 MISO) */
#define AD9959_PIN_CS         5     /* GPIO5  — CS (active low)               */
#define AD9959_PIN_IO_UPDATE  12    /* GPIO12 — ⚠ strapping pin, 勿加上拉     */
#define AD9959_PIN_RESET      (-1)  /* 悬空 — 靠内部 POR 上电复位             */
/* PWR_DWN_CTL: ⚠ 无内部上/下拉, 必须在 PCB 上接 GND                        */
/* P0..P3 — 硬件接地                                                         */

/* ===========================================================
 *  时钟配置 / Clock configuration
 * =========================================================== */
#define AD9959_REFCLK_HZ      25000000U
#define AD9959_PLL_MULT       20
#define AD9959_SYSCLK_HZ      (AD9959_REFCLK_HZ * AD9959_PLL_MULT)

/* Bit-bang — 不使用 ESP-IDF SPI driver; 通过 GPIO 直接驱动 SCLK/SDIO      */

/* ===========================================================
 *  公共 API / Public API
 * =========================================================== */

/**
 * 初始化: SPI 总线 → 硬件复位 → 切 2-bit 模式 → PLL → 静音全通道.
 */
esp_err_t ad9959_init(void);

/** 硬件复位 (RESET pin 未接时靠 POR). */
esp_err_t ad9959_hw_reset(void);

/**
 * 写寄存器 (2-bit dual 模式, instruction byte 自动生成).
 * @param reg   寄存器地址 (5-bit)
 * @param data  数据字节, MSB first
 * @param len   字节数 (CSR=1, CPOW0=2, CFR/ACR=3, CFTW0=4)
 */
esp_err_t ad9959_write_reg(uint8_t reg, const uint8_t *data, size_t len);

/**
 * 读寄存器 (2-bit dual 模式, R/W=1).
 * @param reg   寄存器地址 (5-bit)
 * @param data  输出缓冲区
 * @param len   要读的字节数
 */
esp_err_t ad9959_read_reg(uint8_t reg, uint8_t *data, size_t len);

/** 脉冲 IO_UPDATE, 锁存缓冲寄存器到工作寄存器. */
void ad9959_io_update(void);

/** 选择后续读写的目标通道 (保持 2-bit serial mode). */
esp_err_t ad9959_select_channels(uint8_t channel_mask);

esp_err_t ad9959_set_frequency(double hz);
esp_err_t ad9959_set_amplitude(uint16_t asf_10bit);
esp_err_t ad9959_set_phase(uint16_t pow_14bit);

/**
 * 自检: 写 CFTW0 → 读回比对, 验证 SPI 链路 + 2-bit 模式正常.
 * @return ESP_OK = 通过, ESP_ERR_INVALID_RESPONSE = 回读不匹配
 */
esp_err_t ad9959_self_test(void);

#ifdef __cplusplus
}
#endif
