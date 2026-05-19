#pragma once

#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- MUX A (第一组 24-to-1) ---- */
/* SN74LVC1G139 译码器输入 */
#define MUXA_PIN_DEC_A  17   /* GPIO17 — WROOM Pin 28 */
#define MUXA_PIN_DEC_B  16   /* GPIO16 — WROOM Pin 27 */
/* ADG658 地址线 */
#define MUXA_PIN_A0     4    /* GPIO4  — WROOM Pin 26 */
#define MUXA_PIN_A1     13   /* GPIO13 — WROOM Pin 16 */
#define MUXA_PIN_A2     14   /* GPIO14 — WROOM Pin 13 */

/* ---- MUX B (第二组 24-to-1) ---- */
/* SN74LVC1G139 译码器输入 */
#define MUXB_PIN_DEC_A  27   /* GPIO27 — WROOM Pin 12 */
#define MUXB_PIN_DEC_B  26   /* GPIO26 — WROOM Pin 11 */
/* ADG658 地址线 */
#define MUXB_PIN_A0     25   /* GPIO25 — WROOM Pin 10 */
#define MUXB_PIN_A1     33   /* GPIO33 — WROOM Pin 9  */
#define MUXB_PIN_A2     32   /* GPIO32 — WROOM Pin 8  */

/* 通用常量 */
#define MUX_NUM_CHIPS   3
#define MUX_CH_PER_CHIP 8
#define MUX_TOTAL_CH    (MUX_NUM_CHIPS * MUX_CH_PER_CHIP)  /* 24 */

/** 初始化两组 MUX 的 GPIO */
esp_err_t mux_init(void);

/** 选择 MUX A 的第 n 路 (0~23) */
esp_err_t muxa_select(uint8_t n);

/** 选择 MUX B 的第 n 路 (0~23) */
esp_err_t muxb_select(uint8_t n);

/** 关闭所有开关 (译码器选 Y3, 无芯片连接 → 全部 EN̄=HIGH) */
void mux_all_off(void);

#ifdef __cplusplus
}
#endif
