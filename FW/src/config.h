// M5Tab5DSO 基板(rev 0.6)の接続と定数
#pragma once
#include <stdint.h>

// ---- GPIO (Tab5 M5-Bus) ----
static const int PIN_D[10] = {16, 17, 18, 45, 19, 52, 5, 7, 6, 3};  // ADC D0..D9
static const int PIN_CLK = 4;    // ADCクロック 20MHz (Tab5が出力。R301/R304実装, Y301/R302/R305は未実装)
static const int PIN_CHID = 2;   // CH識別 (クロックを2分周した信号)
static const int PIN_OVR = 47;   // ADCのオーバーレンジ
static const int PIN_INT = 48;   // PCA9555 INT (負論理)
static const int PIN_CAL = 51;   // 補償調整用の方形波

// ---- PCA9555 ----
static const uint8_t PCA_ADDR = 0x20;
// IO0: 入力  bit0=ENC_A bit1=ENC_B bit6=RNG20_N1 bit7=RNG20_N2 (L=1:20, H=1:2)
// IO1: 出力  bit0=CH1_LOCK_N bit1=CH2_LOCK_N bit2,3=GAIN1 bit4,5=GAIN2 bit6=ANA_EN

static const int ENC_DIR = 1;          // つまみの向きが逆なら -1
static const int SCREEN_ROTATION = 3;  // 画面が上下逆なら 1

// ---- 取り込み ----
static const uint32_t FS_HZ = 20000000;   // ADCのサンプルレート(2ch時は交互なので各10M)
static const uint32_t BLOCK_WORDS = 2016; // DMA 1ブロック (4032byte = 64byte境界)
static const uint32_t RING_BLOCKS = 32;
static const uint32_t RING_WORDS = BLOCK_WORDS * RING_BLOCKS;  // 64512語 = 3.2ms
// 語の並び: bit15..6=ADCのD9..D0, bit1=CHID, bit0=OVR
// 値を上位に置くと、余分なビットを消さずに大小比較や積算ができて速い
static const int DATA_SHIFT = 6;
static const uint16_t BIT_CHID = 1u << 1;
static const uint16_t BIT_OVR = 1u << 0;

// ---- フルスケール(片側)[V]: [減衰比 0=1:2, 1=1:20][利得 0..3 = x1,x2.5,x5,x10] ----
static const float FS_VOLT[2][4] = {{2.192f, 0.873f, 0.437f, 0.218f},
                                    {22.046f, 8.783f, 4.392f, 2.196f}};
