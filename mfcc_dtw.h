#pragma once

#include <stdint.h>

// ── MFCC 参数 (匹配现有 SAMPLE_RATE=16000) ─────────────────
#define MFCC_SAMPLE_RATE    16000
#define MFCC_FRAME_MS       25        // 帧长 25ms
#define MFCC_HOP_MS         10        // 帧移 10ms
#define MFCC_FRAME_LEN      (MFCC_SAMPLE_RATE * MFCC_FRAME_MS / 1000)  // 400
#define MFCC_HOP_LEN        (MFCC_SAMPLE_RATE * MFCC_HOP_MS / 1000)    // 160
#define MFCC_FFT_SIZE       512       // 2^9, >= MFCC_FRAME_LEN 的下一个 2 的幂
#define MFCC_FFT_HALF       (MFCC_FFT_SIZE / 2 + 1)  // 257
#define MFCC_NUM_FILTERS    20        // Mel 滤波器个数
#define MFCC_NUM_COEFFS     13        // 保留 C1-C13，丢弃 C0

// DTW 参数
#define DTW_WINDOW_RATIO    0.15f     // Sakoe-Chiba window = 15% of template length

// 关键词模板最大时长 (秒)
#define KEYWORD_MAX_SEC     2.0f
#define KEYWORD_MAX_FRAMES  ((int)(KEYWORD_MAX_SEC * 1000 / MFCC_HOP_MS) + 5)  // ~205

// 检测参数
#define KEYWORD_DETECT_SEC  2.5f      // 检测窗口必须 >= 模板时长，模板 2s → 窗口 2.5s
#define KEYWORD_DETECT_FRAMES ((int)(KEYWORD_DETECT_SEC * 1000 / MFCC_HOP_MS)) // ~250
#define DTW_THRESHOLD       1.30f     // DTW 归一化距离阈值（关键词~1.1, 随机~1.7）

// ============================================================
// API
// ============================================================

// 初始化：预计算 Hamming 窗、Mel 滤波器组、DCT 矩阵（只需调用一次）
void mfcc_init();

// 从音频采样提取 MFCC，返回帧数
// samples: int16 PCM, sample_rate=16000, mono
// num_samples: 采样点总数
// mfcc_out: 输出 [max_frames][13] 的 float 数组
// max_frames: mfcc_out 的最大帧数
int mfcc_extract(const int16_t *samples, int num_samples,
                 float *mfcc_out, int max_frames);

// DTW 对齐距离，值越小越相似。
// query/tmpl: MFCC 序列，每帧 13 维
// window: Sakoe-Chiba 窗口宽度，0=不使用约束
float dtw_compare(const float *query, int q_frames,
                  const float *tmpl, int t_frames,
                  int window);

// ── 关键词模板 ──────────────────────────────────────────
struct KeywordTemplate {
  float  mfcc[KEYWORD_MAX_FRAMES * MFCC_NUM_COEFFS];
  int    num_frames;
  bool   valid;
};

// 从音频录音训练关键词模板
void keyword_train(KeywordTemplate &tmpl,
                   const int16_t *samples, int num_samples);

// 滑动窗口检测关键词是否出现
// audio: 待检测的音频（至少 KEYWORD_DETECT_SEC 秒）
// 返回 true 表示检测到关键词
bool keyword_detect(const KeywordTemplate &tmpl,
                    const int16_t *samples, int num_samples);
