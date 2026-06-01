#include "mfcc_dtw.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <Arduino.h>

// ============================================================
// 预计算静态表
// ============================================================
static float g_hamming[MFCC_FRAME_LEN];
static float g_mel_fbank[MFCC_NUM_FILTERS][MFCC_FFT_HALF];
static float g_dct_mat[MFCC_NUM_COEFFS][MFCC_NUM_FILTERS];
static bool  g_inited = false;

// FFT twiddle factors for N=512
static float g_twiddle_real[MFCC_FFT_SIZE / 2];
static float g_twiddle_imag[MFCC_FFT_SIZE / 2];

// FFT bit-reversal table
static uint16_t g_bitrev[MFCC_FFT_SIZE];

// ============================================================
// FFT (radix-2 DIT, in-place)
// data_real[], data_imag[] 均为 length 大小
// ============================================================
static void fft(float *real, float *imag) {
  // Bit-reversal permutation
  for (int i = 0; i < MFCC_FFT_SIZE; i++) {
    if (i < g_bitrev[i]) {
      float tr = real[i]; real[i] = real[g_bitrev[i]]; real[g_bitrev[i]] = tr;
      float ti = imag[i]; imag[i] = imag[g_bitrev[i]]; imag[g_bitrev[i]] = ti;
    }
  }

  // Butterfly
  for (int step = 1; step < MFCC_FFT_SIZE; step <<= 1) {
    int jump = step << 1;
    int twiddle_step = MFCC_FFT_SIZE / jump;
    for (int group = 0; group < MFCC_FFT_SIZE; group += jump) {
      for (int pair = 0; pair < step; pair++) {
        int idx = group + pair;
        int idx2 = idx + step;
        int tw = pair * twiddle_step;

        float tr = g_twiddle_real[tw] * real[idx2] + g_twiddle_imag[tw] * imag[idx2];
        float ti = g_twiddle_real[tw] * imag[idx2] - g_twiddle_imag[tw] * real[idx2];

        real[idx2] = real[idx] - tr;
        imag[idx2] = imag[idx] - ti;
        real[idx]  += tr;
        imag[idx]  += ti;
      }
    }
  }
}

// ============================================================
// Mel 刻度转换
// ============================================================
static float hz_to_mel(float hz) {
  return 2595.0f * log10f(1.0f + hz / 700.0f);
}

static float mel_to_hz(float mel) {
  return 700.0f * (powf(10.0f, mel / 2595.0f) - 1.0f);
}

// ============================================================
// mfcc_init: 预计算所有静态表
// ============================================================
void mfcc_init() {
  if (g_inited) return;
  g_inited = true;

  // ── Hamming 窗 ────────────────────────────────────────
  for (int i = 0; i < MFCC_FRAME_LEN; i++) {
    g_hamming[i] = 0.54f - 0.46f * cosf(2.0f * M_PI * i / (MFCC_FRAME_LEN - 1));
  }

  // ── 位反转表 (N=512) ──────────────────────────────────
  for (int i = 0; i < MFCC_FFT_SIZE; i++) {
    uint16_t rev = 0;
    for (int b = 0; b < 9; b++) {
      rev = (rev << 1) | ((i >> b) & 1);
    }
    g_bitrev[i] = rev;
  }

  // ── FFT 旋转因子 W_N^k = exp(-j*2*pi*k/N) ────────────
  for (int k = 0; k < MFCC_FFT_SIZE / 2; k++) {
    float angle = -2.0f * M_PI * k / MFCC_FFT_SIZE;
    g_twiddle_real[k] = cosf(angle);
    g_twiddle_imag[k] = sinf(angle);
  }

  // ── Mel 滤波器组 ──────────────────────────────────────
  float mel_low  = hz_to_mel(0);
  float mel_high = hz_to_mel(MFCC_SAMPLE_RATE / 2.0f);
  int num_mel_pts = MFCC_NUM_FILTERS + 2;

  float *mel_pts = (float *)malloc(num_mel_pts * sizeof(float));
  for (int i = 0; i < num_mel_pts; i++) {
    float mel = mel_low + (mel_high - mel_low) * i / (num_mel_pts - 1);
    mel_pts[i] = mel_to_hz(mel);
  }

  // 将 Mel 中心频率映射到 FFT bin
  int *bin_idx = (int *)malloc(num_mel_pts * sizeof(int));
  for (int i = 0; i < num_mel_pts; i++) {
    bin_idx[i] = (int)(mel_pts[i] * MFCC_FFT_SIZE / MFCC_SAMPLE_RATE);
    if (bin_idx[i] >= MFCC_FFT_HALF) bin_idx[i] = MFCC_FFT_HALF - 1;
  }

  memset(g_mel_fbank, 0, sizeof(g_mel_fbank));
  for (int m = 1; m <= MFCC_NUM_FILTERS; m++) {
    int left  = bin_idx[m - 1];
    int center = bin_idx[m];
    int right = bin_idx[m + 1];

    for (int k = left; k < center; k++) {
      g_mel_fbank[m - 1][k] = (float)(k - left) / (center - left + 1e-8f);
    }
    for (int k = center; k <= right; k++) {
      g_mel_fbank[m - 1][k] = (float)(right - k) / (right - center + 1e-8f);
    }
  }

  free(mel_pts);
  free(bin_idx);

  // ── DCT Type-II 矩阵 ──────────────────────────────────
  // C_k = sqrt(2/N) * sum_j s_j * cos(pi * k * (j+0.5) / N)
  float scale = sqrtf(2.0f / MFCC_NUM_FILTERS);
  for (int k = 0; k < MFCC_NUM_COEFFS; k++) {
    for (int n = 0; n < MFCC_NUM_FILTERS; n++) {
      g_dct_mat[k][n] = scale * cosf(M_PI * (k + 1) * (n + 0.5f) / MFCC_NUM_FILTERS);
    }
  }
}

// ============================================================
// mfcc_extract: 提取 MFCC 特征
// ============================================================
int mfcc_extract(const int16_t *samples, int num_samples,
                 float *mfcc_out, int max_frames) {
  if (!g_inited) mfcc_init();

  // ── FFT 工作区（逐帧复用，不再分配全局预加重缓冲） ──
  float *fft_real = (float *)calloc(MFCC_FFT_SIZE, sizeof(float));
  float *fft_imag = (float *)calloc(MFCC_FFT_SIZE, sizeof(float));
  float *fbank_out = (float *)malloc(MFCC_NUM_FILTERS * sizeof(float));

  if (!fft_real || !fft_imag || !fbank_out) {
    if (fft_real) free(fft_real);
    if (fft_imag) free(fft_imag);
    if (fbank_out) free(fbank_out);
    return 0;
  }

  int num_frames = 0;

  for (int f = 0; f < max_frames; f++) {
    int start = f * MFCC_HOP_LEN;
    if (start + MFCC_FRAME_LEN > num_samples) break;

    // 逐帧预加重 + 窗化（省掉 128KB 全局缓冲区）
    memset(fft_real, 0, MFCC_FFT_SIZE * sizeof(float));
    memset(fft_imag, 0, MFCC_FFT_SIZE * sizeof(float));
    float prev_sample = (start > 0) ? (float)samples[start - 1] : (float)samples[start];
    for (int i = 0; i < MFCC_FRAME_LEN; i++) {
      float cur = (float)samples[start + i];
      fft_real[i] = (cur - 0.97f * prev_sample) * g_hamming[i];
      prev_sample = cur;
    }

    // FFT
    fft(fft_real, fft_imag);

    // 功率谱 → Mel 滤波器组
    memset(fbank_out, 0, MFCC_NUM_FILTERS * sizeof(float));
    for (int m = 0; m < MFCC_NUM_FILTERS; m++) {
      float energy = 0;
      for (int k = 0; k < MFCC_FFT_HALF; k++) {
        float power = fft_real[k] * fft_real[k] + fft_imag[k] * fft_imag[k];
        energy += g_mel_fbank[m][k] * power;
      }
      fbank_out[m] = log10f(energy + 1e-12f);  // 防 log(0)
    }

    // DCT → MFCC (C1-C13)
    float *mfcc = &mfcc_out[num_frames * MFCC_NUM_COEFFS];
    for (int k = 0; k < MFCC_NUM_COEFFS; k++) {
      float sum = 0;
      for (int n = 0; n < MFCC_NUM_FILTERS; n++) {
        sum += g_dct_mat[k][n] * fbank_out[n];
      }
      mfcc[k] = sum;
    }

    num_frames++;
  }

  // ── 倒谱均值归一化 (CMN): 消除音量和信道影响 ──────────
  if (num_frames > 0) {
    float mean[MFCC_NUM_COEFFS] = {0};
    for (int f = 0; f < num_frames; f++) {
      float *mfcc = &mfcc_out[f * MFCC_NUM_COEFFS];
      for (int k = 0; k < MFCC_NUM_COEFFS; k++) mean[k] += mfcc[k];
    }
    for (int k = 0; k < MFCC_NUM_COEFFS; k++) mean[k] /= num_frames;
    for (int f = 0; f < num_frames; f++) {
      float *mfcc = &mfcc_out[f * MFCC_NUM_COEFFS];
      for (int k = 0; k < MFCC_NUM_COEFFS; k++) mfcc[k] -= mean[k];
    }
  }

  free(fft_real);
  free(fft_imag);
  free(fbank_out);

  return num_frames;
}

// ============================================================
// dtw_compare: DTW 对齐距离 (Sakoe-Chiba band, O(N) memory)
// ============================================================
float dtw_compare(const float *query, int q_frames,
                  const float *tmpl, int t_frames,
                  int window) {
  if (q_frames <= 0 || t_frames <= 0) return 1e9f;

  if (window <= 0) {
    window = (int)((q_frames > t_frames ? q_frames : t_frames) * DTW_WINDOW_RATIO);
    if (window < 5) window = 5;
  }

  int cols = t_frames + 1;

  // 只分配两行（prev + cur），从 O(N*M) 降到 O(M)
  float *prev_row = (float *)malloc(cols * sizeof(float));
  float *cur_row  = (float *)malloc(cols * sizeof(float));
  if (!prev_row || !cur_row) {
    if (prev_row) free(prev_row);
    if (cur_row)  free(cur_row);
    return 1e9f;
  }

  for (int j = 0; j < cols; j++) prev_row[j] = 1e9f;
  prev_row[0] = 0;

  for (int i = 1; i <= q_frames; i++) {
    int j_min = (i - window > 1) ? i - window : 1;
    int j_max = (i + window < t_frames) ? i + window : t_frames;

    for (int j = 0; j < cols; j++) cur_row[j] = 1e9f;

    for (int j = j_min; j <= j_max; j++) {
      const float *qa = &query[(i - 1) * MFCC_NUM_COEFFS];
      const float *ta = &tmpl[(j - 1) * MFCC_NUM_COEFFS];
      float dist = 0;
      for (int d = 0; d < MFCC_NUM_COEFFS; d++) {
        float diff = qa[d] - ta[d];
        dist += diff * diff;
      }
      dist = sqrtf(dist);

      float min_prev = prev_row[j];
      float tmp = cur_row[j - 1];
      if (tmp < min_prev) min_prev = tmp;
      tmp = prev_row[j - 1];
      if (tmp < min_prev) min_prev = tmp;

      cur_row[j] = dist + min_prev;
    }

    // 交换行指针
    float *swap = prev_row;
    prev_row = cur_row;
    cur_row = swap;
  }

  float result = prev_row[cols - 1];
  free(prev_row);
  free(cur_row);

  int path_len = q_frames + t_frames;
  return result / path_len;
}

// ============================================================
// keyword_train: 从录音中提取关键词模板
// ============================================================
void keyword_train(KeywordTemplate &tmpl,
                   const int16_t *samples, int num_samples) {
  tmpl.num_frames = mfcc_extract(samples, num_samples,
                                  tmpl.mfcc, KEYWORD_MAX_FRAMES);
  tmpl.valid = (tmpl.num_frames >= 5);  // 至少 5 帧才有效
}

// ============================================================
// keyword_detect: 滑动窗口检测关键词
// ============================================================
bool keyword_detect(const KeywordTemplate &tmpl,
                    const int16_t *samples, int num_samples) {
  if (!tmpl.valid) return false;

  // ── 能量门控（快速，先跑） ────────────────────────────
  float rms = 0;
  for (int i = 0; i < num_samples; i++) {
    rms += (float)samples[i] * samples[i];
  }
  rms = sqrtf(rms / num_samples);
  if (rms < 300.0f) {
    return false;
  }

  // ── 预估帧数，不够就不跑 MFCC（省 CPU） ──────────────
  int est_frames = num_samples / MFCC_HOP_LEN;
  if (est_frames < tmpl.num_frames) {
    return false;
  }

  // ── 提取 MFCC + DTW ──────────────────────────────────
  int max_frames = KEYWORD_DETECT_FRAMES + 10;
  float *all_mfcc = (float *)malloc(max_frames * MFCC_NUM_COEFFS * sizeof(float));
  if (!all_mfcc) {
    Serial.println("[KW] MFCC buf alloc FAILED");
    return false;
  }
  int total_frames = mfcc_extract(samples, num_samples, all_mfcc, max_frames);

  float best_score = 1e9f;
  if (total_frames >= tmpl.num_frames) {
    int window = (int)(tmpl.num_frames * DTW_WINDOW_RATIO + 0.5f);
    if (window < 3) window = 3;

    int step = 2;
    for (int start = 0; start <= total_frames - tmpl.num_frames; start += step) {
      int seg_len = tmpl.num_frames;
      if (seg_len > total_frames - start) seg_len = total_frames - start;
      float dist = dtw_compare(&all_mfcc[start * MFCC_NUM_COEFFS], seg_len,
                                tmpl.mfcc, tmpl.num_frames, window);
      if (dist < best_score) best_score = dist;
    }
  }

  free(all_mfcc);

  Serial.print("[KW] RMS="); Serial.print((int)rms);
  Serial.print(" frames="); Serial.print(total_frames);
  Serial.print("/"); Serial.print(tmpl.num_frames);
  Serial.print(" DTW="); Serial.print(best_score, 3);
  if (best_score < DTW_THRESHOLD) Serial.print(" ***HIT***");
  Serial.println();

  return best_score < DTW_THRESHOLD;
}
