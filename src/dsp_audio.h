// src/dsp_audio.h
#pragma once
#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include "config.h"

static constexpr int64_t DSP_FULL_SCALE_Q27 = (1LL << 27);
static constexpr int32_t DSP_FULL_SCALE_I32 = (1L << 27);
static constexpr int32_t BIQUAD_SHIFT       = 28;
static constexpr int64_t BIQUAD_COEF_ONE    = (1LL << BIQUAD_SHIFT);

// 10-Band ISO Standard IEM Frequencies (31 Hz - 16 kHz)
static constexpr float EQ_FREQS[EQ_BAND_COUNT] = {
  31.0f, 62.0f, 125.0f, 250.0f, 500.0f,
  1000.0f, 2000.0f, 4000.0f, 8000.0f, 16000.0f
};

// Clamp ke ±2^30 (memberi headroom +18 dB di atas Q27 sebelum limiter)
static inline int32_t __not_in_flash_func(clamp64ToDsp)(int64_t val) {
  const int64_t maxLim = (1LL << 30) - 1LL;
  if (val > maxLim)  return (int32_t)maxLim;
  if (val < -maxLim) return (int32_t)(-maxLim);
  return (int32_t)val;
}

// Konversi gain Q16 (1..65536) ke redaman logaritmik 0.1 dB (-20 * log10(gain)) di SRAM
static inline uint32_t __not_in_flash_func(gainQ16ToAtten01dB)(int32_t gainQ16) {
  if (gainQ16 >= 65536) return 0U;
  if (gainQ16 <= 1) return 963U;
  uint32_t g = (uint32_t)gainQ16;
  uint32_t k = 31U - (uint32_t)__builtin_clz(g);
  uint32_t x = ((g - (1U << k)) << 8) >> k;
  uint32_t frac01dB  = ((84U * x) >> 8) - ((24U * x * x) >> 16);
  uint32_t whole01dB = ((16U - k) * 61651U) >> 10;
  return (whole01dB > frac01dB) ? (whole01dB - frac01dB) : 0U;
}

static inline int32_t db01ToQ16(int16_t db01) {
  double lin = pow(10.0, ((double)db01 / 10.0) / 20.0);
  int64_t q = llround(lin * 65536.0);
  if (q > 1572864LL) q = 1572864LL; // Mendukung hingga > +24.0 dB
  if (q < 0) q = 0;
  return (int32_t)q;
}

static inline BiquadCoefsQ30 calcPeakingCoefs(double freqHz, double sampleRate, double qFactor, double gainDb) {
  BiquadCoefsQ30 c{};
  if (fabs(gainDb) < 0.05) {
    c.b0 = BIQUAD_COEF_ONE;
    c.b1 = c.b2 = c.a1 = c.a2 = 0;
    c.active = false;
    return c;
  }
  if (freqHz > sampleRate * 0.45) freqHz = sampleRate * 0.45;
  double A     = pow(10.0, gainDb / 40.0);
  double w0    = 2.0 * M_PI * freqHz / sampleRate;
  double sn    = sin(w0);
  double cs    = cos(w0);
  double alpha = sn / (2.0 * qFactor);

  double fb0 = 1.0 + alpha * A;
  double fb1 = -2.0 * cs;
  double fb2 = 1.0 - alpha * A;
  double fa0 = 1.0 + alpha / A;
  double fa1 = -2.0 * cs;
  double fa2 = 1.0 - alpha / A;

  double scale = (double)BIQUAD_COEF_ONE / fa0;
  c.b0 = (int64_t)llround(fb0 * scale);
  c.b1 = (int64_t)llround(fb1 * scale);
  c.b2 = (int64_t)llround(fb2 * scale);
  c.a1 = (int64_t)llround(fa1 * scale);
  c.a2 = (int64_t)llround(fa2 * scale);
  c.active = true;
  return c;
}

static inline BiquadCoefsQ30 calcLowPassCoefs(double freqHz, double sampleRate, double qFactor) {
  BiquadCoefsQ30 c{};
  double w0    = 2.0 * M_PI * freqHz / sampleRate;
  double sn    = sin(w0);
  double cs    = cos(w0);
  double alpha = sn / (2.0 * qFactor);

  double fb0 = (1.0 - cs) * 0.5;
  double fb1 = 1.0 - cs;
  double fb2 = (1.0 - cs) * 0.5;
  double fa0 = 1.0 + alpha;
  double fa1 = -2.0 * cs;
  double fa2 = 1.0 - alpha;

  double scale = (double)BIQUAD_COEF_ONE / fa0;
  c.b0 = (int64_t)llround(fb0 * scale);
  c.b1 = (int64_t)llround(fb1 * scale);
  c.b2 = (int64_t)llround(fb2 * scale);
  c.a1 = (int64_t)llround(fa1 * scale);
  c.a2 = (int64_t)llround(fa2 * scale);
  c.active = true;
  return c;
}

// Dijalankan eksklusif di Core 0 agar Core 1 tidak pernah terbebani FPU
inline void publishDapConfigToCore1(const DapConfig& cfg, uint32_t sr = 0) {
  if (sr == 0) {
    sr = g_shared.sampleRateHz.load();
    if (sr == 0) sr = 48000;
  }

  DspPreparedParams prep{};
  prep.sampleRate = sr;
  prep.cfg        = cfg;
  prep.preampQ16  = cfg.preampEnabled ? db01ToQ16(cfg.preamp01dB) : 65536;

  // Q = 1.414 (1-Oktaf ISO) agar antar-band 31Hz..16kHz menyatu mulus
  for (int i = 0; i < EQ_BAND_COUNT; i++) {
    double gDb = cfg.eqEnabled ? ((double)cfg.eqGain01dB[i] / 10.0) : 0.0;
    prep.eqCoefs[i] = calcPeakingCoefs((double)EQ_FREQS[i], (double)sr, 1.414, gDb);
  }

  // Crossfeed IEM 700 Hz dengan kompensasi unity-gain agar vokal/bass tengah tidak melonjak volumenya
  prep.cfLpCoefs = calcLowPassCoefs(700.0, (double)sr, 0.707);
  if (cfg.crossfeedEnabled) {
    int32_t mix = ((int32_t)cfg.crossfeedLevelPct * 29491) / 100; // Maks 45% (0.45 * 65536)
    prep.crossfeedMixQ16    = mix;
    prep.crossfeedDirectQ16 = 65536 - mix;
  } else {
    prep.crossfeedMixQ16    = 0;
    prep.crossfeedDirectQ16 = 65536;
  }

  if (cfg.balanceEnabled) {
    if (cfg.balance01dB < 0) {
      prep.balLeftQ16  = 65536;
      prep.balRightQ16 = db01ToQ16(cfg.balance01dB);
    } else if (cfg.balance01dB > 0) {
      prep.balLeftQ16  = db01ToQ16(-cfg.balance01dB);
      prep.balRightQ16 = 65536;
    } else {
      prep.balLeftQ16 = prep.balRightQ16 = 65536;
    }
  } else {
    prep.balLeftQ16 = prep.balRightQ16 = 65536;
  }

  prep.limThreshQ27 = (int32_t)(((int64_t)DSP_FULL_SCALE_Q27 * db01ToQ16(cfg.limiterThresh01dB)) >> 16);
  if (prep.limThreshQ27 < 1024) prep.limThreshQ27 = 1024;
  double relSamples = ((double)cfg.limiterReleaseMs * (double)sr) / 1000.0;
  if (relSamples < 1.0) relSamples = 1.0;
  prep.limReleaseCoefQ16 = (uint32_t)(65536.0 * (1.0 - exp(-1.0 / relSamples)));
  if (prep.limReleaseCoefQ16 < 1) prep.limReleaseCoefQ16 = 1;

  prep.nightAtkQ16 = (uint32_t)(65536.0 * (1.0 - exp(-1.0 / (0.005 * (double)sr))));
  prep.nightRelQ16 = (uint32_t)(65536.0 * (1.0 - exp(-1.0 / (0.180 * (double)sr))));

  double fadeSamples = ((double)cfg.softFadeMs * (double)sr) / 1000.0;
  if (fadeSamples < 16.0) fadeSamples = 16.0;
  prep.fadeStepQ16 = (int32_t)(65536.0 / fadeSamples);
  if (prep.fadeStepQ16 < 1) prep.fadeStepQ16 = 1;

  uint32_t base = g_shared.cfgSeq.load() & ~1U;
  g_shared.cfgSeq.store(base + 1U);
  __dmb();
  g_dspStagingCopy = prep;
  __dmb();
  g_shared.cfgSeq.store(base + 2U);
}

// Transposed Direct Form II dengan akumulator int64_t Q30 penuh tanpa pemotongan bit state:
// Memberikan +24 dB ekstra resolusi pada sub-bass 31 Hz & 62 Hz di 96 kHz
// Perkalian 32x32 -> 64 dengan 4 MULS, jauh lebih ringan dari 64x64 di Cortex-M0+
static inline int64_t __not_in_flash_func(mul32)(int32_t a, int32_t b) {
  uint32_t al = (uint32_t)a & 0xFFFFU, bl = (uint32_t)b & 0xFFFFU;
  int32_t  ah = a >> 16, bh = b >> 16;
  int64_t  mid = (int64_t)((int32_t)al * bh) + (int64_t)(ah * (int32_t)bl);
  return ((int64_t)(ah * bh) << 32) + (mid << 16) + (int64_t)(al * bl);
}

struct BiquadFilter {
  BiquadCoefsQ30 c{ BIQUAD_COEF_ONE, 0, 0, 0, 0, false };
  int64_t z1[2] = {0, 0};
  int64_t z2[2] = {0, 0};

  inline void __not_in_flash_func(resetState)() {
    z1[0] = z1[1] = 0;
    z2[0] = z2[1] = 0;
  }

  inline int32_t __not_in_flash_func(process)(int32_t x, uint8_t ch) {
    if (!c.active) return x;

    int64_t acc = mul32(c.b0, x) + z1[ch];
    int32_t y   = clamp64ToDsp(acc >> BIQUAD_SHIFT);

    int64_t nz1 = mul32(c.b1, x)
                - mul32(c.a1, y)
                + z2[ch];
    int64_t nz2 = mul32(c.b2, x)
                - mul32(c.a2, y);

    z1[ch] = nz1;
    z2[ch] = nz2;

    // Flush denormal/sub-LSB tail saat sinyal benar-benar hening
    if (x == 0 && y == 0) {
      int64_t az1 = (z1[ch] < 0) ? -z1[ch] : z1[ch];
      int64_t az2 = (z2[ch] < 0) ? -z2[ch] : z2[ch];
      if (az1 < (1LL << 30) && az2 < (1LL << 30)) {
        z1[ch] = 0;
        z2[ch] = 0;
      }
    }

    return y;
  }
};

class DspEngine {
public:
  DspPreparedParams p{};
  uint32_t          lastSeq = 0;
  uint32_t          currentSampleRate = 48000;

  BiquadFilter      eqBands[EQ_BAND_COUNT];
  BiquadFilter      crossfeedLp;

  int32_t           limEnvQ27 = 0;
  uint32_t          limLastGr01dB = 0;
  int32_t           nightEnvQ27 = 0;

  int32_t           fadeGainQ16 = 0;
  int32_t           vuPeakL = 0;
  int32_t           vuPeakR = 0;
  uint32_t          uiTickCounter = 0;

  bool              wasBypassed = true;
  bool              wasEqEn     = false;
  bool              wasCfEn     = false;

  inline void __not_in_flash_func(resetAllStates)() {
    for (int i = 0; i < EQ_BAND_COUNT; i++) eqBands[i].resetState();
    crossfeedLp.resetState();
    limEnvQ27 = 0;
    nightEnvQ27 = 0;
  }

  void init(uint32_t sr) {
    currentSampleRate = sr;
    resetAllStates();
    fadeGainQ16 = 0;
    wasBypassed = true;
    wasEqEn     = false;
    wasCfEn     = false;
  }

  // 100% operasi integer di SRAM tanpa memanggil fungsi math/flash
  void __not_in_flash_func(syncParameters)(uint32_t sr) {
    if (sr != currentSampleRate) {
      resetAllStates();
      currentSampleRate = sr;
    }

    uint32_t seq = g_shared.cfgSeq.load();
    if (seq == lastSeq || (seq & 1U)) return;

    DspPreparedParams snap = g_dspStagingCopy;
    __dmb();
    if (g_shared.cfgSeq.load() != seq) return;

    p = snap;
    lastSeq = seq;
    for (int i = 0; i < EQ_BAND_COUNT; i++) {
      eqBands[i].c = p.eqCoefs[i];
      if (!p.eqCoefs[i].active) eqBands[i].resetState(); // buang sisa data band 0 dB
    }
    crossfeedLp.c = p.cfLpCoefs;
  }

  inline // Dipanggil saat hening: fade-in ulang dan filter dibersihkan saat musik kembali
  void goIdle() {
    wasBypassed = true;
    fadeGainQ16 = 0;
    updateTelemetry(0, 0, 0);
  }

  void __not_in_flash_func(processFrame)(int32_t inL24, int32_t inR24, bool targetPlay, int32_t& outL32, int32_t& outR32) {
    const DapConfig& cfg = p.cfg;

    if (cfg.softFadeEnabled && !cfg.bitPerfectBypass) {
      if (targetPlay) {
        fadeGainQ16 += p.fadeStepQ16;
        if (fadeGainQ16 > 65536) fadeGainQ16 = 65536;
      } else {
        fadeGainQ16 -= p.fadeStepQ16;
        if (fadeGainQ16 < 0) fadeGainQ16 = 0;
      }
    } else {
      fadeGainQ16 = targetPlay ? 65536 : 0;
    }

    if (cfg.bitPerfectBypass) {
      wasBypassed = true;
      int32_t rawL = targetPlay ? (inL24 << 8) : 0;
      int32_t rawR = targetPlay ? (inR24 << 8) : 0;
      outL32 = rawL;
      outR32 = rawR;
      updateTelemetry(targetPlay ? (inL24 << 4) : 0, targetPlay ? (inR24 << 4) : 0, 0);
      return;
    }

    if (wasBypassed) {
      resetAllStates();
      wasBypassed = false;
      wasEqEn = cfg.eqEnabled;
      wasCfEn = cfg.crossfeedEnabled;
    }

    // Skala 24-bit (±2^23) -> Q27 (±2^27 = DSP_FULL_SCALE_I32)
    int32_t sL = inL24 << 4;
    int32_t sR = inR24 << 4;

    if (cfg.preampEnabled) {
      sL = clamp64ToDsp(((int64_t)sL * p.preampQ16) >> 16);
      sR = clamp64ToDsp(((int64_t)sR * p.preampQ16) >> 16);
    }

    if (cfg.eqEnabled) {
      if (!wasEqEn) {
        for (int b = 0; b < EQ_BAND_COUNT; b++) eqBands[b].resetState();
        wasEqEn = true;
      }
      for (int b = 0; b < EQ_BAND_COUNT; b++) {
        if (eqBands[b].c.active) {
          sL = eqBands[b].process(sL, 0);
          sR = eqBands[b].process(sR, 1);
        }
      }
    } else {
      wasEqEn = false;
    }

    if (cfg.crossfeedEnabled) {
      if (!wasCfEn) {
        crossfeedLp.resetState();
        wasCfEn = true;
      }
      int32_t lpL = crossfeedLp.process(sL, 0);
      int32_t lpR = crossfeedLp.process(sR, 1);
      int64_t mixL = ((int64_t)sL * p.crossfeedDirectQ16 + (int64_t)lpR * p.crossfeedMixQ16) >> 16;
      int64_t mixR = ((int64_t)sR * p.crossfeedDirectQ16 + (int64_t)lpL * p.crossfeedMixQ16) >> 16;
      sL = clamp64ToDsp(mixL);
      sR = clamp64ToDsp(mixR);
    } else {
      wasCfEn = false;
    }

    if (cfg.nightEnabled) {
      int32_t absL = (sL < 0) ? -sL : sL;
      int32_t absR = (sR < 0) ? -sR : sR;
      int32_t peak = (absL > absR) ? absL : absR;

      if (peak > nightEnvQ27) {
        nightEnvQ27 += (int32_t)(((int64_t)(peak - nightEnvQ27) * p.nightAtkQ16) >> 16);
      } else {
        nightEnvQ27 += (int32_t)(((int64_t)(peak - nightEnvQ27) * p.nightRelQ16) >> 16);
      }

      int32_t floorRef = DSP_FULL_SCALE_I32 >> 4;
      int32_t gainCompQ16 = 65536;
      if (nightEnvQ27 > 4096) {
        int32_t maxBoost = 65536 + (int32_t)cfg.nightIntensityPct * 1310;
        int32_t target   = (int32_t)(((uint32_t)floorRef << 8) / ((uint32_t)(nightEnvQ27 + (floorRef >> 2)) >> 8));
        if (target > maxBoost) target = maxBoost;
        if (target < 32768) target = 32768;
        gainCompQ16 = 65536 + ((target - 65536) * (int32_t)cfg.nightIntensityPct) / 100;
      }
      sL = clamp64ToDsp(((int64_t)sL * gainCompQ16) >> 16);
      sR = clamp64ToDsp(((int64_t)sR * gainCompQ16) >> 16);
    }

    if (cfg.balanceEnabled) {
      sL = clamp64ToDsp(((int64_t)sL * p.balLeftQ16) >> 16);
      sR = clamp64ToDsp(((int64_t)sR * p.balRightQ16) >> 16);
    }

    if (fadeGainQ16 < 65536) {
      sL = (int32_t)(((int64_t)sL * fadeGainQ16) >> 16);
      sR = (int32_t)(((int64_t)sR * fadeGainQ16) >> 16);
    }

    uint32_t gr01dB = 0;
    if (cfg.limiterEnabled && cfg.limiterMode != LIM_MODE_OFF) {
      int32_t absL = (sL < 0) ? -sL : sL;
      int32_t absR = (sR < 0) ? -sR : sR;
      int32_t peak = (absL > absR) ? absL : absR;

      // Tangkap puncak secara instan agar transien bass tidak lolos ke hard-clip
      if (peak > limEnvQ27) {
        limEnvQ27 = peak;
      } else {
        limEnvQ27 += (int32_t)(((int64_t)(peak - limEnvQ27) * p.limReleaseCoefQ16) >> 16);
      }

      if (limEnvQ27 > p.limThreshQ27) {
        uint32_t env    = (uint32_t)limEnvQ27 >> 12;
        uint32_t target = (uint32_t)p.limThreshQ27;
        if (cfg.limiterMode == LIM_MODE_SOFT) {
          uint32_t h = (uint32_t)(DSP_FULL_SCALE_I32 - p.limThreshQ27) >> 13;
          uint32_t o = (uint32_t)(limEnvQ27 - p.limThreshQ27) >> 13;
          target += ((h * o) / (o + h + 1U)) << 13;
          if (target > (uint32_t)(DSP_FULL_SCALE_I32 - 1)) target = DSP_FULL_SCALE_I32 - 1;
        }
        int32_t limGainQ16 = (int32_t)((target << 4) / (env | 1U));
        if (limGainQ16 < 1) limGainQ16 = 1;
        sL = (int32_t)(((int64_t)sL * limGainQ16) >> 16);
        sR = (int32_t)(((int64_t)sR * limGainQ16) >> 16);

        gr01dB = gainQ16ToAtten01dB(limGainQ16);
      }
    }

    if (sL >  (DSP_FULL_SCALE_I32 - 1)) sL =  (DSP_FULL_SCALE_I32 - 1);
    if (sL < -DSP_FULL_SCALE_I32)       sL = -DSP_FULL_SCALE_I32;
    if (sR >  (DSP_FULL_SCALE_I32 - 1)) sR =  (DSP_FULL_SCALE_I32 - 1);
    if (sR < -DSP_FULL_SCALE_I32)       sR = -DSP_FULL_SCALE_I32;

    outL32 = sL << 4;
    outR32 = sR << 4;

    updateTelemetry(sL, sR, gr01dB);
  }

private:
  inline void __not_in_flash_func(updateTelemetry)(int32_t sL, int32_t sR, uint32_t gr01dB) {
    int32_t aL = (sL < 0) ? -sL : sL;
    int32_t aR = (sR < 0) ? -sR : sR;
    if (aL > vuPeakL) vuPeakL = aL;
    if (aR > vuPeakR) vuPeakR = aR;
    if (gr01dB > limLastGr01dB) limLastGr01dB = gr01dB;

    if ((++uiTickCounter & 0x1FFU) == 0) {
      uint32_t lMilli = (uint32_t)(((int64_t)vuPeakL * 1000LL) / DSP_FULL_SCALE_Q27);
      uint32_t rMilli = (uint32_t)(((int64_t)vuPeakR * 1000LL) / DSP_FULL_SCALE_Q27);
      if (lMilli > 1000) lMilli = 1000;
      if (rMilli > 1000) rMilli = 1000;

      g_shared.vuLeftMilli.store(lMilli);
      g_shared.vuRightMilli.store(rMilli);
      g_shared.limiterGr01dB.store(limLastGr01dB);

      vuPeakL = (vuPeakL * 3) >> 2;
      vuPeakR = (vuPeakR * 3) >> 2;
      limLastGr01dB = (limLastGr01dB * 3) >> 2;
    }
  }
};
