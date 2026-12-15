// src/KnightDAC.ino
#include <Arduino.h>
#include <I2S.h>
#include <PWMAudio.h>
#include "config.h"
#include "usb_audio_hid.h"
#include "dsp_audio.h"
#include "flash_storage.h"
#include "ui_display.h"
#include "serial_ctrl.h"

#ifndef PIN_PWM_AUDIO
#define PIN_PWM_AUDIO 18
#endif

// ============================================================================
// INSTANCE GLOBAL LINTAS-CORE
// ============================================================================
SharedAudioState  g_shared;
SystemConfig      g_sysCfg;
DapConfig         g_activeDap;
PresetSlot        g_presets[5];
DspPreparedParams g_dspStagingCopy;

AudioRingBuffer      g_audioRing;
Adafruit_USBD_UAC1   g_usbAudio;
Adafruit_USBD_WebUSB g_usbWeb;

static DisplayUi        g_ui;
static SerialController g_serialCtrl;
static DspEngine        g_dsp;

// Dua Driver Audio: I2S (PCM5102A: GP9/10/11) & PWM (Pico Bawaan: GP18/19)
static I2S      g_i2s(OUTPUT);
static PWMAudio g_pwm(PIN_PWM_AUDIO, true);

static volatile bool g_core0SetupDone = false;
static volatile bool g_core1Ready     = false;

// Tabel gelombang sinus 1 kHz murni @ 48 kHz di SRAM (48 sampel/siklus, level aman -12 dBFS)
__not_in_flash("kSine1kTable") static const int32_t kSine1kTable[48] = {
           0,   70075776,  138951552,  205450240,  268435456,  326825984,
   379619840,  425914368,  464927232,  496003072,  518619136,  532391936,
   536870912,  532391936,  518619136,  496003072,  464927232,  425914368,
   379619840,  326825984,  268435456,  205450240,  138951552,   70075776,
           0,  -70075776, -138951552, -205450240, -268435456, -326825984,
  -379619840, -425914368, -464927232, -496003072, -518619136, -532391936,
  -536870912, -532391936, -518619136, -496003072, -464927232, -425914368,
  -379619840, -326825984, -268435456, -205450240, -138951552,  -70075776
};

// ============================================================================
// CORE 0: SETUP & LOOP (USB AUDIO/WEBUSB/CDC, HITUNG DSP, OLED I2C, FLASH)
// ============================================================================
void setup() {
  loadAllFromFlash();
  g_shared.dacOutputMode.store(g_sysCfg.dacOutputMode);

  // Izinkan Core 1 langsung menginisialisasi mesin audio sebelum USB & logo boot berjalan
  g_core0SetupDone = true;

  initUsbComposite();
  g_serialCtrl.begin();
  g_ui.begin();
}

void loop() {
  static uint32_t lastUiRefreshMs = 0;

  // Prioritaskan pengurasan FIFO TinyUSB Audio di awal setiap siklus Core 0
  uac2DrainRxTask();

  if (g_shared.recalcDspReq.exchange(false)) {
    publishDapConfigToCore1(g_activeDap, g_shared.sampleRateHz.load());
  }

  g_serialCtrl.poll(g_ui);
  uac2DrainRxTask();

  g_ui.updatePowerState();
  processFlashAutoSave();
  uac2DrainRxTask();

  uint32_t now = millis();
  uint32_t curSr = g_shared.sampleRateHz.load();
  uint32_t uiInterval = (curSr >= 96000U) ? 110U : 85U;
  if ((now - lastUiRefreshMs) >= uiInterval) {
    lastUiRefreshMs = now;
    uac2DrainRxTask();
    g_ui.render();
    uac2DrainRxTask();
  }
}

// ============================================================================
// CORE 1: SETUP & LOOP AUDIO REAL-TIME (DUAL MODE: PCM I2S / PICO PWM + TES)
// ============================================================================
void setup1() {
  while (!g_core0SetupDone) {
    delay(1);
  }

  g_dsp.init(48000);
  g_core1Ready = true;
}

// Anti-pop: output tidak pernah melompat langsung ke nol atau dari nol
static int32_t  s_outL = 0, s_outR = 0;
static uint16_t s_ramp = 0;
static uint16_t s_gap  = 0;   // jumlah frame hening berturut-turut

static void __not_in_flash_func(emitFrame)(uint8_t mode, int32_t l, int32_t r) {
  s_outL = l;
  s_outR = r;
  if (mode == DAC_OUT_PCM_I2S) {
    g_i2s.write(l);
    g_i2s.write(r);
  } else {
    g_pwm.write((int16_t)(l >> 16));
    g_pwm.write((int16_t)(r >> 16));
  }
}

static void __not_in_flash_func(idleFrame)(uint8_t mode) {
  // Jeda data sangat singkat tidak perlu fade ulang
  if (s_gap < 32U) s_gap++;
  else s_ramp = 0;
  emitFrame(mode, s_outL - s_outL / 256, s_outR - s_outR / 256);
}

void __not_in_flash_func(loop1)() {
  static uint8_t  activeMode     = 255;
  static uint32_t activeSr       = 48000;
  static uint8_t  toneIdx        = 0;
  static uint16_t toneVuCnt      = 0;
  static bool     primedStream   = false;
  static uint32_t lastSampleMs   = 0;
  static uint16_t driftGuardTick = 0;

  bool     testToneOn  = g_shared.pcmTestTone.load();
  uint8_t  desiredMode = g_shared.dacOutputMode.load();
  uint32_t desiredSr   = testToneOn ? 48000U : g_shared.sampleRateHz.load();

  if (desiredMode == activeMode && desiredSr != activeSr) {
    // Ganti sample rate tanpa mematikan output (mencegah jedug)
    if (activeMode == DAC_OUT_PCM_I2S) g_i2s.setFrequency(desiredSr);
    else g_pwm.setFrequency(desiredSr);
    activeSr     = desiredSr;
    primedStream = false;
  }

  if (desiredMode != activeMode) {
    if (activeMode == DAC_OUT_PCM_I2S) {
      g_i2s.end();
    } else if (activeMode == DAC_OUT_PICO_PWM) {
      g_pwm.end();
    }

    if (desiredMode == DAC_OUT_PCM_I2S) {
      g_i2s.setDATA(PIN_I2S_DIN);
      g_i2s.setBCLK(PIN_I2S_BCK);
      g_i2s.setBitsPerSample(32);
      g_i2s.setBuffers(8, 256);
      g_i2s.begin(desiredSr);
    } else {
      g_pwm.setBuffers(8, 256);
      g_pwm.begin(desiredSr);
    }

    activeMode     = desiredMode;
    activeSr       = desiredSr;
    primedStream   = false;
    driftGuardTick = 0;
  }

  // Mode Tes Mandiri 1 kHz (berjalan di PCM I2S maupun PICO PWM)
  if (testToneOn) {
    int32_t s = kSine1kTable[toneIdx];
    toneIdx = (uint8_t)((toneIdx + 1U) % 48U);

    if (activeMode == DAC_OUT_PCM_I2S) {
      g_i2s.write(s);
      g_i2s.write(s);
    } else {
      g_pwm.write((int16_t)(s >> 16));
      g_pwm.write((int16_t)(s >> 16));
    }

    if ((++toneVuCnt & 0x1FFU) == 0) {
      g_shared.vuLeftMilli.store(250);
      g_shared.vuRightMilli.store(250);
    }
    return;
  }

  g_dsp.syncParameters(activeSr);

  bool targetPlay = g_shared.streamActive.load() && !g_shared.hostMuted.load() &&
                    !g_shared.flashSyncMute.load();

  if (!targetPlay) {
    primedStream = false;
    StereoSample24 dump;
    while (g_audioRing.pop(dump)) {}
    g_dsp.goIdle();
    idleFrame(activeMode);
    return;
  }

  uint32_t nowMs = millis();
  if (!primedStream) {
    if (g_audioRing.available() < ((activeSr >= 96000U) ? 384U : 192U)) {
      idleFrame(activeMode);
      return;
    }
    primedStream = true;
    lastSampleMs = nowMs;
  }

  // Kompensasi clock drift: buang 1 sampel tiap 64 frame bila buffer > 80%
  if (g_audioRing.available() > ((AUDIO_RING_FRAMES * 4U) / 5U) && (++driftGuardTick & 0x3FU) == 0) {
    StereoSample24 skip;
    g_audioRing.pop(skip);
  }

  StereoSample24 sample;
  if (!g_audioRing.pop(sample)) {
    if ((nowMs - lastSampleMs) >= 45U) {
      primedStream = false;
      g_dsp.goIdle();
    }
    idleFrame(activeMode);
    return;
  }
  lastSampleMs = nowMs;
  s_gap = 0;

  int32_t outL = 0, outR = 0;
  g_dsp.processFrame(sample.l, sample.r, true, outL, outR);
  if (s_ramp < 256U) {
    outL = s_outL + (int32_t)((((int64_t)outL - s_outL) * s_ramp) >> 8);
    outR = s_outR + (int32_t)((((int64_t)outR - s_outR) * s_ramp) >> 8);
    s_ramp++;
  }
  emitFrame(activeMode, outL, outR);
}
