// src/ui_display.h
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"

// Deklarasi pendahuluan agar pengurasan paket USB Audio tetap berjalan selama splash screen
void uac2DrainRxTask();

class DisplayUi {
public:
  // clkDuring=800 kHz, clkAfter=400 kHz: library mengatur ulang clock di setiap transaksi,
  // jadi Wire.setClock() manual tidak berpengaruh.
  Adafruit_SSD1306 oled{OLED_WIDTH, OLED_HEIGHT, &Wire, -1, 800000UL, 400000UL};

  uint32_t lastActivityMs    = 0;
  uint32_t volOverlayUntilMs = 0;
  uint32_t lastVolSeq        = 0;
  uint32_t lastFrameHash     = 0;

  bool     isDimmed          = false;
  bool     isSleeping        = false;
  bool     tempWakeForVol    = false;
  bool     oledReady         = false;

  int      peakHoldL         = 0;
  int      peakHoldR         = 0;
  uint8_t  peakTimerL        = 0;
  uint8_t  peakTimerR        = 0;

  void begin() {
    pinMode(PIN_OLED_SDA, INPUT_PULLUP);
    pinMode(PIN_OLED_SCL, INPUT_PULLUP);
    Wire.setSDA(PIN_OLED_SDA);
    Wire.setSCL(PIN_OLED_SCL);
    Wire.begin();
    // I2C 800 kHz (Fast Mode Plus) memangkas durasi kirim 1024 byte layar menjadi ~12 ms
    // sehingga Core 0 tidak pernah menahan antrean USB Audio 96 kHz
    Wire.setClock(800000);

    oledReady = oled.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR);
    if (!oledReady) {
      lastActivityMs = millis();
      return;
    }

    // Turunkan arus pre-charge & VCOMH agar charge-pump SSD1306 jauh lebih senyap
    oled.ssd1306_command(0xD9);
    oled.ssd1306_command(0x22);
    oled.ssd1306_command(0xDB);
    oled.ssd1306_command(0x20);

    lastVolSeq = g_shared.volEventSeq.load();
    applyOrientationAndBrightness(false);

    if (g_sysCfg.bootLogoMs > 0) {
      oled.clearDisplay();
      oled.drawBitmap(0, 0, knight_logo, 128, 48, SSD1306_WHITE);
      oled.drawFastHLine(0, 49, 128, SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setTextColor(SSD1306_WHITE);
      oled.setCursor(2, 53);
      oled.print("KNIGHT-PCM 5102A PICO");
      oled.display();

      uint32_t splashStart = millis();
      while ((uint32_t)(millis() - splashStart) < g_sysCfg.bootLogoMs) {
        uac2DrainRxTask();
        delay(2);
      }
    }

    lastActivityMs = millis();
    lastFrameHash = 0;
  }

  void wakeFromSleep() {
    if (!oledReady) return;
    tempWakeForVol = false;
    if (isSleeping) {
      oled.ssd1306_command(SSD1306_DISPLAYON);
      isSleeping = false;
    }
    if (isDimmed) {
      isDimmed = false;
    }
    applyOrientationAndBrightness(false);
    lastActivityMs = millis();
    lastFrameHash = 0;
  }

  void sleepNow() {
    if (!oledReady) return;
    tempWakeForVol = false;
    isSleeping = true;
    oled.ssd1306_command(SSD1306_DISPLAYOFF);
  }

  void applyOrientationAndBrightness(bool dimmed) {
    if (!oledReady) return;
    oled.setRotation(g_sysCfg.rotate180 ? 2 : 0);
    uint8_t contrast = dimmed ? 2 : (uint8_t)((g_sysCfg.brightnessPct * 255) / 100);
    if (contrast < 1) contrast = 1;
    oled.ssd1306_command(SSD1306_SETCONTRAST);
    oled.ssd1306_command(contrast);
  }

  void updatePowerState() {
    if (!oledReady) return;
    uint32_t now = millis();

    // Cek perubahan volume / mute dari HP (UAC2 Volume / Mute)
    uint32_t vSeq = g_shared.volEventSeq.load();
    if (vSeq != lastVolSeq) {
      lastVolSeq = vSeq;
      volOverlayUntilMs = now + VOL_OVERLAY_MS;
      lastFrameHash = 0;

      if (isSleeping) {
        oled.ssd1306_command(SSD1306_DISPLAYON);
        isSleeping = false;
        tempWakeForVol = true;
        applyOrientationAndBrightness(false);
      } else if (isDimmed) {
        applyOrientationAndBrightness(false);
      }
    }

    bool volOverlayActive = (volOverlayUntilMs != 0 && (int32_t)(volOverlayUntilMs - now) > 0);
    if (!volOverlayActive && volOverlayUntilMs != 0) {
      volOverlayUntilMs = 0;
      lastFrameHash = 0;
      if (tempWakeForVol && g_sysCfg.screenMode == SCR_SLEEP) {
        tempWakeForVol = false;
        isSleeping = true;
        oled.ssd1306_command(SSD1306_DISPLAYOFF);
        return;
      }
      tempWakeForVol = false;
    }

    if (volOverlayActive) return;

    uint32_t idle = now - lastActivityMs;

    if (g_sysCfg.screenMode == SCR_NORMAL) {
      if (isSleeping || isDimmed) wakeFromSleep();
    } else if (g_sysCfg.screenMode == SCR_MEREDUP) {
      if (isSleeping) wakeFromSleep();
      if (!isDimmed && idle >= AUTO_DIM_MS) {
        isDimmed = true;
        applyOrientationAndBrightness(true);
      }
    } else if (g_sysCfg.screenMode == SCR_SLEEP) {
      if (!isDimmed && idle >= AUTO_DIM_MS) {
        isDimmed = true;
        applyOrientationAndBrightness(true);
      }
      if (!isSleeping && idle >= AUTO_SLEEP_MS) {
        isSleeping = true;
        oled.ssd1306_command(SSD1306_DISPLAYOFF);
      }
    }
  }

  void render() {
    if (!oledReady || isSleeping) return;
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    drawMainScreen();

    uint32_t now = millis();
    if (volOverlayUntilMs != 0 && (int32_t)(volOverlayUntilMs - now) > 0) {
      uint8_t pct   = g_shared.hostVolPct.load();
      bool    muted = g_shared.hostMuted.load();
      drawFloatingVolume(pct, muted);
    }

    // Dirty-screen check: jangan kirim paket I2C kalau tampilan OLED tidak berubah
    uint32_t h = computeFrameHash();
    if (h != lastFrameHash) {
      lastFrameHash = h;
      oled.display();
    }
  }

private:
  uint32_t computeFrameHash() {
    const uint8_t* buf = oled.getBuffer();
    if (!buf) return 1;
    uint32_t h = 2166136261UL;
    for (size_t i = 0; i < (OLED_WIDTH * OLED_HEIGHT / 8); i++) {
      h ^= buf[i];
      h *= 16777619UL;
    }
    return (h == 0) ? 1UL : h;
  }

  void drawFloatingVolume(uint8_t pct, bool muted) {
    // Kapsul floating di sisi kanan layar (x=104..126, y=3..60)
    oled.fillRect(102, 2, 26, 60, SSD1306_BLACK);
    oled.drawRect(104, 3, 23, 58, SSD1306_WHITE);

    // Ikon speaker mungil di bagian atas kapsul
    oled.fillRect(110, 7, 3, 5, SSD1306_WHITE);
    oled.drawLine(113, 7, 116, 5, SSD1306_WHITE);
    oled.drawLine(113, 11, 116, 13, SSD1306_WHITE);
    oled.drawFastVLine(116, 5, 9, SSD1306_WHITE);

    if (muted || pct == 0) {
      oled.drawLine(118, 7, 122, 11, SSD1306_WHITE);
      oled.drawLine(122, 7, 118, 11, SSD1306_WHITE);
    } else {
      oled.drawFastVLine(119, 8, 3, SSD1306_WHITE);
      if (pct >= 50) {
        oled.drawFastVLine(121, 7, 5, SSD1306_WHITE);
      }
    }

    // Batang level vertikal di tengah kapsul (tinggi total 32 px)
    oled.drawRect(111, 16, 9, 32, SSD1306_WHITE);
    if (!muted && pct > 0) {
      int fillH = ((int)pct * 28) / 100;
      if (fillH < 1) fillH = 1;
      if (fillH > 28) fillH = 28;
      oled.fillRect(113, 46 - fillH, 5, fillH, SSD1306_WHITE);
    }

    // Angka persentase di bagian bawah kapsul
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    if (muted) {
      oled.setCursor(110, 51);
      oled.print("MT");
    } else if (pct >= 100) {
      oled.setCursor(107, 51);
      oled.print("100");
    } else if (pct >= 10) {
      oled.setCursor(110, 51);
      oled.print(pct);
    } else {
      oled.setCursor(113, 51);
      oled.print(pct);
    }
  }

  void drawMainScreen() {
    bool active   = g_shared.streamActive.load();
    bool muted    = g_shared.hostMuted.load();
    bool testTone = g_shared.pcmTestTone.load();
    uint8_t mode  = g_shared.dacOutputMode.load();
    uint32_t sr   = testTone ? 48000U : g_shared.sampleRateHz.load();
    uint32_t bd   = g_shared.bitDepth.load();
    uint8_t pIdx  = (g_sysCfg.activePresetIdx < 5) ? g_sysCfg.activePresetIdx : 0;

    oled.setCursor(0, 0);
    if (testTone) {
      oled.print("TES 1kHz");
    } else if (muted) {
      oled.print("USB MUTE");
    } else if (active) {
      oled.print((mode == DAC_OUT_PICO_PWM) ? "PWM DAC*" : "PCM DAC*");
    } else {
      oled.print((mode == DAC_OUT_PICO_PWM) ? "PWM DAC " : "PCM DAC ");
    }

    oled.setCursor(62, 0);
    oled.print("[");
    oled.print(g_presets[pIdx].name);
    oled.print("]");

    oled.setCursor(0, 12);
    char srBuf[28];
    uint32_t khzInt = sr / 1000U;
    uint32_t khzDec = (sr % 1000U) / 100U;
    snprintf(srBuf, sizeof(srBuf), "%lu-BIT / %lu.%lu kHz",
             (unsigned long)bd, (unsigned long)khzInt, (unsigned long)khzDec);
    oled.print(srBuf);

    if (g_activeDap.bitPerfectBypass && !testTone) {
      oled.setCursor(102, 12);
      oled.print("BYP");
    }

    if (g_sysCfg.vuMeterEnabled) {
      uint32_t sens = g_sysCfg.vuSensitivityPct;
      uint32_t vuL  = (g_shared.vuLeftMilli.load() * sens) / 100U;
      uint32_t vuR  = (g_shared.vuRightMilli.load() * sens) / 100U;
      if (vuL > 1000U) vuL = 1000U;
      if (vuR > 1000U) vuR = 1000U;

      int wL = (int)((vuL * 106U) / 1000U);
      int wR = (int)((vuR * 106U) / 1000U);

      if (wL >= peakHoldL) {
        peakHoldL  = wL;
        peakTimerL = 18;
      } else if (peakTimerL > 0) {
        peakTimerL--;
      } else if (peakHoldL > 0) {
        peakHoldL -= 2;
        if (peakHoldL < 0) peakHoldL = 0;
      }

      if (wR >= peakHoldR) {
        peakHoldR  = wR;
        peakTimerR = 18;
      } else if (peakTimerR > 0) {
        peakTimerR--;
      } else if (peakHoldR > 0) {
        peakHoldR -= 2;
        if (peakHoldR < 0) peakHoldR = 0;
      }

      oled.setCursor(0, 26); oled.print("L");
      oled.drawRect(10, 26, 110, 7, SSD1306_WHITE);
      if (wL > 0) oled.fillRect(12, 28, wL, 3, SSD1306_WHITE);
      if (peakHoldL > 1) oled.drawFastVLine(11 + peakHoldL, 27, 5, SSD1306_WHITE);

      oled.setCursor(0, 36); oled.print("R");
      oled.drawRect(10, 36, 110, 7, SSD1306_WHITE);
      if (wR > 0) oled.fillRect(12, 38, wR, 3, SSD1306_WHITE);
      if (peakHoldR > 1) oled.drawFastVLine(11 + peakHoldR, 37, 5, SSD1306_WHITE);
    } else {
      oled.drawFastHLine(0, 34, 128, SSD1306_WHITE);
      oled.setCursor(18, 38);
      oled.print(g_activeDap.bitPerfectBypass ? "BIT-PERFECT MODE" : "DSP ENGINE READY");
    }

    oled.drawFastHLine(0, 50, 128, SSD1306_WHITE);
    oled.setCursor(0, 54);
    if (g_activeDap.bitPerfectBypass) {
      oled.print("DIRECT BIT-PERFECT");
    } else {
      char dspBar[24];
      snprintf(dspBar, sizeof(dspBar), "10EQ:%s LM:%s CF:%s",
               g_activeDap.eqEnabled ? "ON" : "OF",
               g_activeDap.limiterEnabled ? "ON" : "OF",
               g_activeDap.crossfeedEnabled ? "ON" : "OF");
      oled.print(dspBar);
    }
  }
};
