// src/serial_ctrl.h
#pragma once
#include <Arduino.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include "config.h"
#include "dsp_audio.h"
#include "usb_audio_hid.h"
#include "flash_storage.h"
#include "ui_display.h"

class SerialController {
public:
  void begin() {
    Serial.begin(115200);
  }

  // Memeriksa perintah masuk dari USB CDC Serial maupun WebUSB Vendor Endpoint
  void poll(DisplayUi& ui) {
    while (Serial.available() > 0) {
      char c = (char)Serial.read();
      if (c == '\r' || c == '\n') {
        if (_cdcLen > 0) {
          _cdcBuf[_cdcLen] = '\0';
          processLine(_cdcBuf, ui, Serial, false);
          _cdcLen = 0;
          uac2DrainRxTask();
        }
      } else if (_cdcLen < sizeof(_cdcBuf) - 1) {
        _cdcBuf[_cdcLen++] = c;
      }
    }

    while (g_usbWeb.available() > 0) {
      char c = (char)g_usbWeb.read();
      if (c == '\r' || c == '\n') {
        if (_webLen > 0) {
          _webBuf[_webLen] = '\0';
          processLine(_webBuf, ui, g_usbWeb, true);
          _webLen = 0;
          uac2DrainRxTask();
        }
      } else if (_webLen < sizeof(_webBuf) - 1) {
        _webBuf[_webLen++] = c;
      }
    }
  }

private:
  char   _cdcBuf[256];
  size_t _cdcLen = 0;

  char   _webBuf[256];
  size_t _webLen = 0;

  static int16_t clamp16(int32_t v, int16_t mn, int16_t mx) {
    if (v < mn) return mn;
    if (v > mx) return mx;
    return (int16_t)v;
  }

  static void strToUpper(char* s) {
    while (*s) {
      *s = (char)toupper((unsigned char)*s);
      s++;
    }
  }

  // Mengurai angka desimal dB (contoh: "+5.5" atau "-12.0") menjadi satuan 0.1 dB integer
  static int16_t parseDb01(const char* s) {
    if (!s) return 0;
    while (*s == ' ' || *s == '\t') s++;
    int sign = 1;
    if (*s == '-') { sign = -1; s++; }
    else if (*s == '+') { s++; }

    int32_t whole = 0;
    while (*s >= '0' && *s <= '9') {
      whole = whole * 10 + (*s - '0');
      s++;
    }
    int32_t tenth = 0;
    if (*s == '.' || *s == ',') {
      s++;
      if (*s >= '0' && *s <= '9') {
        tenth = (*s - '0');
      }
    }
    return clamp16(sign * (whole * 10 + tenth), -300, 300);
  }

  static bool isOnStr(const char* s) {
    return (strcmp(s, "ON") == 0 || strcmp(s, "1") == 0 || strcmp(s, "TRUE") == 0);
  }

  void sendLine(Stream& io, bool isWeb, const char* msg) {
    io.print(msg);
    io.print('\n');
    if (isWeb) g_usbWeb.flush();
  }

  void processLine(char* line, DisplayUi& ui, Stream& io, bool isWeb) {
    char rawCopy[256];
    strncpy(rawCopy, line, sizeof(rawCopy) - 1);
    rawCopy[sizeof(rawCopy) - 1] = '\0';

    strToUpper(line);
    char* tok[16] = { nullptr };
    int nTok = 0;
    char* p = strtok(line, " \t");
    while (p && nTok < 16) {
      tok[nTok++] = p;
      p = strtok(nullptr, " \t");
    }
    if (nTok == 0) return;

    const char* cmd = tok[0];

    // Telemetri JSON untuk PWA WebUSB
    if (strcmp(cmd, "GET_STATE") == 0) {
      sendFullStateJson(io, isWeb);
      return;
    }
    if (strcmp(cmd, "GET_VU") == 0) {
      sendVuJson(io, isWeb);
      return;
    }

    // Bantuan & Status Teks
    if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "?") == 0) {
      printHelp(io, isWeb);
      return;
    }
    if (strcmp(cmd, "STATUS") == 0 || strcmp(cmd, "INFO") == 0) {
      printStatus(io, isWeb);
      return;
    }

    // Manajemen 5 Slot Preset Flash
    if (strlen(cmd) == 2 && cmd[0] == 'P' && cmd[1] >= '1' && cmd[1] <= '5') {
      loadPresetSlot((uint8_t)(cmd[1] - '1'), ui, io, isWeb);
      return;
    }
    if (strcmp(cmd, "LOAD") == 0 && nTok >= 2) {
      int idx = atoi(tok[1]) - 1;
      if (idx >= 0 && idx < 5) loadPresetSlot((uint8_t)idx, ui, io, isWeb);
      return;
    }
    if (strcmp(cmd, "AUTOSAVE") == 0) {
      int idx = (nTok >= 2) ? (atoi(tok[1]) - 1) : (int)g_sysCfg.activePresetIdx;
      if (idx >= 0 && idx < 5) {
        syncAutoSaveSlot((uint8_t)idx);
        char out[56];
        snprintf(out, sizeof(out), "OK: Auto-save disinkronkan (%s)", g_presets[idx].name);
        sendLine(io, isWeb, out);
      }
      return;
    }
    if (strcmp(cmd, "SAVE") == 0) {
      int idx = (nTok >= 2) ? (atoi(tok[1]) - 1) : (int)g_sysCfg.activePresetIdx;
      if (idx >= 0 && idx < 5) {
        g_sysCfg.activePresetIdx = (uint8_t)idx;
        g_presets[idx].dap = g_activeDap;
        saveAllToFlashNow();
        ui.wakeFromSleep();
        char out[48];
        snprintf(out, sizeof(out), "OK: Tersimpan ke %s", g_presets[idx].name);
        sendLine(io, isWeb, out);
      }
      return;
    }
    if (strcmp(cmd, "NAME") == 0 && nTok >= 3) {
      int idx = atoi(tok[1]) - 1;
      if (idx >= 0 && idx < 5) {
        char* s = rawCopy;
        while (*s == ' ' || *s == '\t') s++;
        while (*s && *s != ' ' && *s != '\t') s++;
        while (*s == ' ' || *s == '\t') s++;
        while (*s && *s != ' ' && *s != '\t') s++;
        while (*s == ' ' || *s == '\t') s++;

        char cleanName[10] = {0};
        size_t j = 0;
        for (size_t i = 0; s[i] != '\0' && j < 9; i++) {
          char ch = s[i];
          if (ch == '"' || ch == '\\') ch = '_';
          if (ch >= 32 && ch <= 126) {
            cleanName[j++] = (char)toupper((unsigned char)ch);
          }
        }
        if (j > 0) {
          strncpy(g_presets[idx].name, cleanName, 10);
          g_presets[idx].name[9] = '\0';
          markConfigDirty();
          ui.wakeFromSleep();
          char out[48];
          snprintf(out, sizeof(out), "OK: Nama P%d = %s", idx + 1, g_presets[idx].name);
          sendLine(io, isWeb, out);
        }
      }
      return;
    }
    if (strcmp(cmd, "DEL") == 0 || strcmp(cmd, "DELETE") == 0) {
      int idx = (nTok >= 2) ? (atoi(tok[1]) - 1) : (int)g_sysCfg.activePresetIdx;
      if (idx >= 0 && idx < 5) {
        deletePresetSlotNow((uint8_t)idx);
        ui.wakeFromSleep();
        char out[48];
        snprintf(out, sizeof(out), "OK: Slot %d dihapus ke default", idx + 1);
        sendLine(io, isWeb, out);
      }
      return;
    }
    if (strcmp(cmd, "RESET") == 0) {
      initDefaultPresets(g_sysCfg, g_presets);
      g_activeDap = g_presets[0].dap;
      publishDapConfigToCore1(g_activeDap, g_shared.sampleRateHz.load());
      g_shared.dacOutputMode.store(g_sysCfg.dacOutputMode);
      saveAllToFlashNow();
      ui.wakeFromSleep();
      sendLine(io, isWeb, "OK: Semua preset direset ke default");
      return;
    }

    // Pemilihan Jalur Output DAC & Nada Uji 1 kHz
    if (strcmp(cmd, "OUT") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "PCM") == 0 || strcmp(tok[1], "I2S") == 0) {
        g_sysCfg.dacOutputMode = DAC_OUT_PCM_I2S;
        g_shared.dacOutputMode.store(DAC_OUT_PCM_I2S);
        markConfigDirty();
        ui.wakeFromSleep();
        sendLine(io, isWeb, "OK: Output = PCM I2S");
      } else if (strcmp(tok[1], "PWM") == 0) {
        g_sysCfg.dacOutputMode = DAC_OUT_PICO_PWM;
        g_shared.dacOutputMode.store(DAC_OUT_PICO_PWM);
        markConfigDirty();
        ui.wakeFromSleep();
        sendLine(io, isWeb, "OK: Output = PICO PWM");
      }
      return;
    }
    if (strcmp(cmd, "TEST") == 0 && nTok >= 2) {
      bool on = isOnStr(tok[1]);
      g_shared.pcmTestTone.store(on);
      ui.wakeFromSleep();
      sendLine(io, isWeb, on ? "OK: Tes Nada 1kHz = ON" : "OK: Tes Nada 1kHz = OFF");
      return;
    }

    // Pengaturan Layar OLED & VU Meter
    if (strcmp(cmd, "VU") == 0 && nTok >= 2) {
      g_sysCfg.vuMeterEnabled = isOnStr(tok[1]);
      markUiConfigDirty();
      ui.wakeFromSleep();
      sendLine(io, isWeb, g_sysCfg.vuMeterEnabled ? "OK: VU Meter = ON" : "OK: VU Meter = OFF");
      return;
    }
    if (strcmp(cmd, "VUSENS") == 0 && nTok >= 2) {
      int s = atoi(tok[1]);
      if (s < 50) s = 50;
      if (s > 400) s = 400;
      g_sysCfg.vuSensitivityPct = (uint16_t)s;
      markUiConfigDirty();
      ui.wakeFromSleep();
      char out[40];
      snprintf(out, sizeof(out), "OK: Sensitivitas VU = %d%%", s);
      sendLine(io, isWeb, out);
      return;
    }
    if (strcmp(cmd, "BOOTMS") == 0 && nTok >= 2) {
      int ms = atoi(tok[1]);
      if (ms < 0) ms = 0;
      if (ms > 5000) ms = 5000;
      g_sysCfg.bootLogoMs = (uint16_t)ms;
      markUiConfigDirty();
      ui.wakeFromSleep();
      char out[44];
      snprintf(out, sizeof(out), "OK: Durasi Logo Boot = %d ms", ms);
      sendLine(io, isWeb, out);
      return;
    }
    if (strcmp(cmd, "WAKE") == 0) {
      ui.wakeFromSleep();
      sendLine(io, isWeb, "OK: Layar OLED aktif");
      return;
    }
    if (strcmp(cmd, "SCR") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "NORMAL") == 0) {
        g_sysCfg.screenMode = SCR_NORMAL;
        ui.wakeFromSleep();
      } else if (strcmp(tok[1], "DIM") == 0 || strcmp(tok[1], "MEREDUP") == 0) {
        g_sysCfg.screenMode = SCR_MEREDUP;
        ui.wakeFromSleep();
      } else if (strcmp(tok[1], "SLEEP") == 0 || strcmp(tok[1], "OFF") == 0) {
        g_sysCfg.screenMode = SCR_SLEEP;
        ui.sleepNow();
      }
      markUiConfigDirty();
      sendLine(io, isWeb, "OK: Mode layar diperbarui");
      return;
    }
    if (strcmp(cmd, "BRI") == 0 && nTok >= 2) {
      int b = atoi(tok[1]);
      if (b < 10) b = 10;
      if (b > 100) b = 100;
      g_sysCfg.brightnessPct = (uint8_t)b;
      ui.wakeFromSleep();
      markUiConfigDirty();
      char out[36];
      snprintf(out, sizeof(out), "OK: Kecerahan = %d%%", b);
      sendLine(io, isWeb, out);
      return;
    }
    if (strcmp(cmd, "ROT") == 0 && nTok >= 2) {
      g_sysCfg.rotate180 = (atoi(tok[1]) == 180 || isOnStr(tok[1]));
      ui.wakeFromSleep();
      markUiConfigDirty();
      sendLine(io, isWeb, g_sysCfg.rotate180 ? "OK: Rotasi = 180" : "OK: Rotasi = 0");
      return;
    }

    // Equalizer Parametrik 10-Band
    if (strcmp(cmd, "EQ") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "FLAT") == 0 || strcmp(tok[1], "RESET") == 0) {
        for (int i = 0; i < EQ_BAND_COUNT; i++) g_activeDap.eqGain01dB[i] = 0;
        g_activeDap.eqEnabled = false;
      } else if (nTok >= 3) {
        for (int i = 0; i < EQ_BAND_COUNT && i + 1 < nTok; i++) {
          g_activeDap.eqGain01dB[i] = clamp16(parseDb01(tok[i + 1]), -120, 120);
        }
        g_activeDap.eqEnabled = true;
      } else {
        g_activeDap.eqEnabled = isOnStr(tok[1]);
      }
      commitDapChange(ui);
      sendLine(io, isWeb, "OK: 10-Band EQ diperbarui");
      return;
    }
    if (strcmp(cmd, "EQB") == 0 && nTok >= 3) {
      int band = atoi(tok[1]) - 1;
      if (band >= 0 && band < EQ_BAND_COUNT) {
        g_activeDap.eqGain01dB[band] = clamp16(parseDb01(tok[2]), -120, 120);
        if (g_activeDap.eqGain01dB[band] != 0) g_activeDap.eqEnabled = true;
        commitDapChange(ui);
        sendLine(io, isWeb, "OK: Band EQ diperbarui");
      }
      return;
    }

    // Modul DSP Audio (Bit-Perfect, Pre-Amp, Balance, Crossfeed, Night, Limiter, Fade)
    if (strcmp(cmd, "BYP") == 0 && nTok >= 2) {
      g_activeDap.bitPerfectBypass = isOnStr(tok[1]);
      commitDapChange(ui);
      sendLine(io, isWeb, g_activeDap.bitPerfectBypass ? "OK: Bit-Perfect = ON" : "OK: Bit-Perfect = OFF");
      return;
    }
    if (strcmp(cmd, "PRE") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.preampEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.preampEnabled = true;
      } else {
        g_activeDap.preamp01dB = clamp16(parseDb01(tok[1]), -240, 240);
        g_activeDap.preampEnabled = (g_activeDap.preamp01dB != 0);
      }
      commitDapChange(ui);
      sendLine(io, isWeb, "OK: Pre-Amp diperbarui");
      return;
    }
    if (strcmp(cmd, "BAL") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.balanceEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.balanceEnabled = true;
      } else {
        g_activeDap.balance01dB = clamp16(parseDb01(tok[1]), -60, 60);
        g_activeDap.balanceEnabled = (g_activeDap.balance01dB != 0);
      }
      commitDapChange(ui);
      sendLine(io, isWeb, "OK: L/R Balance diperbarui");
      return;
    }
    if (strcmp(cmd, "CF") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.crossfeedEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.crossfeedEnabled = true;
      } else {
        g_activeDap.crossfeedLevelPct = (uint8_t)clamp16(atoi(tok[1]), 10, 100);
        g_activeDap.crossfeedEnabled = true;
      }
      commitDapChange(ui);
      sendLine(io, isWeb, "OK: Crossfeed diperbarui");
      return;
    }
    if (strcmp(cmd, "NIGHT") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.nightEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.nightEnabled = true;
      } else {
        g_activeDap.nightIntensityPct = (uint8_t)clamp16(atoi(tok[1]), 10, 100);
        g_activeDap.nightEnabled = true;
      }
      commitDapChange(ui);
      sendLine(io, isWeb, "OK: Night/Gaming mode diperbarui");
      return;
    }
    if (strcmp(cmd, "LIM") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.limiterEnabled = false;
        g_activeDap.limiterMode = LIM_MODE_OFF;
      } else if (strcmp(tok[1], "HARD") == 0) {
        g_activeDap.limiterEnabled = true;
        g_activeDap.limiterMode = LIM_MODE_HARD;
      } else {
        g_activeDap.limiterEnabled = true;
        g_activeDap.limiterMode = LIM_MODE_SOFT;
      }
      commitDapChange(ui);
      sendLine(io, isWeb, "OK: Limiter diperbarui");
      return;
    }
    if (strcmp(cmd, "LIMTH") == 0 && nTok >= 2) {
      g_activeDap.limiterThresh01dB = clamp16(parseDb01(tok[1]), -240, 0);
      commitDapChange(ui);
      sendLine(io, isWeb, "OK: Limiter Threshold diperbarui");
      return;
    }
    if (strcmp(cmd, "FADE") == 0 && nTok >= 2) {
      if (strcmp(tok[1], "OFF") == 0) {
        g_activeDap.softFadeEnabled = false;
      } else if (strcmp(tok[1], "ON") == 0) {
        g_activeDap.softFadeEnabled = true;
      } else {
        g_activeDap.softFadeMs = (uint16_t)clamp16(atoi(tok[1]), 10, 200);
        g_activeDap.softFadeEnabled = true;
      }
      commitDapChange(ui);
      sendLine(io, isWeb, "OK: Soft Fade diperbarui");
      return;
    }

    sendLine(io, isWeb, "ERR: Perintah tidak dikenal (ketik HELP)");
  }

  void loadPresetSlot(uint8_t idx, DisplayUi& ui, Stream& io, bool isWeb) {
    g_sysCfg.activePresetIdx = idx;
    g_activeDap = g_presets[idx].dap;
    publishDapConfigToCore1(g_activeDap, g_shared.sampleRateHz.load());
    markConfigDirty();
    ui.wakeFromSleep();
    char out[48];
    snprintf(out, sizeof(out), "OK: Preset aktif = %s", g_presets[idx].name);
    sendLine(io, isWeb, out);
  }

  void commitDapChange(DisplayUi& ui) {
    if (g_sysCfg.activePresetIdx < 5) {
      g_presets[g_sysCfg.activePresetIdx].dap = g_activeDap;
    }
    publishDapConfigToCore1(g_activeDap, g_shared.sampleRateHz.load());
    markConfigDirty();
    ui.wakeFromSleep();
  }

  void sendVuJson(Stream& io, bool isWeb) {
    char json[192];
    snprintf(json, sizeof(json),
      "{\"t\":\"vu\",\"l\":%lu,\"r\":%lu,\"gr\":%lu,\"sr\":%lu,\"act\":%d,\"mute\":%d,\"test\":%d,\"dirty\":%d}",
      (unsigned long)g_shared.vuLeftMilli.load(),
      (unsigned long)g_shared.vuRightMilli.load(),
      (unsigned long)g_shared.limiterGr01dB.load(),
      (unsigned long)g_shared.sampleRateHz.load(),
      g_shared.streamActive.load() ? 1 : 0,
      g_shared.hostMuted.load() ? 1 : 0,
      g_shared.pcmTestTone.load() ? 1 : 0,
      isConfigDirty() ? 1 : 0
    );
    sendLine(io, isWeb, json);
  }

  void sendFullStateJson(Stream& io, bool isWeb) {
    char json[680];
    snprintf(json, sizeof(json),
      "{\"t\":\"state\",\"cpu\":%lu,\"sr\":%lu,\"out\":%u,\"test\":%d,\"preset\":%u,\"dirty\":%d,"
      "\"names\":[\"%s\",\"%s\",\"%s\",\"%s\",\"%s\"],"
      "\"vuEn\":%d,\"vuSens\":%u,\"bootMs\":%u,\"scr\":%u,\"bri\":%u,\"rot\":%d,"
      "\"byp\":%d,\"eqEn\":%d,\"eq\":[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d],"
      "\"preEn\":%d,\"pre\":%d,\"balEn\":%d,\"bal\":%d,"
      "\"cfEn\":%d,\"cf\":%u,\"ngtEn\":%d,\"ngt\":%u,"
      "\"limEn\":%d,\"limM\":%u,\"limTh\":%d,\"fadeEn\":%d,\"fadeMs\":%u}",
      (unsigned long)(rp2040.f_cpu() / 1000000UL),
      (unsigned long)g_shared.sampleRateHz.load(),
      (unsigned int)g_sysCfg.dacOutputMode,
      g_shared.pcmTestTone.load() ? 1 : 0,
      (unsigned int)g_sysCfg.activePresetIdx,
      isConfigDirty() ? 1 : 0,
      g_presets[0].name, g_presets[1].name, g_presets[2].name, g_presets[3].name, g_presets[4].name,
      g_sysCfg.vuMeterEnabled ? 1 : 0,
      (unsigned int)g_sysCfg.vuSensitivityPct,
      (unsigned int)g_sysCfg.bootLogoMs,
      (unsigned int)g_sysCfg.screenMode,
      (unsigned int)g_sysCfg.brightnessPct,
      g_sysCfg.rotate180 ? 1 : 0,
      g_activeDap.bitPerfectBypass ? 1 : 0,
      g_activeDap.eqEnabled ? 1 : 0,
      (int)g_activeDap.eqGain01dB[0], (int)g_activeDap.eqGain01dB[1], (int)g_activeDap.eqGain01dB[2],
      (int)g_activeDap.eqGain01dB[3], (int)g_activeDap.eqGain01dB[4], (int)g_activeDap.eqGain01dB[5],
      (int)g_activeDap.eqGain01dB[6], (int)g_activeDap.eqGain01dB[7], (int)g_activeDap.eqGain01dB[8],
      (int)g_activeDap.eqGain01dB[9],
      g_activeDap.preampEnabled ? 1 : 0, (int)g_activeDap.preamp01dB,
      g_activeDap.balanceEnabled ? 1 : 0, (int)g_activeDap.balance01dB,
      g_activeDap.crossfeedEnabled ? 1 : 0, (unsigned int)g_activeDap.crossfeedLevelPct,
      g_activeDap.nightEnabled ? 1 : 0, (unsigned int)g_activeDap.nightIntensityPct,
      g_activeDap.limiterEnabled ? 1 : 0, (unsigned int)g_activeDap.limiterMode,
      (int)g_activeDap.limiterThresh01dB,
      g_activeDap.softFadeEnabled ? 1 : 0, (unsigned int)g_activeDap.softFadeMs
    );
    sendLine(io, isWeb, json);
  }

  void printStatus(Stream& io, bool isWeb) {
    uint8_t pIdx = (g_sysCfg.activePresetIdx < 5) ? g_sysCfg.activePresetIdx : 0;
    sendLine(io, isWeb, "=== KNIGHT-PCM 5102A PICO (10-BAND) ===");
    char line[96];
    snprintf(line, sizeof(line), "CPU    : %lu MHz", (unsigned long)(rp2040.f_cpu() / 1000000UL));
    sendLine(io, isWeb, line);
    snprintf(line, sizeof(line), "Preset : %s", g_presets[pIdx].name);
    sendLine(io, isWeb, line);
    snprintf(line, sizeof(line), "Rate   : %lu Hz | Out: %s",
             (unsigned long)g_shared.sampleRateHz.load(),
             g_sysCfg.dacOutputMode == DAC_OUT_PCM_I2S ? "PCM I2S" : "PICO PWM");
    sendLine(io, isWeb, line);
    snprintf(line, sizeof(line), "EQ (%s): %.1f %.1f %.1f %.1f %.1f | %.1f %.1f %.1f %.1f %.1f",
             g_activeDap.eqEnabled ? "ON" : "OFF",
             g_activeDap.eqGain01dB[0] / 10.0f, g_activeDap.eqGain01dB[1] / 10.0f,
             g_activeDap.eqGain01dB[2] / 10.0f, g_activeDap.eqGain01dB[3] / 10.0f,
             g_activeDap.eqGain01dB[4] / 10.0f, g_activeDap.eqGain01dB[5] / 10.0f,
             g_activeDap.eqGain01dB[6] / 10.0f, g_activeDap.eqGain01dB[7] / 10.0f,
             g_activeDap.eqGain01dB[8] / 10.0f, g_activeDap.eqGain01dB[9] / 10.0f);
    sendLine(io, isWeb, line);
  }

  void printHelp(Stream& io, bool isWeb) {
    sendLine(io, isWeb, "=== PERINTAH CADANGAN KNIGHT DAC ===");
    sendLine(io, isWeb, "P1..P5 | SAVE [1..5] | AUTOSAVE [1..5] | DEL [1..5] | NAME <1..5> <NAMA> | RESET");
    sendLine(io, isWeb, "EQ b1..b10 | EQB <1..10> <dB> | EQ ON/OFF/FLAT");
    sendLine(io, isWeb, "BYP ON/OFF | PRE <-24..24> | BAL <-6..6>");
    sendLine(io, isWeb, "CF <10..100/OFF> | NIGHT <10..100/OFF>");
    sendLine(io, isWeb, "LIM SOFT/HARD/OFF | LIMTH <-24..0> | FADE <10..200>");
    sendLine(io, isWeb, "OUT PCM/PWM | TEST ON/OFF");
    sendLine(io, isWeb, "VU ON/OFF | VUSENS <50..400> | BOOTMS <0..5000>");
    sendLine(io, isWeb, "SCR NORMAL/DIM/SLEEP | BRI <10..100> | ROT <0/180>");
    sendLine(io, isWeb, "STATUS | HELP");
  }
};
