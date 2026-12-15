// src/flash_storage.h
#pragma once
#include <Arduino.h>
#include <EEPROM.h>
#include <stddef.h>
#include <string.h>
#include "config.h"
#include "dsp_audio.h"

#define FLASH_MAGIC_CODE  0x4B4E4754UL // "KNGT"
#define FLASH_STRUCT_VER  0x0003
#define EEPROM_TOTAL_SIZE 2048

static bool     s_dspDirty         = false;
static bool     s_uiDirty          = false;
static uint32_t s_lastKnobChangeMs = 0;

static uint32_t calcCrc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
  }
  return ~crc;
}

inline void markConfigDirty() {
  s_dspDirty = true;
  s_lastKnobChangeMs = millis();
}

inline void markUiConfigDirty() {
  s_uiDirty = true;
  s_lastKnobChangeMs = millis();
}

inline void clearConfigDirty() {
  s_dspDirty = false;
  s_uiDirty  = false;
}

inline bool isConfigDirty() {
  return (s_dspDirty || s_uiDirty);
}

inline void saveAllToFlashNow() {
  if (g_sysCfg.activePresetIdx >= 5) {
    g_sysCfg.activePresetIdx = 0;
  }
  g_presets[g_sysCfg.activePresetIdx].dap = g_activeDap;

  FlashImage img = {};
  img.magic   = FLASH_MAGIC_CODE;
  img.version = FLASH_STRUCT_VER;
  img.sys     = g_sysCfg;
  for (int i = 0; i < 5; i++) {
    img.presets[i] = g_presets[i];
    img.presets[i].name[9] = '\0';
  }
  img.crc32 = calcCrc32((const uint8_t*)&img, offsetof(FlashImage, crc32));

  FlashImage existing = {};
  EEPROM.get(0, existing);
  if (memcmp(&existing, &img, sizeof(FlashImage)) == 0) {
    clearConfigDirty();
    return;
  }

  // Simpan manual saat streaming tetap dilindungi soft-mute singkat agar bebas bunyi pop
  bool isStreaming = g_shared.streamActive.load();
  if (isStreaming) {
    g_shared.flashSyncMute.store(true);
    delay(70);
  }

  EEPROM.put(0, img);
  EEPROM.commit();

  if (isStreaming) {
    g_shared.flashSyncMute.store(false);
  }
  clearConfigDirty();
}

// Dipanggil oleh perintah AUTOSAVE dari WebUSB: simpan langsung jika hening,
// atau tunda tanpa jeda suara jika musik (terutama 96 kHz) sedang diputar
inline void syncAutoSaveSlot(uint8_t idx) {
  if (idx < 5) {
    g_sysCfg.activePresetIdx = idx;
    g_presets[idx].dap = g_activeDap;
  }
  s_dspDirty = true;
  // Setel timestamp mundur melampaui FLASH_SAVE_DELAY agar langsung disimpan begitu musik berhenti
  s_lastKnobChangeMs = millis() - FLASH_SAVE_DELAY;

  if (!g_shared.streamActive.load()) {
    saveAllToFlashNow();
  }
}

inline void deletePresetSlotNow(uint8_t idx) {
  if (idx >= 5) return;
  initSingleDefaultPreset(idx, g_presets[idx]);
  if (idx == g_sysCfg.activePresetIdx) {
    g_activeDap = g_presets[idx].dap;
    publishDapConfigToCore1(g_activeDap, g_shared.sampleRateHz.load());
  }
  saveAllToFlashNow();
}

inline void loadAllFromFlash() {
  EEPROM.begin(EEPROM_TOTAL_SIZE);
  FlashImage img = {};
  EEPROM.get(0, img);

  uint32_t expectedCrc = calcCrc32((const uint8_t*)&img, offsetof(FlashImage, crc32));
  if (img.magic == FLASH_MAGIC_CODE && img.version == FLASH_STRUCT_VER && img.crc32 == expectedCrc) {
    g_sysCfg = img.sys;
    if (g_sysCfg.activePresetIdx >= 5) g_sysCfg.activePresetIdx = 0;
    if (g_sysCfg.brightnessPct < 10 || g_sysCfg.brightnessPct > 100) g_sysCfg.brightnessPct = 80;
    if (g_sysCfg.vuSensitivityPct < 50 || g_sysCfg.vuSensitivityPct > 400) g_sysCfg.vuSensitivityPct = 100;
    if (g_sysCfg.bootLogoMs > 5000) g_sysCfg.bootLogoMs = BOOT_SPLASH_MS;
    for (int i = 0; i < 5; i++) {
      g_presets[i] = img.presets[i];
      g_presets[i].name[9] = '\0';
    }
    g_activeDap = g_presets[g_sysCfg.activePresetIdx].dap;
  } else {
    initDefaultPresets(g_sysCfg, g_presets);
    g_activeDap = g_presets[0].dap;
    saveAllToFlashNow();
  }

  publishDapConfigToCore1(g_activeDap, g_shared.sampleRateHz.load());
}

inline void processFlashAutoSave() {
  if (!s_dspDirty && !s_uiDirty) return;
  if ((millis() - s_lastKnobChangeMs) < FLASH_SAVE_DELAY) return;

  // Jangan pernah melakukan penghapusan/penulisan Flash saat USB Audio sedang aktif
  // agar eksekusi XIP Flash tidak menyebabkan putus-putus pada aliran 96 kHz
  if (g_shared.streamActive.load()) {
    return;
  }

  saveAllToFlashNow();
}
