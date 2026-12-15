// src/usb_audio_hid.h
#pragma once
#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <atomic>
#include <math.h>
#include "config.h"

// Kapasitas 4096 frame (~42.7 ms pada 96 kHz, ~85.3 ms pada 48 kHz) di SRAM RP2040
#define AUDIO_RING_FRAMES 4096
#define AUDIO_RING_MASK   (AUDIO_RING_FRAMES - 1)

struct StereoSample24 {
  int32_t l;
  int32_t r;
};

// Lock-Free Single-Producer (Core 0) / Single-Consumer (Core 1) Ring Buffer
// Menggunakan flushTargetIdx agar perintah clear() hanya membuang sampel lama
// tanpa menghapus paket awal dari lagu atau sample rate baru yang masuk setelahnya.
struct AudioRingBuffer {
  StereoSample24 buf[AUDIO_RING_FRAMES];
  std::atomic<uint32_t> writeIdx{0};
  std::atomic<uint32_t> readIdx{0};
  std::atomic<uint32_t> flushTargetIdx{0};
  std::atomic<bool>     flushPending{false};

  inline uint32_t __not_in_flash_func(available)() const {
    uint32_t w = writeIdx.load();
    uint32_t r = readIdx.load();
    if (flushPending.load()) {
      uint32_t target = flushTargetIdx.load();
      if ((int32_t)(target - r) > 0) {
        r = target;
      }
    }
    return (w - r);
  }

  inline void __not_in_flash_func(clear)() {
    uint32_t w = writeIdx.load();
    uint32_t r = readIdx.load();
    if (w != r) {
      flushTargetIdx.store(w);
      flushPending.store(true);
    }
  }

  inline uint32_t __not_in_flash_func(freeSpace)() const {
    uint32_t avail = available();
    if (avail >= (AUDIO_RING_FRAMES - 1)) return 0;
    return (AUDIO_RING_FRAMES - 1) - avail;
  }

  inline bool __not_in_flash_func(push)(int32_t l, int32_t r) {
    uint32_t w    = writeIdx.load();
    uint32_t rIdx = readIdx.load();
    if (flushPending.load()) {
      uint32_t target = flushTargetIdx.load();
      if ((int32_t)(target - rIdx) > 0) {
        rIdx = target;
      }
    }
    if ((w - rIdx) >= (AUDIO_RING_FRAMES - 1)) {
      return false;
    }
    buf[w & AUDIO_RING_MASK].l = l;
    buf[w & AUDIO_RING_MASK].r = r;
    writeIdx.store(w + 1);
    return true;
  }

  inline bool __not_in_flash_func(pop)(StereoSample24& out) {
    uint32_t r = readIdx.load();
    if (flushPending.load()) {
      uint32_t target = flushTargetIdx.load();
      if ((int32_t)(target - r) > 0) {
        r = target;
        readIdx.store(r);
      }
      flushPending.store(false);
    }
    uint32_t w = writeIdx.load();
    if (r == w) {
      return false;
    }
    out = buf[r & AUDIO_RING_MASK];
    readIdx.store(r + 1);
    return true;
  }
};

extern AudioRingBuffer g_audioRing;

// ============================================================================
// DESKRIPTOR UAC2 (STEREO L+R, 24-BIT / 3-BYTE, 44.1k / 48k / 96k)
// ============================================================================
#define UAC2_ENTITY_INPUT_TERMINAL   0x01
#define UAC2_ENTITY_FEATURE_UNIT     0x02
#define UAC2_ENTITY_OUTPUT_TERMINAL  0x03
#define UAC2_ENTITY_CLOCK            0x04

#define UAC2_EP_OUT_MAX_PKT          CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX

static_assert((CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX % 6) == 0,
  "CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX harus kelipatan 6 byte (stereo 24-bit)");

#if defined(TUD_AUDIO20_DESC_IAD_LEN) && !defined(TUD_AUDIO_DESC_IAD_LEN)
  #define TUD_AUDIO_DESC_IAD_LEN TUD_AUDIO20_DESC_IAD_LEN
  #define TUD_AUDIO_DESC_IAD TUD_AUDIO20_DESC_IAD
  #define TUD_AUDIO_DESC_STD_AC_LEN TUD_AUDIO20_DESC_STD_AC_LEN
  #define TUD_AUDIO_DESC_STD_AC TUD_AUDIO20_DESC_STD_AC
  #define TUD_AUDIO_DESC_CS_AC_LEN TUD_AUDIO20_DESC_CS_AC_LEN
  #define TUD_AUDIO_DESC_CS_AC TUD_AUDIO20_DESC_CS_AC
  #define TUD_AUDIO_DESC_CLK_SRC_LEN TUD_AUDIO20_DESC_CLK_SRC_LEN
  #define TUD_AUDIO_DESC_CLK_SRC TUD_AUDIO20_DESC_CLK_SRC
  #define TUD_AUDIO_DESC_INPUT_TERM_LEN TUD_AUDIO20_DESC_INPUT_TERM_LEN
  #define TUD_AUDIO_DESC_INPUT_TERM TUD_AUDIO20_DESC_INPUT_TERM
  #define TUD_AUDIO_DESC_OUTPUT_TERM_LEN TUD_AUDIO20_DESC_OUTPUT_TERM_LEN
  #define TUD_AUDIO_DESC_OUTPUT_TERM TUD_AUDIO20_DESC_OUTPUT_TERM
  #define TUD_AUDIO_DESC_CS_AS_INT_LEN TUD_AUDIO20_DESC_CS_AS_INT_LEN
  #define TUD_AUDIO_DESC_CS_AS_INT TUD_AUDIO20_DESC_CS_AS_INT
  #define TUD_AUDIO_DESC_TYPE_I_FORMAT_LEN TUD_AUDIO20_DESC_TYPE_I_FORMAT_LEN
  #define TUD_AUDIO_DESC_TYPE_I_FORMAT TUD_AUDIO20_DESC_TYPE_I_FORMAT
  #define TUD_AUDIO_DESC_STD_AS_ISO_EP_LEN TUD_AUDIO20_DESC_STD_AS_ISO_EP_LEN
  #define TUD_AUDIO_DESC_STD_AS_ISO_EP TUD_AUDIO20_DESC_STD_AS_ISO_EP
  #define TUD_AUDIO_DESC_CS_AS_ISO_EP_LEN TUD_AUDIO20_DESC_CS_AS_ISO_EP_LEN
  #define TUD_AUDIO_DESC_CS_AS_ISO_EP TUD_AUDIO20_DESC_CS_AS_ISO_EP
  #define TUD_AUDIO_DESC_STD_AS_INT_LEN TUD_AUDIO20_DESC_STD_AS_LEN
  #define TUD_AUDIO_DESC_STD_AS_INT TUD_AUDIO20_DESC_STD_AS_INT
  #define TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL_LEN TUD_AUDIO20_DESC_FEATURE_UNIT_LEN(2)
  #define TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL(_unitid, _srcid, _c0, _c1, _c2, _stridx) \
          TUD_AUDIO20_DESC_FEATURE_UNIT(_unitid, _srcid, _stridx, _c0, _c1, _c2)
  #define AUDIO_CLOCK_SOURCE_ATT_INT_PRO_CLK AUDIO20_CLOCK_SOURCE_ATT_INT_PRO_CLK
  #define AUDIO_CLOCK_SOURCE_CTRL_CLK_FRQ_POS AUDIO20_CLOCK_SOURCE_CTRL_CLK_FRQ_POS
  #define AUDIO_CS_AS_INTERFACE_CTRL_LATENCY_POS AUDIO20_CS_AS_INTERFACE_CTRL_LATENCY_POS
  #define AUDIO_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK AUDIO20_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK
  #define AUDIO_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC AUDIO20_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC
  #define AUDIO_CS_CTRL_CLK_VALID AUDIO20_CS_CTRL_CLK_VALID
  #define AUDIO_CS_CTRL_SAM_FREQ AUDIO20_CS_CTRL_SAM_FREQ
  #define AUDIO_CS_REQ_CUR AUDIO20_CS_REQ_CUR
  #define AUDIO_CS_REQ_RANGE AUDIO20_CS_REQ_RANGE
  #define AUDIO_CTRL_NONE AUDIO20_CTRL_NONE
  #define AUDIO_CTRL_R AUDIO20_CTRL_R
  #define AUDIO_CTRL_RW AUDIO20_CTRL_RW
  #define AUDIO_DATA_FORMAT_TYPE_I_PCM AUDIO20_DATA_FORMAT_TYPE_I_PCM
  #define AUDIO_FEATURE_UNIT_CTRL_MUTE_POS AUDIO20_FEATURE_UNIT_CTRL_MUTE_POS
  #define AUDIO_FEATURE_UNIT_CTRL_VOLUME_POS AUDIO20_FEATURE_UNIT_CTRL_VOLUME_POS
  #define AUDIO_FORMAT_TYPE_I AUDIO20_FORMAT_TYPE_I
  #define AUDIO_FUNC_DESKTOP_SPEAKER AUDIO20_FUNC_DESKTOP_SPEAKER
  #define AUDIO_FU_CTRL_MUTE AUDIO20_FU_CTRL_MUTE
  #define AUDIO_FU_CTRL_VOLUME AUDIO20_FU_CTRL_VOLUME
  #define AUDIO_IN_TERM_CTRL_CONNECTOR_POS AUDIO20_IN_TERM_CTRL_CONNECTOR_POS
  #define audio_control_cur_1_t audio20_control_cur_1_t
  #define audio_control_cur_2_t audio20_control_cur_2_t
  #define audio_control_cur_4_t audio20_control_cur_4_t
  #define audio_control_range_2_n_t audio20_control_range_2_n_t
  #define audio_control_range_4_n_t audio20_control_range_4_n_t
#endif

struct __attribute__((packed)) knight_audio_ctrl_req_t {
  uint8_t  bmRequestType;
  uint8_t  bRequest;
  uint8_t  bChannelNumber;
  uint8_t  bControlSelector;
  uint8_t  bInterface;
  uint8_t  bEntityID;
  uint16_t wLength;
};

static_assert(sizeof(knight_audio_ctrl_req_t) == sizeof(tusb_control_request_t),
  "Ukuran knight_audio_ctrl_req_t harus sama dengan tusb_control_request_t (8 byte)");

#define UAC2_STEREO_CHANNEL_CFG 0x00000003UL

#define UAC2_FUNC_DESC_LEN ( TUD_AUDIO_DESC_IAD_LEN \
  + TUD_AUDIO_DESC_STD_AC_LEN \
  + TUD_AUDIO_DESC_CS_AC_LEN \
  + TUD_AUDIO_DESC_CLK_SRC_LEN \
  + TUD_AUDIO_DESC_INPUT_TERM_LEN \
  + TUD_AUDIO_DESC_OUTPUT_TERM_LEN \
  + TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL_LEN \
  + TUD_AUDIO_DESC_STD_AS_INT_LEN \
  + TUD_AUDIO_DESC_STD_AS_INT_LEN \
  + TUD_AUDIO_DESC_CS_AS_INT_LEN \
  + TUD_AUDIO_DESC_TYPE_I_FORMAT_LEN \
  + TUD_AUDIO_DESC_STD_AS_ISO_EP_LEN \
  + TUD_AUDIO_DESC_CS_AS_ISO_EP_LEN )

static_assert(UAC2_FUNC_DESC_LEN == CFG_TUD_AUDIO_FUNC_1_DESC_LEN,
  "CFG_TUD_AUDIO_FUNC_1_DESC_LEN di platformio.ini harus sama dengan UAC2_FUNC_DESC_LEN (136)");

static inline int32_t __not_in_flash_func(unpackS24LE)(const uint8_t* p) {
  int32_t val = (int32_t)(((uint32_t)p[0] << 8) |
                          ((uint32_t)p[1] << 16) |
                          ((uint32_t)p[2] << 24));
  return val >> 8;
}

class Adafruit_USBD_UAC2 : public Adafruit_USBD_Interface {
public:
  virtual uint16_t getInterfaceDescriptor(uint8_t itfnum_deprecated, uint8_t* buf, uint16_t bufsize) override {
    (void)itfnum_deprecated;

    if (buf == nullptr) return UAC2_FUNC_DESC_LEN;
    if (bufsize < UAC2_FUNC_DESC_LEN) return 0;

    uint8_t itfnum = TinyUSBDevice.allocInterface(2);
    uint8_t epout  = TinyUSBDevice.allocEndpoint(TUSB_DIR_OUT);
    uint8_t strIdx = TinyUSBDevice.addStringDescriptor("KNIGHT UAC2 24B/96K");

    // Feature Unit: Master Channel (ch 0) memegang Mute & Volume tunggal
    // agar Android Audio HAL / ALSA langsung mengikat tombol volume fisik ke DAC
    const uint8_t desc[UAC2_FUNC_DESC_LEN] = {
      TUD_AUDIO_DESC_IAD(itfnum, 0x02, 0x00),
      TUD_AUDIO_DESC_STD_AC(itfnum, 0x00, strIdx),
      TUD_AUDIO_DESC_CS_AC(0x0200, AUDIO_FUNC_DESKTOP_SPEAKER,
        TUD_AUDIO_DESC_CLK_SRC_LEN + TUD_AUDIO_DESC_INPUT_TERM_LEN +
        TUD_AUDIO_DESC_OUTPUT_TERM_LEN + TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL_LEN,
        AUDIO_CS_AS_INTERFACE_CTRL_LATENCY_POS),
      TUD_AUDIO_DESC_CLK_SRC(UAC2_ENTITY_CLOCK, AUDIO_CLOCK_SOURCE_ATT_INT_PRO_CLK,
        ((AUDIO_CTRL_RW << AUDIO_CLOCK_SOURCE_CTRL_CLK_FRQ_POS) | (AUDIO_CTRL_R << 2)),
        UAC2_ENTITY_INPUT_TERMINAL, 0x00),
      TUD_AUDIO_DESC_INPUT_TERM(UAC2_ENTITY_INPUT_TERMINAL, AUDIO_TERM_TYPE_USB_STREAMING,
        0x00, UAC2_ENTITY_CLOCK, 0x02,
        UAC2_STEREO_CHANNEL_CFG, 0x00,
        0 * (AUDIO_CTRL_R << AUDIO_IN_TERM_CTRL_CONNECTOR_POS), 0x00),
      TUD_AUDIO_DESC_OUTPUT_TERM(UAC2_ENTITY_OUTPUT_TERMINAL, AUDIO_TERM_TYPE_OUT_HEADPHONES,
        UAC2_ENTITY_INPUT_TERMINAL, UAC2_ENTITY_FEATURE_UNIT,
        UAC2_ENTITY_CLOCK, 0x0000, 0x00),
      TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL(UAC2_ENTITY_FEATURE_UNIT, UAC2_ENTITY_INPUT_TERMINAL,
        (AUDIO_CTRL_RW << AUDIO_FEATURE_UNIT_CTRL_MUTE_POS) | (AUDIO_CTRL_RW << AUDIO_FEATURE_UNIT_CTRL_VOLUME_POS),
        AUDIO_CTRL_NONE,
        AUDIO_CTRL_NONE,
        0x00),
      TUD_AUDIO_DESC_STD_AS_INT((uint8_t)(itfnum + 1), 0x00, 0x00, 0x00),
      TUD_AUDIO_DESC_STD_AS_INT((uint8_t)(itfnum + 1), 0x01, 0x01, 0x00),
      TUD_AUDIO_DESC_CS_AS_INT(UAC2_ENTITY_INPUT_TERMINAL, AUDIO_CTRL_NONE,
        AUDIO_FORMAT_TYPE_I, AUDIO_DATA_FORMAT_TYPE_I_PCM,
        0x02, UAC2_STEREO_CHANNEL_CFG, 0x00),
      TUD_AUDIO_DESC_TYPE_I_FORMAT(3, 24),
      TUD_AUDIO_DESC_STD_AS_ISO_EP(epout,
        (uint8_t)((uint8_t)TUSB_XFER_ISOCHRONOUS | (uint8_t)TUSB_ISO_EP_ATT_ADAPTIVE | (uint8_t)TUSB_ISO_EP_ATT_DATA),
        UAC2_EP_OUT_MAX_PKT, 0x01),
      TUD_AUDIO_DESC_CS_AS_ISO_EP(AUDIO_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK, AUDIO_CTRL_NONE,
        AUDIO_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC, 0x0001)
    };

    memcpy(buf, desc, UAC2_FUNC_DESC_LEN);
    return UAC2_FUNC_DESC_LEN;
  }
};

using Adafruit_USBD_UAC1 = Adafruit_USBD_UAC2;

extern Adafruit_USBD_UAC1   g_usbAudio;
extern Adafruit_USBD_WebUSB g_usbWeb;

inline void initUsbComposite() {
  TinyUSBDevice.setManufacturerDescriptor(USB_MANUFACTURER);
  TinyUSBDevice.setProductDescriptor(USB_PRODUCT_NAME);
  TinyUSBDevice.setID(USB_VID_DEFAULT, USB_PID_DEFAULT);

  TinyUSBDevice.addInterface(g_usbAudio);
  g_usbWeb.setStringDescriptor("KNIGHT WEBUSB CTRL");
  g_usbWeb.begin();

  if (!TinyUSBDevice.isInitialized()) {
    TinyUSBDevice.begin(0);
  }

  TinyUSBDevice.detach();
  delay(300);
  TinyUSBDevice.attach();
}

// ============================================================================
// SISI USB (CORE 0): SAMPLE RATE, MUTE/VOLUME HOST, PENERIMAAN AUDIO
// ============================================================================
static const uint32_t UAC2_RATES[3] = { 44100, 48000, 96000 };
#define UAC2_N_RATES 3

// Rentang UAC2 standar Android/ALSA: -96.0 dB .. 0.0 dB, resolusi 1.0 dB (256 = 1 dB)
#define UAC2_VOL_MIN   (-96 * 256)
#define UAC2_VOL_MAX   (0)
#define UAC2_VOL_RES   (256)

static int16_t  s_vol[3]  = { 0, 0, 0 };
static int8_t   s_mute[3] = { 0, 0, 0 };
static uint32_t s_gainQ16 = 65536;

static inline void uac2UpdateGainAndOverlay() {
  int16_t v = s_vol[0];
  if (v >= UAC2_VOL_MAX) {
    s_gainQ16 = 65536;
  } else if (v <= UAC2_VOL_MIN) {
    s_gainQ16 = 0;
  } else {
    float db  = (float)v / 256.0f;
    float lin = powf(10.0f, db / 20.0f);
    s_gainQ16 = (uint32_t)(lin * 65536.0f);
  }

  int32_t vol01dB = ((int32_t)v * 10) / 256;
  if (vol01dB < -960) vol01dB = -960;
  if (vol01dB > 0)    vol01dB = 0;

  int32_t pct = 0;
  if (s_mute[0] == 0 && v > UAC2_VOL_MIN) {
    if (v >= UAC2_VOL_MAX) {
      pct = 100;
    } else {
      float db = (float)v / 256.0f;
      pct = (int32_t)lroundf(100.0f * powf(10.0f, db / 60.0f));
      if (pct < 1)   pct = 1;
      if (pct > 100) pct = 100;
    }
  }

  g_shared.hostVol01dB.store(vol01dB);
  g_shared.hostVolPct.store((uint8_t)pct);
  g_shared.volEventSeq.fetch_add(1U);
}

static uint8_t s_rxScratch[CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX];

// Hanya dipanggil dari konteks Task Core 0 (tidak pernah di ISR)
// Menguras FIFO TinyUSB hingga 64 paket per siklus agar aliran 96 kHz tetap lancar
inline void uac2DrainRxTask() {
  // Pengaman re-entrancy: callback USB bisa memotong pemanggilan dari loop()
  static volatile bool busy = false;
  if (busy) return;
  busy = true;

  uint16_t avail;
  uint8_t guard = 64;
  while (guard-- && (avail = tud_audio_available()) >= 6) {
    uint32_t space = g_audioRing.freeSpace();
    if (space < 16U) break;

    uint16_t want = avail;
    if (want > sizeof(s_rxScratch)) want = sizeof(s_rxScratch);
    uint32_t maxBytesBySpace = space * 6U;
    if ((uint32_t)want > maxBytesBySpace) want = (uint16_t)maxBytesBySpace;
    want = (uint16_t)((want / 6U) * 6U);
    if (want == 0) break;

    uint16_t rd = tud_audio_read(s_rxScratch, want);
    if (rd < 6) break;
    uint16_t frames = rd / 6U;
    const uint32_t gain = s_gainQ16;
    for (uint16_t i = 0; i < frames; i++) {
      const uint8_t* p = &s_rxScratch[i * 6U];
      int32_t l = unpackS24LE(p);
      int32_t r = unpackS24LE(p + 3);
      if (gain != 65536U) {
        l = (int32_t)(((int64_t)l * gain) >> 16);
        r = (int32_t)(((int64_t)r * gain) >> 16);
      }
      g_audioRing.push(l, r);
    }
  }
  busy = false;
}

extern "C" {

bool tud_audio_rx_done_post_read_cb(uint8_t rhport, uint16_t n_bytes_received,
                                    uint8_t func_id, uint8_t ep_out, uint8_t cur_alt_setting) {
  (void)rhport; (void)n_bytes_received; (void)func_id; (void)ep_out;
  if (cur_alt_setting == 0) return true;
  uac2DrainRxTask();
  return true;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  (void)rhport;
  uint8_t alt = tu_u16_low(tu_le16toh(p_request->wValue));
  if (alt != 0) {
    g_audioRing.clear();
    g_shared.streamActive.store(true);
  } else {
    g_shared.streamActive.store(false);
    g_audioRing.clear();
  }
  return true;
}

bool tud_audio_set_itf_close_EP_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  (void)rhport; (void)p_request;
  g_shared.streamActive.store(false);
  return true;
}

static bool uac2ClockGet(uint8_t rhport, knight_audio_ctrl_req_t const* req) {
  if (req->bControlSelector == AUDIO_CS_CTRL_SAM_FREQ) {
    if (req->bRequest == AUDIO_CS_REQ_CUR) {
      audio_control_cur_4_t cur = { (int32_t)tu_htole32(g_shared.sampleRateHz.load()) };
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &cur, sizeof(cur));
    } else if (req->bRequest == AUDIO_CS_REQ_RANGE) {
      audio_control_range_4_n_t(UAC2_N_RATES) range;
      range.wNumSubRanges = tu_htole16(UAC2_N_RATES);
      for (uint8_t i = 0; i < UAC2_N_RATES; i++) {
        range.subrange[i].bMin = (int32_t)tu_htole32(UAC2_RATES[i]);
        range.subrange[i].bMax = (int32_t)tu_htole32(UAC2_RATES[i]);
        range.subrange[i].bRes = 0;
      }
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &range, sizeof(range));
    }
  } else if (req->bControlSelector == AUDIO_CS_CTRL_CLK_VALID && req->bRequest == AUDIO_CS_REQ_CUR) {
    audio_control_cur_1_t valid = { 1 };
    return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &valid, sizeof(valid));
  }
  return false;
}

static bool uac2ClockSet(knight_audio_ctrl_req_t const* req, uint8_t const* buf) {
  if (req->bRequest != AUDIO_CS_REQ_CUR) return false;
  if (req->bControlSelector != AUDIO_CS_CTRL_SAM_FREQ) return false;
  if (req->wLength != sizeof(audio_control_cur_4_t)) return false;

  uint32_t sr = (uint32_t)tu_le32toh((uint32_t)((audio_control_cur_4_t const*)buf)->bCur);
  for (uint8_t i = 0; i < UAC2_N_RATES; i++) {
    if (sr == UAC2_RATES[i]) {
      g_shared.sampleRateHz.store(sr);
      g_shared.recalcDspReq.store(true);
      g_audioRing.clear();
      return true;
    }
  }
  return false;
}

static bool uac2FuGet(uint8_t rhport, knight_audio_ctrl_req_t const* req) {
  uint8_t ch = req->bChannelNumber;
  if (ch > 2) return false;

  if (req->bControlSelector == AUDIO_FU_CTRL_MUTE && req->bRequest == AUDIO_CS_REQ_CUR) {
    audio_control_cur_1_t m = { s_mute[ch] };
    return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &m, sizeof(m));
  }
  if (req->bControlSelector == AUDIO_FU_CTRL_VOLUME) {
    if (req->bRequest == AUDIO_CS_REQ_RANGE) {
      audio_control_range_2_n_t(1) range = {
        tu_htole16(1),
        { { (int16_t)tu_htole16(UAC2_VOL_MIN), (int16_t)tu_htole16(UAC2_VOL_MAX), (uint16_t)tu_htole16(UAC2_VOL_RES) } }
      };
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &range, sizeof(range));
    } else if (req->bRequest == AUDIO_CS_REQ_CUR) {
      audio_control_cur_2_t v = { (int16_t)tu_htole16(s_vol[ch]) };
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &v, sizeof(v));
    }
  }
  return false;
}

static bool uac2FuSet(knight_audio_ctrl_req_t const* req, uint8_t const* buf) {
  if (req->bRequest != AUDIO_CS_REQ_CUR) return false;
  uint8_t ch = req->bChannelNumber;
  if (ch > 2) return false;

  if (req->bControlSelector == AUDIO_FU_CTRL_MUTE) {
    if (req->wLength != sizeof(audio_control_cur_1_t)) return false;
    s_mute[ch] = ((audio_control_cur_1_t const*)buf)->bCur;
    if (ch == 0) {
      s_mute[1] = s_mute[2] = s_mute[0];
    } else {
      s_mute[0] = (s_mute[1] && s_mute[2]) ? 1 : 0;
    }
    g_shared.hostMuted.store(s_mute[0] != 0);
    uac2UpdateGainAndOverlay();
    return true;
  }
  if (req->bControlSelector == AUDIO_FU_CTRL_VOLUME) {
    if (req->wLength != sizeof(audio_control_cur_2_t)) return false;
    int16_t v = (int16_t)tu_le16toh((uint16_t)((audio_control_cur_2_t const*)buf)->bCur);
    s_vol[ch] = v;
    if (ch == 0) {
      s_vol[1] = s_vol[2] = v;
    } else {
      s_vol[0] = (int16_t)(((int32_t)s_vol[1] + (int32_t)s_vol[2]) / 2);
    }
    uac2UpdateGainAndOverlay();
    return true;
  }
  return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  knight_audio_ctrl_req_t const* req = (knight_audio_ctrl_req_t const*)p_request;
  if (req->bEntityID == UAC2_ENTITY_CLOCK)        return uac2ClockGet(rhport, req);
  if (req->bEntityID == UAC2_ENTITY_FEATURE_UNIT) return uac2FuGet(rhport, req);
  return false;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const* p_request, uint8_t* buf) {
  (void)rhport;
  knight_audio_ctrl_req_t const* req = (knight_audio_ctrl_req_t const*)p_request;
  if (req->bEntityID == UAC2_ENTITY_CLOCK)        return uac2ClockSet(req, buf);
  if (req->bEntityID == UAC2_ENTITY_FEATURE_UNIT) return uac2FuSet(req, buf);
  return false;
}

} // extern "C"
