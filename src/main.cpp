/*
 * RaceLink USB Gateway v4
 * - TX nur aus IDLE, RX-Fenster mit Timeout
 * - Streaming (max 16 Pakete * 8 Bytes = 128 Bytes) mit Post-TX-RX-Fenster
 * - OLED jetzt über U8g2, "Bold" = Doppelt zeichnen
 */

#include <Arduino.h>
#include "racelink_proto.h"
#include "racelink_version.h"
#include "racelink_transport_core.h"
#include "rf_config_nvs.h"
#include "heltec_v4_fem.h"

static RaceLinkTransport::Core rl{};
static RaceLinkTransport::Callbacks cb{};

#include <SPI.h>
#include <Wire.h>
//#include <RadioLib.h>     // SX1262
#include <U8g2lib.h>

/************ LoRa PHY ************/
#define RACELINK_FREQ_HZ             867700000UL //868000000UL
#define RACELINK_TX_POWER             14           // dBm
#define RACELINK_BW_KHZ                 125.0        // 0 => 125 kHz -> 125.0 in RadioLib
#define RACELINK_SF                     7            // SF7
#define RACELINK_CR_DEN                 5            // 4/5 -> 5
#define RACELINK_PREAMBLE               8
#define RACELINK_SYNCWORD               0x12

/************ USB Link ************/
#define BAUDRATE        921600

/************ RX Wait times ************/
#define RX_WINDOW_BROADCAST_MS  2000
#define RX_WINDOW_UNICAST_MS    1000

/************ Button Pin ************/
#define BUTTON_PIN      0   // User-Button (GPIO0)

/************ Button Handling (Short/Long) ************/
volatile bool btnFallingFlag = false;
unsigned long pressStartMs = 0;
bool longHandled = false;

void IRAM_ATTR isr_button() { btnFallingFlag = true; }

/************ Pins (aus platformio.ini via -D ...) ************/
#ifndef PIN_VEXT
  #error "Define PIN_VEXT in platformio.ini build_flags"
#endif
#ifndef RACELINK_CS
  #error "Define RACELINK_CS in platformio.ini build_flags"
#endif
#ifndef RACELINK_DIO1
  #error "Define RACELINK_DIO1 in platformio.ini build_flags"
#endif
#ifndef RACELINK_BUSY
  #error "Define RACELINK_BUSY in platformio.ini build_flags"
#endif
#ifndef RACELINK_RST
  #error "Define RACELINK_RST in platformio.ini build_flags"
#endif
#ifndef RACELINK_SCK
  #error "Define RACELINK_SCK in platformio.ini build_flags"
#endif
#ifndef RACELINK_MISO
  #error "Define RACELINK_MISO in platformio.ini build_flags"
#endif
#ifndef RACELINK_MOSI
  #error "Define RACELINK_MOSI in platformio.ini build_flags"
#endif
#ifndef OLED_SDA
  #error "Define OLED_SDA in platformio.ini build_flags"
#endif
#ifndef OLED_SCL
  #error "Define OLED_SCL in platformio.ini build_flags"
#endif
#ifndef OLED_RST
  #error "Define OLED_RST in platformio.ini build_flags"
#endif

/************ USB framing for Host <-> Device (gc_transport.py) ************/
// Frame: [0x00][LEN][TYPE][DATA...]; LEN = len(TYPE+DATA)
// Device->Host RaceLink transport forward: TYPE = Header7.type (N2M), DATA = [Header7][Body][RSSI(LE16)][SNR(i8)]
// Device->Host Events: see racelink_proto.h ("Gateway USB events + commands"):
//   EV_ERROR (0xF0), EV_STATE_CHANGED (0xF1), EV_TX_DONE (0xF3),
//   EV_TX_REJECTED (0xF4), EV_STATE_REPORT (0xF5).
// Host->Device commands: GW_CMD_IDENTIFY (0x01), GW_CMD_STATE_REQUEST (0x7F).

static inline void usb_send_frame(uint8_t type, const uint8_t* data, uint8_t len) {
  // Coalesce the 4 logical writes (SOF, LEN, TYPE, DATA) into a single
  // Serial.write call. Pre-coalesce each logical write was a separate
  // call; on USB-CDC the host's bridge chip (CP210x / FTDI) sees them as
  // distinct USB transactions and may stall up to its latency_timer
  // (default 16 ms) waiting for "more data" before flushing each one.
  // Single-buffer write keeps the whole frame in one USB packet so the
  // host receives it in one read syscall — saves ~2-5 ms per event on
  // the device → host path. Combined with the host-side
  // set_low_latency_mode(True) and chunked _reader read this brings the
  // per-packet wall-clock overhead from ~25 ms to <10 ms.
  //
  // Frame size is bounded: max event body in this gateway is ~32 bytes
  // (a forwarded N2M packet with RSSI/SNR), so a 36-byte stack buffer is
  // generous. The original per-byte writes had no size cap, but the
  // current callers all stay well under this limit.
  uint8_t buf[36];
  if (len > sizeof(buf) - 3) {
    // Defensive fallback for an oversized event (shouldn't happen with
    // current callers): preserve the legacy per-write behaviour so the
    // frame still goes out, just with the latency hit.
    Serial.write((uint8_t)0x00);
    Serial.write((uint8_t)(1 + len));
    Serial.write(type);
    if (len) Serial.write(data, len);
    return;
  }
  buf[0] = 0x00;            // SOF
  buf[1] = (uint8_t)(1 + len); // LEN = TYPE + DATA bytes
  buf[2] = type;
  if (len) memcpy(&buf[3], data, len);
  Serial.write(buf, (size_t)(3 + len));
}

static inline void usb_send_event_u8(uint8_t evType, uint8_t v) {
  uint8_t d[1] = { v };
  usb_send_frame(evType, d, 1);
}
static inline void usb_send_event_u16(uint8_t evType, uint16_t v) {
  uint8_t d[2] = { (uint8_t)(v & 0xFF), (uint8_t)((v >> 8) & 0xFF) };
  usb_send_frame(evType, d, 2);
}
static inline void usb_send_event_buf(uint8_t evType, const uint8_t* data, uint8_t len) {
  usb_send_frame(evType, data, len);
}

// -------------------- Gateway state machine (Batch B, 2026-04-28) --------------------
// The gateway is the single source of truth for its own state. setGatewayState()
// emits one EV_STATE_CHANGED on every transition (deduplicates idempotent sets
// so we don't spam the host on every continuous-RX re-entry that didn't actually
// change the state byte). The host mirrors this 1:1 — no derived state machine.
// EV_STATE_CHANGED body shape:
//   * 1 byte  (state_byte) for IDLE / TX / RX / ERROR.
//   * 3 bytes (state_byte, min_ms_LE16) for RX_WINDOW.

static uint8_t  gw_currentState   = 0xFF; // sentinel "uninitialised" so the first set always emits
static uint16_t gw_currentMetaU16 = 0;

static inline void emit_state_event(uint8_t evType, uint8_t state_byte, uint16_t meta_u16, bool has_meta) {
  if (has_meta) {
    uint8_t d[3] = { state_byte, (uint8_t)(meta_u16 & 0xFF), (uint8_t)((meta_u16 >> 8) & 0xFF) };
    usb_send_event_buf(evType, d, 3);
  } else {
    uint8_t d[1] = { state_byte };
    usb_send_event_buf(evType, d, 1);
  }
}

static inline void setGatewayState(uint8_t state_byte, uint16_t meta_u16 = 0, bool has_meta = false) {
  if (state_byte == gw_currentState && meta_u16 == gw_currentMetaU16) {
    return; // no-op; the host already has this exact state
  }
  gw_currentState   = state_byte;
  gw_currentMetaU16 = meta_u16;
  emit_state_event(RaceLinkProto::EV_STATE_CHANGED, state_byte, meta_u16, has_meta);
}

static inline void emit_state_report() {
  // Reply to GW_CMD_STATE_REQUEST. Always emit even if state hasn't changed —
  // this is a query-response, not a transition notification. The host asks after
  // every connect, so it also learns the version here, see EV_STATE_REPORT.
  const uint16_t min_ms = (gw_currentState == RaceLinkProto::GW_STATE_RX_WINDOW) ? gw_currentMetaU16 : 0;
  const uint8_t d[6] = { gw_currentState, (uint8_t)(min_ms & 0xFF), (uint8_t)(min_ms >> 8),
                         RACELINK_VERSION_MAJOR, RACELINK_VERSION_MINOR, RACELINK_VERSION_PATCH };
  usb_send_event_buf(RaceLinkProto::EV_STATE_REPORT, d, sizeof(d));
}

// Currently active LoRa PHY configuration. Initialised in setup() from
// NVS (with compile-time defaults as fallback) and consumed by
// transport_init(). Updated in place by the GW_CMD_SET_RF_CONFIG handler
// so a subsequent GW_CMD_GET_RF_CONFIG read-back reflects reality.
static RaceLinkProto::P_RfConfig g_activeRfConfig{};

// The amplifier behind the radio, on the Heltec V4 only. tx_power_dbm is the
// power at the antenna, the radio chip gets less (phyFromRfConfig).
static HeltecV4Fem::Chip g_fem = HeltecV4Fem::Chip::None;

// Compile-time defaults expressed in the wire-format P_RfConfig layout.
// Used as the first-boot seed (so a fresh device persists a valid slot
// before its first SET_RF_CONFIG) and as the boot-loop recovery target
// after BOOT_COUNTER_MAX strikes.
static inline RaceLinkProto::P_RfConfig getCompileDefaultRfConfig() {
  RaceLinkProto::P_RfConfig c{};
  c.freq_hz       = RACELINK_FREQ_HZ;
  c.bw_khz_x10    = (uint16_t)(RACELINK_BW_KHZ * 10.0f + 0.5f);
  c.sf            = RACELINK_SF;
  c.cr_den        = RACELINK_CR_DEN;
  c.sync_word     = RACELINK_SYNCWORD;
  c.tx_power_dbm  = (int8_t)RACELINK_TX_POWER;
  c.preamble      = RACELINK_PREAMBLE;
  return c;
}

// Emit EV_RF_CHANGED(reason, P_RfConfig) over USB-CDC. Sent by the SET
// and GET RF_CONFIG handlers; in persist mode the SET handler emits this
// BEFORE rebooting so the host receives the confirmation before the
// link blinks.
static inline void usb_send_rf_changed(RaceLinkProto::RfChangeReason reason,
                                       const RaceLinkProto::P_RfConfig& cfg) {
  uint8_t buf[1 + sizeof(cfg)];
  buf[0] = (uint8_t)reason;
  memcpy(&buf[1], &cfg, sizeof(cfg));
  usb_send_event_buf(RaceLinkProto::EV_RF_CHANGED, buf, sizeof(buf));
}

// NACK helper: emit EV_TX_REJECTED(type_full, reason) so the host can match
// the rejection to the offending send. Reason codes are defined in
// racelink_proto.h (TX_REJECT_TXPENDING / OVERSIZE / ZEROLEN / UNKNOWN).
static inline void usb_send_tx_rejected(uint8_t type_full, uint8_t reason) {
  uint8_t d[2] = { type_full, reason };
  usb_send_event_buf(RaceLinkProto::EV_TX_REJECTED, d, 2);
}

// scheduleSend wrapper: pre-checks the same rejection conditions the core
// uses (txPending, oversize, zerolen) and emits a typed NACK on rejection.
// Returns true iff the frame was accepted into the single-slot scheduler.
//
// Why jitterMaxMs defaults to 0 here (Batch B follow-up, 2026-04-28):
// The host's synchronous _send_m2n already serialises USB writes via
// _tx_lock — only one frame is ever in flight at a time. There is no
// burst-from-the-host scenario for which gateway-side pre-TX jitter
// would help; it just adds latency.
//
// scheduleSend's own ``jitterMaxMs=2500`` parameter default is a footgun
// for any caller that forgets to override it: when the gateway runs with
// LBT off (its intentional master-side default — see transport_init()),
// the call lands in randMs(50, 2500) and every host command waits a
// random 50-2500 ms before the radio actually transmits. Empirically a
// single small WLED preset send measured ~1097 ms wall-clock under that
// default — well past the host's 2 s deadlock guard for an unlucky draw.
//
// When LBT is on the same scheduleSend silently overwrites jitterMaxMs
// to 300 ms (transport_core.h line 318), which is why toggling LBT
// "fixes" the symptom — the cap is hidden inside the LBT branch and has
// nothing to do with CAD itself. Passing 0 here makes the wrapper opt
// out of jitter entirely, so observed latency reduces to airtime + USB
// regardless of the LBT setting.
static inline bool try_schedule_or_nack(RaceLinkTransport::Core& rl,
                                        const uint8_t* buf, uint8_t len,
                                        uint8_t type_full,
                                        uint16_t jitterMaxMs = 0) {
  if (len == 0) {
    usb_send_tx_rejected(type_full, RaceLinkProto::TX_REJECT_ZEROLEN);
    return false;
  }
  if (len > sizeof(rl.txBuf)) {
    usb_send_tx_rejected(type_full, RaceLinkProto::TX_REJECT_OVERSIZE);
    return false;
  }
  if (rl.txPending) {
    usb_send_tx_rejected(type_full, RaceLinkProto::TX_REJECT_TXPENDING);
    return false;
  }
  bool ok = RaceLinkTransport::scheduleSend(rl, buf, len, jitterMaxMs);
  if (!ok) {
    // Defence in depth: pre-checks passed but the core still refused. The
    // race window is narrow (no preemptive scheduling here) but the NACK
    // keeps the host's outcome registry honest under all conditions.
    usb_send_tx_rejected(type_full, RaceLinkProto::TX_REJECT_UNKNOWN);
  }
  return ok;
}

/************ OLED (U8g2) ************/
// Panel geometry is selected at compile time via the OLED_GEOMETRY_* build
// flag (see platformio.ini). Both supported gateway boards are SSD1306 over
// HW I2C and share the same pin map; they differ only in panel size:
//   * Heltec Wireless Stick V3 : 0.49" 64x32  (UNIVISION)
//   * Heltec WiFi LoRa 32 V4    : 0.96" 128x64 (NONAME)
// Full frame buffer (F) in both cases so the status/debug renderers can
// clear + redraw the whole panel. Default (no flag) = 64x32 to preserve the
// original Wireless Stick behaviour.
// u8g2 setup reference: https://github.com/olikraus/u8g2/wiki/u8g2setupcpp
#if defined(OLED_GEOMETRY_128X64)
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ OLED_RST);
#else
U8G2_SSD1306_64X32_1F_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ OLED_RST);
#endif

/************ MAC ************/
// racelink_transport_core.h enthält jetzt die MAC-bezogenen Elemente (rl.myMac6, rl.myLast3, rl.macReadOK)
/* uint8_t myMac6[6]  = {0};
uint8_t myLast3[3] = {0};
bool macReadOK = false;
 */
/************ Serial Handling (dein Parser) ************/
const byte maxBytes = 255;
byte receivedBytes[maxBytes];
byte numReceived = 0;
bool newSerialData = false;

// Robust serial frame receiver for framing: [0x00][LEN][TYPE][DATA...]
// LEN = number of bytes following LEN (TYPE + DATA)
const uint16_t FRAG_TIMEOUT_MS = 25;   // 10–30 ms sind praxisnah bei 921600 Baud

void recvSerialBytes() {
  static bool     recvInProgress = false;
  static uint8_t  ndx            = 0;     // how many bytes stored in receivedBytes (incl. LEN)
  static uint8_t  dataLen        = 0;     // LEN byte value (TYPE+DATA bytes expected)
  static uint32_t lastByteAtMs   = 0;

  // Timeout auch dann prüfen, wenn gerade keine Bytes anliegen:
  if (recvInProgress && !newSerialData) {
    uint32_t now = millis();
    if ((uint32_t)(now - lastByteAtMs) > FRAG_TIMEOUT_MS && Serial.available() == 0) {
      // Fragment verworfen (Timeout)
      recvInProgress = false;
      ndx = 0; dataLen = 0;
      // optionales Telemetrie-/Log-Event:
      // usb_send_event_u16(EV_ERROR, 3); // 3 = TIMEOUT
    }
  }

  while (Serial.available() > 0 && !newSerialData) {
    uint8_t rb = (uint8_t)Serial.read();
    lastByteAtMs = millis();

    // Noch kein Frame aktiv -> warte auf Header 0x00
    if (!recvInProgress) {
      if (rb == 0x00) {
        recvInProgress = true;
        ndx = 0;
        dataLen = 0;
      }
      continue;  // alles andere ignorieren bis zum nächsten 0x00
    }

    // Wir sind in einem Frame:
    if (ndx == 0) {
      // Erstes Byte nach 0x00 ist LEN (TYPE+DATA)
      dataLen = rb;
      if (dataLen == 0 || dataLen > (maxBytes - 1)) {
        // Ungültige Länge -> Frame verwerfen und auf nächsten Header warten
        recvInProgress = false;
        ndx = 0; dataLen = 0;
        // usb_send_event_u16(EV_ERROR, 1); // 1 = LEN_INVALID
        continue;
      }
      receivedBytes[ndx++] = dataLen;  // LEN in [0] ablegen; TYPE folgt als nächstes
      continue;
    }

    // TYPE/DATA aufnehmen
    if (ndx < maxBytes) {
      receivedBytes[ndx++] = rb;
    } else {
      // Pufferüberlauf -> Frame verwerfen
      recvInProgress = false;
      ndx = 0; dataLen = 0;
      // usb_send_event_u16(EV_ERROR, 2); // 2 = OVERRUN
      continue;
    }

    // Abschluss: genau wenn LEN + 1 Bytes (inkl. LEN) gelesen wurden
    if (ndx == (uint16_t)dataLen + 1) {
      numReceived    = ndx;        // enthält LEN + TYPE + DATA
      newSerialData  = true;       // signalisiert Main-Loop: Frame liegt in receivedBytes
      recvInProgress = false;
      ndx = 0; dataLen = 0;
      // while-Bedingung bricht hier ab (wegen !newSerialData), damit ein Frame pro Loop verarbeitet wird
    }
  }
}

/************ OLED Helpers (U8g2) ************/
static void drawStringBold(int16_t x, int16_t y, const char* s) {
  u8g2.setFont(u8g2_font_9x15B_mf);  // fette Schrift
  u8g2.drawStr(x, y, s);
  u8g2.setFont(u8g2_font_9x15_mf);
}

// volatile: read by the Core-0 display task; written by the Core-1 button
// handler (showDebug, inhibitStatusDraw) or drawDebugInternal itself
// (inhibitStatusDraw). Single-byte aligned reads/writes are atomic on
// ESP32; volatile keeps the compiler from caching them in registers
// across the task loop body.
volatile bool showDebug = false;
volatile bool inhibitStatusDraw = false;

// drawStatusInternal: must only be called from the display task on Core 0.
// Use requestDisplayRedraw() from Core 1 (callbacks, loop, button handler)
// to schedule a redraw via the FreeRTOS notification.
void drawStatusInternal() {
  if (inhibitStatusDraw) return;

  char lineTX[16], lineRX[16];
  snprintf(lineTX, sizeof(lineTX), "TX:%u", rl.txCount);
  snprintf(lineRX, sizeof(lineRX), "RX:%u", rl.rxCountFiltered);

  u8g2.clearBuffer();

#if defined(OLED_GEOMETRY_128X64)
  // 0.96" 128x64 panel (WiFi LoRa 32 V4): title bar + two large counter
  // lines spread over the full height. The active RF direction is bold.
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 10, "RaceLink GW");
  u8g2.drawHLine(0, 13, u8g2.getDisplayWidth());

  // y-Koordinaten sind Baselines
  u8g2.setFont(u8g2_font_9x15_mf);
  if (rl.rfMode == RaceLinkTransport::Mode::Tx) {
    drawStringBold(0, 38, lineTX);
    u8g2.drawStr(0, 60, lineRX);
  } else if (rl.rfMode == RaceLinkTransport::Mode::Rx) {
    u8g2.drawStr(0, 38, lineTX);
    drawStringBold(0, 60, lineRX);
  } else {
    u8g2.drawStr(0, 38, lineTX);
    u8g2.drawStr(0, 60, lineRX);
  }
#else
  u8g2.setFont(u8g2_font_9x15_mf);     // ~15px Zeilenhöhe -> 2 Zeilen passen in 32px

  // y-Koordinaten sind Baselines
  if (rl.rfMode == RaceLinkTransport::Mode::Tx) {
    drawStringBold(0, 14, lineTX);
    u8g2.drawStr(0, 31, lineRX);
  } else if (rl.rfMode == RaceLinkTransport::Mode::Rx) {
    u8g2.drawStr(0, 14, lineTX);
    drawStringBold(0, 31, lineRX);
  } else {
    u8g2.drawStr(0, 14, lineTX);
    u8g2.drawStr(0, 31, lineRX);
  }
#endif
  u8g2.sendBuffer();
}

// dispbuffer + dispLen are written by Core 1 inside requestDebugRedraw()
// (under g_displayMux) and read by Core 0 inside drawDebugInternal()
// (also under g_displayMux). The mux ensures the display task always
// sees a consistent (length, bytes) pair even if a new RX packet
// arrives mid-render.
uint8_t  dispbuffer[32];
uint8_t  dispLen = 0;

// 7 Bytes pro Zeile -> 21 Zeichen ("FF FF FF FF FF FF FF")
static const char HEXLUT[] = "0123456789ABCDEF";

// portMUX spinlock guarding dispbuffer/dispLen + the dirty flags. Defined
// here (above drawDebugInternal which uses it) so we don't need a
// forward declaration. The Core-0 display task globals (g_displayTask,
// g_displayDirty, g_debugDirty, DISPLAY_MIN_INTERVAL_TICKS) live in the
// same block right after this — they share the same lifetime + scope.
static portMUX_TYPE  g_displayMux  = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t  g_displayTask = nullptr;
static volatile bool g_displayDirty = false;
static volatile bool g_debugDirty   = false;

// 30 Hz rate cap for the display task. Notifications arriving inside the
// window are coalesced; dirty flags are preserved so the next render
// reflects the latest state.
static const TickType_t DISPLAY_MIN_INTERVAL_TICKS = pdMS_TO_TICKS(33);

// drawDebugInternal: must only be called from the display task on Core 0.
// Reads the already-snapshotted dispbuffer / dispLen under g_displayMux.
// Pre-offload this took a (buf, len) arg and copied inside; that copy now
// happens in requestDebugRedraw() on the Core 1 caller side, so the
// renderer is decoupled from the ephemeral RX-packet pointer lifetime.
void drawDebugInternal() {
  if (!showDebug) return;
  inhibitStatusDraw = true;                   // falls du die Statusanzeige temporär unterdrücken willst

  // Snapshot length + bytes into a stack-local copy under the mux so the
  // I²C send doesn't hold the lock during the slow OLED transfer.
  uint8_t local_len;
  uint8_t local_buf[sizeof(dispbuffer)];
  portENTER_CRITICAL(&g_displayMux);
  local_len = dispLen;
  if (local_len > sizeof(local_buf)) local_len = sizeof(local_buf);
  memcpy(local_buf, dispbuffer, local_len);
  portEXIT_CRITICAL(&g_displayMux);

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_mf);

  // Kopfzeile: Länge
  char hdr[22];
  snprintf(hdr, sizeof(hdr), "LAST %uB", local_len);

#if defined(OLED_GEOMETRY_128X64)
  // 0.96" 128x64: header + up to 5 lines of 7 bytes (35 B, covers the 32 B
  // max forwarded frame). 7 bytes = "FF FF FF FF FF FF FF" = 20 chars * 6px
  // = 120px, fits the 128px width.
  u8g2.drawStr(0, 10, hdr);
  u8g2.drawHLine(0, 13, u8g2.getDisplayWidth());
  const uint8_t perLine  = 7;
  const uint8_t maxLines = 5;
  uint8_t y = 24;
#else
  // 0.49" 64x32: no room for the header; 3 lines of 4 bytes (12 B visible).
  (void)hdr;
  const uint8_t perLine  = 4;                  // passt in die Breite (21 Zeichen)
  const uint8_t maxLines = 3;
  uint8_t y = 10; //22
#endif

  char line[24];                               // max 21 chars + \0
  for (uint8_t i = 0; i < maxLines && i * perLine < local_len; ++i) {
    const uint8_t start = i * perLine;
    const uint8_t count = (local_len - start > perLine) ? perLine : (local_len - start);

    char* p = line;
    for (uint8_t j = 0; j < count; ++j) {
      if (j) *p++ = ' ';
      uint8_t b = local_buf[start + j];
      *p++ = HEXLUT[b >> 4];
      *p++ = HEXLUT[b & 0x0F];
    }
    *p = '\0';
    u8g2.drawStr(0, y, line);
    y += 10;                                   // Zeilenhöhe der 6x10-Schrift
  }

  u8g2.sendBuffer();
}

// -------------------- Display task on Core 0 (PRO_CPU) --------------------
// Pre-offload the OLED render ran in the Arduino loop on Core 1 and blocked
// for ~7-10 ms per u8g2.sendBuffer() on the I²C bus. With drawStatus called
// from the radio callbacks this directly delayed back-to-back host TX
// processing by ~5 ms/pkt. The display now lives on Core 0; Core-1 callers
// signal it via xTaskNotifyGive (sub-µs), and the task renders at most
// every 33 ms (≈30 Hz cap).
//
// Single-task ownership rule (post-setup): u8g2 + Wire are not thread-safe.
// After xTaskCreatePinnedToCore returns in setup(), Core 1 must NEVER touch
// u8g2.* or Wire.* directly — only through requestDisplayRedraw() /
// requestDebugRedraw().
//
// (g_displayTask, g_displayDirty, g_debugDirty, g_displayMux,
//  DISPLAY_MIN_INTERVAL_TICKS are defined further up — right above
//  drawDebugInternal, which uses g_displayMux. Defining them once there
//  avoids a forward-declaration / redefinition conflict.)

static void displayTaskFn(void*) {
  TickType_t lastDrawTick = xTaskGetTickCount();

  // First render so the operator sees the seeded IDLE status without
  // waiting for the first state-change notification.
  drawStatusInternal();
  lastDrawTick = xTaskGetTickCount();

  for (;;) {
    // Block forever until a Core-1 caller signals via xTaskNotifyGive.
    // pdTRUE clears the notification count to zero on receipt — the
    // dirty flags carry the "what to draw" information.
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    // Rate cap: ensure at least 33 ms elapsed since the last render.
    // Notifications arriving during this delay are coalesced (binary
    // semaphore semantic) and dirty flags are preserved, so the next
    // render still reflects the latest state.
    TickType_t now = xTaskGetTickCount();
    TickType_t elapsed = now - lastDrawTick;
    if (elapsed < DISPLAY_MIN_INTERVAL_TICKS) {
      vTaskDelay(DISPLAY_MIN_INTERVAL_TICKS - elapsed);
    }

    bool needStatus, needDebug;
    portENTER_CRITICAL(&g_displayMux);
    needStatus = g_displayDirty; g_displayDirty = false;
    needDebug  = g_debugDirty;   g_debugDirty   = false;
    portEXIT_CRITICAL(&g_displayMux);

    // Render order: debug first (sets inhibitStatusDraw = true so a
    // pending status-redraw becomes a no-op until the user toggles
    // showDebug off via the button). drawDebugInternal() bails out
    // immediately when showDebug is false, so the call is cheap.
    if (needDebug)  drawDebugInternal();
    if (needStatus) drawStatusInternal();

    lastDrawTick = xTaskGetTickCount();
  }
}

// Core-1 callers schedule a status redraw. Sub-µs cost; never blocks.
// Safe to call from any non-ISR Core-1 context (callbacks, loop, button
// handler). Calling before the task is created (early in setup) is
// silently dropped; the task's first render in setup() covers boot state.
static inline void requestDisplayRedraw() {
  portENTER_CRITICAL(&g_displayMux);
  g_displayDirty = true;
  portEXIT_CRITICAL(&g_displayMux);
  if (g_displayTask) xTaskNotifyGive(g_displayTask);
}

// Core-1 callers schedule a debug-bytes redraw. Snapshots the byte
// buffer into the shared dispbuffer under g_displayMux so the display
// task always reads a consistent (length, bytes) pair even if a new
// RX packet lands mid-render.
static inline void requestDebugRedraw(const uint8_t* buf, uint8_t len) {
  portENTER_CRITICAL(&g_displayMux);
  uint8_t copyLen = (len > sizeof(dispbuffer)) ? sizeof(dispbuffer) : len;
  memcpy(dispbuffer, buf, copyLen);
  dispLen = copyLen;
  g_debugDirty = true;
  portEXIT_CRITICAL(&g_displayMux);
  if (g_displayTask) xTaskNotifyGive(g_displayTask);
}

/************ RadioLib: Modul + ISR-Flags ************/
SX1262 radio = SX1262(new Module(
  RACELINK_CS, RACELINK_DIO1, RACELINK_RST, RACELINK_BUSY, 
  SPI, SPISettings(8000000, MSBFIRST, SPI_MODE0)
));


/************ SYNC (Master-side) ************/
// Master keeps a "dumb" timebase derived from millis() and broadcasts an
// autosync every 30 s while idle so nodes can correct drift. Autosync
// emits the legacy 4-byte SYNC body (no flags); arm-on-sync gating is
// now handled device-side via SYNC_FLAG_TRIGGER_ARMED on the host's
// deliberate-fire SYNC, so the gateway does NOT inhibit autosync
// during armed windows any more. The idle gate (``idleForAutoSync``)
// stays — autosync still mustn't preempt other in-flight TX work.
// SYNC frames are always broadcast and are queued without CAD/LBT and without jitter.

static constexpr uint8_t  GC_FLAG_ARM_ON_SYNC = (1u << 1);   // must match Node/Usermod

// After the SYNC_FLAG_TRIGGER_ARMED protocol change, the gateway no
// longer needs to inhibit autosync between an arm and the host's
// trigger SYNC: nodes now only materialise pending arm-on-sync state
// when the SYNC packet carries the trigger flag, and autosync
// deliberately leaves it 0. ``WAIT_HOST_TRIGGER`` is therefore commented
// out (rather than deleted) so the inhibit can be reintroduced quickly
// if a future protocol regression demands it; ``HOST_SYNC_RETRY`` stays
// — that's the unrelated retry path for when a host-initiated SYNC hits
// a busy TX slot.
enum class SyncState : uint8_t {
  AUTO_ALLOWED = 0,
  // WAIT_HOST_TRIGGER, // disabled: arm-on-sync is now gated device-side via SYNC_FLAG_TRIGGER_ARMED
  HOST_SYNC_RETRY      // host requested OPC_SYNC but it couldn't be queued yet (tx busy) -> retry ASAP
};

static SyncState syncState = SyncState::AUTO_ALLOWED;
static uint32_t      lastSyncQueuedMs = 0;   // when a sync was successfully queued (auto or host)
static uint8_t       hostSyncBri = 128;      // brightness of last host-triggered (pending) sync
// Captured SYNC_FLAG_* byte from the host's deliberate sync. The receive
// handler stashes it here so a HOST_SYNC_RETRY re-emission still carries the
// trigger bit; autosync paths leave it 0 (clock-tick only). Preserves the
// SYNC_FLAG_TRIGGER_ARMED gate end-to-end so nodes only fire armed effects
// on a deliberate-fire pulse.
static uint8_t       hostSyncFlags = 0;

// Queue a frame for immediate TX without CAD/LBT and without jitter.
// Used for SYNC pulses (auto + host-triggered). On rejection emits a typed
// NACK so the host's pending-send outcome registry can fail the matching
// _send_m2n call (or, for auto-sync, the host harmlessly drops the orphan
// NACK because no outcome slot is registered).
static bool rl_queueTxNoCad(RaceLinkTransport::Core& rl, const uint8_t* buf, uint8_t len, uint8_t type_full) {
  if (!buf || !len) {
    usb_send_tx_rejected(type_full, RaceLinkProto::TX_REJECT_ZEROLEN);
    return false;
  }
  if (rl.txPending) {
    usb_send_tx_rejected(type_full, RaceLinkProto::TX_REJECT_TXPENDING);
    return false;
  }

  const bool prevLbt = rl.lbtEnable;
  rl.lbtEnable = false;
  const bool ok = RaceLinkTransport::scheduleSend(rl, buf, len, 0 /*no jitter*/);
  rl.lbtEnable = prevLbt;
  if (!ok) {
    usb_send_tx_rejected(type_full, RaceLinkProto::TX_REJECT_UNKNOWN);
  }
  return ok;
}

// Build + queue a global SYNC frame (broadcast) using the current millis()-based timebase.
// ``flags`` is the SYNC_FLAG_* byte to pass through to nodes. Host-triggered
// sync uses the host's flags (so SYNC_FLAG_TRIGGER_ARMED reaches the nodes
// and materialises pending arm-on-sync state); autosync passes 0 so its
// pulse is clock-tick only and cannot fire armed effects.
//
// Wire-format split: emit the legacy 4-byte body (no flags byte) when
// flags == 0, 5-byte body when a flag is set. Old node firmware has
// ``req_len = SZ<P_Sync>() = 4`` (strict) and rejects any body that
// isn't exactly 4 bytes — so autosync MUST stay 4-byte to keep
// pre-trigger-flag fleets in sync. New firmware has ``req_len = 0``
// (variable) and accepts both 4 and 5 byte forms. RaceLinkProto::build
// writes the struct linearly (Header7 + ts24_0..2 + brightness +
// flags), so truncating by one byte cleanly drops only the trailing
// ``flags`` field — same legacy bytes pre-update host emit.
static bool sendSync(RaceLinkTransport::Core& rl, uint8_t brightness, uint8_t flags) {
  static const uint8_t BCAST3[3] = {0xFF, 0xFF, 0xFF};

  const uint32_t t = millis();

  RaceLinkProto::P_Sync p{};
  p.ts24_0 = (uint8_t)(t);
  p.ts24_1 = (uint8_t)(t >> 8);
  p.ts24_2 = (uint8_t)(t >> 16);
  p.brightness = brightness;
  p.flags = flags;

  uint8_t out[sizeof(RaceLinkProto::Header7) + sizeof(RaceLinkProto::P_Sync)];
  const uint8_t type_full = RaceLinkProto::make_type(RaceLinkProto::DIR_M2N, RaceLinkProto::OPC_SYNC);
  uint8_t n = RaceLinkProto::build(out, rl.myLast3, BCAST3, type_full, p);
  if (flags == 0) {
    // Drop the trailing flags byte → 4-byte legacy body. Compatible
    // with both old (req_len=4 strict) and new (req_len=0 variable)
    // node firmware.
    n -= 1;
  }

  // no CAD/LBT, no jitter; emits NACK on rejection for host-side correlation
  return rl_queueTxNoCad(rl, out, n, type_full);
}

static bool transportInDefaultIdleState(const RaceLinkTransport::Core& rl) {
  if (rl.changeMode) return false;
  if (rl.reqRxKind != rl.defaultRxKind) return false;
  if (rl.reqRxMs != rl.defaultRxMs) return false;

  switch (rl.defaultRxKind) {
    case RaceLinkTransport::RxKind::None:
      return rl.rfMode == RaceLinkTransport::Mode::Idle;
    case RaceLinkTransport::RxKind::Continuous:
      return rl.rfMode == RaceLinkTransport::Mode::Rx &&
             rl.rxKind == RaceLinkTransport::RxKind::Continuous;
    case RaceLinkTransport::RxKind::Timed:
    default:
      return false;
  }
}

// Auto-SYNC should only be sent when nothing else is happening.
static bool idleForAutoSync(const RaceLinkTransport::Core& rl) {
  // USB work pending?
  if (newSerialData) return false;
  if (Serial.available() > 0) return false;

  // Link busy?
  if (rl.txPending) return false;
  return transportInDefaultIdleState(rl);
}

static void sync_service(RaceLinkTransport::Core& rl) {
  const uint32_t now = millis();

  // 1) Host-triggered SYNC retry: send ASAP once TX becomes available.
  // Uses the captured hostSyncFlags so SYNC_FLAG_TRIGGER_ARMED still reaches
  // nodes after a TX-busy retry.
  if (syncState == SyncState::HOST_SYNC_RETRY) {
    if (!rl.txPending) {
      if (sendSync(rl, hostSyncBri, hostSyncFlags)) {
        lastSyncQueuedMs = now;
        syncState = SyncState::AUTO_ALLOWED;
      }
    }
    return; // never auto-sync while host sync is pending
  }

  // 2) (disabled) After CONTROL(ARM): block auto-sync until host triggers one SYNC.
  // Removed when SYNC_FLAG_TRIGGER_ARMED was introduced: nodes now only
  // fire armed effects on a SYNC that carries the trigger flag, and
  // autosync deliberately leaves it 0 — so this inhibit is no longer
  // needed. The idle gate below is still load-bearing (don't autosync
  // mid-TX or while USB work is queued); only the arm-aware gate goes.
  // if (syncState == SyncState::WAIT_HOST_TRIGGER) {
  //   return;
  // }

  // 3) Auto-SYNC: only when idle and at most every 30s. flags=0 = clock tick
  // only, never fires armed effects.
  if (!idleForAutoSync(rl)) return;
  if (lastSyncQueuedMs != 0 && (uint32_t)(now - lastSyncQueuedMs) < 30000UL) return;

  if (sendSync(rl, hostSyncBri, /*flags=*/0)) {
    lastSyncQueuedMs = now;
  }
}

// Forward declaration: applyRadioConfigLive() is defined after
// transport_init() (it shares phyFromRfConfig + beginCommon plumbing
// with it) but is called from handleCommand()'s GW_CMD_SET_RF_CONFIG
// volatile branch, which appears before its definition in this file.
static bool applyRadioConfigLive(const RaceLinkProto::P_RfConfig& c);

/************ Host-Kommandos (1:1) ************/
void handleCommand() {
  if (!newSerialData) return;

  const uint8_t payloadLen = receivedBytes[0];
  if (payloadLen < 1) { newSerialData = false; return; }
  const uint8_t firstByte = receivedBytes[1];

  // IDENTIFY (for port discovery)
  if (payloadLen == 1 && firstByte == RaceLinkProto::GW_CMD_IDENTIFY) {
    char macstr[18];
    RaceLinkTransport::mac6ToStr(rl.myMac6, macstr);
    Serial.print(F(DEV_TYPE_STR));
    Serial.print(macstr);
    newSerialData = false;
    return;
  }

  // STATE_REQUEST: host asks for the current gateway state (Batch B). Replies
  // with EV_STATE_REPORT(state_byte, [metadata]). Used at startup, after USB
  // reconnect, and from the master-pill ↻ refresh button.
  if (payloadLen == 1 && firstByte == RaceLinkProto::GW_CMD_STATE_REQUEST) {
    emit_state_report();
    newSerialData = false;
    return;
  }

  // GET_RF_CONFIG: host reads back the currently active PHY config.
  // Reply: EV_RF_CHANGED(RF_CHANGE_OK, g_activeRfConfig). No side effect.
  if (payloadLen == 1 && firstByte == RaceLinkProto::GW_CMD_GET_RF_CONFIG) {
    usb_send_rf_changed(RaceLinkProto::RF_CHANGE_OK, g_activeRfConfig);
    newSerialData = false;
    return;
  }

  // SET_RF_CONFIG: host writes a new PHY config. Payload after the
  // command byte:
  //   [persist_flag (1 B)] [P_RfConfig (12 B)] -> 13 B body after the
  //   leading GW_CMD_SET_RF_CONFIG byte, i.e. payloadLen == 14.
  //
  // persist_flag == GW_RF_PERSIST_NVS (0x01) -> validate, persist to
  //   NVS, emit EV_RF_CHANGED(OK, newCfg) over USB, delay ~100 ms so
  //   the host receives the event before the link drops, then reboot
  //   onto the new config.
  //
  // persist_flag == GW_RF_VOLATILE (0x00) -> validate, apply LIVE via
  //   applyRadioConfigLive() (no NVS write, no reboot), emit
  //   EV_RF_CHANGED(OK, newCfg). NVS still holds the previous value, so
  //   the next reboot reverts. Used by the host's channel-scan workflow
  //   (Stage 3) to sweep channels without burning NVS write cycles.
  //
  // Validation failures emit EV_RF_CHANGED with the appropriate
  // RfChangeReason carrying the STILL-ACTIVE g_activeRfConfig (so the
  // host knows what stayed in effect).
  if (payloadLen == (1 + 1 + sizeof(RaceLinkProto::P_RfConfig))
      && firstByte == RaceLinkProto::GW_CMD_SET_RF_CONFIG) {
    const uint8_t persist_flag = receivedBytes[2];
    RaceLinkProto::P_RfConfig newCfg{};
    memcpy(&newCfg, &receivedBytes[3], sizeof(newCfg));

    auto reason = RfConfigNvs::validate(newCfg);
    if (reason == RaceLinkProto::RF_CHANGE_OK && !HeltecV4Fem::reachable(g_fem, newCfg.tx_power_dbm)) {
      reason = RaceLinkProto::RF_CHANGE_REJECTED_RANGE;
    }
    if (reason != RaceLinkProto::RF_CHANGE_OK) {
      usb_send_rf_changed(reason, g_activeRfConfig);
      newSerialData = false;
      return;
    }

    if (persist_flag == RaceLinkProto::GW_RF_PERSIST_NVS) {
      // Persist first so the EV_RF_CHANGED we emit reflects the value
      // that will survive the reboot.
      const auto storeReason = RfConfigNvs::store(newCfg);
      if (storeReason != RaceLinkProto::RF_CHANGE_OK) {
        usb_send_rf_changed(storeReason, g_activeRfConfig);
        newSerialData = false;
        return;
      }
      g_activeRfConfig = newCfg;
      usb_send_rf_changed(RaceLinkProto::RF_CHANGE_OK, g_activeRfConfig);
      // Give the host's serial reader time to drain the event before
      // the USB link blinks. The reboot is what actually applies the
      // new config (transport_init() loads NVS in setup()).
      Serial.flush();
      delay(100);
      ESP.restart();
      // not reached
    } else {
      // Volatile / channel-scan path: live-reconfigure the radio
      // without touching NVS.
      if (!applyRadioConfigLive(newCfg)) {
        // beginCommon failed on otherwise-valid params -- treat as a
        // range rejection from the radio's perspective and leave the
        // previous config (which is still partly in the radio's state
        // after a failed begin) as authoritative.
        usb_send_rf_changed(RaceLinkProto::RF_CHANGE_REJECTED_RANGE, g_activeRfConfig);
        newSerialData = false;
        return;
      }
      g_activeRfConfig = newCfg;
      usb_send_rf_changed(RaceLinkProto::RF_CHANGE_OK, g_activeRfConfig);
    }
    newSerialData = false;
    return;
  }

  // New framing: TYPE_FULL + recv3 + body...
  if ((firstByte & 0x80) == RaceLinkProto::DIR_M2N && payloadLen >= 4) {
    const uint8_t type_full = firstByte;
    const uint8_t recv3[3] = { receivedBytes[2], receivedBytes[3], receivedBytes[4] };
    const uint8_t bodyLen = (uint8_t)(payloadLen - 4);
    const uint8_t* body   = &receivedBytes[5];

    uint8_t out[32]; uint8_t n = 0;

    switch (RaceLinkProto::type_base(type_full)) {

      // Transport redesign (Plan Phase A): the dongle now stays in Continuous
      // RX (setDefaultRxContinuous in transport_init()). We no longer request
      // a Timed RX window after unicast/broadcast transmits -- the Core drops
      // back to Continuous RX automatically after TX, and the Host owns the
      // request-matching + timeout logic. This removes the double-clocking
      // that caused "No ACK_OK ... (timeout)" warnings on the Host even when
      // the node's ACK had been received and forwarded promptly.

      case RaceLinkProto::OPC_DEVICES: {
        if (bodyLen == sizeof(RaceLinkProto::P_GetDevices)) {
          RaceLinkProto::P_GetDevices p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_SET_GROUP: {
        if (bodyLen == sizeof(RaceLinkProto::P_SetGroup)) {
          RaceLinkProto::P_SetGroup p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_STATUS: {
        if (bodyLen == sizeof(RaceLinkProto::P_GetStatus)) {
          RaceLinkProto::P_GetStatus p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_PRESET: {
        if (bodyLen == sizeof(RaceLinkProto::P_Preset)) {
          RaceLinkProto::P_Preset p{};
          memcpy(&p, body, sizeof(p));

          // remember brightness for auto-sync (host may choose to ignore it on the nodes)
          hostSyncBri = p.brightness;

          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          bool ok = try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);

          // (disabled) If this PRESET arms a sync-start, block auto-sync until host triggers OPC_SYNC.
          // Removed when SYNC_FLAG_TRIGGER_ARMED was introduced — see the
          // SyncState comment block. Kept commented out (rather than
          // deleted) so the inhibit can be re-enabled without recreating
          // it from scratch if a future protocol regression demands it.
          // if (ok && (p.flags & GC_FLAG_ARM_ON_SYNC)) {
          //   syncState = SyncState::WAIT_HOST_TRIGGER;
          // }
          (void)ok;
        }
      } break;

      case RaceLinkProto::OPC_CONFIG: {
        if (bodyLen == sizeof(RaceLinkProto::P_Config)) {
          RaceLinkProto::P_Config p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_GET_CONFIG: {
        // Read-back of an OPC_CONFIG-style option. Body is 1 byte (the
        // option to read). Reply (N2M, opcode 0x0A) reuses the P_Config
        // 5-byte body and is forwarded to USB by the standard transport
        // path (usb_forward_transport) without any opcode-specific code
        // here -- the gateway treats every N2M frame the same way.
        if (bodyLen == sizeof(RaceLinkProto::P_GetConfig)) {
          RaceLinkProto::P_GetConfig p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_RF_CONFIG: {
        // Write a complete LoRa PHY config to a node (M2N unicast, 12 B
        // P_RfConfig). The node persists to NVS, ACKs, then reboots
        // onto the new settings. The gateway just forwards the frame
        // — it is the operator's responsibility (via the migration
        // engine) to switch the gateway's own RF afterwards so it can
        // keep talking to the now-relocated node.
        if (bodyLen == sizeof(RaceLinkProto::P_RfConfig)) {
          RaceLinkProto::P_RfConfig p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_GET_RF_CONFIG: {
        // Read back the node's currently persisted PHY config (M2N
        // unicast, 1 B reserved body). Reply is N2M with opcode 0x0E
        // and a 12 B P_RfConfig body, forwarded to USB by the standard
        // transport path. Used by the host-side Setup-Change-Assistant
        // to detect drift between expected and on-device settings.
        if (bodyLen == sizeof(RaceLinkProto::P_GetRfConfig)) {
          RaceLinkProto::P_GetRfConfig p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_SYNC: {
        // Host triggers a global SYNC NOW (broadcast). Body is variable: 4 B
        // legacy clock-tick form, or 5 B with a trailing SYNC_FLAG_* byte.
        // Bit 0 (SYNC_FLAG_TRIGGER_ARMED) gates pending arm-on-sync
        // materialisation device-side; we capture and pass it through so the
        // node sees the host's intent end-to-end.
        if (bodyLen >= 4 && bodyLen <= sizeof(RaceLinkProto::P_Sync)) {
          // brightness to use for this (possibly retried) host-triggered sync
          hostSyncBri = body[3];
          hostSyncFlags = (bodyLen >= 5) ? body[4] : 0;

          // Try to queue immediately (no CAD/LBT). If TX is busy, retry ASAP in sync_service().
          if (sendSync(rl, hostSyncBri, hostSyncFlags)) {
            lastSyncQueuedMs = millis();
            syncState = SyncState::AUTO_ALLOWED;   // host sync done -> auto sync allowed again (30s gate applies)
          } else {
            syncState = SyncState::HOST_SYNC_RETRY;
          }
        }
      } break;

      case RaceLinkProto::OPC_STREAM: {
        if (bodyLen > 0) {
          const bool isBroadcast = RaceLinkTransport::isBroadcast3(recv3);
          const uint16_t rxWindowMs = isBroadcast ? RX_WINDOW_BROADCAST_MS : RX_WINDOW_UNICAST_MS;
          const int8_t rxNumWanted = isBroadcast ? -1 : 1;
          // scheduleStreamSend takes the streaming setup or refuses it because
          // a stream is already active or the slot is busy. Per-chunk sends
          // happen later in service() / queueNextStreamPacket. NACK only the
          // setup-rejection here — the host's outcome registry lines up with
          // the first chunk's EV_TX_DONE.
          bool ok = RaceLinkTransport::scheduleStreamSend(rl, body, bodyLen, rl.myLast3, recv3, type_full,
                                                          rxWindowMs, rxNumWanted);
          if (!ok) {
            uint8_t reason = rl.txPending ? RaceLinkProto::TX_REJECT_TXPENDING
                                          : RaceLinkProto::TX_REJECT_UNKNOWN;
            usb_send_tx_rejected(type_full, reason);
          }
        } else {
          usb_send_tx_rejected(type_full, RaceLinkProto::TX_REJECT_ZEROLEN);
        }
      } break;

      case RaceLinkProto::OPC_CONTROL: {
        // Variable-length body (3..MAX_P_CONTROL=21 B). Layout: see P_Control in racelink_proto.h.
        // build<T>() is not usable here (template needs fixed PayloadT); assemble header + raw body manually.
        if (bodyLen >= 3 && bodyLen <= RaceLinkProto::MAX_P_CONTROL) {
          RaceLinkProto::Header7* h = reinterpret_cast<RaceLinkProto::Header7*>(out);
          RaceLinkProto::put3(h->sender, rl.myLast3);
          RaceLinkProto::put3(h->receiver, recv3);
          h->type = type_full;
          memcpy(out + sizeof(RaceLinkProto::Header7), body, bodyLen);
          n = (uint8_t)(sizeof(RaceLinkProto::Header7) + bodyLen);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_OFFSET: {
        // Variable-length offset config (2..7 B body). First two bytes are
        // groupId + mode; the rest depends on mode (see OffsetMode enum).
        // Forwarded transparently; the gateway does not interpret the body.
        if (bodyLen >= 2 && bodyLen <= RaceLinkProto::MAX_P_OFFSET) {
          RaceLinkProto::Header7* h = reinterpret_cast<RaceLinkProto::Header7*>(out);
          RaceLinkProto::put3(h->sender, rl.myLast3);
          RaceLinkProto::put3(h->receiver, recv3);
          h->type = type_full;
          memcpy(out + sizeof(RaceLinkProto::Header7), body, bodyLen);
          n = (uint8_t)(sizeof(RaceLinkProto::Header7) + bodyLen);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_HEADLESS: {
        // Headless-Mode trigger (M2N broadcast, 2 B body = sceneId +
        // brightness). Receivers expand the symbolic id locally via the
        // shared catalog in racelink_headless.h; the gateway forwards the
        // frame transparently without touching the catalog. Opcode was
        // renamed from OPC_SCENE on 2026-05-17 to free "SCENE" terminology
        // for a future host-level RaceLink-Scene opcode; wire byte 0x0B is
        // unchanged.
        if (bodyLen == sizeof(RaceLinkProto::P_Headless)) {
          RaceLinkProto::P_Headless p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_INDICATE: {
        // Status-indicator overlay (M2N broadcast or unicast, 2 B body =
        // type + durationSec). Receivers look the type up in the shared
        // catalog (racelink_indicators.h), overlay the segment for
        // durationSec seconds, then restore the pre-indicator state.
        // durationSec == 0 cancels any running indicator. The gateway
        // forwards transparently without inspecting the type field.
        if (bodyLen == sizeof(RaceLinkProto::P_Indicate)) {
          RaceLinkProto::P_Indicate p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_SEAT_COLORS: {
        // Part of the pilots' colour table (M2N broadcast, 3 B head + 3 B per
        // colour). Forwarded transparently; the nodes check the content.
        if (bodyLen > sizeof(RaceLinkProto::P_SeatColorsHead)
            && bodyLen <= RaceLinkProto::MAX_P_SEAT_COLORS) {
          RaceLinkProto::Header7* h = reinterpret_cast<RaceLinkProto::Header7*>(out);
          RaceLinkProto::put3(h->sender, rl.myLast3);
          RaceLinkProto::put3(h->receiver, recv3);
          h->type = type_full;
          memcpy(out + sizeof(RaceLinkProto::Header7), body, bodyLen);
          n = (uint8_t)(sizeof(RaceLinkProto::Header7) + bodyLen);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_TRACK_FX: {
        // Soft overlay in a pilot's colour on a range of groups (M2N
        // broadcast, 7 B body). Forwarded transparently.
        if (bodyLen == sizeof(RaceLinkProto::P_TrackFx)) {
          RaceLinkProto::P_TrackFx p{};
          memcpy(&p, body, sizeof(p));
          n = RaceLinkProto::build(out, rl.myLast3, recv3, type_full, p);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      case RaceLinkProto::OPC_FADE: {
        // Dim groups to a share of their brightness (M2N broadcast, 5 B head +
        // group list). Forwarded transparently; the gateway keeps nothing of it.
        if (bodyLen >= sizeof(RaceLinkProto::P_FadeHead) && bodyLen <= RaceLinkProto::MAX_P_FADE) {
          RaceLinkProto::Header7* h = reinterpret_cast<RaceLinkProto::Header7*>(out);
          RaceLinkProto::put3(h->sender, rl.myLast3);
          RaceLinkProto::put3(h->receiver, recv3);
          h->type = type_full;
          memcpy(out + sizeof(RaceLinkProto::Header7), body, bodyLen);
          n = (uint8_t)(sizeof(RaceLinkProto::Header7) + bodyLen);
          try_schedule_or_nack(rl, out, n, type_full);
          requestDebugRedraw(out, n);
        }
      } break;

      default:
        // A type this firmware does not know. Say so: the host would otherwise
        // wait for an outcome that never comes and could only guess why.
        usb_send_tx_rejected(type_full, RaceLinkProto::TX_REJECT_UNKNOWN);
        break;

    }
    newSerialData = false;
    return;
  }

  // Fallback: ignore
  newSerialData = false;
}

/************ RaceLink transport to USB forwarding ************/
static inline void usb_forward_transport(const uint8_t* pkt, uint8_t len, int16_t rssi, int8_t snr) {
  if (len < sizeof(RaceLinkProto::Header7)) return;
  
  // TODO header filtern -> nun in racelink_transport_core.h
  //if (!RaceLinkTransport::receiverMatches(pkt.h.receiver3, myLast3)) return;  // broadcast ODER exakt meine 3B

  const uint8_t type = pkt[sizeof(RaceLinkProto::Header7)-1]; // header.type
  uint8_t tmp[35];
  if (len > 32) len = 32;
  memcpy(tmp, pkt, len);
  uint16_t r = (uint16_t)rssi;
  tmp[len+0] = (uint8_t)(r & 0xFF);
  tmp[len+1] = (uint8_t)((r >> 8) & 0xFF);
  tmp[len+2] = (uint8_t)snr;
  usb_send_frame(type, tmp, (uint8_t)(len+3));
}

/************ RaceLink transport init (RadioLib) ************/
// Build a PhyCfg snapshot from the active wire-format P_RfConfig. The
// shared transport_core.h continues to take its parameters as floats
// (freqMHz / bwKHz) -- we convert here on the boundary.
static inline RaceLinkTransport::PhyCfg phyFromRfConfig(const RaceLinkProto::P_RfConfig& c) {
  RaceLinkTransport::PhyCfg phy;
  phy.freqMHz   = (float)c.freq_hz / 1e6f;
  phy.bwKHz     = (float)c.bw_khz_x10 / 10.0f;
  phy.sf        = c.sf;
  phy.crDen     = c.cr_den;
  phy.syncWord  = c.sync_word;
  phy.preamble  = c.preamble;
  phy.crcOn     = true;
  phy.txPowerDbm   = HeltecV4Fem::radioPowerDbm(g_fem, c.tx_power_dbm);
  phy.dio2RfSwitch = 1;
  phy.rxBoost      = -1;
  return phy;
}

void transport_init() {
#ifdef RACELINK_FEM_HELTEC_V4
  g_fem = HeltecV4Fem::begin();
#endif
  SPI.begin(RACELINK_SCK, RACELINK_MISO, RACELINK_MOSI, RACELINK_CS);

  RaceLinkTransport::PhyCfg phy = phyFromRfConfig(g_activeRfConfig);

  if (!RaceLinkTransport::beginCommon(radio, rl, phy)) {
    // Fehlerhandling wie bisher
    radio = nullptr; // von node übernommen
  }

  //rl.radio = &radio; wird nun in der RaceLinkTransport::beginCommon gesetzt

  // LBT (Listen-Before-Talk) — adds a CAD scan + 50-300 ms backoff before
  // every TX. Enabled (true) by default in the Core struct (used by WLED
  // and other nodes); the gateway intentionally turns it OFF because it's
  // the only host-side TX-er and doesn't need spectrum-sharing politeness
  // with itself. Per-TX jitter for host commands is governed instead by
  // try_schedule_or_nack (jitterMaxMs=0 since the Batch B follow-up,
  // 2026-04-28); SYNC and stream chunks already pass jitterMaxMs=0
  // explicitly via rl_queueTxNoCad / queueNextStreamPacket.
  //
  // GOTCHA for future maintainers: scheduleSend's LBT branch hard-overwrites
  // `jitterMaxMs` to 300 ms (transport_core.h line 318) — that hidden cap
  // is inside the LBT branch, not next to LBT's CAD-scan logic. So toggling
  // lbtEnable here ALSO changes the effective jitter cap, not just CAD.
  // This is the reason "enable LBT" used to look like a fix for the
  // ~1 s host-command latency: the cap was masking the 50-2500 ms jitter
  // default that try_schedule_or_nack used to inherit.
  rl.lbtEnable = false;   // gateway-side default, distinct from the Core struct's default of true

  RaceLinkTransport::attachDio1(radio, rl);
  RaceLinkTransport::setDefaultRxContinuous(rl);
}

// Reconfigure the radio at runtime without rebooting. Used for the
// volatile branch of GW_CMD_SET_RF_CONFIG (channel-scan path) where we
// must NOT write NVS (to spare ESP32 NVS write-endurance) and we must
// NOT reboot (because reboot would re-load NVS and revert to the
// persisted channel before the scan dwell window even starts -- the
// transient channel would be lost).
//
// RadioLib's SX1262::begin() is documented as re-entrant; calling it
// again with a new PhyCfg standby's the radio internally, re-applies
// the full PHY configuration, and returns to standby. We then re-arm
// continuous RX so on_rx_open_cb / on_rx_packet_cb keep firing on the
// new channel. attachDio1() is idempotent at the ISR level but cheap
// to re-call defensively after a radio-state reset.
//
// Returns true iff beginCommon() succeeded. On failure the caller
// emits EV_RF_CHANGED(REJECTED_RANGE) and the radio is in an unknown
// state -- a follow-up persist-mode SET with valid params (or a
// reboot) is the recovery.
static bool applyRadioConfigLive(const RaceLinkProto::P_RfConfig& c) {
  RaceLinkTransport::PhyCfg phy = phyFromRfConfig(c);
  if (!RaceLinkTransport::beginCommon(radio, rl, phy)) return false;
  RaceLinkTransport::attachDio1(radio, rl);
  rl.lbtEnable = false;   // preserve the gateway-side LBT-off default
  RaceLinkTransport::setDefaultRxContinuous(rl);
  return true;
}

// --- benannte Callbacks (Master) ---
// State machine emit policy (Batch B):
//   * on_tx_start_cb  -> setGatewayState(TX). Pairs with EV_TX_DONE which the
//                        host's _send_m2n waits on as the outcome event. The
//                        STATE_CHANGED(TX) is for pill rendering only.
//   * on_tx_done_cb   -> emits EV_TX_DONE (the outcome event). State stays TX
//                        until the next on_rx_open_cb fires (which sets IDLE
//                        under setDefaultRxContinuous, the gateway's mode).
//   * on_rx_open_cb   -> ms == 0 means "entering continuous RX" = IDLE under
//                        setDefaultRxContinuous (the gateway's resting state).
//                        ms > 0 means a bounded RX_WINDOW; min_ms is metadata.
//   * on_rx_closed_cb -> no state emit; the next on_rx_open_cb covers it.
//                        (timed RX → continuous RX → IDLE happens within the
//                        same service() loop pass.)
//   * on_idle_cb      -> setGatewayState(IDLE). Only fires under
//                        setDefaultRxNone, which the gateway doesn't currently
//                        use. Wired up so a future mode switch needs no edit.
static void on_tx_start_cb(void* ctx) {
  setGatewayState(RaceLinkProto::GW_STATE_TX);
  // Schedule a status redraw on Core 0; sub-µs cost in the RF hot path.
  // Pre-offload this called drawStatus() directly which blocked ~7-10 ms
  // on I²C — measurable overhead on multi-packet sends.
  requestDisplayRedraw();
}

static void on_tx_done_cb(void* ctx) {
  // EV_TX_DONE is the *outcome* event the host's _send_m2n waits on. The
  // matching state transition (TX → IDLE under setDefaultRxContinuous, or
  // TX → RX_WINDOW for unicast streams) is emitted by the next callback the
  // service loop fires (on_rx_open_cb). Keeping outcome and state separate
  // matches the v4 design: outcome and state are orthogonal events.
  usb_send_event_u8(RaceLinkProto::EV_TX_DONE, 1);
  // Status redraw scheduled — display task picks the latest rfMode value.
  requestDisplayRedraw();
}

static void on_rx_open_cb(uint16_t ms, void* ctx) {
  if (ms > 0) {
    setGatewayState(RaceLinkProto::GW_STATE_RX_WINDOW, ms, /*has_meta=*/true);
  } else {
    // Continuous RX = the gateway's resting state under setDefaultRxContinuous
    setGatewayState(RaceLinkProto::GW_STATE_IDLE);
  }
  requestDisplayRedraw();
}

static void on_rx_packet_cb(const uint8_t* pkt, uint8_t len, int16_t rssi, int8_t snr, void* ctx) {
  usb_forward_transport(pkt, len, rssi, snr);
  // Snapshot the bytes into the shared dispbuffer + signal the task.
  // RX-counter changes are visible too — schedule a status redraw.
  requestDisplayRedraw();
  requestDebugRedraw(pkt, len);
}

static void on_rx_closed_cb(uint16_t delta, void* ctx) {
  // No state emit — the subsequent on_rx_open_cb in the same service pass
  // sets the new state (continuous RX = IDLE, or another RX_WINDOW for a
  // chained operation). The delta byte is no longer surfaced; per-window
  // RX counts are visible via the per-packet forwarding path.
  requestDisplayRedraw();
}

static void on_idle_cb(void* ctx) {
  // Reachable only under setDefaultRxNone (not the current gateway mode). The
  // setGatewayState() dedup guards make this a no-op when the state is already
  // IDLE.
  setGatewayState(RaceLinkProto::GW_STATE_IDLE);
  requestDisplayRedraw();
}

/************ Setup/Loop ************/
void setup() {
  Serial.begin(BAUDRATE);
  delay(50);

  // Vext einschalten
  pinMode(PIN_VEXT, OUTPUT); // Vext Pin als Output
  digitalWrite(PIN_VEXT, LOW);   // LOW => Vext ON
  
  // Button
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(BUTTON_PIN, isr_button, FALLING);
  delay(50);

  // I2C OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(400000);

  // OLED sauber resetten (manche Busse hängen nach Reset)
/*   pinMode(OLED_RST, OUTPUT);
  digitalWrite(OLED_RST, 1);
  delay(1);
  digitalWrite(OLED_RST, 0);
  delay(20);
  digitalWrite(OLED_RST, 1);
  delay(10); */

  u8g2.begin();

  // kann weg, da in racelink_transport_core.h beginCommon integriert
/*   // MAC lesen
  if (RaceLinkTransport::readEfuseMac6(myMac6)) {
    macReadOK = true;
    RaceLinkTransport::last3FromMac6(myLast3, myMac6);
  } else {
    macReadOK = false;
    memset(myLast3, 0, 3);
  } */

  // ---- RF config bring-up (NVS-backed, runtime-tunable since Stage 1 PR-2)
  //
  // Boot-loop recovery: tick the counter BEFORE radio init. If we've
  // hit BOOT_COUNTER_MAX strikes the persisted slot is presumed to be
  // bricking the gateway (e.g. SF too high for the environment, an
  // unreachable Fcc band, or a corrupted blob that survived the CRC
  // check). Wipe the slot now; the next load() returns false and we
  // fall through to compile defaults below.
  const uint8_t bootStrikes = RfConfigNvs::bootCounterIncrement();
  if (bootStrikes > RfConfigNvs::BOOT_COUNTER_MAX) {
    RfConfigNvs::wipe();
  }

  // Load the active config. Order of preference:
  //   1) Validated NVS slot (the operator-set value, survives reboots).
  //   2) Compile-time defaults (RACELINK_FREQ_HZ etc.). On first boot
  //      we additionally persist these defaults so a later GET sees a
  //      complete picture and so the operator can pivot via a normal
  //      SET without first probing for "is anything there yet".
  if (!RfConfigNvs::load(g_activeRfConfig)) {
    g_activeRfConfig = getCompileDefaultRfConfig();
    RfConfigNvs::store(g_activeRfConfig);
  }

  // RaceLink transport (reads g_activeRfConfig via phyFromRfConfig).
  transport_init();

  // Radio came up cleanly -- reset the strike counter so the next clean
  // boot starts at zero. A hang inside transport_init() would leave the
  // counter ticked, and the next boot (after the user power-cycles)
  // re-enters the recovery branch.
  RfConfigNvs::bootCounterClear();
  cb.onTxStart       = on_tx_start_cb;
  cb.onTxDone        = on_tx_done_cb;
  cb.onRxWindowOpen  = on_rx_open_cb;
  cb.onRxPacket      = on_rx_packet_cb;
  cb.onRxWindowClosed= on_rx_closed_cb;
  cb.onIdle          = on_idle_cb;
  cb.ctx             = nullptr;       // oder &deinContext

  // Startanzeige — runs on Core 1 BEFORE the display task is created,
  // so direct u8g2 calls are safe here (no other task touches u8g2 yet).
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 12, "RaceLink Init...");
  u8g2.sendBuffer();
  delay(150);
  drawStatusInternal();

  // Seed the gateway state machine. Under setDefaultRxContinuous (the gateway's
  // mode) the resting state is IDLE = "in continuous RX, ready". This emits the
  // first EV_STATE_CHANGED(IDLE) so a host that connects after boot sees a
  // valid pill state without waiting for the next service() pass. A host that
  // missed this initial event re-syncs via GW_CMD_STATE_REQUEST anyway.
  setGatewayState(RaceLinkProto::GW_STATE_IDLE);

  // Hand display ownership to a Core-0 FreeRTOS task. After this point the
  // Arduino loop on Core 1 must NEVER touch u8g2.* or Wire.* directly —
  // only through requestDisplayRedraw() / requestDebugRedraw(), which
  // signal the task via xTaskNotifyGive (sub-µs, no I²C blocking on the
  // RF/USB hot path).
  //
  // Stack: 4 KB is generous for u8g2's draw buffers + snprintf locals.
  // Priority: tskIDLE_PRIORITY + 1 — low; cooperates with the FreeRTOS
  // idle task on Core 0.
  // Pinned to Core 0 (PRO_CPU): WiFi/BLE are not enabled in this firmware
  // so Core 0 is otherwise idle.
  xTaskCreatePinnedToCore(
    displayTaskFn,           // task function
    "rl-display",            // name (visible in `vTaskList` debug output)
    4096,                    // stack bytes
    nullptr,                 // params
    tskIDLE_PRIORITY + 1,    // priority (low)
    &g_displayTask,          // handle (used by request* helpers)
    0                        // pin to Core 0 (PRO_CPU)
  );
}

void loop() {

  recvSerialBytes();
  handleCommand();
  RaceLinkTransport::service(rl, cb); // an erster stelle??
  sync_service(rl);
  
  // Button: Falling erkannt?
  if (btnFallingFlag) {
    btnFallingFlag = false;
    // Start der Messung – warten auf Loslassen in Polling
    pressStartMs = millis();
    longHandled = false;
  }

  // Loslassen erkennen & Dauer auswerten
  if (pressStartMs != 0) {
    bool pressed = (digitalRead(BUTTON_PIN) == LOW);
    unsigned long now = millis();

    // Long-Press Fire (einmalig)
    if (pressed && !longHandled && (now - pressStartMs) >= 1000) {
      longHandled = true;
      // Long: do something
      showDebug = !showDebug;
      if (!showDebug) {
        inhibitStatusDraw = false;
        // Schedule a redraw; the display task on Core 0 picks the latest
        // showDebug + inhibitStatusDraw values when it renders.
        requestDisplayRedraw();
      }
    }
    // Release → Short, falls kein Long
    if (!pressed) {
      if (!longHandled && (now - pressStartMs) >= 30) {
        // LONG: CONTROL an lastRespondent
        inhibitStatusDraw = false;
        requestDisplayRedraw();
      }
      pressStartMs = 0;
      longHandled  = false;
    }
  }
}
