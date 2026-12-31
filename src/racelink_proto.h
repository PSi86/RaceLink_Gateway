#pragma once
#include <stdint.h>
#include <stddef.h>

// RaceLink protocol v2.0 -- shared, header-only protocol for SX1262 / LLCC68 based nodes
// Packet = Header7 (3B sender + 3B receiver + 1B type) + Body (0..BODY_MAX B, currently 22)
// Phase-D rename (2026-04-25): OPC_CONTROL / P_Control refer to the variable-length
// direct-effect packet (0x08). The old fixed-length preset packet (0x04) is now
// OPC_PRESET / P_Preset. Opcode values are unchanged — byte-wire-compatible.
// Direction bit (0x80): 0 = Master->Node, 1 = Node->Master
// Broadcast: receiver3 == FF:FF:FF
// NOTE: All multi-byte fields are little-endian.

// Device Type Lookup (unused, only for reference)
// One number is one firmware: the host picks the update of a node by it. A number
// is never used again for something else. Names for people: device_types.py of the host.
enum RL_Dev_Type : uint8_t {
  GATEWAY_REV1 = 1,
  NODE_WLED_REV1 = 10,
  NODE_WLED_REV3 = 11,
  NODE_WLED_REV4 = 12,
  NODE_WLED_ETH_WAVESHARE = 13,    // Waveshare ESP32-S3-ETH (W5500 over SPI). Was NODE_WLED_REV5
  NODE_WLED_ETH_GLEDOPTO = 14,     // GLEDOPTO GL-C-616WL: classic ESP32 + internal EMAC
  NODE_WLED_REV5_LORA = 15,        // Own board rev 5: ESP32-S3 + SX1262. No firmware yet
  NODE_WLED_STARTBLOCK_REV3 = 50,
  NODE_WLED_STARTBLOCK_HWP  = 51   // Heltec Wireless Paper Startblock
  // Add more device types as needed
};

namespace RaceLinkProto {

// -------------------- Versioning --------------------
// The protocol has no version of its own. Host, gateway and nodes fit together
// if the first two numbers of their release versions are the same. A node
// reports them in P_IdentifyReply.fw, the gateway in EV_STATE_REPORT.
static const uint8_t RELEASE_MINOR_BITS = 5;

// The first two numbers of a release in one byte: 0..7 and 0..31. Nodes before
// 1.0.0 send 2; every release from 1.0 on has 32 or more.
constexpr uint8_t release_byte(uint8_t first, uint8_t second) {
  return (uint8_t)((first << RELEASE_MINOR_BITS) | second);
}
static_assert(release_byte(1, 2) == 34, "the host reads it like this");

// -------------------- Direction/Type helpers --------------------
static const uint8_t DIR_M2N = 0x00;  // Master -> Node
static const uint8_t DIR_N2M = 0x80;  // Node   -> Master
// BODY_MAX: max. Body-Länge aller RaceLink-Pakete.
// Historisch 20; 2026-04-24 auf 22 angehoben für OPC_CONTROL (post-rename;
// pre-rename OPC_CONTROL_ADV — das erste variable-length Paket, 3..21 B Body).
// +1 B Reserve. Fallback auf fixe Paketgröße: siehe Plan-Doku
// (plane-f-r-mich-ein-refactored-boole.md, Abschnitt "Fallback zu fixed-length").
static const uint8_t BODY_MAX = 22;

inline uint8_t type_dir(uint8_t t)  { return t & 0x80; }
inline uint8_t type_base(uint8_t t) { return t & 0x7F; }
inline uint8_t flip_dir(uint8_t t)  { return t ^ 0x80; }
inline uint8_t make_type(uint8_t dir, uint8_t opcode7) { return (dir | (opcode7 & 0x7F)); }

// -------------------- Header --------------------
struct __attribute__((packed)) Header7 {
  uint8_t sender[3];
  uint8_t receiver[3];
  uint8_t type; // DIR | opcode7
};

// -------------------- Opcodes (7-bit, shared) --------------------
// Use with make_type(DIR_*, OPC_*)
enum Opcode7 : uint8_t {
  OPC_DEVICES       = 0x01, // GET_DEVICES (M2N) / IDENTIFY_REPLY (N2M)
  OPC_SET_GROUP     = 0x02, // SET_GROUP (M2N)
  OPC_STATUS        = 0x03, // GET_STATUS (M2N) / STATUS_REPLY (N2M)
  OPC_PRESET        = 0x04, // PRESET (M2N) -- apply a WLED preset id (see P_Preset)
  OPC_CONFIG        = 0x05, // CONFIG (M2N)
  OPC_SYNC          = 0x06, // SYNC Pulse (M2N)
  OPC_STREAM        = 0x07, // STREAM_M2N (M2N)
  OPC_CONTROL       = 0x08, // CONTROL (M2N) -- variable-length direct effect params (see layout below)
  OPC_OFFSET        = 0x09, // OFFSET (M2N) -- per-group offset_ms snapshot used by ARM_ON_SYNC + OFFSET_MODE controls
  OPC_GET_CONFIG    = 0x0A, // GET_CONFIG (M2N, 1B body=option) -> reply: same opcode N2M, body=P_Config (5B). Read-back of OPC_CONFIG-style options so the host can detect device-vs-host divergence on dialog open.
  OPC_HEADLESS      = 0x0B, // HEADLESS (M2N broadcast) -- symbolic Headless-catalog id + brightness; receiver expands locally via the shared Headless catalog (see racelink_headless.h). Added 2026-05-16 for Headless Mode; additive (slaves not built with the catalog reject it cleanly via parseBody length check). The opcode name was changed from OPC_SCENE on 2026-05-17 to free "SCENE" terminology for a future host-level RaceLink-Scene opcode (which today travels as OPC_CONTROL); wire-format byte value 0x0B is unchanged.
  OPC_INDICATE      = 0x0C, // INDICATE (M2N broadcast or unicast) -- short-lived status indicator overlay: P_Indicate (type + durationSec). Receiver looks up the type in the shared catalog (racelink_indicators.h), overlays the segment for durationSec seconds, then restores the pre-indicator state. durationSec==0 cancels any currently-running indicator without showing a new one. Animated only (BREATH/STROBE) per project rule.
  OPC_RF_CONFIG     = 0x0D, // SET_RF_CONFIG (M2N unicast, 12B P_RfConfig) -- write LoRa PHY parameters to the node and persist to NVS; the node ACKs then reboots onto the new settings (~50 ms delay so the ACK gets out before the link drops). Broadcast forbidden by design (analogous to OPC_CONFIG) -- a misconfigured node would drop off-channel and become unreachable. Added 2026-05-20 for the multi-gateway / runtime-RF feature.
  OPC_GET_RF_CONFIG = 0x0E, // GET_RF_CONFIG (M2N unicast, 1B reserved body) -> reply: same opcode N2M, body=P_RfConfig (12B). Read-back of the node's currently persisted PHY config so the host can detect drift between expected (host repo) and on-device (NVS) settings; used by the Setup-Change-Assistant.
  OPC_SEAT_COLORS   = 0x0F, // SEAT_COLORS (M2N broadcast, 3 + 3*count B) -- part of the pilots' colour table, sent before a race. RAM only on the node. See P_SeatColorsHead.
  OPC_TRACK_FX      = 0x10, // TRACK_FX (M2N broadcast, 7B P_TrackFx) -- soft overlay in a pilot's colour on a range of groups, during a race. Ends by itself; the running effect is never touched. See racelink_track_fx.h.
  OPC_FADE          = 0x11, // FADE (M2N broadcast, 5..22 B) -- dims whole groups to a share of their own brightness over a given time, and back. See P_FadeHead and racelink_fade.h.
  OPC_ACK           = 0x7E, // ACK (both directions, as response only)
  // Phase-D rename (2026-04-25): opcode values are invariant, only the
  // identifiers shifted: OPC_CONTROL -> OPC_PRESET (0x04), OPC_CONTROL_ADV
  // -> OPC_CONTROL (0x08). Byte-wire-compatible with older gateway/WLED
  // builds that still use the pre-rename names.
};

// -------------------- Payloads --------------------
// Master -> Node
struct __attribute__((packed)) P_GetDevices  { uint8_t groupId; uint8_t flags;        }; // 2B
struct __attribute__((packed)) P_SetGroup    { uint8_t groupId;                       }; // 1B
struct __attribute__((packed)) P_GetStatus   { uint8_t groupId; uint8_t flags;        }; // 2B
struct __attribute__((packed)) P_Preset      { uint8_t groupId; uint8_t flags; uint8_t presetId; uint8_t brightness; }; // 4B (OPC_PRESET; add palette later?)
struct __attribute__((packed)) P_Config      { uint8_t option; uint8_t data0; uint8_t data1; uint8_t data2; uint8_t data3; }; // 5B
// OPC_GET_CONFIG body — request to read one option's current device-side
// value. Reply uses the same opcode (N2M direction bit flipped) with a
// P_Config-shaped 5B body; ``data0..3`` carry the live value packed
// per-option in the same little-endian layout as the OPC_CONFIG write
// commands (uint8 / uint16 LE / uint16-pair). Unknown / write-only
// options (0x02 ClearMaster, 0x0F ClearAll, 0x81 Reboot, etc.) produce
// no reply; the host treats that as a timeout.
struct __attribute__((packed)) P_GetConfig   { uint8_t option;                       }; // 1B
// OPC_SYNC body: the clock of the master in ms, and flags. The device adjusts
// its timebase on every SYNC; pending arm-on-sync state materialises ONLY when
// SYNC_FLAG_TRIGGER_ARMED is set, so that the periodic SYNC cannot fire armed
// effects ahead of a deliberate one.
//
// ts24 starts again every 4 h 39 min 37 s. With SYNC_FLAG_TURNS the next byte
// says how often it has done so: ts24 and ``turns`` together are the complete
// 32-bit clock. Whoever sends the time sets the flag (gateway, headless master,
// the host for Ethernet networks); a gateway ignores it when it comes from the
// host, because it sends its own time.
// Without the flag that byte means nothing. It was a brightness until 1.0, and
// older devices send one there. A node of 1.0 ignores both flag and byte.
//
// Up to 1.0 the periodic SYNC had 4 bytes, without ``flags``. Nodes still take
// that form, so RULES[].req_len must be 0 (variable) for OPC_SYNC. A longer body
// than this one is dropped by every node released so far.
struct __attribute__((packed)) P_Sync        { uint8_t ts24_0; uint8_t ts24_1; uint8_t ts24_2; uint8_t turns; uint8_t flags; }; // 5B (4B up to 1.0, w/o flags) // 32-bit clock LSB first + flags
// Bit 1 is reserved for a future HAS_GROUP_MASK extension (selective fire).
static const uint8_t SYNC_FLAG_TRIGGER_ARMED = 0x01;
static const uint8_t SYNC_FLAG_TURNS         = 0x04;  // ``turns`` is valid
struct __attribute__((packed)) P_Stream      { uint8_t ctrl; uint8_t data[8];         }; // 9B
// OPC_HEADLESS body — symbolic Headless-catalog id + broadcast brightness.
// The receiver looks ``sceneId`` up in its compile-time Headless catalog
// (racelink_headless.h) and runs the local expansion. Used by the
// Headless-Mode master and by external software (e.g. FPVGate) so the
// same catalog drives both sides. Header receiver should be the
// 0xFF:FF:FF broadcast. (Body struct + field name keep "scene" naming
// because each catalog row is internally called a "Headless scene"; the
// rename was scoped to the wire opcode to avoid confusion with a future
// host-level OPC_SCENE that may replace OPC_CONTROL.)
struct __attribute__((packed)) P_Headless    { uint8_t sceneId; uint8_t brightness;  }; // 2B
// OPC_INDICATE body — symbolic indicator-id + duration in seconds. The
// receiver looks ``type`` up in the shared catalog (racelink_indicators.h)
// and overlays the segment for ``durationSec`` seconds, then restores the
// pre-indicator state. ``durationSec == 0`` is a cancel signal.
struct __attribute__((packed)) P_Indicate    { uint8_t type; uint8_t durationSec;    }; // 2B
// OPC_RF_CONFIG body -- write a complete LoRa PHY configuration to the
// node. All multi-byte fields are little-endian. The node validates
// ranges before applying; out-of-range values are NACKed with
// ACK_BAD_LEN (no dedicated "bad parameters" status exists today --
// structurally "rejected" is the same outcome from the host's view).
// On accept the node persists the new config to NVS, ACKs, and reboots
// with a short delay (~50 ms) so the master sees the ACK before the
// link drops. Bandwidth uses x10 scaling (e.g. 125.0 kHz -> 1250) so
// every SX1262-supported BW (7.81/10.42/15.63/20.83/31.25/41.67/
// 62.5/125/250/500 kHz) is exactly representable without float on the
// wire. Persistence is unconditional for LoRa-side RF_CONFIG; the
// gateway-only USB-CDC variant (GW_CMD_SET_RF_CONFIG) carries an
// explicit persist/volatile flag for channel-scan use.
struct __attribute__((packed)) P_RfConfig {
  uint32_t freq_hz;        // 4B LE -- center frequency, e.g. 867_700_000
  uint16_t bw_khz_x10;     // 2B LE -- bandwidth x10 (125.0 kHz -> 1250)
  uint8_t  sf;             // 1B    -- spreading factor 5..12
  uint8_t  cr_den;         // 1B    -- coding rate denominator 5..8 (4/5..4/8)
  uint8_t  sync_word;      // 1B    -- LoRa sync word (private-network selector)
  int8_t   tx_power_dbm;   // 1B    -- TX power, dBm (signed; SX1262: -9..+22)
  uint16_t preamble;       // 2B LE -- preamble length in symbols
}; // 12B
// OPC_GET_RF_CONFIG body -- request the node's currently persisted PHY
// configuration. Single reserved byte for future use (e.g. a channel-
// slot selector if per-node config becomes multi-slot). Reserved MUST
// be 0 today; the receiver treats non-zero as ACK_BAD_LEN.
struct __attribute__((packed)) P_GetRfConfig { uint8_t reserved;                       }; // 1B
// OPC_SEAT_COLORS (Master -> Node, RESP_NONE) -- variable-length body: this
// 3-byte head, then ``count`` colours of 3 bytes each (R, G, B) for the seats
// ``first`` .. ``first + count - 1``. A table of 8 seats takes two packets.
//   table: number of the colour table, 0..15. The host raises it whenever a
//          colour changes. A new number empties the node's table, so a node
//          that misses one packet knows which colours it lacks.
//   first: first seat index in this packet, 0..15
//   count: 1..SEAT_COLORS_PER_PACKET
struct __attribute__((packed)) P_SeatColorsHead { uint8_t table; uint8_t first; uint8_t count; }; // 3B
static const uint8_t SEAT_COLORS_PER_PACKET = 6;
static const uint8_t TRACK_FX_MAX_SEATS     = 16;  // 4-bit seat index in P_TrackFx.seat
static const uint8_t MAX_P_SEAT_COLORS      = 21;  // head + 6 * RGB
static_assert(MAX_P_SEAT_COLORS <= BODY_MAX, "MAX_P_SEAT_COLORS exceeds BODY_MAX");
// OPC_TRACK_FX (Master -> Node, RESP_NONE). The host decides everything; a
// node only checks whether its group lies in the range.
//   seat:      bits 0-3 seat index, bits 4-7 number of the colour table the
//              host means. A node holding another table uses neutral white
//              rather than a wrong pilot's colour.
//   tag:       per-seat counter. A node plays each (seat, tag) once, so a
//              repeated packet never triggers twice.
//   fromGroup, toGroup: range of group ids, inclusive, 1..254. from > to
//              wraps past 254 back to 1. Group 0 (Unconfigured) never matches.
//   style:     TrackFxStyle. Nodes ignore styles they do not know.
//   level:     peak strength, 0..255
//   dur50ms:   total duration in steps of 50 ms. Nodes enforce minimum fade
//              times, so a short duration cannot turn into a flash.
struct __attribute__((packed)) P_TrackFx {
  uint8_t seat;
  uint8_t tag;
  uint8_t fromGroup;
  uint8_t toGroup;
  uint8_t style;
  uint8_t level;
  uint8_t dur50ms;
}; // 7B
// APPEND-ONLY. Track effects run while pilots fly: a style must be soft, never
// a strobe or flash (those are the status indicators of OPC_INDICATE).
enum TrackFxStyle : uint8_t {
  TRACK_FX_TINT = 0,  // mix the seat colour into the running effect: fade in, hold, fade out
};
// OPC_FADE (Master -> Node, RESP_NONE) -- variable-length body: this 5-byte
// head, then 0..FADE_MAX_GROUPS group ids of one byte each. The node dims its
// output; the brightness it is set to never changes, so a fade to 0 and back
// brings every group to its own brightness again.
//   mode:       FadeMode, what the list of group ids means. Nodes ignore modes
//               they do not know.
//   id:         running number. The host sends every fade several times in a
//               row; a node acts on the first one it hears. Later ones carry
//               the time that is left.
//   level:      target, 0 (dark) .. 255 (undimmed)
//   durationMs: time to get there from wherever the node is now, little-endian
// What ends the dimming is up to the node, see racelink_fade.h.
struct __attribute__((packed)) P_FadeHead {
  uint8_t  mode;
  uint8_t  id;
  uint8_t  level;
  uint16_t durationMs;
}; // 5B
enum FadeMode : uint8_t {
  FADE_ONLY   = 0,  // only the groups in the list; an empty list is malformed
  FADE_EXCEPT = 1,  // all groups except those in the list; empty = everyone
};
static const uint8_t MAX_P_FADE      = BODY_MAX;
static const uint8_t FADE_MAX_GROUPS = 17;  // MAX_P_FADE minus the head
// OPC_OFFSET (Master -> Node, RESP_NONE) — variable-length 2..7 B body.
// First two bytes are always present:
//   Byte 0: groupId (0..254 = filter; 255 = broadcast to all groups)
//   Byte 1: mode    (OffsetMode enum below)
// The remaining bytes depend on mode (see OffsetMode comments). The receiver
// stores the parsed config in pending_change; it materialises into active
// at the next accepted OPC_CONTROL/OPC_PRESET (immediate-apply path) or at
// the OPC_SYNC that fires the queued effect (arm-on-sync path).
//
// Receivers compute their per-device offset_ms by evaluating the stored
// formula against their own current.groupId at the moment a CONTROL arms
// with OFFSET_MODE flag set. The per-device snapshot is then used by the
// SYNC handler's deferred-apply path. A subsequent OPC_OFFSET cannot
// retroactively shift an already-armed effect.
//
// Acceptance gate (strict symmetric, 2026-04-30):
//   The packet's OFFSET_MODE flag MUST match the receiver's effective
//   offset state. Both directions strict:
//     * F=1 + E=1 -> ACCEPT (use stored offset)
//     * F=0 + E=0 -> ACCEPT (normal immediate apply)
//     * F=1 + E=0 -> DROP   (use-offset request without configured offset)
//     * F=0 + E=1 -> DROP   (the device "stays in offset mode" until
//                            OPC_OFFSET(NONE) + materialisation transitions
//                            it out)
//   State transitions between "in offset mode" and "not in offset mode"
//   happen ONLY via OPC_OFFSET. CONTROL/PRESET packets dispatch effects
//   within the current state; they never transition the device's offset
//   configuration. The strict gate also gives Strategy A its broadcast
//   targeting: a single OPC_CONTROL with F=1 lands on exactly the
//   offset-configured devices.
// To leave offset mode the operator sends OPC_OFFSET(NONE) (sets
// pending=NONE so subsequent F=0 packets accept) followed by a
// materialisation event (OPC_PRESET, or ARM_ON_SYNC OPC_CONTROL with
// F=0 followed by OPC_SYNC). The scene_runner's ``offset_group(mode=none)``
// container performs both steps in one operator action.
//
// Variable length is signalled by req_len=0 in the rules table (same as
// OPC_CONTROL); body bounds are enforced in the receiver based on mode.
enum OffsetMode : uint8_t {
  OFFSET_MODE_NONE     = 0x00,  // no further payload (clears stored config; offset = 0)
  OFFSET_MODE_EXPLICIT = 0x01,  // +2 B: uint16 offset_ms (LE)
  OFFSET_MODE_LINEAR   = 0x02,  // +4 B: int16 base_ms (LE), int16 step_ms (LE)
                                //       offset = clamp(base + groupId * step, 0..65535)
  OFFSET_MODE_VSHAPE   = 0x03,  // +5 B: int16 base, int16 step, uint8 center
                                //       offset = clamp(base + |groupId - center| * step, 0..65535)
  OFFSET_MODE_MODULO   = 0x04,  // +5 B: int16 base, int16 step, uint8 cycle (0 -> 1)
                                //       offset = clamp(base + (groupId % cycle) * step, 0..65535)
  // 0x05..0xFE reserved for future modes (LOG2, STEP_BIN, RANDOM, ...)
};

// Worst-case OPC_OFFSET body size (mode header + largest payload). Used
// only for buffer sizing; the actual length is mode-driven.
static const uint8_t MAX_P_OFFSET = 7;
static_assert(MAX_P_OFFSET <= BODY_MAX, "MAX_P_OFFSET exceeds BODY_MAX");

// -------------------- Gateway USB events + commands (Master <-> Host) --------------------
// These constants do NOT travel over LoRa. They are USB-only event types
// emitted by the gateway firmware to the host (and command bytes from
// host to gateway) over the [0x00][LEN][TYPE][DATA] USB framing.
// They live in this shared header so the firmware and the host transport
// (racelink/transport/gateway_events.py) can never drift on the byte
// values — the same drift test that pins the wire protocol pins these.
//
// Gateway state-machine refactor (Batch B, 2026-04-28):
//   * EV_RX_WINDOW_OPEN (0xF1)  -> repurposed as EV_STATE_CHANGED.
//   * EV_RX_WINDOW_CLOSED (0xF2) -> retired; subsumed by EV_STATE_CHANGED(IDLE).
//   * EV_IDLE (0xF4)             -> repurposed as EV_TX_REJECTED.
//   * EV_STATE_REPORT (0xF5)     -> new; reply to GW_CMD_STATE_REQUEST.
//   * GW_CMD_STATE_REQUEST       -> new; host asks gateway for current state.
// The wire-vocabulary table in docs/PROTOCOL.md mirrors this set.
static const uint8_t EV_ERROR         = 0xF0;  // body: UTF-8 reason or reason code(s)
static const uint8_t EV_STATE_CHANGED = 0xF1;  // body: [state_byte, [metadata...]]
// 0xF2 retired (was EV_RX_WINDOW_CLOSED); subsumed by EV_STATE_CHANGED(IDLE).
static const uint8_t EV_TX_DONE       = 0xF3;  // body: 1 byte (last_len; legacy)
static const uint8_t EV_TX_REJECTED   = 0xF4;  // body: [type_full, reason_byte]
// EV_STATE_REPORT body: [state_byte, min_ms (u16 LE, 0 unless RX_WINDOW), version (3 B)].
// Gateways before 1.0.0 send it like EV_STATE_CHANGED, without the version.
static const uint8_t EV_STATE_REPORT  = 0xF5;
// EV_RF_CHANGED (0xF6) -- gateway emits after a GW_CMD_SET_RF_CONFIG /
// GW_CMD_GET_RF_CONFIG attempt. Body: [reason (1B), P_RfConfig (12B)].
// On success the embedded P_RfConfig reflects the newly active (and
// persisted, if persist_flag=1) values; on rejection it reflects the
// still-active NVS values so the host knows what stayed in effect. In
// persist mode the gateway sends this event BEFORE rebooting (~100 ms
// gap) so the host can render a "rebooting" UI before the link blinks.
static const uint8_t EV_RF_CHANGED    = 0xF6;  // body: [reason_byte, P_RfConfig]

// Reason codes carried in EV_RF_CHANGED body[0].
enum RfChangeReason : uint8_t {
  RF_CHANGE_OK              = 0x00,  // applied successfully (gateway reboots if persist=1)
  RF_CHANGE_REJECTED_RANGE  = 0x01,  // freq / SF / BW / CR / syncWord out of allowed range
  RF_CHANGE_REJECTED_CRC    = 0x02,  // NVS slot CRC mismatch on read-back
  RF_CHANGE_NVS_FAIL        = 0x03,  // NVS write failed
};

// Gateway state machine bytes carried inside EV_STATE_CHANGED /
// EV_STATE_REPORT body[0]. The state set depends on the gateway's
// default RX mode at boot:
//   * setDefaultRxContinuous (current setup): IDLE / TX / RX_WINDOW / ERROR.
//     IDLE means "in continuous RX, ready for the next host TX".
//   * setDefaultRxNone: RX / TX / RX_WINDOW / ERROR. RX means "actively
//     receiving"; there is no resting "doing nothing" state.
// The two sets are mutually exclusive at runtime (the gateway picks one
// at boot based on its mode and uses only that subset).
enum GatewayState : uint8_t {
  GW_STATE_IDLE      = 0x00,  // continuous RX, ready
  GW_STATE_TX        = 0x01,  // transmitting
  GW_STATE_RX_WINDOW = 0x02,  // bounded RX window open; metadata = uint16 min_ms LE
  GW_STATE_RX        = 0x03,  // active receive only (setDefaultRxNone mode)
  GW_STATE_ERROR     = 0xFE,  // fault; metadata = reason byte(s) or empty
};

// EV_TX_REJECTED reason codes carried in body[1]. body[0] echoes the
// rejected packet's type_full so the host can match the NACK to the
// offending send. The reason set is small on purpose — most rejections
// are txPending (single-slot scheduler busy); the others guard against
// host-side framing bugs.
static const uint8_t TX_REJECT_TXPENDING = 0x01;  // gateway already transmitting
static const uint8_t TX_REJECT_OVERSIZE  = 0x02;  // body too large for txBuf
static const uint8_t TX_REJECT_ZEROLEN   = 0x03;  // body empty / zero-length
static const uint8_t TX_REJECT_UNKNOWN   = 0xFF;

// Host -> Gateway USB-only command bytes (NOT LoRa opcodes). Sent as the
// TYPE byte in the [0x00][LEN][TYPE][DATA] framing. Gateway dispatches
// these in handleCommand() ahead of the wire-protocol DIR_M2N branch.
//
// IDENTIFY is the legacy port-discovery ping; STATE_REQUEST is the new
// (Batch B) gateway-state query that replies via EV_STATE_REPORT.
static const uint8_t GW_CMD_IDENTIFY      = 0x01;  // 1-byte payload [0x01]
// GW_CMD_SET_RF_CONFIG (0x02) -- write the gateway's own LoRa PHY config
// (NOT a LoRa opcode; this travels over USB-CDC only). Payload layout:
//   [GW_CMD_SET_RF_CONFIG=0x02][persist_flag (1B)][P_RfConfig (12B)]  -> 14B
// persist_flag bit 0 = GW_RF_PERSIST_NVS: 1 = persist to NVS + reboot;
// 0 = GW_RF_VOLATILE: apply for this session only (gateway reverts to
// NVS-default on next boot). Volatile mode powers the host's channel-
// scan workflow, sweeping channels without burning NVS write cycles
// (ESP32 NVS endurance is finite).
//
// After successful apply the gateway emits
// EV_RF_CHANGED(RF_CHANGE_OK, P_RfConfig) BEFORE rebooting (persist
// mode) or before resuming RX (volatile mode), so the host can update
// its UI before the link blinks. Validation rejects out-of-band
// frequencies (must lie within a legal ISM band -- enforced FW-side
// as 863..928 MHz) and unsupported SF/BW/CR combinations.
static const uint8_t GW_CMD_SET_RF_CONFIG = 0x02;  // payload: [persist_flag, P_RfConfig]
// GW_CMD_GET_RF_CONFIG (0x03) -- read the gateway's currently active
// PHY config. Payload: 1-byte [0x03] only. Gateway replies via
// EV_RF_CHANGED(RF_CHANGE_OK, P_RfConfig) with no side effect.
static const uint8_t GW_CMD_GET_RF_CONFIG = 0x03;  // 1-byte payload [0x03] -> EV_RF_CHANGED
static const uint8_t GW_CMD_STATE_REQUEST = 0x7F;  // 1-byte payload [0x7F] -> EV_STATE_REPORT

// Persist-flag values for GW_CMD_SET_RF_CONFIG payload byte 1.
static const uint8_t GW_RF_VOLATILE    = 0x00;  // apply now, revert to NVS on reboot (channel-scan)
static const uint8_t GW_RF_PERSIST_NVS = 0x01;  // apply now, persist to NVS, reboot onto new config

// -------------------- P_Control (variable-length, 3..21 B) --------------------
// Master -> Node, OPC_CONTROL. Direct effect-parameter packet (pre-rename:
// OPC_CONTROL_ADV / P_ControlAdv). First variable-length packet in RaceLink.
// Layout:
//   Byte 0   : groupId               (always)
//   Byte 1   : flags                 (always)  -- identical semantics/bit layout to OPC_PRESET
//                                                 (POWER_ON, ARM_ON_SYNC, HAS_BRI, FORCE_TT0,
//                                                  FORCE_REAPPLY, OFFSET_MODE); bits 6-7 reserved.
//                                                 Single host-side source of truth: racelink/domain/flags.py.
//   Byte 2   : fieldMask             (always)  -- which single-byte fields follow, in fixed order:
//                bit 0 RL_CTRL_F_BRIGHTNESS     -> +1 B u8
//                bit 1 RL_CTRL_F_MODE           -> +1 B u8   (WLED effect index)
//                bit 2 RL_CTRL_F_SPEED          -> +1 B u8
//                bit 3 RL_CTRL_F_INTENSITY      -> +1 B u8
//                bit 4 RL_CTRL_F_CUSTOM1        -> +1 B u8
//                bit 5 RL_CTRL_F_CUSTOM2        -> +1 B u8
//                bit 6 RL_CTRL_F_CUSTOM3_CHECKS -> +1 B (bits 0-4 custom3, bits 5-7 check1/2/3)
//                bit 7 RL_CTRL_F_EXT            -> extMask byte + extended payload follows
//   Byte X   : extMask               (only if RL_CTRL_F_EXT set) -- extended fields in fixed order:
//                bit 0 RL_CTRL_E_PALETTE        -> +1 B u8
//                bit 1 RL_CTRL_E_COLOR1         -> +3 B RGB
//                bit 2 RL_CTRL_E_COLOR2         -> +3 B RGB
//                bit 3 RL_CTRL_E_COLOR3         -> +3 B RGB
//                bits 4-7 reserved
// Max body when all fields present: 3 + 7 + 1 + 1 + 9 = 21 bytes  (<= BODY_MAX=22, 1 B reserve).
// Variable length: RULES[] uses req_len=0 -> decide_response() skips length check.
// Fallback to fixed-length struct: see project plan doc, section "Fallback zu fixed-length".

static const uint8_t RL_CTRL_F_BRIGHTNESS     = 0x01;
static const uint8_t RL_CTRL_F_MODE           = 0x02;
static const uint8_t RL_CTRL_F_SPEED          = 0x04;
static const uint8_t RL_CTRL_F_INTENSITY      = 0x08;
static const uint8_t RL_CTRL_F_CUSTOM1        = 0x10;
static const uint8_t RL_CTRL_F_CUSTOM2        = 0x20;
static const uint8_t RL_CTRL_F_CUSTOM3_CHECKS = 0x40;
static const uint8_t RL_CTRL_F_EXT            = 0x80;

static const uint8_t RL_CTRL_E_PALETTE        = 0x01;
static const uint8_t RL_CTRL_E_COLOR1         = 0x02;
static const uint8_t RL_CTRL_E_COLOR2         = 0x04;
static const uint8_t RL_CTRL_E_COLOR3         = 0x08;

// Packing of custom3_checks byte
static const uint8_t RL_CTRL_C3_MASK     = 0x1F; // bits 0-4
static const uint8_t RL_CTRL_CHECK1_BIT  = 0x20; // bit 5
static const uint8_t RL_CTRL_CHECK2_BIT  = 0x40; // bit 6
static const uint8_t RL_CTRL_CHECK3_BIT  = 0x80; // bit 7

// Worst-case body size for OPC_CONTROL (all fields present incl. extMask + all 3 colors).
static const uint8_t MAX_P_CONTROL = 21;
static_assert(MAX_P_CONTROL <= BODY_MAX, "MAX_P_CONTROL exceeds BODY_MAX");

// Node -> Master
struct __attribute__((packed)) P_IdentifyReply { uint8_t fw; uint8_t caps; uint8_t groupId; uint8_t mac6[6]; }; // 9B; fw = release_byte()
//struct __attribute__((packed)) P_StatusReply   { uint8_t fw_major; uint8_t fw_minor; uint8_t fw_patch; uint16_t vbat_mV; int8_t rssi; int8_t snr; };   // 7B
// effectId carries the active WLED segment mode index (renamed from presetId
// 2026-04-25 — wire format unchanged, semantics shift). A future OPC_STATUS_EXT
// will carry the full DeviceState snapshot (mode/speed/customs/colors/etc.).
struct __attribute__((packed)) P_StatusReply   { uint8_t flags; uint8_t configByte; uint8_t effectId; uint8_t brightness; uint16_t vbat_mV; int8_t rssi; int8_t snr; };   // 8B

// ACK (both directions, response only)
enum AckStatus : uint8_t { ACK_OK=0, ACK_BAD_TYPE=1, ACK_BAD_LEN=2, ACK_UNAUTHORIZED=3, ACK_BUSY=4, ACK_ERROR=5 };
struct __attribute__((packed)) P_Ack { uint8_t echo_opcode7; uint8_t status; uint8_t seq; }; // seq currently 0

static_assert(sizeof(P_Preset) <= BODY_MAX, "P_Preset too large");
static_assert(sizeof(P_Config) <= BODY_MAX, "P_Config too large");
static_assert(sizeof(P_GetConfig) <= BODY_MAX, "P_GetConfig too large");
static_assert(sizeof(P_Sync) <= BODY_MAX, "P_Sync too large");
static_assert(sizeof(P_Stream) <= BODY_MAX, "P_Stream too large");
static_assert(sizeof(P_Headless) <= BODY_MAX, "P_Headless too large");
static_assert(sizeof(P_Indicate) <= BODY_MAX, "P_Indicate too large");
static_assert(sizeof(P_RfConfig) == 12, "P_RfConfig must be exactly 12 bytes (wire contract)");
static_assert(sizeof(P_RfConfig) <= BODY_MAX, "P_RfConfig too large");
static_assert(sizeof(P_GetRfConfig) <= BODY_MAX, "P_GetRfConfig too large");
static_assert(sizeof(P_SeatColorsHead) + 3 * SEAT_COLORS_PER_PACKET == MAX_P_SEAT_COLORS,
              "MAX_P_SEAT_COLORS must hold the head and all colours of a packet");
static_assert(sizeof(P_TrackFx) == 7, "P_TrackFx must be exactly 7 bytes (wire contract)");
static_assert(sizeof(P_FadeHead) + FADE_MAX_GROUPS == MAX_P_FADE,
              "MAX_P_FADE must hold the head and a full list of groups");
static_assert(sizeof(P_IdentifyReply) <= BODY_MAX, "P_IdentifyReply too large");
static_assert(sizeof(P_StatusReply) <= BODY_MAX, "P_StatusReply too large");
static_assert(sizeof(P_Ack) <= BODY_MAX, "P_Ack too large");

// -------------------- Response policy registry --------------------
enum RespPolicy : uint8_t { RESP_NONE=0, RESP_ACK=1, RESP_SPECIFIC=2 };

struct PacketRule {
  uint8_t  opcode7;     // shared opcode (7-bit)
  uint8_t  req_dir;     // DIR_M2N or DIR_N2M: who normally sends the request
  RespPolicy policy;    // how to answer a request
  uint8_t  rsp_opcode7; // for SPECIFIC: opcode7 of the reply (usually identical to request opcode7)
  uint8_t  req_len;     // expected body length for request
  uint8_t  rsp_len;     // expected body length for reply (0 if RESP_NONE / RESP_ACK)
  const char* name;     // debug label
};

// Forward decl of size helpers
template<typename T> constexpr uint8_t SZ() { return (uint8_t)sizeof(T); }

// Rules (keep small and constexpr-friendly)
static constexpr PacketRule RULES[] = {
  // OPC_DEVICES: GET_DEVICES (M2N, 2B) -> IDENTIFY_REPLY (N2M, 10B)
  { OPC_DEVICES,    DIR_M2N, RESP_SPECIFIC, OPC_DEVICES, SZ<P_GetDevices>(),  SZ<P_IdentifyReply>(), "DEVICES/IDENTIFY" },
  // SET_GROUP (M2N, 1B) -> ACK
  { OPC_SET_GROUP,  DIR_M2N, RESP_ACK,      OPC_ACK,     SZ<P_SetGroup>(),    SZ<P_Ack>(),           "SET_GROUP" },
  // OPC_STATUS: GET_STATUS (M2N, 2B) -> STATUS_REPLY (N2M, 8B)
  { OPC_STATUS,     DIR_M2N, RESP_SPECIFIC, OPC_STATUS,  SZ<P_GetStatus>(),   SZ<P_StatusReply>(),   "STATUS" },
  // OPC_PRESET: PRESET (M2N, 4B) -> no response
  { OPC_PRESET,     DIR_M2N, RESP_NONE,     0,           SZ<P_Preset>(),      0,                     "PRESET" },
  // OPC_CONTROL: direct effect-parameter packet (M2N, variable length 3..21B) -> no response.
  // req_len = 0 signals variable length; decide_response() at the check below skips the
  // length comparison when req_len == 0. Body layout is documented above near P_Control.
  { OPC_CONTROL,    DIR_M2N, RESP_NONE,     0,           0 /*variable*/,      0,                     "CONTROL" },
  // CONFIG (M2N, 5B) -> ACK
  { OPC_CONFIG,     DIR_M2N, RESP_ACK,      OPC_ACK,     SZ<P_Config>(),      SZ<P_Ack>(),           "CONFIG" },
  // OPC_SYNC: SYNC (M2N, variable 4..5B) -> no response.
  // req_len = 0 signals variable length; legacy 4B form has no flags byte
  // (clock-tick only, up to 1.0), 5B form carries SYNC_FLAG_* in the trailing byte.
  { OPC_SYNC,       DIR_M2N, RESP_NONE,     0,           0 /*variable*/,      0,                     "SYNC" },
  // OPC_OFFSET: variable-length offset config (M2N, 2..7B) -> no response.
  // req_len = 0 signals variable length; receiver decodes mode-specific
  // payload sizing — see OffsetMode enum above.
  { OPC_OFFSET,     DIR_M2N, RESP_NONE,     0,           0 /*variable*/,      0,                     "OFFSET" },
  // OPC_STREAM: STREAM_M2N (M2N, 9B) -> ACK (only last packet in stream)
  { OPC_STREAM,     DIR_M2N, RESP_ACK,      OPC_ACK,     SZ<P_Stream>(),      SZ<P_Ack>(),           "STREAM_M2N" },
  // OPC_GET_CONFIG: read-back of an OPC_CONFIG-style option (M2N, 1B body=option)
  // -> reply: same opcode with N2M direction bit, body=P_Config (5B) carrying
  // option + data0..3 packed per the matching write command's layout. Used by
  // the host's "Device Options" dialog to detect host-vs-device divergence on
  // open; absent reply means "device does not expose this option for read".
  { OPC_GET_CONFIG, DIR_M2N, RESP_SPECIFIC, OPC_GET_CONFIG, SZ<P_GetConfig>(), SZ<P_Config>(),       "GET_CONFIG" },
  // OPC_HEADLESS: Headless-Mode trigger (M2N broadcast, 2B body) -> no response.
  { OPC_HEADLESS,   DIR_M2N, RESP_NONE,     0,           SZ<P_Headless>(),    0,                     "HEADLESS" },
  // OPC_INDICATE: short-lived status indicator overlay (M2N, 2B body) -> no response.
  { OPC_INDICATE,   DIR_M2N, RESP_NONE,     0,           SZ<P_Indicate>(),    0,                     "INDICATE" },
  // OPC_RF_CONFIG: write LoRa PHY config to a node (M2N unicast, 12B P_RfConfig) -> ACK.
  // Node validates, persists to NVS, ACKs, then reboots (~50 ms delay). Broadcast forbidden.
  { OPC_RF_CONFIG,     DIR_M2N, RESP_ACK,      OPC_ACK,           SZ<P_RfConfig>(),    SZ<P_Ack>(),      "RF_CONFIG" },
  // OPC_GET_RF_CONFIG: read-back of the node's persisted PHY config (M2N unicast,
  // 1B reserved body) -> reply: same opcode N2M, body = P_RfConfig (12B).
  { OPC_GET_RF_CONFIG, DIR_M2N, RESP_SPECIFIC, OPC_GET_RF_CONFIG, SZ<P_GetRfConfig>(), SZ<P_RfConfig>(), "GET_RF_CONFIG" },
  // OPC_SEAT_COLORS: pilots' colour table (M2N broadcast, variable 6..21B) -> no response.
  // req_len = 0 signals variable length; the receiver checks count against the length.
  { OPC_SEAT_COLORS, DIR_M2N, RESP_NONE,    0,           0 /*variable*/,      0,                     "SEAT_COLORS" },
  // OPC_TRACK_FX: soft overlay on a range of groups (M2N broadcast, 7B) -> no response.
  { OPC_TRACK_FX,    DIR_M2N, RESP_NONE,    0,           SZ<P_TrackFx>(),     0,                     "TRACK_FX" },
  // OPC_FADE: dim groups to a share of their brightness (M2N broadcast, variable 5..22B) -> no response.
  // req_len = 0 signals variable length; the receiver checks mode and list.
  { OPC_FADE,        DIR_M2N, RESP_NONE,    0,           0 /*variable*/,      0,                     "FADE" },
};

// Lookup by 7-bit opcode
inline const PacketRule* find_rule(uint8_t opcode7) {
  for (size_t i=0; i<sizeof(RULES)/sizeof(RULES[0]); ++i) {
    if (RULES[i].opcode7 == opcode7) return &RULES[i];
  }
  return nullptr;
}

// Decide the response for an incoming packet header + body length.
// Returns policy and the response type (full type including flipped dir & opcode) if applicable.
struct RespDecision {
  RespPolicy policy;
  uint8_t    resp_type; // valid if policy != RESP_NONE
};
inline RespDecision decide_response(uint8_t in_type, uint8_t in_body_len) {
  RespDecision d{ RESP_NONE, 0 };
  const uint8_t dir = type_dir(in_type);
  const uint8_t opc = type_base(in_type);
  const PacketRule* r = find_rule(opc);
  if (!r) return d;
  // only requests (from req_dir side) trigger a response
  if (r->req_dir != dir) return d;
  // basic body length sanity (optional: relax in production)
  // NOTE: req_len == 0 means "variable length" (e.g. OPC_CONTROL_ADV) -- length check is skipped.
  if (r->req_len && in_body_len != r->req_len) {
    // we could return NACK here, but NACK not requested now
    return d;
  }
  if (r->policy == RESP_ACK) {
    d.policy = RESP_ACK;
    d.resp_type = make_type(flip_dir(dir), OPC_ACK);
  } else if (r->policy == RESP_SPECIFIC) {
    d.policy = RESP_SPECIFIC;
    d.resp_type = make_type(flip_dir(dir), r->rsp_opcode7);
  }
  return d;
}

// -------------------- Pack/Unpack helpers --------------------
inline void put3(uint8_t dst[3], const uint8_t src[3]) { dst[0]=src[0]; dst[1]=src[1]; dst[2]=src[2]; }
inline bool isBroadcast3(const uint8_t r3[3]) { return r3[0]==0xFF && r3[1]==0xFF && r3[2]==0xFF; } // TODO: put all helpers in racelink_transport_core.h or collect all here?

inline bool parseHeader(const uint8_t* buf, uint8_t len, Header7& h) {
  if (len < sizeof(Header7)) return false;
  const Header7* src = reinterpret_cast<const Header7*>(buf);
  for (int i=0;i<3;i++){ h.sender[i]=src->sender[i]; h.receiver[i]=src->receiver[i]; }
  h.type = src->type;
  return true;
}

template<typename PayloadT>
inline bool parseBody(const uint8_t* buf, uint8_t len, PayloadT& out) {
  const uint8_t need = (uint8_t)(sizeof(Header7) + sizeof(PayloadT));
  if (len != need) return false;                      // exakter Match ist hier safer
  const uint8_t* body = buf + sizeof(Header7);
  memcpy(&out, body, sizeof(PayloadT));               // direkter memcpy reicht (PayloadT packed!)
  return true;
}

template<typename PayloadT>
inline uint8_t build(uint8_t* out, const uint8_t s3[3], const uint8_t r3[3], uint8_t full_type, const PayloadT& p) {
  Header7* h = reinterpret_cast<Header7*>(out);
  put3(h->sender, s3); put3(h->receiver, r3); h->type = full_type;
  uint8_t* body = out + sizeof(Header7);
  const uint8_t bodyLen = (uint8_t)sizeof(PayloadT);
  for (uint8_t i=0;i<bodyLen;i++) body[i] = reinterpret_cast<const uint8_t*>(&p)[i];
  return (uint8_t)(sizeof(Header7) + bodyLen);
}

inline uint8_t build_empty(uint8_t* out, const uint8_t s3[3], const uint8_t r3[3], uint8_t full_type) {
  Header7* h = reinterpret_cast<Header7*>(out);
  put3(h->sender, s3); put3(h->receiver, r3); h->type = full_type;
  return (uint8_t)sizeof(Header7);
}

struct StreamCtrl {
  bool start;
  bool stop;
  uint8_t packets_left;
};

inline uint8_t encode_stream_ctrl(bool start, bool stop, uint8_t packets_left) {
  uint8_t ctrl = (start ? 0x80U : 0x00U) | (stop ? 0x40U : 0x00U);
  return static_cast<uint8_t>(ctrl | (packets_left & 0x3FU));
}

inline StreamCtrl decode_stream_ctrl(uint8_t ctrl) {
  StreamCtrl decoded{};
  decoded.start = (ctrl & 0x80U) != 0U;
  decoded.stop = (ctrl & 0x40U) != 0U;
  decoded.packets_left = static_cast<uint8_t>(ctrl & 0x3FU);
  return decoded;
}

} // namespace RaceLinkProto
