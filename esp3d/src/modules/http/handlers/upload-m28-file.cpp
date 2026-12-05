/*
 upload-m28-file.cpp - ESP3D http handle

 Uploads a file to the printer's SD card with the Marlin binary file transfer
 protocol ("M28 B1", needs BINARY_FILE_TRANSFER enabled in Marlin).

 Protocol reference (packet format, sync numbers, ok/rs/ss/PFT responses):
 https://github.com/MarlinFirmware/Marlin/blob/bugfix-2.1.x/Marlin/src/feature/binary_stream.h

 Copyright (c) 2024. All rights reserved.

 This code is free software; you can redistribute it and/or
 modify it under the terms of the GNU Lesser General Public
 License as published by the Free Software Foundation; either
 version 2.1 of the License, or (at your option) any later version.

 This code is distributed in the hope that it will be useful,
 but WITHOUT ANY WARRANTY; without even the implied warranty of
 MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 Lesser General Public License for more details.

 You should have received a copy of the GNU Lesser General Public
 License along with This code; if not, write to the Free Software
 Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/
#include "../../../include/esp3d_config.h"
#if defined(HTTP_FEATURE) && (COMMUNICATION_PROTOCOL == RAW_SERIAL) && \
    defined(ARDUINO_ARCH_ESP32)
// at the moment only ESP32 is supported
#include <WebServer.h>

#include <algorithm>
#include <vector>

#include "../../authentication/authentication_service.h"
#include "../http_server.h"

#ifdef USB_SERIAL_FEATURE
#include "../../usb-serial/usb_serial_service.h"
#define SerialService esp3d_usb_serial_service
#else
#include "../../serial/serial_service.h"
#define SerialService esp3d_serial_service
#endif

#define m28_log(...) esp3d_log_d(__VA_ARGS__)

// Number of packets sent ahead of the printer's acknowledgements.
// M28_UPLOAD_WINDOW * 64 bytes must fit in the printer's serial RX buffer
// (Marlin RX_BUFFER_SIZE): when the printer is busy writing to the SD card the
// UART keeps receiving, and anything beyond the buffer is lost.
#ifndef M28_UPLOAD_WINDOW
#define M28_UPLOAD_WINDOW 16
#endif

namespace {

// ---------------------------------------------------------------------------
// Protocol constants
// ---------------------------------------------------------------------------

constexpr uint16_t kHeaderSize = 8;
constexpr uint16_t kFooterSize = 2;
// 64 bytes on the wire per packet: one USB full-speed packet, and below
// Marlin's MAX_CMD_SIZE (96) packet buffer.
constexpr uint16_t kPacketSize = 64;
constexpr uint16_t kMaxPayload = kPacketSize - kHeaderSize - kFooterSize;

constexpr uint8_t kWindow = M28_UPLOAD_WINDOW;
// Packets per USB transfer: fewer, larger transfers than one per packet
constexpr size_t kTxBatch = 4 * kPacketSize;
static_assert(kWindow >= 1 && kWindow <= 64 && (kWindow & (kWindow - 1)) == 0,
              "M28_UPLOAD_WINDOW must be a power of two between 1 and 64");

constexpr uint32_t kAckTimeoutMs = 2000;      // no progress -> resend window
constexpr uint8_t kMaxResendRounds = 10;      // resend rounds without progress
constexpr uint32_t kCommandTimeoutMs = 3000;  // ASCII command response
constexpr uint32_t kFileOpTimeoutMs = 10000;  // SD open/close can be slow
constexpr uint32_t kProgressReportMs = 5000;

// meta byte = protocol << 4 | type (Marlin binary_stream.h)
constexpr uint8_t kMetaSync = 0x01;         // CONTROL/SYNC, not sequenced
constexpr uint8_t kMetaStreamClose = 0x02;  // CONTROL/CLOSE, back to ASCII
constexpr uint8_t kMetaFileOpen = 0x11;
constexpr uint8_t kMetaFileClose = 0x12;
constexpr uint8_t kMetaFileWrite = 0x13;
constexpr uint8_t kMetaFileAbort = 0x14;

// ---------------------------------------------------------------------------
// Serial helpers
// ---------------------------------------------------------------------------

inline bool printer_connected() {
#ifdef USB_SERIAL_FEATURE
  return SerialService.started() && SerialService.isConnected();
#else
  return SerialService.started();
#endif
}

// While muted, the serial service does not turn printer output into messages
// for the clients; readBytes() still returns everything.
inline void mute_serial_service(bool mute) {
#ifdef USB_SERIAL_FEATURE
  SerialService.mute(mute);
#else
  (void)mute;
#endif
}

inline bool serial_write(const uint8_t* data, size_t len) {
  return SerialService.writeBytes(data, len) == len;
}

inline bool serial_write(const String& text) {
  return serial_write(reinterpret_cast<const uint8_t*>(text.c_str()),
                      text.length());
}

inline bool starts_with(const char* text, const char* prefix) {
  return strncmp(text, prefix, strlen(prefix)) == 0;
}

// "ok12" with prefix "ok" -> 12, -1 if the prefix is not followed by a number
int number_after(const char* line, const char* prefix) {
  if (!starts_with(line, prefix)) {
    return -1;
  }
  const char* digits = line + strlen(prefix);
  if (!isdigit(static_cast<unsigned char>(*digits))) {
    return -1;
  }
  return atoi(digits);
}

// Answer that ends an ASCII command: "ok" or "ok <extra>" (ADVANCED_OK)
inline bool is_ascii_ok(const char* line) {
  return strcmp(line, "ok") == 0 || starts_with(line, "ok ");
}

// Splits the printer output into lines.
class LineReader {
 public:
  void reset() {
    _rx_len = _rx_pos = _len = 0;
    _line[0] = 0;
  }

  // Returns true when a complete line is available in line()
  bool poll() {
    for (;;) {
      if (_rx_pos >= _rx_len) {
        _rx_pos = 0;
        _rx_len = SerialService.readBytes(_rx, sizeof(_rx));
        if (_rx_len == 0 || _rx_len > sizeof(_rx)) {
          _rx_len = 0;
          return false;
        }
      }
      const char c = static_cast<char>(_rx[_rx_pos++]);
      if (c == '\n') {
        _line[_len] = 0;
        _len = 0;
        return true;
      }
      if (c == '\r' || c == 0) {
        continue;
      }
      if (_len < sizeof(_line) - 1) {
        _line[_len++] = c;
      }
    }
  }

  const char* line() const { return _line; }

 private:
  uint8_t _rx[128];
  size_t _rx_len = 0;
  size_t _rx_pos = 0;
  char _line[160];
  size_t _len = 0;
};

// Calls on_line(line) for each received line until it returns non zero.
// Returns that value (> 0 success, < 0 failure), or 0 on timeout.
// With restart_on_line, the timeout restarts on every line (long listings),
// bounded by max_ms.
template <typename OnLine>
int wait_lines(LineReader& reader, OnLine&& on_line, uint32_t timeout_ms,
               bool restart_on_line = false, uint32_t max_ms = 60000) {
  const uint32_t begin = millis();
  uint32_t start = begin;
  for (;;) {
    while (reader.poll()) {
      const int result = on_line(reader.line());
      if (result != 0) {
        return result;
      }
      if (restart_on_line) {
        start = millis();
      }
    }
    const uint32_t now = millis();
    if (now - start >= timeout_ms || now - begin >= max_ms) {
      return 0;
    }
    if (!printer_connected()) {
      return -1;
    }
    vTaskDelay(1);
  }
}

// ---------------------------------------------------------------------------
// Binary packet
// ---------------------------------------------------------------------------

uint16_t fletcher16(uint16_t checksum, uint8_t value) {
  const uint16_t low = ((checksum & 0xFF) + value) % 255;
  return ((((checksum >> 8) + low) % 255) << 8) | low;
}

struct Packet {
  uint8_t data[kPacketSize];
  uint16_t size = 0;  // bytes to send

  // token(2) sync(1) meta(1) length(2) header checksum(2) [payload checksum(2)]
  // Marlin reads no payload checksum for an empty packet: sending one would
  // leave 2 stray bytes, which after a stream CLOSE prefix the next G-code.
  void build(uint8_t meta, uint8_t sync, const uint8_t* payload, uint16_t len) {
    if (len > kMaxPayload) {
      len = kMaxPayload;
    }
    data[0] = 0xAD;  // token 0xB5AD, little endian
    data[1] = 0xB5;
    data[2] = sync;
    data[3] = meta;
    data[4] = len & 0xFF;
    data[5] = len >> 8;
    uint16_t checksum = 0;
    for (uint8_t i = 2; i < 6; i++) {
      checksum = fletcher16(checksum, data[i]);
    }
    data[6] = checksum & 0xFF;
    data[7] = checksum >> 8;
    if (len == 0) {
      size = kHeaderSize;
      return;
    }
    // the packet checksum continues over the header checksum bytes
    checksum = fletcher16(checksum, data[6]);
    checksum = fletcher16(checksum, data[7]);
    for (uint16_t i = 0; i < len; i++) {
      data[kHeaderSize + i] = payload[i];
      checksum = fletcher16(checksum, payload[i]);
    }
    data[kHeaderSize + len] = checksum & 0xFF;
    data[kHeaderSize + len + 1] = checksum >> 8;
    size = kHeaderSize + len + kFooterSize;
  }
};

// ---------------------------------------------------------------------------
// 8.3 file names
// ---------------------------------------------------------------------------

// Marlin without LONG_FILENAME_WRITE_SUPPORT only creates strict 8.3 names
bool is_dos_char(char c) {
  if (c <= 0x20 || c >= 0x7F) {
    return false;
  }
  return strchr("|<>^+=?/[];,*\"\\.:", c) == nullptr;
}

String dos_part(const String& text, size_t max_len) {
  String result;
  for (size_t i = 0; i < text.length() && result.length() < max_len; i++) {
    char c = text[i];
    if (c >= 'a' && c <= 'z') {
      c -= 'a' - 'A';
    }
    result += is_dos_char(c) ? c : '_';
  }
  return result;
}

struct SdEntry {
  String path;  // as listed by M20, without leading '/'
  uint32_t size;
};

// ---------------------------------------------------------------------------
// Upload session
// ---------------------------------------------------------------------------

class M28Session {
 public:
  bool begin(const String& requested, String& error);
  bool write(const uint8_t* data, size_t len, String& error);
  bool finish(String& error, String& warning);
  void abort();

  bool active() const { return _active; }
  const String& stored_path() const { return _path; }
  // payload bytes the printer has acknowledged (the window is still in flight)
  uint32_t acked_bytes() const {
    const uint32_t in_flight =
        static_cast<uint8_t>(_next - _base) * static_cast<uint32_t>(_payload);
    return _bytes > in_flight ? _bytes - in_flight : 0;
  }

 private:
  void reset_state();

  // ASCII mode
  void drain(uint32_t quiet_ms, uint32_t max_ms);
  template <typename OnLine>
  bool command(const String& cmd, uint32_t timeout_ms, OnLine&& on_line);
  bool command(const String& cmd, uint32_t timeout_ms) {
    return command(cmd, timeout_ms, [](const char*) {});
  }
  bool mount_sd(String& error);
  bool list_sd(std::vector<SdEntry>& entries, String& error);
  bool resolve_target(const String& requested, String& error);

  // Binary mode
  void on_binary_line(const char* line);
  void on_ack(uint8_t sync);
  void on_resend_request(uint8_t sync);
  bool service(String& error);
  void send_slot(uint8_t sync);
  void flush_tx();
  bool queue_packet(uint8_t meta, const uint8_t* payload, uint16_t len,
                    String& error);
  bool wait_acked(String& error);
  bool file_command(uint8_t meta, const uint8_t* payload, uint16_t len,
                    String& pft, String& error);
  bool query_sync(uint32_t timeout_ms, String& error);
  bool close_stream(String& error);
  void recover_stale_binary_session();
  void report_progress(bool final);

  LineReader _reader;

  // sliding window: packets [_base, _next) are sent, not yet acknowledged
  Packet _window[kWindow];
  uint8_t _base = 0;
  uint8_t _next = 0;
  uint8_t _resend_from = 0;
  bool _resend_pending = false;
  uint8_t _resend_rounds = 0;
  uint32_t _last_progress_ms = 0;
  uint16_t _payload = kMaxPayload;
  uint8_t _tx[kTxBatch];  // packets waiting for flush_tx()
  size_t _tx_len = 0;

  bool _expect_pft = false;
  bool _pft_seen = false;
  String _pft;
  bool _ss_seen = false;
  uint8_t _ss_sync = 0;
  int _ss_buffer = 0;
  String _fatal;

  bool _active = false;
  bool _binary = false;       // printer is in binary mode
  bool _used_binary = false;  // binary CLOSE/ABORT unmount the SD card
  bool _open_sent = false;
  bool _file_open = false;
  String _path;  // target on the printer SD, e.g. "BENCHY~1.GCO"
  uint32_t _bytes = 0;
  uint32_t _started_ms = 0;
  uint32_t _last_report_ms = 0;
};

void M28Session::reset_state() {
  _reader.reset();
  _base = _next = _resend_from = 0;
  _resend_pending = false;
  _resend_rounds = 0;
  _last_progress_ms = 0;
  _payload = kMaxPayload;
  _tx_len = 0;
  _expect_pft = _pft_seen = _ss_seen = false;
  _pft = "";
  _fatal = "";
  _active = _binary = _used_binary = _open_sent = _file_open = false;
  _path = "";
  _bytes = 0;
}

void M28Session::drain(uint32_t quiet_ms, uint32_t max_ms) {
  wait_lines(
      _reader,
      [](const char* line) {
        if (line[0]) {
          m28_log("printer: %s", line);
        }
        return 0;
      },
      quiet_ms, true, max_ms);
}

template <typename OnLine>
bool M28Session::command(const String& cmd, uint32_t timeout_ms,
                         OnLine&& on_line) {
  if (!serial_write(cmd)) {
    return false;
  }
  return wait_lines(
             _reader,
             [&](const char* line) {
               if (is_ascii_ok(line)) {
                 return 1;
               }
               on_line(line);
               return 0;
             },
             timeout_ms, true, 60000) > 0;
}

bool M28Session::mount_sd(String& error) {
  bool card_ok = false;
  command("M21\n", 5000, [&](const char* line) {
    if (strstr(line, "SD card ok")) {
      card_ok = true;
    }
  });
  if (!card_ok) {
    error = "Printer SD card could not be mounted (M21)";
  }
  return card_ok;
}

bool M28Session::list_sd(std::vector<SdEntry>& entries, String& error) {
  if (!mount_sd(error)) {
    return false;
  }
  bool listing = false;
  bool no_media = false;
  if (!serial_write(String("M20\n"))) {
    error = "Serial write failed";
    return false;
  }
  const int result = wait_lines(
      _reader,
      [&](const char* line) {
        if (!listing) {
          if (strstr(line, "Begin file list")) {
            listing = true;
          } else if (strstr(line, "No media")) {
            no_media = true;
            return -1;
          }
          return 0;
        }
        if (strstr(line, "End file list")) {
          return 1;
        }
        // "NAME.GCO 1234" or "/DIR/NAME.GCO 1234"
        const char* space = strchr(line, ' ');
        if (space && entries.size() < 2000) {
          String path = String(line).substring(0, space - line);
          while (path.startsWith("/")) {
            path.remove(0, 1);
          }
          entries.push_back({path, (uint32_t)strtoul(space + 1, nullptr, 10)});
        }
        return 0;
      },
      kCommandTimeoutMs, true, 60000);
  // the "ok" of M20
  wait_lines(
      _reader, [](const char* line) { return is_ascii_ok(line) ? 1 : 0; },
      500);
  if (result <= 0) {
    error = no_media ? "Printer reports no SD card"
                     : "Could not list the printer SD card (M20)";
    return false;
  }
  return true;
}

// Maps the requested name to a strict 8.3 name the printer can create:
//   "test.gcode"            -> "TEST.GCO"
//   "Benchy PLA 0.2.gcode"  -> "BENCHY~1.GCO" (first free ~N on the card)
bool M28Session::resolve_target(const String& requested, String& error) {
  String request = requested;
  request.trim();
  while (request.startsWith("/")) {
    request.remove(0, 1);
  }
  const int slash = request.lastIndexOf('/');
  String dir = slash >= 0 ? request.substring(0, slash + 1) : "";
  dir.toUpperCase();
  const String base = slash >= 0 ? request.substring(slash + 1) : request;
  const int dot = base.lastIndexOf('.');
  String stem = dos_part(dot >= 0 ? base.substring(0, dot) : base, 64);
  const String ext = dot >= 0 ? dos_part(base.substring(dot + 1), 3) : "";
  if (stem.isEmpty()) {
    stem = "FILE";
  }
  const String suffix = ext.isEmpty() ? "" : "." + ext;

  if (stem.length() <= 8) {
    _path = dir + stem + suffix;
  } else {
    std::vector<SdEntry> entries;
    if (!list_sd(entries, error)) {
      return false;
    }
    _path = "";
    for (int i = 1; i <= 99 && _path.isEmpty(); i++) {
      const String tail = "~" + String(i);
      const String candidate =
          dir + stem.substring(0, 8 - tail.length()) + tail + suffix;
      bool exists = false;
      for (const auto& entry : entries) {
        if (entry.path.equalsIgnoreCase(candidate)) {
          exists = true;
          break;
        }
      }
      if (!exists) {
        _path = candidate;
      }
    }
    if (_path.isEmpty()) {
      error = "No free 8.3 name left for " + base;
      return false;
    }
  }
  // FileOpen payload: dummy(1) + compression(1) + path + '\0'
  if (_path.length() + 3 > _payload) {
    error = "File path too long for the printer: " + _path;
    return false;
  }
  m28_log("Upload '%s' as '%s'", requested.c_str(), _path.c_str());
  return true;
}

void M28Session::on_binary_line(const char* line) {
  int number;
  if ((number = number_after(line, "ok")) >= 0) {
    on_ack(static_cast<uint8_t>(number));
  } else if ((number = number_after(line, "rs")) >= 0) {
    on_resend_request(static_cast<uint8_t>(number));
  } else if ((number = number_after(line, "ss")) >= 0) {
    // "ss<sync>,<buffer size>,<version>"
    _ss_seen = true;
    _ss_sync = static_cast<uint8_t>(number);
    const char* comma = strchr(line, ',');
    _ss_buffer = comma ? atoi(comma + 1) : 0;
  } else if (starts_with(line, "PFT:")) {
    if (_expect_pft) {
      _pft = line + 4;
      _pft_seen = true;
    } else {
      // e.g. "PFT:ioerror" when the SD write failed
      _fatal = String("Printer reported '") + line + "'";
    }
  } else if (number_after(line, "fe") >= 0) {
    _fatal = "Printer reported a fatal transfer error";
  } else if (line[0]) {
    m28_log("printer: %s", line);
  }
}

// "ok<n>": packets up to n are written (Marlin processes them in order)
void M28Session::on_ack(uint8_t sync) {
  const uint8_t in_flight = _next - _base;
  if (static_cast<uint8_t>(sync - _base) >= in_flight) {
    return;  // duplicate or unrelated
  }
  _base = sync + 1;
  _last_progress_ms = millis();
  _resend_rounds = 0;
  if (_resend_pending) {
    if (static_cast<uint8_t>(_resend_from - _base) >
        static_cast<uint8_t>(_next - _base)) {
      _resend_from = _base;  // already acknowledged, skip
    }
    _resend_pending = _resend_from != _next;
  }
}

// "rs<n>": the printer expects packet n next, it drops later packets until
// then, so resend everything from n (go-back-N).
void M28Session::on_resend_request(uint8_t sync) {
  const uint8_t in_flight = _next - _base;
  if (static_cast<uint8_t>(sync - _base) > in_flight) {
    return;  // outside of the window
  }
  if (++_resend_rounds > kMaxResendRounds) {
    _fatal = "Too many resend requests from the printer";
    return;
  }
  m28_log("Printer requested resend from packet %u", (unsigned)sync);
  _base = sync;
  _resend_from = sync;
  _resend_pending = sync != _next;
  _last_progress_ms = millis();
}

// Queues a packet for sending; flush_tx() writes the batch
void M28Session::send_slot(uint8_t sync) {
  const Packet& packet = _window[sync & (kWindow - 1)];
  if (_tx_len + packet.size > sizeof(_tx)) {
    flush_tx();
  }
  memcpy(&_tx[_tx_len], packet.data, packet.size);
  _tx_len += packet.size;
  if (_tx_len + kPacketSize > sizeof(_tx)) {
    flush_tx();
  }
}

// Called before every wait, and when the batch is full
void M28Session::flush_tx() {
  if (_tx_len == 0) {
    return;
  }
  if (!serial_write(_tx, _tx_len)) {
    // resent after an ack timeout
    m28_log("Serial write of %u bytes failed", (unsigned)_tx_len);
  }
  _tx_len = 0;
}

// Processes printer responses, resends and ack timeouts
bool M28Session::service(String& error) {
  while (_reader.poll()) {
    on_binary_line(_reader.line());
  }
  if (!_fatal.isEmpty()) {
    error = _fatal;
    return false;
  }
  if (!printer_connected()) {
    error = "Printer disconnected";
    return false;
  }
  while (_resend_pending) {
    send_slot(_resend_from++);
    _resend_pending = _resend_from != _next;
  }
  if (_next != _base && millis() - _last_progress_ms > kAckTimeoutMs) {
    if (++_resend_rounds > kMaxResendRounds) {
      error = "Printer stopped acknowledging packets";
      return false;
    }
    // Resend only the oldest packet: if the printer is just slow, the rest is
    // still in its RX buffer. It answers "ok<n>" again for a duplicate, or
    // "rs<n>", which resends the window.
    m28_log("No ack for packet %u, resending it", (unsigned)_base);
    send_slot(_base);
    _last_progress_ms = millis();
  }
  return true;
}

bool M28Session::queue_packet(uint8_t meta, const uint8_t* payload,
                              uint16_t len, String& error) {
  while (static_cast<uint8_t>(_next - _base) >= kWindow) {
    if (!service(error)) {
      return false;
    }
    flush_tx();
    vTaskDelay(1);
  }
  _window[_next & (kWindow - 1)].build(meta, _next, payload, len);
  if (_next == _base) {
    _last_progress_ms = millis();
  }
  const uint8_t sync = _next++;
  if (!_resend_pending) {
    send_slot(sync);  // otherwise it goes out with the pending resend
  }
  return service(error);
}

bool M28Session::wait_acked(String& error) {
  while (_next != _base) {
    if (!service(error)) {
      return false;
    }
    flush_tx();
    vTaskDelay(1);
  }
  return true;
}

// Sends a file command and waits for its "PFT:<result>" answer
bool M28Session::file_command(uint8_t meta, const uint8_t* payload,
                              uint16_t len, String& pft, String& error) {
  _expect_pft = true;
  _pft_seen = false;
  _pft = "";
  bool ok = queue_packet(meta, payload, len, error) && wait_acked(error);
  const uint32_t start = millis();
  while (ok && !_pft_seen) {
    if (millis() - start > kFileOpTimeoutMs) {
      error = "No answer from the printer";
      ok = false;
    } else if (!service(error)) {
      ok = false;
    } else {
      flush_tx();
      vTaskDelay(1);
    }
  }
  _expect_pft = false;
  pft = _pft;
  return ok;
}

// SYNC is answered in any stream state: "ss<expected sync>,..."
bool M28Session::query_sync(uint32_t timeout_ms, String& error) {
  flush_tx();
  _ss_seen = false;
  Packet packet;
  packet.build(kMetaSync, 0, nullptr, 0);
  if (!serial_write(packet.data, packet.size)) {
    error = "Serial write failed";
    return false;
  }
  const uint32_t start = millis();
  while (!_ss_seen) {
    while (_reader.poll() && !_ss_seen) {
      on_binary_line(_reader.line());
    }
    if (_ss_seen) {
      break;
    }
    if (millis() - start > timeout_ms || !printer_connected()) {
      error = "No answer to the binary SYNC request";
      return false;
    }
    vTaskDelay(1);
  }
  _base = _next = _resend_from = _ss_sync;
  _resend_pending = false;
  _resend_rounds = 0;
  _fatal = "";
  if (_ss_buffer > 0 && _ss_buffer < kMaxPayload) {
    _payload = _ss_buffer;
  }
  return true;
}

bool M28Session::close_stream(String& error) {
  if (!queue_packet(kMetaStreamClose, nullptr, 0, error) ||
      !wait_acked(error)) {
    return false;
  }
  _binary = false;
  return true;
}

// The printer may still be in binary mode, e.g. if the ESP restarted during a
// transfer. In ASCII mode the SYNC probe is a harmless unknown command.
void M28Session::recover_stale_binary_session() {
  String error;
  if (!query_sync(400, error)) {
    return;
  }
  m28_log("Printer was left in binary mode, closing the stale session");
  _binary = _used_binary = true;
  String pft;
  // "PFT:invalid" when no file is open: fine either way
  file_command(kMetaFileClose, nullptr, 0, pft, error);
  close_stream(error);
  _binary = false;
}

void M28Session::report_progress(bool final) {
  const uint32_t now = millis();
  if (!final && now - _last_report_ms < kProgressReportMs) {
    return;
  }
  _last_report_ms = now;
  const uint32_t elapsed = now - _started_ms;
  const uint32_t speed = elapsed ? (uint64_t)_bytes * 1000 / elapsed : 0;
  m28_log("%s %u bytes in %u ms (%u B/s)", final ? "Uploaded" : "Uploading",
          (unsigned)_bytes, (unsigned)elapsed, (unsigned)speed);
}

bool M28Session::begin(const String& requested, String& error) {
  reset_state();
  _active = true;
  if (!printer_connected()) {
    error = "Printer is not connected";
    return false;
  }
  // forget what the printer said before
  drain(100, 1000);

  recover_stale_binary_session();

  // A previous failure may have left a file open in ASCII "saving" mode:
  // the printer then writes every command into that file until M29.
  serial_write(String("\nM29\n"));
  drain(300, 3000);

  // Opening a file for writing aborts an SD print
  bool printing = false;
  command("M27\n", 2000, [&](const char* line) {
    if (strstr(line, "SD printing byte")) {
      printing = true;
    }
  });
  if (printing) {
    error = "Printer is printing from the SD card";
    return false;
  }

  if (!resolve_target(requested, error)) {
    return false;
  }

  if (!serial_write("M28 B1 " + _path + "\n")) {
    error = "Serial write failed";
    return false;
  }
  if (wait_lines(
          _reader,
          [](const char* line) {
            return strstr(line, "Switching to Binary Protocol") ? 1 : 0;
          },
          kCommandTimeoutMs) <= 0) {
    error =
        "Printer did not switch to binary mode (BINARY_FILE_TRANSFER "
        "enabled?)";
    return false;
  }
  _binary = _used_binary = true;

  if (!query_sync(2000, error)) {
    return false;
  }

  uint8_t payload[kMaxPayload];
  payload[0] = 0;  // no dummy transfer
  payload[1] = 0;  // no compression
  memcpy(&payload[2], _path.c_str(), _path.length());
  payload[2 + _path.length()] = 0;
  _open_sent = true;
  String pft;
  for (int attempt = 0; attempt < 2; attempt++) {
    if (!file_command(kMetaFileOpen, payload, _path.length() + 3, pft,
                      error)) {
      error = "Opening file on printer: " + error;
      return false;
    }
    if (pft != "busy") {
      break;
    }
    // An interrupted transfer is still marked active on the printer (its
    // file was closed by M29): a binary CLOSE clears it
    m28_log("Printer has a stale transfer, closing it");
    String ignored;
    file_command(kMetaFileClose, nullptr, 0, ignored, error);
  }
  if (pft != "success") {
    error = "Printer could not create " + _path + " (PFT:" + pft + ")";
    return false;
  }
  _file_open = true;
  _started_ms = _last_report_ms = millis();
  return true;
}

bool M28Session::write(const uint8_t* data, size_t len, String& error) {
  size_t offset = 0;
  while (offset < len) {
    const uint16_t chunk = static_cast<uint16_t>(
        std::min(len - offset, static_cast<size_t>(_payload)));
    if (!queue_packet(kMetaFileWrite, &data[offset], chunk, error)) {
      return false;
    }
    offset += chunk;
    _bytes += chunk;
  }
  flush_tx();
  report_progress(false);
  return true;
}

bool M28Session::finish(String& error, String& warning) {
  if (!wait_acked(error)) {
    return false;
  }
  String pft;
  if (!file_command(kMetaFileClose, nullptr, 0, pft, error)) {
    error = "Closing file on printer: " + error;
    return false;
  }
  if (pft != "success") {
    error = "Printer could not close " + _path + " (PFT:" + pft + ")";
    return false;
  }
  _file_open = false;
  if (!close_stream(error)) {
    error = "Leaving binary mode: " + error;
    return false;
  }
  report_progress(true);

  // Every packet was acknowledged after its checksum was verified and the data
  // written; the listing is a last check. Only a real size mismatch deletes.
  std::vector<SdEntry> entries;
  String list_error;
  if (!list_sd(entries, list_error)) {
    warning = "Uploaded, not verified: " + list_error;
  } else {
    const SdEntry* found = nullptr;
    for (const auto& entry : entries) {
      if (entry.path.equalsIgnoreCase(_path)) {
        found = &entry;
        break;
      }
    }
    if (!found) {
      warning = "Uploaded, but " + _path + " is not in the M20 listing";
    } else if (found->size != _bytes) {
      error = _path + " has " + String(found->size) + " bytes on the SD card, " +
              String(_bytes) + " were sent. File deleted";
      command("M30 /" + _path + "\n", kCommandTimeoutMs);
      return false;
    }
  }
  _active = false;
  return true;
}

// Best effort: leave the printer in ASCII mode, file closed, SD mounted
void M28Session::abort() {
  if (!_active) {
    return;
  }
  _tx_len = 0;  // unsent packets of the failed transfer
  if (printer_connected()) {
    String error;
    if (_binary && query_sync(1000, error)) {
      String pft;
      if (_file_open) {
        // closes and deletes the partial file
        file_command(kMetaFileAbort, nullptr, 0, pft, error);
      } else if (_open_sent) {
        // ABORT would delete the printer's last selected file if ours was
        // not opened, CLOSE is harmless
        file_command(kMetaFileClose, nullptr, 0, pft, error);
      }
      close_stream(error);
    }
    // If the stream got closed with a file open, leave "saving" mode
    serial_write(String("\nM29\n"));
    drain(300, 2000);
    if (_used_binary) {
      // binary CLOSE/ABORT unmount the SD card
      mount_sd(error);
    }
  }
  _active = _binary = _file_open = _open_sent = false;
}

M28Session g_session;
String g_message;      // stored file name or last error, for the final answer
uint32_t g_total = 0;  // file size announced by the WebUI ("<file>S" argument)

}  // namespace

// Used by handleM28Upload()
const String& m28_upload_message() { return g_message; }

// M28 files uploader handle
void HTTP_Server::M28Fileupload() {
  // Guest cannot upload - only admin
  if (AuthenticationService::getAuthenticatedLevel() ==
      ESP3DAuthenticationLevel::guest) {
    pushError(ESP_ERROR_AUTHENTICATION, "Upload rejected", 401);
    _upload_status = UPLOAD_STATUS_FAILED;
    cancelUpload();
    return;
  }

  HTTPUpload& upload = _webserver->upload();
  String error;
  int error_code = 0;

  switch (upload.status) {
    case UPLOAD_FILE_START:
      if (g_session.active()) {
        g_session.abort();
      }
      g_message = "";
      _upload_status = UPLOAD_STATUS_NONE;
      g_total = _webserver->hasArg(upload.filename + "S")
                    ? _webserver->arg(upload.filename + "S").toInt()
                    : 0;
      mute_serial_service(true);
      if (g_session.begin(upload.filename, error)) {
        _upload_status = UPLOAD_STATUS_ONGOING;
        pushUploadProgress(0, g_total);
      } else {
        error_code = ESP_ERROR_START_UPLOAD;
      }
      break;

    case UPLOAD_FILE_WRITE:
      if (_upload_status == UPLOAD_STATUS_ONGOING) {
        if (g_session.write(upload.buf, upload.currentSize, error)) {
          pushUploadProgress(g_session.acked_bytes(), g_total);
        } else {
          error_code = ESP_ERROR_UPLOAD;
        }
      }
      break;

    case UPLOAD_FILE_END:
      if (_upload_status == UPLOAD_STATUS_ONGOING) {
        String warning;
        if (g_session.finish(error, warning)) {
          _upload_status = UPLOAD_STATUS_SUCCESSFUL;
          g_message = g_session.stored_path();
          pushUploadProgress(g_total, g_total);
          if (!warning.isEmpty()) {
            esp3d_log_e("%s", warning.c_str());
          }
          m28_log("Upload done: %s", g_message.c_str());
        } else {
          error_code = ESP_ERROR_FILE_CLOSE;
        }
      }
      break;

    default:  // UPLOAD_FILE_ABORTED
      if (_upload_status == UPLOAD_STATUS_ONGOING) {
        error = "Upload aborted by the client or the network";
        error_code = ESP_ERROR_UPLOAD_CANCELLED;
      }
      break;
  }

  if (error_code != 0) {
    esp3d_log_e("M28 upload failed: %s", error.c_str());
    // clean up the printer side before answering
    g_session.abort();
    _upload_status = UPLOAD_STATUS_FAILED;
    g_message = error;
    pushError(error_code, error.c_str());
    cancelUpload();
  }

  if (_upload_status != UPLOAD_STATUS_ONGOING && !g_session.active()) {
    mute_serial_service(false);
  }
}

#endif  // HTTP_FEATURE && (COMMUNICATION_PROTOCOL == RAW_SERIAL) &&
        // defined(ARDUINO_ARCH_ESP32)
