#include "firmware.h"
#include "command_validation.h"
#include <WiFi.h>
#include <Preferences.h>
#include <lwip/sockets.h>
#include <errno.h>
#include <stdlib.h>
#include <strings.h>
#include "web_page.h"

namespace mantis {
struct NetworkConfig {
  uint32_t version;
  uint8_t mode, web, control, reserved;
  char apSsid[33], apPassword[65], staSsid[33], staPassword[65];
};
static NetworkConfig config, saved;
static WiFiServer server(80, 1);
static WiFiClient client;
static bool running = false;
static uint8_t currentMode = 0;
union HttpBuffer {
  struct { char headers[1537], body[MaxFrame + 1]; } request;
  struct { char reply[ResponseSize], header[240]; } response;
};
static struct {
  // Request storage is dead before serialization. Response storage remains owned by HTTP
  // across loop iterations; it is NOT shared with serial, tasks, or the JSON document pool.
  HttpBuffer buffer;
  size_t headerSize = 0, bodySize = 0, expected = 0, sent = 0, responseHeaderSize = 0, replySize = 0;
  const char *replyData = nullptr;
  uint32_t began = 0;
  bool receivingBody = false, sending = false;
  enum Route { Page, Status, Info, Command } route = Page;
} http;

static NetworkConfig defaults() {
  NetworkConfig value = {}; value.version = 1;
  strcpy(value.apSsid, "Mantis"); strcpy(value.apPassword, "12345678");
  return value; // Factory default: radio, Web service and Web control all OFF.
}
static bool validPassword(const char *p) { size_t n = strlen(p); return n == 0 || (n >= 8 && n <= 63); }
static bool validConfig(const NetworkConfig &c) {
  return c.version == 1 && c.mode <= 3 && c.web <= 1 && c.control <= 1 &&
    memchr(c.apSsid, 0, sizeof(c.apSsid)) && memchr(c.staSsid, 0, sizeof(c.staSsid)) &&
    memchr(c.apPassword, 0, sizeof(c.apPassword)) && memchr(c.staPassword, 0, sizeof(c.staPassword)) &&
    c.apSsid[0] && validPassword(c.apPassword) && validPassword(c.staPassword) &&
    (!(c.mode & 2) || c.staSsid[0]);
}
static void loadConfig() {
  config = defaults(); Preferences prefs;
  if (prefs.begin("mantis", true)) {
    NetworkConfig value = {};
    if (prefs.getBytesLength("network") == sizeof(value) && prefs.getBytes("network", &value, sizeof(value)) == sizeof(value) && validConfig(value)) config = value;
    prefs.end();
  }
  saved = config;
}
static Error saveConfig(const NetworkConfig &value) {
  if (!validConfig(value)) return Error::Range;
  if (!memcmp(&value, &saved, sizeof(value))) return Error::Ok;
  Preferences prefs; if (!prefs.begin("mantis", false)) return Error::Io;
  bool ok = prefs.putBytes("network", &value, sizeof(value)) == sizeof(value); prefs.end();
  if (ok) saved = value;
  return ok ? Error::Ok : Error::Io;
}
static void closeClient() { client.stop(); http.headerSize = http.bodySize = http.expected = http.sent = 0; http.receivingBody = http.sending = false; }
static void serviceState() {
  bool shouldRun = currentMode != 0 && config.web;
  if (running && !shouldRun) { closeClient(); server.end(); running = false; }
  if (!running && shouldRun) { server.begin(); server.setNoDelay(true); running = true; }
  state.webControl = running && config.control;
  if (!state.webControl) stopJog();
}
static Error applyRadio() {
  closeClient(); if (running) { server.end(); running = false; }
  state.webControl = false; stopJog();
  WiFi.persistent(false); WiFi.setAutoReconnect(true);
  const wifi_mode_t modes[] = {WIFI_OFF, WIFI_AP, WIFI_STA, WIFI_AP_STA};
  if (!WiFi.mode(modes[config.mode])) { currentMode = 0; return Error::Internal; }
  currentMode = config.mode;
  if ((currentMode & 1) && !WiFi.softAP(config.apSsid, config.apPassword)) return Error::Internal;
  if (currentMode & 2) WiFi.begin(config.staSsid, config.staPassword); // Asynchronous; never wait for STA connection.
  serviceState(); return Error::Ok;
}
void networkInit() { loadConfig(); Error e = applyRadio(); if (e != Error::Ok) event("network_failed", e); }
uint8_t wifiMode() { return currentMode; }
bool webRunning() { return running; }
static void addressText(IPAddress ip, char *out, size_t size) { snprintf(out, size, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]); }
void networkAddress(char *out, size_t size) {
  if (!currentMode) { snprintf(out, size, "OFF"); return; }
  if (currentMode & 1) addressText(WiFi.softAPIP(), out, size);
  else if (WiFi.status() == WL_CONNECTED) addressText(WiFi.localIP(), out, size);
  else snprintf(out, size, "connecting");
}
void networkInfo(JsonObject out) {
  out["mode"] = currentMode; out["boot_mode"] = saved.mode; out["web"] = running;
  out["web_enabled"] = bool(config.web); out["web_boot"] = bool(saved.web);
  out["control"] = state.webControl; out["control_boot"] = bool(saved.control);
  bool connected = (currentMode & 2) && WiFi.status() == WL_CONNECTED;
  out["sta_connected"] = connected; out["ap_ssid"] = config.apSsid; out["sta_ssid"] = config.staSsid;
  char address[16]; addressText((currentMode & 1) ? WiFi.softAPIP() : IPAddress(), address, sizeof(address)); out["ap_ip"] = address;
  addressText(connected ? WiFi.localIP() : IPAddress(), address, sizeof(address)); out["sta_ip"] = address;
  // Never echo network passwords in protocol responses or logs.
}
Error networkCommand(JsonObjectConst c, Source source, JsonDocument &out) {
#define CHECK(expr) do { Error e_ = (expr); if (e_ != Error::Ok) return e_; } while (0)
  int type = c["T"].as<int>();
  if (type == 405 || type == 410) { networkInfo(out.createNestedObject("network")); return Error::Ok; }
  bool persist = false; if (c.containsKey("save")) CHECK(boolField(c, "save", persist));
  if (type == 409) {
    bool enable; CHECK(boolField(c, "cmd", enable));
    if (enable && (!running || state.startup != Startup::Ready)) return Error::NotReady;
    if (enable && taskActive()) return Error::Busy;
    if (persist && maintenanceBusy()) return Error::Busy;
    NetworkConfig next = config; next.control = enable;
    if (persist) CHECK(saveConfig(next));
    stopJog(); config = next; state.webControl = enable; return Error::Ok;
  }
  if (source != Source::Serial) return Error::TaskForbidden;
  if (maintenanceBusy()) return Error::Busy;
  if (type == 604) {
    bool factory = false, confirm = false;
    if (c.containsKey("factory")) CHECK(boolField(c, "factory", factory));
    if (c.containsKey("confirm")) CHECK(boolField(c, "confirm", confirm));
    if (factory) {
      out["impact"] = "reset_network_and_gripper_invalidate_tasks";
      if (!confirm) { out["confirmation_required"] = true; return Error::Ok; }
    }
    CHECK(resetConfiguration(factory));
    stopMotion(); closeClient(); if (running) server.end(); running = false;
    WiFi.mode(WIFI_OFF); currentMode = 0; state.webControl = false;
    config = saved = defaults(); out["restarting"] = true;
    extern void requestRestart(); requestRestart(); return Error::Ok;
  }
  if (type == 404) return saveConfig(config);
  if (type == 407) { loadConfig(); return applyRadio(); }
  NetworkConfig next = config;
  if (type == 401) { int mode; CHECK(integerField(c, "cmd", 0, 3, mode)); next.mode = mode; }
  else if (type == 402 || type == 403) {
    const char *ssid, *password; CHECK(stringField(c, "ssid", ssid, 32)); CHECK(stringField(c, "password", password, 63));
    if (!ssid[0] || !validPassword(password)) return Error::Range;
    strcpy(type == 402 ? next.apSsid : next.staSsid, ssid);
    strcpy(type == 402 ? next.apPassword : next.staPassword, password);
  } else if (type == 406) { next = defaults(); persist = true; }
  else if (type == 408) { bool enable; CHECK(boolField(c, "cmd", enable)); next.web = enable; if (!enable) next.control = 0; }
  else return Error::Unsupported;
  if (!validConfig(next)) return Error::Range;
  if (persist) CHECK(saveConfig(next));
  config = next;
  if (type == 408) { serviceState(); return Error::Ok; }
  return applyRadio();
#undef CHECK
}
static void respond(const char *body, const char *contentType, unsigned code = 200) {
  http.replyData = body; http.replySize = strlen(body); http.sent = 0; http.sending = true;
  http.responseHeaderSize = snprintf(http.buffer.response.header, sizeof(http.buffer.response.header),
    "HTTP/1.1 %u %s\r\nContent-Type: %s\r\nContent-Length: %u\r\nConnection: close\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\n\r\n",
    code, code == 200 ? "OK" : "Error", contentType, unsigned(http.replySize));
}
static void badRequest(unsigned code = 400) { respond("{\"ok\":false,\"code\":\"E_HTTP_FRAME\"}", "application/json", code); }
static void executeHttp() {
  if (http.route == decltype(http)::Page) { respond(WebPage, "text/html; charset=utf-8"); return; }
  bool quiet;
  const char *command = http.route == decltype(http)::Status ? "{\"T\":104}" : http.route == decltype(http)::Info ? "{\"T\":606}" : http.buffer.request.body;
  processFrame(command, Source::Web, http.buffer.response.reply, sizeof(http.buffer.response.reply), quiet);
  respond(http.buffer.response.reply, "application/json");
}
static void parseHeaders() {
  char *save = nullptr, *line = strtok_r(http.buffer.request.headers, "\r\n", &save);
  if (!line) { badRequest(); return; }
  if (!strcmp(line, "GET / HTTP/1.1")) http.route = decltype(http)::Page;
  else if (!strcmp(line, "GET /status HTTP/1.1")) http.route = decltype(http)::Status;
  else if (!strcmp(line, "GET /info HTTP/1.1")) http.route = decltype(http)::Info;
  else if (!strcmp(line, "POST /command HTTP/1.1")) http.route = decltype(http)::Command;
  else { badRequest(404); return; }
  bool lengthSeen = false, jsonType = false; const char *host = nullptr, *origin = nullptr;
  while ((line = strtok_r(nullptr, "\r\n", &save))) {
    char *colon = strchr(line, ':'); if (!colon) { badRequest(); return; }
    *colon++ = 0; while (*colon == ' ' || *colon == '\t') ++colon;
    if (!strcasecmp(line, "Content-Length")) {
      if (lengthSeen || !*colon) { badRequest(); return; } lengthSeen = true;
      for (const char *p = colon; *p; ++p) if (*p < '0' || *p > '9') { badRequest(); return; }
      if (strlen(colon) > 4 || strtoul(colon, nullptr, 10) > MaxFrame) { badRequest(413); return; }
      http.expected = strtoul(colon, nullptr, 10);
    } else if (!strcasecmp(line, "Content-Type")) jsonType = !strcasecmp(colon, "application/json");
    else if (!strcasecmp(line, "Transfer-Encoding")) { badRequest(); return; }
    else if (!strcasecmp(line, "Host")) { if (host) { badRequest(); return; } host = colon; }
    else if (!strcasecmp(line, "Origin")) origin = colon;
  }
  if (!host || (origin && (strncmp(origin, "http://", 7) || strcmp(origin + 7, host)))) { badRequest(403); return; }
  if (http.route == decltype(http)::Command) {
    if (!lengthSeen || !http.expected || !jsonType) { badRequest(); return; }
    http.receivingBody = true;
  } else if (http.expected) badRequest();
  else executeHttp();
}
void networkTick() {
  if (!running) return; // No server polling or application Wi-Fi work while disabled.
  if (!client) {
    client = server.accept(); if (!client) return;
    client.setNoDelay(true); http.headerSize = http.bodySize = http.expected = http.sent = 0;
    http.receivingBody = http.sending = false; http.began = millis();
  }
  if (uint32_t(millis() - http.began) >= 1500) { closeClient(); return; }
  if (http.sending) {
    const bool header = http.sent < http.responseHeaderSize;
    const char *data = header ? http.buffer.response.header + http.sent : http.replyData + http.sent - http.responseHeaderSize;
    size_t remaining = header ? http.responseHeaderSize - http.sent : http.responseHeaderSize + http.replySize - http.sent;
    int sent = ::send(client.fd(), data, min(size_t(256), remaining), MSG_DONTWAIT);
    if (sent > 0) http.sent += sent;
    else if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK) { closeClient(); return; }
    if (http.sent == http.responseHeaderSize + http.replySize) closeClient();
    return;
  }
  char chunk[128];
  int received = ::recv(client.fd(), chunk, sizeof(chunk), MSG_DONTWAIT);
  if (received <= 0) { if (!received || (errno != EAGAIN && errno != EWOULDBLOCK)) closeClient(); return; }
  for (int count = 0; count < received; ++count) {
    const char c = chunk[count];
    if (!c || (static_cast<unsigned char>(c) < 32 && c != '\r' && c != '\n' && c != '\t')) { badRequest(); return; }
    if (http.receivingBody) {
      http.buffer.request.body[http.bodySize++] = c;
      if (http.bodySize == http.expected) { http.buffer.request.body[http.bodySize] = 0; executeHttp(); return; }
    } else {
      if (http.headerSize == sizeof(http.buffer.request.headers) - 1) { badRequest(431); return; }
      http.buffer.request.headers[http.headerSize++] = c; http.buffer.request.headers[http.headerSize] = 0;
      if (http.headerSize >= 4 && !memcmp(http.buffer.request.headers + http.headerSize - 4, "\r\n\r\n", 4)) { parseHeaders(); if (http.sending) return; }
    }
  }
}
}
