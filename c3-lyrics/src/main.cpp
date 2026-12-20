#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoOTA.h>
#include <ArduinoJson.h>
#include <vector>
#include <algorithm>
#include <secrets.h>

#define FW_VERSION "v4-lyrics"
constexpr int UART_RX = 0; //from wrover gpio12
constexpr int UART_TX = 1; //to wrover gpio34
constexpr size_t MAX_LYRIC_LINES = 128;

struct LrcEntry {
  uint32_t ms;
  String text;
};

static unsigned long wifi_start_ms = 0;
static bool ota_started = false;

static String cur_title;
static String cur_artist;
static uint32_t cur_duration_sec = 0;

static bool pending_lreq = false;
static uint32_t pending_req_id = 0;

//percent-encode string for http query parameters
String urlEncode(const String& s) {
  String out;
  out.reserve(s.length() * 3);
  const char* hex = "0123456789ABCDEF";
  for (size_t i = 0; i < s.length(); i++) {
    uint8_t c = static_cast<uint8_t>(s[i]);
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
        (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' || c == '~') {
      out += static_cast<char>(c);
    } else {
      out += '%';
      out += hex[(c >> 4) & 0x0F];
      out += hex[c & 0x0F];
    }
  }
  return out;
}

//normalize unsupported unicode glyphs and punctuation for glcd font
String normalizeForGlcd(const String& in) {
  String out;
  out.reserve(in.length());
  for (size_t i = 0; i < in.length(); ) {
    uint8_t c = static_cast<uint8_t>(in[i]);
    if (c == '\r' || c == '\n') {
      out += ' ';
      i++;
      continue;
    }
    //utf-8 2-byte sequences
    if ((c & 0xE0) == 0xC0 && i + 1 < in.length()) {
      uint8_t c2 = static_cast<uint8_t>(in[i + 1]);
      if (c == 0xD0 && c2 == 0x81) { //cyrillic io uppercase to e
        out += "\xD0\x95";
        i += 2;
        continue;
      }
      if (c == 0xD1 && c2 == 0x91) { //cyrillic io lowercase to e
        out += "\xD0\xB5";
        i += 2;
        continue;
      }
      if (c == 0xC2 && c2 == 0xA0) { //nbsp to space
        out += ' ';
        i += 2;
        continue;
      }
      out += static_cast<char>(c);
      out += static_cast<char>(c2);
      i += 2;
      continue;
    }
    //utf-8 3-byte typography punctuation
    if ((c & 0xF0) == 0xE0 && i + 2 < in.length()) {
      uint8_t c2 = static_cast<uint8_t>(in[i + 1]);
      uint8_t c3 = static_cast<uint8_t>(in[i + 2]);
      if (c == 0xE2 && c2 == 0x80) {
        if (c3 == 0x98 || c3 == 0x99) { out += '\''; i += 3; continue; }
        if (c3 == 0x9C || c3 == 0x9D) { out += '"';  i += 3; continue; }
        if (c3 == 0x93 || c3 == 0x94) { out += '-';  i += 3; continue; }
        if (c3 == 0xA6)               { out += "..."; i += 3; continue; }
      }
      out += static_cast<char>(c);
      out += static_cast<char>(c2);
      out += static_cast<char>(c3);
      i += 3;
      continue;
    }
    out += static_cast<char>(c);
    i++;
  }
  out.trim();
  return out;
}

//truncate utf-8 string without splitting multi-byte characters
void truncateUtf8(String& s, size_t max_bytes) {
  if (s.length() <= max_bytes) return;
  size_t len = max_bytes;
  //skip utf-8 continuation bytes (10xxxxxx)
  while (len > 0 && (static_cast<uint8_t>(s[len]) & 0xC0) == 0x80) {
    len--;
  }
  s.remove(len);
}

//parse lrc timestamp formatted as mm:ss, mm:ss.xx, or mm:ss.xxx
bool parseLrcTimestamp(const char* p, size_t len, uint32_t& out_ms) {
  size_t colon = 0;
  bool found_colon = false;
  for (size_t i = 0; i < len; i++) {
    if (p[i] == ':') {
      colon = i;
      found_colon = true;
      break;
    }
    if (!isdigit(static_cast<unsigned char>(p[i]))) return false;
  }
  if (!found_colon || colon == 0 || colon + 1 >= len) return false;

  uint32_t mins = 0;
  for (size_t i = 0; i < colon; i++) {
    mins = mins * 10 + (p[i] - '0');
  }

  size_t dot = len;
  for (size_t i = colon + 1; i < len; i++) {
    if (p[i] == '.' || p[i] == ':') {
      dot = i;
      break;
    }
    if (!isdigit(static_cast<unsigned char>(p[i]))) return false;
  }

  if (dot == colon + 1) return false;
  uint32_t secs = 0;
  for (size_t i = colon + 1; i < dot; i++) {
    secs = secs * 10 + (p[i] - '0');
  }

  uint32_t frac_ms = 0;
  if (dot < len) {
    size_t frac_digits = len - (dot + 1);
    if (frac_digits == 0) return false;
    uint32_t val = 0;
    uint32_t used = 0;
    for (size_t i = dot + 1; i < len; i++) {
      if (!isdigit(static_cast<unsigned char>(p[i]))) return false;
      if (used < 3) {
        val = val * 10 + (p[i] - '0');
        used++;
      }
    }
    if (used == 1) frac_ms = val * 100;
    else if (used == 2) frac_ms = val * 10;
    else frac_ms = val;
  }

  out_ms = mins * 60000UL + secs * 1000UL + frac_ms;
  return true;
}

//parse raw lrc text into sorted vector of timestamped entries
void parseLrc(const String& lrc, std::vector<LrcEntry>& out) {
  out.clear();
  int32_t offset_ms = 0;
  int start = 0;

  while (start < static_cast<int>(lrc.length())) {
    int nl = lrc.indexOf('\n', start);
    if (nl < 0) nl = lrc.length();

    String raw_line = lrc.substring(start, nl);
    raw_line.trim();
    start = nl + 1;

    if (raw_line.isEmpty()) continue;

    //handle global [offset:...] tag
    if (raw_line.startsWith("[offset:") && raw_line.endsWith("]")) {
      offset_ms = raw_line.substring(8, raw_line.length() - 1).toInt();
      continue;
    }

    std::vector<uint32_t> stamps;
    size_t pos = 0;
    while (pos < raw_line.length() && raw_line[pos] == '[') {
      int close = raw_line.indexOf(']', pos + 1);
      if (close < 0) break;
      uint32_t ts_ms = 0;
      String inside = raw_line.substring(pos + 1, close);
      if (parseLrcTimestamp(inside.c_str(), inside.length(), ts_ms)) {
        stamps.push_back(ts_ms);
        pos = static_cast<size_t>(close + 1);
      } else {
        break;
      }
    }

    if (stamps.empty()) continue;

    String text = normalizeForGlcd(raw_line.substring(pos));
    truncateUtf8(text, 180);

    for (uint32_t ts : stamps) {
      int64_t adj = static_cast<int64_t>(ts) + offset_ms;
      if (adj < 0) adj = 0;
      out.push_back({static_cast<uint32_t>(adj), text});
    }
  }

  std::stable_sort(out.begin(), out.end(), [](const LrcEntry& a, const LrcEntry& b) {
    return a.ms < b.ms;
  });

  if (out.size() > MAX_LYRIC_LINES) {
    out.resize(MAX_LYRIC_LINES);
  }
}

//fetch synced lyrics json from lrclib endpoint
bool fetchUrlSyncedLyrics(const String& url, bool is_search_array, String& out_lrc, int& out_code) {
  out_lrc = "";
  out_code = -1;

  WiFiClientSecure client;
  client.setInsecure();

  HTTPClient http;
  http.setTimeout(8000);
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

  if (!http.begin(client, url)) {
    return false;
  }
  http.addHeader("User-Agent", "ESP32-Speaker/1.0");

  out_code = http.GET();
  Serial.printf("[LRCLIB] GET %s -> %d\n", url.c_str(), out_code);

  if (out_code != 200) {
    http.end();
    return false;
  }

  String payload = http.getString();
  http.end();

  //filter json to save ram during deserialization
  JsonDocument filter;
  if (is_search_array) {
    filter[0]["syncedLyrics"] = true;
  } else {
    filter["syncedLyrics"] = true;
  }

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, DeserializationOption::Filter(filter));
  if (err) {
    Serial.printf("[LRCLIB] JSON err: %s\n", err.c_str());
    return false;
  }

  if (is_search_array) {
    JsonArray arr = doc.as<JsonArray>();
    for (JsonObject item : arr) {
      const char* s = item["syncedLyrics"];
      if (s != nullptr && s[0] != '\0') {
        out_lrc = s;
        return true;
      }
    }
    return false;
  } else {
    const char* s = doc["syncedLyrics"];
    if (s != nullptr && s[0] != '\0') {
      out_lrc = s;
      return true;
    }
    return false;
  }
}

//query lrclib with fallback search strategies and stream lines to wrover
void processLyricsRequest(uint32_t req_id) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[LRCLIB] NO_WIFI");
    Serial1.printf("LERR:%lu:NO_WIFI\n", static_cast<unsigned long>(req_id));
    return;
  }

  if (cur_title.isEmpty()) {
    Serial1.printf("LNONE:%lu\n", static_cast<unsigned long>(req_id));
    return;
  }

  String lrc;
  int http_code = 0;

  if (!cur_artist.isEmpty()) {
    String url = "https://lrclib.net/api/get?track_name=" + urlEncode(cur_title) +
                 "&artist_name=" + urlEncode(cur_artist);
    if (cur_duration_sec > 0) {
      url += "&duration=" + String(cur_duration_sec);
    }
    fetchUrlSyncedLyrics(url, false, lrc, http_code);

    if (lrc.isEmpty()) {
      String search_url = "https://lrclib.net/api/search?track_name=" + urlEncode(cur_title) +
                          "&artist_name=" + urlEncode(cur_artist);
      fetchUrlSyncedLyrics(search_url, true, lrc, http_code);
    }
  }

  if (lrc.isEmpty()) {
    String q_url = "https://lrclib.net/api/search?q=" + urlEncode(cur_title);
    fetchUrlSyncedLyrics(q_url, true, lrc, http_code);
  }

  if (lrc.isEmpty()) {
    if (http_code < 0) {
      Serial1.printf("LERR:%lu:HTTP_%d\n", static_cast<unsigned long>(req_id), http_code);
    } else {
      Serial1.printf("LNONE:%lu\n", static_cast<unsigned long>(req_id));
    }
    return;
  }

  std::vector<LrcEntry> entries;
  parseLrc(lrc, entries);
  if (entries.empty()) {
    Serial1.printf("LNONE:%lu\n", static_cast<unsigned long>(req_id));
    return;
  }

  Serial.printf("[LRCLIB] Sending %u lines for req %lu\n",
                static_cast<unsigned>(entries.size()), static_cast<unsigned long>(req_id));

  Serial1.printf("LSTART:%lu\n", static_cast<unsigned long>(req_id));
  delay(3);
  for (const auto& e : entries) {
    Serial1.printf("LLINE:%lu:%lu:%s\n",
                   static_cast<unsigned long>(req_id),
                   static_cast<unsigned long>(e.ms),
                   e.text.c_str());
    delay(3);
  }
  Serial1.printf("LEND:%lu\n", static_cast<unsigned long>(req_id));
}

//parse incoming commands and metadata from wrover
void handleLine(const char* s) {
  Serial.printf("[WROVER -> C3] %s\n", s);

  if (strncmp(s, "LREQ:", 5) == 0) {
    pending_req_id = static_cast<uint32_t>(strtoul(s + 5, nullptr, 10));
    pending_lreq = true;
    return;
  }

  if (s[0] != '\0' && s[1] == ':') {
    const char* val = s + 2;
    if (s[0] == 'T') {
      cur_title = val;
      cur_title.trim();
      Serial.printf("Title : %s\n", cur_title.c_str());
    } else if (s[0] == 'A') {
      cur_artist = val;
      cur_artist.trim();
      Serial.printf("Artist: %s\n", cur_artist.c_str());
    } else if (s[0] == 'D') {
      cur_duration_sec = static_cast<uint32_t>(strtoul(val, nullptr, 10));
      Serial.printf("Duration: %lus\n", static_cast<unsigned long>(cur_duration_sec));
    }
  }
}

//non-blocking uart reader for wrover messages
void poll_wrover() {
  static char rx_buf[300];
  static size_t rx_len = 0;

  while (Serial1.available()) {
    char c = static_cast<char>(Serial1.read());
    if (c == '\r') continue;

    if (c == '\n') {
      rx_buf[rx_len] = '\0';
      if (rx_len > 0) {
        handleLine(rx_buf);
      }
      rx_len = 0;
      continue;
    }

    if (rx_len < sizeof(rx_buf) - 1) {
      rx_buf[rx_len++] = c;
    } else {
      rx_buf[rx_len] = '\0';
      Serial.printf("[WROVER overflow] %s\n", rx_buf);
      rx_len = 0;
    }
  }
}

//start ota service once connected or fall back to setup ap
void ensure_wifi_and_ota()
{
    if (ota_started)
    {
        ArduinoOTA.handle();
        return;
    }

    if (WiFi.status() == WL_CONNECTED)
    {
        Serial.print("IP: ");
        Serial.println(WiFi.localIP());
    }
    else if (millis() - wifi_start_ms >= 15000)
    {
        WiFi.mode(WIFI_AP);
        WiFi.softAP("Speaker-Setup", "12345678");
        Serial.println("AP: 192.168.4.1");
    }
    else
    {
        return;
    }

    ArduinoOTA.setHostname("speaker-c3");
    ArduinoOTA.setPassword(OTA_PASS);
    ArduinoOTA.begin();
    ota_started = true;
}

void setup()
{
    Serial.begin(115200);
    Serial1.setRxBufferSize(512);
    Serial1.begin(115200, SERIAL_8N1, UART_RX, UART_TX);

    WiFi.mode(WIFI_STA);
    WiFi.setTxPower(WIFI_POWER_15dBm);
    WiFi.begin(WIFI_SSID_1, WIFI_PASS_1);

    uint32_t start = millis();
    while(millis() - start < 10000 && WiFi.status() != WL_CONNECTED)
    {
        delay(100);
    }

    if(WiFi.status() != WL_CONNECTED)
    {
        WiFi.disconnect();
        start = millis();
        WiFi.begin(WIFI_SSID_2, WIFI_PASS_2);

        while(millis() - start < 10000 && WiFi.status() != WL_CONNECTED)
        {
            delay(100);
        }
    }

    if (WiFi.status() != WL_CONNECTED)
    {
        WiFi.disconnect();
        start = millis();
        WiFi.begin(WIFI_SSID_3, WIFI_PASS_3);

        while(millis() - start < 10000 && WiFi.status() != WL_CONNECTED)
        {
            delay(100);
        }
    }

    wifi_start_ms = millis();

    Serial.println("FW " FW_VERSION);
}

void loop()
{
    ensure_wifi_and_ota();
    poll_wrover();

    if (pending_lreq)
    {
        uint32_t req_id = pending_req_id;
        pending_lreq = false;
        processLyricsRequest(req_id);
    }
}
