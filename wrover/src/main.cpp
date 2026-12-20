#include <AudioTools.h>
#include <BluetoothA2DPSink.h>
#include <Arduino.h>
#include <SPI.h>
#include "TFT_eSPI.h"
#include <XPT2046_Touchscreen.h>
#include <cmath>
#include <WiFi.h>
#include <Adafruit_INA219.h>
#include <Wire.h>
#include "esp_bt.h"
#include <nvs_flash.h>
#include <algorithm>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>

//hardware pinout and display config
#define CS_PIN 33
#define IRQ_PIN 35
#define BRIGHTNESS 32
#define SDA 21
#define SCL 15
#define MEMORY_STATS 0

//ambient led strip
#define LED_PIN   4
#define NUM_LEDS  6

//backlight pwm config
#define PWM_FREQ 78125
#define PWM_RESOLUTION 8

#define DEBUG 1

//uart error counters for c3 link
static volatile uint32_t c3_rx_errs = 0;
static volatile hardwareSerial_error_t c3_last_err = UART_NO_ERROR;

//lyrics buffer limits
static constexpr size_t MAX_LYRIC_LINES = 128;
static constexpr size_t LYRICS_POOL_SIZE = 8192;

enum LyricsState
{
  LYR_IDLE = 0,
  LYR_LOADING,
  LYR_READY,
  LYR_NONE,
  LYR_ERROR
};

//single timestamped lyric entry pointing into lyrics_pool
struct LyricLine
{
    uint32_t ms;
    uint16_t offset;
};

//current bluetooth track metadata
struct TrackInfo
{
    char title[256];
    char artist[256];
    uint32_t duration_ms;
};
TrackInfo trackInfo;

//scrolling text state for long titles/artists
struct Marquee
{
    int text_w = 0;
    bool active = false;
    float pos = 0.0f;
    uint8_t phase = 0;
    unsigned long phase_ms = 0;
    unsigned long last_step_ms = 0;
};

static Marquee title_mq;
static Marquee artist_mq;

static SemaphoreHandle_t lyrics_mutex = nullptr;
static LyricLine lyrics_lines[MAX_LYRIC_LINES];
static char lyrics_pool[LYRICS_POOL_SIZE];
static size_t lyrics_count = 0;
static size_t lyrics_pool_used = 0;
static LyricsState lyrics_state = LYR_IDLE;
static char lyrics_err_msg[48] = "";
static uint32_t lyrics_req_seq = 0;
static uint32_t lyrics_active_req_id = 0;
static uint32_t lyrics_track_version = 0;
static bool lyrics_dirty = true;

//track time synchronization (avrcp + millis interpolation)
static volatile uint32_t track_version = 1;
static volatile uint32_t sync_base_ms = 0;
static volatile unsigned long sync_base_tick = 0;
static volatile bool avrc_is_playing = false;

//convert uart error code to readable string
const char* c3_err_name(hardwareSerial_error_t err)
{
    switch (err)
    {
        case UART_NO_ERROR:          return "NONE";
        case UART_BREAK_ERROR:       return "BREAK";
        case UART_BUFFER_FULL_ERROR: return "BUF_FULL";
        case UART_FIFO_OVF_ERROR:    return "FIFO_OVF";
        case UART_FRAME_ERROR:       return "FRAME_ERR";
        case UART_PARITY_ERROR:      return "PARITY_ERR";
        default:                     return "UNKNOWN";
    }
}

//parse incoming protocol lines from esp32-c3
void handle_c3_line(const char* line)
{
    if (DEBUG)
    {
        Serial.printf("[C3 -> WROVER] %s\n", line);
    }

    //start of lyrics stream
    if (strncmp(line, "LSTART:", 7) == 0)
    {
        uint32_t req_id = static_cast<uint32_t>(strtoul(line + 7, nullptr, 10));
        if (lyrics_mutex && xSemaphoreTake(lyrics_mutex, portMAX_DELAY) == pdTRUE)
        {
            if (req_id == lyrics_active_req_id)
            {
                lyrics_count = 0;
                lyrics_pool_used = 0;
                lyrics_state = LYR_LOADING;
                lyrics_dirty = true;
            }
            xSemaphoreGive(lyrics_mutex);
        }
        return;
    }

    //single synced lyric line: LLINE:<req_id>:<ms>:<text>
    if (strncmp(line, "LLINE:", 6) == 0)
    {
        const char* p1 = line + 6;
        char* end1 = nullptr;
        uint32_t req_id = static_cast<uint32_t>(strtoul(p1, &end1, 10));
        if (end1 == p1 || *end1 != ':') return;

        const char* p2 = end1 + 1;
        char* end2 = nullptr;
        uint32_t line_ms = static_cast<uint32_t>(strtoul(p2, &end2, 10));
        if (end2 == p2 || *end2 != ':') return;

        const char* text = end2 + 1;
        size_t text_len = strlen(text);

        if (lyrics_mutex && xSemaphoreTake(lyrics_mutex, portMAX_DELAY) == pdTRUE)
        {
            if (req_id == lyrics_active_req_id &&
                lyrics_count < MAX_LYRIC_LINES &&
                (lyrics_pool_used + text_len + 1) <= LYRICS_POOL_SIZE)
            {
                lyrics_lines[lyrics_count].ms = line_ms;
                lyrics_lines[lyrics_count].offset = static_cast<uint16_t>(lyrics_pool_used);
                memcpy(lyrics_pool + lyrics_pool_used, text, text_len + 1);
                lyrics_pool_used += (text_len + 1);
                lyrics_count++;
            }
            xSemaphoreGive(lyrics_mutex);
        }
        return;
    }

    //end of lyrics stream
    if (strncmp(line, "LEND:", 5) == 0)
    {
        uint32_t req_id = static_cast<uint32_t>(strtoul(line + 5, nullptr, 10));
        if (lyrics_mutex && xSemaphoreTake(lyrics_mutex, portMAX_DELAY) == pdTRUE)
        {
            if (req_id == lyrics_active_req_id)
            {
                lyrics_state = (lyrics_count > 0) ? LYR_READY : LYR_NONE;
                lyrics_dirty = true;
            }
            xSemaphoreGive(lyrics_mutex);
        }
        return;
    }

    //no lyrics found on server
    if (strncmp(line, "LNONE:", 6) == 0)
    {
        uint32_t req_id = static_cast<uint32_t>(strtoul(line + 6, nullptr, 10));
        if (lyrics_mutex && xSemaphoreTake(lyrics_mutex, portMAX_DELAY) == pdTRUE)
        {
            if (req_id == lyrics_active_req_id)
            {
                lyrics_count = 0;
                lyrics_pool_used = 0;
                lyrics_state = LYR_NONE;
                lyrics_dirty = true;
            }
            xSemaphoreGive(lyrics_mutex);
        }
        return;
    }

    //lyrics fetch error: LERR:<req_id>:<reason>
    if (strncmp(line, "LERR:", 5) == 0)
    {
        const char* p1 = line + 5;
        char* end1 = nullptr;
        uint32_t req_id = static_cast<uint32_t>(strtoul(p1, &end1, 10));
        const char* reason = (end1 != p1 && *end1 == ':') ? (end1 + 1) : "ERR";
        if (lyrics_mutex && xSemaphoreTake(lyrics_mutex, portMAX_DELAY) == pdTRUE)
        {
            if (req_id == lyrics_active_req_id)
            {
                lyrics_count = 0;
                lyrics_pool_used = 0;
                strncpy(lyrics_err_msg, reason, sizeof(lyrics_err_msg) - 1);
                lyrics_err_msg[sizeof(lyrics_err_msg) - 1] = '\0';
                lyrics_state = LYR_ERROR;
                lyrics_dirty = true;
            }
            xSemaphoreGive(lyrics_mutex);
        }
        return;
    }
}

//non-blocking uart reader for c3 co-processor
void poll_c3()
{
    static char rx_buf[256];
    static size_t rx_len = 0;
    static unsigned long last_rx_ms = 0;
    static uint32_t logged_errs = 0;

    uint32_t errs = c3_rx_errs;
    if (errs != logged_errs)
    {
        logged_errs = errs;
        if (DEBUG)
        {
            Serial.printf("[C3 UART ERR] count=%lu last=%s\n",
                static_cast<unsigned long>(errs), c3_err_name(c3_last_err));
        }
    }

    while (Serial1.available())
    {
        char c = static_cast<char>(Serial1.read());
        last_rx_ms = millis();

        if (c == '\r')
        {
            continue;
        }

        if (c == '\n')
        {
            rx_buf[rx_len] = '\0';
            if (rx_len > 0)
            {
                handle_c3_line(rx_buf);
            }
            rx_len = 0;
            continue;
        }

        if (rx_len < sizeof(rx_buf) - 1)
        {
            rx_buf[rx_len++] = c;
        }
        else
        {
            rx_buf[rx_len] = '\0';
            if (DEBUG)
            {
                Serial.printf("[C3 -> WROVER overflow] %s\n", rx_buf);
            }
            rx_len = 0;
        }
    }

    //flush stale partial line without newline
    if (rx_len > 0 && (millis() - last_rx_ms >= 200))
    {
        rx_buf[rx_len] = '\0';
        if (DEBUG)
        {
            Serial.printf("[C3 -> WROVER no-nl] %s\n", rx_buf);
        }
        rx_len = 0;
    }
}

//rgb565 accent color
uint16_t cyberpunkPink = ((255 & 0xF8) << 8) | ((20 & 0xFC) << 3) | (147 >> 3);

//audio pipeline objects
I2SStream *i2s;
VolumeStream *vol;
Equalizer3Bands *eq;
ConfigEqualizer3Bands eq_cfg;

//peripherals and graphics sprites
Adafruit_INA219 ina219;
SemaphoreHandle_t mutex;
XPT2046_Touchscreen ts(CS_PIN, IRQ_PIN);
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite lyrics_spr = TFT_eSprite(&tft);
TFT_eSprite header_spr = TFT_eSprite(&tft);
TFT_eSprite title_spr  = TFT_eSprite(&tft);
TFT_eSprite artist_spr = TFT_eSprite(&tft);
Adafruit_NeoPixel strip(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);

TS_Point p;
Preferences prefs;

//base toggle button widget for resistive touchscreen
class toggle_button
{
  protected:
    TFT_eSPI *tft;
    XPT2046_Touchscreen *ts;

    uint16_t x;
    uint16_t y;
    unsigned short w;
    unsigned short h;
    byte size;
    bool is_pressed;
    bool obj_state;
    bool last_state;
    bool was_touched;
    String label;

    //map raw touch x to screen pixels
    int translate_x(int16_t &x)
    {
      using std::clamp;
      int pixel = clamp((x - 250) * 320 / 3600, 0, 320);
      return(static_cast<short>(pixel));
    }

    //map raw touch y to screen pixels
    int translate_y(int16_t &y)
    {
      using std::clamp;
      int pixel = clamp((y - 300) * 240 / 3200, 0, 240);
      return(static_cast<short>(pixel));
    }

  public:
    toggle_button(TFT_eSPI *tft_c, bool obj_state, XPT2046_Touchscreen *ts_c,
      uint16_t x_c, uint16_t y_c,
      unsigned short w_c, unsigned short h_c,
      byte size_c, String label_c)
    {
      tft = tft_c;
      ts = ts_c;
      x = x_c;
      y = y_c;
      w = w_c;
      h = h_c;
      size = size_c;
      label = label_c;

      is_pressed = obj_state;
      last_state = false;
      was_touched = false;

      tft->setTextSize(size);
    }

    bool last_st = true;

    virtual void draw()
    {
      if(is_pressed && w != 0)
      {
        tft->drawRoundRect(x, y, w, h, 5, cyberpunkPink);
        tft->setTextColor(cyberpunkPink, TFT_BLACK);
      }
      else if(!is_pressed && w != 0)
      {
        tft->drawRoundRect(x, y, w, h, 5, TFT_CYAN);
        tft->setTextColor(TFT_CYAN, TFT_BLACK);
      }

      if(w != 0)
      {
        tft->setTextDatum(MC_DATUM);
        tft->drawString(label, x + (w / 2), y + (h / 2));
      }
      else
      {
        if(is_pressed) tft->setTextColor(cyberpunkPink);
        else tft->setTextColor(TFT_CYAN);
        tft->setTextSize(size);
        tft->setCursor(x, y);
        tft->print(label);
      }
    }

    virtual bool update(TS_Point *p, bool touched)
    {
      short x_p = translate_x(p->x);
      short y_p = translate_y(p->y);

      bool is_inside = false;

      if(touched && !was_touched)
      {
        if(w != 0)
        {
          if(x_p >= x && x_p <= (x + w) && y_p >= y && y_p <= (y + h))
          {
            is_inside = true;
          }
        }
        else //text-only hitbox when w == 0
        {
          if(x_p >= x && x_p <= x + (6 * size) + 10
              && y_p >= y && y_p <= y + (8 * size) + 10)
          {
            is_inside = true;
          }
        }
      }

      if(is_inside)
      {
        is_pressed = !is_pressed;
      }

      was_touched = touched;

      if(last_state != is_pressed)
      {
        draw();
        last_state = is_pressed;
      }

      return is_pressed;
    }
};

//momentary push button derived from toggle_button
class button : public toggle_button
{
  public:
    button(TFT_eSPI *tft_c, XPT2046_Touchscreen *ts_c,
      uint16_t x_c, uint16_t y_c,
      unsigned short w_c, unsigned short h_c,
      byte size_c, String label_c)
      : toggle_button(tft_c, 0, ts_c, x_c, y_c, w_c, h_c, size_c, label_c)
    {
    }

    bool update(TS_Point *p, bool touched) override
    {
      if(touched && !was_touched)
      {
        short x_p = translate_x(p->x);
        short y_p = translate_y(p->y);

        bool is_inside = false;

        if(w != 0)
        {
          if(x_p >= x && x_p <= (x + w) && y_p >= y && y_p <= (y + h))
          {
            is_inside = true;
          }
        }
        else
        {
          if(x_p >= x && x_p <= x + (label.length() * 6 * size) + 10
              && y_p >= y && y_p <= y + (8 * size) + 10)
          {
            is_inside = true;
          }
        }

        is_pressed = is_inside;
      }
      else
      {
        is_pressed = false;
      }

      was_touched = touched;

      if(last_state != is_pressed)
      {
        draw();
        last_state = is_pressed;
      }

      return is_pressed;
    }
};

//playback transport icon button (prev/play/skip)
class audio_btn
{
  private:
    TFT_eSPI *tft;
    XPT2046_Touchscreen *ts;

    uint16_t x;
    uint16_t y;
    bool is_pressed;
    bool last_state;
    bool was_touched;
    String label;

    int translate_x(int16_t &x)
    {
      using std::clamp;
      int pixel = clamp((x - 250) * 320 / 3600, 0, 320);
      return(static_cast<short>(pixel));
    }

    int translate_y(int16_t &y)
    {
      using std::clamp;
      int pixel = clamp((y - 300) * 240 / 3200, 0, 240);
      return(static_cast<short>(pixel));
    }

  public:
    audio_btn(TFT_eSPI *tft_c, XPT2046_Touchscreen *ts_c,
        uint16_t x_c, uint16_t y_c,
        String label_c)
    {
      tft = tft_c;
      ts = ts_c;
      x = x_c;
      y = y_c;
      label = label_c;

      is_pressed = false;
      last_state = false;
      play_draw = false;
      pause_draw = false;
    }

    bool play_draw;
    bool pause_draw;

    void draw()
    {
      if(is_pressed)
      {
        if(label == "prev")
        {
          tft->fillRect(x, y, 6, 40, cyberpunkPink);
          tft->fillTriangle(x + 26, y, x + 26, y + 40, x + 6, y + 20, cyberpunkPink);
          tft->fillTriangle(x + 46, y, x + 46, y + 40, x + 26, y + 20, cyberpunkPink);
        }

        if(label == "skip")
        {
          tft->fillTriangle(x, y, x, y + 40, x + 20, y + 20, cyberpunkPink);
          tft->fillTriangle(x + 20, y, x + 20, y + 40, x + 40, y + 20, cyberpunkPink);
          tft->fillRect(x + 40, y, 6, 40, cyberpunkPink);
        }
      }
      else
      {
        if(label == "prev")
        {
          tft->fillRect(x, y, 6, 40, TFT_CYAN);
          tft->fillTriangle(x + 26, y, x + 26, y + 40, x + 6, y + 20, TFT_CYAN);
          tft->fillTriangle(x + 46, y, x + 46, y + 40, x + 26, y + 20, TFT_CYAN);
        }

        if(label == "skip")
        {
          tft->fillTriangle(x, y, x, y + 40, x + 20, y + 20, TFT_CYAN);
          tft->fillTriangle(x + 20, y, x + 20, y + 40, x + 40, y + 20, TFT_CYAN);
          tft->fillRect(x + 40, y, 6, 40, TFT_CYAN);
        }
      }

      if(label == "play")
      {
        if(play_draw)
        {
          tft->fillRect(x, y, 40, 42, TFT_BLACK);
          tft->fillRect(x + 5, y, 5, 40, TFT_CYAN);
          tft->fillRect(x + 20, y, 5, 40, TFT_CYAN);
          play_draw = false;
        }
        if(pause_draw)
        {
          tft->fillRect(x, y, 40, 42, TFT_BLACK);
          tft->fillTriangle(x, y, x, y + 40, x + 30, y + 20, cyberpunkPink);
          pause_draw = false;
        }
      }
    }

    bool update(TS_Point *p, bool touched)
    {
        short x_p = translate_x(p->x);
        short y_p = translate_y(p->y);

        if(touched && !was_touched)
        {
            if(label == "prev")
            {
                is_pressed = (x_p >= x && x_p <= x + 46 && y_p >= y && y_p <= y + 40);
            }

            if(label == "play")
            {
                using std::clamp;
                x_p = clamp(static_cast<int>(x_p), 0, 320);
                //expanded hitbox for easier tapping
                is_pressed = (x_p >= x - 10 && x_p <= x + 40 && y_p >= y - 10 && y_p <= y + 50);
            }

            if(label == "skip")
            {
                is_pressed = (x_p >= x && x_p <= x + 46 && y_p >= y && y_p <= y + 40);
            }
        }
        else
        {
            is_pressed = false;
        }

        was_touched = touched;

        if(last_state != is_pressed)
        {
            draw();
            last_state = is_pressed;
        }

        return is_pressed;
    }
};

//custom a2dp sink to capture avrcp play status responses
class CustomA2DPSink : public BluetoothA2DPSink
{
protected:
    void av_hdl_avrc_evt(uint16_t event, void *p_param) override
    {
        BluetoothA2DPSink::av_hdl_avrc_evt(event, p_param);

        if (event == ESP_AVRC_CT_PLAY_STATUS_RSP_EVT)
        {
            esp_avrc_ct_cb_param_t *rc = (esp_avrc_ct_cb_param_t *)(p_param);
            uint32_t pos = rc->play_status_rsp.song_position;
            uint32_t len = rc->play_status_rsp.song_length;

            if (mutex && xSemaphoreTake(mutex, pdMS_TO_TICKS(20)) == pdTRUE)
            {
                if (pos != 0xFFFFFFFF)
                {
                    sync_base_ms = pos;
                    sync_base_tick = millis();
                }
                if (len != 0xFFFFFFFF && len > 0)
                {
                    trackInfo.duration_ms = len;
                }
                xSemaphoreGive(mutex);
            }
        }
    }
};

CustomA2DPSink *a2dp_sink;

enum
{
  SCREEN_PANEL,
  SCREEN_SETTINGS,
  SCREEN_LYRICS
};

int current_screen = SCREEN_PANEL;

button *btn_brg;
button *volume_plus;
button *volume_minus;
button *btn_settings;
button *btn_back;
toggle_button *btn_adp_eq;
toggle_button *auto_con;
toggle_button *btn_xtreme;
toggle_button *btn_ambient;

audio_btn *prev;
audio_btn *play;
audio_btn *skip;

//ambient led state
static float smooth_leds = 0.0f;
volatile float instant_bass = 0.0f;
static bool leds_cleared = false;

volatile unsigned long return_to_lyrics = 0;

//sound effects and runtime state
static volatile bool sfx_playing = false;
static volatile uint8_t sfx_queue = 0;
float volume = 0.0f;
float volume_upd = 0.0f;
unsigned short volume_pct = 0;
short bass_level_upd = 0;
short bass_level = 0;
short mid_level = 0;
short treble_level = 0;
float bass_set = 1.0f;
float mid_set = 1.0f;
float treble_set = 1.0f;
bool vol_set = false;
bool adp_eq = true;
bool xtreme_md = false;
bool eq_upd = false;
bool brightness = true;
String title;
String artist;
String title_check = "some";
String artist_check = "some";
float fill_volume;
byte minutesDet = 1;
byte minutes = 0;
volatile float voltage = 0.0f;
float voltage_upd = 0.0f;
int hours;
bool auto_conn = false;
bool auto_conn_button = false;
bool auto_play = true;
bool is_connected = false;
bool touched = false;
bool brgtns = false;
bool is_playing = true;
bool is_playing_upd = false;
bool ambient_toggle = false;
unsigned long btUpd = 0;
unsigned long dispUpd = 0;

//forward declarations
static void send_to_c3(char tag, const char* s);
void audio_state_changed(esp_a2d_audio_state_t state, void *ptr);
void on_connection_state_changed(esp_a2d_connection_state_t state, void *ptr);
void avrc_metadata_callback(uint8_t data1, const uint8_t *data2);
void avrc_play_pos_callback(uint32_t play_pos);
void avrc_playstatus_callback(esp_avrc_playback_stat_t playback);
void avrc_track_change_callback(uint8_t *id);
void read_data_stream(const uint8_t *data, uint32_t length);
void adaptive_eq();
void update_task(void *pvParameters);
void init_marquee(Marquee&, TFT_eSprite&, const String&, uint8_t, uint16_t, int);
bool step_marquee(Marquee&, TFT_eSprite& , const String&, uint8_t, uint16_t, int, unsigned long);
String getResetReason(esp_reset_reason_t reason);
void printMemoryStats();
void set_audioEQ(float &, float &, float &);
int translate_x(int16_t &);
int translate_y(int16_t &);
void draw_screen(int);
void panel_screen();
void settings_screen();
void lyrics_screen();
void request_lyrics_for_current_track();
uint32_t get_playback_pos_ms();
void xtreme_mode();
void tone_out(float, uint16_t, float);
void play_sfx(uint8_t);

void setup()
{
    if(DEBUG)
    {
        Serial.begin(921600);
    }
    Serial1.setRxBufferSize(512);
    Serial1.onReceiveError([](hardwareSerial_error_t err)
    {
        c3_rx_errs = c3_rx_errs + 1;
        c3_last_err = err;
    });
    Serial1.begin(115200, SERIAL_8N1, /*RX*/ 34, /*TX*/ 12);

    Wire.begin(SDA, SCL);

    if(!ina219.begin())
    {
        if(DEBUG) Serial.println("ina not found");
        delay(250);
    }
    else
    {
        if(DEBUG) Serial.println("=== SETUP COMPLETE ===");
        delay(250);
        voltage = ina219.getBusVoltage_V();
    }

    //block boot if battery voltage is below safe threshold
    while(voltage < 8.5f)
    {
        if(DEBUG)
        {
            Serial.println("low voltage, can't run");
        }
        voltage = ina219.getBusVoltage_V();
        delay(1500);
    }

    i2s = new I2SStream();
    vol = new VolumeStream(*i2s);
    eq = new Equalizer3Bands(*vol);
    a2dp_sink = new CustomA2DPSink();

    strip.begin();
    strip.setBrightness(255);
    strip.show();

    //disable wifi on wrover to save power and reduce bt interference
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);

    #if USE_AUDIO_LOGGING
        AudioLogger::instance().begin(Serial, AudioLogger::Warning);
    #endif
    auto cfg = i2s->defaultConfig();
    cfg.pin_bck = 25;
    cfg.pin_ws = 26;
    cfg.pin_data = 22;
    cfg.sample_rate = 44100;
    cfg.bits_per_sample = 16;
    cfg.channels = 2;
    cfg.is_master = true;

    i2s->begin(cfg);

    eq_cfg.channels = 2;
    eq_cfg.sample_rate = 44100;
    eq_cfg.bits_per_sample = 16;
    eq_cfg.freq_low = 100;
    eq_cfg.freq_high = 5000;
    eq->begin(eq_cfg);

    vol->begin(cfg);
    eq_cfg.gain_low = 0.8;
    play_sfx(1);
    vol->setVolume(0.6, 0);
    vol->setVolume(0.5, 1);

    delay(1000);
    a2dp_sink->set_avrc_metadata_attribute_mask(
        ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST | ESP_AVRC_MD_ATTR_PLAYING_TIME);
    a2dp_sink->set_avrc_metadata_callback(avrc_metadata_callback);
    a2dp_sink->set_avrc_rn_play_pos_callback(avrc_play_pos_callback, 1);
    a2dp_sink->set_avrc_rn_playstatus_callback(avrc_playstatus_callback);
    a2dp_sink->set_avrc_rn_track_change_callback(avrc_track_change_callback);
    a2dp_sink->set_on_connection_state_changed(on_connection_state_changed);
    a2dp_sink->set_on_audio_state_changed(audio_state_changed);
    a2dp_sink->set_avrc_rn_volumechange([](int new_volume)
    {
        volume = new_volume;
    });
    a2dp_sink->set_mono_downmix(true);
    a2dp_sink->set_stream_reader(read_data_stream, false);
    a2dp_sink->set_auto_reconnect(true, 5000);
    a2dp_sink->start("esp32-speaker");

    //set maximum bluetooth tx power
    esp_err_t err = esp_bredr_tx_power_set(ESP_PWR_LVL_P9, ESP_PWR_LVL_P9);

    //load persistent user settings from nvs
    prefs.begin("settings", false);
    adp_eq = prefs.getBool("adp_eq", true);
    brightness = prefs.getBool("brightness", true);
    auto_conn_button = prefs.getBool("auto_conn", false);
    ambient_toggle = prefs.getBool("ambient_toggle", true);

    adaptive_eq();

    mutex = xSemaphoreCreateMutex();
    lyrics_mutex = xSemaphoreCreateMutex();

    //run display and touch ui on core 1 to keep bt audio smooth on core 0
    xTaskCreatePinnedToCore(
        update_task,
        "update_task",
        14 * 1024,
        NULL,
        1,
        NULL,
        1
    );
}

void loop()
{
    poll_c3();
    if (sfx_queue)
    {
        uint8_t q = sfx_queue; sfx_queue = 0; play_sfx(q);
    }

    //periodically poll avrcp playback position for lyric sync
    static unsigned long last_pos_poll = 0;
    if (a2dp_sink->is_connected() && avrc_is_playing && (millis() - last_pos_poll >= 1000))
    {
        last_pos_poll = millis();
        esp_avrc_ct_send_get_play_status_cmd(1);
    }

    if(millis() - btUpd >= 2000)
    {
        //update battery voltage reading
        voltage = ina219.getBusVoltage_V();

        if(auto_conn)
        {
            a2dp_sink->reconnect();
        }

        if(MEMORY_STATS)
        {
            printMemoryStats();
        }

        if(auto_play)
        {
            a2dp_sink->play();
            auto_play = false;
        }

        btUpd = millis();
    }

    //bass-reactive ambient led animation
    if(ambient_toggle)
    {
        static unsigned long led_upd = 0;
        if (millis() - led_upd >= 10)
        {
            led_upd = millis();

            if (volume == 0 || !is_playing)
            {
                if (!leds_cleared)
                {
                    instant_bass = 0.0f;
                    smooth_leds = 0.0f;
                    strip.clear();
                    strip.show();
                    leds_cleared = true;
                }
            }
            else
            {
                leds_cleared = false;

                float raw = instant_bass;
                instant_bass *= 0.86f;

                static float dynamic_max = 1500.0f;
                if (raw > dynamic_max)
                    dynamic_max = raw;
                else
                    dynamic_max = std::max(1500.0f, dynamic_max * 0.996f);

                float norm = constrain(raw / dynamic_max, 0.0f, 1.0f);
                norm = powf(norm, 0.8f);

                float target_leds = norm * (NUM_LEDS / 2.0f);
                float speed = (target_leds > smooth_leds) ? 0.45f : 0.14f;
                smooth_leds += (target_leds - smooth_leds) * speed;

                int half = NUM_LEDS / 2;
                strip.clear();

                //blend cyan to cyberpunk pink based on intensity
                float mix = constrain(smooth_leds / (float)half, 0.0f, 1.0f);
                float base_r = 255.0f * mix;
                float base_g = 255.0f - 235.0f * mix;
                float base_b = 255.0f - 108.0f * mix;

                for (int i = 0; i < half; i++)
                {
                    float level = constrain(smooth_leds - (float)i, 0.0f, 1.0f);
                    float gamma = level * level;

                    uint32_t color = strip.Color(
                        (uint8_t)(base_r * gamma),
                        (uint8_t)(base_g * gamma),
                        (uint8_t)(base_b * gamma)
                    );

                    strip.setPixelColor((half - 1) - i, color);
                    strip.setPixelColor(half + i, color);
                }

                strip.show();
            }
        }
    }
    else
    {
        if (!leds_cleared)
        {
            instant_bass = 0.0f;
            smooth_leds = 0.0f;
            strip.clear();
            strip.show();
            leds_cleared = true;
        }
    }

    //yield to scheduler
    vTaskDelay(10 / portTICK_PERIOD_MS);
}

void audio_state_changed(esp_a2d_audio_state_t state, void *ptr)
{
    if (state == ESP_A2D_AUDIO_STATE_STARTED)
    {
        is_playing = true;
    }
    else if (state == ESP_A2D_AUDIO_STATE_STOPPED || state == ESP_A2D_AUDIO_STATE_REMOTE_SUSPEND)
    {
        is_playing = false;
    }
}

void avrc_play_pos_callback(uint32_t play_pos)
{
    if (play_pos == 0xFFFFFFFF) return;
    if (xSemaphoreTake(mutex, portMAX_DELAY))
    {
        sync_base_ms = play_pos;
        sync_base_tick = millis();
        xSemaphoreGive(mutex);
    }
}

void avrc_playstatus_callback(esp_avrc_playback_stat_t playback)
{
    if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE)
    {
        if (playback == ESP_AVRC_PLAYBACK_PLAYING)
        {
            if (!avrc_is_playing)
            {
                sync_base_tick = millis();
                avrc_is_playing = true;
            }
        }
        else if (playback == ESP_AVRC_PLAYBACK_PAUSED || playback == ESP_AVRC_PLAYBACK_STOPPED)
        {
            if (avrc_is_playing)
            {
                sync_base_ms += static_cast<uint32_t>(millis() - sync_base_tick);
                avrc_is_playing = false;
            }
        }
        xSemaphoreGive(mutex);
    }

    if (a2dp_sink && a2dp_sink->is_connected())
    {
        esp_avrc_ct_send_get_play_status_cmd(0);
    }
}

void avrc_track_change_callback(uint8_t *id)
{
    (void)id;
    if (xSemaphoreTake(mutex, portMAX_DELAY))
    {
        sync_base_ms = 0;
        sync_base_tick = millis();
        trackInfo.duration_ms = 0;
        track_version = track_version + 1;
        xSemaphoreGive(mutex);
    }
}

void avrc_metadata_callback(uint8_t data1, const uint8_t *data2)
{
    if (xSemaphoreTake(mutex, portMAX_DELAY))
    {
        switch (data1)
        {
            case 0x01: //title
                if (strncmp(trackInfo.title, (const char*)data2, sizeof(trackInfo.title) - 1) != 0)
                {
                    strncpy(trackInfo.title, (const char*)data2, sizeof(trackInfo.title) - 1);
                    trackInfo.title[sizeof(trackInfo.title) - 1] = '\0';
                    sync_base_ms = 0;
                    sync_base_tick = millis();
                    track_version = track_version + 1;
                }
                break;

            case 0x02: //artist
                if (strncmp(trackInfo.artist, (const char*)data2, sizeof(trackInfo.artist) - 1) != 0)
                {
                    strncpy(trackInfo.artist, (const char*)data2, sizeof(trackInfo.artist) - 1);
                    trackInfo.artist[sizeof(trackInfo.artist) - 1] = '\0';
                    track_version = track_version + 1;
                }
                break;

            case 0x40: //playing time in ms
                trackInfo.duration_ms = static_cast<uint32_t>(strtoul((const char*)data2, nullptr, 10));
                break;
        }
        xSemaphoreGive(mutex);
    }
}

//compute interpolated playback position in milliseconds
uint32_t get_playback_pos_ms()
{
    static uint32_t last_valid_pos = 0;

    if (mutex && xSemaphoreTake(mutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        uint32_t pos = sync_base_ms;
        if (avrc_is_playing)
        {
            pos += static_cast<uint32_t>(millis() - sync_base_tick);
        }
        if (trackInfo.duration_ms > 0 && pos > trackInfo.duration_ms)
        {
            pos = trackInfo.duration_ms;
        }
        last_valid_pos = pos;
        xSemaphoreGive(mutex);
    }
    return last_valid_pos;
}

//handle bluetooth connection/disconnection events
void on_connection_state_changed(esp_a2d_connection_state_t state, void *ptr)
{
    static bool was_conn = false;
    if(state == ESP_A2D_CONNECTION_STATE_DISCONNECTED)
    {
        if(auto_conn_button) auto_conn = true;
        else auto_conn = false;
        if (was_conn)
        {
            was_conn = false; sfx_queue = 3;
        }
    }
    else if(state == ESP_A2D_CONNECTION_STATE_CONNECTED)
    {
        auto_conn = false;
        auto_play = true;
        was_conn = true;
        sfx_queue = 2;
        auto_play = true;
    }
}

//intercept pcm audio stream for equalizer and bass envelope detection
void read_data_stream(const uint8_t *data, uint32_t length)
{
    if (!sfx_playing) eq->write(data, length);

    int16_t *pcm = (int16_t*)data;
    int samples_count = length / 4;

    //two-stage low-pass filter (~120 hz) to isolate bass energy
    static float lp1 = 0.0f;
    static float lp2 = 0.0f;
    float packet_peak = 0.0f;

    //decimated sampling (every 4th sample) to reduce cpu load
    for (int i = 0; i < samples_count; i += 4)
    {
        float s = (float)pcm[i * 2];
        lp1 += 0.068f * (s - lp1);
        lp2 += 0.068f * (lp1 - lp2);

        float a = fabsf(lp2);
        if (a > packet_peak) packet_peak = a;
    }

    if (packet_peak > instant_bass)
    {
        instant_bass = packet_peak;
    }
}

//freertos task handling tft display, sprites, and touch ui
void update_task(void *pvParameters)
{
    esp_reset_reason_t reason = esp_reset_reason();
    if(DEBUG)
    {
        Serial.println("\n[ESP32 Debug Start]");
        Serial.print("Reset Reason: ");
        Serial.println(getResetReason(reason));
    }

    tft.init();
    tft.initDMA();
    tft.setRotation(3);
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_CYAN);
    tft.setTextSize(2);
    tft.setCursor(5, 5);
    delay(1000);

    //allocate sprites in internal sram first, fallback to psram if needed
    title_spr.setColorDepth(8);
    title_spr.setAttribute(PSRAM_ENABLE, false);
    title_spr.createSprite(240, 26);
    title_spr.setTextWrap(false, false);

    artist_spr.setColorDepth(8);
    artist_spr.setAttribute(PSRAM_ENABLE, false);
    artist_spr.createSprite(240, 18);
    artist_spr.setTextWrap(false, false);

    lyrics_spr.setColorDepth(16);
    lyrics_spr.setAttribute(PSRAM_ENABLE, false);
    if (!lyrics_spr.createSprite(308, 240))
    {
        lyrics_spr.setAttribute(PSRAM_ENABLE, true);
        lyrics_spr.createSprite(308, 240);
    }

    header_spr.setColorDepth(8);
    header_spr.setAttribute(PSRAM_ENABLE, false);
    if (!header_spr.createSprite(262, 34))
    {
        header_spr.setAttribute(PSRAM_ENABLE, true);
        header_spr.createSprite(262, 34);
    }

    ledcAttach(BRIGHTNESS, PWM_FREQ, PWM_RESOLUTION);
    if(brightness)
    {
        ledcWrite(BRIGHTNESS, 255);
    }
    else
    {
        ledcWrite(BRIGHTNESS, 5);
    }

    tft.println("./??");
    delay(1000);

    pinMode(CS_PIN, OUTPUT);
    digitalWrite(CS_PIN, HIGH);
    ts.begin();
    ts.setRotation(3);

    //ui buttons initialization
    btn_brg = new button(&tft, &ts, 5, 110, 70, 40, 2, "brg");
    btn_settings = new button(&tft, &ts, 250, 10, 70, 40, 2, "sett");
    btn_adp_eq = new toggle_button(&tft, adp_eq, &ts, 5, 60, 76, 40, 2, "adp_eq");
    btn_xtreme = new toggle_button(&tft, xtreme_md, &ts, 91, 60, 76, 40, 2, "xtreme");
    auto_con = new toggle_button(&tft, auto_conn_button, &ts, 5, 160, 70, 40, 2, "acon");
    btn_ambient = new toggle_button(&tft, ambient_toggle, &ts, 85, 110, 76, 40, 2, "ambnt");
    btn_back = new button(&tft, &ts, 10, 10, 42, 30, 2, "<-");
    volume_plus = new button(&tft, &ts, 250, 60, 70, 40, 2, "+");
    volume_minus = new button(&tft, &ts, 250, 110, 70, 40, 2, "-");

    prev = new audio_btn(&tft, &ts, 34, 190, "prev");
    play = new audio_btn(&tft, &ts, 145, 190, "play");
    skip = new audio_btn(&tft, &ts, 240, 190, "skip");

    draw_screen(SCREEN_LYRICS);

    while(1)
    {
        if(ts.touched())
        {
            p = ts.getPoint();
            touched = true;
        }
        else
        {
            touched = false;
        }

        if(current_screen == SCREEN_PANEL)
        {
            panel_screen();
            vTaskDelay(5 / portTICK_PERIOD_MS);
        }
        else if(current_screen == SCREEN_SETTINGS)
        {
            settings_screen();
            vTaskDelay(5 / portTICK_PERIOD_MS);
        }
        else if(current_screen == SCREEN_LYRICS)
        {
            lyrics_screen();
        }
    }
}

String getResetReason(esp_reset_reason_t reason)
{
    if(DEBUG)
    {
        switch (reason)
        {
            case ESP_RST_POWERON: return "Power-on Reset";
            case ESP_RST_EXT: return "External Reset";
            case ESP_RST_SW: return "Software Reset";
            case ESP_RST_PANIC: return "Exception/Panic Reset";
            case ESP_RST_INT_WDT: return "Watchdog Timer Reset";
            case ESP_RST_TASK_WDT: return "Task Watchdog Reset";
            case ESP_RST_WDT: return "Other Watchdog Reset";
            case ESP_RST_DEEPSLEEP: return "Wake from Deep Sleep";
            case ESP_RST_BROWNOUT: return "Brownout Reset";
            case ESP_RST_SDIO: return "SDIO Reset";
            default: return "Unknown Reset";
        }
    }

    return "";
}

//log internal sram and psram usage
void printMemoryStats()
{
    if(DEBUG)
    {
        Serial.println("--- Memory Statistics ---");

        //internal ram
        size_t freeHeap = ESP.getFreeHeap();
        size_t totalHeap = ESP.getHeapSize();
        size_t minFreeHeap = ESP.getMinFreeHeap();
        size_t maxAllocHeap = ESP.getMaxAllocHeap();

        Serial.printf("Internal RAM: Free: %d / Total: %d bytes\n", freeHeap, totalHeap);
        Serial.printf("Min Free Ever: %d | Max Alloc Block: %d\n", minFreeHeap, maxAllocHeap);

        //external psram
        if(psramFound())
        {
            size_t freePSRAM = ESP.getFreePsram();
            size_t totalPSRAM = ESP.getPsramSize();
            Serial.printf("PSRAM: Free: %d / Total: %d bytes\n", freePSRAM, totalPSRAM);
        }
        else
        {
            Serial.println("PSRAM: NOT FOUND or NOT ENABLED!");
        }

        Serial.println("-------------------------");
    }
}

//clamp and apply 3-band equalizer gains
void set_audioEQ(float &bass, float &mid, float &treble)
{
    using std::clamp;

    bass = clamp(bass, 0.0f, 3.5f);
    mid = clamp(mid, 0.0f, 2.0f);
    treble = clamp(treble, 0.0f, 2.0f);

    eq_cfg.gain_low = bass;
    eq_cfg.gain_medium = mid;
    eq_cfg.gain_high = treble;

    bass_level = static_cast<short>(roundf((bass - 1.0f) * 100.0f));
    mid_level = static_cast<short>(roundf((mid - 1.0f) * 100.0f));
    treble_level = static_cast<short>(roundf((treble - 1.0f) * 100.f));
}

//dynamic loudness eq curve based on current volume percentage
void adaptive_eq()
{
    if(!adp_eq)
    {
        return;
    }

    if(volume_pct > 95)
    {
        bass_set = 1.0f;
        mid_set = 0.8f;
        treble_set = 0.5f;
    }
    else if(volume_pct > 90 && volume_pct <= 95)
    {
        bass_set = 1.1f;
        mid_set = 0.9f;
        treble_set = 0.5f;
    }
    else if(volume_pct > 85 && volume_pct <= 90)
    {
        bass_set = 1.2;
        mid_set = 0.9;
        treble_set = 0.6;
    }
    else if(volume_pct > 80 && volume_pct <= 85)
    {
        bass_set = 1.5;
        mid_set = 0.9;
        treble_set = 0.6;
    }
    else if(volume_pct > 75 && volume_pct <= 80)
    {
        bass_set = 1.7f;
        mid_set = 1.0f;
        treble_set = 0.6f;
    }
    else if(volume_pct > 70 && volume_pct <= 75)
    {
        bass_set = 1.8f;
        mid_set = 1.3f;
        treble_set = 0.8f;
    }
    else if(volume_pct > 50 && volume_pct <= 70)
    {
        bass_set = 2.5f;
        mid_set = 1.4f;
        treble_set = 1.0f;
    }
    else if(volume_pct > 30 && volume_pct <= 50)
    {
        bass_set = 2.5f;
        mid_set = 1.4f;
        treble_set = 1.0f;
    }
    else if(volume_pct >= 0 && volume_pct <= 30)
    {
        bass_set = 3.0;
        mid_set = 1.6;
        treble_set = 1;
    }

    set_audioEQ(bass_set, mid_set, treble_set);
}

static bool title_was_touched = false;
static int lyrics_last_drawn_idx = -2;
static uint32_t lyrics_last_timer_sec = 0xFFFFFFFF;
static uint32_t lyrics_header_track_ver = 0;
static uint32_t lyrics_seen_track_ver = 0;
static bool lyrics_pending_reload = false;
static unsigned long lyrics_pending_reload_at = 0;

//copy up to max_chars utf-8 codepoints without splitting multi-byte chars
static void copy_utf8_prefix(const char* src, size_t max_chars, char* dst, size_t dst_size)
{
    size_t chars = 0;
    size_t i = 0;
    while (src[i] != '\0' && (i + 1) < dst_size)
    {
        uint8_t b = static_cast<uint8_t>(src[i]);
        if ((b & 0xC0) != 0x80)
        {
            if (chars >= max_chars) break;
            chars++;
        }
        dst[i] = src[i];
        i++;
    }
    //roll back if a multi-byte character was cut mid-sequence
    while (i > 0 && (static_cast<uint8_t>(dst[i - 1]) & 0xC0) == 0x80)
    {
        i--;
    }
    if (i > 0 && (static_cast<uint8_t>(dst[i - 1]) & 0x80) != 0)
    {
        //drop dangling utf-8 lead byte
        uint8_t lead = static_cast<uint8_t>(dst[i - 1]);
        size_t need = ((lead & 0xE0) == 0xC0) ? 2 : (((lead & 0xF0) == 0xE0) ? 3 : 4);
        if (need > 1) i--;
    }
    dst[i] = '\0';
}

//word-wrap utf-8 text into fixed line buffers
static size_t wrap_utf8_lines(const char* src, size_t max_chars, char out[][104], size_t max_lines)
{
    if (!src || src[0] == '\0' || max_lines == 0) return 0;

    size_t line_idx = 0;
    size_t pos = 0;
    size_t len = strlen(src);

    while (pos < len && line_idx < max_lines)
    {
        while (pos < len && src[pos] == ' ') pos++;
        if (pos >= len) break;

        size_t start = pos;
        size_t chars = 0;
        size_t last_space = 0;
        bool has_space = false;
        size_t end_pos = pos;

        while (pos < len)
        {
            uint8_t b = static_cast<uint8_t>(src[pos]);
            size_t char_bytes = 1;
            if ((b & 0xE0) == 0xC0) char_bytes = 2;
            else if ((b & 0xF0) == 0xE0) char_bytes = 3;
            else if ((b & 0xF8) == 0xF0) char_bytes = 4;
            if (pos + char_bytes > len) char_bytes = len - pos;

            if (chars + 1 > max_chars)
            {
                break;
            }

            if (src[pos] == ' ')
            {
                last_space = pos;
                has_space = true;
            }

            pos += char_bytes;
            chars++;
            end_pos = pos;
        }

        if (pos < len && has_space && last_space > start)
        {
            end_pos = last_space;
            pos = last_space + 1;
        }

        size_t copy_len = end_pos - start;
        if (copy_len >= 104) copy_len = 103;
        memcpy(out[line_idx], src + start, copy_len);
        out[line_idx][copy_len] = '\0';
        line_idx++;
    }

    return line_idx;
}

//render wrapped text block into sprite and return updated y coordinate
static int draw_wrapped_block_spr(TFT_eSprite& spr, const char* text, int y, uint8_t size,
                                  uint16_t color, size_t max_chars, size_t max_lines, int line_h)
{
    if (!text || text[0] == '\0') return y;
    char lines[4][104];
    size_t cap = (max_lines > 4) ? 4 : max_lines;
    size_t n = wrap_utf8_lines(text, max_chars, lines, cap);

    spr.setTextFont(1);
    spr.setTextSize(size);
    spr.setTextColor(color);

    for (size_t i = 0; i < n; i++)
    {
        if (y >= 192) break;
        if (y + line_h > 0)
        {
            spr.setCursor(6, y);
            spr.print(lines[i]);
        }
        y += line_h;
    }
    return y;
}

//send metadata and lyrics fetch request to esp32-c3 over uart
void request_lyrics_for_current_track()
{
    char t_buf[256] = "";
    char a_buf[256] = "";
    uint32_t dur_ms = 0;
    uint32_t cur_ver = 0;

    if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE)
    {
        strncpy(t_buf, trackInfo.title, sizeof(t_buf) - 1);
        strncpy(a_buf, trackInfo.artist, sizeof(a_buf) - 1);
        dur_ms = trackInfo.duration_ms;
        cur_ver = track_version;
        xSemaphoreGive(mutex);
    }

    uint32_t req_id = 0;
    bool has_title = (t_buf[0] != '\0');

    if (lyrics_mutex && xSemaphoreTake(lyrics_mutex, portMAX_DELAY) == pdTRUE)
    {
        lyrics_count = 0;
        lyrics_pool_used = 0;
        lyrics_err_msg[0] = '\0';
        lyrics_req_seq++;
        lyrics_active_req_id = lyrics_req_seq;
        req_id = lyrics_active_req_id;
        lyrics_track_version = cur_ver;
        lyrics_state = has_title ? LYR_LOADING : LYR_NONE;
        lyrics_dirty = true;
        xSemaphoreGive(lyrics_mutex);
    }

    lyrics_seen_track_ver = cur_ver;
    lyrics_last_drawn_idx = -2;

    if (has_title)
    {
        send_to_c3('T', t_buf);
        send_to_c3('A', a_buf);
        char dur_str[16];
        snprintf(dur_str, sizeof(dur_str), "%lu", static_cast<unsigned long>(dur_ms / 1000));
        send_to_c3('D', dur_str);
        Serial1.printf("LREQ:%lu\n", static_cast<unsigned long>(req_id));
        if (DEBUG)
        {
            Serial.printf("[WROVER -> C3] LREQ:%lu (%s - %s)\n",
                          static_cast<unsigned long>(req_id), a_buf, t_buf);
        }
    }
}

//draw top header bar with truncated title and playback timer
static void draw_lyrics_header(bool force_title)
{
    uint32_t cur_ver = track_version;
    uint32_t sec = get_playback_pos_ms() / 1000;

    if (!force_title && lyrics_header_track_ver == cur_ver && sec == lyrics_last_timer_sec)
    {
        return;
    }

    char t_buf[256] = "";
    if (xSemaphoreTake(mutex, 0) == pdTRUE)
    {
        strncpy(t_buf, trackInfo.title, sizeof(t_buf) - 1);
        xSemaphoreGive(mutex);
    }
    char short_title[48];
    copy_utf8_prefix(t_buf[0] ? t_buf : "No track", 15, short_title, sizeof(short_title));

    uint32_t mm = sec / 60;
    uint32_t ss = sec % 60;
    char tstr[12];
    snprintf(tstr, sizeof(tstr), "%02lu:%02lu",
             static_cast<unsigned long>(mm), static_cast<unsigned long>(ss));

    header_spr.fillSprite(TFT_BLACK);
    header_spr.setTextFont(1);
    header_spr.setTextSize(2);

    header_spr.setTextColor(TFT_CYAN);
    header_spr.setCursor(2, 8);
    header_spr.print(short_title);

    header_spr.setTextColor(cyberpunkPink);
    header_spr.setCursor(196, 8);
    header_spr.print(tstr);

    header_spr.pushSprite(58, 8);

    lyrics_header_track_ver = cur_ver;
    lyrics_last_timer_sec = sec;
}

void open_lyrics_screen()
{
    uint32_t cur_ver = track_version;
    bool need_req = false;
    if (lyrics_mutex && xSemaphoreTake(lyrics_mutex, portMAX_DELAY) == pdTRUE)
    {
        if (lyrics_track_version != cur_ver || lyrics_state == LYR_IDLE || lyrics_state == LYR_ERROR)
        {
            need_req = true;
        }
        lyrics_dirty = true;
        xSemaphoreGive(lyrics_mutex);
    }

    lyrics_pending_reload = false;
    lyrics_seen_track_ver = cur_ver;
    lyrics_last_drawn_idx = -2;
    lyrics_last_timer_sec = 0xFFFFFFFF;

    current_screen = SCREEN_LYRICS;
    draw_screen(SCREEN_LYRICS);

    if (need_req)
    {
        request_lyrics_for_current_track();
    }
}

void draw_screen(int screen_id)
{
    tft.fillScreen(TFT_BLACK);
    if(screen_id == SCREEN_PANEL)
    {
        volume_minus->draw();
        volume_plus->draw();
        prev->draw();
        if(is_playing)
        {
            play->play_draw = true;
        }
        else
        {
            play->pause_draw = true;
        }
        play->draw();
        skip->draw();
        btn_settings->draw();
    }
    else if(screen_id == SCREEN_SETTINGS)
    {
        btn_back->draw();
        btn_adp_eq->draw();
        btn_brg->draw();
        auto_con->draw();
        btn_xtreme->draw();
        btn_ambient->draw();
    }
    else if(screen_id == SCREEN_LYRICS)
    {
        btn_back->draw();
        tft.drawFastHLine(0, 46, 320, TFT_DARKGREY);
        draw_lyrics_header(true);
    }
}

//main playback control screen
void panel_screen()
{
    //auto-return to lyrics screen after 10s of inactivity
    if(millis() - return_to_lyrics >= 10000)
    {
        tft.fillScreen(TFT_BLACK);
        current_screen = SCREEN_LYRICS;
        draw_screen(SCREEN_LYRICS);
    }

    static unsigned long last_mq_ms = 0;
    unsigned long now = millis();
    if (now - last_mq_ms >= 16)
    {
        last_mq_ms = now;
        if (step_marquee(title_mq, title_spr, title_check, 3, TFT_CYAN, 1, now))
        {
            title_spr.pushSprite(0, 4);
        }
        if (step_marquee(artist_mq, artist_spr, artist_check, 2, cyberpunkPink, 1, now))
        {
            artist_spr.pushSprite(0, 34);
        }
    }

    if(millis() - dispUpd >= 200)
    {
        if(xSemaphoreTake(mutex, 0) == pdTRUE)
        {
            title = trackInfo.title;
            artist = trackInfo.artist;
            xSemaphoreGive(mutex);
        }

        if (title_check != title || artist_check != artist)
        {
            init_marquee(title_mq, title_spr, title, 3, TFT_CYAN, 1);
            title_spr.pushSprite(0, 4);

            init_marquee(artist_mq, artist_spr, artist, 2, cyberpunkPink, 1);
            artist_spr.pushSprite(0, 34);

            title_check = title;
            artist_check = artist;
        }

        //volume percentage indicator
        if(volume_upd != volume)
        {
            volume_pct = static_cast<short>(round(volume * 100 / 127));
            tft.setCursor(97, 160);
            tft.setTextSize(2);
            tft.setTextColor(TFT_CYAN);
            tft.fillRect(97, 160, 48, 16, TFT_BLACK);
            tft.print(volume_pct);
            tft.print("%");
            adaptive_eq();
            vol_set = true;

            volume_upd = volume;
        }

        //bass eq indicator
        if(bass_level_upd != bass_level)
        {
            tft.setCursor(150, 160);
            tft.setTextSize(2);
            tft.setTextColor(TFT_CYAN);
            tft.fillRect(150, 160, 60, 16, TFT_BLACK);
            tft.print(bass_level);
            tft.print("%");

            bass_level_upd = bass_level;
        }

        //system uptime counter
        hours = millis() / 1000 / 3600;
        minutes = millis() / 1000 / 60 - hours * 60;
        if(minutesDet != minutes)
        {
            tft.setTextSize(2);
            tft.fillRect(238, 160, 72, 16, TFT_BLACK);
            tft.setTextColor(cyberpunkPink);

            if(hours < 100) tft.setCursor(250, 160);
            else tft.setCursor(238, 160);

            if(hours < 10) tft.print(0);
            tft.print(hours);
            tft.print(":");
            if(minutes < 10) tft.print(0);
            tft.print(minutes);

            minutesDet = minutes;
        }

        //battery voltage readout
        if(fabs(voltage - voltage_upd) > 0.1)
        {
            tft.fillRect(5, 160, 72, 16, TFT_BLACK);
            tft.setCursor(5, 160);
            tft.setTextSize(2);
            tft.setTextColor(TFT_GREEN);
            tft.print(voltage);
            tft.print("V");

            voltage_upd = voltage;
        }

        if(DEBUG)
        {
            if(ts.touched())
            {
                p = ts.getPoint();
                Serial.print("x: ");
                Serial.println(p.x);
                Serial.print("y: ");
                Serial.println(p.y);
                Serial.print("z: ");
                Serial.println(p.z);
            }
        }

        //sync play/pause icon state
        if(is_playing_upd != is_playing)
        {
            if(is_playing)
            {
                play->play_draw = true;
                play->draw();
                is_playing_upd = is_playing;
            }
            else
            {
                play->pause_draw = true;
                play->draw();
                is_playing_upd = is_playing;
            }
        }

        dispUpd = millis();
    }

    //tap title area to open lyrics screen
    if(touched && !title_was_touched)
    {
        using std::clamp;
        short tx = static_cast<short>(clamp((p.x - 250) * 320 / 3600, 0, 320));
        short ty = static_cast<short>(clamp((p.y - 300) * 240 / 3200, 0, 240));
        if(tx >= 0 && tx <= 240 && ty >= 0 && ty <= 60)
        {
            title_was_touched = true;
            open_lyrics_screen();
            return;
        }
    }
    title_was_touched = touched;

    if(btn_settings->update(&p, touched))
    {
        current_screen = SCREEN_SETTINGS;
        draw_screen(current_screen);
    }

    if(volume_minus->update(&p, touched))
    {
        if(volume >= 12.7) volume -= 12.7;
        else volume = 0;
        a2dp_sink->set_volume(volume);
        vTaskDelay(200 / portTICK_PERIOD_MS);
    }

    if(volume_plus->update(&p, touched))
    {
        if(volume <= 127) volume += 12.7;
        if(volume > 127) volume = volume - (volume - 127);
        a2dp_sink->set_volume(volume);
    }

    if(prev->update(&p, touched))
    {
        a2dp_sink->previous();
    }

    if(play->update(&p, touched))
    {
        if(is_playing)
        {
            a2dp_sink->pause();
            play->pause_draw = true;
        }
        else
        {
            a2dp_sink->play();
            play->play_draw = true;
        }
    }

    if(skip->update(&p, touched))
    {
        a2dp_sink->next();
    }
}

//settings configuration screen
void settings_screen()
{
    if(btn_back->update(&p, touched))
    {
        current_screen = SCREEN_PANEL;
        draw_screen(current_screen);
        title_was_touched = true;

        return_to_lyrics = millis();

        //force immediate redraw of panel indicators
        title_check = "null";
        artist_check = "null";
        volume_upd = 0;
        bass_level_upd = 0;
        minutesDet = 0;
        voltage_upd = 0.0f;
    }

    if(btn_brg->update(&p, touched))
    {
        brightness = !brightness;
        prefs.putBool("brightness", brightness);

        if(brightness)
        {
            ledcWrite(BRIGHTNESS, 255);
        }
        else
        {
            ledcWrite(BRIGHTNESS, 5);
        }
    }

    //persist toggle changes to nvs only when state changes
    bool switch_adp_eq = btn_adp_eq->update(&p, touched);
    if(switch_adp_eq != adp_eq)
    {
        adp_eq = switch_adp_eq;
        prefs.putBool("adp_eq", adp_eq);
    }

    bool switch_ambient_toggle = btn_ambient->update(&p, touched);
    if(switch_ambient_toggle != ambient_toggle)
    {
        ambient_toggle = switch_ambient_toggle;
        prefs.putBool("ambient_toggle", ambient_toggle);
    }

    bool switch_xtreme_md = btn_xtreme->update(&p, touched);
    if(switch_xtreme_md != xtreme_md)
    {
        xtreme_md = switch_xtreme_md;
        xtreme_mode();
    }

    bool switch_auto_conn = auto_con->update(&p, touched);
    if(switch_auto_conn != auto_conn_button)
    {
        auto_conn_button = switch_auto_conn;
        prefs.putBool("auto_conn", auto_conn_button);
    }
}

//synced lyrics screen with smooth vertical scroll animation
void lyrics_screen()
{
    if (btn_back->update(&p, touched))
    {
        current_screen = SCREEN_PANEL;
        draw_screen(current_screen);
        title_was_touched = true;

        return_to_lyrics = millis();

        title_check = "null";
        artist_check = "null";
        volume_upd = 0;
        bass_level_upd = 0;
        minutesDet = 0;
        voltage_upd = 0.0f;
        vTaskDelay(5 / portTICK_PERIOD_MS);
        return;
    }

    //debounce track change before requesting new lyrics
    uint32_t cur_ver = track_version;
    if (cur_ver != lyrics_seen_track_ver)
    {
        lyrics_seen_track_ver = cur_ver;
        lyrics_pending_reload = true;
        lyrics_pending_reload_at = millis();
        if (lyrics_mutex && xSemaphoreTake(lyrics_mutex, portMAX_DELAY) == pdTRUE)
        {
            lyrics_count = 0;
            lyrics_pool_used = 0;
            lyrics_state = LYR_LOADING;
            lyrics_dirty = true;
            xSemaphoreGive(lyrics_mutex);
        }
    }

    if (lyrics_pending_reload && (millis() - lyrics_pending_reload_at >= 400))
    {
        lyrics_pending_reload = false;
        request_lyrics_for_current_track();
    }

    draw_lyrics_header(false);

    static unsigned long last_frame_ms = 0;
    unsigned long now = millis();
    unsigned long elapsed_ms = now - last_frame_ms;
    if (elapsed_ms < 5)
    {
        vTaskDelay(1);
        return;
    }
    float dt = elapsed_ms / 1000.0f;
    if (dt > 0.05f) dt = 0.05f;
    last_frame_ms = now;

    static LyricsState state_snap = LYR_IDLE;
    static int active_idx = -1;
    static char prev_line[200] = "";
    static char cur_line[200] = "";
    static char next1_line[200] = "";
    static char next2_line[200] = "";
    static char next3_line[200] = "";
    static char err_snap[48] = "";
    static float scroll_offset_px = 0.0f;

    uint32_t pos_ms = get_playback_pos_ms();
    bool need_redraw = false;
    int prev_drawn_idx = lyrics_last_drawn_idx;

    if (lyrics_mutex && xSemaphoreTake(lyrics_mutex, 0) == pdTRUE)
    {
        state_snap = lyrics_state;
        int new_idx = -1;

        if (state_snap == LYR_READY && lyrics_count > 0)
        {
            for (size_t i = 0; i < lyrics_count; i++)
            {
                if (lyrics_lines[i].ms <= pos_ms)
                {
                    new_idx = static_cast<int>(i);
                }
                else
                {
                    break;
                }
            }
        }

        if (lyrics_dirty || (state_snap == LYR_READY && new_idx != lyrics_last_drawn_idx))
        {
            need_redraw = true;
            lyrics_dirty = false;
            active_idx = new_idx;
            lyrics_last_drawn_idx = active_idx;

            prev_line[0] = '\0';
            cur_line[0] = '\0';
            next1_line[0] = '\0';
            next2_line[0] = '\0';
            next3_line[0] = '\0';

            if (state_snap == LYR_READY)
            {
                if (active_idx - 1 >= 0)
                {
                    strncpy(prev_line, lyrics_pool + lyrics_lines[active_idx - 1].offset, sizeof(prev_line) - 1);
                }
                if (active_idx >= 0)
                {
                    strncpy(cur_line, lyrics_pool + lyrics_lines[active_idx].offset, sizeof(cur_line) - 1);
                }
                if (active_idx + 1 < static_cast<int>(lyrics_count))
                {
                    strncpy(next1_line, lyrics_pool + lyrics_lines[active_idx + 1].offset, sizeof(next1_line) - 1);
                }
                if (active_idx + 2 < static_cast<int>(lyrics_count))
                {
                    strncpy(next2_line, lyrics_pool + lyrics_lines[active_idx + 2].offset, sizeof(next2_line) - 1);
                }
                if (active_idx + 3 < static_cast<int>(lyrics_count))
                {
                    strncpy(next3_line, lyrics_pool + lyrics_lines[active_idx + 3].offset, sizeof(next3_line) - 1);
                }
            }
            else if (state_snap == LYR_ERROR)
            {
                strncpy(err_snap, lyrics_err_msg, sizeof(err_snap) - 1);
            }
        }
        xSemaphoreGive(lyrics_mutex);
    }

    if (need_redraw)
    {
        if (state_snap == LYR_READY && prev_drawn_idx >= 0 && active_idx == prev_drawn_idx + 1)
        {
            scroll_offset_px = 26.0f;
        }
        else
        {
            scroll_offset_px = 0.0f;
        }
    }
    else if (scroll_offset_px <= 0.0f)
    {
        vTaskDelay(5 / portTICK_PERIOD_MS);
        return;
    }

    if (scroll_offset_px > 0.0f)
    {
        //fps-independent exponential decay
        scroll_offset_px *= expf(-18.0f * dt);
        if (scroll_offset_px < 0.4f)
        {
            scroll_offset_px = 0.0f;
        }
    }

    lyrics_spr.fillSprite(TFT_BLACK);
    lyrics_spr.setTextFont(1);
    lyrics_spr.setTextDatum(TL_DATUM);

    if (state_snap == LYR_LOADING)
    {
        lyrics_spr.setTextSize(2);
        lyrics_spr.setTextColor(TFT_CYAN);
        lyrics_spr.setCursor(60, 76);
        lyrics_spr.print("Loading lyrics...");
        lyrics_spr.pushSprite(6, 50);
        vTaskDelay(5 / portTICK_PERIOD_MS);
        return;
    }
    if (state_snap == LYR_NONE)
    {
        lyrics_spr.setTextSize(2);
        lyrics_spr.setTextColor(TFT_CYAN);
        lyrics_spr.setCursor(64, 76);
        lyrics_spr.print("No synced lyrics");
        lyrics_spr.pushSprite(6, 50);
        vTaskDelay(5 / portTICK_PERIOD_MS);
        return;
    }
    if (state_snap == LYR_ERROR)
    {
        lyrics_spr.setTextSize(2);
        lyrics_spr.setTextColor(cyberpunkPink);
        lyrics_spr.setCursor(20, 76);
        lyrics_spr.print("Err: ");
        lyrics_spr.print(err_snap);
        lyrics_spr.pushSprite(6, 50);
        vTaskDelay(5 / portTICK_PERIOD_MS);
        return;
    }
    if (state_snap != LYR_READY)
    {
        vTaskDelay(5 / portTICK_PERIOD_MS);
        return;
    }

    int y = 6 + static_cast<int>(roundf(scroll_offset_px));

    if (prev_line[0] != '\0')
    {
        y = draw_wrapped_block_spr(lyrics_spr, prev_line, y, 1, 0x7BEF, 46, 2, 11);
        y += 6;
    }

    if (active_idx < 0)
    {
        lyrics_spr.setTextSize(2);
        lyrics_spr.setTextColor(cyberpunkPink);
        if (y + 20 > 0 && y < 192)
        {
            lyrics_spr.setCursor(6, y);
            lyrics_spr.print("...");
        }
        y += 26;
    }
    else if (cur_line[0] == '\0')
    {
        lyrics_spr.setTextSize(2);
        lyrics_spr.setTextColor(cyberpunkPink);
        if (y + 20 > 0 && y < 192)
        {
            lyrics_spr.setCursor(6, y);
            lyrics_spr.print("~ ~ ~");
        }
        y += 26;
    }
    else
    {
        y = draw_wrapped_block_spr(lyrics_spr, cur_line, y, 2, cyberpunkPink, 25, 3, 20);
        y += 8;
    }

    if (next1_line[0] != '\0' && y < 192)
    {
        y = draw_wrapped_block_spr(lyrics_spr, next1_line, y, 2, TFT_CYAN, 25, 2, 20);
        y += 6;
    }

    if (next2_line[0] != '\0' && y < 192)
    {
        y = draw_wrapped_block_spr(lyrics_spr, next2_line, y, 1, 0x04D3, 46, 2, 11);
        y += 6;
    }

    if (next3_line[0] != '\0' && y < 192)
    {
        draw_wrapped_block_spr(lyrics_spr, next3_line, y, 1, 0x04D3, 46, 1, 11);
    }

    lyrics_spr.pushSprite(6, 50);
    vTaskDelay(scroll_offset_px > 0.0f ? 1 : (5 / portTICK_PERIOD_MS));
}

//send tagged single-line message to esp32-c3
static void send_to_c3(char tag, const char* s)
{
    Serial1.write(tag);
    Serial1.write(':');
    for (const char* p = s; *p; ++p)
    {
        //replace embedded newlines to preserve line-based uart protocol
        Serial1.write((*p == '\n' || *p == '\r') ? ' ' : *p);
    }
    Serial1.write('\n');
}

//toggle higher output gain when battery voltage is sufficient
void xtreme_mode()
{
    if(xtreme_md && voltage > 9)
    {
        vol->setVolume(0.7, 0);
        vol->setVolume(0.6, 1);
    }
    else
    {
        vol->setVolume(0.6, 0);
        vol->setVolume(0.5, 1);
    }
}

//generate sine wave tone with linear fade-in/fade-out
void tone_out(float hz, uint16_t ms, float v)
{
    vol->setVolume(v, 0);
    vol->setVolume(v, 1);

    uint32_t total = (44100UL * ms) / 1000;
    uint32_t fade = std::min<uint32_t>(total / 4, 441);
    int16_t buf[256];
    float phase = 0.0f;
    float step = 6.2831853f * hz / 44100.0f;

    for (uint32_t i = 0; i < total; )
    {
        size_t n = std::min<size_t>(128, total - i);
        for (size_t j = 0; j < n; j++, i++)
        {
            float env = 1.0f;
            if (i < fade) env = (float)i / fade;
            else if (i > total - fade) env = (float)(total - i) / fade;

            int16_t s = (int16_t)(sinf(phase) * 32000.0f * env);
            buf[j * 2] = buf[j * 2 + 1] = s;

            phase += step;
            if (phase >= 6.2831853f) phase -= 6.2831853f;
        }
        vol->write((uint8_t*)buf, n * 4);
    }
}

//generate 4-second sub-bass startup sweep (20 hz -> 33 hz -> 20 hz)
void sub_sweep_4s(float max_vol)
{
    vol->setVolume(max_vol, 0);
    vol->setVolume((max_vol - 0.1), 1);

    constexpr uint32_t total = 44100UL * 4;
    int16_t buf[256];
    float phase = 0.0f;

    for (uint32_t i = 0; i < total; )
    {
        size_t n = std::min<size_t>(128, total - i);
        for (size_t j = 0; j < n; j++, i++)
        {
            float u = static_cast<float>(i) / static_cast<float>(total);
            float bell = sinf(3.14159265f * u);

            float hz = 20.0f + 13.0f * bell;
            int16_t s = static_cast<int16_t>(sinf(phase) * 32000.0f * bell);
            buf[j * 2] = buf[j * 2 + 1] = s;

            phase += 6.2831853f * hz / 44100.0f;
            if (phase >= 6.2831853f) phase -= 6.2831853f;
        }
        vol->write((uint8_t*)buf, n * 4);
    }
}

//play system sound effect by id
void play_sfx(uint8_t id)
{
    sfx_playing = true;
    if (id == 1) //power-on
    {
        if(voltage >= 14.5f)
        {
            sub_sweep_4s(0.5f);
        }
        else if(voltage >= 11.5f)
        {
            sub_sweep_4s(0.35f);
        }
        else if(voltage >= 8.5f)
        {
            sub_sweep_4s(0.2f);
        }
    }
    else if (id == 2) //connect
    {
        tone_out(587.33f, 80, 0.02f);
        tone_out(880.0f, 140, 0.02f);
    }
    else if (id == 3) //disconnect
    {
        tone_out(880.0f, 80, 0.02f);
        tone_out(587.33f, 140, 0.02f);
    }
    xtreme_mode();
    sfx_playing = false;
}

//initialize marquee state and render initial frame
void init_marquee(Marquee& mq, TFT_eSprite& spr, const String& text, uint8_t size, uint16_t color, int y_off)
{
    spr.setTextFont(1);
    spr.setTextSize(size);
    mq.text_w = spr.textWidth(text);
    mq.pos = 0.0f;
    mq.phase = 0;
    mq.phase_ms = millis();
    mq.last_step_ms = mq.phase_ms;
    mq.active = (mq.text_w > 236);

    spr.fillSprite(TFT_BLACK);
    spr.setTextColor(color);
    spr.setCursor(2, y_off);
    spr.print(text);
}

//advance marquee scroll position; returns true if sprite needs push
bool step_marquee(Marquee& mq, TFT_eSprite& spr, const String& text, uint8_t size, uint16_t color, int y_off, unsigned long now)
{
    if (!mq.active) return false;

    float dt = (now - mq.last_step_ms) / 1000.0f;
    if (dt > 0.05f) dt = 0.05f;
    mq.last_step_ms = now;

    constexpr float speed_px_s = 38.0f; //scrolling speed in px/s
    constexpr int gap_px = 48;          //gap before text wraps around
    float loop_span = static_cast<float>(mq.text_w + gap_px);

    if (mq.phase == 0)
    {
        if (now - mq.phase_ms >= 1500)
        {
            mq.phase = 1;
        }
        return false;
    }

    mq.pos += speed_px_s * dt;
    if (mq.pos >= loop_span)
    {
        mq.pos = 0.0f;
        mq.phase = 0;
        mq.phase_ms = now;
    }

    int x = 2 - static_cast<int>(roundf(mq.pos));

    spr.fillSprite(TFT_BLACK);
    spr.setTextFont(1);
    spr.setTextSize(size);
    spr.setTextColor(color);

    spr.setCursor(x, y_off);
    spr.print(text);

    if (x + mq.text_w + gap_px < 240)
    {
        spr.setCursor(x + mq.text_w + gap_px, y_off);
        spr.print(text);
    }

    return true;
}
