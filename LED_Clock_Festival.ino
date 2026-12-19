/*
 * ============================================================================
 *  LED_Clock — 64x32 HUB75 RGB matrix clock for Arduino Mega 2560
 * ============================================================================
 *
 *  Hardware
 *    - Waveshare RGB-Matrix-P4-64x32 (64 x 32 pixels, 1/16 scan, HUB75)
 *    - Arduino Mega 2560
 *    - Optional: DS3231 / DS3231 AT24C32 RTC module on SDA=20, SCL=21
 *    - Optional: HC-SR501 PIR OUT -> D2, 5 V and GND
 *    - Optional: momentary button D3 -> GND (internal pull-up used)
 *
 *  Wiring (panel HUB75 input -> Mega)
 *    R1 -> D24     G1 -> D25     B1 -> D26
 *    R2 -> D27     G2 -> D28     B2 -> D29
 *    A  -> A0      B  -> A1      C  -> A2      D  -> A3
 *    CLK-> D11     LAT-> D10     OE -> D9
 *    GND-> GND (common ground with the 5 V panel supply)
 *
 *  The panel needs its own 5 V / 3 A supply. Do NOT power it from the Mega 5V pin.
 *
 *  On/off schedule (screen is dark outside these windows):
 *    workday  (Mon-Fri): 06:40-07:50, 20:20-22:30
 *    holiday  (weekend / official holiday): 07:30-09:00, 10:30-12:20,
 *              17:30-19:20, 20:30-22:30
 *    Outside the windows, PIR motion or the button turns the screen on for
 *    30 seconds.  Offline tables in festival_data.h hold the 2026/2027
 *    official holiday spans and make-up workdays; "HOL 1"/"HOL 2" force a
 *    schedule, "HOLR n" is the date-scoped HA/ESP hint, and "HOL 0" returns
 *    to automatic judgement (weekend or official holiday).  "ON"/"OFF"
 *    temporarily override the schedule.
 *
 *  Top-left block: countdown seconds until the screen goes dark (schedule
 *  window end or PIR/button wake timeout), in pure white.  With 16..120 s
 *  left it alternates 4 s countdown / 2 s temperature+weather; while no
 *  countdown is visible the block rotates every 5 s between the two-digit
 *  year and temperature+weather (DS3231 temperature and/or "WTHR n" icon).
 *
 *  Festival greeting: the offline table in festival_data.h covers 2026-2030
 *  (official holiday spans + make-up workdays for 2026/2027).  Every festival
 *  shows 10 s of clock, then its animation (fireworks for 元旦/春节, tree for
 *  圣诞, cake for birthdays 1/1, 1/2, 1/3, a small icon for the others) and
 *  two four-character greeting pages.  Birthday entries (phrase 9..11) are
 *  exact-date matches and take priority over other festivals and holiday
 *  spans on the same date.  FESTTEST 1..11 / FEST 1..11 preview any greeting
 *  immediately.
 *
 *  Serial monitor: 9600 baud, "Newline" line ending.  Full command details
 *  are in README.md; the most common commands:
 *    SYNC 2026-12-11 18:45:30  set date + time (alias of SET, used by HA/PC)
 *    SET 2026-12-11 18:45:30   set date + time
 *    SET 18:45:30              set time only (date unchanged)
 *    SET 18:45                 set time, seconds = 0
 *    +M / -M / +H / -H / +S / -S  add / subtract one minute, hour or second
 *    ON 30                     keep the screen on for 30 seconds
 *    ON / ON ALWAYS            keep the screen on until OFF
 *    OFF                       cancel ON hold and return to schedule/PIR
 *    PIR 0 / PIR 1             disable / enable PIR (disabled = purple LED)
 *    DIM 0.1..10.0             brightness (default 4.5; 0.5 is half of 1)
 *    HOL 0/1/2                 auto / force holiday / force workday
 *    HOLR 0/1/2                HA/ESP daily holiday hint (date-scoped)
 *    WTHR 0..8                 weather icon (0 none, 1 sun .. 8 wind)
 *    WIND -100..100            snow wind in km/h (negative = left)
 *    FEST 1..11 / FESTTEST 1..11  force today's greeting / demo mode
 *    FEST 0 / FEST OFF / FEST AUTO / FESTTEST OFF  greeting overrides
 *    STAT                      machine-readable status for the ESP bridge
 *    R                         re-detect / re-read the RTC
 *    ?                         status
 *    H                         help
 *
 *  If a DS3231 is connected it is detected automatically and becomes the time
 *  source. Without an RTC the clock runs from the Mega's millis() and starts at
 *  the compile time + 20 s; use SET to correct it. The Mega crystal
 *  is not a timekeeping crystal, so expect a few minutes of drift per day.
 *
 *  The panel driver is self-contained; no external library is required.
 * ============================================================================
 */

#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include "festival_font.h"
#include "festival_data.h"

/* ----------------------------- panel driver -------------------------------
 * Self-contained HUB75 driver for a 64x32 / 1:16 scan panel.  There is no
 * Adafruit_GFX / RGBmatrixPanel library dependency: the sketch only uses the
 * AVR registers and the Arduino core.  Data wiring is the Waveshare/Adafruit
 * Mega mapping:
 *   R1 D24(PA2) G1 D25(PA3) B1 D26(PA4)
 *   R2 D27(PA5) G2 D28(PA6) B2 D29(PA7)
 *   A A0 B A1 C A2 D A3, CLK D11(PB5), LAT D10(PB4), OE D9(PH6)
 *
 * The framebuffer is 4 bytes per pixel-column: 3 bytes holding bit planes
 * 1..3 and a separate byte holding bit plane 0.  Upper-half data is in bits
 * 2..4, lower-half data in bits 5..7, so every plane is already formatted for
 * PORTA and refresh() copies whole bytes with no per-pixel unpacking.
 * Total RAM: 64 x 16 x 4 = 4096 bytes.
 */
#define PANEL_W 64
#define PANEL_H 32

class Panel {
public:
  void begin() {
    DDRA |= 0xFC;              // D24..D29 data outputs
    PORTA &= 0x03;
    DDRB |= 0x30;              // D10 latch, D11 clock
    PORTB &= ~0x30;
    DDRH |= 0x40;              // D9 /OE
    PORTH |= 0x40;             // OE high = display off
    DDRF |= 0x0F;              // A0..A3
    PORTF &= 0xF0;
    clear();
  }

  void on()  { PORTH &= ~0x40; }
  void off() { PORTH |= 0x40; }

  static uint16_t Color444(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0x0F) << 8) | ((g & 0x0F) << 4) | (b & 0x0F));
  }

  void clear() {
    memset(fb, 0, sizeof(fb));
    memset(fb0, 0, sizeof(fb0));
  }

  void drawPixel(int16_t x, int16_t y, uint16_t c) {
    if ((uint16_t)x >= PANEL_W || (uint16_t)y >= PANEL_H) return;

    uint8_t r = (uint8_t)(c >> 8) & 0x0F;
    uint8_t g = (uint8_t)(c >> 4) & 0x0F;
    uint8_t b = (uint8_t)c & 0x0F;

    uint8_t row = (uint8_t)y & 15;
    uint8_t *p0 = &fb[(uint16_t)row * (PANEL_W * 3) + (uint16_t)x];
    uint8_t *p1 = p0 + PANEL_W;
    uint8_t *p2 = p1 + PANEL_W;
    uint8_t *q0 = &fb0[(uint16_t)row * PANEL_W + (uint16_t)x];

    if (y < 16) {
      // Upper half: plane 1..3 data lives in bits 2..4.
      *p0 = (uint8_t)((*p0 & 0xE3) |
             ((((r >> 1) & 1) << 2) | (((g >> 1) & 1) << 3) | (((b >> 1) & 1) << 4)));
      *p1 = (uint8_t)((*p1 & 0xE3) |
             ((((r >> 2) & 1) << 2) | (((g >> 2) & 1) << 3) | (((b >> 2) & 1) << 4)));
      *p2 = (uint8_t)((*p2 & 0xE3) |
             ((((r >> 3) & 1) << 2) | (((g >> 3) & 1) << 3) | (((b >> 3) & 1) << 4)));
      *q0 = (uint8_t)((*q0 & 0xE3) |
             (((r & 1) << 2) | ((g & 1) << 3) | ((b & 1) << 4)));
    } else {
      // Lower half: plane 1..3 data lives in bits 5..7.
      *p0 = (uint8_t)((*p0 & 0x1F) |
             ((((r >> 1) & 1) << 5) | (((g >> 1) & 1) << 6) | (((b >> 1) & 1) << 7)));
      *p1 = (uint8_t)((*p1 & 0x1F) |
             ((((r >> 2) & 1) << 5) | (((g >> 2) & 1) << 6) | (((b >> 2) & 1) << 7)));
      *p2 = (uint8_t)((*p2 & 0x1F) |
             ((((r >> 3) & 1) << 5) | (((g >> 3) & 1) << 6) | (((b >> 3) & 1) << 7)));
      *q0 = (uint8_t)((*q0 & 0x1F) |
             (((r & 1) << 5) | ((g & 1) << 6) | ((b & 1) << 7)));
    }
  }

  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) {
    int16_t x0 = x < 0 ? 0 : x;
    int16_t y0 = y < 0 ? 0 : y;
    int16_t x1 = x + w; if (x1 > PANEL_W) x1 = PANEL_W;
    int16_t y1 = y + h; if (y1 > PANEL_H) y1 = PANEL_H;
    for (int16_t yy = y0; yy < y1; yy++)
      for (int16_t xx = x0; xx < x1; xx++)
        drawPixel(xx, yy, c);
  }

  void fillScreen(uint16_t c) {
    if (c == 0) {
      clear();
    } else {
      for (uint8_t y = 0; y < PANEL_H; y++)
        for (uint8_t x = 0; x < PANEL_W; x++)
          drawPixel(x, y, c);
    }
  }

  /* Read back one pixel from the foreground framebuffer.  The festival snow
   * layer uses this to draw only into empty (black) pixels, so the clock,
   * greeting text and animations always stay in front of the snow. */
  uint16_t getPixel(int16_t x, int16_t y) const {
    if ((uint16_t)x >= PANEL_W || (uint16_t)y >= PANEL_H) return 0;
    uint8_t row = (uint8_t)y & 15;
    const uint8_t *p0 = &fb[(uint16_t)row * (PANEL_W * 3) + (uint16_t)x];
    const uint8_t *p1 = p0 + PANEL_W;
    const uint8_t *p2 = p1 + PANEL_W;
    const uint8_t *q0 = &fb0[(uint16_t)row * PANEL_W + (uint16_t)x];
    uint8_t shift = (y < 16) ? 2 : 5;
    uint8_t r = (uint8_t)((*q0 >> shift) & 1)
              | (uint8_t)(((*p0 >> shift) & 1) << 1)
              | (uint8_t)(((*p1 >> shift) & 1) << 2)
              | (uint8_t)(((*p2 >> shift) & 1) << 3);
    uint8_t g = (uint8_t)((*q0 >> (shift + 1)) & 1)
              | (uint8_t)(((*p0 >> (shift + 1)) & 1) << 1)
              | (uint8_t)(((*p1 >> (shift + 1)) & 1) << 2)
              | (uint8_t)(((*p2 >> (shift + 1)) & 1) << 3);
    uint8_t b = (uint8_t)((*q0 >> (shift + 2)) & 1)
              | (uint8_t)(((*p0 >> (shift + 2)) & 1) << 1)
              | (uint8_t)(((*p1 >> (shift + 2)) & 1) << 2)
              | (uint8_t)(((*p2 >> (shift + 2)) & 1) << 3);
    return (uint16_t)(((uint16_t)r << 8) | ((uint16_t)g << 4) | b);
  }

  /* One full scan.  Each row drives the upper half (y=row) and lower half
   * (y=row+16) at the same time, as required by a 1:16 HUB75 panel. */
  void refresh() {
    // BCM weights: 1 : 2 : 4 : 8.  With the fast byte path one full frame
    // takes only a few milliseconds, so these can be much longer than the
    // original bit-banged version (that is what makes the panel bright).
    static const uint8_t onTime[4] = {10, 20, 40, 80};  // microseconds

    // Blank all four latches before the first scan row.  Without this, the
    // previous frame's bottom row stays latched and ghosts onto physical
    // rows 1 and 17 (the first scan row of the next frame).
    PORTH |= 0x40;                              // OE off
    for (uint8_t p = 0; p < 4; p++) {
      for (uint8_t i = 0; i < PANEL_W; i++) {
        PORTA = 0;
        PORTB |= 0x20;
        PORTB &= (uint8_t)~0x20;
      }
      PORTB |= 0x10;
      PORTB &= (uint8_t)~0x10;
    }

    for (uint8_t row = 0; row < 16; row++) {
      PORTF = (uint8_t)((PORTF & 0xF0) | row);

      uint8_t tick = (uint8_t)(PORTB | 0x20);        // CLK high
      uint8_t tock = (uint8_t)(PORTB & ~0x20);       // CLK low
      const uint8_t *rowbuf = &fb[(uint16_t)row * (PANEL_W * 3)];
      const uint8_t *row0  = &fb0[(uint16_t)row * PANEL_W];

      for (uint8_t p = 0; p < 4; p++) {
        PORTH |= 0x40;                              // OE off while shifting

        const uint8_t *s = (p == 0) ? row0
                                    : rowbuf + (uint16_t)(p - 1) * PANEL_W;
        uint8_t n = PANEL_W;
        // Tight byte pusher: 7 cycles per pixel instead of ~20 from the
        // C loop.  Every plane is already in PORTA bit positions.
        asm volatile(
            "1: ld  __tmp_reg__, %a[ptr]+ \n\t"
            "out %[data], __tmp_reg__   \n\t"
            "out %[clk],  %[tick]       \n\t"
            "out %[clk],  %[tock]       \n\t"
            "dec %[cnt]                 \n\t"
            "brne 1b                    \n\t"
            : [ptr] "+e" (s), [cnt] "+r" (n)
            : [data] "I" (_SFR_IO_ADDR(PORTA)),
              [clk]  "I" (_SFR_IO_ADDR(PORTB)),
              [tick] "r" (tick), [tock] "r" (tock)
            : "r0");

        PORTB |= 0x10;                              // LAT pulse
        PORTB &= ~0x10;
        PORTH &= ~0x40;                             // OE on
        delayMicroseconds(onTime[p]);
        PORTH |= 0x40;                              // OE off
      }
    }
  }

  /* Keep the panel refreshed while a blocking demo/test delay runs. */
  void refreshFor(uint16_t ms) {
    uint32_t start = millis();
    while ((uint32_t)(millis() - start) < ms) refresh();
  }

private:
  uint8_t fb[PANEL_W * 16 * 3];   // bit planes 1..3
  uint8_t fb0[PANEL_W * 16];      // bit plane 0
};

Panel matrix;


/* ------------------------------ settings --------------------------------- */
#define RTC_ADDR        0x68
#define SERIAL_BAUD     9600

/* Software clock trim, in parts per million. Positive = clock runs fast,
 * so each displayed second is stretched. 1 ppm ~= 0.0864 s/day.
 * Ignored when a DS3231 is present. */
const int16_t DRIFT_PPM = 0;

/* Fallback clock starts at the compile time plus this many seconds, so the
 * displayed time is closer to real time immediately after an upload. */
#define BUILD_TIME_OFFSET_SEC 20

/* Automatic dimming between 23:00 and 06:00. 0 disables it.
 * Set to 0 so the requested default brightness (4.5) is always used. */
#define NIGHT_DIM 0

/* PIR motion sensor and wake-up button.  Both are active-high/active-low
 * inputs on spare digital pins; the panel uses none of these. */
#define PIR_PIN       2
#define BUTTON_PIN    3
#define LED13_PIN     13        /* Mega onboard yellow "L" LED */
#define WAKE_MS       30000UL   /* PIR/button keeps the screen on for 30 s */

/* Seven status pixels in the rightmost column, top to bottom:
 *   y=0 ESP, y=1 PIR, y=2 button, y=3 RTC, y=4 weather query,
 *   y=5 ESP/HA bridge command seen (off within the last 40 min),
 *   y=6 always-on schedule indicator (yellow while active).
 * Set ESP_PROBE to 0 if Serial1 is used by something else or if you do not
 * want the 300 ms AT probe at boot. */
#define ESP_PROBE     1
#define ESP_BAUD      115200
#define STATUS_X      63
#define STATUS_Y      0
#define STATUS_COUNT  7
#define BRIDGE_TIMEOUT_MS (40UL * 60UL * 1000UL)

/* Top row, left to right:
 *   x=0..27  : countdown / YY. / temperature + weather icon
 *   x=28..50 : MM.DD (23 px; the dot sits in a 3 px slot)
 *   x=52..62 : weekday marker (two full 5x7 letters)
 *   x=63     : seven vertical status pixels (y=0..6)
 * The one-pixel gap at x=51 separates the date and weekday blocks. */
#define DATE_X        28
#define DATE_W        23
#define MODE_X        52
#define MODE_AREA_W   11
#define LEFT_AREA_W   28
#define WEATHER_X     18
#define WEATHER_W     9

/* The left 28 px rotates between the two-digit year and temperature+weather
 * every 5 s when no countdown is visible. */
#define INFO_ROTATE_MS 5000
#define TEMP_X         0    /* temperature is left-aligned */

/* While the screen-off countdown is above 15 s, the left 28 px area alternates
 * 4 s countdown / 2 s temperature+weather.  At <=15 s the countdown is never
 * hidden. */
#define COUNTDOWN_TEMP_PERIOD_MS 6000UL
#define COUNTDOWN_TEMP_ON_MS     4000UL

/* --------------------------- festival greeting ----------------------------
 * festival_data.h holds the built-in festival-day table (FESTIVALS[]), the
 * official holiday spans (HOLIDAY_SPANS[]) and make-up workdays.  The two
 * window values below extend the festival-day lookup around each FESTIVALS[]
 * entry; keep both 0 for "festival day only" (holiday spans are separate).
 * Birthday entries (phrase 9..11, currently 1/1, 1/2, 1/3) are exact-date
 * matches and take priority over other festivals and holiday spans.
 */
#define FESTIVAL_WINDOW_BEFORE_DAYS 0
#define FESTIVAL_WINDOW_AFTER_DAYS  0

/* 10 s clock + greeting.  元旦/春节 use a 4.5 s firework display followed
 * by two text pages; 圣诞 uses a 4 s tree animation; birthdays (9..11) use a
 * 4 s cake animation; other festivals use a 1.5 s icon animation.  Every
 * greeting then alternates two four-character pages. */
#define FESTIVAL_CYCLE_MS  15000UL
#define FESTIVAL_FIRE_CYCLE_MS 17500UL
#define FESTIVAL_XMAS_CYCLE_MS 18000UL
#define FESTIVAL_BIRTHDAY_CYCLE_MS 18000UL
#define FESTIVAL_CLOCK_MS  10000UL
#define FESTIVAL_FIRE_MS   4500UL
#define FESTIVAL_PRE_MS    1500UL
#define FESTIVAL_XMAS_PRE_MS 4000UL
#define FESTIVAL_BIRTHDAY_PRE_MS 4000UL
#define FESTIVAL_FIREWORKS 1

/* Daily "always on" windows.  Outside these windows the panel is off until
 * the PIR or the button wakes it for WAKE_MS. */
struct ScheduleWindow {
  uint8_t onHour, onMinute, offHour, offMinute;
};

/* Monday-Friday */
static const ScheduleWindow WORK_WINDOWS[] = {
  { 6, 40,  7, 50},
  {20, 20, 22, 30}
};

/* Weekend / official holiday (and manual holiday override) */
static const ScheduleWindow HOLIDAY_WINDOWS[] = {
  { 7, 30,  9,  0},
  {10, 30, 12, 20},
  {17, 30, 19, 20},
  {20, 30, 22, 30}
};

/* ------------------------------- state ----------------------------------- */
struct DateTime {
  uint16_t year;
  uint8_t  month;
  uint8_t  day;
  uint8_t  hour;
  uint8_t  minute;
  uint8_t  second;
};

DateTime now;
uint32_t lastTickUs;
bool     rtcFound = false;
bool     rtcPowerLost = false;       /* OSF seen and not yet cleared by SET/SYNC */
/* Brightness is stored in tenths: 10 = 1.0, 45 = 4.5, 5 = 0.5, 100 = 10.0. */
uint8_t  brightness = 45;

/* Screen power / wake state. */
bool     screenOn = false;
/* 0 = automatic (Mon-Fri workday, Sat/Sun holiday), 1 = force holiday,
 * 2 = force workday.  Used for Chinese holidays / make-up workdays. */
uint8_t  scheduleOverride = 0;
/* Remote holiday hint from Home Assistant/ESP: same 1/2 values, date-scoped
 * so a missed midnight update cannot keep yesterday's holiday forever.
 * Manual HOL 1/HOL 2 always wins over this. */
uint8_t  remoteScheduleOverride = 0;
uint16_t remoteScheduleYear = 0;
uint8_t  remoteScheduleMonth = 0, remoteScheduleDay = 0;
uint32_t lastPresence = 0;
uint32_t lastButton = 0;
uint32_t serialWakeUntil = 0;   /* ON n command: keep screen on until this millis() */
bool     presenceSeen = false;
bool     buttonSeen = false;
bool     espFound = false;
bool     pirEnabled = true;     /* PIR 0 disables motion wake; persisted in EEPROM */
bool     alwaysOn = false;      /* ON / ON ALWAYS keeps the panel on until OFF */
uint32_t rtcActiveUntil = 0;   /* brief yellow pulse after a time write */
uint32_t espActiveUntil = 0;   /* brief yellow pulse during ESP probing */
uint32_t espBridgeLastMs = 0;  /* last command line received from Serial1 */

/* Weather is pushed from ESP/HA with "WTHR <1..8>" over Serial1 (or USB for
 * testing). 0 means no data: the top-row weather slot shows "-" and the
 * weather status pixel is red. */
uint8_t  weatherCode = 0;          /* 0 none, 1 sun .. 8 wind */
uint32_t weatherActiveUntil = 0;   /* brief yellow pulse after an update */

/* Wind speed pushed by HA with "WIND <km/h>" (negative means the snow leans
 * left, positive leans right).  The renderer maps 40 km/h to one horizontal
 * pixel per one vertical step; 0 gives straight vertical snow. */
int16_t windSpeedKmh = 0;

/* Festival display state.  FEST <n> forces a greeting for TODAY only; FEST 0
 * suppresses today's greeting; FEST AUTO removes both overrides.  These are
 * deliberately RAM-only: a power cycle falls back to the offline table. */
uint8_t  festivalForce = 0;             /* 0 = none, 1..11 = phrase id */
uint16_t festivalForceYear = 0;
uint8_t  festivalForceMonth = 0, festivalForceDay = 0;
bool     festivalSuppressed = false;
uint16_t festivalSuppressYear = 0;
uint8_t  festivalSuppressMonth = 0, festivalSuppressDay = 0;

/* FESTTEST <n> is a temporary demo mode: force that greeting and the holiday
 * schedule for today.  It is date-scoped and cleared by FESTTEST OFF. */
bool     festivalTestHoliday = false;
uint16_t festivalTestYear = 0;
uint8_t  festivalTestMonth = 0, festivalTestDay = 0;

uint8_t  festivalShownId = 0;           /* phrase id currently on screen */
uint8_t  festivalShownPhase = 0;        /* 0 clock, 1 fireworks, 2 text */
uint8_t  festivalShownPage = 0;         /* greeting page 0/1 */
uint32_t festivalCycleStart = 0;
uint32_t festivalShownCycle = 0xFFFFFFFFUL;
uint32_t festivalFireStart = 0;
uint16_t festivalFireStep = 0;
uint8_t  birthdayCakeStyle = 0;         /* 0=A classic, 1=B tiered, 2=D rainbow */
uint8_t  birthdayWishIndex = 0;         /* 0..2 into FESTIVAL_BIRTHDAY_WISHES */

/* PIR enable flag survives a power cycle.  Address 0/1 are otherwise unused. */
#define EEPROM_PIR_ADDR   0
#define EEPROM_PIR_MAGIC  0x5A

void loadPirSetting() {
  if (EEPROM.read(EEPROM_PIR_ADDR) == EEPROM_PIR_MAGIC)
    pirEnabled = (EEPROM.read(EEPROM_PIR_ADDR + 1) != 0);
}

void savePirSetting() {
  EEPROM.update(EEPROM_PIR_ADDR, EEPROM_PIR_MAGIC);
  EEPROM.update(EEPROM_PIR_ADDR + 1, pirEnabled ? 1 : 0);
}

/* OSF (RTC lost power) is latched in EEPROM because rtcInit() clears the
 * hardware flag after writing the build time.  It stays purple until a
 * successful SET/SYNC proves that the user has corrected the time. */
#define EEPROM_RTC_ADDR   2
#define EEPROM_RTC_MAGIC  0xA5

void loadRtcPowerFlag() {
  if (EEPROM.read(EEPROM_RTC_ADDR) == EEPROM_RTC_MAGIC)
    rtcPowerLost = (EEPROM.read(EEPROM_RTC_ADDR + 1) != 0);
}

void saveRtcPowerFlag(bool lost) {
  rtcPowerLost = lost;
  EEPROM.update(EEPROM_RTC_ADDR, EEPROM_RTC_MAGIC);
  EEPROM.update(EEPROM_RTC_ADDR + 1, lost ? 1 : 0);
}

/* Incremental redraw state.  A full fillScreen() every second makes the
 * panel visibly blank; instead only the areas that actually change are
 * cleared and redrawn. */
bool     forceFull = true;
uint8_t  shownDigits[4] = {255, 255, 255, 255};  /* H-tens, H-ones, M-tens, M-ones */
uint8_t  shownMonth = 255, shownDay = 255;
uint8_t  shownLevel = 255;
bool     shownNight = false;
uint16_t shownCountdown = 0xFFFF;   /* 0xFFFF = hidden (> 120 s) */
uint8_t  shownYear = 0xFF;           /* two-digit year shown while countdown is hidden */
int8_t   temperatureC = 0;           /* DS3231 internal sensor, rounded to 1 C */
bool     temperatureValid = false;
uint32_t lastTemperatureMs = 0;
uint8_t  shownSecond = 255;
uint8_t  shownBarW = 0xFF;
bool     barDirty = true;              /* force a full redraw of the bottom bar */
uint8_t  shownStatus[STATUS_COUNT] = {
  255, 255, 255, 255, 255, 255, 255
};
uint8_t  shownModeCode = 255;        /* 0..6 weekday pairs, 7 = manual S */
uint8_t  shownModeColor = 255;       /* 0 yellow, 1 green, 2 orange */

char     cmdLine[48];
uint8_t  cmdLen = 0;
Stream  *commandReply = &Serial;   /* STAT replies go back to the requester */

/* --------------------------- date / time utils --------------------------- */
bool isLeapYear(uint16_t y) {
  return (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0);
}

uint8_t daysInMonth(uint16_t y, uint8_t m) {
  static const uint8_t dim[12] = {31, 28, 31, 30, 31, 30,
                                  31, 31, 30, 31, 30, 31};
  if (m < 1 || m > 12) return 31;
  if (m == 2 && isLeapYear(y)) return 29;
  return dim[m - 1];
}

bool validDateTime(uint16_t y, uint8_t mo, uint8_t d,
                   uint8_t h, uint8_t mi, uint8_t s) {
  return y >= 2000 && y <= 2099 && mo >= 1 && mo <= 12 &&
         d >= 1 && d <= daysInMonth(y, mo) &&
         h < 24 && mi < 60 && s < 60;
}

void addSeconds(int32_t delta) {
  while (delta > 0) {
    now.second++;
    if (now.second >= 60) {
      now.second = 0;
      now.minute++;
      if (now.minute >= 60) {
        now.minute = 0;
        now.hour++;
        if (now.hour >= 24) {
          now.hour = 0;
          now.day++;
          if (now.day > daysInMonth(now.year, now.month)) {
            now.day = 1;
            now.month++;
            if (now.month > 12) {
              now.month = 1;
              now.year++;
            }
          }
        }
      }
    }
    delta--;
  }

  while (delta < 0) {
    if (now.second == 0) {
      now.second = 59;
      if (now.minute == 0) {
        now.minute = 59;
        if (now.hour == 0) {
          now.hour = 23;
          if (now.day == 1) {
            if (now.month == 1) {
              now.month = 12;
              now.year--;
            } else {
              now.month--;
            }
            now.day = daysInMonth(now.year, now.month);
          } else {
            now.day--;
          }
        } else {
          now.hour--;
        }
      } else {
        now.minute--;
      }
    } else {
      now.second--;
    }
    delta++;
  }
}

/* 0 = Sunday ... 6 = Saturday */
uint8_t dayOfWeek(uint16_t y, uint8_t m, uint8_t d) {
  static const uint8_t t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  if (m < 3) y--;
  return (uint8_t)((y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7);
}

/* ----------------------------- festival lookup --------------------------- */
static int32_t daysSince2000(uint16_t y, uint8_t m, uint8_t d) {
  int32_t n = 0;
  for (uint16_t yy = 2000; yy < y; yy++) n += isLeapYear(yy) ? 366 : 365;
  for (uint8_t mm = 1; mm < m; mm++) n += daysInMonth(y, mm);
  return n + d - 1;
}

/* Return the phrase id (1..11; 7 = test page, 9..11 = birthday) for a date,
 * including the optional festival-day window, or 0 when the date is not a
 * festival. */
static uint8_t festivalTablePhrase(uint16_t y, uint8_t m, uint8_t d) {
  int32_t today = daysSince2000(y, m, d);
  for (uint16_t i = 0; i < FESTIVAL_TABLE_COUNT; i++) {
    uint16_t fy = pgm_read_word(&FESTIVALS[i].year);
    uint8_t  fm = pgm_read_byte(&FESTIVALS[i].month);
    uint8_t  fd = pgm_read_byte(&FESTIVALS[i].day);
    uint8_t  id = pgm_read_byte(&FESTIVALS[i].phrase);
    int32_t diff = today - daysSince2000(fy, fm, fd);
    if (diff >= -(int32_t)FESTIVAL_WINDOW_BEFORE_DAYS &&
        diff <=  (int32_t)FESTIVAL_WINDOW_AFTER_DAYS)
      return id;
  }
  return 0;
}

/* Birthday greetings (phrase 9..11) are matched by exact date and take
 * priority over the statutory festival/holiday-span tables below.  This lets
 * a birthday overlap New Year (1/1..1/3) and still show the birthday greeting. */
static uint8_t birthdayTablePhrase(uint16_t y, uint8_t m, uint8_t d) {
  for (uint16_t i = 0; i < FESTIVAL_TABLE_COUNT; i++) {
    uint8_t  id = pgm_read_byte(&FESTIVALS[i].phrase);
    if (id < 9 || id > 11) continue;
    uint16_t fy = pgm_read_word(&FESTIVALS[i].year);
    uint8_t  fm = pgm_read_byte(&FESTIVALS[i].month);
    uint8_t  fd = pgm_read_byte(&FESTIVALS[i].day);
    if (fy == y && fm == m && fd == d) return id;
  }
  return 0;
}

/* A weekend day that the State Council designates as a workday (调休上班). */
static bool isWorkdayException(uint16_t y, uint8_t m, uint8_t d) {
  for (uint16_t i = 0; i < WORKDAY_EXCEPTION_COUNT; i++) {
    uint16_t ey = pgm_read_word(&WORKDAY_EXCEPTIONS[i].year);
    uint8_t  em = pgm_read_byte(&WORKDAY_EXCEPTIONS[i].month);
    uint8_t  ed = pgm_read_byte(&WORKDAY_EXCEPTIONS[i].day);
    if (ey == y && em == m && ed == d) return true;
  }
  return false;
}

/* Phrase for a full official holiday span.  Returns 0xFF when the date is not
 * inside a span, 0 when it is a span without a greeting (e.g. Qingming), or
 * the stored phrase id (1..8 in the built-in table) for the greeting shown
 * on every day of that holiday. */
static uint8_t holidaySpanPhrase(uint16_t y, uint8_t m, uint8_t d) {
  int32_t today = daysSince2000(y, m, d);
  for (uint16_t i = 0; i < HOLIDAY_SPAN_COUNT; i++) {
    uint16_t sy = pgm_read_word(&HOLIDAY_SPANS[i].startYear);
    uint8_t  sm = pgm_read_byte(&HOLIDAY_SPANS[i].startMonth);
    uint8_t  sd = pgm_read_byte(&HOLIDAY_SPANS[i].startDay);
    uint16_t ey = pgm_read_word(&HOLIDAY_SPANS[i].endYear);
    uint8_t  em = pgm_read_byte(&HOLIDAY_SPANS[i].endMonth);
    uint8_t  ed = pgm_read_byte(&HOLIDAY_SPANS[i].endDay);
    int32_t start = daysSince2000(sy, sm, sd);
    int32_t end   = daysSince2000(ey, em, ed);
    if (today >= start && today <= end)
      return pgm_read_byte(&HOLIDAY_SPANS[i].phrase);
  }
  return 0xFF;
}

static bool sameDate(uint16_t y, uint8_t m, uint8_t d) {
  return now.year == y && now.month == m && now.day == d;
}

/* The date lookup below walks the PROGMEM tables and calls daysSince2000().
 * That is cheap once per date, but far too slow to run on every render():
 * render() is called from loop(), and the panel is refreshed by a software
 * scan after it.  A slow lookup starves the scan and the whole panel visibly
 * flickers.  Cache the result for the current date. */
static uint16_t holidayCacheYear = 0;
static uint8_t  holidayCacheMonth = 0;
static uint8_t  holidayCacheDay = 0;
static bool     holidayCacheValid = false;
static bool     holidayCacheWorkday = false;
static uint8_t  holidayCacheSpan = 0xFF;
static uint8_t  holidayCacheFallback = 0;

static void updateHolidayCache() {
  if (holidayCacheValid &&
      holidayCacheYear == now.year &&
      holidayCacheMonth == now.month &&
      holidayCacheDay == now.day)
    return;

  holidayCacheYear = now.year;
  holidayCacheMonth = now.month;
  holidayCacheDay = now.day;
  holidayCacheWorkday = isWorkdayException(now.year, now.month, now.day);
  holidayCacheSpan = holidaySpanPhrase(now.year, now.month, now.day);
  holidayCacheFallback = festivalTablePhrase(now.year, now.month, now.day);
  holidayCacheValid = true;
}

/* Today's automatic greeting priority:
 *   FEST suppression > FEST force > birthday (exact date, 9..11) >
 *   调休上班日 (0) > official holiday span > festival-day table.
 * Forced/suppressed values are only valid for the date on which they were
 * set; at midnight the normal table becomes active again automatically. */
static uint8_t activeFestivalPhrase() {
  if (festivalSuppressed && sameDate(festivalSuppressYear,
                                     festivalSuppressMonth, festivalSuppressDay))
    return 0;
  if (festivalForce && sameDate(festivalForceYear,
                               festivalForceMonth, festivalForceDay))
    return festivalForce;
  updateHolidayCache();
  uint8_t bday = birthdayTablePhrase(now.year, now.month, now.day);
  if (bday) return bday;
  if (holidayCacheWorkday) return 0;
  if (holidayCacheSpan != 0xFF) return holidayCacheSpan;
  return holidayCacheFallback;
}

static uint32_t festivalCycleMs(uint8_t id) {
  if (id == 1 || id == 2) return FESTIVAL_FIRE_CYCLE_MS;
  if (id == 8) return FESTIVAL_XMAS_CYCLE_MS;
  if (id >= 9 && id <= 11) return FESTIVAL_BIRTHDAY_CYCLE_MS;
  return FESTIVAL_CYCLE_MS;
}

static uint32_t festivalPreMs(uint8_t id) {
  if (id == 8) return FESTIVAL_XMAS_PRE_MS;
  if (id >= 9 && id <= 11) return FESTIVAL_BIRTHDAY_PRE_MS;
  return FESTIVAL_PRE_MS;
}

/* 0 = clock portion, 1 = firework burst, 2 = greeting text,
 * 3 = short pre-text icon animation for non-fireworks festivals. */
static uint8_t festivalPhase(uint8_t id) {
  if (!id) return 0;
  uint32_t c = (millis() - festivalCycleStart) % festivalCycleMs(id);
  if (c < FESTIVAL_CLOCK_MS) return 0;
#if FESTIVAL_FIREWORKS
  if ((id == 1 || id == 2) && c < FESTIVAL_CLOCK_MS + FESTIVAL_FIRE_MS)
    return 1;
#endif
  if (id >= 3 && c < FESTIVAL_CLOCK_MS + festivalPreMs(id))
    return 3;
  return 2;
}

/* Every festival alternates two four-character pages.  IDs 1/2 have their
 * firework show first; 3..8 use a pre-text icon (Christmas has a longer tree
 * animation); 9..11 (birthdays) use the cake animation with a random wish on
 * page 2. */
static uint8_t festivalGreetingPage(uint8_t id, uint32_t c) {
  uint32_t start = (id < 3) ? FESTIVAL_CLOCK_MS + FESTIVAL_FIRE_MS
                            : FESTIVAL_CLOCK_MS + festivalPreMs(id);
  if (c < start) return 0;
  uint32_t pageMs = (festivalCycleMs(id) - start) / 2;
  return (uint32_t)(c - start) >= pageMs ? 1 : 0;
}

/* ----------------------------- on/off schedule --------------------------- */
bool inWindow(const ScheduleWindow &w) {
  uint16_t t = (uint16_t)now.hour * 60 + now.minute;
  uint16_t a = (uint16_t)w.onHour * 60 + w.onMinute;
  uint16_t b = (uint16_t)w.offHour * 60 + w.offMinute;
  if (a <= b) return t >= a && t < b;
  return t >= a || t < b;          /* window crosses midnight */
}

/* Effective schedule override: 0 automatic, 1 holiday, 2 workday.
 * Priority: FESTTEST > manual HOL > HA/ESP HOLR (date-scoped) > automatic. */
static uint8_t effectiveScheduleOverride() {
  if (festivalTestHoliday && sameDate(festivalTestYear,
                                     festivalTestMonth, festivalTestDay))
    return 1;                                           /* FESTTEST */
  if (scheduleOverride != 0) return scheduleOverride;   /* manual wins */
  if (remoteScheduleOverride != 0 &&
      remoteScheduleYear == now.year &&
      remoteScheduleMonth == now.month &&
      remoteScheduleDay == now.day)
    return remoteScheduleOverride;
  return 0;
}

static bool useHolidaySchedule() {
  uint8_t ov = effectiveScheduleOverride();
  if (ov == 1) return true;    /* holiday */
  if (ov == 2) return false;   /* workday */
  updateHolidayCache();
  if (holidayCacheWorkday) return false;
  if (holidayCacheSpan != 0xFF) return true;
  uint8_t dow = dayOfWeek(now.year, now.month, now.day);
  return dow == 0 || dow == 6; /* automatic */
}

/* Workday/holiday window table for the current date. */
static const ScheduleWindow *activeWindows(uint8_t &count) {
  bool holiday = useHolidaySchedule();

  if (holiday) {
    count = (uint8_t)(sizeof(HOLIDAY_WINDOWS) / sizeof(HOLIDAY_WINDOWS[0]));
    return HOLIDAY_WINDOWS;
  }
  count = (uint8_t)(sizeof(WORK_WINDOWS) / sizeof(WORK_WINDOWS[0]));
  return WORK_WINDOWS;
}

bool scheduledOn() {
  uint8_t n;
  const ScheduleWindow *w = activeWindows(n);
  for (uint8_t i = 0; i < n; i++)
    if (inWindow(w[i])) return true;
  return false;
}

/* Seconds until the current schedule window closes.  Only meaningful while
 * scheduledOn() is true; handles a window that crosses midnight. */
uint32_t scheduleSecondsUntilOff() {
  uint8_t n;
  const ScheduleWindow *w = activeWindows(n);
  uint32_t nowSec = (uint32_t)now.hour * 3600UL +
                    (uint32_t)now.minute * 60UL + now.second;

  for (uint8_t i = 0; i < n; i++) {
    if (inWindow(w[i])) {
      uint32_t offSec = (uint32_t)w[i].offHour * 3600UL +
                        (uint32_t)w[i].offMinute * 60UL;
      if (offSec > nowSec) return offSec - nowSec;
      return 86400UL - nowSec + offSec;
    }
  }
  return 0;
}

/* Milliseconds left on the PIR/button wake timer. */
uint32_t wakeRemainingMs() {
  uint32_t rem = 0;
  if (pirEnabled && presenceSeen) {
    uint32_t elapsed = millis() - lastPresence;
    if (elapsed < WAKE_MS) rem = WAKE_MS - elapsed;
  }
  if (buttonSeen) {
    uint32_t elapsed = millis() - lastButton;
    if (elapsed < WAKE_MS && WAKE_MS - elapsed > rem)
      rem = WAKE_MS - elapsed;
  }
  return rem;
}

/* Milliseconds left on the serial "ON n" timer.  Uses signed subtraction so
 * it also behaves correctly when millis() wraps around. */
uint32_t serialWakeRemainingMs() {
  int32_t rem = (int32_t)(serialWakeUntil - millis());
  return rem > 0 ? (uint32_t)rem : 0;
}

/* Whole seconds until the panel actually goes dark.  A serial "ON n" is a
 * deliberate temporary override: it gets its own n-second countdown even
 * when the schedule is currently on, so the countdown/year/temperature
 * priority can be tested.  PIR/button wakes only extend the schedule. */
uint32_t screenOffSeconds() {
  if (alwaysOn) return 86400UL;   /* no scheduled off; countdown shows the year */
  uint32_t serial = serialWakeRemainingMs();
  if (serial) return (serial + 999UL) / 1000UL;
  uint32_t ms = 0;
  if (scheduledOn()) ms = scheduleSecondsUntilOff() * 1000UL;
  uint32_t wake = wakeRemainingMs();
  if (wake > ms) ms = wake;
  return (ms + 999UL) / 1000UL;   /* round up, never show 0 while still on */
}

/* Active-low button on BUTTON_PIN, 25 ms debounce. Returns true once per press. */
bool buttonPressed() {
  static bool raw = false, stable = false;
  static uint32_t changed = 0;

  bool r = (digitalRead(BUTTON_PIN) == LOW);
  if (r != raw) {
    raw = r;
    changed = millis();
  }
  if ((uint32_t)(millis() - changed) > 25 && raw != stable) {
    stable = raw;
    if (stable) return true;
  }
  return false;
}


/* Time the sketch was compiled — used for the first power-up. */
DateTime buildTime() {
  DateTime t;
  t.year = 2026; t.month = 1; t.day = 1;
  t.hour = 0; t.minute = 0; t.second = 0;

  char mon[4] = {0};
  int  d = 1, y = 2026, hh = 0, mm = 0, ss = 0;

  if (sscanf(__DATE__, "%3s %d %d", mon, &d, &y) == 3) {
    static const char *names = "JanFebMarAprMayJunJulAugSepOctNovDec";
    const char *p = strstr(names, mon);
    if (p) {
      uint8_t mo = (uint8_t)((p - names) / 3 + 1);
      if (validDateTime((uint16_t)y, mo, (uint8_t)d, 0, 0, 0)) {
        t.year = (uint16_t)y;
        t.month = mo;
        t.day = (uint8_t)d;
      }
    }
  }
  if (sscanf(__TIME__, "%d:%d:%d", &hh, &mm, &ss) == 3) {
    if (hh >= 0 && hh < 24 && mm >= 0 && mm < 60 && ss >= 0 && ss < 60) {
      t.hour = (uint8_t)hh;
      t.minute = (uint8_t)mm;
      t.second = (uint8_t)ss;
    }
  }
  return t;
}

/* --------------------------------- RTC ----------------------------------- */
uint8_t decToBcd(uint8_t v) {
  return (uint8_t)(((v / 10) << 4) | (v % 10));
}

uint8_t bcdToDec(uint8_t v) {
  return (uint8_t)(((v >> 4) * 10) + (v & 0x0F));
}

bool rtcReadRegs(uint8_t reg, uint8_t *buf, uint8_t count) {
  Wire.beginTransmission(RTC_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)RTC_ADDR, count) != count) return false;
  for (uint8_t i = 0; i < count; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

bool rtcWriteRegs(uint8_t reg, const uint8_t *buf, uint8_t count) {
  Wire.beginTransmission(RTC_ADDR);
  Wire.write(reg);
  for (uint8_t i = 0; i < count; i++) Wire.write(buf[i]);
  return Wire.endTransmission() == 0;
}

bool rtcWrite(const DateTime &t) {
  uint8_t b[7];
  b[0] = decToBcd(t.second);
  b[1] = decToBcd(t.minute);
  b[2] = decToBcd(t.hour);              // 24-hour mode
  b[3] = dayOfWeek(t.year, t.month, t.day) + 1;
  b[4] = decToBcd(t.day);
  b[5] = decToBcd(t.month);             // century bit clear (20xx)
  b[6] = decToBcd((uint8_t)(t.year % 100));
  return rtcWriteRegs(0x00, b, 7);
}

bool rtcRead(DateTime &t) {
  uint8_t b[7];
  if (!rtcReadRegs(0x00, b, 7)) return false;

  uint8_t sec  = bcdToDec(b[0] & 0x7F);
  uint8_t min  = bcdToDec(b[1] & 0x7F);
  uint8_t hour;
  if (b[2] & 0x40) {                    // 12-hour mode
    uint8_t h12 = bcdToDec(b[2] & 0x1F);
    bool pm = (b[2] & 0x20) != 0;
    hour = h12 % 12;
    if (pm) hour += 12;
  } else {
    hour = bcdToDec(b[2] & 0x3F);
  }
  uint8_t day   = bcdToDec(b[4] & 0x3F);
  uint8_t month = bcdToDec(b[5] & 0x1F);
  uint16_t year = (uint16_t)(2000 + bcdToDec(b[6]));
  if (b[5] & 0x80) year += 100;

  if (!validDateTime(year, month, day, hour, min, sec)) return false;
  t.year = year; t.month = month; t.day = day;
  t.hour = hour; t.minute = min; t.second = sec;
  return true;
}

/* DS3231 temperature: signed 10-bit value, 0.25 C per LSB (registers 0x11/0x12).
 * Round to the nearest whole degree; the sensor is only about +/-3 C accurate,
 * but it is enough for the colour-coded room-temperature display. */
bool rtcReadTemperatureC(int8_t &out) {
  if (!rtcFound) return false;
  uint8_t b[2];
  if (!rtcReadRegs(0x11, b, 2)) return false;
  int16_t raw = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
  int16_t quarter = raw >> 6;
  int16_t c = (quarter >= 0) ? (quarter + 2) / 4 : (quarter - 2) / 4;
  if (c < -55 || c > 125) return false;
  out = (int8_t)c;
  return true;
}

bool rtcInit() {
  Wire.beginTransmission(RTC_ADDR);
  if (Wire.endTransmission() != 0) return false;

  uint8_t status = 0;
  bool osf = false;
  if (rtcReadRegs(0x0F, &status, 1)) {
    osf = (status & 0x80) != 0;
  }

  if (osf) {
    saveRtcPowerFlag(true);
    Serial.println(F("RTC lost power; writing build time (compile+20s) to DS3231."));
    if (!rtcWrite(now)) return false;
    status &= (uint8_t)~0x80;
    rtcWriteRegs(0x0F, &status, 1);
  }

  DateTime r;
  if (rtcRead(r)) {
    now = r;
    return true;
  }
  return false;
}

/* ------------------------------- display --------------------------------- */
/* 8x8 ordered-dither matrix (Bayer).  A pixel is lit when its threshold is
 * below the fractional part of the requested colour level; averaged over the
 * 8x8 cell this keeps the hue instead of rounding every channel to 0 or 1. */
static const uint8_t bayer8[8][8] = {
  { 0, 32,  8, 40,  2, 34, 10, 42},
  {48, 16, 56, 24, 50, 18, 58, 26},
  {12, 44,  4, 36, 14, 46,  6, 38},
  {60, 28, 52, 20, 62, 30, 54, 22},
  { 3, 35, 11, 43,  1, 33,  9, 41},
  {51, 19, 59, 27, 49, 17, 57, 25},
  {15, 47,  7, 39, 13, 45,  5, 37},
  {63, 31, 55, 23, 61, 29, 53, 21}
};

static uint8_t ditherThreshold(int16_t x, int16_t y) {
  return (uint8_t)(((uint16_t)bayer8[y & 7][x & 7] * 100) / 64);
}

static uint8_t ditherChannel(uint8_t v, uint8_t level, uint8_t threshold) {
  uint16_t scaled = (uint16_t)v * level;   // 0..1500
  uint8_t  q      = (uint8_t)(scaled / 100);
  uint8_t  frac   = (uint8_t)(scaled % 100);
  if (frac > threshold) q++;
  if (q > 15) q = 15;
  return q;
}

static void drawPixelDim(int16_t x, int16_t y,
                         uint8_t r, uint8_t g, uint8_t b, uint8_t level) {
  uint8_t t = ditherThreshold(x, y);
  matrix.drawPixel(x, y,
                   matrix.Color444(ditherChannel(r, level, t),
                                   ditherChannel(g, level, t),
                                   ditherChannel(b, level, t)));
}

static void fillRectDim(int16_t x, int16_t y, int16_t w, int16_t h,
                        uint8_t r, uint8_t g, uint8_t b, uint8_t level) {
  for (int16_t yy = 0; yy < h; yy++)
    for (int16_t xx = 0; xx < w; xx++)
      drawPixelDim(x + xx, y + yy, r, g, b, level);
}

/* ------------------------- festival snow backdrop -------------------------
 * Snow lives in the 64x24 time area, behind every foreground pixel, and is
 * shown only for festival ids 1/2/8 (元旦/春节/圣诞).  The
 * foreground framebuffer is authoritative: snow is only drawn where the
 * current pixel is black, and an old snow pixel is erased only when its
 * exact colour is still present, so a clock digit, greeting or animation is
 * never overwritten.  A one-pixel snowflake uses one fixed-point x coordinate
 * (8 fractional bits) and one byte y; 18 flakes cost about 54 bytes.
 * The horizontal step per row is wind/40 px: 0 km/h = vertical, 40 km/h =
 * 45 degrees, 60 km/h = 56 degrees.  Positive wind leans right, negative
 * left.  Snow disappears at y=31 (the seconds-snake row) and respawns at
 * the top of the time area.
 */
#define SNOW_COUNT       18
#define SNOW_TOP          7
#define SNOW_BOTTOM      30
#define SNOW_TICK_MS    120UL

struct Snowflake {
  int16_t xq;       /* x in 8.8 fixed point */
  uint8_t y;
};

static Snowflake snow[SNOW_COUNT];
static bool     snowWasActive = false;
static uint8_t  snowDrawnLevel = 0;
static uint32_t snowLastTick = 0;

static uint16_t snowPixelColor(int16_t x, int16_t y, uint8_t level) {
  uint8_t t = ditherThreshold(x, y);
  return matrix.Color444(
      ditherChannel(13, level, t),
      ditherChannel(15, level, t),
      ditherChannel(15, level, t));
}

static void snowInit() {
  for (uint8_t i = 0; i < SNOW_COUNT; i++) {
    snow[i].xq = (int16_t)(random(0, PANEL_W) << 8);
    snow[i].y = (uint8_t)random(SNOW_TOP, SNOW_BOTTOM + 1);
  }
  snowLastTick = millis();
}

static void snowErase(uint8_t level) {
  for (uint8_t i = 0; i < SNOW_COUNT; i++) {
    int16_t x = (int16_t)(snow[i].xq >> 8);
    uint8_t y = snow[i].y;
    if (x >= 0 && x < PANEL_W && y >= SNOW_TOP && y <= SNOW_BOTTOM &&
        matrix.getPixel(x, y) == snowPixelColor(x, y, level)) {
      matrix.drawPixel(x, y, 0);
    }
  }
}

static void snowDraw(uint8_t level) {
  for (uint8_t i = 0; i < SNOW_COUNT; i++) {
    int16_t x = (int16_t)(snow[i].xq >> 8);
    uint8_t y = snow[i].y;
    if (x >= 0 && x < PANEL_W && y >= SNOW_TOP && y <= SNOW_BOTTOM &&
        matrix.getPixel(x, y) == 0) {
      matrix.drawPixel(x, y, snowPixelColor(x, y, level));
    }
  }
}

static void snowService(bool active, uint8_t level) {
  if (!active) {
    if (snowWasActive) {
      snowErase(snowDrawnLevel);
      snowWasActive = false;
    }
    return;
  }

  if (!snowWasActive) {
    snowInit();
    snowWasActive = true;
    snowDrawnLevel = level;
  } else if (snowDrawnLevel != level) {
    snowErase(snowDrawnLevel);
    snowDrawnLevel = level;
  }

  uint32_t now = millis();
  if ((uint32_t)(now - snowLastTick) >= SNOW_TICK_MS) {
    snowLastTick = now;
    snowErase(snowDrawnLevel);
    int16_t wind = windSpeedKmh;
    if (wind < -100) wind = -100;
    if (wind > 100) wind = 100;
    int16_t dx = (int16_t)((int32_t)wind * 256 / 40);
    for (uint8_t i = 0; i < SNOW_COUNT; i++) {
      int16_t xq = (int16_t)(snow[i].xq + dx);
      uint8_t y = (uint8_t)(snow[i].y + 1);
      if (y > SNOW_BOTTOM || xq < 0 || xq >= (PANEL_W << 8)) {
        xq = (int16_t)(random(0, PANEL_W) << 8);
        y = SNOW_TOP;
      }
      snow[i].xq = xq;
      snow[i].y = y;
    }
  }
  snowDraw(level);
}

/* 12 x 24 seven-segment digit. Segment bits: A=0x01 B=0x02 C=0x04 D=0x08
 * E=0x10 F=0x20 G=0x40. */
void drawDigit(int16_t x, int16_t y, uint8_t digit,
               uint8_t r, uint8_t g, uint8_t b, uint8_t level) {
  static const uint8_t seg[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66,
    0x6D, 0x7D, 0x07, 0x7F, 0x6F
  };
  if (digit > 9) digit = 0;
  uint8_t m = seg[digit];

  if (m & 0x01) fillRectDim(x + 2, y,      8, 3, r, g, b, level);  // A
  if (m & 0x02) fillRectDim(x + 9, y + 2,  3, 10, r, g, b, level); // B
  if (m & 0x04) fillRectDim(x + 9, y + 12, 3, 10, r, g, b, level); // C
  if (m & 0x08) fillRectDim(x + 2, y + 21, 8, 3, r, g, b, level);  // D
  if (m & 0x10) fillRectDim(x,     y + 12, 3, 10, r, g, b, level); // E
  if (m & 0x20) fillRectDim(x,     y + 2,  3, 10, r, g, b, level); // F
  if (m & 0x40) fillRectDim(x + 2, y + 11, 8, 3, r, g, b, level);  // G
}

/* Small 5x7 font for the date, so the date is dithered too instead of being
 * forced through one quantised colour. */
static const uint8_t font5x7[12][5] = {
  {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0
  {0x00, 0x42, 0x7F, 0x40, 0x00}, // 1
  {0x42, 0x61, 0x51, 0x49, 0x46}, // 2
  {0x21, 0x41, 0x45, 0x4B, 0x31}, // 3
  {0x18, 0x14, 0x12, 0x7F, 0x10}, // 4
  {0x27, 0x45, 0x45, 0x45, 0x39}, // 5
  {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 6
  {0x01, 0x71, 0x09, 0x05, 0x03}, // 7
  {0x36, 0x49, 0x49, 0x49, 0x36}, // 8
  {0x06, 0x49, 0x49, 0x29, 0x1E}, // 9
  {0x00, 0x08, 0x08, 0x08, 0x00}, // -
  {0x3E, 0x41, 0x41, 0x41, 0x22}  // C: open on the right, unlike 0
};

static void drawSmallChar(int16_t x, int16_t y, char c,
                          uint8_t r, uint8_t g, uint8_t b, uint8_t level) {
  uint8_t idx;
  if (c >= '0' && c <= '9') idx = (uint8_t)(c - '0');
  else if (c == '-')        idx = 10;
  else if (c == 'C')        idx = 11;
  else                      return;

  for (uint8_t col = 0; col < 5; col++) {
    uint8_t bits = font5x7[idx][col];
    for (uint8_t row = 0; row < 7; row++) {
      if (bits & (1 << row))
        drawPixelDim(x + col, y + row, r, g, b, level);
    }
  }
}

static void drawDate(int16_t x, int16_t y,
                     uint8_t month, uint8_t day, uint8_t level) {
  char buf[6];
  snprintf(buf, sizeof(buf), "%02u.%02u",
           (unsigned)month, (unsigned)day);

  /* The separator gets a 3-pixel slot: 1 px air, the dot, 1 px air.  MM.DD is
   * 23 px (5 + 5 + 3 + 5 + 5), so the dot no longer touches either digit. */
  int16_t cx = x;
  for (uint8_t i = 0; buf[i]; i++) {
    if (buf[i] == '.') {
      /* Two-pixel-tall separator: a single bottom-row pixel is too easy to
       * lose against the 12x24 digits and the bezel/scan edge. */
      drawPixelDim(cx + 1, y + 5, 0, 7, 9, level);
      drawPixelDim(cx + 1, y + 6, 0, 7, 9, level);
      cx += 3;
    } else {
      drawSmallChar(cx, y, buf[i], 0, 7, 9, level);
      cx += 5;
    }
  }
}

/* Compact 4x7 digits for HH:MM in the 23 px date slot during a festival.
 * It starts at x=29 and ends at x=49; the colon sits at x=39, the same
 * position as the normal date dot, so the date slot stays aligned. */
static const uint8_t time4x7[10][7] PROGMEM = {
  {0x0F, 0x09, 0x09, 0x09, 0x09, 0x09, 0x0F},  /* 0 */
  {0x02, 0x06, 0x02, 0x02, 0x02, 0x02, 0x07},  /* 1 */
  {0x0F, 0x01, 0x01, 0x0F, 0x08, 0x08, 0x0F},  /* 2 */
  {0x0F, 0x01, 0x01, 0x0F, 0x01, 0x01, 0x0F},  /* 3 */
  {0x09, 0x09, 0x09, 0x0F, 0x01, 0x01, 0x01},  /* 4 */
  {0x0F, 0x08, 0x08, 0x0F, 0x01, 0x01, 0x0F},  /* 5 */
  {0x0F, 0x08, 0x08, 0x0F, 0x09, 0x09, 0x0F},  /* 6 */
  {0x0F, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01},  /* 7 */
  {0x0F, 0x09, 0x09, 0x0F, 0x09, 0x09, 0x0F},  /* 8 */
  {0x0F, 0x09, 0x09, 0x0F, 0x01, 0x01, 0x0F},  /* 9 */
};

static void drawTopTime(uint8_t hour, uint8_t minute, uint8_t level) {
  uint8_t digits[4] = {
    (uint8_t)(hour / 10), (uint8_t)(hour % 10),
    (uint8_t)(minute / 10), (uint8_t)(minute % 10)
  };
  static const uint8_t xoff[4] = {0, 5, 12, 17};
  for (uint8_t i = 0; i < 4; i++) {
    for (uint8_t row = 0; row < 7; row++) {
      uint8_t bits = pgm_read_byte(&time4x7[digits[i]][row]);
      for (uint8_t col = 0; col < 4; col++) {
        if (bits & (uint8_t)(0x08 >> col))
          drawPixelDim(29 + xoff[i] + col, row, 15, 9, 1, level);
      }
    }
  }
  /* Colon: two 1x2 dots at x=39, replacing the two-pixel date dot. */
  drawPixelDim(39, 1, 15, 9, 1, level);
  drawPixelDim(39, 2, 15, 9, 1, level);
  drawPixelDim(39, 4, 15, 9, 1, level);
  drawPixelDim(39, 5, 15, 9, 1, level);
}

/* Ningbo-friendly blue -> red scale.  Deeper red means hotter; deep blue
 * means cold.  Values are 4-bit per channel, matching the panel. */
static void temperatureColor(int8_t t, uint8_t &r, uint8_t &g, uint8_t &b) {
  if      (t <= 0)  { r = 0;  g = 6;  b = 15; }
  else if (t <= 8)  { r = 0;  g = 10; b = 15; }
  else if (t <= 14) { r = 0;  g = 15; b = 12; }
  else if (t <= 20) { r = 0;  g = 15; b = 6;  }
  else if (t <= 26) { r = 10; g = 15; b = 0;  }
  else if (t <= 31) { r = 15; g = 12; b = 0;  }
  else if (t <= 36) { r = 15; g = 6;  b = 0;  }
  else              { r = 15; g = 0;  b = 0;  }
}

/* Left-aligned temperature, at most two numeric digits plus C.
 * Digits are spaced like the year: 5 px glyph + 1 px gap.
 *   21C   -> x=0..16
 *   -5C   -> x=0..11 (1 px compact minus)
 *   -12C  -> x=0..17 (fits before the date at x=20)
 * Values outside -99..99 are clamped to two digits. */
static void drawTemperature(int16_t x, int16_t y, int8_t t, uint8_t level) {
  uint8_t r, g, b;
  if (t > 99) t = 99;
  if (t < -99) t = -99;
  temperatureColor(t, r, g, b);

  int16_t v = t;
  if (v < 0) {
    /* One-pixel minus keeps -12C inside the left area. */
    drawPixelDim(x, (int16_t)(y + 3), r, g, b, level);
    x += 1;
    v = (int16_t)(-v);
  }

  char buf[6];
  snprintf(buf, sizeof(buf), "%dC", (int)v);

  for (uint8_t i = 0; buf[i]; i++) {
    drawSmallChar(x, y, buf[i], r, g, b, level);
    x += 6;
  }
}

/* The weather page may still be useful when the DS3231 temperature is
 * unavailable (for example, RTC not fitted or I2C read failed).  Keep the
 * weather icon visible and mark the missing temperature with "--C". */
static void drawMissingTemperature(int16_t x, int16_t y, uint8_t level) {
  drawSmallChar(x,      y, '-', 0, 8, 12, level);
  drawSmallChar(x + 6,  y, '-', 0, 8, 12, level);
  drawSmallChar(x + 12, y, 'C', 0, 8, 12, level);
}

/* 9x7 weather mini-icons.  Codes are deliberately simple so HA/ESPHome can
 * map any provider to one of them:
 *   1 sun, 2 partly cloudy, 3 cloud, 4 rain, 5 thunder, 6 snow,
 *   7 fog/haze, 8 wind.  0 draws a centered "-" (no weather data). */
static const uint16_t weather_sun[7] PROGMEM = {
  0x010, 0x054, 0x038, 0x17D, 0x038, 0x054, 0x010
};
static const uint16_t weather_partly[7] PROGMEM = {
  0x002, 0x007, 0x002, 0x070, 0x0F8, 0x070, 0x000
};
static const uint16_t weather_cloud[7] PROGMEM = {
  0x000, 0x038, 0x07C, 0x0FE, 0x1FF, 0x0FE, 0x000
};
static const uint16_t weather_rain[7] PROGMEM = {
  0x070, 0x0F8, 0x1FC, 0x1FE, 0x092, 0x092, 0x092
};
static const uint16_t weather_storm[7] PROGMEM = {
  0x070, 0x0F8, 0x1FC, 0x1FE, 0x038, 0x018, 0x038
};
static const uint16_t weather_snow[7] PROGMEM = {
  0x070, 0x0F8, 0x1FC, 0x1FE, 0x082, 0x1C7, 0x082
};
static const uint16_t weather_fog[7] PROGMEM = {
  0x070, 0x0F8, 0x070, 0x000, 0x1FC, 0x0FE, 0x000
};
static const uint16_t weather_wind[7] PROGMEM = {
  0x000, 0x1F8, 0x00C, 0x1FE, 0x018, 0x1F8, 0x000
};

static void drawWeatherIcon(int16_t x, int16_t y, uint8_t code,
                            uint8_t level) {
  if (code < 1 || code > 8) {
    fillRectDim(x + 2, y + 3, 5, 1, 0, 10, 15, level);
    return;
  }

  const uint16_t *rows;
  uint8_t r, g, b;
  switch (code) {
    case 1: rows = weather_sun;    r = 15; g = 13; b = 0;  break;
    case 2: rows = weather_partly; r = 15; g = 10; b = 0;  break;
    case 3: rows = weather_cloud;  r = 10; g = 11; b = 12; break;
    case 4: rows = weather_rain;   r = 0;  g = 9;  b = 15; break;
    case 5: rows = weather_storm;  r = 15; g = 11; b = 0;  break;
    case 6: rows = weather_snow;   r = 0;  g = 13; b = 15; break;
    case 7: rows = weather_fog;    r = 7;  g = 8;  b = 10; break;
    default: rows = weather_wind;  r = 0;  g = 12; b = 15; break;
  }

  for (uint8_t row = 0; row < 7; row++) {
    uint16_t bits = pgm_read_word(rows + row);
    for (uint8_t col = 0; col < 9; col++) {
      if (bits & (uint16_t)(0x100 >> col))
        drawPixelDim(x + col, y + row, r, g, b, level);
    }
  }
}

/* Weekday pairs: two full 5x7 letters.  Each byte is one row,
 * bit 4 = leftmost column. */
static const uint8_t MODE_M[7] = {
  0x11, 0x1B, 0x15, 0x11, 0x11, 0x11, 0x11
};
static const uint8_t MODE_T[7] = {
  0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04
};
static const uint8_t MODE_W[7] = {
  0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A
};
static const uint8_t MODE_F[7] = {
  0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10
};
static const uint8_t MODE_S[7] = {
  0x0E, 0x11, 0x10, 0x0E, 0x01, 0x11, 0x0E
};
static const uint8_t MODE_O[7] = {
  0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E
};
static const uint8_t MODE_U[7] = {
  0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E
};
static const uint8_t MODE_E[7] = {
  0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F
};
static const uint8_t MODE_H[7] = {
  0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11
};
static const uint8_t MODE_R[7] = {
  0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11
};
static const uint8_t MODE_A[7] = {
  0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11
};

static void drawModeGlyph5(int16_t x, int16_t y, char c,
                           uint8_t r, uint8_t g, uint8_t b, uint8_t level) {
  const uint8_t *rows;
  switch (c) {
    case 'M': rows = MODE_M; break;
    case 'T': rows = MODE_T; break;
    case 'W': rows = MODE_W; break;
    case 'F': rows = MODE_F; break;
    case 'O': rows = MODE_O; break;
    case 'U': rows = MODE_U; break;
    case 'E': rows = MODE_E; break;
    case 'H': rows = MODE_H; break;
    case 'R': rows = MODE_R; break;
    case 'A': rows = MODE_A; break;
    default:  rows = MODE_S; break;
  }
  for (uint8_t row = 0; row < 7; row++) {
    uint8_t bits = rows[row];
    for (uint8_t col = 0; col < 5; col++) {
      if (bits & (1 << (4 - col)))
        drawPixelDim(x + col, y + row, r, g, b, level);
    }
  }
}

/* Automatic: workday/调休上班 yellow, weekend/official holiday green.
 * Manual HOL 1/HOL 2: S orange (kept as an explicit override marker). */
static void drawModeMark(bool full, uint8_t level) {
  uint8_t code;
  uint8_t color;                    /* 0=yellow, 1=green, 2=orange */

  if (scheduleOverride != 0) {
    code = 7;
    color = 2;
  } else {
    uint8_t dow = dayOfWeek(now.year, now.month, now.day);
    switch (dow) {
      case 0:  code = 6; break;   /* Sunday: SU */
      case 1:  code = 0; break;   /* Monday: MO */
      case 2:  code = 1; break;   /* Tuesday: TU */
      case 3:  code = 2; break;   /* Wednesday: WE */
      case 4:  code = 3; break;   /* Thursday: TH */
      case 5:  code = 4; break;   /* Friday: FR */
      default: code = 5; break;   /* Saturday: SA */
    }
    color = useHolidaySchedule() ? 1 : 0;
  }

  if (!full && code == shownModeCode && color == shownModeColor) return;

  matrix.fillRect(MODE_X, 0, MODE_AREA_W, 7, 0);
  uint8_t r, g, b;
  if (color == 0) {
    r = 15; g = 15; b = 0;          /* workday: yellow */
  } else if (color == 1) {
    r = 0;  g = 15; b = 0;          /* weekend/holiday: true green */
  } else {
    r = 15; g = 8;  b = 0;          /* manual override: orange */
  }

  static const char FIRST[8]  = {'M','T','W','T','F','S','S','S'};
  static const char SECOND[8] = {'O','U','E','H','R','A','U', 0 };
  drawModeGlyph5(MODE_X, 0, FIRST[code], r, g, b, level);
  if (SECOND[code])
    drawModeGlyph5(MODE_X + 6, 0, SECOND[code], r, g, b, level);
  shownModeCode = code;
  shownModeColor = color;
}

/* ------------------------- festival display ------------------------------ */
static void drawGlyph16(int16_t x, int16_t y, uint8_t glyph,
                        uint8_t r, uint8_t g, uint8_t b, uint8_t level) {
  const uint16_t *rows =
      (const uint16_t *)pgm_read_word(&FESTIVAL_GLYPHS[glyph]);
  for (uint8_t row = 0; row < FESTIVAL_FONT_H; row++) {
    uint16_t bits = pgm_read_word(&rows[row]);
    for (uint8_t col = 0; col < FESTIVAL_FONT_W; col++) {
      if (bits & (uint16_t)(0x8000U >> col))
        drawPixelDim(x + col, y + row, r, g, b, level);
    }
  }
}

/* 春节专用：同一个字内部按像素棋盘格交替两种颜色，而不是依赖低等级
 * Bayer 抖动。这样在默认 4.5 亮度下仍然是清楚的暖白/亮红相间。 */
static void drawGlyph16TwoColor(int16_t x, int16_t y, uint8_t glyph,
                                uint8_t r1, uint8_t g1, uint8_t b1,
                                uint8_t r2, uint8_t g2, uint8_t b2,
                                uint8_t level) {
  const uint16_t *rows =
      (const uint16_t *)pgm_read_word(&FESTIVAL_GLYPHS[glyph]);
  for (uint8_t row = 0; row < FESTIVAL_FONT_H; row++) {
    uint16_t bits = pgm_read_word(&rows[row]);
    for (uint8_t col = 0; col < FESTIVAL_FONT_W; col++) {
      if (!(bits & (uint16_t)(0x8000U >> col))) continue;
      bool alternate = ((x + col + y + row) & 1U) != 0;
      if (alternate)
        drawPixelDim(x + col, y + row, r2, g2, b2, level);
      else
        drawPixelDim(x + col, y + row, r1, g1, b1, level);
    }
  }
}

static void greetingColor(uint8_t id, uint8_t &r, uint8_t &g, uint8_t &b) {
  switch (id) {
    case 1:  r = 15; g = 13; b = 0;  break;  /* 元旦: gold */
    case 2:  r = 15; g = 3;  b = 0;  break;  /* 春节: red/gold */
    case 3:  r = 0;  g = 15; b = 4;  break;  /* 端午: green */
  case 4:  r = 15; g = 10; b = 0;  break;  /* 中秋: warm yellow */
  case 5:  r = 15; g = 4;  b = 0;  break;  /* 国庆: red */
  case 6:  r = 15; g = 8;  b = 0;  break;  /* 劳动: orange */
  case 7:  r = 15; g = 13; b = 0;  break;  /* 测试内容: gold */
  case 8:  r = 15; g = 5;  b = 2;  break;  /* 圣诞: warm red */
  case 9:  r = 15; g = 4;  b = 9;  break;  /* 1/1 生日: pink */
  case 10: r = 15; g = 2;  b = 5;  break;  /* 1/2 生日: rose */
  case 11: r = 15; g = 8;  b = 1;  break;  /* 1/3 生日: orange */
  default: r = 15; g = 8;  b = 0;  break;
  }
}

/* Four 16x16 glyphs exactly fill x=0..63.  They sit at y=11..26, in the
 * middle of the big 64x24 time area, leaving the top date row and the bottom
 * second bar untouched. */
static void drawGreeting(uint8_t id, uint8_t page, uint8_t level) {
  if (id < 1 || id > FESTIVAL_PHRASE_COUNT) return;
  uint8_t r, g, b;
  greetingColor(id, r, g, b);
  const uint8_t *phrase;
  if (!page) {
    phrase = (const uint8_t *)pgm_read_word(&FESTIVAL_PHRASES[id - 1]);
  } else if (id >= 9 && id <= 11) {
    phrase = (const uint8_t *)pgm_read_word(
        &FESTIVAL_BIRTHDAY_WISHES[birthdayWishIndex]);
  } else {
    phrase = (const uint8_t *)pgm_read_word(&FESTIVAL_SECOND_PHRASES[id - 1]);
  }
  for (uint8_t i = 0; i < FESTIVAL_PHRASE_LEN; i++) {
    uint8_t glyph = pgm_read_byte(&phrase[i]);
    if (id == 2) {
      /* 春节“红金”：暖金/亮红逐像素棋盘格（金色偏暖白，红色保持鲜亮）。 */
      drawGlyph16TwoColor((int16_t)(i * FESTIVAL_FONT_W), 11, glyph,
                          15, 14, 10, /* warm pale gold */
                          15, 3, 0,   /* bright red */
                          level);
    } else {
      drawGlyph16((int16_t)(i * FESTIVAL_FONT_W), 11, glyph, r, g, b, level);
    }
  }
}

/* Small hand-drawn icons for the pre-text phase.  They live in the same 64x24
 * time area as the greeting, so no large bitmap tables are needed. */
static void drawZongziIcon(uint8_t level) {
  /* A 23 px wide rice dumpling: a green leaf pyramid with two brown ties. */
  for (uint8_t row = 0; row <= 20; row++) {
    int16_t half = (int16_t)((row * 11 + 10) / 20);
    fillRectDim(32 - half, 7 + row, 2 * half + 1, 1, 0, 10, 3, level);
  }
  fillRectDim(21, 17, 23, 1, 11, 6, 1, level);
  fillRectDim(23, 22, 19, 1, 11, 6, 1, level);
  for (uint8_t i = 0; i < 9; i++)
    drawPixelDim(27 + i, 13 + i / 2, 12, 7, 1, level);
}

static void drawMoonIcon(uint8_t level) {
  /* Large crescent: outer circle r=11 minus a bite in the upper-right. */
  for (int8_t dy = -11; dy <= 11; dy++) {
    for (int8_t dx = -11; dx <= 11; dx++) {
      int16_t r2 = (int16_t)dx * dx + (int16_t)dy * dy;
      int16_t bx = (int16_t)dx - 6;
      int16_t by = (int16_t)dy + 4;
      if (r2 <= 121 && (int16_t)bx * bx + (int16_t)by * by > 100)
        drawPixelDim(32 + dx, 18 + dy, 15, 13, 0, level);
    }
  }
  /* Two small companion stars make the crescent unambiguous. */
  drawPixelDim(16, 10, 15, 14, 0, level);
  drawPixelDim(14, 10, 15, 14, 0, level);
  drawPixelDim(18, 10, 15, 14, 0, level);
  drawPixelDim(16, 8, 15, 14, 0, level);
  drawPixelDim(16, 12, 15, 14, 0, level);
  drawPixelDim(48, 23, 0, 12, 15, level);
  drawPixelDim(46, 23, 0, 12, 15, level);
  drawPixelDim(50, 23, 0, 12, 15, level);
  drawPixelDim(48, 21, 0, 12, 15, level);
  drawPixelDim(48, 25, 0, 12, 15, level);
}

static void drawFlagIcon(uint8_t level) {
  fillRectDim(19, 7, 2, 23, 8, 8, 8, level);         /* pole */
  fillRectDim(21, 8, 32, 17, 15, 0, 0, level);       /* large red flag */
  /* 7x7 five-point star in the upper-left. */
  static const uint8_t star[7] = {
    0x08, 0x1C, 0x3E, 0x7F, 0x3E, 0x1C, 0x08
  };
  for (uint8_t y = 0; y < 7; y++)
    for (uint8_t x = 0; x < 7; x++)
      if (star[y] & (0x40 >> x))
        drawPixelDim(25 + x, 11 + y, 15, 14, 0, level);
  /* Four small companion stars. */
  static const int8_t sx[4] = {37, 45, 45, 38};
  static const int8_t sy[4] = {12, 15, 21, 20};
  for (uint8_t i = 0; i < 4; i++) {
    drawPixelDim(sx[i], sy[i], 15, 14, 0, level);
    drawPixelDim(sx[i] - 1, sy[i], 15, 14, 0, level);
    drawPixelDim(sx[i] + 1, sy[i], 15, 14, 0, level);
    drawPixelDim(sx[i], sy[i] - 1, 15, 14, 0, level);
    drawPixelDim(sx[i], sy[i] + 1, 15, 14, 0, level);
  }
}

static void drawGearIcon(uint8_t level) {
  /* Thick ring + ten blocky teeth; much clearer than the old sun-like dot. */
  for (int8_t dy = -8; dy <= 8; dy++)
    for (int8_t dx = -8; dx <= 8; dx++) {
      int16_t r2 = (int16_t)dx * dx + (int16_t)dy * dy;
      if (r2 <= 64 && r2 >= 16)
        drawPixelDim(32 + dx, 18 + dy, 15, 8, 0, level);
    }
  static const int8_t tx[10] = {0, 6, 9, 9, 6, 0, -6, -9, -9, -6};
  static const int8_t ty[10] = {-10, -8, -3, 3, 8, 10, 8, 3, -3, -8};
  for (uint8_t i = 0; i < 10; i++)
    fillRectDim(31 + tx[i], 17 + ty[i], 3, 3, 15, 9, 0, level);
  fillRectDim(29, 15, 7, 7, 0, 0, 0, level);         /* center hole */
}

static void drawStarIcon(uint8_t level) {
  static const uint8_t rows[9] = {
    0x08, 0x08, 0x1C, 0x3E, 0x7F, 0x3E, 0x1C, 0x2A, 0x41
  };
  for (uint8_t y = 0; y < 9; y++)
    for (uint8_t x = 0; x < 7; x++)
      if (rows[y] & (0x40 >> x))
        fillRectDim(29 + x * 2, 11 + y * 2, 2, 2, 15, 13, 0, level);
}

/* Christmas tree: a five-pixel star, stepped green foliage, brown trunk and
 * four bells.  The bell palette is deliberately bright; four distinct
 * colours are picked on every new display so repeated cycles do not repeat
 * the same ornament arrangement. */
static const uint8_t XMAS_PALETTE[6][3] PROGMEM = {
  {15, 2, 0},   /* warm red */
  {15, 12, 0},  /* gold */
  {0, 8, 15},   /* sky blue */
  {9, 0, 15},   /* violet */
  {0, 14, 12},  /* mint/cyan */
  {15, 4, 10}   /* pink */
};
static uint8_t xmasBellColor[4];

/* A 5 x 4 present: gold bow, coloured box, white ribbon. */
static void drawGift5(int16_t x, int16_t y, uint8_t r, uint8_t g, uint8_t b,
                      uint8_t level) {
  static const uint8_t rows[4] = {0x04, 0x1F, 0x1F, 0x1F};
  for (uint8_t row = 0; row < 4; row++) {
    for (uint8_t col = 0; col < 5; col++) {
      if (!(rows[row] & (uint8_t)(0x10 >> col))) continue;
      if (row == 0)
        drawPixelDim(x + col, y + row, 15, 12, 0, level);
      else if (row == 2 && col == 2)
        drawPixelDim(x + col, y + row, 15, 15, 15, level);
      else
        drawPixelDim(x + col, y + row, r, g, b, level);
    }
  }
}

static void drawBell5(int16_t x, int16_t y, uint8_t r, uint8_t g, uint8_t b,
                      uint8_t level) {
  /* 00100 / 01110 / 01110 / 11111 / 00100: loop, body, lip, clapper. */
  static const uint8_t rows[5] = {0x04, 0x0E, 0x0E, 0x1F, 0x04};
  for (uint8_t row = 0; row < 5; row++) {
    for (uint8_t col = 0; col < 5; col++) {
      if (!(rows[row] & (uint8_t)(0x10 >> col))) continue;
      if (row == 4)
        drawPixelDim(x + col, y + row, 15, 12, 0, level);
      else
        drawPixelDim(x + col, y + row, r, g, b, level);
    }
  }
}

static void drawChristmasTree(uint8_t level) {
  /* Star at the top. */
  static const uint8_t star[5] = {0x04, 0x0E, 0x1F, 0x0E, 0x04};
  for (uint8_t row = 0; row < 5; row++)
    for (uint8_t col = 0; col < 5; col++)
      if (star[row] & (uint8_t)(0x10 >> col))
        drawPixelDim(29 + col, 7 + row, 15, 13, 0, level);

  /* Four stepped tiers, selected option C: bright outline with a dark
   * green interior, y=12..27. */
  static const uint8_t halves[16] = {
    2, 3, 4, 5, 4, 6, 8, 9, 7, 9, 11, 12, 10, 12, 14, 15
  };
  for (uint8_t row = 0; row < 16; row++) {
    int16_t half = halves[row];
    int16_t y = 12 + row;
    fillRectDim(32 - half, y, (int16_t)(2 * half + 1), 1,
                0, 4, 1, level);
    drawPixelDim(32 - half, y, 0, 12, 3, level);
    drawPixelDim(32 + half, y, 0, 12, 3, level);
  }
  fillRectDim(30, 28, 5, 3, 8, 4, 1, level);       /* trunk y=28..30 */

  /* Ornaments sit inside the dark interior, away from the four bells. */
  static const int8_t ox[6] = {33, 33, 34, 34, 34, 30};
  static const int8_t oy[6] = {14, 17, 19, 23, 25, 21};
  static const uint8_t oc[6] = {0, 2, 3, 1, 0, 4};
  for (uint8_t i = 0; i < 6; i++) {
    uint8_t idx = oc[i];
    drawPixelDim(ox[i], oy[i], pgm_read_byte(&XMAS_PALETTE[idx][0]),
                 pgm_read_byte(&XMAS_PALETTE[idx][1]),
                 pgm_read_byte(&XMAS_PALETTE[idx][2]), level);
    drawPixelDim(ox[i] + 1, oy[i], pgm_read_byte(&XMAS_PALETTE[idx][0]),
                 pgm_read_byte(&XMAS_PALETTE[idx][1]),
                 pgm_read_byte(&XMAS_PALETTE[idx][2]), level);
    drawPixelDim(ox[i], oy[i] + 1, pgm_read_byte(&XMAS_PALETTE[idx][0]),
                 pgm_read_byte(&XMAS_PALETTE[idx][1]),
                 pgm_read_byte(&XMAS_PALETTE[idx][2]), level);
    drawPixelDim(ox[i] + 1, oy[i] + 1, pgm_read_byte(&XMAS_PALETTE[idx][0]),
                 pgm_read_byte(&XMAS_PALETTE[idx][1]),
                 pgm_read_byte(&XMAS_PALETTE[idx][2]), level);
  }

  static const int8_t bx[4] = {27, 36, 23, 38};
  static const int8_t by[4] = {15, 18, 23, 24};
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t idx = xmasBellColor[i];
    uint8_t r = pgm_read_byte(&XMAS_PALETTE[idx][0]);
    uint8_t g = pgm_read_byte(&XMAS_PALETTE[idx][1]);
    uint8_t b = pgm_read_byte(&XMAS_PALETTE[idx][2]);
    drawBell5(bx[i], by[i], r, g, b, level);
  }

  /* Presents in the empty margins around the tree. */
  static const int8_t gx[6] = {3, 56, 1, 57, 3, 55};
  static const int8_t gy[6] = {9, 10, 18, 18, 25, 25};
  static const uint8_t gc[6] = {0, 2, 1, 3, 5, 4};
  for (uint8_t i = 0; i < 6; i++) {
    uint8_t idx = gc[i];
    uint8_t r = pgm_read_byte(&XMAS_PALETTE[idx][0]);
    uint8_t g = pgm_read_byte(&XMAS_PALETTE[idx][1]);
    uint8_t b = pgm_read_byte(&XMAS_PALETTE[idx][2]);
    drawGift5(gx[i], gy[i], r, g, b, level);
  }
}

/* ------------------------- birthday cake icons --------------------------- */
/* The sample drawings use a 32-row canvas with the top time row at y=0..6.
 * In the firmware the big time area starts at y=7, so all cake coordinates
 * are shifted down by one row by these two helpers.  The sample's second
 * plate row would be y=31 (the seconds bar), so only the first plate row is
 * drawn. */
static void cakeDot(int16_t x, int16_t y, uint8_t r, uint8_t g, uint8_t b,
                    uint8_t level) {
  drawPixelDim(x, (int16_t)(y + 1), r, g, b, level);
}

static void cakeRect(int16_t x, int16_t y, int16_t w, int16_t h,
                     uint8_t r, uint8_t g, uint8_t b, uint8_t level) {
  fillRectDim(x, (int16_t)(y + 1), w, h, r, g, b, level);
}

static void cakeCandle(int16_t x, int16_t top, uint8_t r, uint8_t g,
                       uint8_t b, uint8_t level) {
  for (int16_t y = top + 3; y <= top + 10; y++) {
    cakeDot(x, y, r, g, b, level);
    cakeDot(x + 1, y, r, g, b, level);
  }
  for (int16_t y = top; y <= top + 2; y++) {
    int16_t x0 = (y == top + 1) ? (int16_t)(x - 1) : x;
    int16_t x1 = (y == top + 1) ? (int16_t)(x + 2) : (int16_t)(x + 1);
    for (int16_t xx = x0; xx <= x1; xx++) {
      bool edge = (xx == x0 || xx == x1 || y == top || y == top + 2);
      if (edge) cakeDot(xx, y, 15, 2, 2, level);
      else      cakeDot(xx, y, 15, 12, 2, level);
    }
  }
}

static void drawCakeClassic(uint8_t level) {
  for (int16_t x = 12; x <= 51; x++) cakeDot(x, 29, 6, 7, 8, level);
  cakeRect(18, 26, 28, 3, 8, 4, 2, level);
  cakeRect(17, 22, 30, 4, 15, 13, 10, level);
  cakeRect(16, 19, 32, 3, 15, 6, 9, level);
  for (uint8_t x = 16; x < 48; x += 4) {
    cakeRect(x, 18, 3, 1, 15, 14, 13, level);
    cakeDot(x + 1, 22, 15, 6, 9, level);
    cakeDot(x + 1, 23, 15, 6, 9, level);
  }
  cakeDot(20, 20, 15, 12, 2, level);
  cakeDot(25, 21, 3, 9, 15, level);
  cakeDot(30, 20, 15, 14, 13, level);
  cakeDot(36, 21, 2, 11, 5, level);
  cakeDot(42, 20, 15, 12, 2, level);
  cakeDot(45, 22, 3, 9, 15, level);
  for (uint8_t x = 21; x <= 41; x += 20) {
    cakeRect(x, 17, 3, 2, 15, 2, 2, level);
    cakeDot(x + 1, 16, 2, 11, 5, level);
  }
  cakeCandle(25, 7, 15, 2, 2, level);
  cakeCandle(32, 6, 3, 9, 15, level);
  cakeCandle(39, 7, 15, 2, 2, level);
}

static void drawCakeTiered(uint8_t level) {
  for (int16_t x = 10; x <= 53; x++) cakeDot(x, 29, 6, 7, 8, level);
  cakeRect(16, 24, 32, 5, 15, 13, 10, level);
  cakeRect(15, 22, 34, 2, 15, 6, 9, level);
  for (uint8_t x = 15; x < 49; x += 5) {
    cakeRect(x, 21, 3, 1, 15, 14, 13, level);
    cakeDot(x + 1, 24, 15, 6, 9, level);
    cakeDot(x + 1, 25, 15, 6, 9, level);
  }
  cakeRect(22, 17, 20, 5, 15, 14, 13, level);
  cakeRect(21, 16, 22, 1, 15, 6, 9, level);
  for (uint8_t x = 21; x < 43; x += 4) {
    cakeRect(x, 15, 3, 1, 15, 14, 13, level);
    cakeDot(x + 1, 17, 15, 6, 9, level);
    cakeDot(x + 1, 18, 15, 6, 9, level);
  }
  for (uint8_t x = 24; x <= 38; x += 7) {
    cakeRect(x, 13, 2, 2, 15, 2, 2, level);
    cakeDot(x, 12, 2, 11, 5, level);
  }
  cakeCandle(27, 6, 15, 12, 2, level);
  cakeCandle(36, 6, 15, 12, 2, level);
  cakeDot(19, 26, 3, 9, 15, level);
  cakeDot(25, 27, 15, 12, 2, level);
  cakeDot(34, 26, 2, 11, 5, level);
  cakeDot(43, 27, 15, 2, 2, level);
  cakeDot(29, 20, 15, 6, 9, level);
  cakeDot(35, 20, 3, 9, 15, level);
}

static void drawCakeRainbow(uint8_t level) {
  for (int16_t x = 11; x <= 52; x++) cakeDot(x, 29, 6, 7, 8, level);
  static const uint8_t colors[7][3] = {
    {10, 4, 14}, {3, 9, 15}, {2, 11, 5}, {15, 12, 2},
    {15, 8, 1}, {15, 2, 2}, {15, 6, 9}
  };
  for (uint8_t i = 0; i < 7; i++) {
    int16_t y = (int16_t)(28 - i);
    int16_t inset = (i < 3) ? 0 : (int16_t)(i - 2);
    cakeRect(18 + inset, y, 28 - 2 * inset, 1,
             colors[i][0], colors[i][1], colors[i][2], level);
  }
  cakeRect(17, 19, 30, 3, 15, 14, 13, level);
  for (uint8_t x = 17; x < 47; x += 4) {
    cakeDot(x + 1, 22, 15, 14, 13, level);
    cakeDot(x + 1, 23, 15, 14, 13, level);
  }
  static const int8_t starX[22] = {
    32, 33, 31, 32, 33, 34, 30, 31, 32, 33, 34, 35,
    31, 32, 33, 34, 30, 31, 32, 33, 34, 35
  };
  static const int8_t starY[22] = {
    6, 6, 7, 7, 7, 7, 8, 8, 8, 8, 8, 8,
    9, 9, 9, 9, 10, 10, 10, 10, 10, 10
  };
  for (uint8_t i = 0; i < 22; i++)
    cakeDot(starX[i], starY[i], 15, 12, 2, level);
  cakeCandle(25, 9, 3, 9, 15, level);
  cakeCandle(39, 9, 15, 6, 9, level);
  cakeDot(12, 12, 15, 2, 2, level);
  cakeDot(51, 11, 3, 9, 15, level);
  cakeDot(10, 21, 15, 12, 2, level);
  cakeDot(53, 23, 15, 6, 9, level);
  cakeDot(15, 8, 2, 11, 5, level);
  cakeDot(49, 7, 15, 12, 2, level);
  cakeDot(20, 28, 3, 9, 15, level);
  cakeDot(43, 27, 10, 4, 14, level);
  cakeDot(28, 12, 2, 11, 5, level);
  cakeDot(45, 15, 15, 2, 2, level);
}

static void drawBirthdayCake(uint8_t style, uint8_t level) {
  if (style == 0) drawCakeClassic(level);
  else if (style == 1) drawCakeTiered(level);
  else drawCakeRainbow(level);
}

static uint8_t fxIconId = 0;
static uint8_t fxStep = 0xFF;
static bool fxReady = false;
static int16_t fxPx[6], fxPy[6];

static void drawFestivalEffect(uint8_t id, uint32_t elapsed, uint8_t level,
                               bool full) {
  if (full || id != fxIconId) {
    fxIconId = id;
    fxStep = 0xFF;
    fxReady = false;
    if (id == 8) {
      /* Random, distinct, curated colours for the four bells. */
      uint8_t order[6] = {0, 1, 2, 3, 4, 5};
      for (uint8_t i = 0; i < 6; i++) {
        uint8_t j = (uint8_t)random(i, 6);
        uint8_t t = order[i];
        order[i] = order[j];
        order[j] = t;
      }
      for (uint8_t i = 0; i < 4; i++) xmasBellColor[i] = order[i];
    }
    switch (id) {
      case 3: drawZongziIcon(level); break;
      case 4: drawMoonIcon(level); break;
      case 5: drawFlagIcon(level); break;
      case 6: drawGearIcon(level); break;
      case 8: drawChristmasTree(level); break;
      case 9:
      case 10:
      case 11: drawBirthdayCake(birthdayCakeStyle, level); break;
      default: drawStarIcon(level); break;
    }
  }

  /* A handful of sparks around the icon; each frame only the six old pixels
   * are erased, so the panel scan is never starved. */
  static const int8_t dx[6] = {-30, 30, -28, 28, -32, 32};
  static const int8_t dy[6] = {-4, 4, 10, -10, 12, -12};
  static const int8_t xmasDx[6] = {-20, 20, -20, 20, -22, 22};
  static const int8_t xmasDy[6] = {-10, -10, 10, 10, -3, -3};
  const int8_t *pdx = (id == 8) ? xmasDx : dx;
  const int8_t *pdy = (id == 8) ? xmasDy : dy;
  uint8_t step = (uint8_t)(elapsed / 180UL);
  if (step == fxStep) return;
  fxStep = step;

  if (fxReady) {
    for (uint8_t i = 0; i < 6; i++)
      matrix.drawPixel(fxPx[i], fxPy[i], 0);
  }
  for (uint8_t i = 0; i < 6; i++) {
    int16_t x = 32 + pdx[i] + (int8_t)((step + i) % 3) - 1;
    int16_t y = 18 + pdy[i] + (int8_t)((step * 2 + i) % 3) - 1;
    if (x < 0 || x > 63 || y < 7 || y > 30) continue;
    if (id == 8) {
      if (i & 1) drawPixelDim(x, y, 15, 15, 15, level);  /* snow white */
      else       drawPixelDim(x, y, 0, 12, 15, level);   /* ice cyan */
    } else if (i & 1) {
      drawPixelDim(x, y, 0, 12, 15, level);              /* cyan */
    } else {
      drawPixelDim(x, y, 15, 14, 0, level);              /* gold */
    }
    fxPx[i] = x;
    fxPy[i] = y;
  }
  fxReady = true;
}

/* Six staggered bursts with rising launch trails and fading sparks.  All
 * memory is static: 72 particles x 8 bytes, no dynamic allocation.  It is
 * only used for 元旦/春节 and only while the big time area is replaced. */
#if FESTIVAL_FIREWORKS
#define SPARK_COUNT 72
#define SPARK_PER_BURST 12
#define BURST_COUNT 6
#define ROCKET_STEPS 8
static bool  sparksReady = false;
static int16_t rocketPx = 0x7FFF, rocketPy = 0x7FFF;

static const int8_t SPARK_VX[SPARK_COUNT] PROGMEM = {
  1, 2, 0, 0, 0, -2, -1, -2, 0, 0, 0, 2,
  1, 1, 0, -1, -1, -2, -1, -1, 0, 1, 1, 2,
  1, 0, 0, -2, -1, -2, -1, 0, 0, 2, 1, 2,
  0, 0, -1, -2, -1, -2, 0, 0, 1, 2, 1, 2,
  0, -1, -1, -2, -1, -1, 0, 1, 1, 2, 1, 1,
  0, -2, -1, -2, 0, 0, 0, 2, 1, 2, 0, 0
};
static const int8_t SPARK_VY[SPARK_COUNT] PROGMEM = {
  0, 1, 1, 2, 1, 1, 0, -1, -1, -2, -1, -1,
  0, 2, 1, 2, 1, 0, 0, -2, -1, -2, -1, 0,
  1, 2, 1, 1, 0, 0, -1, -2, -1, -1, 0, 0,
  1, 2, 1, 0, 0, -1, -1, -2, -1, 0, 0, 1,
  1, 2, 0, 0, -1, -2, -1, -2, 0, 0, 1, 2,
  1, 1, 0, -1, -1, -2, -1, -1, 0, 1, 1, 2
};

static const int8_t  BURST_X[BURST_COUNT] = {32, 14, 48, 24, 42, 8};
static const int8_t  BURST_Y[BURST_COUNT] = {18, 11, 14, 9, 15, 20};
static const uint8_t BURST_START[BURST_COUNT] = {8, 17, 26, 35, 44, 53};

static void fireworksInit() {
  rocketPx = rocketPy = 0x7FFF;
  sparksReady = true;
}

static void drawFireworks(uint32_t elapsed, uint8_t level) {
  if (!sparksReady) fireworksInit();
  uint16_t step = (uint16_t)(elapsed / 55UL);
  if (step == festivalFireStep) return;
  uint16_t prevStep = festivalFireStep;
  festivalFireStep = step;

  /* Erase only the previous particle pixels.  Clearing the whole 64x24 time
   * area on every 55 ms animation frame starves the software panel scan and
   * looks like a full-screen flicker. */
  if (rocketPx != 0x7FFF) {
    for (uint8_t k = 0; k < 3; k++) {
      int16_t yy = (int16_t)(rocketPy + k);
      if (yy >= 7 && yy <= 30) matrix.drawPixel(rocketPx, yy, 0);
    }
    rocketPx = rocketPy = 0x7FFF;
  }
  if (prevStep != 0xFFFF) {
    for (uint8_t i = 0; i < SPARK_COUNT; i++) {
      uint8_t b = (uint8_t)(i / SPARK_PER_BURST);
      uint8_t k = (uint8_t)(i % SPARK_PER_BURST);
      if (prevStep < BURST_START[b]) continue;
      uint16_t t = (uint16_t)(prevStep - BURST_START[b]);
      if (t > (uint16_t)(17 + (k % 6))) continue;
      int8_t vx = (int8_t)pgm_read_byte(&SPARK_VX[i]);
      int8_t vy = (int8_t)pgm_read_byte(&SPARK_VY[i]);
      int16_t px = BURST_X[b] + (int16_t)vx * (int16_t)t;
      int16_t py = BURST_Y[b] + (int16_t)vy * (int16_t)t
                   + (int16_t)((t * t) / 7);
      if (px < 0 || px > 63 || py < 7 || py > 30) continue;
      matrix.drawPixel(px, py, 0);
      if (px > 0) matrix.drawPixel((int16_t)(px - 1), py, 0);
      if (px > 1) matrix.drawPixel((int16_t)(px - 2), py, 0);
    }
  }

  /* Rising launch trail for each burst.  The bursts are spaced 9 animation
   * steps apart and ROCKET_STEPS is 8, so only one rocket is drawn at once. */
  for (uint8_t b = 0; b < BURST_COUNT; b++) {
    int16_t launchStart = (int16_t)BURST_START[b] - ROCKET_STEPS;
    if (launchStart < 0) launchStart = 0;
    if (step >= (uint16_t)launchStart && step < BURST_START[b]) {
      uint16_t t = (uint16_t)(step - launchStart);
      int16_t y = (int16_t)(30 - (int16_t)((t * (30 - BURST_Y[b])) / ROCKET_STEPS));
      int16_t x = BURST_X[b];
      drawPixelDim(x, y, 15, 15, 10, level);
      if (y + 1 <= 30) drawPixelDim(x, y + 1, 15, 8, 0, level);
      if (y + 2 <= 30) drawPixelDim(x, y + 2, 7, 4, 0, level);
      rocketPx = x;
      rocketPy = y;
      break;
    }
  }

  for (uint8_t i = 0; i < SPARK_COUNT; i++) {
    uint8_t bi = (uint8_t)(i / SPARK_PER_BURST);
    uint8_t k = (uint8_t)(i % SPARK_PER_BURST);
    if (step < BURST_START[bi]) continue;
    uint16_t t = (uint16_t)(step - BURST_START[bi]);
    if (t > (uint16_t)(17 + (k % 6))) continue;
    int8_t vx = (int8_t)pgm_read_byte(&SPARK_VX[i]);
    int8_t vy = (int8_t)pgm_read_byte(&SPARK_VY[i]);
    int16_t x = BURST_X[bi] + (int16_t)vx * (int16_t)t;
    int16_t y = BURST_Y[bi] + (int16_t)vy * (int16_t)t
                + (int16_t)((t * t) / 7);
    /* Keep the burst inside the big time area.  Without this clamp the
     * particles overwrite the bottom seconds bar at y=31 and the bar is not
     * necessarily repainted when the greeting ends. */
    if (x < 0 || x > 63 || y < 7 || y > 30) continue;
    uint8_t r, g, b;
    uint8_t color = (uint8_t)((bi + (k & 1)) % 5);
    if (color == 0)      { r = 15; g = 11; b = 0; }
    else if (color == 1) { r = 15; g = 2;  b = 0; }
    else if (color == 2) { r = 0;  g = 10; b = 15; }
    else if (color == 3) { r = 0;  g = 15; b = 4; }
    else                           { r = 9;  g = 0;  b = 15; }
    drawPixelDim(x, y, r, g, b, level);
    if (t > 3 && x > 0) drawPixelDim(x - 1, y, r, g, b, level);
    if (t > 8 && x > 1) drawPixelDim(x - 2, y, r / 2, g / 2, b / 2, level);
  }
}
#endif

static uint8_t countdownBit(char c, uint8_t col, uint8_t row) {
  uint8_t idx;
  if (c >= '0' && c <= '9') idx = (uint8_t)(c - '0');
  else if (c == '-')        idx = 10;
  else                      return 0;
  return (uint8_t)((font5x7[idx][col] >> row) & 1);
}

/* Top row:
 *   x=0..27  : countdown / YY. / temperature + 9x7 weather icon
 *   x=28..50 : complete MM.DD (23 px), always visible
 *   x=52..62 : weekday marker
 *   x=63     : seven vertical status pixels y=0..6
 * Priority is strictly:
 *   1. countdown (white, when <= 120 s); above 15 s it alternates
 *      4 s countdown / 2 s temperature+weather; at <=15 s it stays visible
 *   2. 5 s rotation between year and temperature+weather when either the
 *      DS3231 temperature or the weather icon has data
 *   3. year (if both DS3231 temperature and weather are unavailable)
 * The date is never replaced by the temperature. */
static void drawTopRow(uint16_t countdown, uint8_t year, uint8_t month,
                       uint8_t day, int8_t temperature, bool tempValid,
                       uint8_t level, bool full, uint8_t weather,
                       uint8_t hour, uint8_t minute, bool festivalActive) {
  static uint8_t  shownMonth = 0xFF, shownDay = 0xFF, shownYear = 0xFF;
  static uint8_t  shownLeft = 0xFF;     /* 0=year, 1=temp, 2=countdown */
  static uint16_t shownCountdown = 0xFFFF;
  static int8_t   shownTemp = 127;
  static uint8_t  shownWeather = 0xFF;
  static bool     shownTempValid = false;
  static bool     shownFestivalTop = false;
  static uint8_t  shownTimeHour = 0xFF, shownTimeMinute = 0xFF;
  static bool     prevCountdownVisible = false;
  static uint32_t countdownPhaseStart = 0;

  bool countdownVisible = (countdown != 0xFFFF);
  bool infoValid = tempValid || (weather != 0);
  if (countdownVisible && !prevCountdownVisible)
    countdownPhaseStart = millis();
  prevCountdownVisible = countdownVisible;

  bool countdownTemp = false;
  uint8_t leftMode;
  if (countdownVisible) {
    countdownTemp = (countdown > 15) && infoValid &&
                    (((millis() - countdownPhaseStart) % COUNTDOWN_TEMP_PERIOD_MS)
                     >= COUNTDOWN_TEMP_ON_MS);
    leftMode = countdownTemp ? 3 : 2;
  } else {
    leftMode = (infoValid && ((millis() / INFO_ROTATE_MS) & 1)) ? 1 : 0;
  }

  bool dateChanged = (month != shownMonth) || (day != shownDay);
  bool topChanged = (festivalActive != shownFestivalTop);
  bool timeChanged = festivalActive &&
                     (hour != shownTimeHour || minute != shownTimeMinute);
  bool leftChanged = (leftMode != shownLeft);
  bool countdownChanged = countdownVisible && !countdownTemp &&
                          (countdown != shownCountdown);
  bool yearChanged = !countdownVisible && (leftMode == 0) && (year != shownYear);
  bool tempVisible = countdownTemp || (!countdownVisible && leftMode == 1);
  bool tempChanged = tempVisible &&
                     (temperature != shownTemp || weather != shownWeather ||
                      tempValid != shownTempValid);

  if (!(full || dateChanged || topChanged || timeChanged || leftChanged || countdownChanged ||
        yearChanged || tempChanged)) return;

  if (full || dateChanged || topChanged || timeChanged) {
    matrix.fillRect(DATE_X, 0, DATE_W, 7, 0);
    if (festivalActive) drawTopTime(hour, minute, level);
    else                drawDate(DATE_X, 0, month, day, level);
  }

  if (full || leftChanged || countdownChanged || yearChanged || tempChanged) {
    matrix.fillRect(0, 0, LEFT_AREA_W, 7, 0);   /* x=0..27 */

    if (tempVisible) {
      if (tempValid) drawTemperature(TEMP_X, 0, temperature, level);
      else           drawMissingTemperature(TEMP_X, 0, level);
      drawWeatherIcon(WEATHER_X, 0, weather, level);
    } else if (countdownVisible) {
      char buf[4];
      snprintf(buf, sizeof(buf), "%u", (unsigned)countdown);
      uint8_t len = (uint8_t)strlen(buf);
      if (len > 3) len = 3;
      int16_t x = (int16_t)(LEFT_AREA_W - len * 6);
      for (uint8_t i = 0; i < len; i++, x += 6)
        drawSmallChar(x, 0, buf[i], 15, 15, 15, level);
    } else {
      char yb[3];
      snprintf(yb, sizeof(yb), "%02u", (unsigned)year);
      drawSmallChar(14, 0, yb[0], 0, 7, 9, level);
      drawSmallChar(20, 0, yb[1], 0, 7, 9, level);
      drawPixelDim(26, 5, 0, 7, 9, level);       /* YY. */
      drawPixelDim(26, 6, 0, 7, 9, level);
    }
  }

  shownMonth = month;
  shownDay = day;
  shownYear = year;
  shownLeft = leftMode;
  shownCountdown = countdown;
  shownTemp = temperature;
  shownWeather = weather;
  shownTempValid = tempValid;
  shownFestivalTop = festivalActive;
  shownTimeHour = hour;
  shownTimeMinute = minute;
}

/* Top-right vertical status column, one pixel each:
 *   x=63,y=0 ESP-01S, y=1 PIR, y=2 button, y=3 RTC (DS3231, I2C 0x68),
 *   y=4 weather query, y=5 ESP/HA bridge command seen,
 *   y=6 schedule/always-on indicator (yellow while the schedule is active).
 *   red    = not detected
 *   off    = detected / idle
 *   yellow = active (motion, button press, RTC write, ESP probe)
 *   purple = PIR disabled by "PIR 0"
 * PIR and a bare button are two-wire switches: software cannot distinguish
 * "not fitted" from "fitted but idle".  They turn off after the first
 * genuine trigger and stay red until then.  This never affects the clock
 * logic; an absent PIR simply never triggers. */
static bool bridgeHeartbeatActive() {
  return espBridgeLastMs != 0 &&
         (uint32_t)(millis() - espBridgeLastMs) < BRIDGE_TIMEOUT_MS;
}

static void drawStatus(bool full, uint8_t level) {
  bool pirActive = pirEnabled && (digitalRead(PIR_PIN) == HIGH);
  bool btnActive = (digitalRead(BUTTON_PIN) == LOW);
  bool rtcActive = rtcFound && (int32_t)(millis() - rtcActiveUntil) < 0;
  bool espActive = espFound && (int32_t)(millis() - espActiveUntil) < 0;
  bool weatherActive = (int32_t)(millis() - weatherActiveUntil) < 0;
  bool bridgeActive = bridgeHeartbeatActive();
  bool scheduled = alwaysOn || scheduledOn();

  uint8_t st[STATUS_COUNT];
  /* ESPHome does not answer the AT probe.  Any valid Serial1 command also
   * counts as proof that the bridge is present, so the ESP lamp turns off
   * once ESP/HA has actually talked to the Mega. */
  st[0] = (espFound || bridgeActive) ? (espActive ? 2 : 1) : 0;
  st[1] = !pirEnabled ? 3 : (presenceSeen ? (pirActive ? 2 : 1) : 0);
  st[2] = buttonSeen ? (btnActive ? 2 : 1) : 0;
  st[3] = !rtcFound ? 0 : (rtcPowerLost ? 3 : (rtcActive ? 2 : 1));
  st[4] = weatherCode ? (weatherActive ? 2 : 1) : 0;
  /* Red until ESP/HA has sent a command; off (not green) for 40 minutes
   * after each Serial1 command line. */
  st[5] = bridgeActive ? 1 : 0;
  /* Seventh pixel: yellow only while the scheduled/always-on period is
   * active; otherwise off.  PIR/button/serial temporary wakes do not light
   * it. */
  st[6] = scheduled ? 2 : 1;

  for (uint8_t i = 0; i < STATUS_COUNT; i++) {
    if (full || st[i] != shownStatus[i]) {
      uint16_t c;
      if (st[i] == 0)      c = matrix.Color444(15, 0, 0);
      else if (st[i] == 2) c = matrix.Color444(15, 15, 0);
      else if (st[i] == 3) c = matrix.Color444(8, 0, 15);   /* PIR disabled: purple */
      else                 c = matrix.Color444(0, 0, 0);
      matrix.drawPixel((int16_t)STATUS_X, (int16_t)(STATUS_Y + i), c);
      shownStatus[i] = st[i];
    }
  }
}

void render() {
  bool night = false;
#if NIGHT_DIM
  night = (now.hour >= 23 || now.hour < 6);
#endif

  uint8_t level = brightness;
  if (night) level = (uint8_t)((level * 4 + 5) / 10);
  if (level < 1) level = 1;

  /* A full clear is only needed when the whole screen must be rebuilt:
   * at boot, after a test pattern, or when brightness/night colours change. */
  bool full = forceFull || level != shownLevel || night != shownNight;
  if (full) {
    matrix.fillScreen(0);
    for (uint8_t i = 0; i < 4; i++) shownDigits[i] = 255;
    shownMonth = shownDay = 255;
    shownLevel = level;
    shownNight = night;
    shownSecond = 255;
    shownBarW = 0xFF;
    shownModeCode = 255;
    shownModeColor = 255;
    shownCountdown = 0xFFFF;
    shownYear = 0xFF;
    for (uint8_t i = 0; i < STATUS_COUNT; i++) shownStatus[i] = 255;
  }

  /* Top row: countdown wins; otherwise the year/date/temperature pages. */
  uint16_t countdown = 0xFFFF;
  if (screenOn) {
    uint32_t remain = screenOffSeconds();
    if (remain <= 120) countdown = (uint16_t)remain;
  }
/* Festival greeting replaces the big time area for part of each cycle: 10 s
 * clock, then the fireworks/tree/cake/icon animation, then two text pages.
 * The cycle is 15-18 s depending on the festival.  It never wakes the screen:
 * the caller only renders while screenOn. */
  uint8_t festId = screenOn ? activeFestivalPhrase() : 0;
  if (festId != festivalShownId) {
    festivalShownId = festId;
    festivalCycleStart = millis();
    festivalShownPhase = 0;
    festivalShownPage = 0;
    festivalShownCycle = 0xFFFFFFFFUL;
  }
  if (festId >= 9 && festId <= 11) {
    uint32_t cycle = (millis() - festivalCycleStart) / festivalCycleMs(festId);
    if (cycle != festivalShownCycle) {
      birthdayCakeStyle = (uint8_t)random(0, 3);
      birthdayWishIndex = (uint8_t)random(0, FESTIVAL_BIRTHDAY_WISH_COUNT);
      festivalShownCycle = cycle;
    }
  }
  uint8_t phase = festId ? festivalPhase(festId) : 0;
  uint8_t page = (phase == 2)
      ? festivalGreetingPage(festId,
          (uint32_t)((millis() - festivalCycleStart) % festivalCycleMs(festId)))
      : 0;

  uint8_t year2 = (uint8_t)(now.year % 100);
  drawTopRow(countdown, year2, now.month, now.day,
             temperatureC, temperatureValid, level, full, weatherCode,
             now.hour, now.minute, phase != 0);

  if (phase != 0) {
    if (full || phase != festivalShownPhase ||
        (phase == 2 && page != festivalShownPage)) {
      barDirty = true;
      matrix.fillRect(0, 7, 64, 24, 0);
      if (phase == 1) {
#if FESTIVAL_FIREWORKS
        fireworksInit();
        festivalFireStart = millis();
        festivalFireStep = 0xFFFF;
        drawFireworks(0, level);
#endif
      } else if (phase == 3) {
        drawFestivalEffect(festId, 0, level, true);
      } else {
        drawGreeting(festId, page, level);
      }
      festivalShownPhase = phase;
      festivalShownPage = page;
    } else if (phase == 1) {
#if FESTIVAL_FIREWORKS
      drawFireworks(millis() - festivalFireStart, level);
#endif
    } else if (phase == 3) {
      uint32_t c = (uint32_t)((millis() - festivalCycleStart) % festivalCycleMs(festId));
      drawFestivalEffect(festId, (uint32_t)(c - FESTIVAL_CLOCK_MS), level, false);
    }
    /* Invalidate the normal digits so they are rebuilt when the greeting
     * returns to the clock phase. */
    for (uint8_t i = 0; i < 4; i++) shownDigits[i] = 255;
    shownSecond = 255;
  } else {
    /* Returning from a greeting: clear its area and rebuild all digits. */
    if (festivalShownPhase != 0 || full) {
      matrix.fillRect(0, 7, 64, 24, 0);
      for (uint8_t i = 0; i < 4; i++) shownDigits[i] = 255;
      shownSecond = 255;
      barDirty = true;
      festivalShownPage = 0;
    }
    festivalShownPhase = 0;

    /* Redraw only the digit that actually changed.  At 12:34 -> 12:35 only
     * the last digit is touched; at 12:59 -> 13:00 the hour and both minute
     * digits are touched individually.  This avoids blanking the whole time
     * area at every minute change. */
    static const int16_t digitX[4] = {0, 17, 34, 51};
    uint8_t digitValue[4] = {
      (uint8_t)(now.hour / 10), (uint8_t)(now.hour % 10),
      (uint8_t)(now.minute / 10), (uint8_t)(now.minute % 10)
    };
    for (uint8_t i = 0; i < 4; i++) {
      if (full || digitValue[i] != shownDigits[i]) {
        if (!full) matrix.fillRect(digitX[i], 7, 12, 24, 0);
        drawDigit(digitX[i], 7, digitValue[i], 15, 9, 1, level);
        shownDigits[i] = digitValue[i];
      }
    }

    /* Only the colon changes every second.  The old bottom progress bar was
     * removed: redrawing it every second stopped the panel scan for long
     * enough to show as a whole-screen flicker. */
    if (full || now.second != shownSecond) {
      matrix.fillRect(30, 13, 3, 3, 0);
      matrix.fillRect(30, 22, 3, 3, 0);
      if ((now.second & 1) == 0) {
        fillRectDim(30, 13, 3, 3, 15, 9, 1, level);
        fillRectDim(30, 22, 3, 3, 15, 9, 1, level);
      }
      shownSecond = now.second;
    }
  }

  /* Bottom seconds snake: a five-pixel segment whose head follows the
   * seconds across 64 px.  Only the new head and the old tail are touched,
   * so the segment appears to crawl instead of filling the whole bar. */
  uint8_t w = (uint8_t)(((uint16_t)(now.second + 1) * 64) / 60);
  if (full || barDirty) {
    matrix.fillRect(0, 31, 64, 1, 0);
    uint8_t start = (w > 5) ? (uint8_t)(w - 5) : 0;
    if (w > start) fillRectDim(start, 31, (int16_t)(w - start), 1, 0, 9, 12, level);
    shownBarW = w;
    barDirty = false;
  } else if (w != shownBarW) {
    uint8_t oldStart = (shownBarW > 5) ? (uint8_t)(shownBarW - 5) : 0;
    if (w >= shownBarW) {
      uint8_t newStart = (w > 5) ? (uint8_t)(w - 5) : 0;
      if (newStart > oldStart)
        matrix.fillRect(oldStart, 31, (int16_t)(newStart - oldStart), 1, 0);
      uint8_t drawStart = (shownBarW > newStart) ? shownBarW : newStart;
      if (w > drawStart)
        fillRectDim(drawStart, 31, (int16_t)(w - drawStart), 1, 0, 9, 12, level);
    } else {
      /* Minute rollover: erase the old segment, then draw the new one. */
      matrix.fillRect(oldStart, 31, (int16_t)(shownBarW - oldStart), 1, 0);
      uint8_t start = (w > 5) ? (uint8_t)(w - 5) : 0;
      if (w > start)
        fillRectDim(start, 31, (int16_t)(w - start), 1, 0, 9, 12, level);
    }
    shownBarW = w;
  }

  drawModeMark(full, level);
  drawStatus(full, level);

  /* Snow is a lowest-layer backdrop (元旦/春节/圣诞 only): it is added after
   * all foreground work, but only into black foreground pixels, so
   * time/text/animations win. */
  bool snowWanted = screenOn && (festId == 1 || festId == 2 || festId == 8);
  snowService(snowWanted, level);

  forceFull = false;
}

void displayTest() {
  Serial.println(F("Display test: RED/GREEN/BLUE/WHITE"));
  uint16_t colors[4] = {
    matrix.Color444(15, 0, 0),
    matrix.Color444(0, 15, 0),
    matrix.Color444(0, 0, 15),
    matrix.Color444(8, 8, 8)
  };
  for (uint8_t i = 0; i < 4; i++) {
    matrix.fillScreen(colors[i]);
    matrix.refreshFor(700);
  }
  matrix.fillScreen(0);
  forceFull = true;
  render();
  Serial.println(F("Display test done."));
}

/* ------------------------------ serial UI -------------------------------- */
void printDateTime(const DateTime &t) {
  char b[32];
  snprintf(b, sizeof(b), "%04u-%02u-%02u %02u:%02u:%02u",
           (unsigned)t.year, (unsigned)t.month, (unsigned)t.day,
           (unsigned)t.hour, (unsigned)t.minute, (unsigned)t.second);
  Serial.println(b);
}

void printBrightness() {
  Serial.print(brightness / 10);
  Serial.print('.');
  Serial.println(brightness % 10);
}

void printStatus() {
  Serial.print(F("Time   : ")); printDateTime(now);
  Serial.print(F("Source : "));
  if (!rtcFound) {
    Serial.println(F("Mega millis (no RTC)"));
  } else if (rtcPowerLost) {
    Serial.println(F("DS3231 RTC (power lost, needs SET/SYNC)"));
  } else {
    Serial.println(F("DS3231 RTC"));
  }
  Serial.print(F("Temp   : "));
  if (temperatureValid) {
    Serial.print(temperatureC);
    Serial.println(F(" C (DS3231)"));
  } else {
    Serial.println(F("n/a"));
  }
  Serial.print(F("Bright : ")); printBrightness();
  Serial.print(F("Screen : "));
  if (!screenOn) Serial.println(F("off"));
  else if (alwaysOn) Serial.println(F("on (always)"));
  else Serial.println(F("on"));
  Serial.print(F("PIR    : "));
  Serial.println(pirEnabled ? F("enabled") : F("disabled (purple LED)"));
  Serial.print(F("Sched  : "));
  uint8_t ov = effectiveScheduleOverride();
  if (ov == 1) {
    Serial.print(F("holiday override ("));
    if (festivalTestHoliday && sameDate(festivalTestYear,
                                        festivalTestMonth, festivalTestDay))
      Serial.print(F("FESTTEST"));
    else
      Serial.print(scheduleOverride == 1 ? F("HOL 1") : F("HOLR 1"));
    Serial.println(F(")"));
  } else if (ov == 2) {
    Serial.print(F("workday override ("));
    Serial.print(scheduleOverride == 2 ? F("HOL 2") : F("HOLR 2"));
    Serial.println(F(")"));
  } else {
    Serial.print(F("auto ("));
    Serial.print(useHolidaySchedule() ? F("holiday/weekend") : F("workday"));
    Serial.println(F(")"));
  }
  Serial.print(F("Bridge : "));
  if (espBridgeLastMs == 0) {
    Serial.println(F("no ESP/HA commands yet"));
  } else {
    Serial.print(bridgeHeartbeatActive() ? F("recent") : F("stale"));
    Serial.print(F(" ("));
    Serial.print((uint32_t)(millis() - espBridgeLastMs) / 1000UL);
    Serial.println(F(" s ago)"));
  }
  Serial.print(F("Drift  : ")); Serial.print(DRIFT_PPM);
  Serial.println(F(" ppm (software clock only)"));

  uint8_t fest = activeFestivalPhrase();
  Serial.print(F("Fest   : "));
  if (fest == 0) {
    Serial.println(F("none today"));
  } else {
    Serial.print(F("phrase "));
    Serial.print(fest);
    if (festivalForce && sameDate(festivalForceYear,
                                  festivalForceMonth, festivalForceDay))
      Serial.println(F(" (FEST override)"));
    else
      Serial.println(F(" (offline table)"));
  }
}

/* Machine-readable status for the ESP-01S -> HA bridge.  Keep this line
 * free of spaces and send it only to the requesting stream (Serial1 for the
 * ESP, Serial for a local diagnostic). */
void printStat(Stream &out) {
  uint8_t src = !rtcFound ? 0 : (rtcPowerLost ? 2 : 1);
  uint8_t tempok = temperatureValid ? 1 : 0;
  uint8_t ov = effectiveScheduleOverride();
  uint8_t sched;
  if (festivalTestHoliday && sameDate(festivalTestYear,
                                      festivalTestMonth, festivalTestDay))
    sched = 6;
  else if (ov == 1)
    sched = (scheduleOverride == 1) ? 2 : 4;
  else if (ov == 2)
    sched = (scheduleOverride == 2) ? 3 : 5;
  else
    sched = useHolidaySchedule() ? 1 : 0;

  uint8_t fest = activeFestivalPhrase();
  uint8_t fmode = 0;
  if (festivalSuppressed && sameDate(festivalSuppressYear,
                                     festivalSuppressMonth, festivalSuppressDay))
    fmode = 3;
  else if (festivalForce && sameDate(festivalForceYear,
                                     festivalForceMonth, festivalForceDay))
    fmode = (festivalTestHoliday && sameDate(festivalTestYear,
                                              festivalTestMonth, festivalTestDay))
                ? 2 : 1;

  out.print(F("STAT|src="));      out.print(src);
  out.print(F("|temp="));         out.print(temperatureValid ? temperatureC : -99);
  out.print(F("|tempok="));       out.print(tempok);
  out.print(F("|bright="));       out.print(brightness);
  out.print(F("|screen="));       out.print(screenOn ? 1 : 0);
  out.print(F("|pir="));          out.print(pirEnabled ? 1 : 0);
  out.print(F("|sched="));        out.print(sched);
  out.print(F("|fest="));         out.print(fest);
  out.print(F("|festmode="));     out.println(fmode);
}

void printHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F("  SET 2026-12-11 18:45:30  set date and time"));
  Serial.println(F("  SET 18:45:30             set time only"));
  Serial.println(F("  SET 18:45                set time, seconds=0"));
  Serial.println(F("  SYNC ...                 same as SET, used by PC sync script"));
  Serial.println(F("  +M -M +H -H +S -S        adjust minute/hour/second"));
  Serial.println(F("  ON 60                    keep screen on for 60 seconds"));
  Serial.println(F("  ON / ON ALWAYS           keep screen on until OFF"));
  Serial.println(F("  OFF                      cancel ON hold / return to schedule"));
  Serial.println(F("  PIR 0 / PIR 1            disable / enable PIR (purple = disabled)"));
  Serial.println(F("  DIM 0.1..10.0            brightness (default 4.5; 0.5 = half of 1.0)"));
  Serial.println(F("  WTHR 0..8                weather icon: 0=none, 1=sun, 2=partly, 3=cloud,"));
  Serial.println(F("                           4=rain, 5=thunder, 6=snow, 7=fog, 8=wind"));
  Serial.println(F("  WIND -100..100           km/h; positive snow leans right, negative left"));
  Serial.println(F("  R                        re-read RTC"));
  Serial.println(F("  T                        display color test"));
  Serial.println(F("  HOL 0/1/2                auto / force holiday / force workday"));
  Serial.println(F("  HOLR 0/1/2               remote (HA) holiday hint, date-scoped"));
  Serial.println(F("  FEST 1..11               force today's festival greeting"));
  Serial.println(F("  FESTTEST 1..11           test: greeting + holiday schedule today"));
  Serial.println(F("  FESTTEST OFF             leave FESTTEST and restore auto"));
  Serial.println(F("  FEST 0 / FEST AUTO       suppress today / automatic table"));
  Serial.println(F("  ?                        status"));
  Serial.println(F("  STAT                     compact machine status (ESP bridge)"));
  Serial.println(F("  H                        this help"));
}

void applyTime(uint16_t y, uint8_t mo, uint8_t d,
               uint8_t h, uint8_t mi, uint8_t s) {
  if (!validDateTime(y, mo, d, h, mi, s)) {
    Serial.println(F("Invalid date/time."));
    return;
  }
  now.year = y; now.month = mo; now.day = d;
  now.hour = h; now.minute = mi; now.second = s;
  lastTickUs = micros();

  if (rtcFound) {
    if (rtcWrite(now)) {
      rtcActiveUntil = millis() + 1000;
      saveRtcPowerFlag(false);
      Serial.println(F("Time set (and written to DS3231)."));
    } else {
      Serial.println(F("Time set, but DS3231 write failed."));
      rtcFound = false;
    }
  } else {
    Serial.println(F("Time set (software clock)."));
  }
  render();
}

bool parseIntField(const char *&p, int &v, char sep) {
  char *end = NULL;
  long x = strtol(p, &end, 10);
  if (end == p) return false;
  if (sep != 0 && *end != sep) return false;
  v = (int)x;
  p = end + (sep != 0 ? 1 : 0);
  return true;
}

void handleSet(char *cmd) {
  const char *p = cmd;
  if (!strncmp(p, "SET ", 4)) {
    p += 4;
  } else if (!strncmp(p, "SYNC ", 5)) {
    p += 5;
  } else {
    Serial.println(F("Bad SET format. Try: SET 2026-12-11 18:45:30"));
    return;
  }

  int y = 0, mo = 0, d = 0, h = 0, mi = 0, s = 0;
  const char *q = p;
  if (parseIntField(q, y, '-') && parseIntField(q, mo, '-') &&
      parseIntField(q, d, ' ') && parseIntField(q, h, ':') &&
      parseIntField(q, mi, ':') && parseIntField(q, s, 0)) {
    applyTime((uint16_t)y, (uint8_t)mo, (uint8_t)d,
              (uint8_t)h, (uint8_t)mi, (uint8_t)s);
    return;
  }

  q = p;
  if (parseIntField(q, h, ':') && parseIntField(q, mi, ':') &&
      parseIntField(q, s, 0)) {
    applyTime(now.year, now.month, now.day,
              (uint8_t)h, (uint8_t)mi, (uint8_t)s);
    return;
  }
  Serial.println(F("Bad SET format. Try: SET 2026-12-11 18:45:30"));
}

void handleCommand(char *line) {
  while (*line == ' ') line++;
  if (*line == 0) return;

  char cmd[48];
  strncpy(cmd, line, sizeof(cmd) - 1);
  cmd[sizeof(cmd) - 1] = 0;
  for (char *p = cmd; *p; p++) *p = (char)toupper((unsigned char)*p);

  if (!strncmp(cmd, "SET ", 4) || !strncmp(cmd, "SYNC ", 5)) {
    handleSet(cmd);
    return;
  }
  if (!strcmp(cmd, "?"))       { printStatus(); return; }
  if (!strcmp(cmd, "STAT"))    { printStat(*commandReply); return; }
  if (!strcmp(cmd, "H") || !strcmp(cmd, "HELP")) { printHelp(); return; }
  if (!strcmp(cmd, "PING"))    { return; }   /* ESPHome serial heartbeat */

  if (!strcmp(cmd, "R")) {
    rtcFound = rtcInit();
    lastTickUs = micros();
    Serial.println(rtcFound ? F("DS3231 detected.") : F("No DS3231 found."));
    render();
    return;
  }

  if (!strcmp(cmd, "T")) { displayTest(); return; }

  if (!strncmp(cmd, "HOLR", 4)) {
    const char *p = cmd + 4;
    while (*p == ' ') p++;
    if (*p < '0' || *p > '2' || p[1] != '\0') {
      Serial.println(F("Usage: HOLR 0/1/2 (0 auto, 1 holiday, 2 workday)"));
      return;
    }
    remoteScheduleOverride = (uint8_t)(*p - '0');
    remoteScheduleYear = now.year;
    remoteScheduleMonth = now.month;
    remoteScheduleDay = now.day;
    Serial.print(F("Remote schedule = "));
    Serial.println(remoteScheduleOverride == 1 ? F("holiday") :
                   (remoteScheduleOverride == 2 ? F("workday") : F("auto")));
    forceFull = true;
    if (screenOn) render();
    return;
  }

  if (!strcmp(cmd, "HOL") || !strncmp(cmd, "HOL ", 4)) {
    const char *p = cmd + 3;
    while (*p == ' ') p++;
    festivalTestHoliday = false;   /* manual schedule wins over test mode */
    if (*p == '0')      scheduleOverride = 0;
    else if (*p == '1') scheduleOverride = 1;
    else if (*p == '2') scheduleOverride = 2;
    else                scheduleOverride = (uint8_t)((scheduleOverride + 1) % 3);
    Serial.print(F("Schedule = "));
    if (scheduleOverride == 0)      Serial.print(F("automatic (HOL 0)"));
    else if (scheduleOverride == 1) Serial.print(F("holiday override (HOL 1)"));
    else                            Serial.print(F("workday override (HOL 2)"));
    Serial.print(F("; active = "));
    Serial.println(useHolidaySchedule() ? F("holiday") : F("workday"));
    forceFull = true;
    if (screenOn) render();
    return;
  }

  if (!strncmp(cmd, "FESTTEST", 8)) {
    const char *p = cmd + 8;
    while (*p == ' ') p++;

    if (*p == 0) {
      Serial.print(F("FESTTEST: "));
      if (festivalTestHoliday && sameDate(festivalTestYear,
                                          festivalTestMonth, festivalTestDay)) {
        Serial.print(F("phrase "));
        Serial.print(festivalForce);
        Serial.println(F(" + holiday schedule (today)"));
      } else {
        Serial.println(F("off"));
      }
      return;
    }

    if (!strcmp(p, "OFF") || !strcmp(p, "AUTO") || !strcmp(p, "0")) {
      festivalTestHoliday = false;
      festivalForce = 0;
      festivalSuppressed = false;
      Serial.println(F("FESTTEST off; automatic table/schedule restored."));
      forceFull = true;
      festivalShownId = 0;
      if (screenOn) render();
      return;
    }

    char *end;
    long id = strtol(p, &end, 10);
    while (*end == ' ') end++;
    if (end == p || *end != '\0' || id < 1 || id > FESTIVAL_PHRASE_COUNT) {
      Serial.println(F("Usage: FESTTEST 1..11 / FESTTEST OFF"));
      return;
    }
    festivalForce = (uint8_t)id;
    festivalForceYear = now.year;
    festivalForceMonth = now.month;
    festivalForceDay = now.day;
    festivalSuppressed = false;
    festivalTestHoliday = true;
    festivalTestYear = now.year;
    festivalTestMonth = now.month;
    festivalTestDay = now.day;
    Serial.print(F("FESTTEST: phrase "));
    Serial.print(id);
    Serial.println(F(" + holiday schedule for today. FESTTEST OFF to restore."));
    forceFull = true;
    festivalShownId = 0;
    if (screenOn) render();
    return;
  }

  if (!strncmp(cmd, "FEST", 4)) {
    const char *p = cmd + 4;
    while (*p == ' ') p++;

    if (*p == 0) {
      uint8_t id = activeFestivalPhrase();
      Serial.print(F("Festival: "));
      if (id == 0) {
        if (festivalSuppressed && sameDate(festivalSuppressYear,
                                           festivalSuppressMonth,
                                           festivalSuppressDay))
          Serial.println(F("suppressed today (FEST 0)"));
        else
          Serial.println(F("none today"));
      } else {
        Serial.print(F("phrase "));
        Serial.print(id);
        if (festivalForce && sameDate(festivalForceYear,
                                      festivalForceMonth, festivalForceDay))
          Serial.println(F(" (FEST override)"));
        else
          Serial.println(F(" (offline table)"));
      }
      return;
    }

    if (!strcmp(p, "AUTO")) {
      festivalForce = 0;
      festivalSuppressed = false;
      festivalTestHoliday = false;
      Serial.println(F("Festival: automatic (offline table)."));
    } else if (!strcmp(p, "0") || !strcmp(p, "OFF")) {
      festivalForce = 0;
      festivalSuppressed = true;
      festivalSuppressYear = now.year;
      festivalSuppressMonth = now.month;
      festivalSuppressDay = now.day;
      Serial.println(F("Festival greeting suppressed for today."));
    } else {
      char *end;
      long id = strtol(p, &end, 10);
      while (*end == ' ') end++;
      if (end == p || *end != '\0' || id < 1 || id > FESTIVAL_PHRASE_COUNT) {
        Serial.println(F("Usage: FEST 0..11 / FEST AUTO / FEST"));
        return;
      }
      festivalForce = (uint8_t)id;
      festivalForceYear = now.year;
      festivalForceMonth = now.month;
      festivalForceDay = now.day;
      festivalSuppressed = false;
      Serial.print(F("Festival greeting forced: phrase "));
      Serial.println(id);
    }

    forceFull = true;
    festivalShownId = 0;
    if (screenOn) render();
    return;
  }

  /* temporary diagnostic: measure one full panel scan */
  if (!strcmp(cmd, "M")) {
    uint32_t t0 = micros();
    for (uint8_t i = 0; i < 10; i++) matrix.refresh();
    uint32_t dt = micros() - t0;
    Serial.print(F("refresh_us="));
    Serial.println(dt / 10);
    return;
  }

  if (!strcmp(cmd, "+M")) { addSeconds(60);   lastTickUs = micros(); render(); return; }
  if (!strcmp(cmd, "-M")) { addSeconds(-60);  lastTickUs = micros(); render(); return; }
  if (!strcmp(cmd, "+H")) { addSeconds(3600); lastTickUs = micros(); render(); return; }
  if (!strcmp(cmd, "-H")) { addSeconds(-3600);lastTickUs = micros(); render(); return; }
  if (!strcmp(cmd, "+S")) { addSeconds(1);    lastTickUs = micros(); render(); return; }
  if (!strcmp(cmd, "-S")) { addSeconds(-1);   lastTickUs = micros(); render(); return; }

  if (!strncmp(cmd, "PIR", 3)) {
    const char *p = cmd + 3;
    while (*p == ' ') p++;
    bool newState;
    if (*p == 0) {
      newState = !pirEnabled;                 /* bare PIR toggles */
    } else if (!strcmp(p, "0") || !strcmp(p, "OFF")) {
      newState = false;
    } else if (!strcmp(p, "1") || !strcmp(p, "ON")) {
      newState = true;
    } else {
      Serial.println(F("Usage: PIR 0 (disable) / PIR 1 (enable)"));
      return;
    }

    pirEnabled = newState;
    presenceSeen = false;
    lastPresence = 0;
    savePirSetting();
    forceFull = true;
    if (screenOn) render();
    Serial.print(F("PIR "));
    Serial.println(pirEnabled ? F("enabled.") : F("disabled; status LED is purple."));
    return;
  }

  /* Bare ON, ON ALWAYS and ON KEEP hold the screen on until OFF. */
  if (!strcmp(cmd, "OFF")) {
    alwaysOn = false;
    serialWakeUntil = 0;
    forceFull = true;
    if (screenOn) render();
    Serial.println(F("Always-on hold released; schedule/PIR active."));
    return;
  }

  if (!strncmp(cmd, "ON", 2)) {
    const char *p = cmd + 2;
    while (*p == ' ') p++;

    if (*p == 0 || !strcmp(p, "ALWAYS") || !strcmp(p, "KEEP")) {
      alwaysOn = true;
      serialWakeUntil = 0;
      if (!screenOn) {
        matrix.on();
        screenOn = true;
        forceFull = true;
      }
      render();
      Serial.println(F("Screen held on until OFF."));
      return;
    }

    char *end;
    unsigned long secs = strtoul(p, &end, 10);
    while (*end == ' ') end++;
    if (end == p || *end != '\0' || secs == 0 || secs > 86400UL) {
      Serial.println(F("Usage: ON 1..86400   (or ON / ON ALWAYS)"));
      return;
    }

    alwaysOn = false;
    serialWakeUntil = millis() + (uint32_t)secs * 1000UL;
    if (!screenOn) {
      matrix.on();
      screenOn = true;
      forceFull = true;
    }
    render();
    Serial.print(F("Screen on for "));
    Serial.print(secs);
    Serial.println(F(" s."));
    return;
  }

  if (!strncmp(cmd, "WTHR", 4)) {
    const char *p = cmd + 4;
    while (*p == ' ') p++;
    if (*p == 0) {
      Serial.print(F("Weather code = "));
      Serial.println((unsigned)weatherCode);
      return;
    }
    char *end;
    long code = strtol(p, &end, 10);
    while (*end == ' ') end++;
    if (end == p || *end != '\0' || code < 0 || code > 8) {
      Serial.println(F("Usage: WTHR 0..8"));
      return;
    }
    weatherCode = (uint8_t)code;
    weatherActiveUntil = weatherCode ? millis() + 2000 : 0;
    if (screenOn) render();
    Serial.print(F("Weather = "));
    Serial.println((unsigned)weatherCode);
    return;
  }

  if (!strncmp(cmd, "WIND", 4)) {
    const char *p = cmd + 4;
    while (*p == ' ') p++;
    if (*p == 0) {
      Serial.print(F("Wind = "));
      Serial.print(windSpeedKmh);
      Serial.println(F(" km/h"));
      return;
    }
    char *end;
    long speed = strtol(p, &end, 10);
    while (*end == ' ') end++;
    if (end == p || *end != '\0' || speed < -100 || speed > 100) {
      Serial.println(F("Usage: WIND -100..100 (km/h)"));
      return;
    }
    windSpeedKmh = (int16_t)speed;
    Serial.print(F("Wind = "));
    Serial.print(windSpeedKmh);
    Serial.println(F(" km/h"));
    return;
  }

  if (!strncmp(cmd, "DIM", 3)) {
    const char *p = cmd + 3;
    while (*p == ' ') p++;
    char *end;
    long whole = strtol(p, &end, 10);
    if (end == p) {
      Serial.println(F("Usage: DIM 0.1..10.0"));
      return;
    }
    long tenths = whole * 10;
    if (*end == '.') {
      end++;
      if (*end >= '0' && *end <= '9') {
        tenths += *end - '0';
        end++;
      }
    }
    while (*end == ' ') end++;
    if (*end != '\0') {
      Serial.println(F("Usage: DIM 0.1..10.0"));
      return;
    }
    if (tenths < 1)   tenths = 1;    /* 0.1 is the practical floor */
    if (tenths > 100) tenths = 100;
    brightness = (uint8_t)tenths;
    Serial.print(F("Brightness = ")); printBrightness();
    render();
    return;
  }

  Serial.println(F("Unknown command. Type H for help."));
}

void pollPort(Stream &port, bool fromEsp) {
  while (port.available() > 0) {
    char c = (char)port.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cmdLine[cmdLen] = 0;
      if (fromEsp && cmdLen > 0) {
        espBridgeLastMs = millis();
        espFound = true;   /* ESPHome does not answer AT; a command proves it is there */
      }
      commandReply = fromEsp ? (Stream *)&Serial1 : (Stream *)&Serial;
      handleCommand(cmdLine);
      commandReply = &Serial;
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdLine) - 1) {
      cmdLine[cmdLen++] = c;
    }
  }
}

void pollSerial() {
  pollPort(Serial, false);    /* USB serial monitor */
  pollPort(Serial1, true);    /* ESP-01S WiFi bridge (D18/D19) */
}

/* Optional ESP-01S presence probe.  The module may run the stock AT firmware
 * at 115200 baud on Serial1 (Mega TX1=D18, RX1=D19).  ESPHome does not answer
 * AT, so a custom/ESPHome bridge is detected when any Serial1 command arrives
 * (see pollPort) and the ESP status pixel turns off then. */
#if ESP_PROBE
static bool espProbe() {
  pinMode(19, INPUT_PULLUP);
  Serial1.begin(115200);
  delay(20);
  while (Serial1.available()) Serial1.read();
  Serial1.print(F("AT\r\n"));

  uint32_t start = millis();
  bool sawO = false;
  while ((uint32_t)(millis() - start) < 500) {
    while (Serial1.available()) {
      char c = (char)Serial1.read();
      if (c == 'O' || c == 'o') {
        sawO = true;
      } else if ((c == 'K' || c == 'k') && sawO) {
        espActiveUntil = millis() + 1000;
        return true;
      } else {
        sawO = false;
      }
    }
  }
  return false;
}
#endif

/* ------------------------------- Arduino --------------------------------- */
void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial1.begin(ESP_BAUD);   /* ESP-01S bridge: ON n commands arrive here too */
  randomSeed((unsigned long)micros() ^ 0xA5A5UL);

  pinMode(PIR_PIN, INPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  loadPirSetting();
  loadRtcPowerFlag();

  /* The Mega's yellow "L" LED sits on D13.  The bootloader can leave the pin
   * pulled up, so the LED may stay dimly lit; drive it low to keep it off. */
  pinMode(LED13_PIN, OUTPUT);
  digitalWrite(LED13_PIN, LOW);

#if ESP_PROBE
  espFound = espProbe();
#endif

  matrix.begin();
  matrix.fillScreen(0);
  matrix.off();
  screenOn = false;

  now = buildTime();
  addSeconds(BUILD_TIME_OFFSET_SEC);
  lastTickUs = micros();

  Wire.begin();
  Wire.setClock(100000);
  rtcFound = rtcInit();
  lastTickUs = micros();

  Serial.println();
  Serial.println(F("LED_Clock ready. Type H for commands."));
  Serial.print(F("Time source: "));
  Serial.println(rtcFound ? F("DS3231 RTC") : F("Mega millis"));
  Serial.print(F("PIR: "));
  Serial.println(pirEnabled ? F("enabled") : F("disabled"));
  printDateTime(now);

  if (scheduledOn()) {
    matrix.on();
    screenOn = true;
    forceFull = true;
    render();
  }
}

void loop() {
  pollSerial();

  /* PIR is high while motion is detected; keep a 30 s software timer so the
   * screen stays on for a while after the person stops moving. */
  bool pirNowActive = pirEnabled && digitalRead(PIR_PIN) == HIGH;
  if (pirNowActive) {
    lastPresence = millis();
    presenceSeen = true;
  }
  if (buttonPressed()) {
    lastButton = millis();
    buttonSeen = true;
  }

  bool active = alwaysOn
             || scheduledOn()
             || serialWakeRemainingMs() > 0
             || (pirEnabled && presenceSeen && (uint32_t)(millis() - lastPresence) < WAKE_MS)
             || (buttonSeen   && (uint32_t)(millis() - lastButton)   < WAKE_MS);

  if (active && !screenOn) {
    matrix.on();
    screenOn = true;
    forceFull = true;          /* rebuild the whole frame after being dark */
    festivalCycleStart = millis();
    festivalShownId = 0;
    festivalShownPhase = 0;
    festivalShownPage = 0;
  } else if (!active && screenOn) {
    matrix.off();
    screenOn = false;
  }

  uint32_t interval = rtcFound ? 1000000UL
                               : (uint32_t)(1000000L + (int32_t)DRIFT_PPM);
  uint32_t nowUs = micros();
  uint32_t elapsed = nowUs - lastTickUs;

  if (elapsed >= interval) {
    uint32_t steps = elapsed / interval;
    lastTickUs += steps * interval;

    if (rtcFound) {
      DateTime r;
      if (rtcRead(r)) {
        now = r;
      } else {
        addSeconds((int32_t)steps);
      }
    } else {
      addSeconds((int32_t)steps);
    }
  }

  /* DS3231 updates its temperature every 64 s; polling every 5 s is plenty
   * and avoids adding an I2C read to every loop pass. */
  if (rtcFound &&
      (lastTemperatureMs == 0 || (uint32_t)(millis() - lastTemperatureMs) >= 5000)) {
    temperatureValid = rtcReadTemperatureC(temperatureC);
    lastTemperatureMs = millis();
  }

  if (screenOn) {
    render();
    matrix.refresh();
  }
}
