/* Built-in offline festival dates, 2026-2030.
 *
 * phrase: 1 元旦快乐, 2 春节快乐, 3 端午快乐,
 *         4 中秋快乐, 5 国庆快乐, 6 劳动快乐,
 *         7 测试内容, 8 圣诞快乐,
 *         9 生日快乐 (1/1), 10 生日快乐 (1/2),
 *         11 生日快乐 (1/3).
 *
 * FESTIVALS[] stores one date per festival occurrence (2026-2030).  The
 * sketch's FESTIVAL_WINDOW_BEFORE_DAYS / AFTER_DAYS can widen each entry's
 * greeting window (0 = day only); whole official holidays are instead covered
 * by HOLIDAY_SPANS[] below, and Home Assistant only sends the HOLR schedule
 * hint (it does not send greeting ids).
 *
 * Birthday entries (phrase 9..11) are matched by exact date and take priority
 * over the other festival entries and the holiday spans (so 1/1-1/3 can show
 * birthdays even though they overlap New Year).
 *
 * Lunar dates must be refreshed after 2030 (or supplied by HA every year).
 */
#ifndef FESTIVAL_DATA_H
#define FESTIVAL_DATA_H

struct FestivalDate {
  uint16_t year;
  uint8_t  month;
  uint8_t  day;
  uint8_t  phrase;      /* 1..11 (7 is the test page; 9..11 birthday) */
};

static const FestivalDate FESTIVALS[] PROGMEM = {
  /* 2026 */
  {2026,  1,  1, 1},   /* 元旦 */
  {2026,  2, 17, 2},   /* 春节 */
  {2026,  5,  1, 6},   /* 劳动节 */
  {2026,  6, 19, 3},   /* 端午 */
  {2026,  9, 25, 4},   /* 中秋 */
  {2026, 10,  1, 5},   /* 国庆 */
  {2026,  1,  1,  9},   /* 生日 1/1 */
  {2026,  1,  2, 10},   /* 生日 1/2 */
  {2026,  1,  3, 11},   /* 生日 1/3 */
  {2026, 12, 25, 8},   /* 圣诞 */
  /* 2027 */
  {2027,  1,  1, 1},
  {2027,  2,  6, 2},
  {2027,  5,  1, 6},
  {2027,  6,  9, 3},
  {2027,  9, 15, 4},
  {2027, 10,  1, 5},
  {2027,  1,  1,  9},   /* 生日 1/1 */
  {2027,  1,  2, 10},   /* 生日 1/2 */
  {2027,  1,  3, 11},   /* 生日 1/3 */
  {2027, 12, 25, 8},
  /* 2028 */
  {2028,  1,  1, 1},
  {2028,  1, 26, 2},
  {2028,  5,  1, 6},
  {2028,  5, 28, 3},
  {2028, 10,  1, 5},
  {2028, 10,  3, 4},
  {2028,  1,  1,  9},   /* 生日 1/1 */
  {2028,  1,  2, 10},   /* 生日 1/2 */
  {2028,  1,  3, 11},   /* 生日 1/3 */
  {2028, 12, 25, 8},
  /* 2029 */
  {2029,  1,  1, 1},
  {2029,  2, 13, 2},
  {2029,  5,  1, 6},
  {2029,  6, 16, 3},
  {2029,  9, 22, 4},
  {2029, 10,  1, 5},
  {2029,  1,  1,  9},   /* 生日 1/1 */
  {2029,  1,  2, 10},   /* 生日 1/2 */
  {2029,  1,  3, 11},   /* 生日 1/3 */
  {2029, 12, 25, 8},
  /* 2030 */
  {2030,  1,  1, 1},
  {2030,  2,  3, 2},
  {2030,  5,  1, 6},
  {2030,  6,  5, 3},
  {2030,  9, 12, 4},
  {2030, 10,  1, 5},
  {2030,  1,  1,  9},   /* 生日 1/1 */
  {2030,  1,  2, 10},   /* 生日 1/2 */
  {2030,  1,  3, 11},   /* 生日 1/3 */
  {2030, 12, 25, 8},
};

#define FESTIVAL_TABLE_COUNT (sizeof(FESTIVALS) / sizeof(FESTIVALS[0]))

/* Official holiday spans.  These are used for BOTH:
 *   - the on/off schedule (whole span is a holiday), and
 *   - the greeting (the same phrase is shown for every day of the span).
 *
 * phrase = 0 means "holiday schedule, but no greeting" (e.g. Qingming).
 * 2026 and 2027 are from the State Council notices:
 *   2026: https://www.gov.cn/zhengce/zhengceku/202511/content_7047091.htm
 *   2027: https://www.gov.cn/zhengce/content/202611/content_7085101.htm
 * 2028-2030 have no published official arrangement yet, so this table stops
 * at 2027; those years fall back to the festival-day table + weekend rule. */
struct HolidaySpan {
  uint16_t startYear;
  uint8_t  startMonth;
  uint8_t  startDay;
  uint16_t endYear;
  uint8_t  endMonth;
  uint8_t  endDay;
  uint8_t  phrase;
};

struct WorkdayException {
  uint16_t year;
  uint8_t  month;
  uint8_t  day;
};

static const HolidaySpan HOLIDAY_SPANS[] PROGMEM = {
  /* 2026 */
  {2026,  1,  1, 2026,  1,  3, 1},   /* 元旦 */
  {2026,  2, 15, 2026,  2, 23, 2},   /* 春节 */
  {2026,  4,  4, 2026,  4,  6, 0},   /* 清明，只放假，无祝福 */
  {2026,  5,  1, 2026,  5,  5, 6},   /* 劳动 */
  {2026,  6, 19, 2026,  6, 21, 3},   /* 端午 */
  {2026,  9, 25, 2026,  9, 27, 4},   /* 中秋 */
  {2026, 10,  1, 2026, 10,  7, 5},   /* 国庆 */
  /* 2027 */
  {2027,  1,  1, 2027,  1,  3, 1},
  {2027,  2,  5, 2027,  2, 13, 2},
  {2027,  4,  3, 2027,  4,  5, 0},
  {2027,  5,  1, 2027,  5,  5, 6},
  {2027,  6,  9, 2027,  6,  9, 3},
  {2027,  9, 15, 2027,  9, 15, 4},
  {2027, 10,  1, 2027, 10,  7, 5},
};

#define HOLIDAY_SPAN_COUNT (sizeof(HOLIDAY_SPANS) / sizeof(HOLIDAY_SPANS[0]))

/* Weekend days that are officially workdays (调休上班).  These override the
 * weekend rule and a holiday span for schedule/greeting purposes. */
static const WorkdayException WORKDAY_EXCEPTIONS[] PROGMEM = {
  /* 2026 */
  {2026,  1,  4},
  {2026,  2, 14},
  {2026,  2, 28},
  {2026,  5,  9},
  {2026,  9, 20},
  {2026, 10, 10},
  /* 2027 */
  {2027,  1, 31},
  {2027,  2, 14},
  {2027,  5,  8},
  {2027,  9, 26},
  {2027, 10,  9},
};

#define WORKDAY_EXCEPTION_COUNT \
  (sizeof(WORKDAY_EXCEPTIONS) / sizeof(WORKDAY_EXCEPTIONS[0]))

#endif
