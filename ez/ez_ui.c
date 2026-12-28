/*
 * EasySA: replaces ui.c in the EasySA build (make EASY=1).
 *
 * The jog, touch, touch calibration, DFU and the small helpers the rest of the
 * firmware calls are taken from ui.c (Copyright (c) 2014-2015 TAKAHASHI Tomohiro,
 * 2020-2022 Erik Kaashoek). The menu functions the console and sa_core.c call
 * do nothing here: EasySA draws its own screens (ez_screens.c).
 *
 * Modified 2026-12-14 by AvToDj84 (FPV-SA-EU, 0.28 FPV/EU): FPV drones and GNSS
 * band lists, peak names after FPV channels, GNSS signals and Belgian / Dutch
 * allocations; amateur bands, DAB+ and the IARU region removed.
 *
 * GPL v3 or later, same as the tinySA firmware.
 */
#include "ch.h"
#include "hal.h"
#include "chprintf.h"
#include "nanovna.h"
#include <string.h>
#include <math.h>
#include "ez_screens.h"
#include "ez_touchcal.h"
#include "fw_update.h"

#pragma GCC push_options
#pragma GCC optimize ("Os")

#define EZ_VERSION "0.28"

//==============================================================================
// What the rest of the firmware expects from ui.c
//==============================================================================
uistat_t uistat = {
 current_trace: 0,
 lever_mode: LM_MARKER,
 marker_delta: FALSE,
 marker_noise: FALSE,
 marker_tracking : FALSE,
 auto_center_marker : FALSE,
 text : "",
};

volatile uint8_t operation_requested = OP_NONE;
volatile uint8_t break_execute = false;
volatile uint8_t abort_enabled = false;
uint8_t menu_current_level = 0;
char kp_buf[64];
char range_text[20];
char low_level_help_text[12] = "-76..-6";
float nf_gain;
bool sd_repeat;
#ifdef __SD_FILE_BROWSER__
char sd_preset_path[FF_LFN_BUF] = {0};
#endif
const char * const averageText[] = { "OFF", "MINH", "MAXH", "MAXD", " AVER4", "A16", "AVER", "QUASI", "TABLE", "DECONV"};
const char * const unit_string[MAX_UNIT_TYPE*2] = { "dBm", "dBmV", "dB"S_MICRO"V", "RAW", "Vrms", "Vpp", "W", "dBV",
                                                    "dB",  "dB",   "dB",           "RAW", "Vrms", "Vpp", "W", "dB" };
// main.c pushes these when it starts in an output mode; EasySA has no menus
const menuitem_t menu_mode[1];
const menuitem_t menu_lowoutputmode[1];
const menuitem_t menu_highoutputmode[1];

extern bool dirty;
static void ez_redraw(void);
static volatile bool ez_dirty = true;   // the screen must be drawn again

void menu_invoke(int item)                       { (void)item; }
void menu_move_top(void)                         { }
void menu_push_lowoutput(void)                   { }
void menu_push_submenu(const menuitem_t *s)      { (void)s; }
void set_numeric_value(void)                     { }
void refresh_sweep_menu(int i)                   { (void)i; }
int  current_menu_is_form(void)                  { return false; }
void draw_menu(void)                             { ez_dirty = true; }
void draw_menu_mask(uint32_t mask)               { (void)mask; ez_dirty = true; }
void draw_cal_status(void)                       { }
void ui_mode_menu(void)                          { ez_dirty = true; }
void ui_mode_normal(void)                        { ez_dirty = true; }
// The classic graph never draws: EasySA owns the whole screen
bool isFullScreenMode(void)                      { return true; }

void ui_set_keypad_text(const char *text)
{
  plot_printf(kp_buf, sizeof(kp_buf), "%s", text);
}

void ui_measure(int m, int argc, char *argv[])
{
  (void)m; (void)argc; (void)argv;
  shell_printf("measure: not in EasySA, use the original tinySA firmware\r\n");
}

void save_csv(uint8_t mask) { (void)mask; }


// Called by the self test: back to the mode's defaults
void menu_autosettings_cb(int item, uint16_t data)
{
  (void)item; (void)data;
  reset_settings(setting.mode);
  markers_reset();
  dirty = true;
  ez_dirty = true;
}

#ifdef __UI_OFF__
bool ui_off = false;
volatile bool ui_on_notice = false;

static void ui_off_line(const char *s, int line)
{
  int w = 0;
  for (const char *p = s; *p; p++)
    w += wFONT_GET_WIDTH(*p);
  ili9341_drawstring_10x14(s, (LCD_WIDTH - w)/2, (LCD_HEIGHT - wFONT_GET_HEIGHT)/2 + line*2*wFONT_STR_HEIGHT);
}

// "ui off" from a computer program (the EasySA App, the tinySA-App): EasySA steps
// aside and says so; a touch, the jog or "ui on" brings it back, in the main menu
// (the program may have changed the mode, the RBW, ...)
static void show_now(const char *title, const char *big0, const char *big1, const char *text, const char *key);
static bool ui_back;

void set_ui(bool on)
{
  if (on == !ui_off)
    return;
  if (on) {
    ui_off = false;
    ui_on_notice = true;
    ui_back = true;
    ez_dirty = true;
    return;
  }
  show_now("REMOTE", "Controlled by the computer", NULL,
           "A program on the computer uses the tinySA. Touch the screen or press the jog "
           "to use it here again.", NULL);
  ui_off = true;
}

void set_ui_text(char *text)
{
  int w = 0;
  for (char *p = text; *p; p++) {
    if ((uint8_t)*p > '~')
      *p = '?';
    w += wFONT_GET_WIDTH(*p);
    if (w > LCD_WIDTH) {
      *p = 0;
      break;
    }
  }
  ui_off = false;
  set_ui(false);
  ui_off_line(text, 1);
}
#endif

void drawMessageBox(const char *header, char *text, uint32_t delay)
{
#ifdef __UI_OFF__
  if (ui_off) {
    shell_printf("%s: %s\r\n", header, text);
    return;
  }
#endif
  int x = (LCD_WIDTH-MESSAGE_BOX_WIDTH)/2, y = LCD_HEIGHT/2-40;
  ili9341_set_background(LCD_MENU_COLOR);
  ili9341_fill(x, y, MESSAGE_BOX_WIDTH, 60);
  ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
  ili9341_drawstring_7x13(header, x + 10, y + 5);
  ili9341_set_background(LCD_FG_COLOR);
  ili9341_fill(x + 3, y + bFONT_STR_HEIGHT + 8, MESSAGE_BOX_WIDTH - 6, 60 - bFONT_STR_HEIGHT - 8 - 3);
  ili9341_set_foreground(LCD_BG_COLOR);
  ili9341_drawstring_7x13(text, x + 20, y + bFONT_STR_HEIGHT + 8 + 14);
  chThdSleepMilliseconds(delay);
  ez_dirty = true;
}

// Also used by "reset dfu"
void enter_dfu(void)
{
  ili9341_set_foreground(LCD_FG_COLOR);
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_clear_screen();
  ili9341_drawstring_7x13("DFU: Device Firmware Update Mode\n"
                          "To exit DFU mode, please reset device yourself.", 5, 5);
  *((unsigned long *)BOOT_FROM_SYTEM_MEMORY_MAGIC_ADDRESS) = BOOT_FROM_SYTEM_MEMORY_MAGIC;
  NVIC_SystemReset();
}

//==============================================================================
// Jog (from ui.c)
//==============================================================================
#define NO_EVENT                    0
#define EVT_BUTTON_SINGLE_CLICK     0x01
#define EVT_BUTTON_DOWN_LONG        0x04
#define EVT_UP                      0x10
#define EVT_DOWN                    0x20
#define EVT_REPEAT                  0x40

#define BUTTON_DOWN_LONG_TICKS      MS2ST(500)
#define BUTTON_REPEAT_TICKS         MS2ST( 40)
#define BUTTON_DEBOUNCE_TICKS       MS2ST(  2)

#define BIT_UP1     3
#define BIT_PUSH    2
#define BIT_DOWN1   1

#define READ_PORT() palReadPort(GPIOA)
#define BUTTON_MASK 0b1110

static uint16_t last_button = 0b0000;
static uint32_t last_button_down_ticks;
static uint32_t last_button_repeat_ticks;

int btn_side(void)
{
  uint16_t cur_button = READ_PORT() & BUTTON_MASK;
  if (cur_button & (1<<BIT_UP1) || cur_button & (1<<BIT_DOWN1))
    return true;
  return false;
}

static int btn_check(void)
{
  systime_t ticks;
  shell_run_pending(true);
#ifdef __WATCHDOG__
  wdgReset(&WDGD1);
#endif
  while(TRUE){
    ticks = chVTGetSystemTimeX();
    if(ticks - last_button_down_ticks > BUTTON_DEBOUNCE_TICKS)
      break;
    chThdSleepMilliseconds(10);
  }
  int status = 0;
  uint16_t cur_button = READ_PORT() & BUTTON_MASK;
  uint16_t button_set = (last_button ^ cur_button) & cur_button;
  last_button_down_ticks = ticks;
  last_button = cur_button;

  if (button_set & (1<<BIT_PUSH))
    status |= EVT_BUTTON_SINGLE_CLICK;
  if (button_set & (1<<BIT_UP1))
    status |= (config.flip ? EVT_DOWN : EVT_UP);
  if (button_set & (1<<BIT_DOWN1))
    status |= (config.flip ? EVT_UP : EVT_DOWN);
  return status;
}

static int btn_wait_release(void)
{
  while (TRUE) {
#ifdef __WATCHDOG__
    wdgReset(&WDGD1);
#endif
    systime_t ticks = chVTGetSystemTimeX();
    systime_t dt = ticks - last_button_down_ticks;
    chThdSleepMilliseconds(1);
    uint16_t cur_button = READ_PORT() & BUTTON_MASK;
    uint16_t changed = last_button ^ cur_button;
    if (dt >= BUTTON_DOWN_LONG_TICKS && (cur_button & (1<<BIT_PUSH)))
      return EVT_BUTTON_DOWN_LONG;
    else if (changed & (1<<BIT_PUSH)) {
      last_button = cur_button;
      last_button_down_ticks = ticks;
      return EVT_BUTTON_SINGLE_CLICK;
    }
    if (changed) {
      last_button = cur_button;
      last_button_down_ticks = ticks;
      return 0;
    }
    if (dt > BUTTON_DOWN_LONG_TICKS &&
      ticks - last_button_repeat_ticks > BUTTON_REPEAT_TICKS) {
      int status = 0;
      if (cur_button & (1<<BIT_DOWN1))
        status |= (config.flip ? EVT_UP: EVT_DOWN) | EVT_REPEAT;
      if (cur_button & (1<<BIT_UP1))
        status |= (config.flip ? EVT_DOWN:EVT_UP) | EVT_REPEAT;
      last_button_repeat_ticks = ticks;
      return status;
    }
  }
}

//==============================================================================
// Touch (software touch module from ui.c)
//==============================================================================
#define EVT_TOUCH_NONE     0
#define EVT_TOUCH_DOWN     1
#define EVT_TOUCH_PRESSED  2
#define EVT_TOUCH_RELEASED 3

#define TOUCH_INTERRUPT_ENABLED   1
static uint8_t touch_status_flag = 0;
static int8_t last_touch_status = EVT_TOUCH_NONE;
static int16_t last_touch_x;
static int16_t last_touch_y;

#define TOUCH_X_N 3
#define TOUCH_Y_N 4
static int touch_measure_y(void)
{
  palClearPad(GPIOB, GPIOB_XN);
  palSetPadMode(GPIOA, GPIOA_YP, PAL_MODE_INPUT_ANALOG);
  uint32_t v = 0, cnt = 1<<TOUCH_Y_N;
  do{v+=adc_single_read(ADC_TOUCH_Y);}while(--cnt);
  return v>>TOUCH_Y_N;
}

static int touch_measure_x(void)
{
  palSetPad(GPIOB, GPIOB_YN);
  palClearPad(GPIOA, GPIOA_YP);
  palSetPadMode(GPIOB, GPIOB_YN, PAL_MODE_OUTPUT_PUSHPULL);
  palSetPadMode(GPIOA, GPIOA_YP, PAL_MODE_OUTPUT_PUSHPULL);
  palSetPadMode(GPIOB, GPIOB_XN, PAL_MODE_INPUT);
  palSetPadMode(GPIOA, GPIOA_XP, PAL_MODE_INPUT_ANALOG);
  uint32_t v = 0, cnt = 1<<TOUCH_X_N;
  do{v+=adc_single_read(ADC_TOUCH_X);}while(--cnt);
  return v>>TOUCH_X_N;
}

static inline int touch_status(void)
{
#ifdef __WATCHDOG__
  wdgReset(&WDGD1);
#endif
  return adc_single_read(ADC_TOUCH_Y) > TOUCH_THRESHOLD;
}

static void touch_prepare_sense(void)
{
  palSetPadMode(GPIOB, GPIOB_YN, PAL_MODE_INPUT);
  palSetPadMode(GPIOA, GPIOA_YP, PAL_MODE_INPUT_PULLDOWN);
  palSetPad(GPIOB, GPIOB_XN);
  palSetPad(GPIOA, GPIOA_XP);
  palSetPadMode(GPIOB, GPIOB_XN, PAL_MODE_OUTPUT_PUSHPULL);
  palSetPadMode(GPIOA, GPIOA_XP, PAL_MODE_OUTPUT_PUSHPULL);
}

static void touch_start_watchdog(void)
{
  if (touch_status_flag&TOUCH_INTERRUPT_ENABLED) return;
  touch_status_flag^=TOUCH_INTERRUPT_ENABLED;
  adc_start_analog_watchdog();
#ifdef __REMOTE_DESKTOP__
  remote_mouse_down = 0;
#endif
}
static void touch_stop_watchdog(void)
{
  if (!(touch_status_flag&TOUCH_INTERRUPT_ENABLED)) return;
  touch_status_flag^=TOUCH_INTERRUPT_ENABLED;
  adc_stop_analog_watchdog();
}

static const GPTConfig gpt3cfg = {
  20,     // 200Hz timer clock. 200/10 = 20Hz touch check
  NULL,
  0x0020, // CR2:MMS=02 to output TRGO
  0
};

static void touch_init(void){
  touch_prepare_sense();
#ifdef TINYSA4
  gptStart(&GPTD1, &gpt3cfg);
  gptStartContinuous(&GPTD1, 10);
#else
  gptStart(&GPTD3, &gpt3cfg);
  gptStartContinuous(&GPTD3, 10);
#endif
  touch_start_watchdog();
}

static int touch_check(void)
{
  shell_run_pending(true);
#ifdef TINYSA4
  if (setting.lock_display)
    return EVT_TOUCH_NONE;
#endif
  touch_stop_watchdog();

  int stat = touch_status();
  if (stat) {
    int y = touch_measure_y();
    int x = touch_measure_x();
    touch_prepare_sense();
    if (touch_status())
    {
      last_touch_x = x;
      last_touch_y = y;
    }
#ifdef __REMOTE_DESKTOP__
    remote_mouse_down = 0;
  } else {
    stat = remote_mouse_down == 1;
#endif
  }
  if (stat != last_touch_status) {
    last_touch_status = stat;
    return stat ? EVT_TOUCH_PRESSED : EVT_TOUCH_RELEASED;
  }
  return stat ? EVT_TOUCH_DOWN : EVT_TOUCH_NONE;
}

void touch_set(int16_t x, int16_t y) {
  last_touch_x = x;
  last_touch_y = y;
}

static void touch_wait_release(void)
{
  while (touch_check() != EVT_TOUCH_NONE)
    chThdSleepMilliseconds(20);
}

static inline void touch_wait_released(void)
{
  while (touch_check() != EVT_TOUCH_RELEASED)
    ;
}

#define CALIBRATION_OFFSET 16
#define TOUCH_MARK_W        9
#define TOUCH_MARK_H        9
#define TOUCH_MARK_X        4
#define TOUCH_MARK_Y        4
static const uint8_t touch_bitmap[]={
  _BMP16(0b0000100000000000),
  _BMP16(0b0100100100000000),
  _BMP16(0b0010101000000000),
  _BMP16(0b0000100000000000),
  _BMP16(0b1111011110000000),
  _BMP16(0b0000100000000000),
  _BMP16(0b0010101000000000),
  _BMP16(0b0100100100000000),
  _BMP16(0b0000100000000000),
};

// A line of text in the 7x13 font, centred
static void cal_line(int y, const char *fmt, int a, int b)
{
  char t[48];
  plot_printf(t, sizeof t, fmt, a, b);
  ili9341_drawstring_7x13(t, (LCD_WIDTH - (int)strlen(t) * 7) / 2, y);
}

// One mark: the cross at (x, y), what to touch and how far along. The text stays
// clear of the middle, where the fifth mark is.
static void getTouchPoint(int x, int y, int step, int steps, const char *name, int16_t *data) {
  ili9341_set_foreground(LCD_FG_COLOR);
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_clear_screen();
  ili9341_blitBitmap(x - TOUCH_MARK_X, y - TOUCH_MARK_Y, TOUCH_MARK_W, TOUCH_MARK_H, touch_bitmap);
  cal_line(LCD_HEIGHT/2 + 40, "TOUCH CALIBRATION: %d OF %d", step, steps);
  {
    char t[40];
    plot_printf(t, sizeof t, "TOUCH THE CROSS %s", name);
    ili9341_drawstring_7x13(t, (LCD_WIDTH - (int)strlen(t) * 7) / 2, LCD_HEIGHT/2 + 60);
  }
  touch_wait_released();
  data[0] = last_touch_x;
  data[1] = last_touch_y;
}

// Five marks: the four corners and the middle. A least squares line per axis
// (ez_touchcal.c) gives the firmware's four calibration values; if a touch lands
// more than EZ_TOUCHCAL_MAX_ERR pixels from its mark, nothing is saved.
#define EZ_TOUCHCAL_MAX_ERR 12
void touch_cal_exec(void)
{
  static const struct { int16_t x, y; const char *name; } mark[5] = {
    {CALIBRATION_OFFSET, CALIBRATION_OFFSET, "UPPER LEFT"},
    {LCD_WIDTH - 1 - CALIBRATION_OFFSET, CALIBRATION_OFFSET, "UPPER RIGHT"},
    {LCD_WIDTH - 1 - CALIBRATION_OFFSET, LCD_HEIGHT - 1 - CALIBRATION_OFFSET, "LOWER RIGHT"},
    {CALIBRATION_OFFSET, LCD_HEIGHT - 1 - CALIBRATION_OFFSET, "LOWER LEFT"},
    {LCD_WIDTH / 2, LCD_HEIGHT / 2, "IN THE MIDDLE"},
  };
  int16_t raw[5][2], target[5][2], cal[4];
  for (int i = 0; i < 5; i++) {
    getTouchPoint(mark[i].x, mark[i].y, i + 1, 5, mark[i].name, raw[i]);
    // touch_position() flips after the calibration: the targets are before the flip
    target[i][0] = config.flip ? LCD_WIDTH - 1 - mark[i].x : mark[i].x;
    target[i][1] = config.flip ? LCD_HEIGHT - 1 - mark[i].y : mark[i].y;
  }
  float err = ez_touchcal_fit(5, raw, target, LCD_WIDTH, LCD_HEIGHT, CALIBRATION_OFFSET, cal);
  ili9341_set_foreground(LCD_FG_COLOR);
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_clear_screen();
  if (err >= 0 && err <= EZ_TOUCHCAL_MAX_ERR) {
    for (int i = 0; i < 4; i++) config.touch_cal[i] = cal[i];
    config_save();
    cal_line(LCD_HEIGHT/2 - 16, "TOUCH CALIBRATION SAVED", 0, 0);
    cal_line(LCD_HEIGHT/2 + 4, "LARGEST ERROR %d PIXELS", (int)(err + 0.5f), 0);
  } else {
    cal_line(LCD_HEIGHT/2 - 16, "NOT SAVED: A TOUCH MISSED ITS CROSS", 0, 0);
    cal_line(LCD_HEIGHT/2 + 4, "THE OLD CALIBRATION STAYS. TRY AGAIN", 0, 0);
  }
  chThdSleepMilliseconds(2000);
  ez_dirty = true;
}

void touch_position(int *x, int *y)
{
#ifdef __REMOTE_DESKTOP__
  if (remote_mouse_down) {
    *x = last_touch_x;
    *y = last_touch_y;
    return;
  }
#endif
  int tx = ((LCD_WIDTH-1-CALIBRATION_OFFSET)*(last_touch_x - config.touch_cal[0]) + CALIBRATION_OFFSET * (config.touch_cal[2] - last_touch_x)) / (config.touch_cal[2] - config.touch_cal[0]);
  if (tx<0) tx = 0; else if (tx>=LCD_WIDTH ) tx = LCD_WIDTH -1;
  int ty = ((LCD_HEIGHT-1-CALIBRATION_OFFSET)*(last_touch_y - config.touch_cal[1]) + CALIBRATION_OFFSET * (config.touch_cal[3] - last_touch_y)) / (config.touch_cal[3] - config.touch_cal[1]);
  if (ty<0) ty = 0; else if (ty>=LCD_HEIGHT) ty = LCD_HEIGHT-1;
  if (config.flip) {
    tx = LCD_WIDTH - 1 - tx;
    ty = LCD_HEIGHT - 1 - ty;
  }
  *x = tx;
  *y = ty;
}

void touch_draw_test(void)
{
  int x0, y0;
  int x1, y1;
  ili9341_set_foreground(LCD_FG_COLOR);
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_clear_screen();
  ili9341_drawstring("TOUCH PANEL, DRAW LINES, PRESS BUTTON TO FINISH", OFFSETX, LCD_HEIGHT - FONT_GET_HEIGHT);
  while (touch_check() != EVT_TOUCH_PRESSED)
    ;
  do {
    if (touch_check() == EVT_TOUCH_PRESSED){
      touch_position(&x0, &y0);
      do {
        chThdSleepMilliseconds(50);
        touch_position(&x1, &y1);
        ili9341_line(x0, y0, x1, y1);
        x0 = x1;
        y0 = y1;
      } while (touch_check() != EVT_TOUCH_RELEASED);
    }
  } while (!(btn_check() & EVT_BUTTON_SINGLE_CLICK));
  ez_dirty = true;
}

void wait_user(void)
{
  touch_wait_released();
}

int check_touched(void)
{
  return touch_check() == EVT_TOUCH_RELEASED;
}

// Jog interrupt (from ui.c)
static void extcb1(EXTDriver *extp, expchannel_t channel)
{
  (void)extp;
#ifdef  __USE_SD_CARD__
  if (channel == 12)
    SD_PowerOff();
#endif
  if (channel < 9) {
    operation_requested|=OP_LEVER;
    break_execute = true;
  }
}

static const EXTConfig extcfg = {
  {
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_RISING_EDGE | EXT_CH_MODE_AUTOSTART | EXT_MODE_GPIOA, extcb1},
    {EXT_CH_MODE_RISING_EDGE | EXT_CH_MODE_AUTOSTART | EXT_MODE_GPIOA, extcb1},
    {EXT_CH_MODE_RISING_EDGE | EXT_CH_MODE_AUTOSTART | EXT_MODE_GPIOA, extcb1},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
#ifdef __WAIT_CTS_WHILE_SLEEPING__
    {EXT_CH_MODE_RISING_EDGE | EXT_CH_MODE_AUTOSTART | EXT_MODE_GPIOB, extcb1},
#else
    {EXT_CH_MODE_DISABLED, NULL},
#endif
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
#ifdef  __USE_SD_CARD__
    {EXT_CH_MODE_RISING_EDGE | EXT_CH_MODE_AUTOSTART | EXT_MODE_GPIOB, extcb1},
#else
    {EXT_CH_MODE_DISABLED, NULL},
#endif
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL},
    {EXT_CH_MODE_DISABLED, NULL}
  }
};

void handle_touch_interrupt(void)
{
  operation_requested|= OP_TOUCH;
}

//==============================================================================
// EasySA
//==============================================================================
static ez_model_t M;
static uint8_t ez_screen = EZ_SCR_MENU;
static uint8_t ez_theme = 0;
static uint8_t menu_sel;
static uint8_t dfu_armed;            // Settings: the first press on Firmware update arms it

// Text for the current frame (model strings point in here)
static char txt[360];
static int txt_n;
static const char *keep(const char *s)
{
  int len = strlen(s) + 1;
  if (txt_n + len > (int)sizeof txt) return "";
  char *d = &txt[txt_n];
  memcpy(d, s, len);
  txt_n += len;
  return d;
}

static char *cat_str(char *p, const char *s) { while (*s) *p++ = *s++; *p = 0; return p; }

// Every text a screen builds goes through a local char b[EZ_LINE]: the longest one
// (the generator's note) is about 80 characters. The screen functions are also built
// with a stack canary (-fstack-protector-explicit, EZ_GUARD), so an overflow stops
// with a message instead of running on with a broken stack.
#define EZ_LINE 128
#define EZ_GUARD __attribute__((stack_protect))
uint32_t __stack_chk_guard = 0x8A3E15D2;
void __stack_chk_fail(void)
{
  ili9341_set_foreground(LCD_FG_COLOR);
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_clear_screen();
  ili9341_drawstring_7x13("EasySA: stack overflow while drawing a screen.\n"
                          "Please report this. Switch the tinySA off and on.", 5, 5);
  while (true) {
#ifdef __WATCHDOG__
    wdgReset(&WDGD1);
#endif
  }
}

static void sweep_on(void)  { sweep_mode |= SWEEP_ENABLE; }
static void sweep_off(void) { sweep_mode &= ~SWEEP_ENABLE; }

static freq_t clamp_freq(freq_t f)
{
  if (f < minFreq) f = minFreq;
  if (f > maxFreq) f = maxFreq;
  return f;
}

//------------------------------------------------------------------------------
// Bands (kHz, so the table stays small), grouped for the band lists. Europe only,
// with Belgium (BIPT) and the Netherlands (RDI) first. The lists show a group's
// bands by frequency. The index of a band is kept over power off: new bands go at
// the end of the table, whatever their group; deleting or moving one needs a new
// EZ_MAGIC (the saved settings are then dropped once).
//------------------------------------------------------------------------------
enum { GRP_FPV, GRP_GNSS, GRP_DEV, GRP_ISM, GRP_CELL, GROUP_COUNT };
#define GROUP_TOP 3                  // the groups in the first list; ISM and Cellular network open from Radio and devices
static const uint8_t dev_sub[2] = {GRP_ISM, GRP_CELL};   // the lists inside Radio and devices, after its bands
#define BAND_CUSTOM 255              // the range of your own (Custom range), not in the table
typedef struct { const char *name; uint8_t group; uint32_t lo, hi; } ezband_t;
static const ezband_t bands[] = {
  // FPV drones: ELRS, analog video and military / aero telemetry
  {"ELRS 868", GRP_FPV, 863000, 870000},     // SRD 863-870, ExpressLRS 868; BAND_DEF
  {"ELRS 915", GRP_FPV, 902000, 928000},     // ExpressLRS 915
  {"1.3 GHz",  GRP_FPV, 1040000, 1380000},   // 1.2 / 1.3 GHz video, ch 1080..1360
  {"Mil 2.2G", GRP_FPV, 2200000, 2300000},   // telemetry, lower S band
  {"Mil 2.5G", GRP_FPV, 2450000, 2550000},
  {"Mil 2.6G", GRP_FPV, 2600000, 2700000},
  {"3.3 GHz",  GRP_FPV, 3150000, 3650000},   // 3.3 GHz video, 3170..3630
  {"4.9G X",   GRP_FPV, 4970000, 5220000},   // band X 4990..5200
  {"5.8G L",   GRP_FPV, 5340000, 5640000},   // Lowband / LowRace 5362..5621
  {"5.8 GHz",  GRP_FPV, 5640000, 5960000},   // bands A B E F R H, 5645..5945
  // GNSS: GPS and Galileo
  {"GNSS all", GRP_GNSS, 1160000, 1610000},
  {"L5 / E5a", GRP_GNSS, 1164000, 1189000},
  {"E5b",      GRP_GNSS, 1195000, 1219000},
  {"L2",       GRP_GNSS, 1215000, 1240000},
  {"E6",       GRP_GNSS, 1260000, 1300000},
  {"L1 / E1",  GRP_GNSS, 1559000, 1591000},
  // Radio and devices
  {"CB",       GRP_DEV, 26965, 27405},
  {"FM radio", GRP_DEV, 87500, 108000},
  {"Airband",  GRP_DEV, 118000, 137000},
  {"PMR446",   GRP_DEV, 446000, 446200},
  {"WiFi 2.4", GRP_DEV, 2400000, 2483500},
  // ISM
  {"ISM 433",  GRP_ISM, 433050, 434790},
  // Cellular network: the bands of the operators in Belgium and the Netherlands
  // (downlink, what the base stations send; 3GPP bands)
  {"n28 700",  GRP_CELL, 758000, 788000},    // band 28 / n28
  {"B20 800",  GRP_CELL, 791000, 821000},    // band 20
  {"B8 900",   GRP_CELL, 925000, 960000},    // band 8
  {"B32 1400", GRP_CELL, 1427000, 1517000},  // band 32 / n75, extended 1400 MHz SDL (BE, NL)
  {"B3 1800",  GRP_CELL, 1805000, 1880000},  // band 3
  {"B1 2100",  GRP_CELL, 2110000, 2170000},  // band 1 / n1
  {"B7 2600",  GRP_CELL, 2500000, 2690000},  // bands 7 and 38: UL, TDD, DL
  {"n78 3500", GRP_CELL, 3400000, 3800000},  // n78
};
#define BAND_COUNT (sizeof bands / sizeof bands[0])
_Static_assert(BAND_COUNT < 255, "a band index is a byte, 255 is BAND_CUSTOM");
#define BAND_DEF 0                   // ELRS 868: Band Scan and Transmitter Check at first, and for a lost band
static const char *const group_name[GROUP_COUNT] = {"FPV drones", "GNSS", "Radio and devices", "ISM", "Cellular network"};

static uint8_t ez_greet_off;         // 1: no greeting at power on

static uint32_t cust_lo, cust_hi;                 // Custom range, kHz; 0 0: none yet

static bool band_ok(int b)
{
  if (b == BAND_CUSTOM) return cust_lo < cust_hi;
  return b >= 0 && b < (int)BAND_COUNT;
}
static uint32_t band_lo(int b)   { return b == BAND_CUSTOM ? cust_lo : bands[b].lo; }   // kHz
static uint32_t band_hi(int b)   { return b == BAND_CUSTOM ? cust_hi : bands[b].hi; }
static const char *band_name(int b) { return b == BAND_CUSTOM ? "Custom" : bands[b].name; }
static int band_group(int b)     { return b == BAND_CUSTOM ? -1 : bands[b].group; }

// The n-th band of a group, lowest first; -1 none
static int group_band(int g, int n)
{
  uint32_t after = 0;
  int found = -1;
  for (int k = 0; k <= n; k++) {
    found = -1;
    for (int b = 0; b < (int)BAND_COUNT; b++)
      if (bands[b].group == g && bands[b].lo > after && (found < 0 || bands[b].lo < bands[found].lo))
        found = b;
    if (found < 0) return -1;
    after = bands[found].lo;
  }
  return found;
}

static int group_count(int g)
{
  int n = 0;
  while (group_band(g, n) >= 0) n++;
  return n;
}

// Radio and devices: its bands, then the lists inside it (ISM, Cellular network) that
// have bands. The list inside at a line of it, -1 for a band.
static int dev_sub_at(int line)
{
  int k = line - group_count(GRP_DEV);
  for (int i = 0; i < 2 && k >= 0; i++) {
    if (!group_count(dev_sub[i])) continue;
    if (k-- == 0) return dev_sub[i];
  }
  return -1;
}

// The line of a list inside Radio and devices
static int dev_sub_line(int g)
{
  int line = group_count(GRP_DEV);
  for (int i = 0; i < 2; i++) {
    if (dev_sub[i] == g) return line;
    if (group_count(dev_sub[i])) line++;
  }
  return 0;
}

static bool is_sub(int g) { return g == GRP_ISM || g == GRP_CELL; }

// How many lines Radio and devices has: its bands and the lists inside
static int dev_lines(void)
{
  int n = group_count(GRP_DEV);
  for (int i = 0; i < 2; i++) if (group_count(dev_sub[i])) n++;
  return n;
}

// Position of a band in its group's list, -1 if it is not there
static int band_pos(int b)
{
  for (int n = 0; ; n++) {
    int k = group_band(band_group(b), n);
    if (k < 0) return -1;
    if (k == b) return n;
  }
}

// What usually sits at a frequency (kHz ranges, the first match wins). Europe:
// Belgium (BIPT) and the Netherlands (RDI, Nationaal Frequentieplan), EU 2021/1730
// for the railway (RMR); 3GPP band numbers.
typedef struct { uint32_t lo, hi; const char *name; } ezusual_t;
static const ezusual_t usual[] = {
  {121495, 121505, "Emergency"},
  {433050, 434790, "ISM device"}, {446000, 446200, "PMR446"},
  // 868 MHz: SRD, ELRS 868 (863-870)
  {868095, 868105, "LoRaWAN"}, {868295, 868305, "LoRaWAN"}, {868495, 868505, "LoRaWAN"},
  {868600, 868700, "ELRS/Alarm"}, {869200, 869400, "ELRS/Alarm"}, {869650, 869700, "ELRS/Alarm"},
  {865600, 867600, "ELRS/RFID"}, {863000, 870000, "ELRS/SRD"},
  {870000, 873000, "NL Defence"}, {873000, 874400, "IoT/NL Def"},
  {874400, 876000, "Rail UL"}, {876000, 880000, "GSM-R UL"}, {880000, 902000, "B8 UL"},
  // 915 MHz: ELRS 915 (902-928) on top of what Europe has there
  {902000, 915000, "ELRS/B8 UL"}, {915000, 916100, "ELRS/NL Def"},
  {916100, 918900, "ELRS/RFID"}, {918900, 919400, "ELRS/NL Def"},
  {919400, 921000, "ELRS/Rail"}, {921000, 925000, "ELRS/GSM-R"},
  {925000, 928000, "ELRS/B8 DL"}, {928000, 960000, "B8 DL"},
  // Mobile phones: UL the phones send, DL the base stations
  {703000, 733000, "n28 UL"}, {758000, 788000, "n28 DL"},
  {791000, 821000, "B20 DL"}, {832000, 862000, "B20 UL"},
  {1427000, 1517000, "B32 SDL"},
  {1710000, 1785000, "B3 UL"}, {1805000, 1880000, "B3 DL"},
  {1880000, 1900000, "DECT"}, {1900000, 1910000, "Rail FRMCS"},
  {1920000, 1980000, "B1 UL"}, {2110000, 2170000, "B1 DL"},
  {2500000, 2570000, "B7 UL"}, {2570000, 2620000, "B38 TDD"}, {2620000, 2690000, "B7 DL"},
  {3400000, 3650000, "n78/3.3G v"}, {3650000, 3800000, "n78"},
};

// The name of the first range of a table at k kHz, NULL none
static const char *range_name(const ezusual_t *t, unsigned n, uint32_t k)
{
  for (unsigned i = 0; i < n; i++)
    if (k >= t[i].lo && k <= t[i].hi) return t[i].name;
  return NULL;
}

// FPV video channels (MHz, CH1..CH8) of the bands A B E F R L H X
static const char fpv_band[8] = {'A', 'B', 'E', 'F', 'R', 'L', 'H', 'X'};
static const uint16_t fpv_ch[8][8] = {
  {5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725},
  {5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866},
  {5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945},
  {5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880},
  {5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917},
  {5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621},
  {5653, 5693, 5733, 5773, 5813, 5853, 5893, 5933},
  {4990, 5020, 5050, 5080, 5110, 5140, 5170, 5200},
};
// GNSS centres, kHz: the name alone, and the tag in a combination
typedef struct { uint32_t khz; const char *name, *tag; } ezgnss_t;
static const ezgnss_t gnss[] = {
  {1575420, "GPS L1/E1", "L1"}, {1227600, "GPS L2", "L2"}, {1176450, "L5/E5a", "L5"},
  {1207140, "Gal E5b", "E5b"}, {1278750, "Gal E6", "E6"},
};
// Where no channel and nothing of usual[] matches: what the range is used for (kHz,
// the first match wins; 2500-2690 is the mobile bands there)
static const ezusual_t fpv_range[] = {
  {1040000, 1380000, "1.3G video"}, {2200000, 2300000, "Mil telem"},
  {2400000, 2483500, "ISM 2.4"}, {2483500, 2500000, "Mil/2.4 ext"},
  {2500000, 2700000, "Mil telem"}, {3150000, 3650000, "3.3G video"},
  {4970000, 5220000, "4.9G video"}, {5340000, 5640000, "5.8G low"},
  {5640000, 5960000, "5.8G video"},
};
#define PN_MAX 8                     // channels near one peak
#define PN_LEN 11                    // characters the peak list has room for (80 px at most, tested)
typedef struct { uint16_t d; uint8_t id; } pn_t;  // kHz off; 0..63 FPV band * 8 + ch, 64..72 1.3 GHz, 80.. GNSS

static int pn_add(pn_t *c, int n, uint32_t k, uint32_t at, uint32_t tol, int id)
{
  uint32_t d = k > at ? k - at : at - k;
  if (d <= tol && n < PN_MAX) c[n++] = (pn_t){d, id};
  return n;
}

// The name of a channel; a GNSS one as its tag in a combination
static char *pn_name(char *e, int id, bool tag)
{
  if (id >= 80) return cat_str(e, tag ? gnss[id - 80].tag : gnss[id - 80].name);
  if (id == 72) return cat_str(e, "1G3 1258");
  if (id >= 64) { e = cat_str(e, "1G3 ch"); *e++ = '1' + id - 64; }
  else { *e++ = fpv_band[id >> 3]; *e++ = '1' + (id & 7); }
  *e = 0;
  return e;
}

// The FPV / GNSS channels at k kHz, closest first: "A1/B8", "1G3 ch6/E6"; written
// to p, false if none is near
__attribute__((noinline)) static bool preset_name(char *p, uint32_t k)
{
  pn_t c[PN_MAX];
  int n = 0;
  for (int i = 0; i < 64; i++) n = pn_add(c, n, k, fpv_ch[i >> 3][i & 7] * 1000u, 4000, i);
  for (int i = 0; i < 9; i++)                     // 1.3 GHz: ch1..ch8, then 1258
    n = pn_add(c, n, k, (i < 8 ? 1080 + 40 * i : 1258) * 1000u, 8000, 64 + i);
  for (int i = 0; i < (int)(sizeof gnss / sizeof gnss[0]); i++) n = pn_add(c, n, k, gnss[i].khz, 5000, 80 + i);
  for (int i = 1; i < n; i++)                     // closest first, a tie keeps the table order
    for (int j = i; j > 0 && c[j].d < c[j - 1].d; j--) { pn_t t = c[j]; c[j] = c[j - 1]; c[j - 1] = t; }
  char *e = p;
  for (int i = 0; i < n; i++) {
    char s[10];
    int len = pn_name(s, c[i].id, n > 1) - s;
    if (e - p + (i ? 1 : 0) + len > PN_LEN) break;
    if (i) *e++ = '/';
    e = cat_str(e, s);
  }
  return n > 0;
}

// The name of a peak at k kHz. FPV, GNSS and Custom range (pre): the channel first,
// then what usually sits there, then the use of the range; others: what usually
// sits there. A channel name is built in b. NULL: nothing known
static const char *peak_name(char *b, uint32_t k, bool pre)
{
  if (pre && preset_name(b, k)) return b;
  const char *nm = range_name(usual, sizeof usual / sizeof usual[0], k);
  if (!nm && pre) nm = range_name(fpv_range, sizeof fpv_range / sizeof fpv_range[0], k);
  return nm;
}

// kHz as MHz with only the decimals it needs: 144, 87.5, 433.05, 18.068
static char *fmt_khz_mhz(char *p, uint32_t khz)
{
  p = ez_fmt_uint(p, khz / 1000);
  uint32_t r = khz % 1000;
  if (r) {
    *p++ = '.';
    for (uint32_t d = 100; r; d /= 10) { *p++ = '0' + r / d; r %= d; }
    *p = 0;
  }
  return p;
}

// The exact band limits: "144-146 MHz", "18.068-18.168 MHz", "1810-2000 kHz"
static char *fmt_range(char *p, int band)
{
  uint32_t lo = band_lo(band), hi = band_hi(band);
  if (hi < 10000) {
    p = ez_fmt_uint(p, lo);
    *p++ = '-';
    return cat_str(ez_fmt_uint(p, hi), " kHz");
  }
  p = fmt_khz_mhz(p, lo);
  *p++ = '-';
  return cat_str(fmt_khz_mhz(p, hi), " MHz");
}

//------------------------------------------------------------------------------
// Kept over power off: the RTC backup registers, battery backed. main.c uses the
// first USED_BACKUP_SIZE of them for the last sweep; EasySA takes the last three.
// The flash config is left alone, so the calibrations are never at risk.
//------------------------------------------------------------------------------
#if USED_BACKUP_SIZE > 6 || MAX_BACKUP_SIZE < 16
#error "EasySA needs backup registers 6 to 15"
#endif
#define EZ_BKP   ((volatile uint32_t *)&backup)
#define EZ_MAGIC     0xE6u            // 0xE6: the band table of 0.28 (Europe only)
#define EZ_MAGIC_027 0xE5u            // 0.27 and older: settings kept, remembered bands reset to ELRS 868

static const uint32_t sc_spans[] = {50000, 200000, 1000000, 5000000, 20000000};
#define SC_SPANS (sizeof sc_spans / sizeof sc_spans[0])
static freq_t sc_target = 433920000;
static uint8_t sc_span = 2;
static uint8_t bs_band = BAND_DEF;
// Keep the last completed display trace stable when the next sweep is interrupted.
static float display_trace[POINTS_COUNT];
static const int8_t tx_limits[] = {-40, -43, -50, -60, -70};   // dBc
#define TX_LIMITS (sizeof tx_limits / sizeof tx_limits[0])
#define TX_ATT_MAX 70
static uint8_t tx_band = BAND_DEF;
static uint8_t tx_att = 40;                      // dB, external attenuator
static uint8_t tx_limit = 1;                     // -43 dBc
// Signal Generator
typedef struct { const char *name; uint8_t mod; uint16_t depth; uint32_t dev; } genmod_t;
static const genmod_t gen_mods[] = {
  {"OFF", MO_NONE, 0, 0}, {"AM 30 %", MO_AM, 30, 0}, {"AM 80 %", MO_AM, 80, 0},
  {"FM 2.5 kHz", MO_WFM, 0, 2500}, {"FM 5 kHz", MO_WFM, 0, 5000}, {"FM 75 kHz", MO_WFM, 0, 75000} };
#define GEN_MODS (sizeof gen_mods / sizeof gen_mods[0])
static const uint32_t gen_steps[] = {1000, 10000, 100000, 1000000, 10000000};
#define GEN_STEPS (sizeof gen_steps / sizeof gen_steps[0])
static freq_t gen_freq = 433920000;
static int16_t gen_level_x10 = -300;             // dBm x 10
static uint8_t gen_mod, gen_step = 2, gen_field;
static bool gen_on;                              // never kept: the output always starts off
// Filter Test range, kHz
static uint32_t filt_start = 1000, filt_stop = 30000;

static void ez_store(void)
{
  EZ_BKP[13] = (uint32_t)sc_target;
  EZ_BKP[14] = (uint32_t)(sc_target >> 32 & 0xff) | cust_hi << 8;   // Custom range: stop, kHz
  EZ_BKP[8]  = cust_lo;                                               // start
  EZ_BKP[15] = (EZ_MAGIC << 24) | ((uint32_t)bs_band << 16) | ((uint32_t)sc_span << 8) | ((uint32_t)ez_greet_off << 7) | ez_theme;   // bits 4-6 unused
  EZ_BKP[12] = (EZ_MAGIC << 24) | ((uint32_t)tx_band << 16) | ((uint32_t)tx_limit << 8) | tx_att;
  EZ_BKP[10] = (uint32_t)gen_freq;
  EZ_BKP[11] = (uint32_t)(gen_freq >> 32);
  EZ_BKP[9]  = (EZ_MAGIC << 24) | ((uint32_t)gen_step << 20) | ((uint32_t)gen_mod << 16) | (uint16_t)gen_level_x10;
  EZ_BKP[6]  = filt_start;
  EZ_BKP[7]  = filt_stop;
}

static void ez_recall(void)
{
  uint32_t f = EZ_BKP[15];
  bool v27 = (f >> 24) == EZ_MAGIC_027;           // settings of 0.27: kept, but its band numbers are not ours
  if ((f >> 24) != EZ_MAGIC && !v27) return;
  if ((f & 0x0f) < EZ_THEME_COUNT)        ez_theme = f & 0x0f;
  ez_greet_off = (f >> 7) & 1;
  if (((f >> 8) & 0xff) < SC_SPANS)       sc_span = (f >> 8) & 0xff;
  if (!v27 && (((f >> 16) & 0xff) < BAND_COUNT || ((f >> 16) & 0xff) == BAND_CUSTOM)) bs_band = (f >> 16) & 0xff;
  freq_t t = ((freq_t)(EZ_BKP[14] & 0xff) << 32) | EZ_BKP[13];
  if (EZ_BKP[8] < (EZ_BKP[14] >> 8) && (EZ_BKP[14] >> 8) <= 7000000) { cust_lo = EZ_BKP[8]; cust_hi = EZ_BKP[14] >> 8; }
  if (t > 0 && t <= 10000000000ULL) sc_target = t;
  f = EZ_BKP[12];
  if ((f >> 24) != (v27 ? EZ_MAGIC_027 : EZ_MAGIC)) return;
  if ((f & 0xff) <= TX_ATT_MAX && (f & 0xff) % 10 == 0) tx_att = f & 0xff;
  if (((f >> 8) & 0xff) < TX_LIMITS)      tx_limit = (f >> 8) & 0xff;
  if (!v27 && (((f >> 16) & 0xff) < BAND_COUNT || ((f >> 16) & 0xff) == BAND_CUSTOM)) tx_band = (f >> 16) & 0xff;
  f = EZ_BKP[9];
  if ((f >> 24) != (v27 ? EZ_MAGIC_027 : EZ_MAGIC)) return;
  int16_t l = (int16_t)(f & 0xffff);
  if (l >= -1300 && l <= 300)             gen_level_x10 = l;
  if (((f >> 16) & 0xf) < GEN_MODS)       gen_mod = (f >> 16) & 0xf;
  if (((f >> 20) & 0xf) < GEN_STEPS)      gen_step = (f >> 20) & 0xf;
  t = ((freq_t)EZ_BKP[11] << 32) | EZ_BKP[10];
  if (t > 0 && t <= 10000000000ULL) gen_freq = t;
  if (EZ_BKP[6] < EZ_BKP[7] && EZ_BKP[7] <= 10000000) { filt_start = EZ_BKP[6]; filt_stop = EZ_BKP[7]; }
}

// A saved band that is no longer there (or a Custom range without start and stop):
// back to the default band
static void bands_check(void)
{
  if (!band_ok(bs_band)) bs_band = BAND_DEF;
  if (!band_ok(tx_band)) tx_band = BAND_DEF;
}

// The external attenuator only counts in the Transmitter Check, and only the Filter
// Test measures against a reference: both are undone by every other screen
static void no_external_gain(void)
{
  if (setting.external_gain != 0) set_external_gain(0);
  if (setting.normalized[TRACE_ACTUAL]) {
    toggle_normalize(TRACE_ACTUAL);
    set_auto_attenuation();                       // normalizing switched it off
    dirty = true;
  }
}

//------------------------------------------------------------------------------
// Signal Check
//------------------------------------------------------------------------------
static bool sc_valid;                // a full sweep since the settings changed
static int16_t sc_peak;              // index of the strongest point
static float sc_level, sc_floor;

// Noise floor: the mean of the points below the mean
static float noise_floor(void)
{
  int n = sweep_points;
  float sum = 0, low = 0;
  int nl = 0;
  for (int i = 0; i < n; i++) sum += actual_t[i];
  float mean = sum / n;
  for (int i = 0; i < n; i++)
    if (actual_t[i] <= mean) { low += actual_t[i]; nl++; }
  return nl ? low / nl : mean;
}

static void sc_apply(void)
{
  if (setting.mode != M_LOW)
    set_mode(M_LOW);
  set_average(TRACE_ACTUAL, AV_OFF);
  no_external_gain();
  sc_target = clamp_freq(sc_target);
  set_sweep_frequency(ST_CENTER, sc_target);
  set_sweep_frequency(ST_SPAN, sc_spans[sc_span]);
  set_sweep_frequency(ST_CENTER, sc_target);
  sc_valid = false;
  sweep_on();
  ez_store();
}

static void sc_analyze(void)
{
  int n = sweep_points;
  if (n < 2) return;
  int best = 0;
  for (int i = 1; i < n; i++)
    if (actual_t[i] > actual_t[best]) best = i;
  sc_floor = noise_floor();
  sc_peak = best;
  sc_level = actual_t[best];
  sc_valid = true;
}

// "4.6 uW" from dBm
static char *fmt_power(char *p, float dbm) { return ez_fmt_power(p, dbm); }

// "S9+50": HF S9 = -73 dBm, above 30 MHz S9 = -93 dBm
static char *fmt_smeter(char *p, float dbm, freq_t f)
{
  float s9 = f < 30000000 ? -73.0f : -93.0f;
  *p++ = 'S';
  if (dbm >= s9) {
    *p++ = '9';
    int over = (int)(dbm - s9 + 0.5f);
    if (over >= 1) { *p++ = '+'; p = ez_fmt_uint(p, over); }
    *p = 0;
    return p;
  }
  int s = 9 - (int)((s9 - dbm) / 6.0f + 0.999f);
  if (s < 0) s = 0;
  return ez_fmt_uint(p, s);
}

static char *fmt_rbw(char *p)
{
  p = cat_str(p, "RBW ");
  return ez_fmt_freq(p, (freq_t)actual_rbw_x10 * 100, 1);
}

static void chart_auto(float top)
{
  float ref = ceilf((top + 10.0f) / 10.0f) * 10.0f;
  M.ref = ref < -20 ? -20 : ref;
  M.range = 100;
  M.trace = actual_t;
  M.n_trace = sweep_points;
  M.f_start = getFrequency(0);
  M.f_stop = getFrequency(sweep_points - 1);
}

EZ_GUARD static void model_signal(void)
{
  char b[EZ_LINE], *e;
  M.screen = EZ_SCR_SIGNAL;
  M.title = "SIGNAL CHECK";
  M.big_label = "LEVEL AT PEAK";
  M.big_unit = "dBm";
  if (actual_rbw_x10) { fmt_rbw(b); M.chip[0] = keep(b); }
  M.keys[0] = EZ_KEY_LEFT; M.keys[1] = "FREQ"; M.keys[2] = EZ_KEY_RIGHT; M.keys[3] = "SPAN"; M.keys[4] = "MENU";
  M.main_key = 1;
  ez_fmt_freq(b, sc_target, 4);
  M.rows[0] = (ez_item_t){"TARGET", keep(b), 0, 0};
  ez_fmt_freq(b, sc_spans[sc_span], 0);
  M.rows[3] = (ez_item_t){"SPAN  (PRESS JOG)", keep(b), 0, 0};
  M.n_rows = 4;
  if (!sc_valid) {
    M.verdict = "MEASURING";
    M.rows[1] = (ez_item_t){"PEAK AT", NULL, 0, 0};
    M.rows[2] = (ez_item_t){"OFFSET", NULL, 0, 0};
    return;
  }
  freq_t fp = getFrequency(sc_peak);
  float snr = sc_level - sc_floor;
  ez_fmt_fixed(b, sc_level, 1);
  M.big = keep(b);
  if (snr < 6.0f) {
    M.verdict = "NO SIGNAL"; M.verdict_warn = 1; M.rating = 0;
  } else {
    M.verdict_good = 1;
    M.rating = sc_level >= -30 ? 5 : sc_level >= -50 ? 4 : sc_level >= -70 ? 3 : sc_level >= -90 ? 2 : 1;
    static const char *const word[] = {"", "VERY WEAK", "WEAK", "MEDIUM", "GOOD", "STRONG"};
    M.verdict = word[M.rating];
  }
  e = fmt_smeter(b, sc_level, fp);
  e = cat_str(e, "  " EZ_MINUS "  ");
  fmt_power(e, sc_level);
  M.sub = keep(b);
  if (snr >= 6.0f) {
    ez_fmt_freq(b, fp, 4);
    M.rows[1] = (ez_item_t){"PEAK AT", keep(b), 0, 0};
    int64_t off = (int64_t)fp - (int64_t)sc_target;
    e = b;
    *e++ = off < 0 ? '-' : '+';
    ez_fmt_freq(e, (freq_t)(off < 0 ? -off : off), 1);
    M.rows[2] = (ez_item_t){"OFFSET", keep(b), 0, 0};
  } else {
    M.rows[1] = (ez_item_t){"PEAK AT", "-", 0, 0};
    M.rows[2] = (ez_item_t){"OFFSET", "-", 0, 0};
  }
  chart_auto(sc_level);
  M.target = sc_target;
  M.marker = snr >= 6.0f ? sc_peak : -1;
  if (sc_level > -10.0f)
    M.banner = "Very strong signal: put an attenuator before the RF input";
}

static void sc_step(int dir)
{
  freq_t step = sc_spans[sc_span] / 10;
  if (dir < 0 && sc_target <= step) return;
  sc_target = dir > 0 ? sc_target + step : sc_target - step;
  sc_apply();
}

//------------------------------------------------------------------------------
// Band Scan
//------------------------------------------------------------------------------
static bool bs_hold;                 // max hold: catch signals that come and go
static bool bs_valid, bs_out_of_range;
static uint16_t bs_points;
static freq_t bs_start, bs_stop;

static bool bs_current(void)
{
  return bs_valid && !bs_out_of_range && sweep_points == bs_points &&
         getFrequency(0) == bs_start && getFrequency(bs_points - 1) == bs_stop;
}
static uint8_t bs_sel, bs_n;
#define BS_PEAKS 4                   // as many as the list under the chart shows
static int16_t bs_idx[BS_PEAKS];

static void bs_apply(void)
{
  if (setting.mode != M_LOW)
    set_mode(M_LOW);
  bs_valid = false;
  bs_n = bs_sel = 0;
  no_external_gain();
  bs_out_of_range = (freq_t)band_hi(bs_band) * 1000 > maxFreq;
  if (bs_out_of_range) { sweep_off(); ez_store(); return; }
  set_average(TRACE_ACTUAL, bs_hold ? AV_MAX_HOLD : AV_OFF);   // also clears a running hold
  set_sweep_frequency(ST_START, (freq_t)band_lo(bs_band) * 1000);
  set_sweep_frequency(ST_STOP, (freq_t)band_hi(bs_band) * 1000);
  sweep_on();
  ez_store();
}

// The strongest local maxima, 10 dB over the noise, not closer than 1/40 of the band
static void bs_analyze(void)
{
  int n = sweep_points;
  if (n < 3 || n > POINTS_COUNT) { bs_valid = false; bs_n = 0; return; }
  bs_points = n;
  bs_start = getFrequency(0);
  bs_stop = getFrequency(n - 1);
  memcpy(display_trace, actual_t, n * sizeof display_trace[0]);
  float thr = noise_floor() + 10.0f;
  int sep = n / 40 < 2 ? 2 : n / 40;
  bs_n = 0;
  while (bs_n < BS_PEAKS) {
    int best = -1;
    for (int i = 1; i < n - 1; i++) {
      float v = actual_t[i];
      if (v < thr || v < actual_t[i - 1] || v < actual_t[i + 1]) continue;
      if (best >= 0 && v <= actual_t[best]) continue;
      bool near = false;
      for (int k = 0; k < bs_n; k++)
        if (i > bs_idx[k] - sep && i < bs_idx[k] + sep) { near = true; break; }
      if (!near) best = i;
    }
    if (best < 0) break;
    bs_idx[bs_n++] = best;
  }
  if (bs_sel >= bs_n) bs_sel = bs_n ? bs_n - 1 : 0;
  bs_valid = true;
}

// A tap on a power value explains it: what 7.59e-5 mW means
static bool bs_info;

// mW without a power of ten: "0.0000759 mW"; the same rounding as ez_fmt_mw
static char *fmt_mw_plain(char *p, float dbm)
{
  float mw = powf(10.0f, dbm / 10.0f);
  if (mw >= 0.09995f) return ez_fmt_mw(p, dbm, true);
  int n = 0;
  while (mw < 0.9995f && n < 30) { mw *= 10.0f; n++; }
  int d = (int)lroundf(mw * 100.0f);              // 3 digits, 100..999
  *p++ = '0'; *p++ = '.';
  for (int i = 1; i < n; i++) *p++ = '0';
  char dg[3] = {(char)('0' + d / 100), (char)('0' + d / 10 % 10), (char)('0' + d % 10)};
  int nd = dg[2] != '0' ? 3 : dg[1] != '0' ? 2 : 1;
  for (int i = 0; i < nd; i++) *p++ = dg[i];
  return cat_str(p, " mW");
}

EZ_GUARD __attribute__((noinline)) static void model_scan_info(void)
{
  char b[EZ_LINE], *e;
  float lv = M.peaks[bs_sel].level;
  M.info_title = "POWER IN MILLIWATT (mW)";
  e = ez_fmt_fixed(b, lv, 1);
  e = cat_str(e, " dBm  =  ");
  ez_fmt_mw(e, lv, true);
  M.info_big[0] = keep(b);
  e = cat_str(b, "=  ");
  e = fmt_mw_plain(e, lv);
  if (powf(10.0f, lv / 10.0f) < 0.09995f) {       // also in a smaller unit
    e = cat_str(e, "  =  ");
    ez_fmt_power(e, lv);
  }
  M.info_big[1] = keep(b);
  // "7.59e-5": what the power of ten means (the number has no 'e' from 0.1 mW up)
  char m[20];
  ez_fmt_mw(m, lv, false);
  const char *x = strchr(m, 'e');
  if (x) {
    e = cat_str(b, x);
    e = cat_str(e, " means: times ten to the power ");
    e = cat_str(e, x + 1);
    e = cat_str(e, ". Move the decimal point ");
    e = cat_str(e, x + 2);
    cat_str(e, " places to the left.");
    M.info = keep(b);
  }
  M.info2 = "Every 10 dB is a factor of ten: 0 dBm = 1 mW, -10 dBm = 0.1 mW, -20 dBm = 0.01 mW "
            "(1e-2), -30 dBm = 0.001 mW (1e-3) ... -100 dBm = 1e-10 mW. Tap to close.";
  memset(M.keys, 0, sizeof M.keys);
  M.keys[0] = "CLOSE";
  M.main_key = 0;
}

EZ_GUARD static void model_scan(void)
{
  char b[EZ_LINE], *e;
  const char *bd_name = band_name(bs_band);
  M.screen = EZ_SCR_SCAN;
  M.title = "BAND SCAN";
  M.help = 0;
  e = cat_str(b, bd_name);
  e = cat_str(e, "  ");
  fmt_range(e, bs_band);
  M.chip[0] = keep(b);
  if (actual_rbw_x10 && !bs_out_of_range) { fmt_rbw(b); M.chip[1] = keep(b); }
  if (bs_hold) M.chip[2] = "MAX HOLD";
  M.keys[0] = "BAND"; M.keys[1] = bs_hold ? "LIVE" : "HOLD"; M.keys[2] = "CHECK"; M.keys[3] = "MENU";
  M.main_key = bs_n ? 2 : -1;
  M.sel = bs_sel;
  M.f_start = (freq_t)band_lo(bs_band) * 1000;
  M.f_stop = (freq_t)band_hi(bs_band) * 1000;
  M.ref = -20; M.range = 100;
  if (bs_out_of_range) {
    M.note = "Turn on Ultra mode in Settings to scan this band";
    e = cat_str(b, "This band is above ");
    e = ez_fmt_freq(e, maxFreq, 0);
    M.banner = keep(b);
    return;
  }
  if (!bs_current()) return;                         // "Measuring ..."
  float top = -120;
  int g = band_group(bs_band);
  bool pre = g == GRP_FPV || g == GRP_GNSS || g < 0;   // g < 0: Custom range
  for (int i = 0; i < bs_n; i++) {
    freq_t f = getFrequency(bs_idx[i]);
    const char *nm = peak_name(b, (uint32_t)(f / 1000), pre);
    if (nm == b) nm = keep(b);
    M.peaks[i] = (ez_peak_t){f, display_trace[bs_idx[i]], nm};
    if (display_trace[bs_idx[i]] > top) top = display_trace[bs_idx[i]];
  }
  M.n_peaks = bs_n;
  chart_auto(bs_n ? top : noise_floor() + 20);
  M.trace = display_trace;
  if (bs_info && bs_sel < bs_n) model_scan_info();
  else bs_info = false;
}

//------------------------------------------------------------------------------
// Modified 2026-12-28. Digital channel power. Sweep three equal widths and integrate each in watts
// with the same RBW correction as the standard tinySA measurement. This is a
// swept input estimate, unsuitable for measuring individual short packets.
#define CP_MIN_WIDTH 25000u
#define CP_MAX_WIDTH 20000000u
static const uint32_t cp_widths[] = {62500, 125000, 250000, 500000};
static const uint32_t cp_presets[] = {433920000, 868100000, 915000000};
static freq_t cp_center = 433920000;
static uint32_t cp_width = 125000;
static uint16_t cp_rbw, cp_prev_points;
static uint32_t cp_prev_rbw;
static float cp_top;
static bool cp_valid, cp_range, cp_bad;

static bool cp_limits(freq_t f, freq_t w)
{
  return w >= CP_MIN_WIDTH && w <= CP_MAX_WIDTH && !(w & 1) && f >= minFreq + 3*w/2 &&
         f + 3*w/2 <= maxFreq;
}

static void cp_apply(void)
{
  if (setting.mode != M_LOW) set_mode(M_LOW);
  bs_valid = cp_valid = cp_bad = false;
  cp_range = cp_limits(cp_center, cp_width);
  if (!cp_range) { sweep_off(); return; }
  no_external_gain();
  set_average(TRACE_ACTUAL, AV_OFF);
  if (sweep_points != POINTS_COUNT) set_sweep_points(POINTS_COUNT);
  set_sweep_frequency(ST_START, cp_center - 3*cp_width/2);
  set_sweep_frequency(ST_STOP, cp_center + 3*cp_width/2);
  set_RBW(0);
  sweep_on();
}

static bool cp_grid(void)
{
  return cp_range && sweep_points == POINTS_COUNT && setting.mode == M_LOW &&
         setting.average[TRACE_ACTUAL] == AV_OFF &&
         !setting.external_gain && !setting.normalized[TRACE_ACTUAL] &&
         getFrequency(0) == cp_center - 3*cp_width/2 &&
         getFrequency(POINTS_COUNT-1) == cp_center + 3*cp_width/2;
}

static void cp_analyze(void)
{
  _Static_assert(POINTS_COUNT % 3 == 0, "Whole channels only");
  cp_valid = false;
  cp_bad = true;
  // Require at least four resolution bandwidths across the channel.
  if (!cp_grid() || !actual_rbw_x10 || actual_rbw_x10 * 400u > cp_width ||
      actual_rbw_x10 * 100u * (POINTS_COUNT - 1) < 3 * cp_width) return;
  cp_top = -200;
  for (int i = 0; i < POINTS_COUNT; i++) {
    float v = actual_t[i];
    if (!(v >= -200 && v <= 55)) return;
    if (v > cp_top) cp_top = v;
  }
  calculate_channel_power();
  for (int i = 0; i < 3; i++)
    if (!isfinite(channel_power[i])) return;
  cp_rbw = actual_rbw_x10;
  memcpy(display_trace, actual_t, sizeof display_trace); // keep the trace that produced the reading
  cp_valid = true;
  cp_bad = false;
}

static void cp_bandwidth(void)
{
  int i = 0;
  while (i < 4 && cp_widths[i] <= cp_width) i++;
  cp_width = cp_widths[i % 4];
  cp_apply();
}

static void cp_step(int dir)
{
  if (dir < 0 && cp_center <= cp_width) return;
  freq_t f = dir < 0 ? cp_center - cp_width : cp_center + cp_width;
  if (cp_limits(f, cp_width)) { cp_center = f; cp_apply(); }
}

EZ_GUARD __attribute__((noinline)) static void model_channel(void)
{
  char b[EZ_LINE];
  M.screen = EZ_SCR_SIGNAL;
  M.title = "CHANNEL POWER";
  M.big_label = "INTEGRATED RF INPUT";
  M.keys[0] = "FREQ"; M.keys[1] = "PRESET"; M.keys[2] = "WIDTH";
  M.keys[3] = "CUSTOM"; M.keys[4] = "MENU";
  M.main_key = 2;
  ez_fmt_freq(b, cp_center, 4);
  M.rows[0] = (ez_item_t){"CENTER", keep(b), 0, 0};
  ez_fmt_freq(b, cp_width, 3);
  M.rows[1] = (ez_item_t){"CHANNEL WIDTH", keep(b), 0, 0};
  M.n_rows = 2;
  M.banner = "Swept estimate for steady signals. Short packets can be missed.";
  M.banner_hint = true;
  if (!cp_range || cp_bad || (cp_valid && (!cp_grid() || cp_rbw != actual_rbw_x10))) {
    M.info_title = cp_range ? "CHECK SWEEP" : "OUT OF RANGE";
    M.info_big[0] = M.rows[0].value;
    M.info_big[1] = M.rows[1].value;
    M.info = cp_range ? "Check RBW and sweep settings. Reselect WIDTH to restart." :
                        "All three channels must fit. Change center, width or Ultra mode.";
    M.banner = NULL;
    return;
  }
  if (!cp_valid) {
    M.verdict = "MEASURING";
    M.ref = -20; M.range = 100;
    M.f_start = cp_center - 3*cp_width/2;
    M.f_stop = cp_center + 3*cp_width/2;
    return;
  }
  ez_fmt_fixed(b, channel_power[1], channel_power[1] < -99.9f ? 0 : 1);
  M.big = keep(b);
  M.big_unit = "dBm";
  ez_fmt_power(b, channel_power[1]);
  M.verdict = keep(b);
  cat_str(ez_fmt_freq(cat_str(b, "RBW "), (freq_t)cp_rbw*100, 1), "    150 points / channel");
  M.sub = keep(b);
  cat_str(ez_fmt_fixed(b, channel_power[0], 1), " dBm");
  M.rows[2] = (ez_item_t){"LOWER ADJACENT", keep(b), 0, 0};
  cat_str(ez_fmt_fixed(b, channel_power[2], 1), " dBm");
  M.rows[3] = (ez_item_t){"UPPER ADJACENT", keep(b), 0, 0};
  M.n_rows = 4;
  if (!level_is_calibrated()) { M.chip[0] = "UNCAL"; M.chip_warn |= 1; }
  if (cp_center + 3*cp_width/2 > ULTRA_MAX_FREQ) { M.chip[1] = "HARM"; M.chip_warn |= 2; }
  chart_auto(cp_top);
  M.trace = display_trace;
  M.span_lo = POINTS_COUNT/3; M.span_hi = 2*POINTS_COUNT/3 - 1;
  M.target = cp_center;
  if (cp_top > -10 || channel_power[0] > -10 || channel_power[1] > -10 || channel_power[2] > -10) {
    M.banner_hint = false;
    M.banner = "Very strong input. Check the external attenuator.";
  }
}

//------------------------------------------------------------------------------
// Transmitter Check: a sweep of the band finds the fundamental, then one narrow
// sweep on each harmonic (1H to 6H) measures it. Round after round.
// Every value is taken over as soon as it is measured, and held when the
// transmitter stops (PTT released), until RESET or a new signal.
//------------------------------------------------------------------------------
#define TX_HARM 6                    // 1H .. 6H
static uint8_t tx_stage;             // 0: band sweep, k: sweep on k * f0
static freq_t tx_f0;
static float tx_res[TX_HARM];        // dBm (after the attenuator), held
static freq_t tx_hf[TX_HARM];        // where each one was found
static uint8_t tx_n;                 // 1H .. tx_n H are in tx_res, 0: nothing yet
static uint8_t tx_kmax;              // highest harmonic below the top of the mode
static bool tx_found;                // the transmitter is on now
static float tx_input = -150;        // dBm at the RF input in the last sweep: the live safety check
static bool tx_out_of_range;         // the band is above the top of the mode (Ultra mode off): no sweep

// ATT TEST: are the harmonics the transmitter's, or the tinySA's own? Two rounds
// on 1H..kmax H with the internal attenuator fixed, 10 dB apart. The levels are
// corrected for the attenuator, so a harmonic of the transmitter reads the same
// in dBc both times; one made inside the tinySA drops (2nd order: by 10 dB in dBc
// for 10 dB more attenuation). A reading in the noise is only an upper limit: a
// harmonic clear in one round and in the noise in the other counts with what it
// surely changed; one in the noise both times proves nothing and is left out.
#define TX_TEST_DIFF   3.0f          // dB: more is the tinySA's own
#define TX_TEST_CLEAR 10.0f          // dB above the noise to count
enum { TT_IDLE, TT_RUN_A, TT_RUN_B };
enum { TR_NONE, TR_OK, TR_FAIL, TR_STOPPED, TR_NEED_SIGNAL, TR_TOO_STRONG };
static uint8_t tx_test, tx_test_res, tx_test_k;   // phase, result, worst harmonic (FAIL)
static float tx_test_att[2];                      // dB, internal, round A and B
static float tx_tl[2][TX_HARM], tx_tn[2][TX_HARM];  // level and noise, per round
static float tx_test_dev;                         // the largest change in dBc
static float tx_test_in;                          // dBm at the input during the test

static freq_t tx_span(void) { return tx_f0 < 60000000 ? 200000 : 1000000; }

static void tx_band_sweep(void)
{
  tx_stage = 0;
  set_sweep_frequency(ST_START, clamp_freq((freq_t)band_lo(tx_band) * 1000));
  set_sweep_frequency(ST_STOP, clamp_freq((freq_t)band_hi(tx_band) * 1000));
}

static void tx_zoom(int k)
{
  tx_stage = k;
  set_sweep_frequency(ST_CENTER, tx_f0 * k);
  set_sweep_frequency(ST_SPAN, tx_span());
  set_sweep_frequency(ST_CENTER, tx_f0 * k);
}

static void tx_apply(void)
{
  if (setting.mode != M_LOW)
    set_mode(M_LOW);
  set_average(TRACE_ACTUAL, AV_OFF);
  no_external_gain();
  set_external_gain(-(float)tx_att);
  tx_n = 0;                                       // also RESET: the held values go
  tx_kmax = 0;                                    // set again when the band sweep finds the transmitter
  tx_found = false;
  tx_test = TT_IDLE;
  tx_test_res = TR_NONE;
  tx_input = -150;
  ez_store();
  tx_out_of_range = (freq_t)band_hi(tx_band) * 1000 > maxFreq;   // as Band Scan
  if (tx_out_of_range) { sweep_off(); return; }
  tx_band_sweep();
  sweep_on();
}

static void tx_test_end(uint8_t res)
{
  tx_test = TT_IDLE;
  tx_test_res = res;
  set_auto_attenuation();
  tx_band_sweep();
}

static void tx_test_evaluate(void)
{
  int worst = 0;
  float dev = 0;
  for (int k = 1; k < tx_kmax; k++) {
    bool ca = tx_tl[0][k] - tx_tn[0][k] >= TX_TEST_CLEAR, cb = tx_tl[1][k] - tx_tn[1][k] >= TX_TEST_CLEAR;
    float a = tx_tl[0][k] - tx_tl[0][0], b = tx_tl[1][k] - tx_tl[1][0];
    float d;
    if (ca && cb) d = a > b ? a - b : b - a;
    else if (ca) d = a - b;                       // b is at most what it reads
    else if (cb) d = b - a;
    else continue;                                // in the noise both times: says nothing
    if (d > dev) { dev = d; worst = k; }
  }
  tx_test_dev = dev;
  tx_test_k = worst;
  tx_test_end(dev > TX_TEST_DIFF ? TR_FAIL : TR_OK);
}

// One sweep of the test: k = tx_stage
static void tx_test_sweep(float top, float floor_db)
{
  int r = tx_test == TT_RUN_A ? 0 : 1, k = tx_stage - 1;
  if (top - (float)tx_att > 0.0f) { tx_test_end(TR_TOO_STRONG); return; }
  if (k == 0 && top - floor_db < 20.0f) { tx_found = false; tx_test_end(TR_STOPPED); return; }
  tx_tl[r][k] = top;
  tx_tn[r][k] = floor_db;
  if (tx_stage < tx_kmax) { tx_zoom(tx_stage + 1); return; }
  if (r == 0) {                                   // round B
    tx_test = TT_RUN_B;
    set_attenuation(tx_test_att[1]);
    tx_zoom(1);
    return;
  }
  tx_test_evaluate();
}

static void note(const char *text);

static void tx_test_start(void)
{
  if (tx_test != TT_IDLE) { tx_test_end(TR_STOPPED); return; }   // a second press stops it
  if (!tx_found) { tx_test_res = TR_NEED_SIGNAL; return; }
  if (tx_kmax < 2) { note("ATT TEST: 2H is above the range"); return; }   // nothing to test
  if (tx_input > 0.0f) { tx_test_res = TR_TOO_STRONG; return; }
  // the attenuation in use now, and 10 dB more (or less, near the top)
  float a = roundf(get_attenuation());
  if (a > 21.0f) a = 21.0f;
  tx_test_att[0] = a;
  tx_test_att[1] = a + 10.0f;
  tx_test = TT_RUN_A;
  tx_test_res = TR_NONE;
  tx_test_in = tx_input;
  set_attenuation(a);
  tx_zoom(1);
}

static void tx_analyze(void)
{
  int n = sweep_points, best = 0;
  if (n < 2) return;
  for (int i = 1; i < n; i++)
    if (actual_t[i] > actual_t[best]) best = i;
  float top = actual_t[best];
  tx_input = top - (float)tx_att;                 // what the tinySA itself gets
  if (tx_test != TT_IDLE && tx_stage > 0) { tx_test_sweep(top, noise_floor()); return; }
  if (tx_stage == 0) {
    tx_found = top - noise_floor() >= 20.0f;
    if (!tx_found) return;                        // sweep the band again
    tx_f0 = getFrequency(best);
    tx_kmax = 1;
    while (tx_kmax < TX_HARM && tx_f0 * (tx_kmax + 1) <= maxFreq) tx_kmax++;
    tx_zoom(1);
    return;
  }
  if (tx_stage == 1) {
    if (top - noise_floor() < 20.0f) { tx_found = false; tx_band_sweep(); return; }   // gone: hold
    freq_t f = getFrequency(best);                // finer than the band sweep
    // another frequency than the held one: a new signal, the old harmonics go
    freq_t d = f > tx_hf[0] ? f - tx_hf[0] : tx_hf[0] - f;
    if (tx_n && d > tx_span() / 2) tx_n = 0, tx_test_res = TR_NONE;
    if (tx_test_res == TR_OK && tx_input > tx_test_in + 3.0f) tx_test_res = TR_NONE;   // more power than tested
    tx_f0 = f;
  }
  tx_res[tx_stage - 1] = top;
  tx_hf[tx_stage - 1] = getFrequency(best);
  if (tx_n < tx_stage) tx_n = tx_stage;
  if (tx_stage < tx_kmax) { tx_zoom(tx_stage + 1); return; }
  tx_band_sweep();                                // next round: is it still there, same frequency?
}

// dBm at the RF input while the fundamental was measured (held with it)
static float tx_held_input(void) { return tx_res[0] - (float)tx_att; }

EZ_GUARD static void model_tx(void)
{
  char b[EZ_LINE], *e;
  const char *bd_name = band_name(tx_band);
  float lim = tx_limits[tx_limit];
  M.screen = EZ_SCR_TX;
  M.title = "TRANSMITTER CHECK";
  M.chip[0] = bd_name;
  if (tx_att) {
    e = cat_str(b, "EXT ATT ");
    e = ez_fmt_uint(e, tx_att);
    cat_str(e, " dB");
    M.chip[1] = keep(b);
  } else {
    M.chip[1] = "NO EXT ATT";
    M.chip_warn = 2;
  }
  M.keys[0] = "ATT"; M.keys[1] = "LIMIT"; M.keys[2] = "BAND"; M.keys[3] = "RESET"; M.keys[4] = "MENU";
  if (tx_n && !tx_found) M.chip[2] = "HELD";   // ATT TEST OK takes its place, see below
  M.big_label = "FUNDAMENTAL  (1H)";
  M.big_unit = "dBm";
  M.limit = lim;
  e = cat_str(b, "limit ");
  e = ez_fmt_fixed(e, lim, 0);
  cat_str(e, " dBc");
  M.limit_label = keep(b);
  // rows that do not need a measurement
  e = ez_fmt_uint(b, tx_att);
  cat_str(e, " dB");
  M.rows[2] = (ez_item_t){"EXTERNAL ATTENUATOR  (JOG)", keep(b), 0, tx_att == 0};
  // the input level that belongs to the shown fundamental; before it, the live one
  float in = tx_n ? tx_held_input() : tx_input;
  if (in > -149) {
    e = ez_fmt_fixed(b, in, 1);
    cat_str(e, " dBm");
    M.rows[3] = (ez_item_t){"AT THE RF INPUT", keep(b), in <= -10.0f, in > -10.0f};
  } else M.rows[3] = (ez_item_t){"AT THE RF INPUT", "-", 0, 0};
  M.rows[0] = (ez_item_t){"WORST", "-", 0, 0};
  M.rows[1] = (ez_item_t){"MARGIN", "-", 0, 0};
  M.n_rows = 4;
  // safety first: the live input level, whatever else is going on
  bool att_ok = tx_test_res == TR_OK;              // ATT TEST: the harmonics are the transmitter's
  if (tx_input > 0.0f)
    M.banner = "DANGER: over 0 dBm at the RF input (max +6). Add attenuation now";
  else if (tx_test != TT_IDLE)
    M.banner = "ATT TEST running: keep the transmitter keyed";
  else if (tx_test_res == TR_FAIL)
    M.banner = "ATT TEST: the tinySA makes harmonics. Add external attenuation";
  else if (tx_input > -10.0f && !att_ok)
    M.banner = tx_kmax == 1 ? "Over -10 dBm at the input: add attenuation"   // POWER ONLY: no ATT TEST
                            : "Over -10 dBm at the input: add attenuation, or ATT TEST (tap the bars)";
  if (att_ok) M.chip[2] = "ATT TEST OK";
  if (tx_out_of_range) {
    M.verdict = "NO SIGNAL";
    M.verdict_warn = 1;
    M.sub = "Turn on Ultra mode in Settings";
    e = cat_str(b, "This band is above ");
    ez_fmt_freq(e, maxFreq, 0);
    M.banner = keep(b);
    return;
  }
  if (!tx_n) {
    M.verdict = tx_found ? "MEASURING" : "NO SIGNAL";
    M.verdict_warn = !tx_found;
    if (!tx_found) {
      e = cat_str(b, "Key the transmitter on ");
      e = cat_str(e, bd_name);
      M.sub = keep(b);
    } else {
      e = cat_str(b, "Harmonic ");
      e = ez_fmt_uint(e, tx_stage ? tx_stage : 1);
      e = cat_str(e, " of ");
      ez_fmt_uint(e, tx_kmax);
      M.sub = keep(b);
    }
    return;
  }
  float p0 = tx_res[0];
  ez_fmt_fixed(b, p0, 1);
  M.big = keep(b);
  e = fmt_power(b, p0);
  e = cat_str(e, " at ");
  ez_fmt_freq(e, tx_f0, 4);
  M.sub = keep(b);
  int worst = -1;
  float wdbc = -200;
  M.n_harm = tx_n - 1;
  for (int k = 1; k < tx_n; k++) {
    float dbc = tx_res[k] - p0;
    M.harm[k - 1] = dbc;
    if (dbc > wdbc) { wdbc = dbc; worst = k; }
  }
  bool clean = worst < 0 || wdbc <= lim;
  M.verdict = clean ? "CLEAN" : "HARMONICS HIGH";
  M.verdict_good = clean;
  M.verdict_warn = !clean;
  if (tx_n < tx_kmax) {                           // not every harmonic yet
    M.verdict = tx_found ? "MEASURING" : "INCOMPLETE";
    M.verdict_good = 0;
    M.verdict_warn = !tx_found;
  }
  if (tx_kmax < 2) {                              // 2H above the range (5.8 GHz, or Ultra mode off)
    M.verdict = "POWER ONLY";
    M.verdict_good = 0;
    M.verdict_warn = 0;
    if (!M.banner) {
      e = cat_str(b, "2H is above ");
      e = ez_fmt_freq(e, maxFreq, 0);
      cat_str(e, ": no harmonics to check");
      M.banner = keep(b);
    }
  }
  // Over -10 dBm the tinySA may make harmonics of its own: no verdict from these
  // numbers, unless ATT TEST showed that it does not
  if (tx_held_input() > -10.0f && !att_ok) M.verdict = "INPUT TOO STRONG", M.verdict_good = 0, M.verdict_warn = 1;
  if (tx_test_res == TR_FAIL) M.verdict = "TINYSA HARMONICS", M.verdict_good = 0, M.verdict_warn = 1;
  if (tx_test != TT_IDLE) M.verdict = "ATT TEST", M.verdict_good = 0, M.verdict_warn = 0;
  if (worst > 0) {
    e = ez_fmt_uint(b, worst + 1);
    e = cat_str(e, "H  ");
    e = ez_fmt_fixed(e, wdbc, 0);
    cat_str(e, " dBc");
    M.rows[0] = (ez_item_t){"WORST", keep(b), clean, !clean};
    e = ez_fmt_fixed(b, lim - wdbc, 0);
    cat_str(e, " dB");
    M.rows[1] = (ez_item_t){"MARGIN", keep(b), clean, !clean};
  }
}

static void tx_att_step(int dir)
{
  int a = tx_att + dir * 10;
  if (a < 0 || a > TX_ATT_MAX) return;
  tx_att = a;
  tx_apply();
}

// Full screen: every harmonic with frequency, level and dBc. The measurement goes on.
EZ_GUARD static void model_txdetail(void)
{
  char b[EZ_LINE], *e;
  model_tx();                                     // the same chips, verdict and banner
  M.screen = EZ_SCR_TXDETAIL;
  M.title = "HARMONICS";
  memset(M.keys, 0, sizeof M.keys);
  M.keys[0] = "RESET"; M.keys[1] = tx_test != TT_IDLE ? "STOP TEST" : "ATT TEST"; M.keys[2] = "BACK"; M.main_key = 2;
  int kmax = tx_n > tx_kmax ? tx_n : tx_kmax;
  if (!kmax) kmax = 1;
  M.hn = kmax;
  for (int k = 0; k < kmax; k++) {
    M.hval[k] = k < tx_n;
    M.hf[k] = k < tx_n ? tx_hf[k] : tx_f0 * (k + 1);
    M.hdbm[k] = tx_res[k];
  }
  if (!tx_n) M.hf[0] = 0;
  if (tx_out_of_range) return;                    // the sub line of model_tx: Ultra mode
  // the summary under the rows: ATT TEST, or the worst one against the limit
  if (tx_test != TT_IDLE) {
    e = cat_str(b, "ATT TEST ");
    e = cat_str(e, tx_test == TT_RUN_A ? "1/2" : "2/2");
    e = cat_str(e, ", internal ");
    e = ez_fmt_fixed(e, tx_test_att[tx_test == TT_RUN_A ? 0 : 1], 0);
    e = cat_str(e, " dB: ");
    e = ez_fmt_uint(e, tx_stage ? tx_stage : 1);
    cat_str(e, "H");
    M.sub = keep(b);
  } else if (tx_test_res == TR_OK) {
    e = cat_str(b, "ATT TEST OK: changed ");
    e = ez_fmt_fixed(e, tx_test_dev, 1);
    cat_str(e, " dB at most");
    M.sub = keep(b);
  } else if (tx_test_res == TR_FAIL) {
    e = ez_fmt_uint(b, tx_test_k + 1);
    e = cat_str(e, "H changed ");
    e = ez_fmt_fixed(e, tx_test_dev, 1);
    cat_str(e, " dB with 10 dB more inside");
    M.sub = keep(b);
  } else if (tx_test_res == TR_STOPPED) {
    M.sub = "ATT TEST stopped: keep the PTT pressed";
  } else if (tx_test_res == TR_NEED_SIGNAL) {
    M.sub = "ATT TEST: key the transmitter first";
  } else if (tx_test_res == TR_TOO_STRONG) {
    M.sub = "ATT TEST: over 0 dBm, add attenuation";
  } else if (tx_n > 1 && M.rows[0].value && M.rows[1].value) {
    e = cat_str(b, "worst ");
    e = cat_str(e, M.rows[0].value);
    e = cat_str(e, ",  margin ");
    cat_str(e, M.rows[1].value);
    M.sub = keep(b);
  } else if (tx_kmax && tx_kmax < TX_HARM) {
    M.sub = "higher ones: above the range of the tinySA";
  } else M.sub = NULL;
}

//------------------------------------------------------------------------------
// Signal Generator: the low output (M_GENLOW). The hardware takes a change on the
// next pass of the sweep loop, so the sweep runs all the time on this screen.
//------------------------------------------------------------------------------
#define GEN_SINE_MAX 800000000ULL            // above: a square wave, the level is not calibrated
#define GEN_MIN      10000                   // the low output starts at 10 kHz

static void gen_apply(void)
{
  if (setting.mode != M_GENLOW) {
    no_external_gain();                           // before the mode change: TRACE_TEMP is the reference
    set_mode(M_GENLOW);                           // starts muted
  }
  no_external_gain();
  gen_freq = clamp_freq(gen_freq);
  if (gen_freq < GEN_MIN) gen_freq = GEN_MIN;
  set_sweep_frequency(ST_CW, gen_freq);
  set_level(gen_level_x10 / 10.0f);
  gen_level_x10 = (int16_t)lroundf(setting.level * 10.0f);   // as clamped by the core
  const genmod_t *g = &gen_mods[gen_mod];
  if (g->mod == MO_AM) set_depth(g->depth);
  if (g->mod == MO_WFM) set_deviation(g->dev);
  set_modulation_frequency(1000);
  set_modulation(g->mod);
  setting.mute = !gen_on;
  dirty = true;
  sweep_on();
  ez_store();
}

// Leaving the generator: output off, back to the input mode, and one pass of the
// sweep loop so the hardware really stops sending
static void gen_stop(void)
{
  gen_on = false;
  setting.mute = true;
  set_modulation(MO_NONE);
  set_mode(M_LOW);
  dirty = true;
  resume_once(1);
}

static void gen_change(int dir)
{
  switch (gen_field) {
  case 0: {
    freq_t st = gen_steps[gen_step];
    if (dir < 0 && gen_freq < GEN_MIN + st) return;
    gen_freq = dir > 0 ? gen_freq + st : gen_freq - st;
    break;
  }
  case 1: gen_level_x10 += dir * 10; break;
  case 2: gen_mod = (gen_mod + GEN_MODS + dir) % GEN_MODS; break;
  }
  gen_apply();
}

EZ_GUARD static void model_gen(void)
{
  char b[EZ_LINE], *e;
  M.screen = EZ_SCR_GEN;
  M.title = "SIGNAL GENERATOR";
  bool square = gen_freq > GEN_SINE_MAX;
  M.chip[0] = square ? "SQUARE WAVE" : "SINE";
  M.chip_warn = square;
  // digits only for the huge font: MHz, 3 decimals below 1 GHz, 2 above
  {
    uint32_t khz = (uint32_t)((gen_freq + 500) / 1000);
    e = ez_fmt_uint(b, khz / 1000);
    *e++ = '.';
    uint32_t r = khz % 1000;
    if (gen_freq >= 1000000000ULL) { r = (r + 5) / 10; if (r > 99) r = 99; *e++ = '0' + r / 10; *e++ = '0' + r % 10; }
    else { *e++ = '0' + r / 100; *e++ = '0' + r / 10 % 10; *e++ = '0' + r % 10; }
    *e = 0;
  }
  M.gen_freq = keep(b);
  ez_fmt_fixed(b, gen_level_x10 / 10.0f, 1);
  M.gen_level = keep(b);
  M.gen_mod = gen_mods[gen_mod].name;
  M.gen_field = gen_field;
  M.gen_on = gen_on;
  ez_fmt_freq(b, gen_steps[gen_step], 0);
  M.gen_step = keep(b);
  e = cat_str(b, "Level ");
  e = ez_fmt_fixed(e, level_min(), 0);
  e = cat_str(e, " to ");
  e = ez_fmt_fixed(e, level_max(), 0);
  e = cat_str(e, " dBm. ");
  cat_str(e, square ? "Above 800 MHz: square wave, level not calibrated."
                    : "Jog changes the marked value, a press moves to the next.");
  M.note = keep(b);
  M.keys[0] = "FIELD"; M.keys[1] = "STEP"; M.keys[2] = "TYPE"; M.keys[3] = "ON / OFF"; M.keys[4] = "MENU";
  M.main_key = 3;
}

//------------------------------------------------------------------------------
// Filter Test with a noise source: the tinySA Ultra has no tracking generator.
// 1. noise source straight to RF: the mean of FILT_REF sweeps is the reference
//    (toggle_normalize: kept in TRACE_TEMP, subtracted from every sweep after it);
// 2. the filter in between: the mean since MEASURE (AV_100) is its response in dB.
//------------------------------------------------------------------------------
#define FILT_REF   16                    // sweeps for the reference
#define FILT_READY 6                     // sweeps before the numbers mean something
enum { FILT_NONE, FILT_REF_RUN, FILT_DONE };
static uint8_t filt_state;
static uint16_t filt_count;              // sweeps since the mean started
static float filt_ref_level;             // mean level of the reference, dBm

static void filt_range(void)
{
  set_sweep_frequency(ST_START, clamp_freq((freq_t)filt_start * 1000));
  set_sweep_frequency(ST_STOP, clamp_freq((freq_t)filt_stop * 1000));
}

// Back to the start: no reference
static void filt_apply(void)
{
  if (setting.mode != M_LOW)
    set_mode(M_LOW);
  no_external_gain();                             // also drops an old reference
  filt_range();
  set_average(TRACE_ACTUAL, AV_100);
  filt_state = FILT_NONE;
  filt_count = 0;
  sweep_on();
  ez_store();
}

static void filt_normalize(void)
{
  no_external_gain();
  filt_range();
  set_average(TRACE_ACTUAL, AV_100);              // a new mean
  filt_state = FILT_REF_RUN;
  filt_count = 0;
  sweep_on();
}

// MEASURE: a new mean, e.g. after the filter went in
static void filt_restart(void)
{
  set_average(TRACE_ACTUAL, AV_100);
  filt_count = 0;
}

static void filt_analyze(void)
{
  if (filt_count < 0xffff) filt_count++;
  if (filt_state == FILT_REF_RUN && filt_count >= FILT_REF) {
    float sum = 0;
    for (int i = 0; i < sweep_points; i++) sum += actual_t[i];
    filt_ref_level = sum / sweep_points;
    toggle_normalize(TRACE_ACTUAL);               // from now on: dB against the reference
    filt_state = FILT_DONE;
    filt_restart();
  }
}

// Where the response crosses level going outwards from the peak; -1 / n: not in range.
// Interpolated between the two points around the crossing.
static float filt_edge(int peak, float level, int dir)
{
  int n = sweep_points;
  for (int i = peak; i + dir >= 0 && i + dir < n; i += dir) {
    float a = actual_t[i], b = actual_t[i + dir];
    if (b < level) {
      float t = (a - level) / (a - b);
      return i + dir * t;
    }
  }
  return dir < 0 ? -1 : n;
}

static freq_t filt_freq(float idx)
{
  freq_t f0 = getFrequency(0), f1 = getFrequency(sweep_points - 1);
  return f0 + (freq_t)((float)(f1 - f0) * idx / (sweep_points - 1));
}

// "2.41" with unit "MHz" or "kHz": digits only, for the huge font
static const char *fmt_width(char *b, freq_t w)
{
  if (w >= 1000000) { ez_fmt_fixed(b, w / 1e6f, w >= 100000000 ? 0 : w >= 10000000 ? 1 : 2); return "MHz"; }
  ez_fmt_fixed(b, w / 1e3f, w >= 100000 ? 0 : w >= 10000 ? 1 : 2);
  return "kHz";
}

EZ_GUARD static void model_filter(void)
{
  char b[EZ_LINE], *e;
  M.title = "FILTER TEST";
  if (filt_state != FILT_DONE) {
    M.screen = EZ_SCR_NORMALIZE;
    M.keys[0] = "START"; M.keys[1] = "STOP"; M.keys[2] = "REFERENCE"; M.keys[3] = "MENU";
    M.main_key = 2;
    e = cat_str(b, "Range ");
    e = ez_fmt_freq(e, (freq_t)filt_start * 1000, 3);
    e = cat_str(e, " to ");
    e = ez_fmt_freq(e, (freq_t)filt_stop * 1000, 3);
    cat_str(e, ". Press REFERENCE, wait, then put the filter in.");
    M.note = keep(b);
    if (filt_state == FILT_REF_RUN) {
      e = cat_str(b, "MEASURING THE REFERENCE  ");
      e = ez_fmt_uint(e, filt_count);
      e = cat_str(e, " / ");
      ez_fmt_uint(e, FILT_REF);
      M.verdict = keep(b);
    }
    return;
  }
  M.screen = EZ_SCR_FILTER;
  M.chip[0] = "NORMALIZED";
  if (actual_rbw_x10) { fmt_rbw(b); M.chip[1] = keep(b); }
  M.keys[0] = "START"; M.keys[1] = "STOP"; M.keys[2] = "REFERENCE"; M.keys[3] = "MEASURE"; M.keys[4] = "MENU";
  M.main_key = 3;
  M.big_label = EZ_MINUS "3 dB WIDTH";
  M.trace = actual_t;
  M.n_trace = sweep_points;
  M.f_start = getFrequency(0);
  M.f_stop = getFrequency(sweep_points - 1);
  M.ref = 5; M.range = 80;
  M.n_rows = 4;
  if (filt_ref_level < -95.0f)
    M.banner = "Weak reference: is the noise source on? Press REFERENCE again";
  if (filt_count < FILT_READY) {
    e = cat_str(b, "MEASURING ");
    e = ez_fmt_uint(e, filt_count);
    e = cat_str(e, " / ");
    ez_fmt_uint(e, FILT_READY);
    M.verdict = keep(b);
    M.sub = "MEASURE starts again after a change";
    return;
  }
  int n = sweep_points, peak = 0;
  for (int i = 1; i < n; i++) if (actual_t[i] > actual_t[peak]) peak = i;
  float top = actual_t[peak];
  float lo3 = filt_edge(peak, top - 3, -1), hi3 = filt_edge(peak, top - 3, 1);
  float lo40 = filt_edge(peak, top - 40, -1), hi40 = filt_edge(peak, top - 40, 1);
  bool lo_in = lo3 >= 0, hi_in = hi3 < n;
  M.limit = top - 3;
  M.limit_label = EZ_MINUS "3 dB";
  M.span_lo = lo_in ? (int16_t)lo3 : 0;
  M.span_hi = hi_in ? (int16_t)hi3 : n - 1;
  // insertion loss: at the peak, against the reference
  e = ez_fmt_fixed(b, -top < 0 ? 0 : -top, 1);
  cat_str(e, " dB");
  M.rows[0] = (ez_item_t){"INSERTION LOSS", keep(b), 0, 0};
  if (lo_in && hi_in) {
    freq_t fl = filt_freq(lo3), fh = filt_freq(hi3);
    M.verdict = "BAND PASS";
    M.big_unit = fmt_width(b, fh - fl);
    M.big = keep(b);
    e = cat_str(b, "centre ");
    ez_fmt_freq(e, (fl + fh) / 2, 3);
    M.sub = keep(b);
    e = ez_fmt_freq(b, fl, 3);
    e = cat_str(e, " / ");
    ez_fmt_freq(e, fh, 3);
    M.rows[1] = (ez_item_t){EZ_MINUS "3 dB EDGES", keep(b), 0, 0};
    if (lo40 >= 0 && hi40 < n) {
      freq_t w40 = filt_freq(hi40) - filt_freq(lo40);
      ez_fmt_freq(b, w40, 3);
      M.rows[2] = (ez_item_t){EZ_MINUS "40 dB WIDTH", keep(b), 0, 0};
      ez_fmt_fixed(b, (float)w40 / (float)(fh - fl), 1);
      M.rows[3] = (ez_item_t){"SHAPE FACTOR 40 / 3", keep(b), 0, 0};
    } else {
      M.rows[2] = (ez_item_t){EZ_MINUS "40 dB WIDTH", "outside the range", 0, 0};
      M.rows[3] = (ez_item_t){"SHAPE FACTOR 40 / 3", "-", 0, 0};
    }
    return;
  }
  if (lo_in || hi_in) {                           // one edge: low pass or high pass
    float edge = hi_in ? hi3 : lo3, e40 = hi_in ? hi40 : lo40;
    M.verdict = hi_in ? "LOW PASS" : "HIGH PASS";
    M.big_label = "CORNER (" EZ_MINUS "3 dB)";
    freq_t fc = filt_freq(edge);
    M.big_unit = fmt_width(b, fc);
    M.big = keep(b);
    M.sub = "the other edge is outside the range";
    ez_fmt_freq(b, fc, 3);
    M.rows[1] = (ez_item_t){EZ_MINUS "3 dB AT", keep(b), 0, 0};
    if (e40 >= 0 && e40 < n) {
      ez_fmt_freq(b, filt_freq(e40), 3);
      M.rows[2] = (ez_item_t){EZ_MINUS "40 dB AT", keep(b), 0, 0};
    } else M.rows[2] = (ez_item_t){EZ_MINUS "40 dB AT", "outside the range", 0, 0};
    M.rows[3] = (ez_item_t){"", NULL, 0, 0};
    M.n_rows = 3;
    return;
  }
  M.verdict = "FLAT";                             // no edge inside the range
  M.verdict_warn = 1;
  M.sub = "no -3 dB edge in the range: widen it, or is the filter in?";
  M.rows[1] = (ez_item_t){EZ_MINUS "3 dB EDGES", "outside the range", 0, 0};
  M.n_rows = 2;
}

//------------------------------------------------------------------------------
// Self test: the firmware's own (sa_core.c selftest()). While it runs the main loop
// calls selftest() instead of ui_process(); it calls ez_selftest_progress() after
// each test and while it waits for a touch, so the list is drawn from there.
//------------------------------------------------------------------------------
enum { ST_IDLE, ST_RUNNING, ST_DONE };
static void go(uint8_t screen);
static void list_open(uint8_t kind, uint8_t sel);
static uint8_t st_phase;
static uint8_t st_failed;            // fail or critical in the last full run
static const char *st_result;        // for the Settings list: "pass" / "2 failed", NULL not run
static char st_result_buf[16];

static void st_start(void)
{
  no_external_gain();
  sweep_mode = 0;                                 // as ui.c: stop the sweep first
  setting.test = 0;
  setting.test_argument = 0;
  st_phase = ST_RUNNING;
  sweep_mode = SWEEP_SELFTEST;
}

static int st_count(void)
{
  const char *c;
  int n = 0;
  while (n < EZ_ST_MAX && ez_selftest_state(n, &c) >= 0) n++;
  return n;
}

// Called from the self test (sweep thread): redraw when something changed
void ez_selftest_progress(void)
{
  static uint32_t last;
  if (st_phase != ST_RUNNING) {                   // also when started from the console
    st_phase = ST_RUNNING;
    ez_screen = EZ_SCR_SELFTEST;
    last = 0;
  }
  const char *c, *hint;
  uint32_t sig = 1 + ez_selftest_step() * 7919u + ez_selftest_waiting(&hint) * 104729u + (uint32_t)(uintptr_t)hint;
  for (int i = 0; i < EZ_ST_MAX; i++) {
    int st = ez_selftest_state(i, &c);
    if (st < 0) break;
    sig = sig * 31u + (uint32_t)st;
  }
  if (sig == last || UI_OFF) return;
  last = sig;
  ez_redraw();
}

// After the last test: the firmware is back in its normal sweep
static void st_finish(void)
{
  const char *c;
  int n = st_count();
  st_failed = 0;
  for (int i = 0; i < n; i++)
    if (ez_selftest_state(i, &c) >= 2) st_failed++;
  if (st_failed) {
    char *e = ez_fmt_uint(st_result_buf, st_failed);
    cat_str(e, " failed");
    st_result = st_result_buf;
  } else st_result = "pass";
  st_phase = ST_DONE;
  sweep_off();
}

EZ_GUARD static void model_selftest(void)
{
  char b[EZ_LINE], *e;
  const char *c, *hint;
  M.screen = EZ_SCR_SELFTEST;
  M.title = "SELF TEST";
  M.st_cur = -1;
  if (st_phase == ST_IDLE) {
    M.note = "The tinySA checks itself with its own test signal; this takes a while. "
             "Your settings and calibration stay as they are. Then press START.";
    M.keys[0] = "START"; M.keys[1] = "BACK"; M.main_key = 0;
    return;
  }
  int n = st_count(), fails = 0, done = 0;
  M.st_n = n;
  for (int i = 0; i < n; i++) {
    int st = ez_selftest_state(i, &c);
    M.st_status[i] = st;
    M.st_cause[i] = c;
    if (st >= 2) fails++;
    if (st != 0) done++;
  }
  bool waiting = ez_selftest_waiting(&hint);
  if (st_phase == ST_RUNNING) {
    int step = ez_selftest_step();
    if (!waiting && step < n) M.st_cur = step;
    e = cat_str(b, "RUNNING TEST ");
    e = ez_fmt_uint(e, (step < n ? step : n - 1) + 1);
    e = cat_str(e, " OF ");
    ez_fmt_uint(e, n);
    M.verdict = keep(b);
    if (waiting && !fails && done == n) {         // all passed, the test waits for a touch to end
      M.verdict = "ALL PASSED. TOUCH THE SCREEN";
      M.verdict_good = 1;
    } else if (waiting && hint) M.banner = hint;
    return;
  }
  if (fails) {
    e = ez_fmt_uint(b, fails);
    e = cat_str(e, " OF ");
    e = ez_fmt_uint(e, n);
    cat_str(e, " TESTS FAILED");
    M.verdict = keep(b);
    M.verdict_warn = 1;
  } else if (done < n) {
    M.verdict = "STOPPED BEFORE THE END";
    M.verdict_warn = 1;
  } else {
    e = cat_str(b, "ALL ");
    e = ez_fmt_uint(e, n);
    cat_str(e, " TESTS PASSED");
    M.verdict = keep(b);
    M.verdict_good = 1;
  }
  M.keys[0] = "AGAIN"; M.keys[1] = "BACK"; M.main_key = 0;
}

//------------------------------------------------------------------------------
// Keypad
//------------------------------------------------------------------------------
static uint8_t kp_sel, kp_return, kp_target;   // target: 0 the screen's frequency, 1 start, 2 stop
enum { KP_FREQ, KP_DATE, KP_TIME };              // what the keypad is for
static uint8_t kp_mode;
static void note(const char *text);
static const char *kp_title = "FREQUENCY";
static char kp_text[16];

// "433.92" and a unit to Hz, without floats; 0 if it does not parse
static freq_t kp_parse(const char *s, freq_t unit)
{
  freq_t v = 0, frac_unit = unit;
  bool dot = false, digits = false;
  for (; *s; s++) {
    if (*s == '.') { if (dot) return 0; dot = true; continue; }
    if (*s < '0' || *s > '9') return 0;
    digits = true;
    if (!dot) v = v * 10 + (freq_t)(*s - '0') * unit;
    else if (frac_unit >= 10) { frac_unit /= 10; v += (freq_t)(*s - '0') * frac_unit; }
    if (v > 100000000000ULL) return 0;          // nonsense, and no overflow further on
  }
  return digits ? v : 0;
}

static void kp_open_for(uint8_t target, const char *title)
{
  kp_target = target;
  kp_title = title;
  kp_return = ez_screen;
  kp_text[0] = 0;
  kp_mode = KP_FREQ;
  kp_sel = 11;                 // MHz
  ez_screen = EZ_SCR_KEYPAD;
}
static void kp_open(void) { kp_open_for(0, "FREQUENCY"); }

//------------------------------------------------------------------------------
// Date and time (Settings): the keypad as a plain number, first the date
// (YYYYMMDD), then the time (HHMM); then the clock of the tinySA is set. The
// clock runs on the battery while the tinySA is off; it names the files on the
// SD card.
//------------------------------------------------------------------------------
static int atoi_n(const char *s, int n)
{
  int v = 0;
  while (n--) v = v * 10 + (*s++ - '0');
  return v;
}
static uint32_t kp_date_bcd;                      // the date typed, as the RTC wants it

static uint32_t to_bcd(uint32_t v) { return (v / 10) << 4 | v % 10; }
static uint32_t from_bcd(uint32_t v) { return (v >> 4) * 10 + (v & 15); }

// "2026-12-13 20:27" from the clock
static char *fmt_clock(char *p)
{
  uint32_t tr = rtc_get_tr_bcd();                 // TR first, then DR
  uint32_t dr = rtc_get_dr_bcd();
  return p + plot_printf(p, 20, "20%02d-%02d-%02d %02d:%02d", from_bcd(dr >> 16 & 0xff),
                         from_bcd(dr >> 8 & 0x1f), from_bcd(dr & 0x3f),
                         from_bcd(tr >> 16 & 0x3f), from_bcd(tr >> 8 & 0x7f));
}

static void kp_open_clock(uint8_t mode)
{
  kp_open_for(0, mode == KP_DATE ? "DATE" : "TIME");
  kp_return = EZ_SCR_LIST;
  kp_mode = mode;
}

static void kp_clock_ok(void)
{
  const char *t = kp_text;
  int n = strlen(t), v[3];
  if (kp_mode == KP_DATE) {
    static const uint8_t mdays[12] = {31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (n != 8) { note("Type 8 digits: YYYYMMDD"); return; }
    v[0] = atoi_n(t, 4); v[1] = atoi_n(t + 4, 2); v[2] = atoi_n(t + 6, 2);
    bool leap = v[0] % 4 == 0;
    if (v[0] < 2000 || v[0] > 2099 || v[1] < 1 || v[1] > 12 || v[2] < 1 ||
        v[2] > mdays[v[1] - 1] - (v[1] == 2 && !leap)) {
      note("Not a valid date");
      kp_text[0] = 0;
      return;
    }
    // the weekday, 1 Monday ... 7 Sunday (Sakamoto)
    static const uint8_t mo[12] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    int y = v[0] - (v[1] < 3);
    int wd = (y + y / 4 - y / 100 + y / 400 + mo[v[1] - 1] + v[2]) % 7;   // 0 Sunday
    kp_date_bcd = to_bcd(v[0] - 2000) << 16 | (uint32_t)(wd ? wd : 7) << 13 | to_bcd(v[1]) << 8 | to_bcd(v[2]);
    kp_open_clock(KP_TIME);
    return;
  }
  if (n != 4) { note("Type 4 digits: HHMM"); return; }
  v[0] = atoi_n(t, 2); v[1] = atoi_n(t + 2, 2);
  if (v[0] > 23 || v[1] > 59) { note("Not a valid time"); kp_text[0] = 0; return; }
  rtc_set_time(kp_date_bcd, to_bcd(v[0]) << 16 | to_bcd(v[1]) << 8);
  kp_mode = KP_FREQ;
  ez_screen = EZ_SCR_LIST;
  note("The clock is set");
}

static void kp_key(int k)
{
  int n = strlen(kp_text);
  if (kp_mode != KP_FREQ) {                       // date or time: digits, DEL, OK, CANCEL
    if (k <= EZ_KP_9 && n < (kp_mode == KP_DATE ? 8 : 4)) { kp_text[n] = '0' + k; kp_text[n + 1] = 0; }
    else if (k == EZ_KP_BACK) { if (n) kp_text[n - 1] = 0; }
    else if (k == EZ_KP_CANCEL) { kp_mode = KP_FREQ; ez_screen = kp_return; }
    else if (k == EZ_KP_MHZ) kp_clock_ok();
    return;
  }
  if (k <= EZ_KP_9 || k == EZ_KP_DOT) {
    if (n < (int)sizeof kp_text - 1) { kp_text[n] = k == EZ_KP_DOT ? '.' : '0' + k; kp_text[n + 1] = 0; }
    return;
  }
  if (k == EZ_KP_BACK) { if (n) kp_text[n - 1] = 0; return; }
  if (k == EZ_KP_CANCEL) { ez_screen = kp_return; return; }
  freq_t unit = k == EZ_KP_GHZ ? 1000000000u : k == EZ_KP_MHZ ? 1000000u : 1000u;
  freq_t f = kp_parse(kp_text, unit);
  ez_screen = kp_return;
  if (kp_return == EZ_SCR_CHANNEL) {
    if (kp_target == 5) {
      if (f < CP_MIN_WIDTH || f > CP_MAX_WIDTH || (f & 1)) { note("Width 25 kHz to 20 MHz, even Hz"); return; }
      cp_width = f;
    } else {
      if (!f || f > 10000000000ULL) { note("Invalid center frequency"); return; }
      cp_center = f;
    }
    cp_apply();
    return;
  }
  if (kp_target == 3 || kp_target == 4) {        // Custom range
    uint32_t k = (uint32_t)(f / 1000);
    if (f && k <= 7000000) {
      if (kp_target == 3) cust_lo = k; else cust_hi = k;
      if (cust_lo && cust_hi && cust_lo >= cust_hi) note("Stop must be above start");
      ez_store();
    }
    return;
  }
  if (f && kp_return == EZ_SCR_FILTER) {
    uint32_t k = (uint32_t)(f / 1000);
    if (k < 10) k = 10;                           // 10 kHz
    if (kp_target == 1 && k < filt_stop) filt_start = k;
    if (kp_target == 2 && k > filt_start) filt_stop = k;
    filt_apply();                                 // a new range needs a new reference
  }
  if (f && kp_return == EZ_SCR_GEN) {
    gen_freq = f;                                 // gen_apply keeps it inside the mode's range
    gen_apply();
  }
  if (f && kp_return == EZ_SCR_SIGNAL) {
    sc_target = f;                                // sc_apply keeps it inside the mode's range
    sc_apply();
  }
}

EZ_GUARD static void model_keypad(void)
{
  M.screen = EZ_SCR_KEYPAD;
  M.title = kp_title;
  M.kp_value = kp_text;
  M.kp_sel = kp_sel;
  if (kp_mode == KP_FREQ) return;
  // date or time: "2026-12-13", "20:27" as it is typed
  char b[EZ_LINE], *e = b;
  for (int i = 0; kp_text[i]; i++) {
    if (kp_mode == KP_DATE ? i == 4 || i == 6 : i == 2) *e++ = kp_mode == KP_DATE ? '-' : ':';
    *e++ = kp_text[i];
  }
  *e = 0;
  M.kp_value = keep(b);
  e = cat_str(b, kp_mode == KP_DATE ? "TYPE THE DATE: YYYYMMDD, THEN OK.  NOW " : "TYPE THE TIME: HHMM, THEN OK.  NOW ");
  fmt_clock(e);
  M.kp_hint = keep(b);
  M.kp_plain = true;
}

//------------------------------------------------------------------------------
// Lists: Settings, band groups, bands
//------------------------------------------------------------------------------
enum { LIST_SETTINGS, LIST_GROUPS, LIST_BANDS, LIST_FIRMWARE, LIST_CUSTOM };
static uint8_t list_kind, list_sel, list_group, list_owner = EZ_SCR_SCAN;

enum { SET_THEME, SET_CLOCK, SET_ULTRA, SET_SELFTEST, SET_TOUCH_CAL, SET_GREETING,
       SET_USB_DISK, SET_SD_UPDATE, SET_DFU, SET_ABOUT, SET_COUNT };

//------------------------------------------------------------------------------
// The SD card as a USB drive, and a firmware from the SD card
//------------------------------------------------------------------------------
static void show_now(const char *title, const char *big0, const char *big1, const char *text, const char *key);

#ifdef __USE_USB_MSC__
// USB DISK: the SD card is a USB drive on the computer (usb_msc.c), sweeping and
// drawing stop until it is ejected there, or a touch or the jog ends it. Also from
// the shell ("usbdisk on"). As ui.c of the original firmware.
void usb_disk_mode(void)
{
  DWORD blocks = 0;
  const char *error = NULL;
  chSysLock();
  msc_disk_mode = true;
  chSysUnlock();
  systime_t start = chVTGetSystemTimeX();
  while (shell_direct_cmd && chVTGetSystemTimeX() - start < MS2ST(2000))   // a command may use SPI1
    chThdSleepMilliseconds(5);
  if (shell_direct_cmd)
    error = "The tinySA is busy: try again.";
  else if (!SD_Inserted())
    error = "No SD card inserted.";
  else {
#ifdef __MCU_CLOCK_SHIFT__
    clock_at_48MHz();                             // the sweep shifts the MCU clock, which also clocks USB
#endif
    SD_PowerOff();                                // a full card initialization
    if ((disk_initialize(0) & STA_NOINIT) || disk_ioctl(0, GET_SECTOR_COUNT, &blocks) != RES_OK || blocks == 0)
      error = "SD card error.";
  }
  char b[40];
  plot_printf(b, sizeof b, "SD card, %d MB", (int)(blocks / 2048));
  if (error)
    show_now("USB DISK", error, NULL, "Touch the screen or press the jog to go back.", "BACK");
  else
    show_now("USB DISK", "The SD card is a USB drive", b,
             "Copy the files on the computer. Measuring is stopped. When you are done, eject "
             "the drive on the computer, then touch the screen or press the jog.", "DONE");
  ili9341_bulk_finish();                          // no SPI1 use from here until msc_medium_stop()
  msc_exit_request = false;
  touch_wait_release();
  if (!error)
    msc_medium_start(blocks);
  while (true) {
    if (touch_check() == EVT_TOUCH_PRESSED) break;
    if (btn_check() & EVT_BUTTON_SINGLE_CLICK) break;
    if (msc_exit_request) break;
    if (!error && (msc_eject_requested() || !SD_Inserted())) break;
    chThdSleepMilliseconds(40);
#ifdef __WATCHDOG__
    wdgReset(&WDGD1);
#endif
  }
  if (!error)
    msc_medium_stop();
  SD_PowerOff();                                  // the computer may have changed the card
  msc_exit_request = false;
  msc_enter_request = false;
  msc_disk_mode = false;
  touch_wait_release();
  operation_requested = OP_NONE;
  dirty = true;                                   // the hardware settings again on the next sweep
  ez_dirty = true;
}
#endif

// Install firmware from SD card: the .bin files in the card's top folder, then
// the versions side by side, then fw_update.c does the rest (and restarts).
#define FW_FILES 12
static char fw_name[FW_FILES][FF_LFN_BUF + 1];
static uint8_t fw_count;
static int8_t fw_pick = -1;                       // the file asked about, -1 none
static fw_header_t fw_new;

static bool is_bin(const char *n)
{
  int l = strlen(n);
  return l > 4 && n[l - 4] == '.' && (n[l - 3] | 32) == 'b' && (n[l - 2] | 32) == 'i' && (n[l - 1] | 32) == 'n';
}

// Read the list of .bin files; false and a note if there is no card or none
static bool fw_scan(void)
{
  fw_count = 0;
  fw_pick = -1;
  if (!SD_Inserted()) { note("No SD card inserted"); return false; }
  DIR dir;
  FILINFO fi;
  SD_PowerOff();
  if (f_mount(fs_volume, "", 1) != FR_OK || f_opendir(&dir, "") != FR_OK) { note("SD card error"); return false; }
  while (fw_count < FW_FILES && f_readdir(&dir, &fi) == FR_OK && fi.fname[0]) {
    if (fi.fattrib & (AM_DIR | AM_HID | AM_SYS)) continue;
    const char *n = is_bin(fi.fname) ? fi.fname : fi.altname;
    if (!is_bin(n)) continue;
    strncpy(fw_name[fw_count], n, FF_LFN_BUF);
    fw_name[fw_count][FF_LFN_BUF] = 0;
    fw_count++;
  }
  f_closedir(&dir);
  if (!fw_count) { note("No .bin file on the SD card"); return false; }
  return true;
}

// A file chosen: read its header, then ask
static void fw_ask(int i)
{
  int err = fwu_begin();
  if (err == FWU_OK) err = fwu_read_header(fw_name[i], &fw_new);
  fwu_end();
  if (err != FWU_OK) { note(fwu_error_text(err)); return; }
  fw_pick = i;
}

// INSTALL: check the whole file, then update; returns only on an error
static void fw_install(void)
{
  int i = fw_pick;
  fw_pick = -1;
  int err = fwu_begin();
  if (err == FWU_OK) err = fwu_read_header(fw_name[i], &fw_new);
  if (err == FWU_OK) {
    show_now("INSTALL FIRMWARE", "Checking the file ...", NULL, "This takes a few seconds.", NULL);
    err = fwu_prepare(fw_name[i], &fw_new);
  }
  if (err == FWU_OK) {
    fwu_draw_screen(&fw_new);
    fwu_start();                                  // writes the flash and restarts the tinySA
  }
  fwu_end();
  note(fwu_error_text(err));
}

static int list_count(void)
{
  return list_kind == LIST_SETTINGS ? SET_COUNT : list_kind == LIST_GROUPS ? GROUP_TOP + 1 :
         list_kind == LIST_FIRMWARE ? fw_count : list_kind == LIST_CUSTOM ? 3 :
         list_group == GRP_DEV ? dev_lines() : group_count(list_group);
}

EZ_GUARD static void model_list(void)
{
  char b[EZ_LINE], *e;
  M.screen = EZ_SCR_LIST;
  M.n_items = list_count();
  M.sel = list_sel;
  M.keys[0] = "UP"; M.keys[1] = "DOWN"; M.keys[3] = "BACK"; M.main_key = 2;
  if (list_kind == LIST_SETTINGS) {
    M.title = "SETTINGS";
    M.keys[2] = "CHANGE";
    M.items[SET_THEME]      = (ez_item_t){"Theme", ez_themes[ez_theme].name, 0, 0};
    fmt_clock(b);
    M.items[SET_CLOCK]      = (ez_item_t){"Date and time", keep(b), 0, 0};
    M.items[SET_ULTRA]      = (ez_item_t){"Ultra mode (above 800 MHz)", config.ultra ? "ON" : "OFF", config.ultra, 0};
    M.items[SET_SELFTEST]   = (ez_item_t){"Self test", st_result, st_failed == 0 && st_result, st_failed > 0};
    M.items[SET_TOUCH_CAL]  = (ez_item_t){"Touch calibration", "5 points", 0, 0};
    M.items[SET_GREETING]   = (ez_item_t){"Greeting at power on", ez_greet_off ? "OFF" : "ON", 0, 0};
    M.items[SET_USB_DISK]   = (ez_item_t){"SD card as USB drive", NULL, 0, 0};
    M.items[SET_SD_UPDATE]  = (ez_item_t){"Install firmware from SD card", NULL, 0, 0};
    M.items[SET_DFU]        = (ez_item_t){"Firmware update (DFU)", dfu_armed ? "press again" : NULL, 0, dfu_armed};
    M.items[SET_ABOUT]      = (ez_item_t){"EasySA " EZ_VERSION, VERSION, 0, 0};
    return;
  }
  if (list_kind == LIST_FIRMWARE) {
    if (fw_pick >= 0) {                           // ask: the versions side by side
      e = cat_str(b, "Installed: ");
      cat_str(e, fw_header.version);
      M.info_big[0] = keep(b);
      e = cat_str(b, "New: ");
      cat_str(e, fw_new.version);
      M.info_big[1] = keep(b);
      M.info_title = "INSTALL FIRMWARE?";
      M.info = fw_name[fw_pick];
      M.info2 = "Settings and calibration are kept. It takes about 15 seconds, then the "
                "tinySA restarts. Do not switch it off meanwhile.";
      memset(M.keys, 0, sizeof M.keys);
      M.keys[0] = "INSTALL"; M.keys[1] = "CANCEL"; M.main_key = 1;
      M.title = "INSTALL FIRMWARE";
      return;
    }
    M.title = "INSTALL FIRMWARE: FILE";
    M.keys[2] = "CHOOSE";
    for (int i = 0; i < fw_count; i++) M.items[i] = (ez_item_t){fw_name[i], NULL, 0, 0};
    return;
  }
  M.keys[2] = "OPEN";
  if (list_kind == LIST_GROUPS) {
    M.title = list_owner == EZ_SCR_TX ? "TRANSMITTER CHECK: GROUP" : "BAND SCAN: GROUP";
    for (int i = 0; i < GROUP_TOP; i++) {
      if (i == GRP_FPV || i == GRP_GNSS) {        // "first to last" says little here
        M.items[i] = (ez_item_t){group_name[i], i == GRP_FPV ? "ELRS, 1.3-5.8 GHz video, mil" :
                                 "GPS L1 L2 L5, Galileo E1 E5 E6", 0, 0};
        continue;
      }
      char *e = cat_str(b, band_name(group_band(i, 0)));
      e = cat_str(e, " to ");
      cat_str(e, i == GRP_DEV ? "ISM, cellular" : band_name(group_band(i, group_count(i) - 1)));
      M.items[i] = (ez_item_t){group_name[i], keep(b), 0, 0};
    }
    if (band_ok(BAND_CUSTOM)) fmt_range(b, BAND_CUSTOM);
    else cat_str(b, "your own start and stop");
    M.items[GROUP_TOP] = (ez_item_t){"Custom range", keep(b), 0, 0};
    return;
  }
  if (list_kind == LIST_CUSTOM) {                 // Custom range: start, stop, use it
    M.title = list_owner == EZ_SCR_TX ? "TRANSMITTER CHECK: CUSTOM" : "BAND SCAN: CUSTOM";
    M.keys[2] = "CHOOSE";
    for (int i = 0; i < 2; i++) {
      uint32_t k = i ? cust_hi : cust_lo;
      if (k) { e = fmt_khz_mhz(b, k); cat_str(e, " MHz"); }
      else cat_str(b, "-");
      M.items[i] = (ez_item_t){i ? "Stop" : "Start", keep(b), 0, 0};
    }
    bool ok = band_ok(BAND_CUSTOM);
    if (ok) fmt_range(b, BAND_CUSTOM);
    M.items[2] = (ez_item_t){"Use this range", ok ? keep(b) : "set start and stop first", 0,
                             ok && (freq_t)cust_hi * 1000 > maxFreq};
    return;
  }
  M.title = list_owner == EZ_SCR_TX ? "TRANSMITTER CHECK: BAND" : "BAND SCAN: BAND";
  int n = group_count(list_group);
  for (int i = 0; i < n && i < EZ_LIST_MAX; i++) {
    int k = group_band(list_group, i);
    fmt_range(b, k);
    bool high = (freq_t)band_hi(k) * 1000 > maxFreq;
    M.items[i] = (ez_item_t){band_name(k), keep(b), 0, high};
  }
  for (int i = n; list_group == GRP_DEV && i < EZ_LIST_MAX; i++) {   // the lists inside
    int g = dev_sub_at(i);
    if (g < 0) break;
    int c = group_count(g);
    plot_printf(b, sizeof b, c == 1 ? "%d band  >" : "%d bands  >", c);
    M.items[i] = (ez_item_t){group_name[g], keep(b), 0, 0};
  }
  if (list_group == GRP_CELL) M.title = list_owner == EZ_SCR_TX ? "TRANSMITTER CHECK: CELLULAR" : "BAND SCAN: CELLULAR";
  if (list_group == GRP_ISM) M.title = list_owner == EZ_SCR_TX ? "TRANSMITTER CHECK: ISM" : "BAND SCAN: ISM";
  if (list_group == GRP_FPV) M.title = list_owner == EZ_SCR_TX ? "TRANSMITTER CHECK: FPV" : "BAND SCAN: FPV";
  if (list_group == GRP_GNSS) M.title = list_owner == EZ_SCR_TX ? "TRANSMITTER CHECK: GNSS" : "BAND SCAN: GNSS";
}

static void list_open(uint8_t kind, uint8_t sel)
{
  list_kind = kind;
  list_sel = sel;
  ez_screen = EZ_SCR_LIST;
}

// Self test: back to its line in Settings
static void st_back(void)
{
  st_phase = ST_IDLE;
  go(EZ_SCR_LIST);
  list_open(LIST_SETTINGS, SET_SELFTEST);
}


//------------------------------------------------------------------------------
// Main menu
//------------------------------------------------------------------------------
enum {
  MENU_SIGNAL,
  MENU_SCAN,
  MENU_TX,
  MENU_CHANNEL,
  MENU_GEN,
  MENU_FILTER,
  MENU_SETTINGS,
  MENU_COUNT
};
static const char *const menu_label[MENU_COUNT] = {
  "Signal Check",
  "Band Scan",
  "Transmitter Check",
  "Channel Power",
  "Signal Generator",
  "Filter Test",
  "Settings"
};
static const char *const menu_note[MENU_COUNT] = {
  "How strong is a signal, and is it on the right frequency? Pick a frequency, read the level.",
  "Which signals are in a band? The strongest ones, in a list. Pick one to check it.",
  "A transmitter's power and its harmonics 2H to 6H, through an attenuator. Clean or not, against a limit.",
  "Integrated power in a channel and its two neighbors. Use a steady signal. Short packets can be missed.",
  "A test signal from the CAL port: frequency, level, AM or FM. It always starts switched off.",
  "The response of a filter, with a noise source: reference first, then the filter in between.",
  "Theme, Ultra mode, self test, touch calibration, firmware update.",
};
static uint8_t soon_title;

// DISPLAY ▲▼ in the main menu: the screen upside down (the original firmware's
// FLIP DISPLAY, kept in the config), after a question
static bool flip_ask;

static void flip_display(void)
{
  config.flip = !config.flip;
  ili9341_flip(config.flip);                      // touch and jog follow config.flip
  config_save();                                  // the whole screen is drawn again next
}

EZ_GUARD static void model_menu(void)
{
  char b[EZ_LINE];
  M.screen = EZ_SCR_MENU;
  M.title = "MAIN MENU";
  if (flip_ask) {
    M.info_title = "TURN THE DISPLAY?";
    M.info_big[0] = "The screen turns upside down.";
    M.info2 = "The touch and the jog turn with it. To turn it back, press DISPLAY again. "
              "The setting is kept over power off.";
    M.keys[0] = "TURN"; M.keys[1] = "CANCEL"; M.main_key = 1;
    return;
  }
  for (int i = 0; i < MENU_COUNT; i++) {
    M.items[i].label = menu_label[i];
    M.items[i].value = NULL;
  }
  ez_fmt_freq(b, sc_target, 3);
  M.items[MENU_SIGNAL].value = keep(b);
  M.items[MENU_SCAN].value = band_name(bs_band);
  M.items[MENU_TX].value = band_name(tx_band);
  ez_fmt_freq(b, cp_width, 1);
  M.items[MENU_CHANNEL].value = keep(b);
  M.items[MENU_GEN].value = gen_on ? "ON" : "off";
  {
    char *e = ez_fmt_freq(b, (freq_t)filt_start * 1000, 0);
    e = cat_str(e, " - ");
    ez_fmt_freq(e, (freq_t)filt_stop * 1000, 0);
    M.items[MENU_FILTER].value = keep(b);
  }
  M.n_items = MENU_COUNT;
  M.sel = menu_sel;
  M.note = menu_note[menu_sel];
  M.keys[0] = "UP"; M.keys[1] = "DOWN"; M.keys[2] = "OPEN"; M.keys[3] = EZ_KEY_FLIP; M.main_key = 2;
}

static void model_soon(void)
{
  M.screen = EZ_SCR_SOON;
  M.title = menu_label[soon_title];
  M.keys[0] = "MENU"; M.main_key = 0;
}

//------------------------------------------------------------------------------
// Navigation
//------------------------------------------------------------------------------
static void go(uint8_t screen)
{
  if (ez_screen == EZ_SCR_CHANNEL && screen != EZ_SCR_CHANNEL && screen != EZ_SCR_KEYPAD) {
    if (cp_prev_points && sweep_points != cp_prev_points) set_sweep_points(cp_prev_points);
    if (setting.rbw_x10 != cp_prev_rbw) set_RBW(cp_prev_rbw);
  }
  if (screen == EZ_SCR_CHANNEL && ez_screen != EZ_SCR_CHANNEL) {
    cp_prev_points = sweep_points;
    cp_prev_rbw = setting.rbw_x10;
  }
  if (setting.mode == M_GENLOW && screen != EZ_SCR_GEN && screen != EZ_SCR_KEYPAD)
    gen_stop();
  if (tx_test != TT_IDLE) tx_test_end(TR_STOPPED);   // the internal attenuator back to AUTO
  bs_info = false;
  ez_screen = screen;
  dfu_armed = 0;
  if (screen == EZ_SCR_CHANNEL) cp_apply();
  else if (screen == EZ_SCR_SIGNAL) sc_apply();
  else if (screen == EZ_SCR_SCAN) bs_apply();
  else if (screen == EZ_SCR_TX) tx_apply();
  else if (screen == EZ_SCR_GEN) gen_apply();
  else if (screen == EZ_SCR_FILTER) filt_apply();
  else if (screen != EZ_SCR_KEYPAD) sweep_off();      // nothing to measure on the other screens yet
  ez_dirty = true;
}

static void menu_open(int i)
{
  if (i == MENU_SIGNAL) go(EZ_SCR_SIGNAL);
  else if (i == MENU_SCAN) go(EZ_SCR_SCAN);
  else if (i == MENU_TX) go(EZ_SCR_TX);
  else if (i == MENU_CHANNEL) go(EZ_SCR_CHANNEL);
  else if (i == MENU_GEN) { gen_on = false; go(EZ_SCR_GEN); }
  else if (i == MENU_FILTER) go(EZ_SCR_FILTER);
  else if (i == MENU_SETTINGS) { go(EZ_SCR_LIST); list_open(LIST_SETTINGS, 0); }
  else { soon_title = i; go(EZ_SCR_SOON); }
}

// Band Scan: the selected signal in Signal Check
static void bs_check(void)
{
  if (!bs_n || !bs_current()) return;
  sc_target = getFrequency(bs_idx[bs_sel]);
  go(EZ_SCR_SIGNAL);
}

static void list_choose(int i)
{
  switch (list_kind) {
  case LIST_SETTINGS:
    switch (i) {
    case SET_THEME:      ez_theme = (ez_theme + 1) % EZ_THEME_COUNT; ez_store(); break;
    case SET_CLOCK:      kp_open_clock(KP_DATE); break;
    case SET_ULTRA:
      config.ultra = !config.ultra;
      update_min_max_freq();
      config_save();
      break;
    case SET_SELFTEST:   st_phase = ST_IDLE; go(EZ_SCR_SELFTEST); break;
    case SET_TOUCH_CAL:  touch_cal_exec(); break;
    case SET_GREETING:   ez_greet_off = !ez_greet_off; ez_store(); break;
#ifdef __USE_USB_MSC__
    case SET_USB_DISK:   usb_disk_mode(); break;
#endif
    case SET_SD_UPDATE:  if (fw_scan()) list_open(LIST_FIRMWARE, 0); break;
    case SET_DFU:
      if (dfu_armed) enter_dfu();
      dfu_armed = 1;
      break;
    }
    break;
  case LIST_GROUPS: {
    if (i == GROUP_TOP) { list_open(LIST_CUSTOM, band_ok(BAND_CUSTOM) ? 2 : 0); break; }
    list_group = i;
    // the band in use, if it is in this group (or in ISM / Cellular network, inside Radio and devices)
    int in_use = list_owner == EZ_SCR_TX ? tx_band : bs_band;
    int sel = band_group(in_use) == i && band_pos(in_use) >= 0 ? band_pos(in_use) : 0;
    if (i == GRP_DEV && is_sub(band_group(in_use))) sel = dev_sub_line(band_group(in_use));
    list_open(LIST_BANDS, sel);
    break;
  }
  case LIST_CUSTOM:
    if (i < 2) { kp_open_for(3 + i, i ? "STOP" : "START"); break; }
    if (!band_ok(BAND_CUSTOM)) { note("Set start and stop first"); break; }
    if (list_owner == EZ_SCR_TX) tx_band = BAND_CUSTOM;
    else bs_band = BAND_CUSTOM;
    go(list_owner);
    break;
  case LIST_FIRMWARE:
    fw_ask(i);
    break;
  case LIST_BANDS:
    if (list_group == GRP_DEV && dev_sub_at(i) >= 0) {   // ISM, Cellular network: their list
      int in_use = list_owner == EZ_SCR_TX ? tx_band : bs_band;
      list_group = dev_sub_at(i);
      list_open(LIST_BANDS, band_group(in_use) == list_group && band_pos(in_use) >= 0 ? band_pos(in_use) : 0);
      break;
    }
    if (list_owner == EZ_SCR_TX) tx_band = group_band(list_group, i);
    else bs_band = group_band(list_group, i);
    go(list_owner);
    break;
  }
  ez_dirty = true;
}

static void list_back(void)
{
  if (list_kind == LIST_FIRMWARE) { fw_pick = -1; list_open(LIST_SETTINGS, SET_SD_UPDATE); }
  else if (list_kind == LIST_BANDS && is_sub(list_group)) {
    int line = dev_sub_line(list_group);          // back to Radio and devices, on its line
    list_group = GRP_DEV;
    list_open(LIST_BANDS, line);
  }
  else if (list_kind == LIST_BANDS) list_open(LIST_GROUPS, list_group);
  else if (list_kind == LIST_CUSTOM) list_open(LIST_GROUPS, GROUP_TOP);
  else if (list_kind == LIST_GROUPS) go(list_owner);
  else go(EZ_SCR_MENU);
}

// BAND: first the groups, the one in use marked; a group opens its bands.
// BACK goes from the bands to the groups, and from the groups to the owner, the
// screen the band is chosen for.
static void band_list(uint8_t owner, uint8_t band)
{
  if (tx_test != TT_IDLE) tx_test_end(TR_STOPPED);
  int g = band_group(band);
  if (is_sub(g)) g = GRP_DEV;                     // ISM, Cellular network sit in Radio and devices
  if (g < 0) g = GROUP_TOP;                       // Custom range: the last line
  list_group = g < GROUP_TOP ? g : GRP_FPV;
  list_owner = owner;
  sweep_off();
  no_external_gain();
  list_open(LIST_GROUPS, g);
}

// Jog: up / down move, a press is the main action, a long press goes back
static void on_jog_move(int dir)
{
  if (ez_screen == EZ_SCR_SCAN && bs_info) { bs_info = false; return; }
  switch (ez_screen) {
  case EZ_SCR_MENU:   if (!flip_ask) menu_sel = (menu_sel + MENU_COUNT + dir) % MENU_COUNT; break;
  case EZ_SCR_LIST: {
    if (list_kind == LIST_FIRMWARE && fw_pick >= 0) break;
    int n = list_count();
    list_sel = (list_sel + n + dir) % n;
    dfu_armed = 0;
    break;
  }
  case EZ_SCR_SIGNAL: sc_step(dir); break;
  case EZ_SCR_CHANNEL: cp_step(dir); break;
  case EZ_SCR_SCAN:   if (bs_n) bs_sel = (bs_sel + bs_n + dir) % bs_n; break;
  case EZ_SCR_TX:
  case EZ_SCR_TXDETAIL: tx_att_step(dir); break;
  case EZ_SCR_GEN:    gen_change(dir); break;
  case EZ_SCR_KEYPAD:
    do kp_sel = (kp_sel + 16 + dir) % 16;          // date and time: skip the keys not shown
    while (kp_mode != KP_FREQ && (ez_kp_order[kp_sel] == EZ_KP_DOT || ez_kp_order[kp_sel] == EZ_KP_GHZ ||
                                  ez_kp_order[kp_sel] == EZ_KP_KHZ));
    break;
  }
  ez_dirty = true;
}

static void on_jog_press(void)
{
  if (ez_screen == EZ_SCR_SCAN && bs_info) { bs_info = false; return; }
  switch (ez_screen) {
  case EZ_SCR_MENU:   if (flip_ask) flip_ask = false; else menu_open(menu_sel); break;
  case EZ_SCR_LIST:
    if (list_kind == LIST_FIRMWARE && fw_pick >= 0) fw_pick = -1;   // the jog: CANCEL
    else list_choose(list_sel);
    break;
  case EZ_SCR_SIGNAL: sc_span = (sc_span + 1) % SC_SPANS; sc_apply(); break;
  case EZ_SCR_SCAN:   bs_check(); break;
  case EZ_SCR_CHANNEL: cp_bandwidth(); break;
  case EZ_SCR_TX:     ez_screen = EZ_SCR_TXDETAIL; break;   // the big view
  case EZ_SCR_TXDETAIL: ez_screen = EZ_SCR_TX; break;
  case EZ_SCR_GEN:    gen_field = (gen_field + 1) % 3; break;
  case EZ_SCR_FILTER:
    if (filt_state == FILT_DONE) filt_restart(); else filt_normalize();
    break;
  case EZ_SCR_KEYPAD: kp_key(ez_kp_order[kp_sel]); break;
  case EZ_SCR_SOON:   go(EZ_SCR_MENU); break;
  case EZ_SCR_SELFTEST: if (st_phase != ST_RUNNING) st_start(); break;
  }
  ez_dirty = true;
}

static void on_jog_long(void)
{
  if (ez_screen == EZ_SCR_KEYPAD) ez_screen = kp_return;
  else if (ez_screen == EZ_SCR_LIST) list_back();
  else if (ez_screen == EZ_SCR_SELFTEST) st_back();
  else if (ez_screen == EZ_SCR_TXDETAIL) ez_screen = EZ_SCR_TX;
  else go(EZ_SCR_MENU);
  ez_dirty = true;
}

static void on_key(int k)
{
  if (ez_screen == EZ_SCR_SCAN && bs_info) { bs_info = false; return; }   // CLOSE
  switch (ez_screen) {
  case EZ_SCR_MENU:
    if (flip_ask) {                               // TURN, CANCEL
      flip_ask = false;
      if (k == 0) flip_display();
      break;
    }
    if (k == 0) on_jog_move(-1);
    else if (k == 1) on_jog_move(1);
    else if (k == 2) menu_open(menu_sel);
    else if (k == 3) flip_ask = true;             // DISPLAY: ask first
    break;
  case EZ_SCR_LIST:
    if (list_kind == LIST_FIRMWARE && fw_pick >= 0) {   // INSTALL, CANCEL
      if (k == 0) fw_install();
      else fw_pick = -1;
      break;
    }
    if (k == 0) on_jog_move(-1);
    else if (k == 1) on_jog_move(1);
    else if (k == 2) list_choose(list_sel);
    else if (k == 3) list_back();
    break;
  case EZ_SCR_CHANNEL:
    if (k == 0) kp_open_for(0, "CHANNEL CENTER");
    else if (k == 1) {
      int i = 0;
      while (i < 3 && cp_presets[i] <= cp_center) i++;
      cp_center = cp_presets[i % 3];
      cp_apply();
    }
    else if (k == 2) cp_bandwidth();
    else if (k == 3) kp_open_for(5, "CHANNEL WIDTH");
    else if (k == 4) go(EZ_SCR_MENU);
    break;
  case EZ_SCR_SIGNAL:
    if (k == 0) sc_step(-1);
    else if (k == 1) kp_open();
    else if (k == 2) sc_step(1);
    else if (k == 3) { sc_span = (sc_span + 1) % SC_SPANS; sc_apply(); }
    else if (k == 4) go(EZ_SCR_MENU);
    break;
  case EZ_SCR_SCAN:
    if (k == 0) band_list(EZ_SCR_SCAN, bs_band);
    else if (k == 1) { bs_hold = !bs_hold; bs_apply(); }
    else if (k == 2) bs_check();
    else if (k == 3) go(EZ_SCR_MENU);
    break;
  case EZ_SCR_TX:
    if (k == 0) { tx_att = tx_att >= TX_ATT_MAX ? 0 : tx_att + 10; tx_apply(); }
    else if (k == 1) { tx_limit = (tx_limit + 1) % TX_LIMITS; ez_store(); }
    else if (k == 2) band_list(EZ_SCR_TX, tx_band);
    else if (k == 3) tx_apply();                  // RESET
    else if (k == 4) go(EZ_SCR_MENU);
    break;
  case EZ_SCR_TXDETAIL:
    if (k == 0) tx_apply();                       // RESET
    else if (k == 1) tx_test_start();             // ATT TEST, or STOP TEST
    else ez_screen = EZ_SCR_TX;                   // BACK
    break;
  case EZ_SCR_GEN:
    if (k == 0) gen_field = (gen_field + 1) % 3;
    else if (k == 1) { gen_step = (gen_step + 1) % GEN_STEPS; ez_store(); }
    else if (k == 2) kp_open();
    else if (k == 3) { gen_on = !gen_on; gen_apply(); }
    else if (k == 4) go(EZ_SCR_MENU);
    break;
  case EZ_SCR_FILTER:
    if (k == 0) kp_open_for(1, "START FREQUENCY");
    else if (k == 1) kp_open_for(2, "STOP FREQUENCY");
    else if (k == 2) filt_normalize();
    else if (filt_state == FILT_DONE && k == 3) filt_restart();
    else go(EZ_SCR_MENU);                         // MENU: the last key in both layouts
    break;
  case EZ_SCR_SELFTEST:
    if (k == 0 && st_phase != ST_RUNNING) st_start();
    else if (k == 1) st_back();
    break;
  case EZ_SCR_SOON:
    go(EZ_SCR_MENU);
    break;
  }
  ez_dirty = true;
}

// Touch geometry follows ez_screens.c: menu and list rows, the Band Scan list
#define SCAN_LIST_Y (EZ_STATUS_H + 8 + 94 + 22 + 20)
#define SCAN_ROW_H  22
#define SCAN_POWER_X0 226            // the POWER column in ez_screens.c (right edge 292)
#define SCAN_POWER_X1 300

//------------------------------------------------------------------------------
// SAVE BMP and SAVE CSV in the status bar: the screen as a picture, the numbers of
// the measurement as a table, on the SD card. Names from the clock, e.g.
// EZ_261213_180512.bmp (yymmdd_hhmmss).
//------------------------------------------------------------------------------
static const char *ez_note;                       // a short message over the screen
static char ez_note_buf[48];
static systime_t ez_note_until;

static void note(const char *text)
{
  ez_note = text;
  ez_note_until = chVTGetSystemTimeX() + MS2ST(2500);
  ez_dirty = true;
}

static bool csv_screen(void)
{
  switch (ez_screen) {
  case EZ_SCR_SCAN: return bs_current();
  case EZ_SCR_SIGNAL:
  case EZ_SCR_TX:
  case EZ_SCR_TXDETAIL:
  case EZ_SCR_FILTER: return true;
  case EZ_SCR_CHANNEL: return cp_valid && cp_grid() && cp_rbw == actual_rbw_x10;
  default: return false;
  }
}

// Modified 2026-12-27: preserve existing captures and detect incomplete writes.
// Open a new file on the card; its name goes to name
static FRESULT sd_create(char *name, int size, const char *ext)
{
  uint32_t tr = rtc_get_tr_bcd();                 // TR first, then DR
  uint32_t dr = rtc_get_dr_bcd();
  FRESULT res = f_mount(fs_volume, "", 1);
  if (res != FR_OK) return res;
  // A second tap or a reset clock must never truncate a previous capture.
  for (unsigned i = 0; i < 100; i++) {
    if (!i) plot_printf(name, size, "EZ_%06x_%06x.%s", dr, tr, ext);
    else plot_printf(name, size, "EZ_%06x_%06x_%02u.%s", dr, tr, i, ext);
    res = f_open(fs_file, name, FA_CREATE_NEW | FA_WRITE);
    if (res != FR_EXIST) return res;
  }
  return FR_EXIST;
}

// FatFs can return FR_OK and a short byte count when the card fills up.
static FRESULT sd_write(const void *data, UINT size)
{
  UINT written = 0;
  FRESULT res = f_write(fs_file, data, size, &written);
  return res == FR_OK && written != size ? FR_DENIED : res;
}

static FRESULT sd_finish(FRESULT res, const char *name)
{
  FRESULT rc = f_close(fs_file);
  if (rc != FR_OK) return rc;
  // Only a newly created, cleanly closed partial file can be discarded.
  if (res == FR_DENIED) {
    rc = f_unlink(name);
    if (rc != FR_OK) return rc;
  }
  return res;
}

static void sd_result(FRESULT res, const char *name)
{
  if (res == FR_OK) {
    plot_printf(ez_note_buf, sizeof ez_note_buf, "Saved %s", name);
    note(ez_note_buf);
  } else if (res == FR_DENIED) note("SD full or write denied");
  else if (res == FR_EXIST) note("File names in use. Check clock");
  else note(res == FR_NOT_READY || res == FR_DISK_ERR ? "SD card error" : "Could not write the file");
}

static bool sd_check(void)
{
  if (SD_Inserted()) return true;
  note("No SD card inserted");
  return false;
}

static void bmp_u32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

// The screen as it is now: a 16 bit BMP (RGB565), bottom row first
EZ_GUARD static void save_bmp(void)
{
  if (!sd_check()) return;
  char name[FF_LFN_BUF];
  FRESULT res = sd_create(name, sizeof name, "bmp");
  if (res == FR_OK) {
    uint8_t h[122];
    const uint32_t size = 2 * LCD_WIDTH * LCD_HEIGHT;
    memset(h, 0, sizeof h);
    h[0] = 'B'; h[1] = 'M';
    bmp_u32(h + 2, size + sizeof h);              // file size
    bmp_u32(h + 10, sizeof h);                    // where the pixels start
    bmp_u32(h + 14, 108);                         // BITMAPV4HEADER
    bmp_u32(h + 18, LCD_WIDTH);
    bmp_u32(h + 22, LCD_HEIGHT);
    h[26] = 1;                                    // planes
    h[28] = 16;                                   // bits per pixel
    h[30] = 3;                                    // BI_BITFIELDS
    bmp_u32(h + 34, size);
    bmp_u32(h + 38, 0x0EC4);                      // 96 dpi
    bmp_u32(h + 42, 0x0EC4);
    bmp_u32(h + 54, 0xF800);                      // red, green, blue masks
    bmp_u32(h + 58, 0x07E0);
    bmp_u32(h + 62, 0x001F);
    h[70] = 'B'; h[71] = 'G'; h[72] = 'R'; h[73] = 's';   // sRGB
    res = sd_write(h, sizeof h);
    uint16_t *row = spi_buffer;                   // the file objects sit at its end
    for (int y = LCD_HEIGHT - 1; y >= 0 && res == FR_OK; y--) {
      ili9341_read_memory(0, y, LCD_WIDTH, 1, row);
      for (int i = 0; i < LCD_WIDTH; i++) row[i] = (uint16_t)(row[i] << 8 | row[i] >> 8);   // as BMP wants it
      res = sd_write(row, LCD_WIDTH * sizeof(uint16_t));
    }
    res = sd_finish(res, name);
  }
  sd_result(res, name);
}

static FRESULT csv_line(const char *text)
{
  return sd_write(text, strlen(text));
}

// The measurement as a table: the sweep (frequency, level), or the harmonics
EZ_GUARD static void save_csv_file(void)
{
  if (!csv_screen() || !sd_check()) return;
  char name[FF_LFN_BUF], b[EZ_LINE];
  FRESULT res = sd_create(name, sizeof name, "csv");
  if (res == FR_OK) {
    if (ez_screen == EZ_SCR_CHANNEL) {
      res = csv_line("Center (Hz),Width (Hz),RBW (Hz),Lower (dBm),Channel (dBm),Upper (dBm)\r\n");
      if (res == FR_OK) {
        plot_printf(b, sizeof b, "%U,%u,%u,%.2f,%.2f,%.2f\r\n", cp_center, cp_width, cp_rbw * 100u,
                    channel_power[0], channel_power[1], channel_power[2]);
        res = csv_line(b);
      }
    } else if (ez_screen == EZ_SCR_TX || ez_screen == EZ_SCR_TXDETAIL) {
      res = csv_line("Harmonic,Frequency (Hz),Level (dBm),Level (dBc)\r\n");
      for (int k = 0; k < tx_n && res == FR_OK; k++) {
        plot_printf(b, sizeof b, "%dH,%U,%.1f,%.1f\r\n", k + 1, (freq_t)tx_hf[k], tx_res[k], tx_res[k] - tx_res[0]);
        res = csv_line(b);
      }
    } else {
      res = csv_line(ez_screen == EZ_SCR_FILTER ? "Frequency (Hz),Response (dB)\r\n"
                                                : "Frequency (Hz),Level (dBm)\r\n");
      const float *data = ez_screen == EZ_SCR_SCAN ? display_trace : actual_t;
      for (int i = 0; i < sweep_points && res == FR_OK; i++) {
        plot_printf(b, sizeof b, "%U,%.2f\r\n", getFrequency(i), data[i]);
        res = csv_line(b);
      }
    }
    res = sd_finish(res, name);
  }
  sd_result(res, name);
}

static void on_touch(int x, int y)
{
  if (ez_screen == EZ_SCR_KEYPAD) {
    int i = ez_keypad_at(x, y);
    if (i >= 0) { kp_sel = i; kp_key(ez_kp_order[i]); }
    ez_dirty = true;
    return;
  }
  if (ez_screen == EZ_SCR_SCAN && bs_info) {     // the explanation: any tap closes it
    bs_info = false;
    ez_dirty = true;
    return;
  }
  if (y < EZ_STATUS_H) {                          // SAVE BMP, SAVE CSV
    int k = ez_status_key_at(x);
    if (k == EZ_SAVE_BMP) save_bmp();
    else if (k == EZ_SAVE_CSV) save_csv_file();
    return;
  }
  if (y >= EZ_KEYS_Y) {
    int k = ez_key_at(&M, x);
    if (k >= 0) on_key(k);
    return;
  }
  if (ez_screen == EZ_SCR_MENU && flip_ask) {
    // asking: only the keys count
  } else if (ez_screen == EZ_SCR_MENU && x < 300 && y >= EZ_STATUS_H) {
    int rh = (EZ_KEYS_Y - EZ_STATUS_H) / MENU_COUNT; if (rh > 44) rh = 44;
    int i = (y - EZ_STATUS_H) / rh;
    if (i < MENU_COUNT) { if (i == menu_sel) menu_open(i); else menu_sel = i; }
  } else if (ez_screen == EZ_SCR_LIST && list_kind == LIST_FIRMWARE && fw_pick >= 0) {
    // asking: only the keys count
  } else if (ez_screen == EZ_SCR_LIST && y >= EZ_STATUS_H) {
    int n = list_count();
    int rh = (EZ_KEYS_Y - EZ_STATUS_H) / n; if (rh > 34) rh = 34;
    int i = (y - EZ_STATUS_H) / rh;
    if (i < n) { if (i == list_sel) list_choose(i); else { list_sel = i; dfu_armed = 0; } }
  } else if (ez_screen == EZ_SCR_SIGNAL && y >= EZ_STATUS_H && y < EZ_STATUS_H + 142 && x < 250) {
    kp_open();                                    // tap the readout to type a frequency
  } else if (ez_screen == EZ_SCR_GEN && y >= EZ_STATUS_H) {
    if (x < 340) {
      int f = y < EZ_STATUS_H + 112 ? 0 : y < EZ_STATUS_H + 180 ? 1 : 2;
      if (f == 0 && gen_field == 0) kp_open();      // tap the frequency again to type it
      gen_field = f;
    } else if (y < EZ_STATUS_H + 16 + 96 + 16) {
      gen_on = !gen_on;                           // the OUTPUT box
      gen_apply();
    }
  } else if (ez_screen == EZ_SCR_TX && x >= 250 && y >= EZ_STATUS_H) {
    ez_screen = EZ_SCR_TXDETAIL;                  // the bars (right of the readout, 250 px in ez_screens.c)
  } else if (ez_screen == EZ_SCR_TXDETAIL && y >= EZ_STATUS_H) {
    ez_screen = EZ_SCR_TX;
  } else if (ez_screen == EZ_SCR_SCAN && y >= SCAN_LIST_Y - 20 && x >= SCAN_POWER_X0 && x < SCAN_POWER_X1) {
    // the POWER column (or its heading): what the number means
    int i = y < SCAN_LIST_Y ? bs_sel : (y - SCAN_LIST_Y) / SCAN_ROW_H;
    if (i < bs_n) { bs_sel = i; bs_info = true; }
  } else if (ez_screen == EZ_SCR_SCAN && y >= SCAN_LIST_Y) {
    int i = (y - SCAN_LIST_Y) / SCAN_ROW_H;
    if (i < bs_n) { if (i == bs_sel) bs_check(); else bs_sel = i; }
  }
  ez_dirty = true;
}

//------------------------------------------------------------------------------
// Drawing
//------------------------------------------------------------------------------
static int8_t battery_percent(void)
{
  int16_t v = adc_vbat_read();
  if (v <= 0) return -1;
  int p = (v - 3300) * 100 / (4200 - 3300);
  return p < 0 ? 0 : p > 100 ? 100 : p;
}

static void flush(int y, int h, const uint16_t *buf)
{
  (void)buf;                                      // it is spi_buffer
  ili9341_bulk(0, y, DT_DW, h);
}

//------------------------------------------------------------------------------
// The greeting at power on, typed out like on an old terminal. A touch or the jog
// skips it; Settings switches it off.
//------------------------------------------------------------------------------
static const char *const greet_line[2] = {"TOGETHER WE SOLVE", "TOUGH PROBLEMS"};

static bool greet_skip(void)
{
  if (!(operation_requested & (OP_TOUCH | OP_LEVER))) return false;
  if (operation_requested & OP_TOUCH) touch_wait_release();
  while (READ_PORT() & BUTTON_MASK) chThdSleepMilliseconds(10);
  chSysLock();
  operation_requested &= ~(OP_TOUCH | OP_LEVER);
  chSysUnlock();
  return true;
}

// Draws the greeting; after the first time only the rows of the box. Then waits
// until ms have passed since the start, drawing included.
static void greet_draw(int n0, int n1, int cur, int ms)
{
  static bool drawn;
  systime_t start = chVTGetSystemTimeX();
  ez_build_greeting(ez_theme, greet_line[0], n0, greet_line[1], n1, cur);
  if (drawn) dt_gfx_render(EZ_GREET_Y, EZ_GREET_Y + EZ_GREET_H, spi_buffer, SPI_BUFFER_SIZE, flush);
  else dt_gfx_render(0, DT_H, spi_buffer, SPI_BUFFER_SIZE, flush);
  drawn = true;
  systime_t used = chVTGetSystemTimeX() - start;
  if (used < MS2ST(ms)) chThdSleep(MS2ST(ms) - used);
}

static void greeting(void)
{
  int len[2] = {(int)strlen(greet_line[0]), (int)strlen(greet_line[1])};
  chThdSleepMilliseconds(300);
  for (int l = 0; l < 2; l++) {
    for (int n = 0; n <= len[l]; n++) {
      greet_draw(l ? len[0] : n, l ? n : 0, l, greet_line[l][n ? n - 1 : 0] == ' ' ? 20 : 35);
      if (greet_skip()) return;
    }
    for (int t = 0; t < 8; t++) {                 // a pause after the line, the cursor blinks
      greet_draw(len[0], l ? len[1] : 0, t & 1 ? -1 : l, 150);
      if (greet_skip()) return;
    }
  }
  for (int t = 0; t < 20; t++) {                  // 3 s to read it
    chThdSleepMilliseconds(150);
    if (greet_skip()) return;
  }
}

// A message on the whole screen, drawn at once (the keys as given, NULL none)
static void show_now(const char *title, const char *big0, const char *big1, const char *text, const char *key)
{
  memset(&M, 0, sizeof M);
  txt_n = 0;
  M.theme = ez_theme;
  M.battery = battery_percent();
  M.screen = ez_screen;
  M.title = title;
  M.info_title = title;
  M.info_big[0] = big0;
  M.info_big[1] = big1;
  M.info2 = text;
  M.keys[0] = key;
  M.main_key = key ? 0 : -1;
  ez_build(&M);
  dt_gfx_render(0, DT_H, spi_buffer, SPI_BUFFER_SIZE, flush);
}

EZ_GUARD static void ez_redraw(void)
{
  memset(&M, 0, sizeof M);
  txt_n = 0;
  M.theme = ez_theme;
  M.battery = battery_percent();
  M.marker = -1;
  M.limit = NAN;
  M.span_lo = M.span_hi = -1;
  M.main_key = -1;
  switch (ez_screen) {
  case EZ_SCR_MENU:   model_menu(); break;
  case EZ_SCR_LIST:   model_list(); break;
  case EZ_SCR_SIGNAL: model_signal(); break;
  case EZ_SCR_CHANNEL: model_channel(); break;
  case EZ_SCR_SCAN:   model_scan(); break;
  case EZ_SCR_TX:     model_tx(); break;
  case EZ_SCR_TXDETAIL: model_txdetail(); break;
  case EZ_SCR_GEN:    model_gen(); break;
  case EZ_SCR_FILTER: model_filter(); break;
  case EZ_SCR_SELFTEST: model_selftest(); break;
  case EZ_SCR_KEYPAD: model_keypad(); break;
  default:            model_soon(); break;
  }
  if (!M.info_title && ez_screen != EZ_SCR_KEYPAD)
    M.save_keys = 1 << EZ_SAVE_BMP | (csv_screen() ? 1 << EZ_SAVE_CSV : 0);
  if (ez_note) M.msg = ez_note;
  ez_build(&M);
  if (dt_gfx_overflow())                          // part of the screen is missing
    shell_printf("EasySA: screen %d too big for the display list\r\n", ez_screen);
  dt_gfx_render(0, DT_H, spi_buffer, SPI_BUFFER_SIZE, flush);
}

void ui_init(void)
{
  extStart(&EXTD1, &extcfg);
  touch_init();
  uint32_t size;
  void *mem = plot_borrow_memory(&size);       // the classic graph's buffers: it never draws in EasySA
  if (!dt_gfx_set_memory(mem, size)) {          // a build error: say so instead of a black screen
    ili9341_set_foreground(LCD_FG_COLOR);
    ili9341_set_background(LCD_BG_COLOR);
    ili9341_clear_screen();
    ili9341_drawstring_7x13("EasySA: display list memory too small (DT_MAX_PRIMS / DT_MAX_POINTS)", 5, 5);
  }
  ez_recall();
  bands_check();
  // The last session may have ended in an output mode: the generator must not stay on
  // behind the main menu
  if (MODE_OUTPUT(setting.mode)) {
    setting.mute = true;
    set_mode(M_LOW);
    resume_once(1);                               // one pass: the hardware follows
  }
  sweep_off();
  ez_dirty = true;
}

static volatile int8_t remote_jog;

void ez_remote_jog(int j)
{
  remote_jog = j;
  chSysLock();
  operation_requested |= OP_LEVER;                // stop the sweep, see to the UI
  chSysUnlock();
}

void ui_process(void)
{
  static bool greeted;
  if (!greeted) {
    greeted = true;
    if (!ez_greet_off) greeting();
    ez_dirty = true;
  }
  // the self test has ended (ui_process does not run while it runs)
  if (st_phase == ST_RUNNING && !(sweep_mode & SWEEP_SELFTEST)) {
    st_finish();
    ez_screen = EZ_SCR_SELFTEST;
    ez_dirty = true;
  }
  // a finished sweep: new numbers for the screen
  if (completed && (sweep_mode & SWEEP_ENABLE)) {
    if (ez_screen == EZ_SCR_SIGNAL) { sc_analyze(); ez_dirty = true; }
    else if (ez_screen == EZ_SCR_SCAN) { bs_analyze(); ez_dirty = true; }
    else if (ez_screen == EZ_SCR_TX || ez_screen == EZ_SCR_TXDETAIL) { tx_analyze(); ez_dirty = true; }
    else if (ez_screen == EZ_SCR_CHANNEL) { cp_analyze(); ez_dirty = true; }
    else if (ez_screen == EZ_SCR_FILTER) { filt_analyze(); ez_dirty = true; }
  }
#ifdef __UI_OFF__
  bool wake = false;
#endif
  if (ui_back) {                                  // back from "ui off": start clean in the main menu
    ui_back = false;
    go(EZ_SCR_MENU);
  }
  if (remote_jog) {                               // the jog from the computer ("jog" command)
    int j = remote_jog;
    remote_jog = 0;
    if (j == 2) on_jog_press();
    else on_jog_move(j);
    ez_dirty = true;
  }
  static uint16_t previous_button_state = 0;
  int button_state = READ_PORT() & BUTTON_MASK;
  if ((operation_requested&OP_LEVER) || previous_button_state != button_state) {
#ifdef __UI_OFF__
    if (ui_off)
      wake = btn_check() != 0;
    else
#endif
    {
      int status = btn_check();
      if (status & EVT_BUTTON_SINGLE_CLICK) {
        if (btn_wait_release() == EVT_BUTTON_DOWN_LONG) on_jog_long();
        else on_jog_press();
      } else if (status & (EVT_UP | EVT_DOWN)) {
        do {
          on_jog_move(status & EVT_UP ? 1 : -1);
          ez_redraw();
          ez_dirty = false;
        } while ((status = btn_wait_release()) & (EVT_UP | EVT_DOWN));
      }
    }
    previous_button_state = READ_PORT() & BUTTON_MASK;
    chSysLock();
    operation_requested &= ~OP_LEVER;
    chSysUnlock();
  }
  if (operation_requested&OP_TOUCH) {
    int status = touch_check();
#ifdef __UI_OFF__
    if (ui_off) {
      if (status != EVT_TOUCH_NONE) {
        touch_wait_release();
        wake = true;
      }
    } else
#endif
    if (status == EVT_TOUCH_PRESSED || status == EVT_TOUCH_DOWN) {
      int x, y;
      touch_position(&x, &y);
      touch_wait_release();
      on_touch(x, y);
    }
    chSysLock();
    operation_requested &= ~OP_TOUCH;
    chSysUnlock();
  }
#ifdef __UI_OFF__
  if (wake)
    set_ui(true);
#endif
  touch_start_watchdog();
  if (ez_note && (int32_t)(chVTGetSystemTimeX() - ez_note_until) >= 0) {
    ez_note = NULL;                               // the message has been there long enough
    ez_dirty = true;
  }
  if (ez_dirty && !UI_OFF) {
    ez_dirty = false;
    ez_redraw();
  }
}

#pragma GCC pop_options
