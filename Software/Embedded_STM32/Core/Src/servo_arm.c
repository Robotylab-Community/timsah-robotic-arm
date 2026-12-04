#include "servo_arm.h"
#include "pca9685.h"
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

typedef struct {
  const char *name;
  uint8_t  channel;    /* PCA9685 output 0..15 */
  uint16_t min_us;     /* pulse at 0 deg */
  uint16_t max_us;     /* pulse at 180 deg */
  uint8_t  min_deg;    /* mechanical limits: calibrate on the real arm */
  uint8_t  max_deg;
  uint8_t  home_deg;
} servo_cfg_t;

/* ===== Edit this table for your arm ===== */
static const servo_cfg_t cfg[ARM_SERVO_COUNT] = {
  /* name          ch  min_us max_us  min max home */
  {"base",         0,  500,   2500,   0,  180, 90},
  {"shoulder",     1,  500,   2500,   0,  180, 90},
  {"elbow",        2,  500,   2500,   0,  180, 90},
  {"wrist_pitch",  3,  500,   2500,   0,  180, 90},
  {"wrist_roll",   4,  500,   2500,   0,  180, 90},
  {"gripper",      5,  500,   2500,   0,  180, 90},
};

#define START_STAGGER_MS   300
#define DEFAULT_SPEED_DPS  60    /* degrees per second */

/* Positions in centi-degrees so slow speeds still move every tick. */
static int32_t pos_cd[ARM_SERVO_COUNT];
static int32_t target_cd[ARM_SERVO_COUNT];
static bool enabled[ARM_SERVO_COUNT];
static int32_t speed_dps = DEFAULT_SPEED_DPS;
static bool i2c_error_reported;

static void report_i2c(HAL_StatusTypeDef st)
{
  if (st != HAL_OK && !i2c_error_reported) {
    printf("ERROR: I2C write to PCA9685 failed (check SDA/SCL/power)\r\n");
    i2c_error_reported = true;
  } else if (st == HAL_OK) {
    i2c_error_reported = false;
  }
}

static uint16_t pulse_for(uint8_t i, int32_t cd)
{
  return (uint16_t)(cfg[i].min_us + (int32_t)(cfg[i].max_us - cfg[i].min_us) * cd / 18000);
}

static void write_servo(uint8_t i)
{
  report_i2c(PCA9685_SetPulseUs(cfg[i].channel, pulse_for(i, pos_cd[i])));
}

void Arm_Init(void)
{
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
    pos_cd[i] = target_cd[i] = cfg[i].home_deg * 100;
    enabled[i] = false;
  }
}

void Arm_StartAtHome(void)
{
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
    pos_cd[i] = target_cd[i] = cfg[i].home_deg * 100;
    enabled[i] = true;
    write_servo(i);
    HAL_Delay(START_STAGGER_MS);
  }
}

void Arm_Update(void)
{
  int32_t step = speed_dps * 100 * ARM_UPDATE_MS / 1000;
  if (step < 1) step = 1;
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
    if (!enabled[i] || pos_cd[i] == target_cd[i]) continue;
    int32_t diff = target_cd[i] - pos_cd[i];
    if (diff > step) diff = step;
    if (diff < -step) diff = -step;
    pos_cd[i] += diff;
    write_servo(i);
  }
}

bool Arm_SetTarget(uint8_t servo, int16_t deg)
{
  if (servo >= ARM_SERVO_COUNT) return false;
  if (deg < cfg[servo].min_deg || deg > cfg[servo].max_deg) return false;
  target_cd[servo] = deg * 100;
  if (!enabled[servo]) {
    /* Resume from the last commanded position, then move smoothly. */
    enabled[servo] = true;
    write_servo(servo);
  }
  return true;
}

void Arm_Home(void)
{
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) Arm_SetTarget(i, cfg[i].home_deg);
}

void Arm_Off(void)
{
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
    enabled[i] = false;
    target_cd[i] = pos_cd[i];
  }
  report_i2c(PCA9685_AllOff());
}

void Arm_PrintHelp(void)
{
  printf("\r\nCommands (end with Enter):\r\n"
         "  <n> <deg>        move servo n (0..5) to deg, e.g. 2 120\r\n"
         "  all a b c d e f  move all six servos\r\n"
         "  home             go to home pose\r\n"
         "  speed <dps>      speed in degrees/second (5..360)\r\n"
         "  off              all servos limp (support the arm!)\r\n"
         "  status           show angles\r\n"
         "  help\r\n");
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++)
    printf("  servo %u = %-12s ch %u  limits %u..%u\r\n", i, cfg[i].name,
           cfg[i].channel, cfg[i].min_deg, cfg[i].max_deg);
}

static void print_status(void)
{
  printf("speed %ld dps\r\n", (long)speed_dps);
  for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++)
    printf("  %u %-12s pos %3ld  target %3ld  %s\r\n", i, cfg[i].name,
           (long)(pos_cd[i] / 100), (long)(target_cd[i] / 100), enabled[i] ? "ON" : "off");
}

/* Reads up to max integers from s; returns how many were found. */
static int parse_ints(const char *s, long *out, int max)
{
  int n = 0;
  char *end;
  while (n < max) {
    while (*s == ' ' || *s == ',') s++;
    if (!*s) break;
    long v = strtol(s, &end, 10);
    if (end == s) return -1;
    out[n++] = v;
    s = end;
  }
  while (*s == ' ' || *s == ',') s++;
  return *s ? -1 : n;
}

void Arm_Command(char *line)
{
  long v[ARM_SERVO_COUNT];
  for (char *p = line; *p; p++) *p = (char)tolower((unsigned char)*p);
  while (*line == ' ') line++;

  if (!strcmp(line, "help")) { Arm_PrintHelp(); return; }
  if (!strcmp(line, "status")) { print_status(); return; }
  if (!strcmp(line, "home")) { Arm_Home(); printf("OK home\r\n"); return; }
  if (!strcmp(line, "off")) { Arm_Off(); printf("OK servos off\r\n"); return; }

  if (!strncmp(line, "speed", 5)) {
    if (parse_ints(line + 5, v, 1) == 1 && v[0] >= 5 && v[0] <= 360) {
      speed_dps = v[0];
      printf("OK speed %ld\r\n", v[0]);
    } else {
      printf("ERR speed must be 5..360\r\n");
    }
    return;
  }

  if (!strncmp(line, "all", 3)) {
    if (parse_ints(line + 3, v, ARM_SERVO_COUNT) != ARM_SERVO_COUNT) {
      printf("ERR need 6 angles\r\n");
      return;
    }
    for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
      if (v[i] < cfg[i].min_deg || v[i] > cfg[i].max_deg) {
        printf("ERR servo %u limits %u..%u\r\n", i, cfg[i].min_deg, cfg[i].max_deg);
        return;
      }
    }
    for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) Arm_SetTarget(i, (int16_t)v[i]);
    printf("OK all\r\n");
    return;
  }

  if (isdigit((unsigned char)line[0])) {
    if (parse_ints(line, v, 2) != 2 || v[0] < 0 || v[0] >= ARM_SERVO_COUNT) {
      printf("ERR use: <servo 0..5> <deg>\r\n");
      return;
    }
    if (v[1] < 0 || v[1] > 180 || !Arm_SetTarget((uint8_t)v[0], (int16_t)v[1])) {
      printf("ERR servo %ld limits %u..%u\r\n", v[0], cfg[v[0]].min_deg, cfg[v[0]].max_deg);
      return;
    }
    printf("OK servo %ld -> %ld\r\n", v[0], v[1]);
    return;
  }

  printf("ERR unknown command, type help\r\n");
}
