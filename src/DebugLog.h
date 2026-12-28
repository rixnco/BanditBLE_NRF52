#ifndef __DEBUGLOG_H__
#define __DEBUGLOG_H__

#include "config.h"

// Debug traces on Serial1 (connector J4). Settings are in config.h.
//
//   LOG_ERROR(GEAR, "adc=%u", raw);
//
// - First argument: module name. An unknown module does not compile.
// - One call = one line, up to LOG_LINE_MAX characters (longer lines are cut).
// - Call from tasks only (setup, loop, BLE callbacks). A call made from an
//   interrupt handler or between noInterrupts() and interrupts() is dropped.

#ifdef ENABLE_DEBUG_LOG
#define LOG_ACTIVE 1
#else
#define LOG_ACTIVE 0
#endif

#define LOG_LINE_MAX 128

// Opens Serial1 on the pins of J4. Does nothing when ENABLE_DEBUG_LOG is not defined.
void logBegin();

void logPrintf(char level, const char* module, const char* fmt, ...)
    __attribute__((format(printf, 3, 4)));

// The condition is a compile-time constant: a disabled trace leaves no code, no
// string and does not evaluate its arguments, but its format is still checked.
#define LOG_WRITE(threshold, level, letter, module, ...)   \
  do {                                                     \
    if (LOG_ACTIVE && (threshold) >= (level))              \
      logPrintf(letter, module, __VA_ARGS__);              \
  } while (0)

#define LOG_ERROR(module, ...) LOG_WRITE(LOG_LEVEL_##module, LOG_LVL_ERROR, 'E', #module, __VA_ARGS__)
#define LOG_INFO(module, ...)  LOG_WRITE(LOG_LEVEL_##module, LOG_LVL_INFO,  'I', #module, __VA_ARGS__)
#define LOG_DEBUG(module, ...) LOG_WRITE(LOG_LEVEL_##module, LOG_LVL_DEBUG, 'D', #module, __VA_ARGS__)
#define LOG_TRACE(module, ...) LOG_WRITE(LOG_LEVEL_##module, LOG_LVL_TRACE, 'T', #module, __VA_ARGS__)

#endif
