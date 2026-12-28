#include "DebugLog.h"

#ifdef ENABLE_DEBUG_LOG

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

// The BLE callbacks run in another task than loop(): the mutex keeps lines whole.
// It also protects the line buffer, kept off the task stacks.
static SemaphoreHandle_t logMutex = NULL;
static char line[LOG_LINE_MAX + 2];  // + CR LF

void logBegin()
{
  if (logMutex != NULL) return;

  // The variant puts Serial1 TX on D6, which is the CRANK input of this board:
  // the pins must be set before begin().
  Serial1.setPins(LOG_UART_RX_PIN, LOG_UART_TX_PIN);
  pinMode(LOG_UART_RX_PIN, INPUT_PULLUP);  // no noise on RX when J4 is not connected
  Serial1.begin(LOG_UART_BAUDRATE);

  logMutex = xSemaphoreCreateMutex();
}

void logPrintf(char level, const char* module, const char* fmt, ...)
{
  // Serial1.write() may wait on a semaphore: forbidden with interrupts masked
  if (logMutex == NULL || isInISR() || __get_PRIMASK()) return;

  xSemaphoreTake(logMutex, portMAX_DELAY);

  int len = snprintf(line, LOG_LINE_MAX, "[%8lu] %c %-8s ",
                     (unsigned long)millis(), level, module);

  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(line + len, LOG_LINE_MAX - len, fmt, args);
  va_end(args);

  if (n > 0) len += min(n, LOG_LINE_MAX - len - 1);
  line[len++] = '\r';
  line[len++] = '\n';

  Serial1.write((const uint8_t*)line, len);

  xSemaphoreGive(logMutex);
}

#else

void logBegin() {}

#endif
