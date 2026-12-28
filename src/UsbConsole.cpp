#include "UsbConsole.h"

#ifdef ENABLE_USB_CONSOLE

#include "ProtocolHandler.h"

static const char PROMPT[] = "bandit> ";

static const char BANNER[] =
  "______                 _ _ _    ______ _      _____ \r\n"
  "| ___ \\               | (_) |   | ___ \\ |    |  ___|\r\n"
  "| |_/ / __ _ _ __   __| |_| |_  | |_/ / |    | |__  \r\n"
  "| ___ \\/ _` | '_ \\ / _` | | __| | ___ \\ |    |  __| \r\n"
  "| |_/ / (_| | | | | (_| | | |_  | |_/ / |____| |___ \r\n"
  "\\____/ \\__,_|_| |_|\\__,_|_|\\__| \\____/\\_____/\\____/ \r\n"
  "\r\n"
  "Type 'help' for the list of commands.\r\n"
  "\r\n";

static const char HELP[] =
  "  $$               read all the parameters\r\n"
  "  $GEAR1           read a parameter: GEAR1 to GEAR6, IMU\r\n"
  "  $GEAR1=102       write a parameter\r\n"
  "  $IMU=x,y,z       write the accelerometer offsets, in milli-g\r\n"
  "  $IMU=!           calibrate the accelerometer, at rest (1 second)\r\n"
  "  $<               save the parameters to flash\r\n"
  "  $>               load the saved parameters\r\n"
  "  ?                report: >gear,rpm (rpm / 10)\r\n"
  "  ?*               report: >*adc,rpm (raw gear value)\r\n"
  "  ?500 or ?*500    report every 500 ms, ?0 to stop\r\n"
  "  !2,350           force gear 2 and 3500 rpm\r\n"
  "  !!               back to the sensors\r\n";

UsbConsole Console;

size_t UsbPort::write(const uint8_t* data, size_t size) {
  size_t done = 0;
  uint32_t last = millis();

  while (done < size && Serial.dtr()) {
    const int room = Serial.availableForWrite();
    if (room > 0) {
      done += Serial.write(&data[done], min(size - done, (size_t)room));
      last = millis();
      m_stalled = false;
    } else if (m_stalled || millis() - last > CONSOLE_STALL_MS) {
      m_stalled = true;
      break;
    } else {
      yield();   // sends the USB buffer
    }
  }
  return done;
}

UsbConsole::UsbConsole()
  : m_cli(CONSOLE_HISTORY_DEPTH, CONSOLE_CMD_MAX_LEN, *this, PROMPT, BANNER),
    m_protocol(nullptr), m_task(NULL), m_inCommand(false),
    m_count(0), m_overflow(false) {
}

void UsbConsole::begin(ProtocolHandler& protocol) {
  if (m_task != NULL) return;
  m_protocol = &protocol;
  // A terminal that is already open shows the startup messages: keep them
  m_cli.begin(&m_port, !Serial.dtr());
  m_task = xTaskGetCurrentTaskHandle();
}

void UsbConsole::update() {
  if (m_task == NULL) return;

  if (!Serial.dtr()) {
    m_cli.reset();
    dropPending();
    return;
  }
  showPending();
  m_cli.update();
}

size_t UsbConsole::write(const uint8_t* data, size_t size) {
  // Before begin(), or answer to a command
  if (m_task == NULL || (m_inCommand && xTaskGetCurrentTaskHandle() == m_task)) {
    return m_port.write(data, size);
  }

  taskENTER_CRITICAL();
  const bool fits = size <= (size_t)(CONSOLE_BUFFER_SIZE - m_count);
  if (fits) {
    memcpy(&m_buffer[m_count], data, size);
    m_count += size;
  } else {
    m_overflow = true;
  }
  taskEXIT_CRITICAL();
  return fits ? size : 0;
}

void UsbConsole::dropPending() {
  taskENTER_CRITICAL();
  m_count = 0;
  m_overflow = false;
  taskEXIT_CRITICAL();
}

// Writes the complete lines of the buffer above the line being typed
void UsbConsole::showPending() {
  if (m_count == 0 || !m_cli.isReady()) return;

  // The other tasks only add text at the end
  const bool overflow = m_overflow;
  uint16_t len = m_count;
  while (len > 0 && m_buffer[len - 1] != '\n') --len;
  if (len == 0 && !overflow) return;
  if (len == 0) len = m_count;     // full, without any end of line

  m_cli.hideLine();
  m_port.write(m_buffer, len);
  if (overflow) m_port.print("\r\n#Console: text lost\r\n");

  taskENTER_CRITICAL();
  m_count -= len;
  memmove(m_buffer, &m_buffer[len], m_count);
  if (overflow) m_overflow = false;
  taskEXIT_CRITICAL();

  m_cli.showLine();
}

// Command typed in the console
void UsbConsole::process(const char* cmd) {
  m_inCommand = true;
  if (strcmp(cmd, "help") == 0) {
    m_port.print(HELP);
  } else {
    // The protocol expects no spaces ("$GEAR1 = 102" is "$GEAR1=102")
    char line[CONSOLE_CMD_MAX_LEN + 1];
    uint8_t len = 0;
    for (; *cmd; ++cmd) {
      if (*cmd != ' ') line[len++] = *cmd;
    }
    line[len] = 0;
    m_protocol->processCommand(line);
  }
  m_inCommand = false;
}

#endif
