#ifndef __USBCONSOLE_H__
#define __USBCONSOLE_H__

#include <Arduino.h>
#include "config.h"

// Terminal on the USB serial port (CDC): prompt, line editing and history on top
// of the serial protocol. BLE UART and Serial1 are not concerned.
//
// After Console.begin(), print to Console instead of Serial: the text is shown
// above the line being typed.
//
// Without ENABLE_USB_CONSOLE, Console is Serial.

#ifdef ENABLE_USB_CONSOLE

#include "Cli.h"

#define CONSOLE_CMD_MAX_LEN    63
#define CONSOLE_HISTORY_DEPTH  6
#define CONSOLE_BUFFER_SIZE    1024
#define CONSOLE_STALL_MS       100   // a terminal that reads nothing for that long is stalled

class ProtocolHandler;

// Serial, but write() never blocks for good. Serial.write() waits as long as a
// terminal is open without reading: loop() and the BLE notifications would stop.
// The text for a stalled terminal is dropped until it reads again.
class UsbPort : public Stream {
public:
  UsbPort() : m_stalled(false) {}

  using Print::write;
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* data, size_t size) override;
  int  available() override { return Serial.available(); }
  int  read() override      { return Serial.read(); }
  int  peek() override      { return Serial.peek(); }
  void flush() override     { Serial.flush(); }

private:
  bool m_stalled;
};

class UsbConsole : public Print, private CliCmdHandler {
public:
  UsbConsole();

  // Call from the task that calls update()
  void begin(ProtocolHandler& protocol);
  void update();

  // Can be called from any task, but not from an interrupt handler.
  // - Answer to a command typed in the console: written at once.
  // - Anything else (reports, BLE events, answers to BLE commands): stored, then
  //   written by update() when the line is complete. Never waits for the port.
  using Print::write;
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* data, size_t size) override;

private:
  UsbPort          m_port;
  Cli              m_cli;
  ProtocolHandler* m_protocol;
  TaskHandle_t     m_task;
  bool             m_inCommand;

  uint8_t  m_buffer[CONSOLE_BUFFER_SIZE];
  uint16_t m_count;
  bool     m_overflow;      // text was lost, the buffer was full

  void process(const char* cmd) override;
  void showPending();
  void dropPending();
};

extern UsbConsole Console;

#else

#define Console Serial

#endif

#endif
