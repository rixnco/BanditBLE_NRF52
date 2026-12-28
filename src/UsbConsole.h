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

class ProtocolHandler;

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
