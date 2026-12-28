#include <Arduino.h>
#include <bluefruit.h>
#include "protocol.h"
#include "ProtocolHandler.h"
#include "SettingsManager.h"
#include "UsbConsole.h"

extern BLEUart nrfuart;

// Create a dual-output stream that writes to USB and BLE UART
class DualOutputStream : public Print {
public:
  size_t write(uint8_t byte) override {
    Console.write(byte);

    // Each write to the BLE UART is a notification: send whole lines
    m_line[m_length++] = byte;
    if (byte == '\n' || m_length == sizeof(m_line)) {
      nrfuart.write(m_line, m_length);
      m_length = 0;
    }
    // Always 1, even without a BLE client: print() stops at the first 0
    return 1;
  }

private:
  uint8_t m_line[64];
  uint8_t m_length = 0;
};

static DualOutputStream dualOut;
static ProtocolHandler* g_protocol = nullptr;

#ifndef ENABLE_USB_CONSOLE
static char serialBuffer[64];
static uint8_t serialReceived = 0;
#endif

static char bleBuffer[64];
static uint8_t bleReceived = 0;
static volatile bool bleDisconnected = false;

static uint32_t _lastReport = 0;

static bool processCharacter(int c, char* buffer, uint8_t* count);

void initProtocol(SettingsManager& settings, SensorProvider& sensors, BanditController& controller) {
  if (!g_protocol) {
    g_protocol = new ProtocolHandler(dualOut, settings, sensors, controller);
#ifdef ENABLE_USB_CONSOLE
    Console.begin(*g_protocol);
#endif
  }
}

void protocolBLEDisconnected()
{
  bleDisconnected = true;
}

void processInput()
{
  if (!g_protocol) return;
  
  uint32_t now = millis();
  uint32_t period = g_protocol->getReportPeriod();

  if (period > 0 && now - _lastReport > period) {
    _lastReport = now;
    g_protocol->sendReport();
  }

  // Process Serial input
#ifdef ENABLE_USB_CONSOLE
  Console.update();
#else
  if (Serial.available()) {
    int c = Serial.read();
    if (processCharacter(c, serialBuffer, &serialReceived)) {
      g_protocol->processCommand(serialBuffer);
      serialReceived = 0;
      serialBuffer[0] = 0;
    }
  }
#endif

  // Process BLE UART input (if connected)
  if (nrfuart.available()) {
    int c = nrfuart.read();
    if (processCharacter(c, bleBuffer, &bleReceived)) {
      g_protocol->processCommand(bleBuffer, true);
      bleReceived = 0;
      bleBuffer[0] = 0;
    }
  } else if (bleDisconnected) {
    // Every command received before the disconnection has been processed
    bleDisconnected = false;
    bleReceived = 0;   // command cut by the disconnection: not for the next client
    g_protocol->onBLEDisconnected();
  }
}

// Helper to process a single character into the command buffer
static bool processCharacter(int c, char* buffer, uint8_t* count)
{
  if (c == '\n') {
    buffer[(*count)++] = 0;
    return true;  // command complete
  } else if (*count < 63) {
    // Ignore carriage returns, white spaces and tabs
    if (c != '\r' && c != ' ' && c != '\t') {
      buffer[(*count)++] = c;
    }
  }
  return false;  // incomplete
}
