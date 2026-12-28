#ifndef __PROTOCOL_H__
#define __PROTOCOL_H__

class SettingsManager;
class SensorProvider;
class BanditController;

void initProtocol(SettingsManager& settings, SensorProvider& sensors, BanditController& controller);
void processInput();

// Call when the BLE client disconnects, from any task: handled by processInput()
void protocolBLEDisconnected();

#endif
