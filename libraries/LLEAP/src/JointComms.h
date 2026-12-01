#pragma once

#include "JointProtocol.h"
#include <esp_now.h>
#include <freertos/FreeRTOS.h>

using FaultHook = void (*)();

class JointComms {
public:
  bool begin(const uint8_t expectedPeerMac[6], FaultHook faultHook);
  bool sendCommand(const lleap::TrajectoryCommand& command, uint32_t sequence);
  bool sendHeartbeat(uint32_t sequence);
  bool sendFault(uint32_t sequence);
  bool takeCommand(lleap::TrajectoryCommand& command, uint32_t& sequence);
  bool estopLatched() const;
  bool hasReceivedCommand() const;
  uint32_t lastValidPacketMs() const;

private:
  static JointComms* instance_;
  static void onReceive(const esp_now_recv_info_t* receiveInfo,
                        const uint8_t* incomingData, int length);
  void handleReceive(const esp_now_recv_info_t* receiveInfo,
                     const uint8_t* incomingData, int length);
  bool sendPacket(lleap::PacketType type,
                  const lleap::TrajectoryCommand& command, uint32_t sequence);

  uint8_t expectedPeerMac_[6] = {};
  FaultHook faultHook_ = nullptr;
  bool estopLatched_ = false;
  bool hasReceivedCommand_ = false;
  bool commandPending_ = false;
  uint32_t lastValidPacketMs_ = 0;
  lleap::TrajectoryCommand latestCommand_ = {};
  uint32_t latestCommandSequence_ = 0;
  mutable portMUX_TYPE dataMutex_ = portMUX_INITIALIZER_UNLOCKED;
};
