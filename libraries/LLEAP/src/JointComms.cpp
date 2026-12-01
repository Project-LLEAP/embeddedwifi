#include "JointComms.h"

#include <WiFi.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>

JointComms* JointComms::instance_ = nullptr;

bool JointComms::begin(const uint8_t expectedPeerMac[6], FaultHook faultHook) {
  memcpy(expectedPeerMac_, expectedPeerMac, sizeof(expectedPeerMac_));
  faultHook_ = faultHook;
  instance_ = this;

  // ESP-NOW uses the Wi-Fi radio, but it does not need an access point.
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);

  if (esp_wifi_set_channel(lleap::kEspNowChannel,
                           WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    return false;
  }

  if (esp_now_init() != ESP_OK) {
    return false;
  }

  // Register the peer so this board may also send heartbeats or a fault.
  if (esp_now_is_peer_exist(expectedPeerMac_)) {
    esp_now_del_peer(expectedPeerMac_);
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, expectedPeerMac_, sizeof(expectedPeerMac_));
  peerInfo.channel = lleap::kEspNowChannel;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    return false;
  }

  return esp_now_register_recv_cb(onReceive) == ESP_OK;
}

bool JointComms::sendCommand(const lleap::TrajectoryCommand& command,
                             uint32_t sequence) {
  return sendPacket(lleap::PacketType::Command, command, sequence);
}

bool JointComms::sendHeartbeat(uint32_t sequence) {
  const lleap::TrajectoryCommand emptyCommand = {};
  return sendPacket(lleap::PacketType::Heartbeat, emptyCommand, sequence);
}

bool JointComms::sendFault(uint32_t sequence) {
  const lleap::TrajectoryCommand emptyCommand = {};
  return sendPacket(lleap::PacketType::Fault, emptyCommand, sequence);
}

bool JointComms::takeCommand(lleap::TrajectoryCommand& command,
                             uint32_t& sequence) {
  portENTER_CRITICAL(&dataMutex_);
  if (!commandPending_) {
    portEXIT_CRITICAL(&dataMutex_);
    return false;
  }

  command = latestCommand_;
  sequence = latestCommandSequence_;
  commandPending_ = false;
  portEXIT_CRITICAL(&dataMutex_);
  return true;
}

bool JointComms::estopLatched() const {
  portENTER_CRITICAL(&dataMutex_);
  const bool value = estopLatched_;
  portEXIT_CRITICAL(&dataMutex_);
  return value;
}

bool JointComms::hasReceivedCommand() const {
  portENTER_CRITICAL(&dataMutex_);
  const bool value = hasReceivedCommand_;
  portEXIT_CRITICAL(&dataMutex_);
  return value;
}

uint32_t JointComms::lastValidPacketMs() const {
  portENTER_CRITICAL(&dataMutex_);
  const uint32_t value = lastValidPacketMs_;
  portEXIT_CRITICAL(&dataMutex_);
  return value;
}

void JointComms::onReceive(const esp_now_recv_info_t* receiveInfo,
                           const uint8_t* incomingData,
                           int length) {
  if (instance_ != nullptr) {
    instance_->handleReceive(receiveInfo, incomingData, length);
  }
}

void JointComms::handleReceive(const esp_now_recv_info_t* receiveInfo,
                               const uint8_t* incomingData, int length) {
  if (receiveInfo == nullptr || incomingData == nullptr ||
      length != sizeof(lleap::JointPacket) ||
      memcmp(receiveInfo->src_addr, expectedPeerMac_, sizeof(expectedPeerMac_)) != 0) {
    return;
  }

  lleap::JointPacket packet;
  memcpy(&packet, incomingData, sizeof(packet));
  if (packet.magic != lleap::kMessageMagic ||
      packet.version != lleap::kProtocolVersion) {
    return;
  }

  if (packet.type == lleap::PacketType::Fault) {
    portENTER_CRITICAL(&dataMutex_);
    estopLatched_ = true;
    commandPending_ = false;
    portEXIT_CRITICAL(&dataMutex_);
    if (faultHook_ != nullptr) faultHook_();
    return;
  }

  if (packet.type != lleap::PacketType::Command &&
      packet.type != lleap::PacketType::Heartbeat) {
    return;
  }
  if (packet.type == lleap::PacketType::Command &&
      (!isfinite(packet.command.positionInitialDeg) ||
       !isfinite(packet.command.velocityInitialDegPerSec) ||
       !isfinite(packet.command.positionFinalDeg) ||
       !isfinite(packet.command.velocityFinalDegPerSec) ||
       !isfinite(packet.command.durationSec) || packet.command.durationSec < 0.0f)) {
    return;
  }

  const uint32_t nowMs = millis();
  portENTER_CRITICAL(&dataMutex_);
  if (!estopLatched_) {
    lastValidPacketMs_ = nowMs;
    if (packet.type == lleap::PacketType::Command) {
      latestCommand_ = packet.command;
      latestCommandSequence_ = packet.sequence;
      commandPending_ = true;
      hasReceivedCommand_ = true;
    }
  }
  portEXIT_CRITICAL(&dataMutex_);
}

bool JointComms::sendPacket(lleap::PacketType type,
                            const lleap::TrajectoryCommand& command,
                            uint32_t sequence) {
  const lleap::JointPacket packet = {
    lleap::kMessageMagic, lleap::kProtocolVersion, type, command, sequence
  };
  return esp_now_send(expectedPeerMac_, reinterpret_cast<const uint8_t*>(&packet),
                      sizeof(packet)) == ESP_OK;
}
