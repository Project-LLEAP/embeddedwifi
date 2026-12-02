#include <WiFi.h>
#include <JointProtocol.h>
#include <JointComms.h>

const uint8_t kJointCount = 4;

uint8_t jointMacs[kJointCount][6] = {
    {0xA0, 0xB7, 0x65, 0x21, 0xEE, 0x9C}, // Left Hip
    {0xA0, 0xB7, 0x65, 0x21, 0xEE, 0x9C}, // Left Knee
    {0xA0, 0xB7, 0x65, 0x21, 0xEE, 0x9C}, // Right Hip
    {0xA0, 0xB7, 0x65, 0x21, 0xEE, 0x9C}, // Right Knee
};

JointComms joints[kJointCount];
bool commsReady = false;

uint32_t sequence = 0;
uint32_t testTimer = 0;
int executionState = 0;

void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int length)
{
  if (info == nullptr)
    return;

  for (JointComms &joint : joints)
  {
    if (joint.matchesMac(info->src_addr))
    {
      joint.receive(info, data, length);
      return;
    }
  }
}

void sendCommandToAll(const lleap::TrajectoryCommand &command)
{
  for (uint8_t i = 0; i < kJointCount; ++i)
  {
    if (!joints[i].sendCommand(command, sequence++))
    {
      Serial.print("Command send failed for joint ");
      Serial.println(i);
    }
  }
}

void setup()
{
  Serial.begin(115200);
  if (!JointComms::initialize())
  {
    Serial.println("ERROR: ESP-NOW initialization failed.");
    return;
  }
  Serial.print("Central STA MAC: ");
  Serial.println(WiFi.macAddress());

  for (uint8_t joint = 0; joint < kJointCount; ++joint)
  {
    for (uint8_t previous = 0; previous < joint; ++previous)
    {
      if (joints[previous].matchesMac(jointMacs[joint]))
      {
        Serial.print("ERROR: Duplicate MAC for joint ");
        Serial.println(joint);
        return;
      }
    }
    if (!joints[joint].begin(jointMacs[joint]))
    {
      Serial.print("ERROR: Could not register joint ");
      Serial.print(joint);
      Serial.println(". Check for duplicate MACs and peer setup errors.");
      return;
    }
  }

  // Peer configuration stays unchanged after reception starts.
  if (esp_now_register_recv_cb(onReceive) != ESP_OK)
  {
    Serial.println("ERROR: onReceive callback initialization failed.");
    return;
  }

  commsReady = true;
  Serial.println("[BOARD A] Demo Master Controller Running...");
  testTimer = millis();
}

void loop()
{
  if (!commsReady)
    return;
  const uint32_t elapsed = millis() - testTimer;

  // Existing bench demo: three fixed targets, then an intentional fault.
  // These targets must be checked against each joint's safe bench range.
  if (elapsed >= 5000)
  {
    testTimer = millis();
    executionState++;

    if (executionState == 1)
    {
      Serial.println(">> All joints: target 45 deg");
      sendCommandToAll({0.0f, 0.0f, 45.0f, 0.0f, 1.0f});
    }
    else if (executionState == 2)
    {
      Serial.println(">> All joints: target 90 deg");
      sendCommandToAll({45.0f, 0.0f, 90.0f, 0.0f, 1.0f});
    }
    else if (executionState == 3)
    {
      Serial.println(">> All joints: target 15 deg");
      sendCommandToAll({90.0f, 0.0f, 15.0f, 0.0f, 1.0f});
    }
    else if (executionState == 4)
    {
      Serial.println("DEMO FAULT INJECTION: stopping all joints.");
      for (uint8_t repeat = 0; repeat < 3; ++repeat)
      {
        for (uint8_t i = 0; i < kJointCount; ++i)
        {
          if (!joints[i].sendFault(sequence++))
          {
            Serial.print("Fault send failed for joint ");
            Serial.println(i);
          }
        }
      }
    }
  }

  // A heartbeat refreshes link health without overwriting the target.
  static uint32_t lastHeartbeat = 0;
  if (millis() - lastHeartbeat >= 100 && executionState < 4)
  {
    lastHeartbeat = millis();
    for (uint8_t i = 0; i < kJointCount; ++i)
    {
      if (!joints[i].sendHeartbeat(sequence++))
      {
        Serial.print("Heartbeat send failed for joint ");
        Serial.println(i);
      }
    }
  }
}
