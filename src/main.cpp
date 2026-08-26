// Pokeybots ESP-NOW link firmware.
// One source file, two roles: set DEVICE to RECEIVER or REMOTE before building.
//
// Receiver: picks a free id (0-3), shows it on LED1/LED2 in binary and broadcasts
//           it until a remote asks to connect.
// Remote:   collects the broadcasting receivers, BUTTON_LEFT/BUTTON_RIGHT cycle
//           through them (id shown on LED1/LED2), JOYSTICK_BUTTON connects. Once
//           connected it streams Data packets, which the receiver hands to mapFunction().

#include <Arduino.h>
#include "EspNowEZ.h"
#include <math.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <string.h>
#include <vector>
// Motor driver inputs (U4 = motor A, U3 = motor B)

// Plain macros (not an enum) so the #if below can actually tell the roles apart.
#define RECEIVER 0
#define REMOTE 1

#define DEVICE RECEIVER // Change to REMOTE for the other role

// Two LEDs show the id in binary, so ids run 1..3 (0 is skipped - it would light no LED).
#define MIN_RECEIVER_ID 1
#define MAX_RECEIVER_ID 3

#define BROADCAST_INTERVAL_MS 250
#define CONTROL_INTERVAL_MS 20
#define LINK_TIMEOUT_MS 10000
#define RECEIVER_STALE_MS 3000
#define BUTTON_REPEAT_MS 200

// Lightweight payload for the boot-time announce (Container-wrapped, not the full Data struct).
struct __attribute__((packed)) IdAnnounce{
    bool isRemote; // True if the sender is a remote, false if the sender is a receiver
    int idNumber;
};

struct __attribute__((packed)) Data{
    bool isRemote = false; // True if the sender is a remote, false if the sender is a receiver
    int idNumber = 0; // This receiver's number found in the list
    bool requestConnection = false; // unused - connection is established as soon as a matching packet arrives
    uint8_t receivedMacAddress[6];
    bool Buttons[3];
    uint16_t Joysticks[2]; // 0-4095
};

struct activeRecivers{
        int idNumber;
        uint8_t mac[6];
        uint32_t lastSeenMs;

        //Constructor copies the id and mac bytes
        activeRecivers(int id, const uint8_t* m) : idNumber(id), lastSeenMs(millis()) {
            memcpy(mac, m, 6);
        }
};

const uint8_t broadcastAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t macAddress[6];
volatile bool connected = false;
volatile uint32_t lastPacketMs = 0;
int myId = 0;

std::vector<activeRecivers*> foundReceivers;
activeRecivers *selectedReciver = nullptr;

// Adds or refreshes a receiver we heard broadcasting its own id.
static void trackReceiver(int idNumber, const uint8_t* mac){
    for (auto receiver : foundReceivers){
        if (receiver->idNumber == idNumber){
            memcpy(receiver->mac, mac, 6);
            receiver->lastSeenMs = millis();
            return;
        }
    }
    foundReceivers.push_back(new activeRecivers(idNumber, mac));
}

static void clearReceivers(){
    for (auto receiver : foundReceivers) delete receiver;
    foundReceivers.clear();
}

int timeoutCounter = 0;

#if DEVICE == RECEIVER

  #define PIN_MOT1 5
  #define PIN_MOT2 6
  #define PIN_MOT3 4
  #define PIN_MOT4 3

  #define PIN_LED1 7
  #define PIN_LED2 8
  #define PIN_LED3 9

  // Flash runs in DIO mode (platformio.ini), so SPIHD/SPIWP are free GPIOs.
  // GPIO12-17 are bonded internally to the in-package flash chip (FH4) - never use them as GPIO.
  #define ENABLE_SERVOS 1
  #define PIN_SERVO1 21
  #define PIN_SERVO2 20
  #define PIN_SERVO3 10 // moved off GPIO14 (flash CS) - rewire the servo signal to GPIO10

  #define JOYSTICK_CENTER 2048
  #define JOYSTICK_DEADZONE 700

  const uint8_t LED_PINS[3] = {PIN_LED1, PIN_LED2, PIN_LED3};
  const uint8_t SERVO_PINS[3] = {PIN_SERVO1, PIN_SERVO2, PIN_SERVO3};
  const uint8_t MOTOR_PINS[4] = {PIN_MOT1, PIN_MOT2, PIN_MOT3, PIN_MOT4};
  const uint8_t LED_COUNT = sizeof(LED_PINS) / sizeof(LED_PINS[0]);
  const uint8_t SERVO_COUNT = sizeof(SERVO_PINS) / sizeof(SERVO_PINS[0]);
  const uint8_t MOTOR_COUNT = sizeof(MOTOR_PINS) / sizeof(MOTOR_PINS[0]);

  // Standard 50Hz servo PWM, driven by the ESP32's LEDC hardware (no CPU-blocked pulses).
  #define SERVO_PWM_FREQ_HZ 50
  #define SERVO_PWM_RESOLUTION_BITS 14 // this core's LEDC caps duty resolution at 14 bits
  const uint32_t SERVO_PWM_MAX_DUTY = (1UL << SERVO_PWM_RESOLUTION_BITS) - 1;
  const uint32_t SERVO_PWM_PERIOD_US = 1000000UL / SERVO_PWM_FREQ_HZ;
  const uint8_t SERVO_CHANNELS[SERVO_COUNT] = {0, 1, 2}; // this core's LEDC API is channel-based, not pin-based

  uint16_t servoTargetUs[SERVO_COUNT] = {1500, 1500, 1500};

  // Written by the receive callback, consumed by loop().
  volatile bool pendingConnectRequest = false;
  uint8_t pendingRemoteMac[6];
  volatile bool newControlPacket = false;
  Data controlPacket;

  // The id in binary: LED1 = bit 0, LED2 = bit 1.
  void showId(int id) {
    digitalWrite(PIN_LED1, (id & 0x01) ? HIGH : LOW);
    digitalWrite(PIN_LED2, (id & 0x02) ? HIGH : LOW);
  }

  // Converts a pulse width to a duty value and hands it to the LEDC hardware,
  // which then generates the 50Hz PWM waveform on its own without CPU involvement.
  void writeServoUs(uint8_t channel, uint16_t us) {
    uint32_t duty = (uint32_t)us * SERVO_PWM_MAX_DUTY / SERVO_PWM_PERIOD_US;
    ledcWrite(channel, duty);
  }

  void serviceServos() {
    #if ENABLE_SERVOS
      for (uint8_t i = 0; i < SERVO_COUNT; i++) writeServoUs(SERVO_CHANNELS[i], servoTargetUs[i]);
    #endif
  }

  // speed: negative = reverse, positive = forward, 0 = stop. Magnitude only picks direction -
  // no PWM/analogWrite here, so motors don't compete with the servos for LEDC channels.
  void driveMotor(uint8_t pinA, uint8_t pinB, int speed) {
    if (speed > 0) {
      digitalWrite(pinA, HIGH);
      digitalWrite(pinB, LOW);
    } else if (speed < 0) {
      digitalWrite(pinA, LOW);
      digitalWrite(pinB, HIGH);
    } else {
      digitalWrite(pinA, LOW);
      digitalWrite(pinB, LOW);
    }
  }

  void stopMotors() {
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) digitalWrite(MOTOR_PINS[i], LOW);
  }

  // Turns one control packet from the connected remote into motor/servo outputs.
  void mapFunction(const Data &d) {
    int x = (int)d.Joysticks[0] - JOYSTICK_CENTER;
    int y = (int)d.Joysticks[1] - JOYSTICK_CENTER;
    if (abs(x) < JOYSTICK_DEADZONE) x = 0;
    if (abs(y) < JOYSTICK_DEADZONE) y = 0;

    // Arcade mixing; joystick range (+/-2048) scaled down to PWM range (+/-255).
    int left = constrain((y + x) / 8, -255, 255);
    int right = constrain((y - x) / 8, -255, 255);

    // Serial.print("Left: ");
    // Serial.print(left);
    // Serial.print("-- Right: ");
    // Serial.println(right);

    driveMotor(PIN_MOT1, PIN_MOT2, left);
    driveMotor(PIN_MOT3, PIN_MOT4, right);

    

    for (uint8_t i = 0; i < SERVO_COUNT; i++) {
      // Serial.print("Servo ");
      // Serial.print(i);
      // Serial.print(": ");
      // Serial.println(d.Buttons[i] ? 2000 : 1000);
      servoTargetUs[i] = d.Buttons[i] ? 2000 : 1000;
    }
  }

  /*###########################WIRELESS FUNCTIONS ###############################*/
void onRecv(const uint8_t *mac_addr, const uint8_t *data, int data_len) {

  // Unconditional so we can tell whether ANY radio traffic from the remote arrives at all.
  //Serial.printf("RX %d bytes from %02x:%02x:%02x:%02x:%02x:%02x\n", data_len, mac_addr[0],
  //              mac_addr[1], mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5]);

  // See if the data sent is correct
  if (data_len != sizeof(Data)) {
    Serial.print("Unexpected message length: ");
    Serial.println(data_len);
    return;
  }

  Data packet;
  memcpy(&packet, data, sizeof(packet));

  // Another receiver announcing itself - remember it so we don't reuse its id.
  if (!packet.isRemote) {
    trackReceiver(packet.idNumber, mac_addr);
    return;
  }

  if (packet.idNumber != myId) {
    Serial.printf("Ignoring packet for id %d (I am %d)\n", packet.idNumber, myId);
    return; // addressed to a different robot
  }

  // No handshake - any packet addressed to us from a new/changed remote is the connection.
  bool samePeer = selectedReciver && memcmp(selectedReciver->mac, mac_addr, 6) == 0;
  if (!connected || !samePeer) {
    memcpy(pendingRemoteMac, mac_addr, 6);
    pendingConnectRequest = true;
  }

  controlPacket = packet;
  newControlPacket = true;
  lastPacketMs = millis();
}

bool broadcastOwnID() {
  // Create a message with the receiver's ID and MAC address
  Data message;
  message.isRemote = false;
  message.idNumber = myId;
  message.requestConnection = false; // This is a broadcast, not a connection request
  memcpy(message.receivedMacAddress, macAddress, sizeof(macAddress));

  // Send the message to all devices on the network
  esp_err_t result = esp_now_send(broadcastAddress, (uint8_t*)&message, sizeof(message));
  if (result != ESP_OK) {
    Serial.printf("Broadcast send failed with error code: %d\n", result);
  }
  return result == ESP_OK;
}

// Lowest id in MIN_RECEIVER_ID..MAX_RECEIVER_ID that no other receiver is broadcasting.
int getId() {
  for (int candidate = MIN_RECEIVER_ID; candidate <= MAX_RECEIVER_ID; candidate++) {
    bool taken = false;
    for (auto reciever : foundReceivers) {
      if (reciever->idNumber == candidate) taken = true;
    }
    if (!taken) return candidate;
  }
  return MIN_RECEIVER_ID; // every id is in use - fall back to the lowest one
}

void acceptConnection(const uint8_t* remoteMac) {
  bool samePeer = selectedReciver && memcmp(selectedReciver->mac, remoteMac, 6) == 0;
  if (!samePeer) {
    if (selectedReciver) {
      esp_now_del_peer(selectedReciver->mac);
      delete selectedReciver;
    }
    selectedReciver = new activeRecivers(myId, remoteMac);
    int err = ESPNow.add_peer(selectedReciver->mac, 0);
    if (err != ESP_OK) Serial.printf("add_peer(remote) failed: %d\n", err);
  }

  if (!connected) {
    Serial.printf("Connected to remote %02x:%02x:%02x:%02x:%02x:%02x\n", remoteMac[0],
                  remoteMac[1], remoteMac[2], remoteMac[3], remoteMac[4], remoteMac[5]);
  }
  connected = true;
  lastPacketMs = millis();
  digitalWrite(PIN_LED3, HIGH);
}

void dropConnection() {
  connected = false;
  newControlPacket = false;
  stopMotors();
  for (uint8_t i = 0; i < SERVO_COUNT; i++) servoTargetUs[i] = 1500;
  digitalWrite(PIN_LED3, LOW);
  if (selectedReciver) {
    esp_now_del_peer(selectedReciver->mac);
    delete selectedReciver;
    selectedReciver = nullptr;
  }
  Serial.println("Connection lost, returning to search mode");
}



  void setup() {
    Serial.begin(115200);
    //delay(5000);

    // Set up the LEDs
    for (uint8_t i = 0; i < LED_COUNT; i++) {
      pinMode(LED_PINS[i], OUTPUT);
      digitalWrite(LED_PINS[i], LOW);
    }

    
    timeoutCounter = 0;
    
    //Enable the Servos: bind each pin to an LEDC channel running in PWM mode
    #if ENABLE_SERVOS
      for (uint8_t i = 0; i < SERVO_COUNT; i++) {
        ledcSetup(SERVO_CHANNELS[i], SERVO_PWM_FREQ_HZ, SERVO_PWM_RESOLUTION_BITS);
        ledcAttachPin(SERVO_PINS[i], SERVO_CHANNELS[i]);
        writeServoUs(SERVO_CHANNELS[i], servoTargetUs[i]);
      }
    #endif

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) pinMode(MOTOR_PINS[i], OUTPUT);
    stopMotors();

    //delay(5000);

    // One-time sequential test so a dead LED/pin can be isolated from the serial log.
    // for (uint8_t i = 0; i < LED_COUNT; i++) {
    //   Serial.printf("LED test: pin %u ON\n", LED_PINS[i]);
    //   digitalWrite(LED_PINS[i], HIGH);
    //   delay(700);
    //   digitalWrite(LED_PINS[i], LOW);
    //   delay(200);
    // }

    WiFi.mode(WIFI_MODE_STA);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE); // pin the channel so it can't drift from the remote's
    esp_wifi_get_mac(WIFI_IF_STA, macAddress);
    Serial.printf("Receiver MAC: %02x:%02x:%02x:%02x:%02x:%02x, channel %d\n", macAddress[0], macAddress[1],
                  macAddress[2], macAddress[3], macAddress[4], macAddress[5], WiFi.channel());
    ESPNow.init();
    ESPNow.reg_recv_cb(onRecv);
    ESPNow.add_peer((uint8_t*)broadcastAddress, 0);

    //Listen first so we pick an id no other receiver is already broadcasting.
    Serial.println("Listening for other receivers...");
   
    

    myId = getId();
    clearReceivers();
    

    // Broadcast/listen
    while ( !pendingConnectRequest){
      timeoutCounter++;
      if(timeoutCounter > 2000){
        Serial.println("Still waiting, sending ID announcement");

        timeoutCounter = 0;

        IdAnnounce announce{false, myId}; // isRemote=false: this packet is from a receiver
        Container c;
        c.store(announce);
        ESPNow.send_message((uint8_t*)broadcastAddress, c);

        showId(myId);
      
      }
      
    }
    timeoutCounter = 0;
    Serial.printf("Receiver id %d, broadcasting...\n", myId);
  }



  void loop() {

    showId(myId);

    // A packet from a new/changed remote peer - register it and enter connected mode immediately.
    if (pendingConnectRequest) {
      pendingConnectRequest = false;
      uint8_t remoteMac[6];
      memcpy(remoteMac, pendingRemoteMac, 6);
      acceptConnection(remoteMac);
    }

    if (!connected) {
      //Broadcast my own ID to the network to identifiy myself.
      static bool broadcastLed = false;
      if (timeoutCounter >= BROADCAST_INTERVAL_MS) {
        timeoutCounter = 0;
        broadcastOwnID();
        broadcastLed = !broadcastLed;
        digitalWrite(PIN_LED3, broadcastLed ? HIGH : LOW);
      }
    } else {
      if (newControlPacket) {
        newControlPacket = false;
        mapFunction(controlPacket);
        timeoutCounter = 0;
      }

      //Serial.printf("Timeout counter: %d\n", timeoutCounter);

      if (timeoutCounter > LINK_TIMEOUT_MS) dropConnection();
    }

    timeoutCounter++;
    serviceServos();
  }


#endif


#if DEVICE == REMOTE

  #define BUTTON_LEFT 4    // BW0
  #define BUTTON_RIGHT 7   // BW1
  #define JOYSTICK_BUTTON 5
  #define JOYSTICK_X 2
  #define JOYSTICK_Y 1

  #define PIN_LED1 6
  #define PIN_LED2 3

  #define MAX_SEND_FAILURES 25
  #define HEARTBEAT_PERIOD_MS 1000
  #define HEARTBEAT_WINK_MS 80
  #define SEARCH_BLINK_MS 200

  int selection = 0;
  volatile int failedSends = 0;

  bool readButton(uint8_t pin) {
    bool raw = digitalRead(pin);
    return raw;
  }

  // The id in binary: LED1 = bit 0, LED2 = bit 1.
  // Inverting the pattern for a moment gives a visible wink whatever the id is.
  void showId(int id) {
    bool wink = (millis() % HEARTBEAT_PERIOD_MS) < HEARTBEAT_WINK_MS;
    bool led1 = (id & 0x01) != 0;
    bool led2 = (id & 0x02) != 0;
    if (wink) {
      led1 = !led1;
      led2 = !led2;
    }
    digitalWrite(PIN_LED1, led1 ? HIGH : LOW);
    digitalWrite(PIN_LED2, led2 ? HIGH : LOW);
  }

  // "No receivers found": the two LEDs alternate, which no id pattern ever does.
  void showSearching() {
    bool phase = (millis() / SEARCH_BLINK_MS) % 2;
    digitalWrite(PIN_LED1, phase ? HIGH : LOW);
    digitalWrite(PIN_LED2, phase ? LOW : HIGH);
  }

  /*###########################WIRELESS FUNCTIONS ###############################*/
  void onRecv(const uint8_t *mac_addr, const uint8_t *data, int data_len) {
    // Boot-time announce: a smaller packet than Data, carrying just isRemote + id.
    if (data_len == sizeof(IdAnnounce)) {
      IdAnnounce announce;
      memcpy(&announce, data, sizeof(announce));
      if (!announce.isRemote) trackReceiver(announce.idNumber, mac_addr);
      return;
    }

    if (data_len != sizeof(Data)) {
      Serial.print("Unexpected message length: ");
      Serial.println(data_len);
      return;
    }

    //Serial.print("Received packet from MAC: ");
    //for (int i = 0; i < 6; i++) {
    //  Serial.printf("%02x", mac_addr[i]);
    //  if (i < 5) Serial.print(":");
    //}
    //Serial.println();

    Data packet;
    memcpy(&packet, data, sizeof(packet));
    if (packet.isRemote) return; // ignore other remotes

    trackReceiver(packet.idNumber, mac_addr);
  }

  void onSend(const uint8_t *mac_addr, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) failedSends = 0;
    else failedSends++;
  }

  void dropStaleReceivers() {
    for (size_t i = 0; i < foundReceivers.size();) {
      if (millis() - foundReceivers[i]->lastSeenMs > RECEIVER_STALE_MS) {
        delete foundReceivers[i];
        foundReceivers.erase(foundReceivers.begin() + i);
      } else {
        i++;
      }
    }
    if (selection >= (int)foundReceivers.size()) selection = 0;
  }

  Data readControls(int targetId) {
    Data packet;
    packet.isRemote = true;
    packet.idNumber = targetId;
    packet.requestConnection = false;
    memcpy(packet.receivedMacAddress, macAddress, sizeof(macAddress));
    packet.Buttons[0] = readButton(BUTTON_LEFT);
    packet.Buttons[1] = readButton(BUTTON_RIGHT);
    packet.Buttons[2] = readButton(JOYSTICK_BUTTON);
    packet.Joysticks[0] = analogRead(JOYSTICK_X);
    packet.Joysticks[1] = analogRead(JOYSTICK_Y);


    Serial.print("Buttons: ");
    Serial.print(packet.Buttons[0]);
    Serial.print(", ");
    Serial.print(packet.Buttons[1]);
    Serial.print(", ");
    Serial.println(packet.Buttons[2]);
    Serial.print("Joysticks: ");
    Serial.print(packet.Joysticks[0]);
    Serial.print(", ");
    Serial.println(packet.Joysticks[1]);

    return packet;
  }

  // Registers the receiver as our peer and starts streaming control data immediately - no handshake.
  bool connectTo(activeRecivers *target) {
    if (selectedReciver) {
      esp_now_del_peer(selectedReciver->mac);
      delete selectedReciver;
    }
    selectedReciver = new activeRecivers(target->idNumber, target->mac);
    int err = ESPNow.add_peer(selectedReciver->mac, 0);
    if (err != ESP_OK) Serial.printf("add_peer(receiver) failed: %d\n", err);

    Serial.printf("Connected to receiver %d at %02x:%02x:%02x:%02x:%02x:%02x\n",
                  selectedReciver->idNumber, selectedReciver->mac[0], selectedReciver->mac[1],
                  selectedReciver->mac[2], selectedReciver->mac[3], selectedReciver->mac[4],
                  selectedReciver->mac[5]);

    failedSends = 0;
    connected = true;
    return true;
  }

  void dropConnection() {
    connected = false;
    if (selectedReciver) {
      esp_now_del_peer(selectedReciver->mac);
      delete selectedReciver;
      selectedReciver = nullptr;
    }
    clearReceivers();
    selection = 0;
    Serial.println("Connection lost, returning to search mode");
  }

  void setup() {
    Serial.begin(115200);
    delay(5000);

    pinMode(BUTTON_LEFT, INPUT);
    pinMode(BUTTON_RIGHT, INPUT);
    pinMode(JOYSTICK_BUTTON, INPUT);
    analogReadResolution(12);

    pinMode(PIN_LED1, OUTPUT);
    pinMode(PIN_LED2, OUTPUT);
    digitalWrite(PIN_LED1, LOW);
    digitalWrite(PIN_LED2, LOW);

    WiFi.mode(WIFI_MODE_STA);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE); // pin the channel so it can't drift from the receiver's
    esp_wifi_get_mac(WIFI_IF_STA, macAddress);
    Serial.printf("Remote MAC: %02x:%02x:%02x:%02x:%02x:%02x, channel %d\n", macAddress[0], macAddress[1],
                  macAddress[2], macAddress[3], macAddress[4], macAddress[5], WiFi.channel());
    ESPNow.init();
    ESPNow.reg_recv_cb(onRecv);
    ESPNow.reg_send_cb(onSend);
    ESPNow.add_peer((uint8_t*)broadcastAddress, 0);

    Serial.println("Remote searching for receivers...");
  }

  void loop() {
    if (!connected) {
      dropStaleReceivers();

      //BUTTON_LEFT / BUTTON_RIGHT cycle through every receiver broadcasting its id.
      static uint32_t lastButtonMs = 0;
      if (!foundReceivers.empty() && millis() - lastButtonMs > BUTTON_REPEAT_MS) {
        int count = (int)foundReceivers.size();
        if (readButton(BUTTON_LEFT)) {
          selection = (selection - 1 + count) % count;
          lastButtonMs = millis();
          Serial.printf("Highlighted receiver %d\n", foundReceivers[selection]->idNumber);
        } else if (readButton(BUTTON_RIGHT)) {
          selection = (selection + 1) % count;
          lastButtonMs = millis();
          Serial.printf("Highlighted receiver %d\n", foundReceivers[selection]->idNumber);
        }
      }

      if (foundReceivers.empty()) {
        showSearching();
      } else {
        showId(foundReceivers[selection]->idNumber);
        if (readButton(JOYSTICK_BUTTON)) {
          Serial.printf("Connecting to receiver %d\n", foundReceivers[selection]->idNumber);
          if (connectTo(foundReceivers[selection])) clearReceivers();
        }
      }
    } else {
      showId(selectedReciver->idNumber);
      static uint32_t lastControlMs = 0;
      if (millis() - lastControlMs >= CONTROL_INTERVAL_MS) {
        lastControlMs = millis();
        Data packet = readControls(selectedReciver->idNumber);
        esp_now_send(selectedReciver->mac, (uint8_t*)&packet, sizeof(packet));
      }
      if (failedSends > MAX_SEND_FAILURES) dropConnection();
    }
  }

#endif
