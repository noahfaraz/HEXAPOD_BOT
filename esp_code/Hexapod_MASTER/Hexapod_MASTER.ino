//***********************************************************************
// Hexapod Master ESP32
// - Receives movement commands from ROS over WiFi UDP or laptop USB Serial
// - Runs ALL IK and gait math for all 6 legs
// - Directly drives Legs 1, 2, 3 (9 servos on its own GPIO pins)
// - Sends pre-computed servo angles for Legs 4, 5, 6 to Slave ESP32
//   via wired UART on GPIO18
//
// Hardware: ESP32 DevKit WROOM-32D/32U
// Servos:   MG996R (PWM 610us-2400us, 50Hz)
// Library:  ESP32Servo by Kevin Harrington (Arduino Library Manager)
//           Slave UART: built into ESP32 Arduino core
//
// WIRING:
//   Master GPIO18 -> Slave GPIO18
//   Master GND    -> Slave GND / servo supply GND
//***********************************************************************

#include <ESP32Servo.h>      // Install: Arduino Library Manager "ESP32Servo"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>


//***********************************************************************
// WiFi UDP ROS Control
// Primary mode: ESP joins your laptop hotspot. This does not need internet.
// Fallback mode: ESP creates its own HexapodROS hotspot at 192.168.4.1.
// Movement packet: HXP1,<seq>,<forward>,<strafe>,<yaw>,<gait>,<slow>
// Tilt packet:     HXT1,<seq>,<active>,<roll_tenths_deg>,<pitch_tenths_deg>
// Stance packet:   HXS1,<seq>,<body_height_mm>
// Wave packet:     HXW1,<seq>,<active>
// Sit packet:      HST1,<seq>,<active>
// Calibration:     HCAL1,<seq>,<mode>  mode 90=calibrated all-90, 0=home
//***********************************************************************
const char WIFI_STA_SSID[] = "AFAQ-BLADE-15";
const char WIFI_STA_PASSWORD[] = "123456768";
const bool WIFI_AP_FALLBACK_ENABLED = true;
const char WIFI_AP_SSID[] = "HexapodROS";
const char WIFI_AP_PASSWORD[] = "hexapodros";
IPAddress WIFI_AP_IP(192, 168, 4, 1);
IPAddress WIFI_AP_GATEWAY(192, 168, 4, 1);
IPAddress WIFI_AP_SUBNET(255, 255, 255, 0);
const uint16_t UDP_CONTROL_PORT = 4210;
const unsigned long UDP_CONNECT_TIMEOUT_MS = 10000;
const unsigned long UDP_CONTROL_TIMEOUT_MS = 300;
const unsigned long UDP_WAVE_TIMEOUT_MS = 350;
const int ROS_TILT_MAX_TENTHS_DEG = 80;
const float ROS_TILT_MAX_Z_MM = 18.0;
const int ROS_BODY_HEIGHT_MIN_MM = -10;
const int ROS_BODY_HEIGHT_MAX_MM = 50;
const int ROS_DEFAULT_BODY_HEIGHT_MM = 10;
const int ROS_SIT_BODY_HEIGHT_MM = -30;
const float ROS_SIT_FOOT_SCALE = 1.30;
const uint8_t ROS_WAVE_LEG_INDEX = 1;
const unsigned long ROS_WAVE_MAX_DURATION_MS = 4200;
const unsigned long ROS_WAVE_RAMP_MS = 450;
const unsigned long ROS_WAVE_CYCLE_MS = 850;
const float ROS_WAVE_LIFT_MM = 22.0;
const float ROS_WAVE_SWING_X_MM = 16.0;

WiFiUDP controlUdp;
bool udpControlEnabled = false;
bool udpControlActive = false;
bool wifiFallbackApActive = false;
unsigned long lastUdpControlTime = 0;
unsigned long lastUdpTiltTime = 0;
unsigned long lastUdpWaveTime = 0;
char udpPacket[96];
bool rosTiltActive = false;
int rosTiltRollTenths = 0;
int rosTiltPitchTenths = 0;
bool rosTiltLastPrinted = false;
bool rosWaveActive = false;
unsigned long rosWaveStartTime = 0;
bool rosWaveLastPrinted = false;
bool rosWaveBlockedUntilOff = false;
bool rosSitActive = false;
bool rosCalibrationActive = false;
bool rosSitLastPrinted = false;
int rosBodyHeightMm = ROS_DEFAULT_BODY_HEIGHT_MM;


//***********************************************************************
// Slave UART Configuration
// One-way link: Master TX GPIO18 -> Slave RX GPIO18
//***********************************************************************
const int SLAVE_UART_TX_PIN = 18;
const int SLAVE_UART_RX_PIN = -1; // unused on Master
const unsigned long SLAVE_UART_BAUD = 115200;
const uint8_t PACKET_HEADER_1 = 0xA5;
const uint8_t PACKET_HEADER_2 = 0x5A;
const uint8_t PACKET_VERSION = 1;
const uint8_t SLAVE_PAYLOAD_SIZE = 20; // uint16_t mask + 9 int16_t servo angles
uint8_t slavePacketSeq = 0;

//***********************************************************************
// Pin Definitions - Master ESP32 (left side, Legs 1, 2, 3 only)
// Matches HEX_MOVEMENT_CODE/states.jpeg exactly.
//***********************************************************************
const int COXA1_SERVO  = 13;
const int FEMUR1_SERVO = 12;
const int TIBIA1_SERVO = 14;
const int COXA2_SERVO  = 27;
const int FEMUR2_SERVO = 26;
const int TIBIA2_SERVO = 25;
const int COXA3_SERVO  = 33;
const int FEMUR3_SERVO = 32;
const int TIBIA3_SERVO = 15;

// Battery voltage divider input (input-only ADC pin, safe)
// Use a 100kΩ + 33kΩ divider to bring 12.6V → ~3.1V
const int BATT_VOLTAGE = 34;


//***********************************************************************
// Leg Geometry Constants (unchanged from original)
//***********************************************************************
const int COXA_LENGTH  = 51;
const int FEMUR_LENGTH = 65;
const int TIBIA_LENGTH = 121;

const int TRAVEL = 30;

const long A12DEG = 209440;
const long A30DEG = 523599;

const int FRAME_TIME_MS = 20;

const int NUM_LEGS = 6;
const int JOINTS_PER_LEG = 3;
const int NUM_SERVOS = NUM_LEGS * JOINTS_PER_LEG;
const int LOCAL_SERVO_COUNT = 9;
const int REMOTE_SERVO_COUNT = 9;
const int MAX_SERVO_WRITES_PER_BATCH = 8;
const int SERVO_BATCH_DELAY_MS = 4;
const uint16_t SLAVE_ALL_SERVOS_MASK = 0x01FF;

const float HOME_X[6] = {  82.0,   0.0, -82.0,  -82.0,    0.0,  82.0};
const float HOME_Y[6] = {  82.0, 116.0,  82.0,  -82.0, -116.0, -82.0};
const float HOME_Z[6] = { -80.0, -80.0, -80.0,  -80.0,  -80.0, -80.0};

const float BODY_X[6] = { 110.4,  0.0, -110.4, -110.4,    0.0, 110.4};
const float BODY_Y[6] = {  58.4, 90.8,   58.4,  -58.4,  -90.8, -58.4};
const float BODY_Z[6] = {   0.0,  0.0,    0.0,    0.0,    0.0,   0.0};

const int COXA_CAL[6]  = {2, -1, -1, -3, -2, -3};
const int FEMUR_CAL[6] = {4, -2,  0, -1,  0,  0};
const int TIBIA_CAL[6] = {0, -3, -3, -2, -3, -1};


//***********************************************************************
// Slave Angle Packet
// Master computes these angles inside leg_IK() for legs 4-5-6,
// stores them here instead of writing to servos, then sends via UART.
// Packet framing and checksum are added in send_slave_packet(mask).
//***********************************************************************
struct SlavePacket {
  int16_t coxa4;   // leg 4 angles (0-180 degrees)
  int16_t femur4;
  int16_t tibia4;
  int16_t coxa5;
  int16_t femur5;
  int16_t tibia5;
  int16_t coxa6;
  int16_t femur6;
  int16_t tibia6;
};

SlavePacket slavePkt;

int targetAngle[NUM_SERVOS];
int lastAngle[NUM_SERVOS];
bool targetDirty[NUM_SERVOS];
unsigned long lastSlaveHeartbeatTime = 0;
const unsigned long SLAVE_HEARTBEAT_MS = 100;


//***********************************************************************
// USB Serial Keyboard Test Controls
// Single-key movement commands are read from Serial Monitor / terminal.
// Servo tests use line commands starting with '!'.
//***********************************************************************
bool use_keyboard_input = true;
int keyboardCommandedX = 0;
int keyboardCommandedY = 0;
int keyboardCommandedR = 0;
int inputRX = 0;
int inputRY = 0;
int inputLX = 0;
int inputLY = 0;
unsigned long lastControlFrameTime = 0;
const unsigned long CONTROL_FRAME_TIMEOUT_MS = 350;
const uint8_t CONTROL_FLAG_HOME = 0x01;
const uint8_t CONTROL_FLAG_ALL_90 = 0x02;
const uint8_t CONTROL_FLAG_CAPTURE_OFFSETS = 0x04;
const uint8_t CONTROL_FLAG_CLEAR_OFFSETS = 0x08;
char serialLine[80];
uint8_t serialLineLen = 0;
bool serialLineActive = false;
const char *controlSource = "idle";


//***********************************************************************
// Variable Declarations (same as original, LED vars removed)
//***********************************************************************
unsigned long currentTime;
unsigned long previousTime;

int temp;
int mode;
int gait;
int gait_speed;
int reset_position;
int capture_offsets;

int batt_voltage;
int batt_voltage_index;
int batt_voltage_array[50];
long batt_voltage_sum;

float L0, L3;
float gamma_femur;
float phi_tibia, phi_femur;
float theta_tibia, theta_femur, theta_coxa;

int leg1_IK_control, leg6_IK_control;
float leg1_coxa, leg1_femur, leg1_tibia;
float leg6_coxa, leg6_femur, leg6_tibia;

int leg_num;
int totalX, totalY, totalZ;
int tick, duration, numTicks;
int z_height_left, z_height_right;
int commandedX, commandedY, commandedR;
int translateX, translateY, translateZ;
float step_height_multiplier;
float strideX, strideY, strideR;
float sinRotX, sinRotY, sinRotZ;
float cosRotX, cosRotY, cosRotZ;
float rotOffsetX, rotOffsetY, rotOffsetZ;
float amplitudeX, amplitudeY, amplitudeZ;
float offset_X[6], offset_Y[6], offset_Z[6];
float current_X[6], current_Y[6], current_Z[6];

int tripod_case[6]   = {1,2,1,2,1,2};
int ripple_case[6]   = {2,6,4,1,3,5};
int wave_case[6]     = {1,2,3,4,5,6};
int tetrapod_case[6] = {1,3,2,1,2,3};


//***********************************************************************
// Servo Objects — Master owns Legs 1, 2, 3 only
//***********************************************************************
Servo coxa1_servo;
Servo femur1_servo;
Servo tibia1_servo;
Servo coxa2_servo;
Servo femur2_servo;
Servo tibia2_servo;
Servo coxa3_servo;
Servo femur3_servo;
Servo tibia3_servo;


//***********************************************************************
// Function Declarations
//***********************************************************************
void print_keyboard_help();
void setup_wifi_udp();
bool start_control_udp(const char *networkLabel, IPAddress ip);
void process_udp_control();
bool handle_udp_control_packet(char *packet);
bool parse_int_field(int &value, long minValue, long maxValue);
bool no_more_udp_fields();
float home_z(int leg);
void set_home_pose();
void stop_drive_home();
void clear_ros_tilt();
void clear_ros_wave();
void clear_ros_sit();
void clear_ros_calibration();
void clear_ros_special_modes();
void apply_ros_tilt_pose();
void apply_ros_wave_pose();
void apply_ros_sit_pose();
void process_serial_keyboard();
void clear_keyboard_drive();
void set_keyboard_drive(int x, int y, int r);
void handle_control_frame(char *cmd);
void send_slave_packet(uint16_t updateMask);
void set_servo_target(int leg_number, int joint_number, int angle);
void apply_servo_targets_staged();
void mark_all_targets_dirty();
void leg_IK(int leg_number, float X, float Y, float Z);
void tripod_gait();
void wave_gait();
void ripple_gait();
void tetrapod_gait();
void compute_strides();
void compute_amplitudes();
void set_all_90();
void battery_monitor();
void print_debug();


//***********************************************************************
// setup()
//***********************************************************************
void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(10);

  setup_wifi_udp();

  Serial2.begin(SLAVE_UART_BAUD, SERIAL_8N1, SLAVE_UART_RX_PIN, SLAVE_UART_TX_PIN);
  Serial.println("Master UART ready on TX GPIO18 -> Slave RX GPIO18");

  // --- ESP32Servo Init ---
  // Required by ESP32Servo before attaching any servo
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  // Attach Legs 1-3 servos (MG996R pulse range)
  coxa1_servo.attach(COXA1_SERVO,   610, 2400);
  femur1_servo.attach(FEMUR1_SERVO, 610, 2400);
  tibia1_servo.attach(TIBIA1_SERVO, 610, 2400);
  coxa2_servo.attach(COXA2_SERVO,   610, 2400);
  femur2_servo.attach(FEMUR2_SERVO, 610, 2400);
  tibia2_servo.attach(TIBIA2_SERVO, 610, 2400);
  coxa3_servo.attach(COXA3_SERVO,   610, 2400);
  femur3_servo.attach(FEMUR3_SERVO, 610, 2400);
  tibia3_servo.attach(TIBIA3_SERVO, 610, 2400);

  for (int i = 0; i < NUM_SERVOS; i++) {
    targetAngle[i] = 90;
    lastAngle[i] = -1;
    targetDirty[i] = false;
  }

  Serial.println("USB Serial keyboard controls active. Use the Python controller script.");

  // Initialize battery monitor array
  for (batt_voltage_index = 0; batt_voltage_index < 50; batt_voltage_index++)
    batt_voltage_array[batt_voltage_index] = 0;
  batt_voltage_sum = 0;
  batt_voltage_index = 0;

  // Clear offsets
  for (leg_num = 0; leg_num < 6; leg_num++) {
    offset_X[leg_num] = 0.0;
    offset_Y[leg_num] = 0.0;
    offset_Z[leg_num] = 0.0;
  }
  capture_offsets = false;
  step_height_multiplier = 1.0;

  mode = 0;
  gait = 1;
  gait_speed = 0;
  reset_position = true;
  leg1_IK_control = true;
  leg6_IK_control = true;

  print_keyboard_help();
}


//***********************************************************************
// send_slave_packet(mask)
// Sends pre-computed leg 4-5-6 angles to Slave ESP32 via framed UART.
// Frame: A5 5A VERSION SEQ LEN PAYLOAD CHECKSUM
// CHECKSUM is XOR of VERSION, SEQ, LEN, and PAYLOAD bytes.
//***********************************************************************
void append_int16(uint8_t *buf, int &idx, int16_t value)
{
  buf[idx++] = (uint8_t)(value & 0xFF);
  buf[idx++] = (uint8_t)((value >> 8) & 0xFF);
}

void append_uint16(uint8_t *buf, int &idx, uint16_t value)
{
  buf[idx++] = (uint8_t)(value & 0xFF);
  buf[idx++] = (uint8_t)((value >> 8) & 0xFF);
}

void set_slave_packet_angle(int remoteIndex, int angle)
{
  angle = constrain(angle, 0, 180);
  switch (remoteIndex) {
    case 0: slavePkt.coxa4 = angle; break;
    case 1: slavePkt.femur4 = angle; break;
    case 2: slavePkt.tibia4 = angle; break;
    case 3: slavePkt.coxa5 = angle; break;
    case 4: slavePkt.femur5 = angle; break;
    case 5: slavePkt.tibia5 = angle; break;
    case 6: slavePkt.coxa6 = angle; break;
    case 7: slavePkt.femur6 = angle; break;
    case 8: slavePkt.tibia6 = angle; break;
  }
}

void write_local_servo_by_index(int servoIndex, int angle)
{
  angle = constrain(angle, 0, 180);
  switch (servoIndex) {
    case 0: coxa1_servo.write(angle); break;
    case 1: femur1_servo.write(angle); break;
    case 2: tibia1_servo.write(angle); break;
    case 3: coxa2_servo.write(angle); break;
    case 4: femur2_servo.write(angle); break;
    case 5: tibia2_servo.write(angle); break;
    case 6: coxa3_servo.write(angle); break;
    case 7: femur3_servo.write(angle); break;
    case 8: tibia3_servo.write(angle); break;
  }
}

void set_servo_target(int leg_number, int joint_number, int angle)
{
  if (leg_number < 0 || leg_number >= NUM_LEGS ||
      joint_number < 0 || joint_number >= JOINTS_PER_LEG) {
    return;
  }

  int servoIndex = leg_number * JOINTS_PER_LEG + joint_number;
  angle = constrain(angle, 0, 180);
  targetAngle[servoIndex] = angle;

  if (servoIndex >= LOCAL_SERVO_COUNT)
    set_slave_packet_angle(servoIndex - LOCAL_SERVO_COUNT, angle);

  if (lastAngle[servoIndex] != angle)
    targetDirty[servoIndex] = true;
}

void mark_all_targets_dirty()
{
  for (int i = 0; i < NUM_SERVOS; i++) {
    targetDirty[i] = true;
    if (i >= LOCAL_SERVO_COUNT)
      set_slave_packet_angle(i - LOCAL_SERVO_COUNT, targetAngle[i]);
  }
}

bool any_dirty_targets()
{
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (targetDirty[i])
      return true;
  }
  return false;
}

void send_slave_packet(uint16_t updateMask)
{
  uint8_t frame[2 + 3 + SLAVE_PAYLOAD_SIZE + 1];
  int idx = 0;
  updateMask &= SLAVE_ALL_SERVOS_MASK;

  frame[idx++] = PACKET_HEADER_1;
  frame[idx++] = PACKET_HEADER_2;
  frame[idx++] = PACKET_VERSION;
  frame[idx++] = slavePacketSeq++;
  frame[idx++] = SLAVE_PAYLOAD_SIZE;

  append_uint16(frame, idx, updateMask);
  append_int16(frame, idx, slavePkt.coxa4);
  append_int16(frame, idx, slavePkt.femur4);
  append_int16(frame, idx, slavePkt.tibia4);
  append_int16(frame, idx, slavePkt.coxa5);
  append_int16(frame, idx, slavePkt.femur5);
  append_int16(frame, idx, slavePkt.tibia5);
  append_int16(frame, idx, slavePkt.coxa6);
  append_int16(frame, idx, slavePkt.femur6);
  append_int16(frame, idx, slavePkt.tibia6);

  uint8_t checksum = 0;
  for (int i = 2; i < idx; i++)
    checksum ^= frame[i];
  frame[idx++] = checksum;

  Serial2.write(frame, idx);
  lastSlaveHeartbeatTime = millis();
}

void apply_servo_targets_staged()
{
  bool sentSlavePacket = false;

  while (any_dirty_targets()) {
    int batchCount = 0;
    uint16_t slaveMask = 0;

    for (int i = 0; i < NUM_SERVOS && batchCount < MAX_SERVO_WRITES_PER_BATCH; i++) {
      if (!targetDirty[i])
        continue;

      if (i < LOCAL_SERVO_COUNT) {
        write_local_servo_by_index(i, targetAngle[i]);
      } else {
        slaveMask |= (uint16_t)(1 << (i - LOCAL_SERVO_COUNT));
        set_slave_packet_angle(i - LOCAL_SERVO_COUNT, targetAngle[i]);
      }

      lastAngle[i] = targetAngle[i];
      targetDirty[i] = false;
      batchCount++;
    }

    if (slaveMask != 0) {
      send_slave_packet(slaveMask);
      sentSlavePacket = true;
    }

    if (any_dirty_targets())
      delay(SERVO_BATCH_DELAY_MS);
  }

  if (!sentSlavePacket && (millis() - lastSlaveHeartbeatTime) >= SLAVE_HEARTBEAT_MS)
    send_slave_packet(0);
}


//***********************************************************************
// Main Loop
//***********************************************************************
void loop()
{
  process_udp_control();
  process_serial_keyboard();

  if (rosTiltActive &&
      (millis() - lastUdpTiltTime) > UDP_CONTROL_TIMEOUT_MS) {
    clear_ros_tilt();
    controlSource = "UDP tilt timeout";
    Serial.println("UDP tilt timeout: home");
  }

  if (rosWaveActive &&
      ((millis() - lastUdpWaveTime) > UDP_WAVE_TIMEOUT_MS ||
       (millis() - rosWaveStartTime) > ROS_WAVE_MAX_DURATION_MS)) {
    if ((millis() - rosWaveStartTime) > ROS_WAVE_MAX_DURATION_MS)
      rosWaveBlockedUntilOff = true;
    clear_ros_wave();
    controlSource = "UDP wave timeout";
    Serial.println("UDP wave timeout: home");
  }

  if (udpControlActive &&
      (millis() - lastUdpControlTime) > UDP_CONTROL_TIMEOUT_MS) {
    clear_keyboard_drive();
    if (rosTiltActive) {
      clear_ros_tilt();
      Serial.println("UDP control timeout: tilt home");
    }
    if (rosWaveActive) {
      clear_ros_wave();
      Serial.println("UDP control timeout: wave home");
    }
    if (mode == 1) {
      mode = 0;
      tick = 0;
      reset_position = true;
    }
    udpControlActive = false;
    controlSource = "UDP timeout";
    Serial.println("UDP control timeout: stop/home");
  }

  if (lastControlFrameTime > 0 &&
      (millis() - lastControlFrameTime) > CONTROL_FRAME_TIMEOUT_MS) {
    clear_keyboard_drive();
    if (mode == 1) {
      mode = 0;
      tick = 0;
      reset_position = true;
      Serial.println("Control frame timeout: stop/home");
    }
    lastControlFrameTime = 0;
  }

  currentTime = millis();
  if ((currentTime - previousTime) > FRAME_TIME_MS)
  {
    previousTime = currentTime;

    // Reset legs to home position when commanded
    if (reset_position == true) {
      set_home_pose();
      reset_position = false;
    }

    if (rosCalibrationActive) {
      clear_keyboard_drive();
      mode = 99;
      tick = 0;
    } else if (rosSitActive)
      apply_ros_sit_pose();
    else if (rosTiltActive)
      apply_ros_tilt_pose();
    else if (rosWaveActive)
      apply_ros_wave_pose();

    if (mode < 99) {
      for (leg_num = 0; leg_num < 6; leg_num++)
        leg_IK(leg_num,
               current_X[leg_num] + offset_X[leg_num],
               current_Y[leg_num] + offset_Y[leg_num],
               current_Z[leg_num] + offset_Z[leg_num]);
    } else if (mode == 99) {
      set_all_90();
    }

    // Reset leg lift first-pass flags if not in leg lift mode
    if (mode != 4) {
      leg1_IK_control = true;
      leg6_IK_control = true;
    }

    apply_servo_targets_staged();

    battery_monitor();
    print_debug();

    // Mode dispatch (gait and body control)
    if (mode == 1 && !rosSitActive && !rosCalibrationActive) {
      if (gait == 0) tripod_gait();
      if (gait == 1) wave_gait();
      if (gait == 2) ripple_gait();
      if (gait == 3) tetrapod_gait();
    }
  }
}


//***********************************************************************
// USB Serial Keyboard Helpers
//***********************************************************************
void setup_wifi_udp()
{
  bool stationConfigured =
      strlen(WIFI_STA_SSID) > 0 &&
      strcmp(WIFI_STA_SSID, "YOUR_LAPTOP_HOTSPOT_SSID") != 0;

  if (stationConfigured) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASSWORD);
    Serial.print("Connecting to laptop hotspot");

    unsigned long startMs = millis();
    while (WiFi.status() != WL_CONNECTED &&
           (millis() - startMs) < UDP_CONNECT_TIMEOUT_MS) {
      delay(250);
      Serial.print(".");
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED &&
        start_control_udp("station", WiFi.localIP())) {
      return;
    }

    Serial.println("Laptop hotspot unavailable. Trying fallback AP.");
  } else {
    Serial.println("Laptop hotspot SSID not set. Trying fallback AP.");
  }

  if (!WIFI_AP_FALLBACK_ENABLED) {
    Serial.println("WiFi UDP disabled. USB Serial control remains available.");
    return;
  }

  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(WIFI_AP_IP, WIFI_AP_GATEWAY, WIFI_AP_SUBNET);
  if (!WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD)) {
    Serial.println("Fallback AP failed. USB Serial control remains available.");
    return;
  }

  wifiFallbackApActive = true;
  start_control_udp("fallback AP", WiFi.softAPIP());
}

bool start_control_udp(const char *networkLabel, IPAddress ip)
{
  if (controlUdp.begin(UDP_CONTROL_PORT) == 0) {
    Serial.println("UDP listener failed to start. USB Serial control remains available.");
    return false;
  }

  udpControlEnabled = true;
  Serial.print("WiFi ");
  Serial.print(networkLabel);
  Serial.print(" ready. Master IP: ");
  Serial.println(ip);
  Serial.print("UDP control listening on port ");
  Serial.println(UDP_CONTROL_PORT);
  if (wifiFallbackApActive) {
    Serial.print("Connect laptop WiFi to ");
    Serial.print(WIFI_AP_SSID);
    Serial.println(" and launch ROS with esp_host:=192.168.4.1");
  }
  return true;
}

void process_udp_control()
{
  if (!udpControlEnabled)
    return;

  int packetSize = controlUdp.parsePacket();
  while (packetSize > 0) {
    int len = controlUdp.read(udpPacket, sizeof(udpPacket) - 1);
    if (len > 0) {
      while (len > 0 &&
             (udpPacket[len - 1] == '\n' ||
              udpPacket[len - 1] == '\r' ||
              udpPacket[len - 1] == ' ' ||
              udpPacket[len - 1] == '\t')) {
        len--;
      }
      udpPacket[len] = '\0';
      handle_udp_control_packet(udpPacket);
    }
    packetSize = controlUdp.parsePacket();
  }
}

bool parse_int_field(int &value, long minValue, long maxValue)
{
  char *token = strtok(NULL, ",");
  if (token == NULL)
    return false;

  while (*token == ' ' || *token == '\t')
    token++;
  if (*token == '\0')
    return false;

  char *endPtr = NULL;
  long parsed = strtol(token, &endPtr, 10);
  while (endPtr != NULL && (*endPtr == ' ' || *endPtr == '\t'))
    endPtr++;
  if (endPtr == NULL || *endPtr != '\0')
    return false;
  if (parsed < minValue || parsed > maxValue)
    return false;

  value = (int)parsed;
  return true;
}

bool no_more_udp_fields()
{
  return strtok(NULL, ",") == NULL;
}

float home_z(int leg)
{
  if (leg < 0 || leg >= NUM_LEGS)
    return -80.0;
  return HOME_Z[leg] - rosBodyHeightMm;
}

void set_home_pose()
{
  for (leg_num = 0; leg_num < 6; leg_num++) {
    current_X[leg_num] = HOME_X[leg_num];
    current_Y[leg_num] = HOME_Y[leg_num];
    current_Z[leg_num] = home_z(leg_num);
  }
}

void stop_drive_home()
{
  clear_keyboard_drive();
  mode = 0;
  tick = 0;
  reset_position = true;
}

void clear_ros_tilt()
{
  rosTiltActive = false;
  rosTiltRollTenths = 0;
  rosTiltPitchTenths = 0;
  lastUdpTiltTime = 0;
  rosTiltLastPrinted = false;
  stop_drive_home();
}

void clear_ros_wave()
{
  rosWaveActive = false;
  lastUdpWaveTime = 0;
  rosWaveStartTime = 0;
  rosWaveLastPrinted = false;
  stop_drive_home();
}

void clear_ros_sit()
{
  rosSitActive = false;
  rosSitLastPrinted = false;
  stop_drive_home();
}

void clear_ros_calibration()
{
  rosCalibrationActive = false;
  if (mode == 99)
    mode = 0;
  stop_drive_home();
}

void clear_ros_special_modes()
{
  if (rosTiltActive)
    clear_ros_tilt();
  if (rosWaveActive)
    clear_ros_wave();
  if (rosSitActive)
    clear_ros_sit();
  if (rosCalibrationActive)
    clear_ros_calibration();
}

void apply_ros_tilt_pose()
{
  float rollRad = radians(rosTiltRollTenths / 10.0);
  float pitchRad = radians(rosTiltPitchTenths / 10.0);

  clear_keyboard_drive();
  mode = 0;
  tick = 0;

  for (leg_num = 0; leg_num < 6; leg_num++) {
    float dz = BODY_X[leg_num] * sin(pitchRad) - BODY_Y[leg_num] * sin(rollRad);
    dz = constrain(dz, -ROS_TILT_MAX_Z_MM, ROS_TILT_MAX_Z_MM);
    current_X[leg_num] = HOME_X[leg_num];
    current_Y[leg_num] = HOME_Y[leg_num];
    current_Z[leg_num] = home_z(leg_num) + dz;
  }
}

void apply_ros_wave_pose()
{
  clear_keyboard_drive();
  mode = 0;
  tick = 0;
  set_home_pose();

  unsigned long elapsed = millis() - rosWaveStartTime;
  float liftRamp = constrain((float)elapsed / (float)ROS_WAVE_RAMP_MS, 0.0, 1.0);
  unsigned long remaining = 0;
  if (elapsed < ROS_WAVE_MAX_DURATION_MS)
    remaining = ROS_WAVE_MAX_DURATION_MS - elapsed;
  float lowerRamp = constrain((float)remaining / (float)ROS_WAVE_RAMP_MS, 0.0, 1.0);
  float envelope = liftRamp * lowerRamp;
  float swing = sin(2.0 * M_PI * (float)(elapsed % ROS_WAVE_CYCLE_MS) /
                    (float)ROS_WAVE_CYCLE_MS);

  uint8_t leg = ROS_WAVE_LEG_INDEX;
  current_X[leg] = HOME_X[leg] + ROS_WAVE_SWING_X_MM * envelope * swing;
  current_Y[leg] = HOME_Y[leg];
  current_Z[leg] = home_z(leg) + ROS_WAVE_LIFT_MM * envelope;
}

void apply_ros_sit_pose()
{
  clear_keyboard_drive();
  mode = 0;
  tick = 0;

  for (leg_num = 0; leg_num < 6; leg_num++) {
    current_X[leg_num] = HOME_X[leg_num] * ROS_SIT_FOOT_SCALE;
    current_Y[leg_num] = HOME_Y[leg_num] * ROS_SIT_FOOT_SCALE;
    current_Z[leg_num] = HOME_Z[leg_num] - ROS_SIT_BODY_HEIGHT_MM;
  }
}

bool handle_udp_control_packet(char *packet)
{
  size_t packetLen = strlen(packet);
  if (packetLen == 0 || packet[packetLen - 1] == ',' || strstr(packet, ",,") != NULL)
    return false;

  char *token = strtok(packet, ",");
  if (token == NULL)
    return false;

  bool movementPacket = strcmp(token, "HXP1") == 0;
  bool tiltPacket = strcmp(token, "HXT1") == 0;
  bool stancePacket = strcmp(token, "HXS1") == 0;
  bool wavePacket = strcmp(token, "HXW1") == 0;
  bool sitPacket = strcmp(token, "HST1") == 0;
  bool calibrationPacket = strcmp(token, "HCAL1") == 0;
  if (!movementPacket && !tiltPacket && !stancePacket && !wavePacket &&
      !sitPacket && !calibrationPacket)
    return false;

  int seq = 0;
  if (!parse_int_field(seq, 0, 65535))
    return false;
  (void)seq;

  if (sitPacket) {
    int active = 0;
    if (!parse_int_field(active, 0, 1) ||
        !no_more_udp_fields())
      return false;

    lastUdpControlTime = millis();
    udpControlActive = true;
    controlSource = "WiFi UDP sit";

    if (active == 0) {
      clear_ros_sit();
      Serial.println("ROS sit off: home");
      return true;
    }

    if (rosTiltActive)
      clear_ros_tilt();
    if (rosWaveActive)
      clear_ros_wave();
    if (rosCalibrationActive)
      clear_ros_calibration();
    rosSitActive = true;
    rosSitLastPrinted = false;
    apply_ros_sit_pose();

    if (!rosSitLastPrinted) {
      Serial.println("ROS sit active: walking disabled");
      rosSitLastPrinted = true;
    }
    return true;
  }

  if (calibrationPacket) {
    int calibrationMode = 0;
    if (!parse_int_field(calibrationMode, 0, 90) ||
        !no_more_udp_fields() ||
        (calibrationMode != 0 && calibrationMode != 90))
      return false;

    lastUdpControlTime = millis();
    udpControlActive = true;
    controlSource = "WiFi UDP cal";

    if (calibrationMode == 0) {
      clear_ros_calibration();
      Serial.println("ROS calibration off: home");
      return true;
    }

    if (rosTiltActive)
      clear_ros_tilt();
    if (rosWaveActive)
      clear_ros_wave();
    if (rosSitActive)
      clear_ros_sit();
    rosCalibrationActive = true;
    clear_keyboard_drive();
    mode = 99;
    tick = 0;
    set_all_90();
    apply_servo_targets_staged();
    Serial.println("ROS calibration active: calibrated all servos to 90");
    return true;
  }

  if (tiltPacket) {
    int active = 0;
    int rollTenths = 0;
    int pitchTenths = 0;
    if (!parse_int_field(active, 0, 1) ||
        !parse_int_field(rollTenths, -900, 900) ||
        !parse_int_field(pitchTenths, -900, 900) ||
        !no_more_udp_fields())
      return false;

    lastUdpControlTime = millis();
    lastUdpTiltTime = lastUdpControlTime;
    udpControlActive = true;
    controlSource = "WiFi UDP tilt";

    if (active == 0) {
      clear_ros_tilt();
      Serial.println("ROS tilt mode off: home");
      return true;
    }

    if (rosSitActive || rosCalibrationActive) {
      clear_keyboard_drive();
      return true;
    }

    if (rosWaveActive)
      clear_ros_wave();
    rosTiltActive = true;
    rosTiltRollTenths = constrain(rollTenths, -ROS_TILT_MAX_TENTHS_DEG, ROS_TILT_MAX_TENTHS_DEG);
    rosTiltPitchTenths = constrain(pitchTenths, -ROS_TILT_MAX_TENTHS_DEG, ROS_TILT_MAX_TENTHS_DEG);
    apply_ros_tilt_pose();

    if (!rosTiltLastPrinted) {
      Serial.println("ROS tilt mode active: walking disabled");
      rosTiltLastPrinted = true;
    }
    return true;
  }

  if (stancePacket) {
    int bodyHeight = 0;
    if (!parse_int_field(bodyHeight, -100, 100) ||
        !no_more_udp_fields())
      return false;

    lastUdpControlTime = millis();
    udpControlActive = true;
    controlSource = "WiFi UDP stance";

    if (rosSitActive || rosCalibrationActive) {
      clear_keyboard_drive();
      return true;
    }

    int clampedHeight = constrain(bodyHeight, ROS_BODY_HEIGHT_MIN_MM, ROS_BODY_HEIGHT_MAX_MM);
    if (clampedHeight != rosBodyHeightMm) {
      rosBodyHeightMm = clampedHeight;
      Serial.print("ROS stance height: ");
      Serial.print(rosBodyHeightMm);
      Serial.println(" mm");
    }

    clear_keyboard_drive();
    if (rosWaveActive)
      clear_ros_wave();
    if (rosTiltActive)
      apply_ros_tilt_pose();
    else
      stop_drive_home();
    return true;
  }

  if (wavePacket) {
    int active = 0;
    if (!parse_int_field(active, 0, 1) ||
        !no_more_udp_fields())
      return false;

    lastUdpControlTime = millis();
    lastUdpWaveTime = lastUdpControlTime;
    udpControlActive = true;
    controlSource = "WiFi UDP wave";

    if (active == 0) {
      rosWaveBlockedUntilOff = false;
      clear_ros_wave();
      Serial.println("ROS hi-wave off: home");
      return true;
    }

    if (rosWaveBlockedUntilOff) {
      stop_drive_home();
      return true;
    }

    if (rosSitActive || rosCalibrationActive) {
      clear_keyboard_drive();
      return true;
    }

    if (rosTiltActive) {
      clear_ros_wave();
      return true;
    }

    if (!rosWaveActive) {
      rosWaveStartTime = lastUdpControlTime;
      rosWaveLastPrinted = false;
    }
    rosWaveActive = true;
    stop_drive_home();
    apply_ros_wave_pose();
    if (!rosWaveLastPrinted) {
      Serial.println("ROS hi-wave active: walking disabled");
      rosWaveLastPrinted = true;
    }
    return true;
  }

  int forward = 0;
  int strafe = 0;
  int yaw = 0;
  int parsedGait = 0;
  int parsedSlow = 0;
  if (!parse_int_field(forward, -127, 127) ||
      !parse_int_field(strafe, -127, 127) ||
      !parse_int_field(yaw, -127, 127) ||
      !parse_int_field(parsedGait, 0, 3) ||
      !parse_int_field(parsedSlow, 0, 1) ||
      !no_more_udp_fields())
    return false;

  lastUdpControlTime = millis();
  udpControlActive = true;
  controlSource = "WiFi UDP";

  if (rosTiltActive || rosWaveActive || rosSitActive || rosCalibrationActive) {
    clear_keyboard_drive();
    mode = rosCalibrationActive ? 99 : 0;
    return true;
  }

  gait = parsedGait;
  gait_speed = parsedSlow;

  if (forward == 0 && strafe == 0 && yaw == 0) {
    stop_drive_home();
    return true;
  }

  inputRY = forward;
  inputRX = strafe;
  inputLX = yaw;
  inputLY = 0;
  keyboardCommandedX = forward;
  keyboardCommandedY = strafe;
  keyboardCommandedR = yaw;
  use_keyboard_input = true;

  if (mode != 1) {
    tick = 0;
    reset_position = true;
  }
  mode = 1;
  return true;
}

void print_keyboard_help()
{
  Serial.println();
  Serial.println("Keyboard controls over USB Serial:");
  Serial.println("  Python sends: K mode gait speed rx ry lx ly flags");
  Serial.println("  Walk axes: w/s forward/back, a/d strafe, q/e rotate, x stop/home");
  Serial.println("  1: tripod   2: wave(default)   3: ripple   4: tetrapod");
  Serial.println("  0: all servos to 90/calibration   h: home   +/-: fast/slow");
  Serial.println("  UDP: HST1 sit/home, HCAL1 calibrated all-90/home");
  Serial.println("  !<leg><joint><angle> tests one servo, e.g. !1c90 or !6t120");
  Serial.println("    leg = 1..6, joint = c/f/t, angle = 0..180");
  Serial.println();
}

void clear_keyboard_drive()
{
  keyboardCommandedX = 0;
  keyboardCommandedY = 0;
  keyboardCommandedR = 0;
  inputRX = 0;
  inputRY = 0;
  inputLX = 0;
  inputLY = 0;
}

void set_keyboard_drive(int x, int y, int r)
{
  keyboardCommandedX = x;
  keyboardCommandedY = y;
  keyboardCommandedR = r;
  inputRY = constrain(x, -127, 127);
  inputRX = constrain(y, -127, 127);
  inputLX = constrain(r, -127, 127);
  inputLY = 0;
  use_keyboard_input = true;
  if (mode != 1) {
    tick = 0;
    reset_position = true;
  }
  mode = 1;
}

bool write_test_servo(int leg, char joint, int angle)
{
  udpControlActive = false;
  controlSource = "USB serial";
  clear_ros_special_modes();

  if (joint >= 'A' && joint <= 'Z')
    joint = joint - 'A' + 'a';

  angle = constrain(angle, 0, 180);
  clear_keyboard_drive();
  use_keyboard_input = true;
  mode = 100; // manual servo test; do not let IK overwrite the test angle

  int jointIndex = -1;
  if (joint == 'c') jointIndex = 0;
  if (joint == 'f') jointIndex = 1;
  if (joint == 't') jointIndex = 2;

  if (leg < 1 || leg > 6 || jointIndex < 0) {
    Serial.println("Servo test format: !<leg><joint><angle>, e.g. !1c90 or !6t120");
    return false;
  }

  set_servo_target(leg - 1, jointIndex, angle);
  if (leg == 6) {
    if (jointIndex == 0) leg6_coxa = angle;
    if (jointIndex == 1) leg6_femur = angle;
    if (jointIndex == 2) leg6_tibia = angle;
  }
  apply_servo_targets_staged();

  Serial.printf("Servo test: leg %d %c = %d\n", leg, joint, angle);
  return true;
}

void handle_control_frame(char *cmd)
{
  char tag = 0;
  int frameMode = 0;
  int frameGait = gait;
  int frameSpeed = gait_speed;
  int rx = 0;
  int ry = 0;
  int lx = 0;
  int ly = 0;
  int flags = 0;

  int parsed = sscanf(cmd, " %c %d %d %d %d %d %d %d %d",
                      &tag, &frameMode, &frameGait, &frameSpeed,
                      &rx, &ry, &lx, &ly, &flags);
  if (parsed != 9 || (tag != 'K' && tag != 'k')) {
    Serial.println("Control frame format: K mode gait speed rx ry lx ly flags");
    return;
  }

  lastControlFrameTime = millis();
  udpControlActive = false;
  controlSource = "USB serial";
  clear_ros_special_modes();
  gait = constrain(frameGait, 0, 3);
  gait_speed = constrain(frameSpeed, 0, 1);
  inputRX = constrain(rx, -127, 127);
  inputRY = constrain(ry, -127, 127);
  inputLX = constrain(lx, -127, 127);
  inputLY = constrain(ly, -127, 127);

  if (flags & CONTROL_FLAG_CLEAR_OFFSETS) {
    for (leg_num = 0; leg_num < 6; leg_num++) {
      offset_X[leg_num] = 0;
      offset_Y[leg_num] = 0;
      offset_Z[leg_num] = 0;
    }
    step_height_multiplier = 1.0;
    capture_offsets = false;
    Serial.println("Offsets cleared");
  }

  if (flags & CONTROL_FLAG_CAPTURE_OFFSETS) {
    capture_offsets = false;
    Serial.println("Capture offsets ignored while only walking mode is enabled");
  }

  if (flags & CONTROL_FLAG_ALL_90) {
    clear_keyboard_drive();
    mode = 99;
    tick = 0;
    set_all_90();
    apply_servo_targets_staged();
    Serial.println("Calibration: all servos to 90");
    return;
  }

  if (flags & CONTROL_FLAG_HOME) {
    clear_keyboard_drive();
    mode = 0;
    tick = 0;
    reset_position = true;
    Serial.println("Stop/home");
    return;
  }

  if (frameMode == 1) {
    if (mode != 1) {
      tick = 0;
      reset_position = true;
    }
    mode = 1;
  } else if (frameMode == 99) {
    mode = 99;
  } else {
    mode = 0;
  }
}

void handle_serial_line(char *cmd)
{
  while (*cmd == ' ')
    cmd++;

  if (*cmd == 'K' || *cmd == 'k') {
    handle_control_frame(cmd);
    return;
  }

  if (*cmd == '?' || *cmd == 'h') {
    print_keyboard_help();
    return;
  }

  int leg = 0;
  int angle = 0;
  char joint = 0;
  if (sscanf(cmd, "%d %c %d", &leg, &joint, &angle) == 3) {
    write_test_servo(leg, joint, angle);
    return;
  }

  Serial.println("Servo test format: !<leg><joint><angle>, e.g. !1c90 or !6t120");
}

void handle_keyboard_char(char ch)
{
  udpControlActive = false;
  controlSource = "USB serial";
  clear_ros_special_modes();

  if (ch >= 'A' && ch <= 'Z')
    ch = ch - 'A' + 'a';

  switch (ch) {
    case 'w':
      set_keyboard_drive(90, 0, 0);
      Serial.println("Drive: forward");
      break;
    case 's':
      set_keyboard_drive(-90, 0, 0);
      Serial.println("Drive: backward");
      break;
    case 'a':
      set_keyboard_drive(0, -90, 0);
      Serial.println("Drive: strafe left");
      break;
    case 'd':
      set_keyboard_drive(0, 90, 0);
      Serial.println("Drive: strafe right");
      break;
    case 'q':
      set_keyboard_drive(0, 0, -90);
      Serial.println("Drive: rotate left");
      break;
    case 'e':
      set_keyboard_drive(0, 0, 90);
      Serial.println("Drive: rotate right");
      break;
    case 'x':
    case 'h':
      clear_keyboard_drive();
      use_keyboard_input = true;
      mode = 0;
      tick = 0;
      reset_position = true;
      Serial.println("Stop/home");
      break;
    case '0':
      clear_keyboard_drive();
      use_keyboard_input = true;
      mode = 99;
      set_all_90();
      apply_servo_targets_staged();
      Serial.println("Calibration: all servos to 90");
      break;
    case '1':
      gait = 0;
      if (mode != 1) {
        tick = 0;
        reset_position = true;
      }
      mode = 1;
      use_keyboard_input = true;
      Serial.println("Gait: tripod");
      break;
    case '2':
      gait = 1;
      if (mode != 1) {
        tick = 0;
        reset_position = true;
      }
      mode = 1;
      use_keyboard_input = true;
      Serial.println("Gait: wave");
      break;
    case '3':
      gait = 2;
      if (mode != 1) {
        tick = 0;
        reset_position = true;
      }
      mode = 1;
      use_keyboard_input = true;
      Serial.println("Gait: ripple");
      break;
    case '4':
      gait = 3;
      if (mode != 1) {
        tick = 0;
        reset_position = true;
      }
      mode = 1;
      use_keyboard_input = true;
      Serial.println("Gait: tetrapod");
      break;
    case '+':
      gait_speed = 0;
      Serial.println("Gait speed: fast");
      break;
    case '-':
      gait_speed = 1;
      Serial.println("Gait speed: slow");
      break;
    case '?':
      print_keyboard_help();
      break;
    case '\r':
    case '\n':
    case ' ':
    case '\t':
      break;
    default:
      Serial.println("Unknown keyboard command. Send ? for help.");
      break;
  }
}

void process_serial_keyboard()
{
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();

    if (serialLineActive) {
      if (ch == '\r' || ch == '\n') {
        serialLine[serialLineLen] = '\0';
        handle_serial_line(serialLine);
        serialLineLen = 0;
        serialLineActive = false;
      } else if (serialLineLen < sizeof(serialLine) - 1) {
        serialLine[serialLineLen++] = ch;
      }
      continue;
    }

    if (ch == '!') {
      serialLineActive = true;
      serialLineLen = 0;
      continue;
    }

    if (ch == 'K' || ch == 'k') {
      serialLineActive = true;
      serialLineLen = 0;
      serialLine[serialLineLen++] = ch;
      continue;
    }

    handle_keyboard_char(ch);
  }
}

void read_drive_commands()
{
  commandedX = inputRY;
  commandedY = inputRX;
  commandedR = inputLX;
}


//***********************************************************************
// Leg IK Routine
// Legs 0, 1, 2 (physical legs 1, 2, 3): queue local servo targets.
// Legs 3, 4, 5 (physical legs 4, 5, 6): queue slave servo targets.
//***********************************************************************
void leg_IK(int leg_number, float X, float Y, float Z)
{
  L0 = sqrt(sq(X) + sq(Y)) - COXA_LENGTH;
  L3 = sqrt(sq(L0) + sq(Z));

  if ((L3 < (TIBIA_LENGTH + FEMUR_LENGTH)) && (L3 > (TIBIA_LENGTH - FEMUR_LENGTH)))
  {
    // Tibia angle
    phi_tibia   = acos((sq(FEMUR_LENGTH) + sq(TIBIA_LENGTH) - sq(L3)) / (2 * FEMUR_LENGTH * TIBIA_LENGTH));
    theta_tibia = phi_tibia * RAD_TO_DEG - 23.0 + TIBIA_CAL[leg_number];
    theta_tibia = constrain(theta_tibia, 0.0, 180.0);

    // Femur angle
    gamma_femur = atan2(Z, L0);
    phi_femur   = acos((sq(FEMUR_LENGTH) + sq(L3) - sq(TIBIA_LENGTH)) / (2 * FEMUR_LENGTH * L3));
    theta_femur = (phi_femur + gamma_femur) * RAD_TO_DEG + 14.0 + 90.0 + FEMUR_CAL[leg_number];
    theta_femur = constrain(theta_femur, 0.0, 180.0);

    // Coxa angle
    theta_coxa = atan2(X, Y) * RAD_TO_DEG + COXA_CAL[leg_number];

    switch (leg_number)
    {
      // ---- MASTER: Legs 1, 2, 3 - queue local servo targets ----

      case 0:  // Leg 1
        if (leg1_IK_control == true) {
          theta_coxa = theta_coxa + 45.0;
          theta_coxa = constrain(theta_coxa, 0.0, 180.0);
          set_servo_target(leg_number, 0, int(theta_coxa));
          set_servo_target(leg_number, 1, int(theta_femur));
          set_servo_target(leg_number, 2, int(theta_tibia));
        }
        break;

      case 1:  // Leg 2
        theta_coxa = theta_coxa + 90.0;
        theta_coxa = constrain(theta_coxa, 0.0, 180.0);
        set_servo_target(leg_number, 0, int(theta_coxa));
        set_servo_target(leg_number, 1, int(theta_femur));
        set_servo_target(leg_number, 2, int(theta_tibia));
        break;

      case 2:  // Leg 3
        theta_coxa = theta_coxa + 135.0;
        theta_coxa = constrain(theta_coxa, 0.0, 180.0);
        set_servo_target(leg_number, 0, int(theta_coxa));
        set_servo_target(leg_number, 1, int(theta_femur));
        set_servo_target(leg_number, 2, int(theta_tibia));
        break;

      // ---- SLAVE: Legs 4, 5, 6 - queue slave servo targets ----

      case 3:  // Leg 4
        if (theta_coxa < 0)
          theta_coxa = theta_coxa + 225.0;
        else
          theta_coxa = theta_coxa - 135.0;
        theta_coxa = constrain(theta_coxa, 0.0, 180.0);
        set_servo_target(leg_number, 0, int(theta_coxa));
        set_servo_target(leg_number, 1, int(theta_femur));
        set_servo_target(leg_number, 2, int(theta_tibia));
        break;

      case 4:  // Leg 5
        if (theta_coxa < 0)
          theta_coxa = theta_coxa + 270.0;
        else
          theta_coxa = theta_coxa - 90.0;
        theta_coxa = constrain(theta_coxa, 0.0, 180.0);
        set_servo_target(leg_number, 0, int(theta_coxa));
        set_servo_target(leg_number, 1, int(theta_femur));
        set_servo_target(leg_number, 2, int(theta_tibia));
        break;

      case 5:  // Leg 6
        if (leg6_IK_control == true) {
          if (theta_coxa < 0)
            theta_coxa = theta_coxa + 315.0;
          else
            theta_coxa = theta_coxa - 45.0;
          theta_coxa = constrain(theta_coxa, 0.0, 180.0);
          set_servo_target(leg_number, 0, int(theta_coxa));
          set_servo_target(leg_number, 1, int(theta_femur));
          set_servo_target(leg_number, 2, int(theta_tibia));
          leg6_coxa = int(theta_coxa);
          leg6_femur = int(theta_femur);
          leg6_tibia = int(theta_tibia);
        }
        break;
    }
  }
}


//***********************************************************************
// Tripod Gait
//***********************************************************************
void tripod_gait()
{
  read_drive_commands();

  if ((abs(commandedX) > 15) || (abs(commandedY) > 15) || (abs(commandedR) > 15) || (tick > 0))
  {
    compute_strides();
    numTicks = round(duration / FRAME_TIME_MS / 2.0);
    for (leg_num = 0; leg_num < 6; leg_num++) {
      compute_amplitudes();
      switch (tripod_case[leg_num]) {
        case 1:
          current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * tick / numTicks);
          current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * tick / numTicks);
          current_Z[leg_num] = home_z(leg_num) + abs(amplitudeZ) * sin(M_PI * tick / numTicks);
          if (tick >= numTicks - 1) tripod_case[leg_num] = 2;
          break;
        case 2:
          current_X[leg_num] = HOME_X[leg_num] + amplitudeX * cos(M_PI * tick / numTicks);
          current_Y[leg_num] = HOME_Y[leg_num] + amplitudeY * cos(M_PI * tick / numTicks);
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) tripod_case[leg_num] = 1;
          break;
      }
    }
    if (tick < numTicks - 1) tick++;
    else tick = 0;
  }
}


//***********************************************************************
// Wave Gait
//***********************************************************************
void wave_gait()
{
  read_drive_commands();

  if ((abs(commandedX) > 15) || (abs(commandedY) > 15) || (abs(commandedR) > 15) || (tick > 0))
  {
    compute_strides();
    numTicks = round(duration / FRAME_TIME_MS / 6.0);
    for (leg_num = 0; leg_num < 6; leg_num++) {
      compute_amplitudes();
      switch (wave_case[leg_num]) {
        case 1:
          current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * tick / numTicks);
          current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * tick / numTicks);
          current_Z[leg_num] = home_z(leg_num) + abs(amplitudeZ) * sin(M_PI * tick / numTicks);
          if (tick >= numTicks - 1) wave_case[leg_num] = 6;
          break;
        case 2:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) wave_case[leg_num] = 1;
          break;
        case 3:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) wave_case[leg_num] = 2;
          break;
        case 4:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) wave_case[leg_num] = 3;
          break;
        case 5:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) wave_case[leg_num] = 4;
          break;
        case 6:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.5;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.5;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) wave_case[leg_num] = 5;
          break;
      }
    }
    if (tick < numTicks - 1) tick++;
    else tick = 0;
  }
}


//***********************************************************************
// Ripple Gait
//***********************************************************************
void ripple_gait()
{
  read_drive_commands();

  if ((abs(commandedX) > 15) || (abs(commandedY) > 15) || (abs(commandedR) > 15) || (tick > 0))
  {
    compute_strides();
    numTicks = round(duration / FRAME_TIME_MS / 6.0);
    for (leg_num = 0; leg_num < 6; leg_num++) {
      compute_amplitudes();
      switch (ripple_case[leg_num]) {
        case 1:
          current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * tick / (numTicks * 2));
          current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * tick / (numTicks * 2));
          current_Z[leg_num] = home_z(leg_num) + abs(amplitudeZ) * sin(M_PI * tick / (numTicks * 2));
          if (tick >= numTicks - 1) ripple_case[leg_num] = 2;
          break;
        case 2:
          current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * (numTicks + tick) / (numTicks * 2));
          current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * (numTicks + tick) / (numTicks * 2));
          current_Z[leg_num] = home_z(leg_num) + abs(amplitudeZ) * sin(M_PI * (numTicks + tick) / (numTicks * 2));
          if (tick >= numTicks - 1) ripple_case[leg_num] = 3;
          break;
        case 3:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.0;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.0;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) ripple_case[leg_num] = 4;
          break;
        case 4:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.0;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.0;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) ripple_case[leg_num] = 5;
          break;
        case 5:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.0;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.0;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) ripple_case[leg_num] = 6;
          break;
        case 6:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks / 2.0;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks / 2.0;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) ripple_case[leg_num] = 1;
          break;
      }
    }
    if (tick < numTicks - 1) tick++;
    else tick = 0;
  }
}


//***********************************************************************
// Tetrapod Gait
//***********************************************************************
void tetrapod_gait()
{
  read_drive_commands();

  if ((abs(commandedX) > 15) || (abs(commandedY) > 15) || (abs(commandedR) > 15) || (tick > 0))
  {
    compute_strides();
    numTicks = round(duration / FRAME_TIME_MS / 3.0);
    for (leg_num = 0; leg_num < 6; leg_num++) {
      compute_amplitudes();
      switch (tetrapod_case[leg_num]) {
        case 1:
          current_X[leg_num] = HOME_X[leg_num] - amplitudeX * cos(M_PI * tick / numTicks);
          current_Y[leg_num] = HOME_Y[leg_num] - amplitudeY * cos(M_PI * tick / numTicks);
          current_Z[leg_num] = home_z(leg_num) + abs(amplitudeZ) * sin(M_PI * tick / numTicks);
          if (tick >= numTicks - 1) tetrapod_case[leg_num] = 2;
          break;
        case 2:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) tetrapod_case[leg_num] = 3;
          break;
        case 3:
          current_X[leg_num] = current_X[leg_num] - amplitudeX / numTicks;
          current_Y[leg_num] = current_Y[leg_num] - amplitudeY / numTicks;
          current_Z[leg_num] = home_z(leg_num);
          if (tick >= numTicks - 1) tetrapod_case[leg_num] = 1;
          break;
      }
    }
    if (tick < numTicks - 1) tick++;
    else tick = 0;
  }
}


//***********************************************************************
// Compute Strides
//***********************************************************************
void compute_strides()
{
  strideX = 90 * commandedX / 127;
  strideY = 90 * commandedY / 127;
  strideR = 35 * commandedR / 127;

  sinRotZ = sin(radians(strideR));
  cosRotZ = cos(radians(strideR));

  if (gait_speed == 0) duration = 1080;
  else duration = 3240;
}


//***********************************************************************
// Compute Amplitudes
//***********************************************************************
void compute_amplitudes()
{
  totalX = HOME_X[leg_num] + BODY_X[leg_num];
  totalY = HOME_Y[leg_num] + BODY_Y[leg_num];

  rotOffsetX = totalY * sinRotZ + totalX * cosRotZ - totalX;
  rotOffsetY = totalY * cosRotZ - totalX * sinRotZ - totalY;

  amplitudeX = ((strideX + rotOffsetX) / 2.0);
  amplitudeY = ((strideY + rotOffsetY) / 2.0);
  amplitudeX = constrain(amplitudeX, -50, 50);
  amplitudeY = constrain(amplitudeY, -50, 50);

  if (abs(strideX + rotOffsetX) > abs(strideY + rotOffsetY))
    amplitudeZ = step_height_multiplier * (strideX + rotOffsetX) / 4.0;
  else
    amplitudeZ = step_height_multiplier * (strideY + rotOffsetY) / 4.0;
}


//***********************************************************************
// Set All Servos to 90 Degrees (calibration mode 99)
// Legs 1-3: write locally. Legs 4-6: pack into slavePkt.
//***********************************************************************
void set_all_90()
{
  for (int i = 0; i < 6; i++) {
    set_servo_target(i, 0, 90 + COXA_CAL[i]);
    set_servo_target(i, 1, 90 + FEMUR_CAL[i]);
    set_servo_target(i, 2, 90 + TIBIA_CAL[i]);
  }

  leg6_coxa = targetAngle[15];
  leg6_femur = targetAngle[16];
  leg6_tibia = targetAngle[17];
}


//***********************************************************************
// Battery Monitor
// ESP32: 12-bit ADC (0-4095), 3.3V reference
// Use voltage divider: 100kΩ + 33kΩ to scale 12.6V → ~3.1V at pin
//***********************************************************************
void battery_monitor()
{
  batt_voltage_sum -= batt_voltage_array[batt_voltage_index];
  batt_voltage_array[batt_voltage_index] = map(analogRead(BATT_VOLTAGE), 0, 4095, 0, 1497);
  batt_voltage_sum += batt_voltage_array[batt_voltage_index];
  batt_voltage_index++;
  if (batt_voltage_index > 49) batt_voltage_index = 0;
  batt_voltage = batt_voltage_sum / 50;
}


//***********************************************************************
// Print Debug
//***********************************************************************
void print_debug()
{
  static unsigned long lastDebugTime = 0;
  currentTime = millis();
  if ((currentTime - lastDebugTime) < 500)
    return;
  lastDebugTime = currentTime;

  Serial.print("Batt: ");
  Serial.print(float(batt_voltage) / 100.0);
  Serial.print("V | Mode: ");
  Serial.print(mode);
  Serial.print(" | Gait: ");
  Serial.print(gait);
  Serial.print(" | Tilt: ");
  if (rosTiltActive) {
    Serial.print(rosTiltRollTenths / 10.0);
    Serial.print(",");
    Serial.print(rosTiltPitchTenths / 10.0);
  } else {
    Serial.print("off");
  }
  Serial.print(" | Wave: ");
  Serial.print(rosWaveActive ? "on" : "off");
  Serial.print(" | Sit: ");
  Serial.print(rosSitActive ? "on" : "off");
  Serial.print(" | Cal90: ");
  Serial.print(rosCalibrationActive ? "on" : "off");
  Serial.print(" | Stance: ");
  Serial.print(rosBodyHeightMm);
  Serial.print("mm");
  Serial.print(" | WiFi: ");
  if (!udpControlEnabled)
    Serial.print("off");
  else if (wifiFallbackApActive)
    Serial.print("AP");
  else
    Serial.print("STA");
  Serial.print(" | Input: ");
  Serial.println(controlSource);
}
