//***********************************************************************
// Hexapod Slave ESP32
// - Receives pre-computed servo angles from Master ESP32 via wired UART
// - Directly drives Legs 4, 5, 6 (right side, 9 servos)
// - No IK math, no gamepad, no gait logic: just receive, verify, and write
//
// Hardware: ESP32 DevKit WROOM-32D/32U
// Servos:   MG996R (PWM 610us-2400us, 50Hz)
// Library:  ESP32Servo by Kevin Harrington (Arduino Library Manager)
//
// WIRING:
//   Master GPIO18 -> Slave GPIO18
//   Master GND    -> Slave GND / servo supply GND
//***********************************************************************

#include <ESP32Servo.h> // Install: Arduino Library Manager "ESP32Servo"


//***********************************************************************
// Slave UART Packet Configuration
// Frame: A5 5A VERSION SEQ LEN PAYLOAD CHECKSUM
// CHECKSUM is XOR of VERSION, SEQ, LEN, and PAYLOAD bytes.
// PAYLOAD is uint16_t update mask + 9 little-endian int16_t angles.
//***********************************************************************
const int SLAVE_UART_RX_PIN = 18;
const int SLAVE_UART_TX_PIN = -1; // unused on Slave
const unsigned long SLAVE_UART_BAUD = 115200;
const uint8_t PACKET_HEADER_1 = 0xA5;
const uint8_t PACKET_HEADER_2 = 0x5A;
const uint8_t PACKET_VERSION = 1;
const uint8_t SLAVE_PAYLOAD_SIZE = 20;
const int MAX_SERVO_WRITES_PER_BATCH = 8;
const int SERVO_BATCH_DELAY_MS = 4;
const uint16_t SLAVE_ALL_SERVOS_MASK = 0x01FF;

enum ParserState {
  WAIT_HEADER_1,
  WAIT_HEADER_2,
  READ_VERSION,
  READ_SEQUENCE,
  READ_LENGTH,
  READ_PAYLOAD,
  READ_CHECKSUM
};

ParserState parserState = WAIT_HEADER_1;
uint8_t frameSequence = 0;
uint8_t frameLength = 0;
uint8_t frameChecksum = 0;
uint8_t payloadIndex = 0;
uint8_t payload[SLAVE_PAYLOAD_SIZE];

unsigned long packetsReceived = 0;
unsigned long badLengthPackets = 0;
unsigned long badChecksumPackets = 0;


//***********************************************************************
// Slave Angle Packet - same logical fields as the Master payload.
//***********************************************************************
struct SlavePacket {
  int16_t coxa4;
  int16_t femur4;
  int16_t tibia4;
  int16_t coxa5;
  int16_t femur5;
  int16_t tibia5;
  int16_t coxa6;
  int16_t femur6;
  int16_t tibia6;
};

SlavePacket activePkt;
uint16_t activeMask = 0;
bool newPacket = false;


//***********************************************************************
// Pin Definitions - Slave ESP32 (right side, Legs 4, 5, 6 only)
// Matches HEX_MOVEMENT_CODE/states.jpeg exactly.
//***********************************************************************
const int COXA4_SERVO  = 13;
const int FEMUR4_SERVO = 12;
const int TIBIA4_SERVO = 14;
const int COXA5_SERVO  = 27;
const int FEMUR5_SERVO = 26;
const int TIBIA5_SERVO = 25;
const int COXA6_SERVO  = 33;
const int FEMUR6_SERVO = 32;
const int TIBIA6_SERVO = 15;


//***********************************************************************
// Servo Objects - Slave owns Legs 4, 5, 6 only
//***********************************************************************
Servo coxa4_servo;
Servo femur4_servo;
Servo tibia4_servo;
Servo coxa5_servo;
Servo femur5_servo;
Servo tibia5_servo;
Servo coxa6_servo;
Servo femur6_servo;
Servo tibia6_servo;

unsigned long lastPacketTime = 0;
unsigned long lastTimeoutWarningTime = 0;
const unsigned long PACKET_TIMEOUT_MS = 500;


//***********************************************************************
// Helpers
//***********************************************************************
int16_t read_int16_le(const uint8_t *buf, uint8_t &idx)
{
  int16_t value = (int16_t)(buf[idx] | (buf[idx + 1] << 8));
  idx += 2;
  return value;
}

uint16_t read_uint16_le(const uint8_t *buf, uint8_t &idx)
{
  uint16_t value = (uint16_t)(buf[idx] | (buf[idx + 1] << 8));
  idx += 2;
  return value;
}

void write_remote_servo_by_index(int servoIndex, int angle)
{
  angle = constrain(angle, 0, 180);
  switch (servoIndex) {
    case 0: coxa4_servo.write(angle); break;
    case 1: femur4_servo.write(angle); break;
    case 2: tibia4_servo.write(angle); break;
    case 3: coxa5_servo.write(angle); break;
    case 4: femur5_servo.write(angle); break;
    case 5: tibia5_servo.write(angle); break;
    case 6: coxa6_servo.write(angle); break;
    case 7: femur6_servo.write(angle); break;
    case 8: tibia6_servo.write(angle); break;
  }
}

int packet_angle_by_index(int servoIndex)
{
  switch (servoIndex) {
    case 0: return activePkt.coxa4;
    case 1: return activePkt.femur4;
    case 2: return activePkt.tibia4;
    case 3: return activePkt.coxa5;
    case 4: return activePkt.femur5;
    case 5: return activePkt.tibia5;
    case 6: return activePkt.coxa6;
    case 7: return activePkt.femur6;
    case 8: return activePkt.tibia6;
  }
  return 90;
}

void center_servos()
{
  for (int i = 0; i < 9; i++) {
    write_remote_servo_by_index(i, 90);
    if (i == MAX_SERVO_WRITES_PER_BATCH - 1)
      delay(SERVO_BATCH_DELAY_MS);
  }
}

void reset_parser()
{
  parserState = WAIT_HEADER_1;
  frameLength = 0;
  frameChecksum = 0;
  payloadIndex = 0;
}

void decode_payload()
{
  uint8_t idx = 0;
  activeMask = read_uint16_le(payload, idx) & SLAVE_ALL_SERVOS_MASK;
  activePkt.coxa4  = read_int16_le(payload, idx);
  activePkt.femur4 = read_int16_le(payload, idx);
  activePkt.tibia4 = read_int16_le(payload, idx);
  activePkt.coxa5  = read_int16_le(payload, idx);
  activePkt.femur5 = read_int16_le(payload, idx);
  activePkt.tibia5 = read_int16_le(payload, idx);
  activePkt.coxa6  = read_int16_le(payload, idx);
  activePkt.femur6 = read_int16_le(payload, idx);
  activePkt.tibia6 = read_int16_le(payload, idx);

  newPacket = true;
  lastPacketTime = millis();
  packetsReceived++;

  if ((packetsReceived % 50) == 0) {
    Serial.printf("UART OK: %lu packets | seq=%u | mask=0x%03X | badLen=%lu | badCks=%lu\n",
                  packetsReceived, frameSequence, activeMask, badLengthPackets, badChecksumPackets);
  }
}

void process_uart_byte(uint8_t b)
{
  switch (parserState) {
    case WAIT_HEADER_1:
      if (b == PACKET_HEADER_1)
        parserState = WAIT_HEADER_2;
      break;

    case WAIT_HEADER_2:
      if (b == PACKET_HEADER_2) {
        parserState = READ_VERSION;
      } else {
        parserState = (b == PACKET_HEADER_1) ? WAIT_HEADER_2 : WAIT_HEADER_1;
      }
      break;

    case READ_VERSION:
      frameChecksum = b;
      if (b == PACKET_VERSION)
        parserState = READ_SEQUENCE;
      else
        reset_parser();
      break;

    case READ_SEQUENCE:
      frameSequence = b;
      frameChecksum ^= b;
      parserState = READ_LENGTH;
      break;

    case READ_LENGTH:
      frameLength = b;
      frameChecksum ^= b;
      if (frameLength == SLAVE_PAYLOAD_SIZE) {
        payloadIndex = 0;
        parserState = READ_PAYLOAD;
      } else {
        badLengthPackets++;
        reset_parser();
      }
      break;

    case READ_PAYLOAD:
      payload[payloadIndex++] = b;
      frameChecksum ^= b;
      if (payloadIndex >= frameLength)
        parserState = READ_CHECKSUM;
      break;

    case READ_CHECKSUM:
      if (b == frameChecksum) {
        decode_payload();
      } else {
        badChecksumPackets++;
      }
      reset_parser();
      break;
  }
}

void process_uart()
{
  while (Serial2.available() > 0)
    process_uart_byte((uint8_t)Serial2.read());
}


//***********************************************************************
// setup()
//***********************************************************************
void setup()
{
  Serial.begin(115200);
  Serial2.begin(SLAVE_UART_BAUD, SERIAL_8N1, SLAVE_UART_RX_PIN, SLAVE_UART_TX_PIN);

  Serial.println("Slave UART ready on RX GPIO18");
  Serial.println("Waiting for framed servo packets from Master...");

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  coxa4_servo.attach(COXA4_SERVO,   610, 2400);
  femur4_servo.attach(FEMUR4_SERVO, 610, 2400);
  tibia4_servo.attach(TIBIA4_SERVO, 610, 2400);
  coxa5_servo.attach(COXA5_SERVO,   610, 2400);
  femur5_servo.attach(FEMUR5_SERVO, 610, 2400);
  tibia5_servo.attach(TIBIA5_SERVO, 610, 2400);
  coxa6_servo.attach(COXA6_SERVO,   610, 2400);
  femur6_servo.attach(FEMUR6_SERVO, 610, 2400);
  tibia6_servo.attach(TIBIA6_SERVO, 610, 2400);

  center_servos();
  lastPacketTime = millis();
}


//***********************************************************************
// apply_packet()
// Writes the latest validated packet to the servos.
//***********************************************************************
void apply_packet()
{
  newPacket = false;
  int batchCount = 0;

  for (int i = 0; i < 9; i++) {
    if ((activeMask & (uint16_t)(1 << i)) == 0)
      continue;

    write_remote_servo_by_index(i, packet_angle_by_index(i));
    batchCount++;

    if (batchCount >= MAX_SERVO_WRITES_PER_BATCH) {
      delay(SERVO_BATCH_DELAY_MS);
      batchCount = 0;
    }
  }
}


//***********************************************************************
// Main Loop
//***********************************************************************
void loop()
{
  process_uart();

  if (newPacket)
    apply_packet();

  if ((millis() - lastPacketTime) > PACKET_TIMEOUT_MS &&
      (millis() - lastTimeoutWarningTime) > PACKET_TIMEOUT_MS) {
    Serial.println("WARNING: No valid UART packet from Master for 500ms");
    lastTimeoutWarningTime = millis();
  }
}
