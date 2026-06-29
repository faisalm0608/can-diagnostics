/*
 * CAN-Bus Based Vehicle Diagnostic System
 * Controller Node simulating OBD-II CAN diagnostics
 * 
 * Dependencies: mcp_can library (by coryjfowler)
 * Hardware: Arduino Uno + MCP2515 CAN Shield / Module
 */

#include <SPI.h>
#include <mcp_can.h>

// Pin Definitions
#define CAN_CS_PIN 10
#define TEMP_SENSOR_PIN A0
#define RPM_INPUT_PIN 2

MCP_CAN CAN(CAN_CS_PIN); // Set CS pin

// Simulated Vehicle Data
unsigned char engineTemp = 92;     // in Celsius (OBD-II PID 0x05)
unsigned int engineRPM = 2500;     // (OBD-II PID 0x0C)
unsigned char vehicleSpeed = 80;   // in km/h (OBD-II PID 0x0D)

void setup() {
  Serial.begin(115200);

  // Initialize MCP2515 at 500kbps (standard OBD-II rate) with 16MHz crystal
  while (CAN.begin(MCP_ANY, CAN_500KBPS, MCP_16MHZ) != CAN_OK) {
    Serial.println("Error Initializing MCP2515... Retrying");
    delay(1000);
  }
  Serial.println("MCP2515 Initialized Successfully!");
  
  CAN.setMode(MCP_NORMAL); // Set operation mode to normal
  
  pinMode(RPM_INPUT_PIN, INPUT_PULLUP);
  // Optional: attachInterrupt(digitalPinToInterrupt(RPM_INPUT_PIN), rpmISR, RISING);
}

void loop() {
  // 1. Read local sensors to update diagnostics variables
  readSensors();

  // 2. Check for incoming OBD-II Request (CAN ID 0x7DF)
  if (CAN_MSGAVAIL == CAN.checkReceive()) {
    long unsigned int rxId;
    unsigned char len = 0;
    unsigned char rxBuf[8];
    
    CAN.readMsgBuf(&rxId, &len, rxBuf);
    
    // Check if it's a standard OBD-II Request
    if (rxId == 0x7DF && rxBuf[1] == 0x01) {
      unsigned char pid = rxBuf[2];
      respondToOBDRequest(pid);
    }
  }
  
  // 3. Broadcast real-time telemetry frame over CAN periodically (every 500ms)
  static unsigned long lastBroadcast = 0;
  if (millis() - lastBroadcast > 500) {
    broadcastTelemetry();
    lastBroadcast = millis();
  }
}

// Read local sensors
void readSensors() {
  // Convert analog reading to approximate temperature (Celsius)
  int val = analogRead(TEMP_SENSOR_PIN);
  float mv = (val / 1024.0) * 5000;
  engineTemp = (mv / 10.0); // LM35 sensor scale: 10mV per degree C
  if (engineTemp < 0 || engineTemp > 150) engineTemp = 90; // Default fallback
  
  // Simulate speed/RPM changes for demonstration
  static bool accelerating = true;
  if (accelerating) {
    vehicleSpeed += 1;
    engineRPM += 30;
    if (vehicleSpeed >= 120) accelerating = false;
  } else {
    vehicleSpeed -= 1;
    engineRPM -= 30;
    if (vehicleSpeed <= 40) accelerating = true;
  }
}

// Respond to OBD-II Request (CAN ID 0x7E8 is the ECU response)
void respondToOBDRequest(unsigned char pid) {
  unsigned char txBuf[8] = {0x00, 0x41, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  
  switch(pid) {
    case 0x05: // Engine Coolant Temperature
      txBuf[0] = 3;            // Remaining data length (3 bytes)
      txBuf[2] = pid;
      txBuf[3] = engineTemp + 40; // OBD-II formula: Temp = A - 40
      break;
      
    case 0x0C: // Engine RPM
      txBuf[0] = 4;            // Remaining data length (4 bytes)
      txBuf[2] = pid;
      txBuf[3] = (engineRPM * 4) >> 8; // OBD-II formula: RPM = ((A*256)+B)/4
      txBuf[4] = (engineRPM * 4) & 0xFF;
      break;
      
    case 0x0D: // Vehicle Speed
      txBuf[0] = 3;
      txBuf[2] = pid;
      txBuf[3] = vehicleSpeed; // OBD-II formula: Speed = A (km/h)
      break;
      
    default:
      return; // Unsupported PID
  }
  
  // Send Response Frame over CAN
  byte sndStat = CAN.sendMsgBuf(0x7E8, 0, 8, txBuf);
  if (sndStat == CAN_OK) {
    Serial.print("Sent OBD Response for PID: 0x");
    Serial.println(pid, HEX);
  } else {
    Serial.println("Error Sending OBD Response Frame");
  }
}

// Broadcast general vehicle telemetry on CAN ID 0x100
void broadcastTelemetry() {
  unsigned char txBuf[8];
  
  txBuf[0] = vehicleSpeed;
  txBuf[1] = (engineRPM >> 8) & 0xFF;
  txBuf[2] = engineRPM & 0xFF;
  txBuf[3] = engineTemp;
  txBuf[4] = 0x00; // Fuel level / other metrics placeholder
  txBuf[5] = 0x00;
  txBuf[6] = 0x00;
  txBuf[7] = 0x00;
  
  byte sndStat = CAN.sendMsgBuf(0x100, 0, 8, txBuf);
  if (sndStat == CAN_OK) {
    Serial.println("Broadcasted Telemetry Frame on CAN ID 0x100");
  } else {
    Serial.println("Error Broadcasting Telemetry Frame");
  }
}
