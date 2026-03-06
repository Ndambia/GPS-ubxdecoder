#include <SoftwareSerial.h>

SoftwareSerial gpsSerial(10, 11);

enum UBXState { SYNC1, SYNC2, CLASS, ID, LEN1, LEN2, PAYLOAD, CK_A, CK_B };
UBXState ubxState = SYNC1;
uint8_t ubxClass, ubxID;
uint16_t ubxPayloadLen, ubxPayloadCnt;
uint8_t ubxCK_A, ubxCK_B;
uint8_t ubxPayload[256];

void setup() {
  Serial.begin(115200);
  gpsSerial.begin(9600);
  
  Serial.println("=== NEO-6M UBX Decoder ===\n");
}

void loop() {
  while (gpsSerial.available()) {
    parseUBX(gpsSerial.read());
  }
}

void parseUBX(uint8_t data) {
  switch(ubxState) {
    case SYNC1: if (data == 0xB5) ubxState = SYNC2; break;
    case SYNC2: ubxState = (data == 0x62) ? CLASS : SYNC1; break;
    case CLASS: ubxClass = data; ubxCK_A = data; ubxCK_B = data; ubxState = ID; break;
    case ID: ubxID = data; ubxCK_A += data; ubxCK_B += ubxCK_A; ubxState = LEN1; break;
    case LEN1: ubxPayloadLen = data; ubxCK_A += data; ubxCK_B += ubxCK_A; ubxState = LEN2; break;
    case LEN2:
      ubxPayloadLen |= (data << 8);
      ubxCK_A += data; ubxCK_B += ubxCK_A;
      ubxPayloadCnt = 0;
      ubxState = (ubxPayloadLen == 0) ? CK_A : (ubxPayloadLen > 256) ? SYNC1 : PAYLOAD;
      break;
    case PAYLOAD:
      ubxPayload[ubxPayloadCnt++] = data;
      ubxCK_A += data; ubxCK_B += ubxCK_A;
      if (ubxPayloadCnt >= ubxPayloadLen) ubxState = CK_A;
      break;
    case CK_A: ubxState = (data == ubxCK_A) ? CK_B : SYNC1; break;
    case CK_B:
      if (data == ubxCK_B) decodeUBXMessage();
      ubxState = SYNC1;
      break;
  }
}

void decodeUBXMessage() {
  // NAV-POSLLH: Position Lat/Lon/Height
  // Payload structure (28 bytes):
  // 0-3:   iTOW (GPS time of week)
  // 4-7:   lon (longitude in deg * 1e-7)
  // 8-11:  lat (latitude in deg * 1e-7)
  // 12-15: height (height above ellipsoid in mm)
  // 16-19: hMSL (height above mean sea level in mm)
  // 20-23: hAcc (horizontal accuracy in mm)
  // 24-27: vAcc (vertical accuracy in mm)
  
  if (ubxClass == 0x01 && ubxID == 0x02 && ubxPayloadLen == 28) {
    
    int32_t lon = getInt32(4);      // Changed from 8 to 4
    int32_t lat = getInt32(8);      // Changed from 12 to 8
    int32_t height = getInt32(12);  // Changed from 16 to 12
    int32_t hMSL = getInt32(16);    // Changed from 20 to 16
    
    Serial.println("--- NAV-POSLLH ---");
    Serial.print("Latitude:  "); Serial.println(lat / 10000000.0, 7);
    Serial.print("Longitude: "); Serial.println(lon / 10000000.0, 7);
    Serial.print("Height (ellipsoid): "); Serial.print(height / 1000.0, 1); Serial.println(" m");
    Serial.print("Height (MSL):       "); Serial.print(hMSL / 1000.0, 1); Serial.println(" m");
    Serial.println();
  }
  
  // NAV-SOL: Navigation Solution
    //Decode byte
  else if (ubxClass == 0x01 && ubxID == 0x06 && ubxPayloadLen == 52) {
    uint8_t gpsFix = ubxPayload[10];
    uint8_t numSV = ubxPayload[47];
    
    Serial.println("--- NAV-SOL ---");
    Serial.print("GPS Fix: ");
    switch(gpsFix) {
      case 0x00: Serial.println("No Fix"); break;
      case 0x02: Serial.println("2D Fix"); break;
      case 0x03: Serial.println("3D Fix"); break;
      default: Serial.print("Type "); Serial.println(gpsFix);
    }
    Serial.print("Satellites: "); Serial.println(numSV);
    Serial.println();
  }
}

int32_t getInt32(int offset) {
  return ((int32_t)ubxPayload[offset]) |
         ((int32_t)ubxPayload[offset+1] << 8) |
         ((int32_t)ubxPayload[offset+2] << 16) |
         ((int32_t)ubxPayload[offset+3] << 24);
}
