#include <HiPNUC.h>

HiPNUC imu;
constexpr uint32_t printIntervalMs = 250;
uint32_t lastPrint = 0;

void setup() {
    Serial.begin(115200);
    imu.begin(Serial2, 115200);  // Arduino Mega 2560: RX2 is pin D17.
}

void loop() {
    imu.update();

    const uint32_t now = millis();
    if (now - lastPrint < printIntervalMs) {
        return;
    }
    lastPrint = now;

    if (!imu.isConnected()) {
        Serial.print(F("Waiting for IMU | CRC errors="));
        Serial.println(imu.getCRCErrorCount());
        return;
    }

    Serial.print(F("Yaw="));
    Serial.print(imu.getYaw(), 2);
    Serial.print(F(" Pitch="));
    Serial.print(imu.getPitch(), 2);
    Serial.print(F(" Roll="));
    Serial.print(imu.getRoll(), 2);
    Serial.print(F(" deg"));

    Serial.print(F(" | Acc raw="));
    Serial.print(imu.getAccelX());
    Serial.print(',');
    Serial.print(imu.getAccelY());
    Serial.print(',');
    Serial.print(imu.getAccelZ());

    Serial.print(F(" | Gyro raw="));
    Serial.print(imu.getGyroX());
    Serial.print(',');
    Serial.print(imu.getGyroY());
    Serial.print(',');
    Serial.print(imu.getGyroZ());

    Serial.print(F(" | Mag raw="));
    Serial.print(imu.getMagX());
    Serial.print(',');
    Serial.print(imu.getMagY());
    Serial.print(',');
    Serial.print(imu.getMagZ());

    Serial.print(F(" | Hz="));
    Serial.print(imu.getUpdateRate(), 1);
    Serial.print(F(" | CRC errors="));
    Serial.println(imu.getCRCErrorCount());
}
