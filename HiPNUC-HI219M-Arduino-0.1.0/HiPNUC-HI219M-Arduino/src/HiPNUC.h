#ifndef HIPNUC_H
#define HIPNUC_H

#include <Arduino.h>

class HiPNUC {
private:
    Stream* port = nullptr;

    uint8_t header[6] = {};
    uint8_t buffer[256] = {};

    uint16_t headerPos = 0;
    uint16_t dataPos = 0;
    uint16_t packetLength = 0;

    float yaw = 0;
    float pitch = 0;
    float roll = 0;

    float yawOffset = 0;
    float pitchOffset = 0;
    float rollOffset = 0;

    int16_t accel[3] = {};
    int16_t gyro[3] = {};
    int16_t mag[3] = {};

    bool received = false;

    uint32_t lastPacket = 0;
    uint32_t crcErrors = 0;
    uint32_t packetCount = 0;

    uint32_t rateTimer = 0;
    uint32_t rateCounter = 0;
    float updateRate = 0;

    // Преобразование двух байтов в int16_t
    static int16_t readInt16(const uint8_t* p) {
        return (int16_t)(
            (uint16_t)p[0] |
            ((uint16_t)p[1] << 8)
        );
    }

    // Приведение угла к диапазону -180...180
    static float normalize(float angle) {
        while (angle > 180.0f)
            angle -= 360.0f;

        while (angle < -180.0f)
            angle += 360.0f;

        return angle;
    }

    // CRC16
    static uint16_t crc16(
        uint16_t crc,
        const uint8_t* data,
        uint16_t length
    ) {
        for (uint16_t i = 0; i < length; i++) {
            crc ^= (uint16_t)data[i] << 8;

            for (uint8_t j = 0; j < 8; j++) {
                if (crc & 0x8000)
                    crc = (crc << 1) ^ 0x1021;
                else
                    crc <<= 1;
            }
        }

        return crc;
    }

    // Обработка корректного пакета
    void parsePacket() {
        if (packetLength < 30)
            return;

        if (buffer[2] == 0xA0) {
            for (int i = 0; i < 3; i++)
                accel[i] = readInt16(&buffer[3 + i * 2]);
        }

        if (buffer[9] == 0xB0) {
            for (int i = 0; i < 3; i++)
                gyro[i] = readInt16(&buffer[10 + i * 2]);
        }

        if (buffer[16] == 0xC0) {
            for (int i = 0; i < 3; i++)
                mag[i] = readInt16(&buffer[17 + i * 2]);
        }

        if (buffer[23] == 0xD0) {
            pitch = readInt16(&buffer[24]) / 100.0f;
            roll  = readInt16(&buffer[26]) / 100.0f;
            yaw   = readInt16(&buffer[28]) / 10.0f;

            received = true;
            lastPacket = millis();

            packetCount++;
            rateCounter++;
        }
    }

    // Приём одного байта
    void decode(uint8_t c) {

        if (headerPos == 0) {
            if (c == 0x5A)
                header[headerPos++] = c;

            return;
        }

        if (headerPos == 1) {
            if (c == 0xA5) {
                header[headerPos++] = c;
            } else {
                headerPos = (c == 0x5A) ? 1 : 0;
            }

            return;
        }

        // Приём заголовка
        if (headerPos < 6) {
            header[headerPos++] = c;

            if (headerPos == 4) {
                packetLength =
                    (uint16_t)header[2] |
                    ((uint16_t)header[3] << 8);

                if (packetLength == 0 ||
                    packetLength > sizeof(buffer)) {

                    headerPos = 0;
                    dataPos = 0;
                }
            }

            if (headerPos == 6)
                dataPos = 0;

            return;
        }

        // Приём полезных данных
        buffer[dataPos++] = c;

        if (dataPos >= packetLength) {

            uint16_t expectedCRC =
                (uint16_t)header[4] |
                ((uint16_t)header[5] << 8);

            uint16_t calculatedCRC =
                crc16(0, header, 4);

            calculatedCRC =
                crc16(calculatedCRC, buffer, packetLength);

            if (calculatedCRC == expectedCRC)
                parsePacket();
            else
                crcErrors++;

            headerPos = 0;
            dataPos = 0;
        }
    }

public:

    // Инициализация аппаратного UART
    void begin(HardwareSerial& serial,
               uint32_t baud = 115200) {
        serial.begin(baud);
        attach(serial);
    }

    // Подключение уже настроенного UART
    void attach(Stream& serial) {
        *this = HiPNUC();
        port = &serial;
        rateTimer = millis();
    }

    // Обновление данных
    void update() {
        if (port == nullptr)
            return;

        while (port->available()) {
            decode((uint8_t)port->read());
        }

        uint32_t now = millis();
        uint32_t elapsed = now - rateTimer;

        if (elapsed >= 1000) {
            updateRate =
                rateCounter * 1000.0f / elapsed;

            rateCounter = 0;
            rateTimer = now;
        }
    }

    // Углы
    float getYaw() {
        return normalize(yaw - yawOffset);
    }

    float getPitch() {
        return normalize(pitch - pitchOffset);
    }

    float getRoll() {
        return normalize(roll - rollOffset);
    }

    // Углы без программного обнуления
    float getRawYaw()   { return yaw; }
    float getRawPitch() { return pitch; }
    float getRawRoll()  { return roll; }

    // Акселерометр
    int16_t getAccelX() { return accel[0]; }
    int16_t getAccelY() { return accel[1]; }
    int16_t getAccelZ() { return accel[2]; }

    // Гироскоп
    int16_t getGyroX() { return gyro[0]; }
    int16_t getGyroY() { return gyro[1]; }
    int16_t getGyroZ() { return gyro[2]; }

    // Магнитометр
    int16_t getMagX() { return mag[0]; }
    int16_t getMagY() { return mag[1]; }
    int16_t getMagZ() { return mag[2]; }

    // Проверка соединения
    bool isConnected(uint32_t timeout = 500) {
        return received &&
               (millis() - lastPacket < timeout);
    }

    // Обнуление курса
    void zeroYaw() {
        if (isConnected())
            yawOffset = yaw;
    }

    // Обнуление всех углов
    void zeroOrientation() {
        if (isConnected()) {
            yawOffset = yaw;
            pitchOffset = pitch;
            rollOffset = roll;
        }
    }

    // Сброс программного нуля
    void resetZero() {
        yawOffset = 0;
        pitchOffset = 0;
        rollOffset = 0;
    }

    // Диагностика
    float getUpdateRate() {
        return isConnected() ? updateRate : 0;
    }

    uint32_t getCRCErrorCount() {
        return crcErrors;
    }

    uint32_t getPacketCount() {
        return packetCount;
    }
};

#endif
