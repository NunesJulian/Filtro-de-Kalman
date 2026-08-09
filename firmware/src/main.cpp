#include <Arduino.h>
#include <Wire.h>

const int MPU_ADDR = 0x68;

void setup() {

    Serial.begin(115200);
    Wire.begin();

    // Acorda o MPU6050
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B);
    Wire.write(0);
    Wire.endTransmission();

    delay(500);
}

void loop() {

    // Inicia leitura a partir do registrador 0x3B
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);

    Wire.requestFrom(MPU_ADDR, 14, true);

    // Acelerômetro
    int16_t accX = Wire.read() << 8 | Wire.read();
    int16_t accY = Wire.read() << 8 | Wire.read();
    int16_t accZ = Wire.read() << 8 | Wire.read();

    // Temperatura - ignorada
    Wire.read();
    Wire.read();

    // Giroscópio
    int16_t gyroX = Wire.read() << 8 | Wire.read();

    // Gyro Y - ignorado
    Wire.read();
    Wire.read();

    // Gyro Z - ignorado
    Wire.read();
    Wire.read();

    // Converte valores brutos
    float ay = accY / 16384.0;
    float az = accZ / 16384.0;

    float gx = gyroX / 131.0;

    // Formato enviado para Python:
    //
    // tempo_ms, ay, az, gx

    Serial.print(millis());
    Serial.print(",");

    Serial.print(ay, 6);
    Serial.print(",");

    Serial.print(az, 6);
    Serial.print(",");

    Serial.println(gx, 6);

    // 100 Hz = mesmo DT da Parte B
    delay(10);
}