#include <Arduino.h>
#include <MPU6050.h>
#include <Wire.h>

MPU6050 imu;

const int INT_PIN = 19;
const int LED1 = 13;
const int LED2 = 12;
const int LED3 = 14;

const int LEDS[] = {LED1,LED2,LED3};

float pitch = 0.0f, roll = 0.0f;

unsigned long previousMillis = 0;

unsigned long lastTime = 0;
long ax_offset, ay_offset, az_offset, gx_offset, gy_offset, gz_offset;

volatile bool imuInterrupt = false;

void IRAM_ATTR imu_ISR() {
    imuInterrupt = true;
}

void updateOrientation(float ax, float ay, float az, float gx, float gy){
    unsigned long currentMillis = millis();
    float dt = (currentMillis - lastTime) / 1e6f;
    if (dt <= 0 || dt > 0.1) dt = 0.01;
    lastTime = currentMillis;

    float accelPitch = atan2f(ay, sqrtf(ax*ax + az*az)) * 180.0 / PI;
    float accelRoll = atan2f(-ax, az) * 180 / PI;

    float gyroPitchDelta = gx * dt;
    float gyroRollDelta = gy * dt;

    const float alpha = 0.9f;
    pitch = alpha * (pitch + gyroPitchDelta) + (1.0f - alpha) * accelPitch;
    roll = alpha * (roll + gyroRollDelta) + (1.0f - alpha) * accelRoll;
}

void callibrateAcc(int sample = 5000){
    long gx_sum=0, gy_sum=0, gz_sum=0;
    long ax_sum=0, ay_sum=0, az_sum=0;

    Serial.println("MPU6050 callibrating keep still");

    for (int i=0; i < sample; i++){
        int16_t gx,gy,gz,ax,ay,az;

        imu.getRotation(&gx,&gy,&gz);
        imu.getAcceleration(&ax,&ay,&az);

        gx_sum += gx; gy_sum += gy; gz_sum += gz;
        ax_sum += ax; ay_sum += ay; az_sum += az;

        delay(1);
    }

    ax_offset = ax_sum / sample;
    ay_offset = ay_sum / sample;
    az_offset = (az_sum / sample) - 16384;

    gx_offset = gx_sum / sample;
    gy_offset = gy_sum / sample;
    gz_offset = gz_sum / sample;

    Serial.println("MPU6050 finished callibrating");
}

void setup() {
    lastTime = millis();

    Serial.begin(115200);
    Wire.begin(5,17);
    imu.initialize();

    for (int i=0; i < sizeof(LEDS) / sizeof(LEDS[0]);i++){
        pinMode(LEDS[i],OUTPUT);
    }

    if (imu.testConnection()){
        Serial.println("MPU6050 connected");
        Serial.println();
    } else {
        Serial.println("connection failed");
    }

    pinMode(INT_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(INT_PIN), imu_ISR, RISING);

    callibrateAcc();
}

void loop() {

    if (imuInterrupt) {
        imuInterrupt = false;
        Serial.println("interrupted.");
    }

    int16_t ax, ay, az;
    int16_t gx, gy, gz;

    imu.getAcceleration(&ax, &ay, &az);
    imu.getRotation(&gx,&gy,&gz);

    ax -= ax_offset; ay -= ay_offset; az -= az_offset;
    gx -= gx_offset; gy -= gy_offset; gz -= gz_offset;

    float ax_dps = ax / 16384.0;
    float ay_dps = ay / 16384.0;
    float az_dps = az / 16384.0;

    float gx_dps = gx / 131.0;
    float gy_dps = gy / 131.0;
    float gz_dps = gz / 131.0;

    updateOrientation(ax_dps, ay_dps, az_dps, gx_dps, gy_dps);
    Serial.printf("pitch: %7.2f roll: %7.2f relative yaw: %7.2f\r", pitch, roll, gz_dps); 

/*     Serial.print("accel: ");
    Serial.print(ax_dps); Serial.print(", ");
    Serial.print(ay_dps); Serial.print(", ");
    Serial.print(az_dps); Serial.print(", ");
    Serial.println();

    Serial.print("gyro: ");
    Serial.print(gx_dps); Serial.print(", ");
    Serial.print(gy_dps); Serial.print(", ");
    Serial.print(gz_dps); Serial.print(", ");
    Serial.println(); Serial.println(); */

    delay(10);

}

