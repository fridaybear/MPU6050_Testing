#include <Arduino.h>
#include <MPU6050.h>
#include <Wire.h>

MPU6050 imu;

const int INT_PIN = 19;

long ax_offset, ay_offset, az_offset, gx_offset, gy_offset, gz_offset;

volatile bool imuInterrupt = false;

void IRAM_ATTR imu_ISR() {
    imuInterrupt = true;
}

void callibrateAcc(int sample = 2000){
    long gx_sum=0, gy_sum=0, gz_sum=0;
    long ax_sum=0, ay_sum=0, az_sum=0;

    Serial.println("MPU6050 callibrating keep still");

    for (int i=0; i < sample; i++){
        int16_t gx,gy,gz,ax,ay,az;

        imu.getRotation(&gx,&gy,&gz);
        imu.getAcceleration(&ax,&ay,&az);

        gx_sum += gx; gy_sum += gy; gz_sum += gz;
        ax_sum += ax; ay_sum += ay; az_sum += az;

        delay(3);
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
    Serial.begin(115200);
    Wire.begin(5,17);
    imu.initialize();

    if (imu.testConnection()){
        Serial.println("MPU6050 connected");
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

    Serial.print("accel: ");
    Serial.print(ax_dps); Serial.print(", ");
    Serial.print(ay_dps); Serial.print(", ");
    Serial.print(az_dps); Serial.print(", ");
    Serial.println();

    Serial.print("gyro: ");
    Serial.print(gx_dps); Serial.print(", ");
    Serial.print(gy_dps); Serial.print(", ");
    Serial.print(gz_dps); Serial.print(", ");
    Serial.println(); Serial.println();

    delay(500);

}

