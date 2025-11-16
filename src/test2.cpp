#include <Arduino.h>
#include <MPU6050.h>
#include <Wire.h>

MPU6050 imu;

const int INT_PIN = 19;
const int LED1 = 13;
const int LED2 = 12;
const int LED3 = 14;

const uint8_t LEDS[] = {LED1,LED2,LED3};

int ledNo = sizeof(LEDS) / sizeof(LEDS[0]);

const int R_PIN = 25;
const int G_PIN = 33;

const int RECAL_BTN = 27;
int RECAL_COUNT = 0;

bool callibrating = false;


int action = 1;
int newAction = 0;
int previousAction = 0;
int timeGiven = 2000; // how many seconds user is given per action

bool actionComplete = false;

float pitch = 0.0f, roll = 0.0f;

uint32_t previousMillis = 0;
uint32_t previousMillis_UserClock = 0;
uint32_t lastTime = 0;

int32_t ax_offset, ay_offset, az_offset, gx_offset, gy_offset, gz_offset;

uint32_t currentMillis_UserClock = 0;

volatile bool imuInterrupt = false;

void winStatusCheck() {

        if (currentMillis_UserClock - previousMillis >= timeGiven){
            previousMillis = currentMillis_UserClock;
            do {
                newAction = 1 + (rand() % 3);
            } while (newAction == previousAction);
            action = newAction;
            previousAction = action;

            if (!actionComplete){
                digitalWrite(R_PIN,HIGH);
                digitalWrite(G_PIN,LOW);
            } else if(actionComplete){
                digitalWrite(R_PIN,LOW);
                digitalWrite(G_PIN,HIGH);
            }

        }
}

void IRAM_ATTR imu_ISR() {
    imuInterrupt = true;
}

void updateOrientation(float ax, float ay, float az, float gx, float gy){
    uint32_t currentMillis = millis();
    float dt = (currentMillis - lastTime) / 1000.0f;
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

void resetPins() {
    for (int i=0; i < ledNo;i++){
        digitalWrite(LEDS[i],LOW);
    }
}

void callibrateAcc(int sample = 5000){
    callibrating = true;

    resetPins();

    long gx_sum=0, gy_sum=0, gz_sum=0;
    long ax_sum=0, ay_sum=0, az_sum=0;

    Serial.printf("MPU6050 callibrating keep still %14.1f", RECAL_COUNT);
    RECAL_COUNT++;

    for (int i=0; i < sample; i++){

        if (i >= sample - 200) {
            digitalWrite(LED3,HIGH);
        } else if (i >= (sample / 3) * 2){
            digitalWrite(LED2,HIGH);
        } else if(i >= sample / 3) {
            digitalWrite(LED1,HIGH);
        }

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

    Serial.println("    MPU6050 finished callibrating");

    callibrating = false;

    resetPins();
}

void setup() {

    lastTime = millis();

    Serial.begin(115200);
    Wire.begin(5,17);
    imu.initialize();
    pinMode(G_PIN,OUTPUT);
    pinMode(R_PIN,OUTPUT);

    pinMode(RECAL_BTN, INPUT_PULLUP);

    for (int i=0; i < ledNo;i++){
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

    if (digitalRead(RECAL_BTN) == LOW){
        callibrateAcc();
    }

    currentMillis_UserClock = millis();

    if (action == 1 && callibrating == false){
        resetPins();
        digitalWrite(LED1,HIGH);
        winStatusCheck();
    } else if (action == 2 && callibrating == false){
        resetPins();    
        digitalWrite(LED2,HIGH);
        winStatusCheck();
    } else if (action == 3 && callibrating == false) {
        resetPins();
        digitalWrite(LED3,HIGH);
        winStatusCheck();
    } else {
        Serial.print("there was an issue with random number generation");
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

    delay(10);

}

