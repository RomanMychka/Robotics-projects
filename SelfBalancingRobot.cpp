#include <Arduino.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

// ======= Конфіг =======
const int MPU_addr = 0x68;
#define SDA_PIN 21
#define SCL_PIN 22

// піни для моторів
#define leftMotorPWM 18
#define rightMotorPWM 19
#define leftMotorDir 26
#define rightMotorDir 28

// піни для джойстика
#define JoysticX 34
#define JoysticY 35

constexpr float ACC_SCALE = 16384.0f; // LSB/g
constexpr float GYR_SCALE = 131.0f;   // LSB/(deg/s)

// ======= Глобальні дані / буфери =======
struct MPUData {
    float AcX, AcY, AcZ;   // g
    float GyX, GyY, GyZ;   // deg/s
    float Temp;            // C
};

// ===== визначення типів команд для керування =====
enum Direction { // тип даних для напрямку
    forward,
    backward,
    left,
    right,
    stop
};

struct comandData {
    Direction moweDirection = stop; // forward, backward, stop
    Direction turnDirection = stop; // left, right, stop
    int speed = 0;          // основна швидкість
    int turnFactor = 0;     // -100 (повний лівий), +100 (повний правий)
};


// створення черг
QueueHandle_t MPU_data = NULL;
QueueHandle_t Angle_data = NULL;
QueueHandle_t PID_data = NULL;
//QueueHandle_t Input_data = NULL;
QueueHandle_t CommandQueue = NULL;

// створення тасків
TaskHandle_t ReadMPU_Task = NULL;
TaskHandle_t Angle_Task = NULL;
TaskHandle_t PID_Task = NULL;
TaskHandle_t Motor_Task = NULL;

SemaphoreHandle_t i2cMutex = NULL;

// bias після калібрування (deg/s)
float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;

// ======= Прототипи =======
void calibrateGyro(float* biasX, float* biasY, float* biasZ, int samples = 1000);
void MPUsetup();
void ReadMPU_task(void* pvParameters);
void Angle_task(void* pvParameters);
void PID_task(void* pvParameters);
void MotorControl_task(void* pvParameters);

// ======= setup =======
void setup() {
    Serial.begin(115200);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000); // 400kHz I2C (ok для MPU6050)

    MPUsetup();

    // створюємо mutex для безпечного доступу до I2C
    i2cMutex = xSemaphoreCreateMutex();
    if (i2cMutex == NULL) {
        Serial.println("Помилка створення i2cMutex");
        while (1) vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // нехай сенсор трохи прогріється
    delay(200);

    // Калібрування гіроскопа (робити до старту тасків)
    Serial.println("Калібруємо гіроскоп — тримай плату нерухомо...");
    calibrateGyro(&gyroBiasX, &gyroBiasY, &gyroBiasZ, 800);
    Serial.print("gyroBiasX="); Serial.println(gyroBiasX, 6);
    Serial.print("gyroBiasY="); Serial.println(gyroBiasY, 6);
    Serial.print("gyroBiasZ="); Serial.println(gyroBiasZ, 6);

    // черги: MPU buffer (4), Angle last (1), PID last (1), Input (4)
    MPU_data = xQueueCreate(4, sizeof(MPUData));
    Angle_data = xQueueCreate(1, sizeof(float));
    PID_data = xQueueCreate(1, sizeof(float));
    //Input_data = xQueueCreate(4, sizeof(float));

    // створюємо таски — даємо більший стек, бо Serial + Wire
    xTaskCreate(ReadMPU_task,      "ReadMPU",   4096, NULL, 1, &ReadMPU_Task);
    xTaskCreate(Angle_task,        "Angle",     4096, NULL, 2, &Angle_Task);
    xTaskCreate(PID_task,          "PID",       4096, NULL, 2, &PID_Task);
    xTaskCreate(MotorControl_task, "Motor",     4096, NULL, 2, &Motor_Task);
}

void loop() {
    // FreeRTOS керує тасками — нічого тут не робимо
}

// ======= MPU init (з WHO_AM_I check) =======
void MPUsetup() {
    // Виводимо MPU6050 з режиму сну і використовуємо PLL X як джерело такту
    Wire.beginTransmission(MPU_addr);
    Wire.write(0x6B);        // регістр PWR_MGMT_1 (0x68) для пробудження датчика
    Wire.write(0x01);        // 0x01 -> використовуємо PLL X, встановлюємо значення 1 (0x01) для пробудження датчика
    Wire.endTransmission(true);
    delay(10); // коротка пауза щоб стабілізувалося живлення/PLL

 
    Wire.beginTransmission(MPU_addr);
    Wire.write(0x19);        // регістр SMPLRT_DIV (0x19) для налаштування частоти дискретизації
    Wire.write(9);           // встановлюємо значення 9 -> (1kHz)/(9+1) = 100 Hz
    Wire.endTransmission(true);

    // Налаштування DLPF (CONFIG)
    // DLPF_CFG = 3 — зменшує високочастотні шуми, дає стабільніші покази для балансуючого робота
    Wire.beginTransmission(MPU_addr);
    Wire.write(0x1A);        // регістр CONFIG (0x1A) для налаштування фільтрації низьких частот
    Wire.write(0x03);        // встановлюємо значення 0x03 (DLPF_CFG = 3) для зменшення високочастотних шумів
    Wire.endTransmission(true);

    // Перевірка WHO_AM_I (для налагодження)
    Wire.beginTransmission(MPU_addr);
    Wire.write(0x75); // регістр WHO_AM_I (0x75) для перевірки чи пристрій є MPU6050
    Wire.endTransmission(false);

    if (Wire.requestFrom(MPU_addr, (uint8_t)1, (uint8_t)true) == 1) {
        uint8_t who = Wire.read();
        Serial.print("WHO_AM_I: 0x"); Serial.println(who, HEX);
        if (who != 0x68) Serial.println("Warning: unexpected WHO_AM_I");
    } else {
        Serial.println("WHO_AM_I read failed");
    }
}


// ======= Калібрування гіроскопа (безпечний варіант) =======
void calibrateGyro(float* biasX, float* biasY, float* biasZ, int samples = 1000) {
    long sumX = 0, sumY = 0, sumZ = 0; // суми для калібрування

    if (i2cMutex) xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(200)); {

        for (int i = 0; i < samples; ++i) {
            Wire.beginTransmission(MPU_addr);
            Wire.write(0x43); // GYRO_XOUT_H
            Wire.endTransmission(false);
            int got = Wire.requestFrom(MPU_addr, (uint8_t)6, (uint8_t)true);
            if (got < 6) {
                // якщо не всі байти прийшли — зробимо ре-трай, не ламаємо суму
                --i;
                vTaskDelay(pdMS_TO_TICKS(2));
                continue;
            }

            // збираємо старший і молодший байти в 16-bit signed
            uint8_t hi = Wire.read();
            uint8_t lo = Wire.read();
            int16_t gx = (int16_t)((hi << 8) | lo);

            hi = Wire.read();
            lo = Wire.read();
            int16_t gy = (int16_t)((hi << 8) | lo);

            hi = Wire.read();
            lo = Wire.read();
            int16_t gz = (int16_t)((hi << 8) | lo);

            sumX += gx; sumY += gy; sumZ += gz;
            vTaskDelay(pdMS_TO_TICKS(2)); // невелика пауза, щоб зменшити навантаження на I2C
        }

        if (i2cMutex) xSemaphoreGive(i2cMutex);

        // Конвертуємо в deg/s - щоб потім віднімати без додаткових операцій
        *biasX = (float)sumX / samples / GYR_SCALE;
        *biasY = (float)sumY / samples / GYR_SCALE;
        *biasZ = (float)sumZ / samples / GYR_SCALE;
    }
}


// ======= ReadMPU_task: читаємо 14 байт, масштаб, кладемо в чергу =======
void ReadMPU_task(void* pvParameters) {
    MPUData mpuData;
    for (;;) {
        // захоплюємо mutex (таймаут невеликий)
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            Wire.beginTransmission(MPU_addr);
            Wire.write(0x3B); // ACCEL_XOUT_H
            Wire.endTransmission(false); // repeated start
            int got = Wire.requestFrom(MPU_addr, (uint8_t)14, (uint8_t)true);
            if (got < 14) {
                // якщо коротке зчитування - відпускаємо mutex і повторимо
                xSemaphoreGive(i2cMutex);
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }

            // використовуємо uint8_t hi/lo щоб не лізти в undefined shifts
            uint8_t hi, lo;
            hi = Wire.read(); lo = Wire.read(); int16_t AcX = (int16_t)((hi << 8) | lo); // байт hi зсувається на 8 біт (один байт int) нової змінної розмірності int16_t і об'єднується з lo через побітове або (|)
            hi = Wire.read(); lo = Wire.read(); int16_t AcY = (int16_t)((hi << 8) | lo);
            hi = Wire.read(); lo = Wire.read(); int16_t AcZ = (int16_t)((hi << 8) | lo);

            hi = Wire.read(); lo = Wire.read(); int16_t Tmp = (int16_t)((hi << 8) | lo);

            hi = Wire.read(); lo = Wire.read(); int16_t GyX = (int16_t)((hi << 8) | lo);
            hi = Wire.read(); lo = Wire.read(); int16_t GyY = (int16_t)((hi << 8) | lo);
            hi = Wire.read(); lo = Wire.read(); int16_t GyZ = (int16_t)((hi << 8) | lo);

            xSemaphoreGive(i2cMutex);

            // Масштабування: акселя у g, гіроскопа у deg/s
            mpuData.AcX = (float)AcX / ACC_SCALE;
            mpuData.AcY = (float)AcY / ACC_SCALE;
            mpuData.AcZ = (float)AcZ / ACC_SCALE;

            mpuData.Temp = (float)Tmp / 340.0f + 36.53f;

            mpuData.GyX = (float)GyX / GYR_SCALE;
            mpuData.GyY = (float)GyY / GYR_SCALE;
            mpuData.GyZ = (float)GyZ / GYR_SCALE;

            // Відправка — якщо черга для даних MPU мала і заповнена, перезаписуємо останнє значення
            if (xQueueSend(MPU_data, &mpuData, pdMS_TO_TICKS(5)) != pdTRUE) {
                xQueueOverwrite(MPU_data, &mpuData);
            }
        } else {
            // Якщо не вдалося взяти mutex — трохи почекати й повторити
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        // ставимо паузу — частота читання ~100Hz
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}


// ======= Angle task (комплементарний фільтр) =======
void Angle_task(void* pvParameters) {
    float angleX = 0.0f;
    const float alpha = 0.98f;
    unsigned long lastTime = millis();
    MPUData mpu;
    uint16_t logCount = 0;

    for (;;) {
        // отримуємо останні дані (блокуємо трохи)
        if (xQueueReceive(MPU_data, &mpu, pdMS_TO_TICKS(50)) == pdTRUE) {
            float accelAngleX = atan2(mpu.AcY, mpu.AcZ) * 180.0f / PI;

            unsigned long now = millis();
            // correct subtraction with unsigned long (wrap-safe)
            float dt = (now - lastTime) / 1000.0f;
            if (dt <= 0.0f || dt > 0.5f) dt = 0.01f; // safety
            lastTime = now;

            float gyroRateX = mpu.GyX - gyroBiasX; // deg/s (bias у deg/s)
            angleX = alpha * (angleX + gyroRateX * dt) + (1.0f - alpha) * accelAngleX;

            xQueueOverwrite(Angle_data, &angleX);

            // лог рідше, щоб не душити систему
            if (++logCount >= 5) {
                logCount = 0;
                Serial.print("DT: "); Serial.print(dt, 4);
                Serial.print(" | accel: "); Serial.print(accelAngleX, 3);
                Serial.print(" | gyroRateX: "); Serial.print(gyroRateX, 4);
                Serial.print(" | angleX: "); Serial.println(angleX, 4);
            }
        }
    }
}

// ======= PID task =======
void PID_task(void* pvParameters) {
    const TickType_t period = pdMS_TO_TICKS(10);
    TickType_t lastWake = xTaskGetTickCount();

    const float outputMax = 255.0f;
    const float outputMin = -255.0f;
    const float I_MAX = 1000.0f;

    float Kp = 5.0f, Ki = 1.0f, Kd = 0.1f;

    float proportional = 0.0f;
    float lastError = 0.0f; // остання помилка (proportional)
    float integral = 0.0f;

    float derivative = 0.0f;

    float targetAngle = 0.0f;
    float angleX = 0.0f;

    uint8_t dbg = 0;

    for (;;) {
        vTaskDelayUntil(&lastWake, period);
        float dt = (float)period / 1000.0f;

        // отримуємо останній кут (неблокуюче)
        xQueueReceive(Angle_data, &angleX, 0);
        // P
        proportional = targetAngle - angleX;
        // I
        integral += proportional * dt;
        if (integral > I_MAX) integral = I_MAX;
        if (integral < -I_MAX) integral = -I_MAX;
        // D
        derivative = (proportional - lastError) / dt;

        float output = Kp * proportional + Ki * integral + Kd * derivative;

        // saturate
        if (output > outputMax) output = outputMax;
        if (output < outputMin) output = outputMin;

        xQueueOverwrite(PID_data, &output);

        lastError = proportional;
    }
}

// ======= Завдання управління двигуном =======
void MotorControl_task(void* pvParameters) {
    float PWM = 0.0f;
    for (;;) {
        if (xQueueReceive(PID_data, &PWM, pdMS_TO_TICKS(50)) == pdTRUE) {
            int duty = abs((int)PWM);
            int dir = (PWM >= 0) ? HIGH : LOW;

            digitalWrite(leftMotorDir, dir);
            ledcWrite(leftMotorPWM, PWM); // канал для лівого мотора

            digitalWrite(rightMotorDir, dir);
            ledcWrite(rightMotorPWM, PWM); // канал для правого мотора
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ===== Задача для обробки джойстика =====
void controlJoystickTask(void* pvParameters) {

    ControlComand comand;

    while (true) {

        int xValue = analogRead(JoysticX); // 0–1023
        int yValue = analogRead(JoysticY); // 0–1023

        comand.speed = map(abs(yValue - 512), 0, 512, 0, 100);
        comand.turnFactor = map(xValue - 512, -512, 512, -100, 100);


        if (yValue < 400) {
            comand.direction = Direction::forward;
        }
        else if (yValue > 600) {
            comand.direction = Direction::backward;
        }
        else if (xValue < 400) {
            comand.direction = Direction::right;
        }
        else if (xValue > 600) {
            comand.direction = Direction::left;
        }
        else {
            comand.direction = Direction::stop;
        }

        xQueueSend(CommandQueue, &comand, portMAX_DELAY);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

 // ===== Задача для управління моторами через джойстик =====
void controlButtonlTask(void* pvParameters) {

    comandData comand;
    float PWM = map(comand.speed, 0, 100, 0, 255);
    int moveDirection = 0;
    moveDirection = (comand.moweDirection == forward) ? 1 : -1; // 1 - вперед, -1 - назад
    int turnDirection = 0;
    turnDirection = (comand.turnDirection > 0) ? 1 : -1; // 1 - право, -1 - ліво

    while (true) {  
        if (xQueueCRReceive(CommandQueue, &comand, pdMS_TO_TICKS(10)) == pdTRUE) {

            // рух вперед/назад
            if (comand.direction == forward) {
                digitalWrite(leftMotorDir, moveDirection);
                ledcWrite(leftMotorPWM, PWM); // канал для лівого мотора

                digitalWrite(rightMotorDir, moveDirection);
                ledcWrite(rightMotorPWM, PWM); // канал для правого мотора
            }

            // поворот
            if (turnDirection != 0) {
                digitalWrite(leftMotorDir, turnDirection);
                ledcWrite(leftMotorPWM, PWM); // канал для лівого мотора

                
