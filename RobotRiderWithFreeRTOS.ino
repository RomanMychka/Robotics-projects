#include <Servo.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <Arduino.h>

// ініціалізація сервоприводів
Servo ServoFL;
Servo ServoFR;
Servo ServoRL;
Servo ServoRR;


// визначення пінів для сервоприводів
int FLservoPin = 13;
int FRservoPin = 12;
int RLservoPin = 14;
int RRservoPin = 27;


// визначення пінів для кнопок керування
int moveForwardButton = 5;
int moveBackwardButton = 4;
int turnLeftButton = 3;
int turnRightButton = 2;

// визначення пінів для джойстика
int JoysticX = 34; // Joystick X-axis
int JoysticY = 35; // Joystick Y-axis

// визначення піну для регулятора швидкості
int speedRegulator = A0; // Speed regulator potentiometer

// функції для керування рухом 
int speedControl();

void moveForward();
void moveBackward();
void turnLeft();
void turnRight();


// визначення типів команд для керування
enum Direction {
    forward,
    backward,
    left,
    right,
    stop
};

struct ControlComand {

    Direction direction; // forward, backward, stop
    int speed = 0;          // основна швидкість
    int turnFactor = 0;     // -100 (повний лівий) → 0 (прямо) → +100 (повний правий)

};

// оголошення черги для команд
QueueHandle_t CommandQueue;

// оголошення задач FreeRTOS
TaskHandle_t ControlButtonTask;
TaskHandle_t MovingButtonTask;

TaskHandle_t ControlJoysticTask;
TaskHandle_t MovingJoystickTask;


void setup() {

	// ініціалізація серійного монітора
    Serial.begin(115200);

	// ініціалізація пінів для двигунів
    ServoFL.attach(FLservoPin);
    ServoFR.attach(FRservoPin);
    ServoRL.attach(RLservoPin);
    ServoRR.attach(RRservoPin);

	// зупинка двигунів після ініціалізації
    ServoFL.writeMicroseconds(1500); 
    ServoFR.writeMicroseconds(1500);
    ServoRL.writeMicroseconds(1500);
    ServoRR.writeMicroseconds(1500);

	delay(500); // затримка для стабілізації

	// визначення пінів для кнопок керування
    pinMode(moveForwardButton, INPUT_PULLUP);
    pinMode(moveBackwardButton, INPUT_PULLUP);
    pinMode(turnLeftButton, INPUT_PULLUP);
    pinMode(turnRightButton, INPUT_PULLUP);

    CommandQueue = xQueueCreate(5, sizeof(ControlComand)); // Створення черги для команд

    if (CommandQueue == NULL) {
        Serial.println("Помилка створення черги :(");
        while (1); // зупинка програми, якщо чергу не вдалося створити
    }

    // Створення задач FreeRTOS
    xTaskCreate(controlButtonlTask, "Control Button Task", 2048, NULL, 1, &ControlButtonTask);
    xTaskCreate(movingButtonTask, "Moving Button Task", 2048, NULL, 1, &MovingButtonTask);

    xTaskCreate(controlJoystickTask, "Control Joystick Task", 2048, NULL, 1, &ControlJoysticTask);
    xTaskCreate(movingJoysticTask, "Joystick Moving Task", 2048, NULL, 1, &MovingJoystickTask);

    vTaskDelay(pdMS_TO_TICKS(10));

    vTaskStartScheduler();

}


void loop() {

    vTaskDelay(pdMS_TO_TICKS(10));

}



int speedControl() {

	int potValue = analogRead(speedRegulator); // зчитуємо значення з потенціометра

	int speedPercent = map(potValue, 0, 1023, 0, 100); // перетворюємо значення в діапазон 0–100%

	int speed = map(speedPercent, 5, 95, 0, 40); // пертворюємо значення в діапазон 0–40, створюємо мертву зону на початку і в кінці

    return speed;
}

void drive(Servo& motor, int speedPercent, bool direction, int neutral = 1500, int range = 400) {

    // Обмежуємо швидкість до 0–100%
    speedPercent = constrain(speedPercent, 0, 100);

    // Розрахунок імпульсу
    int offset = map(speedPercent, 0, 100, 0, range);

    int pulse;



    if (direction) {

        pulse = neutral + offset;  // Вперед

    }


    else {

        pulse = neutral - offset;  // Назад

    }

    motor.writeMicroseconds(pulse);
}


// функції для руху вперед, назад, вліво та вправо через кнопки
void moveForward() {

    int speed = speedControl();

    drive(ServoFL, speed, true);
    drive(ServoFR, speed, true);
    drive(ServoRL, speed, true);
    drive(ServoRR, speed, true);

}

void moveBackward() {

    int speed = speedControl();

    drive(ServoFL, speed, false);
    drive(ServoFR, speed, false);
    drive(ServoRL, speed, false);
    drive(ServoRR, speed, false);
}

void turnLeft() {

    int speed = speedControl();

    drive(ServoFL, speed, false);
    drive(ServoFR, speed, true);
    drive(ServoRL, speed, false);
    drive(ServoRR, speed, true);
}

void turnRight() {

    int speed = speedControl();

    drive(ServoFL, speed, true);
    drive(ServoFR, speed, false);
    drive(ServoRL, speed, true);
    drive(ServoRR, speed, false);
}




// задачі для FreeRTOS
void speedControlTask(void* pvParameters) {

	ControlComand comand;

    while (true) {

        comand.speed = speedControl(); // встановлюємо швидкість

		xQueueSend(CommandQueue, &comand, portMAX_DELAY); // надсилаємо значення швидкості в чергу

        vTaskDelay(100 / portTICK_PERIOD_MS); // Delay to avoid busy-waiting
    }
}



// контроль за допомогою кнопок:
void controlButtonlTask(void* pvParameters) {

    ControlComand comand;

    while (true) {

        if (digitalRead(moveForwardButton) == LOW) {
            comand.direction = Direction::forward;
            xQueueSend(CommandQueue, &comand, portMAX_DELAY);
        }

        else if (digitalRead(moveBackwardButton) == LOW) {
            comand.direction = Direction::backward;
            xQueueSend(CommandQueue, &comand, portMAX_DELAY);
        }

        else if (digitalRead(turnLeftButton) == LOW) {
            comand.direction = Direction::left;
            xQueueSend(CommandQueue, &comand, portMAX_DELAY);
        }
        else if (digitalRead(turnRightButton) == LOW) {
            comand.direction = Direction::right;
            xQueueSend(CommandQueue, &comand, portMAX_DELAY);
        }
        else {
            comand.direction = Direction::stop;
            xQueueSend(CommandQueue, &comand, portMAX_DELAY);
        }

        vTaskDelay(100 / portTICK_PERIOD_MS); // Delay to avoid busy-waiting
    }
}

void movingButtonTask(void* pvParameters) {

    ControlComand command;

    while (true) {

        if (xQueueReceive(CommandQueue, &command, portMAX_DELAY)) {
            switch (command.direction) {
            case forward:
                moveForward();
                break;

            case backward:
                moveBackward();
                break;

            case left:
                turnLeft();
                break;

            case right:
                turnRight();
                break;

            case stop:
                drive(ServoFL, 0, true);
                drive(ServoFR, 0, true);
                drive(ServoRL, 0, true);
                drive(ServoRR, 0, true);
                break;
            }
        }
    }

    vTaskDelay(pdMS_TO_TICKS(10));

}


// контроль за допомогою джойстика:
void controlJoystickTask(void* pvParameters) {

    ControlComand comand;

    while (true) {

        int xValue = analogRead(JoysticX); // 0–1023
        int yValue = analogRead(JoysticY); // 0–1023

        comand.speed = map(abs(yValue - 512), 0, 512, 0, 100);
        comand.turnFactor = map(xValue - 512, -512, 512, -100, 100);

		// вивід значень на серійний монітор для налагодження
        Serial.print("X: ");
        Serial.print(xValue);
        Serial.print("  Y: ");
        Serial.print(yValue);
        Serial.print("  Speed: ");
        Serial.print(comand.speed);
        Serial.print("%  Turn: ");
        Serial.println(comand.turnFactor);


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

void movingJoysticTask(void* pvParameters) {

    ControlComand comand;

    while (true)
    {
        if ((xQueueReceive(CommandQueue, &comand, portMAX_DELAY) == pdTRUE)) {


            int speed = comand.speed;
            int turnFactor = comand.turnFactor;

            if (comand.direction == forward) {

                drive(ServoFL, speed, true);
                drive(ServoFR, speed + turnFactor, true);
                drive(ServoRL, speed, true);
                drive(ServoRR, speed + turnFactor, true);
            }


            else if (comand.direction == backward) {
                drive(ServoFL, speed, false);
                drive(ServoFR, speed + turnFactor, false);
                drive(ServoRL, speed, false);
                drive(ServoRR, speed + turnFactor, false);
            }


            else if (comand.direction == left) {
                turnLeft();
            }


            else if (comand.direction == right) {
                turnRight();
            }

            else if (comand.direction == stop) {
                drive(ServoFL, 0, true);
                drive(ServoFR, 0, true);
                drive(ServoRL, 0, true);
                drive(ServoRR, 0, true);
			}
        }

        else {
            Serial.println("Помилка отримання команди з черги");
        }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
}



