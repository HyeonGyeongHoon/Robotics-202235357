/*
 * Back  :    0°
 * Left  :   90°
 * Front :  180°
 * Right :  270°
*/

#include "Lidar.h"
#include "MotorController.h"

// 상태를 열거형으로 관리
enum State { MOVE, TURN, ESCAPE };
State state = MOVE;

// 라이다 한 바퀴 회전 속도에 맞게 측정값 불러오기 위한 시간 측정 변수
unsigned long lastDecision = 0;
const unsigned long DECISION_INTERVAL = 100;   // ms

const int frontThreshold = 150; // 150mm
const int rotateTime = 150; // 150ms
const int turnTolerance = 50;  //50mm

unsigned long turnStartTime = 0;
const unsigned long turnDurationThreshold = 5000; // 5000ms = 5s

int escapeFrontThreshold = 300; // 300mm
int escapeRotateTime = 250; // 250ms

bool turnDir = false;

Lidar lidar;
MotorController motorController;

void setup() {
    Serial.begin(115200);
    lidar.begin();
    motorController.begin();
}

void loop() {
    lidar.updateDistance();  // 거리값 갱신

    // 라이다센서는 1초에 10바퀴 돌기 때문에 1바퀴 도는 시간 100ms 경과 후 판단
    if (millis() - lastDecision >= DECISION_INTERVAL) {

        // 왼쪽 각도의 값들의 평균과 최소값 계산
        int cntLeft = 0;
        uint16_t leftVal = 0;
        uint32_t sumLeft = 0;
        uint16_t minLeft = 1000;
        for(int degree = 150; degree < 180; degree++) {
            leftVal = lidar.distances[degree];
            if(leftVal == 0) continue;
            cntLeft++;
            sumLeft += leftVal;
            minLeft = leftVal < minLeft ? leftVal : minLeft;
        }
        float avgLeft = cntLeft ? sumLeft / (float)cntLeft : 1000;

        // 오른쪽 각도의 값들의 평균 계산
        int cntRight = 0;
        uint16_t rightVal = 0;
        uint32_t sumRight = 0;
        uint16_t minRight = 1000;
        for(int degree = 180; degree < 210; degree++) {
            rightVal = lidar.distances[degree];
            if(rightVal == 0) continue;
            cntRight++;
            sumRight += rightVal;
            minRight = rightVal < minRight ? rightVal : minRight;
        }
        float avgRight = cntRight? sumRight / (float)cntRight : 1000;

        // 두 방향의 최소값들에서 정면 최소값을 구함
        uint16_t minFront = minLeft < minRight ? minLeft : minRight;

        //
        if(state == TURN) {
            if(minFront > frontThreshold + turnTolerance) {
                state = MOVE;
            }
            else if(millis() - turnStartTime > turnDurationThreshold) {
                state = ESCAPE;
            }
            else {
                rotate(rotateTime);
            }
        }
        else if (state == MOVE) {
            if(minFront > frontThreshold) {
                motorController.forward();
            }
            else {
                motorController.stop();
                delay(50);
                turnDir = avgLeft > avgRight;
                state = TURN;
                turnStartTime = millis();
            }
        }
        // state == ESCAPE
        else {
            motorController.backward();
            if(minFront > escapeFrontThreshold) {
                rotate(escapeRotateTime);
                state = MOVE;
            }
        }

        lastDecision = millis();  // 모든 작업 후 판단 시간 기준 초기화
        Serial.println(minFront);  // 거리값 테스트
        Serial.println(state);
    }
}

void rotate(int duration) {
    if(turnDir) {
        motorController.turnLeft();
        delay(duration);
        motorController.stop();
    }
    else {
        motorController.turnRight();
        delay(duration);
        motorController.stop();
    }
}