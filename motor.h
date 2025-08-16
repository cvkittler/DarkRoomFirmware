#ifndef motor_h
#define motor_h

#import "Trajectory.h"

class motor {
  public:
    motor(int, int);
    void switchDir();
    void setDir(int);
    void stepLoop(unsigned long);
    void printStepData();
    void setStepTarget(double);
    void configHome(int pin, int dir, float speed); //pin, dir, speed
    void configStepping(int);// step per rev.
    void home();
    void setSpeed(float speed);//speed in rev per sec
    void printConfigData();
    int getCurPos();
    bool toggleDebug();
    void genTraj(float target);
  private:
    //pins
    int stepPin;
    int dirPin;
    int homePin;
    //stepping vars
    int direction = 1;
    unsigned long lastTime;
    int stepDelay = 1000;
    bool stepState = false;
    float speed = 1; // rev/sec
    int stepPerRev = 400;
    // pose vars
    double curStepPos = 0;
    double targetPosStep = 0;
    //homing
    int homeDir;
    float homeSpeed = 0.5;
    bool homeFlag = false;
    //trajectory
    bool runningTraj = false;
    float trajTarget = 0;
    Trajectory traj;

    //DEBUG FLAG
    int debug = 0;
    
    // if(motor::debug >= 1){
    //   Serial.println();
    // }
};

motor::motor(int stepPin, int dirPin){
  motor::stepPin = stepPin;
  motor::dirPin = dirPin;
  motor::lastTime = micros();

  pinMode(motor::stepPin, OUTPUT);
  pinMode(motor::dirPin, OUTPUT);

  digitalWrite(motor::dirPin, motor::direction);
}

bool motor::toggleDebug(){
  motor::debug = !motor::debug;
  return motor::debug;
}

void motor::printConfigData(){
  Serial.println("Motor Data:");
  Serial.println("HomeDelay:\t" + String(motor::homeSpeed));
  Serial.println("StepDelay:\t" + String(motor::stepDelay));
  Serial.println("Speed:\t" + String(motor::speed));
}

void motor::setSpeed(float speed){
  motor::speed = speed;
  // 1 step = x deg
  // x deg = 360 / stepPerRev
  // 1 sec = 1,000,000
  // stepDelay = (1,000,000/x deg)/2
  float deg = (360.0/motor::stepPerRev);
  
  if(motor::debug >= 1){
    Serial.println("Setting Speed:");
    Serial.println("\tTarget Speed:\t" + String(motor::speed));
    Serial.println("\tDeg Per\t" + String(deg));
  }

  double stepDelayF = ((1000000.0/(360.0/deg))/2.0)/motor::speed;
  motor::stepDelay = int(stepDelayF);
  

  if(motor::debug >= 1){
    Serial.println("\tDelay as Float:\t" + String(stepDelayF));
    Serial.println("\tDelay as Int:\t"+ String(stepDelay));
  }
}

void motor::configStepping(int stepPerRev){
  motor::stepPerRev = stepPerRev;
  motor::setSpeed(motor::speed);
}

void motor::configHome(int pin, int dir, float speed){
  motor::homeDir = dir;
  motor::homePin = pin;
  motor::homeSpeed = speed;
  
  pinMode(motor::homePin, INPUT_PULLUP);
}

void motor::home(){
  float runSpeed = motor::speed;
  if(motor::debug >= 1){
    Serial.println("Homing");
  }
  motor::homeFlag = false;

  motor::setSpeed(motor::homeSpeed);

  unsigned long timeStep;
  unsigned long lastTime = micros();
  unsigned long curTime;

  if (digitalRead(motor::homePin)){
    if(motor::debug >= 1){
      Serial.println("BACKING OFF HOME");
    }
    for(int i = 0; i < motor::stepPerRev/4; i ++){
      motor::setDir(!motor::homeDir);
      digitalWrite(motor::stepPin,1);
      delayMicroseconds(motor::stepDelay);
      digitalWrite(motor::stepPin,0);
      delayMicroseconds(motor::stepDelay);
    }
  }

  while(!motor::homeFlag){
    motor::setDir(motor::homeDir);
    if (digitalRead(motor::homePin)){
      homeFlag = true;
    }
    curTime = micros();
    timeStep = curTime - lastTime;
    if (timeStep >= motor::stepDelay){
      motor::stepState = !motor::stepState;
      digitalWrite(motor::stepPin,motor::stepState);
      lastTime = curTime; 
    }
  }
  
  if(motor::debug >= 1){
    Serial.println("HOME");
  }
  
  motor::setSpeed(runSpeed);
  motor::curStepPos = 0;
  motor::targetPosStep = 0;
}

void motor::printStepData(){
  Serial.println("Dir:\t" + String(motor::direction) + "\tStep:\t"+ String(motor::curStepPos));
}

void motor::switchDir(){
  if(motor::direction){
    motor::direction = 0;
  }else{
    motor::direction = 1;
  }
  //motor::direction = !motor::direction;
  
  digitalWrite(motor::dirPin, motor::direction);
}

void motor::setDir(int dir){
  motor::direction = dir;
  digitalWrite(motor::dirPin, dir);
}

int motor::getCurPos(){
  return motor::curStepPos;
}

void motor::setStepTarget(double targetStep){
  motor::targetPosStep = targetStep;
}

void motor::genTraj(float target){
  motor::trajTarget = target;
  motor::traj.calcTraj(motor::getCurPos(),motor::trajTarget,0.0,0.0,10000);
  motor::runningTraj = true;
}

void motor::stepLoop(unsigned long curTime){
  if (motor::runningTraj){
    int32_t curTarget = motor::traj.trajTargetPos();
    motor::setStepTarget(curTarget);
    if (curTarget == motor::trajTarget){
      motor::runningTraj = false;
    }
  }

  unsigned long timeStep = curTime - motor::lastTime;
  //if not at target
  if (motor::curStepPos != round(motor::targetPosStep)){
    // determin which direction to go
    if (motor::targetPosStep > motor::curStepPos){
      motor::setDir(1);
    }else{
      motor::setDir(0);
    }
    if (timeStep >= motor::stepDelay){
      motor::stepState = !motor::stepState;
      digitalWrite(motor::stepPin,motor::stepState);
      motor::lastTime = curTime; 
      if (motor::stepState){
        if (motor::direction){
          motor::curStepPos += 1;
        }else{
          motor::curStepPos -= 1;
        }
      }
    }
  }
}
#endif