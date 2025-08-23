#ifndef darkRoomBot_h
#define darkRoomBot_h

#import "motor.h"
#import "position.h"

// Motor pins
const int stepX = 2;
const int dirX  = 5;
const int stepZ = 3;
const int dirZ  = 6;
// Enable Pin
const int enPin = 8;
//Home Pin
const int homeX = 9;
const int homeZ = 11;
//Position Pin
const int posPin = 10;

class darkRoomBot{
  public:
    darkRoomBot();
    void setupSystem();
    void serialCommand();
    void loopSystem();
    void moveToBin(int bin, int slot);
    void findBinPos();
  private:
    //setup motors
    motor xAxis = motor(stepX,dirX);
    motor zAxis = motor(stepZ,dirZ);
    //setup bin pos class
    position binPos = position(posPin);
    bool binInit = false;
};

darkRoomBot::darkRoomBot(){}

void darkRoomBot::moveToBin(int bin, int slot){
  Serial.println("Moving to: " + String(bin) + "," + String(slot));
  double targetPos = this->binPos.getPose(int(bin)-1, int(slot)-1);
  Serial.println(targetPos);
  this->xAxis.genTraj((float)targetPos);
}

void darkRoomBot::findBinPos(){
  // making a routine to calabrate the pose of all the bin markers
  float startingSpeed = darkRoomBot::xAxis.getSpeed();
  darkRoomBot::xAxis.setSpeed(0.2);
  darkRoomBot::xAxis.setStepTarget(1000000);
  bool foundAllBins = false;
  while (!foundAllBins){
    darkRoomBot::xAxis.stepLoop(micros());
    foundAllBins = darkRoomBot::binPos.init(darkRoomBot::xAxis.getCurPos());
  }
  darkRoomBot::xAxis.setStepTarget(darkRoomBot::xAxis.getCurPos());
  darkRoomBot::xAxis.setSpeed(startingSpeed);
  this->binPos.printPose();
  this->binInit = true;
}

void darkRoomBot::setupSystem(){
  // Setup Board Pins
  pinMode(enPin,OUTPUT);
  digitalWrite(enPin,LOW);

  //setup xAxis
  darkRoomBot::xAxis.configStepping(6400);
  darkRoomBot::xAxis.configHome(homeX, 0, 0.2, false);

  //setup Z Axis
  darkRoomBot::zAxis.configStepping(6400);
  darkRoomBot::zAxis.configHome(homeZ, 0, 0.2, true);

  this->zAxis.home();
  this->xAxis.home();
}

String incomingSerial = "";
/*
  command structure:
  1. B[bin][slot]
        example B12 
          -This would move to bin 1 slot 2
  2. R[A/D][Pin] - to print an analog/digital read from any pin
  3. [Axis][Command][Value]
        example XM100
          - Move xaxis to step count 100

        Commands:
        M - Move
          Send given axis to target step count
          Value: int
        S - Speed
          Set the motor to target speed in revolutions per second
          Value: float
        D - Debug Toggle
          toggles debug serial printing for given axis
          Value: null
        H - Home
          Homes the given axis
          Value: null
        T - Trajectory
          Generates a trajectory from the current step pose to give step pose
*/
void darkRoomBot::serialCommand(){
  if(Serial.available()){
    incomingSerial = Serial.readString();
    char axis = incomingSerial.charAt(0);
    char command = incomingSerial.charAt(1);
    float data = incomingSerial.substring(2).toFloat();
    motor* motorPointer = nullptr;
    switch (axis) {
      case 'X':
        motorPointer = &this->xAxis;
        Serial.println("Axis X");
        break;
      case 'Z':
        motorPointer = &this->zAxis;
        Serial.println("Axis Z");
        break;
      case 'R': //use this for reading pin states
        switch(command){
          case 'D':
            Serial.println("Digital Read Pin:" + String((int)data) + "\t" + String(digitalRead((int)data)));
            break;
          case 'A':
            Serial.println("Analog Read Pin:" + String((int)data) + "\t" + String(analogRead((int)data)));
            break;
          default:
            Serial.println("Unknown command try RD[pin] or RA[pin]");
            break;
        }
        break;
      case 'B'://move to bin
        if (!this->binInit){
          this->findBinPos();
        }
        this->moveToBin((int)command - (int)'0', (int)data);
        break;
      case 'I':
        this->xAxis.home();
        this->findBinPos();
        this->xAxis.home();
        break;
      default:
        Serial.println("No axis of given type");
        break;
    }
    if (motorPointer != nullptr){
      switch (command){
        case 'M':
          Serial.println("COMMAND: Moving to:\t" + String((double)data));
          motorPointer->setStepTarget((double)data);
          break;
        case 'T':
          Serial.println("COMMAND: Gen Trajectory" );
          motorPointer->genTraj(data);
          break;
        case 'H':
          Serial.println("COMMAND: Home\t");
          motorPointer->home();
          break;
        case 'S':
          Serial.println("COMMAND: Set Speed to:\t" + String(data));
          motorPointer->setSpeed((float)data);
          break;
        default:
          Serial.println("Command not understood");
          break;
        case 'D':
          Serial.print("COMMAND: Toggled Dubug Flag\t");
          bool state = motorPointer->toggleDebug();
          Serial.println("Set to: " + String(state));
          break;
      }
    }
  }
}

void darkRoomBot::loopSystem(){
  darkRoomBot::xAxis.stepLoop(micros());
  darkRoomBot::zAxis.stepLoop(micros());

  darkRoomBot::serialCommand();
}
#endif