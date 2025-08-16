#ifndef darkRoomBot_h
#define darkRoomBot_h



#import "motor.h"

// Motor pins
const int stepX = 2;
const int dirX  = 5;
const int stepZ = 3;
const int dirZ  = 6;
// Enable Pin
const int enPin = 8;
//Home Pin
const int homeX = 9;

class darkRoomBot{
  public:
    darkRoomBot();
    void setupSystem();
    void serialCommand();
    void loopSystem();
  private:
    //setup motors
    motor xAxis = motor(stepX,dirX);
    motor zAxis = motor(stepZ,dirZ);
};

darkRoomBot::darkRoomBot(){}

void darkRoomBot::setupSystem(){
  // Setup Board Pins
  pinMode(enPin,OUTPUT);
  digitalWrite(enPin,LOW);

  //setup xAxis
  darkRoomBot::xAxis.configStepping(6400);
  darkRoomBot::xAxis.configHome(homeX, 0, 0.2);

  //setup Z Axis
  darkRoomBot::zAxis.configStepping(6400);
  // darkRoomBot::zAxis.configHome(homeZ, 0, 0.2);

  xAxis.home();
}

String incomingSerial = "";
/*
  command structure [Axis][Command][Value]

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
    motor* motorPointer;
    switch (axis) {
      case 'X':
        motor xAxis = darkRoomBot::xAxis;
        motorPointer = &xAxis;
        break;
      case 'Z':
        // motorPointer = darkRoomBot::zAxis;
        break;
    }
    switch(command){
      case 'M':
        Serial.print("COMMAND: Moving to:\t");
        Serial.println(data);
        motorPointer->setStepTarget((double)data);
        break;
      case 'S':
        Serial.print("COMMAND: Set Speed to:\t");
        Serial.println(data);
        motorPointer->setSpeed(data);
        break;
      case 'D':
        Serial.print("COMMAND: Toggled Dubug Flag\t");
        bool state = motorPointer->toggleDebug();
        Serial.print("Set to: " + String(state));
        break;
      case 'H':
        Serial.print("COMMAND: Home\t");
        motorPointer->home();
        break;
      case 'T':
        motorPointer->genTraj(data);
        break;
      default:
        Serial.println("Command not understood");
        break;
    }
  }
}

void darkRoomBot::loopSystem(){
  darkRoomBot::xAxis.stepLoop(micros());
  darkRoomBot::serialCommand();
}
#endif