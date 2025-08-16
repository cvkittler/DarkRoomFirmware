#ifndef darkRoomBot_h
#define darkRoomBot_h

#import "Trajectory.h"


#import "motor.h"

// Motor pins
const int stepX = 2;
const int dirX  = 5;
const int stepY = 3;
const int dirY  = 6;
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
    bool runningXTraj = false;
    float xTrajTarget = 0;
    Trajectory xTraj;
};

darkRoomBot::darkRoomBot(){}

void darkRoomBot::setupSystem(){
  // Setup pins
  pinMode(enPin,OUTPUT);
  digitalWrite(enPin,LOW);
  //setup xAxis
  darkRoomBot::xAxis.configStepping(6400);
  darkRoomBot::xAxis.configHome(homeX, 0, 0.2);
  Serial.println("\nStartup Done");
  xAxis.home();
}

String incomingSerial = "";
void darkRoomBot::serialCommand(){
  if(Serial.available()){
    incomingSerial = Serial.readString();
    if (incomingSerial.charAt(0) == 'M'){//move command
      Serial.print("Moving to:\t");
      double target = incomingSerial.substring(1).toDouble();
      darkRoomBot::xAxis.setStepTarget(target);
      Serial.println(target);
    }else if (incomingSerial.charAt(0) == 'S'){//set speed
      Serial.print("COMMAND: Set Speed to:\t");
      float speed = incomingSerial.substring(1).toFloat();
      Serial.println(speed);
      darkRoomBot::xAxis.setSpeed(speed);
    }else if (incomingSerial.charAt(0) == 'D'){
      // darkRoomBot::xAxis.printConfigData();
      darkRoomBot::xAxis.toggleDebug();
    }else if (incomingSerial.charAt(0) == 'H'){
      darkRoomBot::xAxis.home();
    }else if (incomingSerial.charAt(0) == 'T'){
      darkRoomBot::xTrajTarget = (float)incomingSerial.substring(1).toDouble();
      xTraj.calcTraj((float)xAxis.getCurPos(),darkRoomBot::xTrajTarget,0.0,0.0,10000);
      darkRoomBot::runningXTraj = true;
    }else{
      Serial.print(incomingSerial.charAt(0)); Serial.print("\t");
      Serial.println("Command not understood");
    }
  }
}

void darkRoomBot::loopSystem(){
  darkRoomBot::xAxis.stepLoop(micros());
  darkRoomBot::serialCommand();
  if (darkRoomBot::runningXTraj){
    int32_t curTarget = xTraj.trajTargetPos();
    darkRoomBot::xAxis.setStepTarget(curTarget);
    if (curTarget == xTrajTarget){
      darkRoomBot::runningXTraj = false;
    }
  }
}
#endif