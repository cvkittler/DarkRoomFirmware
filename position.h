#ifndef position_h
#define position_h

#define numBins 2
#define numSlots 3

class position{
  public:
    position(int pin);
    bool init(double curPos);
    double getPose(int bin, int Slot);
    void printPose();
  private:
    int sensorPin = 0;
    double pos[numBins][numSlots]; // hold the step pose of each tab

    //startup vars
    int count = 0;
    int lastSensorState = 0;
};

position::position(int sensorPin){
  position::sensorPin = sensorPin;
}

void position::printPose(){
  for (int bin = 0; bin < numBins; bin++){
    Serial.println("Bin: " + String(bin));
    for (int slot = 0; slot < numSlots; slot++){
      Serial.println("\tSlot: " + String(slot) + " stepPose: " + String(this->pos[bin][slot])); 
    }
  }
}

double position::getPose(int bin, int Slot){
  return this->pos[bin][Slot];
}

//returns true when done
bool position::init(double curPose){
  if (digitalRead(position::sensorPin) && !this->lastSensorState){
    
    Serial.println("Found pin");
    int binNumber = (position::count - position::count%numSlots)/3;
    int slotNumber = (position::count%numSlots);

    this->pos[binNumber][slotNumber] = curPose;
    Serial.println("Found Pos for Bin " + String(binNumber) + " Pin number: " + String(slotNumber) + " At " + String(this->pos[binNumber][slotNumber]));
    if (this->count+1 >= numSlots*numBins) {
      Serial.println("Found all bins");
      return true;
    }
    this->count += 1;
  }
  this->lastSensorState = digitalRead(position::sensorPin);
  return false;
}

#endif