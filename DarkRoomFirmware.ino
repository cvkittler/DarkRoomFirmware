#import "darkRoomBot.h"

darkRoomBot darkBot = darkRoomBot();

void setup() {
  Serial.begin(9600);
  darkBot.setupSystem();
}

void loop() {
  darkBot.loopSystem();
}
