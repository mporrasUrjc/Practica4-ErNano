#include "CommunicationManager.h"
#include "UARTMessage.h"

UARTMessage event;
CommunicationManager comm;
void setup() {
  event.action = "START_LAP";
  comm.sendEvent(event);

}

void loop() {
  // put your main code here, to run repeatedly:

}
