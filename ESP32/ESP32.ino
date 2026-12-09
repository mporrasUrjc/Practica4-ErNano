#include "CommunicationManager.h"
CommunicationManager comm;
bool finished = false;
void setup() {
    comm.beginSerial(9600);
    int result = com.connectToWifi(PERSONAL);
    
    if (result != 1) {
        finished = true;
        while(finished) {
            delay(2000);
        }
    }

   
}

void loop()

