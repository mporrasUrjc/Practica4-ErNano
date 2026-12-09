#ifndef COMMUNICATION_MANAGER_H
#define COMMUNICATION_MANAGER_H

#include "UARTMessage.h"

class CommunicationManager {
  public:
    void sendEvent(UARTMessage message);
};

#endif