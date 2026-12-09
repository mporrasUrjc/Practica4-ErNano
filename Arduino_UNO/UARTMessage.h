#ifndef UART_MESSAGE_H
#define UART_MESSAGE_H

enum Action {
    START_LAP,
    END_LAP,
    OBSTACLE_DETECTED,
    PING,
    INIT_LINE_SEARCH,
    STOP_LINE_SEARCH,
    LINE_LOST,
    LINE_FOUND,
    VISIBLE_LINE
}

struct UARTMessage {
    Action action;
    unsigned long time;
    int distance;
    float value;
};

#endif
