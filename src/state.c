#include "config.h"

state_t drone_state = STATE_SLEEP;

void state_set(state_t next)
{
    switch (next) {
        case STATE_SLEEP:
            // TODO: motors off
            break;
        case STATE_ARMED:
            // TODO: zero velocity and displacement
            break;
        case STATE_RELEASE:
            // TODO: zero displacement only
            break;
        default:
            break;
    }
    drone_state = next;
}