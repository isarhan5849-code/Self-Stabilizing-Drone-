#pragma once

typedef enum {
    STATE_SLEEP,       // waiting for the shake
    STATE_ARMED,       // logging, waiting for the throw
    STATE_RELEASE,     // just thrown: stabilizing
    STATE_FLYING,      // hover and maneuvers
    STATE_RETURNING    // heading back and descending for the catch
} state_t;

extern state_t drone_state;          // declared here, defined once in state.c
void state_set(state_t next);        // the only way to change state