// A Sense module that is not there: the other end of the panel's wire (UART1 on IO45/IO46), for the twin.
// vsense.cpp says what it is. Plain C, for the engine.
#pragma once
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void  *vsense_new(void);
void   vsense_free(void *s);
void   vsense_feed(void *s, const uint8_t *p, size_t n);                 // what the panel said
size_t vsense_tick(void *s, uint32_t ms, uint8_t *out, size_t cap);     // the module's turn at this moment of the machine's time; its bytes for the panel
int    vsense_strip(void *s, uint8_t *rgb, int cap);                    // the strip as it lies, from left to right: LEDs written, 3 bytes each
void   vsense_knob(void *s, int turns, int press, int hold);            // turns: clockwise is more than 0
void   vsense_sw(void *s, int down);                                   // the knob's switch: short is a press, a second is a hold
int    vsense_set(void *s, const char *key, float v);                   // temp hum press gas air; 1: known
size_t vsense_state(void *s, char *json, size_t cap);                   // for the page
#ifdef __cplusplus
}
#endif
