// ServoSpidey recorded voice clips (the sound data itself is in clips.cpp)
#pragma once
#include <Arduino.h>
struct Clip { const char *name; const uint8_t *data; uint32_t len; };
extern const Clip CLIPS[];
extern const int NUM_CLIPS;
