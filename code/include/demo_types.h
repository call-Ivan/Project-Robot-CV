#pragma once

#include <stdint.h>

enum class Led : uint8_t { Off, On, SlowBlink, FastBlink };

enum class St : uint8_t { Wait, Drive, AvoidStop, AvoidBack, AvoidTurn, Marker, Stopped, Test };
