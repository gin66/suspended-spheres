#pragma once

#include "homing.h"

// The one homing policy instance of the node. It is defined in main.cpp and
// every consumer below the policy (the bench console, the span and sine BSP
// fillers, the loop) commands this same machine; nothing keeps a second
// state (doc/todo/hostgate-04).
/* Defined in main.cpp, next to the trace storage it names. */
extern homing::Controller homing_ctrl;
