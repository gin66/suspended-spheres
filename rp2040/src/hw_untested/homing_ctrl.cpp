// The one homing policy instance of the node. The state is the policy's
// explicit struct; this file only owns the object so main.cpp and the adapters
// that command it name one symbol (doc/todo/hostgate-04, hostgate-09).

#include "homing_ctrl.h"

homing::Controller homing_ctrl;
