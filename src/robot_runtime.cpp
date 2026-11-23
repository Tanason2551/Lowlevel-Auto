#include "robot_runtime.h"



void RobotRuntime(P2PMission& rt, LedBank* leds) {
  // (void)leds; 
  if (!rt.moveP2P(0.0f, 0.0f, 0.0f)) return;
  if (!rt.moveP2P(1.0f, 0.0f, 90.0f)) return; 
  if (!rt.moveP2P(1.0f, -1.0f, 180.0f)) return;
  if (!rt.moveP2P(0.0f, -1.0f, 270.0f)) return;
  if (!rt.moveP2P(0.0f, 0.0f, 0.0f)) return;
  rt.holdLast();
}
