#include "robot_runtime.h"

#include "led_control.h"


// - rt.moveP2PTol(x, y, yawDeg, posTolM, yawTolDeg);      // กำหนดค่า error เองและชะลอหยุด
// - rt.moveP2PCruise(x, y, yawDeg[, posTolM]);            // ผ่านจุดกลางไม่ลดความเร็ว (จบด้วย moveP2P/moveP2PTol)
// - rt.moveP2PTimed(x, y, yawDeg);                        // P2P พร้อม timer ตัดการทำงานเมื่อค้างใกล้จุด (config.h)
// - rt.moveP2PTolTimed(x, y, yawDeg, posTolM, yawTolDeg); // กำหนด error เอง + timer ตัดการทำงานเมื่อค้างใกล้จุด



void RobotRuntime(P2PMission& rt) {
  if (!rt.moveP2PTimed(0.0f, 0.0f, 0.0f)) return;
  if (!rt.moveP2PTimed(1.0f, 0.0f, 0.0f)) return;
  // if (!rt.moveP2PTimed(1.0f, -1.0f, 0.0f)) return;
  // if (!rt.moveP2PTimed(0.0f, -1.0f, 0.0f)) return;
  if (!rt.moveP2PTimed(0.0f, 0.0f, 0.0f)) return;
  rt.holdLast();
}

// void RobotRuntime(P2PMission& rt) {
//   if (!rt.moveP2PTimed(0.0f, 0.0f, 0.0f)) return;
//   if (!rt.moveP2PCruise(0.5f, -0.5f, 0.0f,0.05f)) return;
//   if (!rt.moveP2P(1.3f, 0.0f, 0.0f)) return;
//   // if (!rt.moveP2PCruise(0.5f, -1.0f, 0.0f,0.05f)) return;
//   if (!rt.moveP2P(0.0f, 0.0f, 0.0f)) return;
//   rt.holdLast();
// }


// void RobotRuntime(P2PMission& rt) {
//   if (!rt.moveP2P(0.0f, 0.0f, 0.0f)) return;
//   if (!rt.moveP2P(1.0f, 0.0f, 90.0f)) return;
//   if (!rt.moveP2P(1.0f, -1.0f, 180.0f)) return;
//   if (!rt.moveP2P(0.0f, -1.0f, 270.0f)) return;
//   if (!rt.moveP2P(0.0f, 0.0f, 0.0f)) return;
//   rt.holdLast();
// }