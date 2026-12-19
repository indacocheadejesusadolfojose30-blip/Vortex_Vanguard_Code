#include "main.h"

// Simple X-drive autonomous. Replace the moves with your real path.
//   xd::move_relative(x_in, y_in)  x = right (+) / left (-), y = forward (+) / back (-)
//   xd::turn_to(deg)               absolute heading, 0 = start direction, + = clockwise
//   xd::pillar_set(+1/-1/0)        up / down / stop
//   xd::hand_set(+1/-1/0)          grab / drop / stop
void run_autonomous_path() {
  xd::move_relative(0, 24);   // PLACEHOLDER: forward 24 in
  xd::move_relative(12, 0);   // PLACEHOLDER: slide right 12 in
  xd::turn_to(90);            // PLACEHOLDER: face right
  xd::move_relative(0, -12);  // PLACEHOLDER: back up 12 in
  xd::turn_to(0);             // PLACEHOLDER: face the starting direction
}
