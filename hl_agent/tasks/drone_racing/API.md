# Drone racing interface

Implement `racing::Policy` exactly as declared by the starter. Use SI units.
The policy runs at 100 Hz in the current gate frame.


The shared protocol may declare additional sensors. Only the observation passed to your starter is available.

```cpp
#pragma once
#include <array>
namespace racing {
// 100 Hz. SI units. World and body z point down. Gate +x is forward.
// [0:3] position minus target, [3:6] velocity, both in target frame.
// [6:9] roll, pitch, yaw relative to target (radians), [9:12] body rates.
// [12:16] motor rad/s divided by 1500 minus one.
// [16:20] next center and wrapped yaw relative to target.
using Observation = std::array<float, 20>;
using Action = std::array<float, 4>; // four independent motor commands [-1,1]
} // namespace racing
```
