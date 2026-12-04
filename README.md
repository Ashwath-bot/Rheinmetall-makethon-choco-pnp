# Pump (vacuum gripper) for the delta robot

Controls the pump and its 3 valves (blocking, blow-off, free-run) directly
from C through the robot's GPIO pins. Thread safe.

## Functions (pump.h)

| Function | When | What it does |
|---|---|---|
| `pump_on()` | once at the start | finds the pins, starts the pump (returns 0 = OK) |
| `pick_object()` | at the chocolate | valves only: suction to the cup |
| `drop_object()` | at the drop place | valves only: air into the cup, chocolate falls |
| `pump_off()` | once at the end | pump off, all valves closed |

The pump keeps running between `pump_on()` and `pump_off()`.
Wait about 0.5 s after `pick_object()` before moving up (vacuum builds).

## Use it in another program

```c
#include "pump.h"
pump_on();
pick_object();
drop_object();
pump_off();
```

Build:

```
gcc -Wall -DNO_MAIN -o prog prog.c pump.c -lgpiod -lpthread
```

## Test it alone

```
gcc -Wall -o pump pump.c -lgpiod -lpthread
./pump        # run as root
```
