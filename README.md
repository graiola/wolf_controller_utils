# wolf_controller_utils

Shared ROS 2 utilities for WoLF controller and estimation modules. The workspace
uses ROS 2 Jazzy and ament/colcon. The package supplies trajectory helpers, SRDF
parsing, TF/pose helpers, parameter access, and reusable bounded command/lifetime
primitives.

`Mux` gives each input an independently expiring lease. Priority preemption does
not pause the lower-priority source's timer; a fresh zero command can own the
stop lease. `BoundedCommandQueue` provides fixed-capacity transport from executor
callbacks to a control-thread consumer that uses `try_lock`. `CallbackGate`
drains callbacks during owner destruction without adding a mutex to the control
loop. Their regression test exercises stale-source replay, stop preemption,
lifecycle reset, bounded queue overflow, FIFO concurrency and callback teardown.

```bash
colcon build --packages-up-to wolf_controller_utils --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select wolf_controller_utils
```

The ROS 2 parameter helpers support a scoped local controller node so task
construction can read parameters without asking the same blocked executor for a
remote response. ROS 1 helpers/build exports and unused logger/GUI dependencies
are removed. See [wolf-setup](https://github.com/graiola/wolf-setup) for the
coordinated source workspace.
