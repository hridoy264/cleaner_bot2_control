# cleaner_bot2_control

Runtime control nodes for the cleaner robot.

## Command path

```
/cmd_vel/teleop ----\
/cmd_vel/test ------- \
/cmd_vel/reactive ---- > cmd_vel_mux -> /cmd_vel/requested
/cmd_vel/coverage ---/                         |
                                             v
                                      safety_controller
                                             |
                                             v
                         /base_controller/cmd_vel_unstamped
```

Only `safety_controller` publishes to the differential-drive controller.

## Main services

```bash
# Emergency stop
ros2 service call /cleaner_bot2/set_emergency_stop std_srvs/srv/SetBool "{data: true}"
ros2 service call /cleaner_bot2/set_emergency_stop std_srvs/srv/SetBool "{data: false}"

# Reactive navigation
ros2 service call /cleaner_bot2/reactive_navigator/enable std_srvs/srv/SetBool "{data: true}"

# Coverage pattern
ros2 service call /cleaner_bot2/coverage_controller/enable std_srvs/srv/SetBool "{data: true}"

# Short motion test
ros2 service call /cleaner_bot2/run_motion_test std_srvs/srv/Trigger "{}"
```

Reactive navigation has higher mux priority than coverage if both are accidentally enabled.


## Keyboard teleoperation

Run in a separate terminal:

```bash
ros2 run cleaner_bot2_control keyboard_teleop
```
