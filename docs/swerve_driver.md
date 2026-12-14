# swerve_driver: the real-hardware side of LowCmd / LowState

Status: design, not yet written. The simulator (`swerve_mujoco`) already
behaves the way this driver will drive the hardware, so everything above
`/swerve/low_cmd` and `/swerve/low_state` stays the same with `sim:=false`.

```
SwerveSystem (ros2_control) ──/swerve/low_cmd──▶ swerve_driver ──USB-TTL, 1 Mbps──▶ 4 x STS3215 (steering, IDs 1-4)
                            ◀─/swerve/low_state─               ──USB, 115200────▶ Yahboom Quad MD (4 x 520 motor)
```

One node, two serial ports, one loop at 100 Hz: write the latest LowCmd,
read both devices, publish LowState. Order of the arrays: fl, fr, rl, rr.

## Steering: Feetech STS3215, direct drive

The servo horn turns the wheel module directly (1:1), so one servo turn is
one module turn: 4096 steps = 360 deg.

**Mode:** position mode (mode 0, single turn). Steps 0..4095 are -180..+180
deg with the centre at 2048. The servo's angle-limit registers are set to
the full range (0 and 4095), and the controller keeps goals within
+/-170 deg + 10 deg hysteresis (`max_steer_angle`, `flip_hysteresis`), so
the servo never has to cross the +/-180 deg seam.

**Zero:** mount each module pointing straight ahead at step 2048, or store
the offset in the servo (EEPROM "position offset", the `/one_key_calibration`
of sts_hardware_interface does this), or keep a per-servo `zero_steps`
parameter in the driver. The driver parameter is the safest: it needs no
EEPROM writes.

**Direction:** ROS uses counter-clockwise-positive about +z (up). Seen from
above, check which way the servo turns for increasing steps; if clockwise,
the driver negates (`direction: -1` per servo).

**Per cycle, one SyncWrite** to the four servos, registers 41..47:

| Register (addr) | From LowCmd | Conversion |
| --- | --- | --- |
| ACC (41) | `steer_max_accel` rad/s^2 | round(a / (100 x 2pi/4096)), 1..254; 0 means 254 (38.96 rad/s^2) |
| GOAL_POSITION (42-43) | `steer_position` rad | `zero_steps + direction x round(q x 4096 / 2pi)` |
| GOAL_TIME (44-45) | - | 0 (speed/acc profile) |
| GOAL_SPEED (46-47) | `steer_max_speed` rad/s | round(v x 4096 / 2pi) steps/s; 0 means the servo maximum |

**Per cycle, one SyncRead** of registers 56..70 from each servo:

| Register (addr) | To LowState |
| --- | --- |
| PRESENT_POSITION (56-57) | `steer_position` (same conversion back) |
| PRESENT_SPEED (58-59) | `steer_velocity` (steps/s, sign in bit 15) |
| PRESENT_LOAD (60-61) | `steer_load` (0.1 % of max, sign in bit 10) |
| PRESENT_VOLTAGE (62) | `battery_voltage` (0.1 V) |
| PRESENT_TEMPERATURE (63) | `steer_temperature` (deg C) |
| status byte of the reply | `ERROR_STEER_OVERLOAD` (overload bit), logs for voltage / overheat |

Register addresses are from the Feetech STS memory table (SMS_STS.h of the
SCServo SDK, the same used by sts_hardware_interface). **Check them against
the SDK version you use.**

**Bus timing:** at 1 Mbps the SyncWrite (4 x 7 bytes) takes about 0.5 ms and
the SyncRead about 1-2 ms with the servos' return delay, so 100 Hz leaves
plenty of margin. Set the servos' return delay to the minimum.

**Torque:** `enable = false` in LowCmd (and on shutdown) writes
TORQUE_ENABLE (40) = 0 to all servos. On enable, first read the present
positions and send them as goals, so nothing jumps.

The simulator's servo model works the same way: goals rounded to whole
steps, speed to steps/s, acceleration to ACC units (max 254), 0 meaning
maximum / default, position read with 4096 steps per turn.

### Why not sts_hardware_interface directly

[sts_hardware_interface](https://github.com/adityakamath/sts_hardware_interface)
is a ros2_control plugin for these servos and a good reference (SyncWrite,
SyncRead, unit conversions, error recovery). It targets Jazzy and newer:
its `on_init` uses the newer ros2_control API, so it does not build on
Humble as is. Using it directly would also replace our LowCmd/LowState
boundary for the steering only, so the simulator switch would no longer be
one flag. The driver takes its approach (and the same SDK) instead.

## Wheels: Yahboom Quad MD + 520 motors 1:30

Serial over the board's USB-C (`/dev/ttyUSB*`), 115200 8N1, ASCII frames
`$...#`. The board runs the speed PID itself.

**Once at start (stored in the board's flash, so only when they change):**

```
$mtype:1#          520 motor (check the wiring note in the Yahboom docs)
$mline:11#         encoder lines
$mphase:30#        gear ratio
$wdiameter:200#    wheel diameter, mm (gives mm/s in $spd)
$deadzone:1900#    PWM dead zone, from the Yahboom example
$upload:1,0,0#     report total encoder counts ($MAll) every 10 ms
```

Only the total counts are reported: at 115200 baud, three reports every
10 ms would take most of the link. The driver gets speeds from count
differences itself (as the simulator does, over 10 ms).

**Per cycle:** `$spd:m1,m2,m3,m4#` in mm/s, -1000..1000:
`mm/s = wheel_velocity (rad/s) x 0.100 m x 1000`, so the wheels top out at
10 rad/s = 1.0 m/s (the controller's `max_wheel_speed`).

**Motor order:** the board's M1..M4 are left front, left rear, right front,
right rear; LowCmd is fl, fr, rl, rr. Map: M1 = fl, M2 = rl, M3 = fr,
M4 = rr. Motor directions on the right side are probably reversed (mirrored
mounting): one `direction` parameter per wheel.

**Encoder:** 11 lines x 4 edges x 30 = 1320 counts per wheel turn.
`wheel_position = counts x 2pi / 1320`.

**Watchdog:** the docs do not say whether the board stops when commands
stop. The driver must: if no LowCmd arrives for `cmd_timeout` (0.5 s, as in
the simulator) or `enable` is false, send `$spd:0,0,0,0#`; also on shutdown.
LowState then reports `ERROR_CMD_TIMEOUT` / `ERROR_DISABLED`.

**Battery:** `$read_vol#` once a second -> `battery_voltage`.

## Bring-up checklist

1. Servos: set IDs 1-4 (fl, fr, rl, rr), baud 1 Mbps, return delay minimum,
   angle limits 0..4095, mode 0. Find each module's straight-ahead step and
   direction.
2. Yahboom: send the start commands above; check each motor's direction
   with `$spd:100,0,0,0#` etc.
3. Bench tests to replace the simulator placeholders (README, "Actuator
   parameters").
4. `ros2 launch swerve_bringup robot.launch.py sim:=false` with the driver
   running, wheels off the ground first.
