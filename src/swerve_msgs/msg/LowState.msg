# Low-level state of the 4WS robot, as the hardware reports it (quantized,
# delayed). Published by swerve_driver (real robot) or swerve_mujoco (sim).
# Arrays are ordered fl, fr, rl, rr. SI units.

uint8 ERROR_CMD_TIMEOUT = 1      # no LowCmd within the timeout: wheels stopped
uint8 ERROR_DISABLED = 2         # enable is false
uint8 ERROR_STEER_OVERLOAD = 4   # a steering servo is at its torque limit

builtin_interfaces/Time stamp

float64[4] steer_position        # rad (servo resolution: 4096 steps per turn)
float64[4] steer_velocity        # rad/s
float64[4] steer_load            # -1..1, fraction of the servo's maximum torque
float64[4] steer_temperature     # deg C

float64[4] wheel_position        # rad, from encoder counts
float64[4] wheel_velocity        # rad/s, as the board measures it
int32[4] wheel_encoder_count

float64 battery_voltage          # V
uint8 error_flags
