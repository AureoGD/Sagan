# Low-level command for the 4WS robot: the same message drives the real
# hardware (swerve_driver) and the simulator (swerve_mujoco).
# Arrays are ordered fl, fr, rl, rr. SI units; each side converts to its own
# hardware units (servo ticks, board speed units).

builtin_interfaces/Time stamp

# false: wheels brake to zero speed, steering servos release torque.
bool enable

# Feetech STS3215 steering servos.
float64[4] steer_position    # rad, goal position
float64[4] steer_max_speed   # rad/s, profile speed limit (0 = servo maximum)
float64[4] steer_max_accel   # rad/s^2, profile acceleration (0 = servo default)

# Wheel speed setpoints for the Yahboom board (the board runs the speed PID).
float64[4] wheel_velocity    # rad/s at the wheel, positive = forward
