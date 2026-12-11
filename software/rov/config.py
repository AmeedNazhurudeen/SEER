"""All tunable numbers in one place. Check POLARITY on the bench before water."""

# Thruster order used everywhere: FL, FR, RL, RR (horizontal, 45 deg "X"), VL, VR (vertical).
THRUSTERS = ("FL", "FR", "RL", "RR", "VL", "VR")

# +1 or -1 per thruster. Flip a sign if a real thruster spins the wrong way (propeller OFF while testing).
POLARITY = (1, 1, 1, 1, 1, 1)

PWM_NEUTRAL_US = 1500
PWM_RANGE_US = 400          # full thrust = neutral +/- range
PWM_MIN_US = 1100
PWM_MAX_US = 1900
DEADBAND = 0.03             # |command| below this is treated as zero

ARM_INPUT_LIMIT = 0.05      # all axes must be below this to arm
WATCHDOG_S = 1.0            # no command for this long -> disarm
MODULE_SCAN_PERIOD_S = 2.0
MODULE_MISSES_TO_REMOVE = 2

I2C_FIRST_ADDR = 0x20
I2C_LAST_ADDR = 0x27

CMD_PORT = 5005             # topside -> ROV
TELEM_PORT = 5006           # ROV -> topside
