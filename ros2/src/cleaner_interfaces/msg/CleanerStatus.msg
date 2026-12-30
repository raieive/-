# Latest state of the Pico W blackboard cleaner, published on /cleaner/status (~6 Hz).
builtin_interfaces/Time stamp

# Link: connected / connecting / reconnecting / lost / no_gateway
string link_state
string device
uint16 rtt_ms

bool prepared
bool active
bool stop_ack
bool estop
bool origin_locked
bool busy
bool timing_set          # turn and shift times configured (firmware "calibrated" flag)
bool operator_present    # a fresh heartbeat arrived on /cleaner/heartbeat

# Zigzag phase: idle, straight, right, checkRight, left, checkLeft, blocked, complete, fault,
# shift, secondRight, secondLeft, checkSecond, around, checkAround, transit
string phase
uint8 lanes_done
uint8 lanes_planned

# ToF in mm, order front, back, left, right. 0 = no reading, 65535 = out of range.
uint16[4] tof_mm
uint8 tof_mask           # bit i set = sensor i enabled
uint8 tof_error_index

# From the calibration characteristic (updated ~1 Hz)
bool zigzag_firmware
uint16 battery_mv
uint8 duty_percent
bool spray_enabled        # water spray master switch (set_spray)
bool pump_on              # GP17 pump output is on right now
uint16 turn90_ms
uint16 shift_ms
uint8 stop_reason
string stop_reason_text
