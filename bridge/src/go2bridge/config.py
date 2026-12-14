"""Safety limits and tuning constants (see research.md R7/R8, data-model.md)."""

# Movement
STEP_METERS = 0.25          # one "step" block unit
# The lidar's "something ahead" beam (lidar.py): straight in front of the robot, at body height.
LIDAR_MAX_RANGE_M = 3.0         # the map reaches about 3.2 m
LIDAR_HALF_WIDTH_M = 0.05       # a thin beam from the middle of the robot: this far to each side (10 cm in all), so someone standing a little to the side does not count
LIDAR_BELOW_M = 0.2             # from this far below the robot's body...
LIDAR_ABOVE_M = 0.15            # ...to this far above it (standing: 12 cm to 47 cm above the floor)
LIDAR_FLOOR_M = 0.12            # never lower than this above the floor, or the floor itself would count
LIDAR_FRONT_OFFSET_M = 0.3      # from the pose the lidar reports (the body's middle) to the robot's nose. One tape measure, 2026-12-14: the camera 23 cm from a wall, the cloud's wall 0.53-0.55 m from the pose
LIDAR_MIN_VOXELS = 3            # a 5 cm slab of the corridor needs this many set voxels to count: single stray ones are noise
LIDAR_CONFIRM_S = 0.4           # something ahead must stay there this long before the check is true: someone running across does not count
LIDAR_FRESH_S = 1.5             # a map or pose older than this is not used
LIDAR_WAIT_S = 4.0              # wait this long for the first map after switching the lidar on
WALK_UNTIL_MAX_M = 3.0      # "walk ... until": stops here if the check never comes true
SPEED_FORWARD = 0.3         # m/s, below MAX_VX
SPEED_SIDE = 0.2            # m/s, below MAX_VY
SPEED_YAW = 0.8             # rad/s, below MAX_VYAW
MAX_VX = 0.4
MAX_VY = 0.3
MAX_VYAW = 1.0
# Running mode ("switch to running mode" block, actions.STYLES): twice the walking speed.
RUN_SPEED_FORWARD = 0.6     # m/s, below RUN_MAX_VX
RUN_SPEED_SIDE = 0.3        # m/s, below RUN_MAX_VY
RUN_MAX_VX = 0.8
RUN_MAX_VY = 0.4
# Slow mode: half the walking speed.
SLOW_SPEED_FORWARD = 0.15
SLOW_SPEED_SIDE = 0.1
SLOW_SPEED_YAW = 0.5
# "walk in a circle": forward and turning together, 0.5 m radius, until it has turned 360°.
CIRCLE_SPEED = 0.25         # m/s
CIRCLE_YAW = 0.5            # rad/s
MARCH_SPEED = 0.05          # m/s: the tiny step command that keeps the robot marching
BLINK_S = 0.3               # "blink lights": on this long, then off this long

# Colour recognition, the "robot sees <colour>" check (vision.py, research.md R16). HW-CHECK all
# of them with the robot's camera, the room's light and the class's cards (quickstart.md V34).
VISION_MIDDLE = (0.6, 0.7)      # the middle of the picture that counts: share of width, height
VISION_MIN_SATURATION = 0.45    # how strong a colour must be: pale walls, skin, wood do not count
VISION_MIN_BRIGHTNESS = 0.2     # dark shadows do not count
VISION_MIN_SHARE = 0.06         # share of the middle that must be the colour to count as seen
VISION_MAX_AGE_S = 0.2          # a camera picture is used again for this long (at most 5 a second)
CONTROL_HZ = 20             # Move() is re-sent at this rate while moving
MOVE_TIMEOUT_FACTOR = 2.0   # give up after 2x the expected time (+1 s)

# Closed-loop moves: making sure the robot really gets there (research.md R7)
STALL_WINDOW_S = 1.0        # within every window this long, the robot must cover at least...
STALL_MIN_FRACTION = 0.25   # ...this fraction of what its commanded speed would cover
STALL_START_GRACE_S = 0.5   # HW-CHECK: extra time in the first window while the robot starts walking
ODOM_STALE_S = 0.5          # odometry older than this during a move => stop (cable pulled, DDS stalled)
SPEED_WINDOW_S = 0.2        # the robot's actual speed is measured over this window
SETTLE_MAX_S = 1.0          # after stopping, wait at most this long for the robot to stand still
SETTLE_SPEED = 0.03         # m/s: slower than this counts as standing still...
SETTLE_YAW_RATE = 0.08      # ...rad/s, together with turning slower than this
DEFAULT_STOP_LAG_S = 0.15   # HW-CHECK: how long the robot keeps going after a stop (scripts/calibrate.sh)

# Calibration sanity limits (calibration.py, scripts/calibrate.sh)
CAL_SCALE_RANGE = (0.7, 1.3)        # real distance / odometry distance
CAL_STOP_LAG_RANGE = (0.0, 0.6)     # seconds

# Parameter clamps: (op, field) -> (min, max)
LIMITS: dict[tuple[str, str], tuple[float, float]] = {
    ("move", "steps"): (0.04, 8),   # steps; a cm or m value is turned into steps by the editor (1 cm = 0.04)
    ("turn", "degrees"): (15, 360),
    ("wait", "seconds"): (0.1, 10),
    ("repeat", "times"): (1, 20),
    ("blink", "times"): (1, 10),
    ("curve", "from"): (-50, 50),
    ("curve", "to"): (-50, 50),
}
INTEGER_FIELDS = {("repeat", "times"), ("blink", "times")}
CHANCE_RANGE = (0, 100)     # the "% chance" condition

# Sound blocks (executor.py): the editor plays the sounds; the runner keeps the numbers in range.
VOLUME_RANGE = (0, 100)     # percent; every run starts at 100
EFFECT_RANGES = {"pitch": (-360, 360), "pan": (-100, 100)}
SOUND_WAIT_CAP_S = 60.0     # a "play until done" that is never answered (the screen is gone) ends here

# "Walk along y = f(x)" (executor.curve): x and y are in steps (25 cm), the robot keeps facing forward
# and steers its sideways speed to stay on the curve.
CURVE_MAX_STEPS = 12        # x may run over at most this many steps (3 m)
CURVE_MAX_Y = 4.0           # the curve is held to |y| <= 4 steps (1 m)
CURVE_MAX_SLOPE = 4.0       # steeper than this (tan x, 1/x) is treated as this steep: the sideways speed limit is a quarter of a walk
CURVE_GAIN = 1.5            # 1/s: how hard it steers back when it is off the curve
CURVE_MAX_OFF_M = 0.6       # more than this far from the curve: stop ("robot_stuck")
CURVE_SLOPE_H = 0.02        # steps: the slope is measured over this much x
CURVE_SAMPLES = 100         # the steepest part is looked for at this many points

MAX_DEPTH = 5
MAX_STATEMENTS = 200
RUN_TIME_CAP_S = 300.0      # 5 min cap, mainly for "forever"

# Preconditions
BATTERY_MIN = 5             # refuse to run below this (20 until 2026-11-05: the user's choice)
BATTERY_LOW = 30            # "if battery is low" block / warning

# Tricks and one-shot stunts: the SDK call returns when the robot has finished (Dance2 takes
# about 37 s), so it gets its own, longer timeout than the default 5 s.
ACTION_TIMEOUT_S = 60.0

# Safety timing
HEARTBEAT_TIMEOUT_S = 0.75
# While the editor's window is hidden (covered, minimised, a background tab), browsers slow its
# timers to about once a second, which ended runs with "lost contact" (seen 2026-11-04).
HEARTBEAT_HIDDEN_TIMEOUT_S = 3.0
# Tricks and stunts need the robot standing still (balance stand). Right after a walk it is
# still in locomotion for 1-2 s and refused a jump with 4201 (seen 2026-11-04).
ACTION_READY_TIMEOUT_S = 4.0
ACTION_BUSY_RETRIES = 2     # 4201 ("busy"): wait and try again this many times
STATUS_INTERVAL_S = 0.1
STATE_STALE_S = 1.5         # no robot state for this long => disconnected
WIFI_LOW_STALE_S = 3.5      # over Wi-Fi battery data comes once a second (2026-11-19)
# A robot error code only stops a program from starting once it has lasted this long; during a
# run it is only logged. Our Go2 (older firmware) reports error_code 2 for about 1 s every time
# it starts moving (recorded 2026-11-04), which ended every walk and turn after 0.5 s.
ERROR_PERSIST_S = 3.0
SERVICE_PROBE_S = 30.0      # at connect, watch this long for the robot's services (R15)
FIRMWARE_RETRY_S = 2.0      # the robot answers only once DDS discovery has matched our client

# Network (Unitree EDU defaults)
ROBOT_IP = "192.168.123.161"
ROBOT_SUBNET_PREFIX = "192.168.123."
DEFAULT_PORT = 8765
