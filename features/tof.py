# ==================== Feature: front ToF collision avoidance, requires the RoboMaster TT expansion board ====================
# The ToF (time-of-flight) sensor on the front of the expansion board measures the distance ahead
# Manual flight: measure the distance ahead every iteration; force a landing when it is below TOF_LIMIT_MM, or when TOF_MAX_FAILS measurements in a row fail
# Missions: measure before every forward move and forward flip; if there isn't enough room, or TOF_MAX_FAILS measurements in a row fail, abort the mission and land
#   The ToF reaches only about 1.2 m, so forward moves in a mission are split into parts of at most TOF_MAX_FORWARD cm, measuring before each part
# With led loaded, being too close turns the light red and shows a red X
import time

TOF_LIMIT_MM = 300       # a distance ahead below this value counts as too close, in mm; 300 mm is 30 cm
# Measuring interval in manual flight, in seconds; 0 = measure every main-loop iteration
# By the time it measures too close, the drone has flown a bit further. At 50 cm/s and 0.2 s per main-loop iteration that is another 10 cm
# The main loop is slower with video, so don't set TOF_LIMIT_MM too small when loading video and collision avoidance together
TOF_INTERVAL = 0
TOF_MAX_FORWARD = 50     # longest single forward move in a mission, in cm; at least 40, so each split part is no shorter than the Tello minimum of 20 cm
TOF_FLIP_NEED_MM = 600   # clear distance needed ahead before a forward flip, in mm
TOF_TIMEOUT = 0.5        # seconds to wait for each measurement; manual flight measures every iteration, so waiting too long stalls the window
TOF_MAX_FAILS = 3        # after this many failed measurements in a row the front counts as unknown: manual flight lands, missions abort

assert TOF_MAX_FAILS >= 1, 'TOF_MAX_FAILS must be at least 1'
assert TOF_MAX_FORWARD >= 40, 'TOF_MAX_FORWARD must be at least 40 cm'
# Before each forward part, check there is no obstacle within "this part's distance plus TOF_LIMIT_MM"; that range must be within the 1200 mm the ToF can measure to be meaningful
# Each part is at least 40 cm, so TOF_LIMIT_MM can be at most 1200 - 400 = 800
assert TOF_LIMIT_MM <= 800, \
    'TOF_LIMIT_MM is at most 800 mm: each forward part in a mission is at least 40 cm, and that plus TOF_LIMIT_MM must not exceed the 1200 mm the ToF can measure'
assert TOF_MAX_FORWARD * 10 + TOF_LIMIT_MM <= 1200, \
    'TOF_MAX_FORWARD x 10 + TOF_LIMIT_MM = %d mm, more than the 1200 mm the ToF can measure; lower TOF_MAX_FORWARD to %d or less' \
    % (TOF_MAX_FORWARD * 10 + TOF_LIMIT_MM, (1200 - TOF_LIMIT_MM) // 10)
assert TOF_FLIP_NEED_MM <= 1200, 'TOF_FLIP_NEED_MM must not exceed the 1200 mm the ToF can measure'

tof_last_time = 0        # time of the last measurement
tof_last = None          # last measured distance, in mm, shown in the window
tof_fails = 0            # failed measurements in a row in manual flight

# Read the distance ahead, in mm; returns None if reading fails
# The expansion board replies 'tof 481', or 8191 when out of range
def tof_read():
    global tof_last
    reply = ask('EXT tof?', TOF_TIMEOUT, expect='tof')
    try:
        tof_last = int(reply.split()[-1])
    except (AttributeError, ValueError, IndexError):
        tof_last = None
    return tof_last

# Ask up to TOF_MAX_FAILS times until there is a reply; a single lost packet doesn't count as unable to measure
def tof_read_retry():
    for _ in range(TOF_MAX_FAILS):
        dist = tof_read()
        if dist is not None:
            return dist
    return None

# Whether an object was measured; 8191 means out of range
def tof_valid(dist):
    return dist is not None and 0 < dist < 8000

# Before takeoff, make sure distances can be measured; otherwise collision avoidance does nothing at all
def tof_setup():
    if tof_read_retry() is None:
        raise FeatureError('The expansion board did not answer the distance query (EXT tof?); collision avoidance will not work',
                           '1. Make sure this is a RoboMaster TT (with the ToF module on the front of the expansion board); a plain Tello has none\n'
                           '2. Check the cable between the expansion board and the drone, then restart the drone\n'
                           '3. If collision avoidance is not needed, remove tof from LOAD')
    S['max_forward'] = TOF_MAX_FORWARD

# Check the distance ahead in manual flight; stop moving and land when it is too close, or when TOF_MAX_FAILS measurements in a row fail
# priority 90 runs last and overrides the speeds from the keyboard, face tracking and gestures
def tof_control(vals):
    global tof_last_time, tof_fails
    if time.time() - tof_last_time < TOF_INTERVAL:
        return
    tof_last_time = time.time()
    dist = tof_read()
    tof_fails = 0 if dist is not None else tof_fails + 1
    if tof_valid(dist) and dist < TOF_LIMIT_MM:  # distance ahead below TOF_LIMIT_MM
        alarm('Front %d mm, too close, forcing a landing!' % dist)  # raise the alarm; shows a red X when led is loaded
    elif tof_fails >= TOF_MAX_FAILS:             # the front can't be confirmed clear
        print('Cannot measure the distance ahead %d times in a row, forcing a landing!' % tof_fails)
    else:
        return
    vals[:] = [0, 0, 0, 0]  # set all four speeds to 0 to stop moving
    request_land()          # land

# Clear the failure count after takeoff and after every mission
def tof_reset():
    global tof_fails
    tof_fails = 0

# Before a forward move or forward flip in a mission, make sure there is enough room ahead
def tof_before_step(cmd):
    parts = cmd.split()
    if parts[0] == 'forward':
        need = int(parts[1]) * 10 + TOF_LIMIT_MM  # room needed = forward distance x 10 + TOF_LIMIT_MM; the distance is in cm, x 10 converts to mm
    elif cmd == 'flip f':
        need = TOF_FLIP_NEED_MM
    else:
        return
    dist = tof_read_retry()
    # If the distance can't be measured, the front can't be confirmed clear, so abort the mission for safety; it lands after aborting
    if dist is None:
        raise MissionAborted('cannot measure the distance ahead, so %s cannot be confirmed safe' % cmd)
    if tof_valid(dist) and dist < need:
        alarm('Front %d mm, not enough for %s' % (dist, cmd))
        raise MissionAborted('front too close')

def tof_draw(img):
    if tof_valid(tof_last):
        overlay('Front: %d mm' % tof_last, (0, 0, 255) if tof_last < TOF_LIMIT_MM else (0, 255, 0))
    else:
        overlay('Front: out of range')

register('tof', priority=90, setup=tof_setup, control=tof_control,
         before_step=tof_before_step, draw=tof_draw, reset=tof_reset,
         help='ToF collision avoidance: lands automatically when the front is closer than %d mm or %d measurements in a row fail'
              % (TOF_LIMIT_MM, TOF_MAX_FAILS))
# ==================== End of ToF ====================
