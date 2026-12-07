# Main program: each feature is a module in the features folder; combine them as needed
#
# There are two ways to choose features. They work the same and can be mixed:
#   A. List file names from the features folder in LOAD below
#   B. Paste the whole content of a module file at "Paste feature modules here"; a pasted module must not also be listed in LOAD
#
# Run:
#   python main.py                      fly the real drone
#   python tellosim.py main.py          test with the simulator
#   python main.py --load=snail,led     use other features for one run, without editing the file
#   python main.py --input=text         control the drone by typing commands
#   python main.py --dry-run            check the modules and list the controls without connecting; prints the path map when snail is loaded
#
# Architecture:
#   Main loop: each iteration reads the video frame, reads input, lets each feature adjust vals, sends rc and updates the window, then pauses LOOP_INTERVAL. Only the main loop touches the window and the keyboard
#   Missions: actions that wait for the drone's reply (e.g. flips, combo, snail, queries, takeoff, landing) run in a background thread, one at a time
#   While a mission runs, the main loop sends no commands and only updates the window. djitellopy puts all replies in one list, so commands sent from both sides would get the wrong replies
#   Feature modules: put functions into fixed hooks that the framework calls at fixed times; modules never call each other and share data only through S
#   Each hook is described in features/template.py

import ast
import collections
import difflib
import importlib.util
import logging
import math
import os
import queue
import sys
import threading
import time
import traceback
from djitellopy import Tello
from djitellopy.tello import TelloException
import pygame
import keypress as kp

###### Features to use #######
# Available: query flip combo snail led tof video face gesture photo
LOAD = ['led', 'video', 'gesture', 'face', 'tof']
# Control mode: 'key' = press keys in the pygame window, 'text' = type commands in the terminal
INPUT_MODE = 'key'

###### Parameters #######
KEY_SPEED = 50         # speed for the arrow keys and w/s, range 10 to 100
KEY_YAW_SPEED = 50     # yaw speed for a/d, range 10 to 100
LOOP_INTERVAL = 0.05   # pause between main-loop iterations, in seconds; too large makes the window stutter
LOOP_STALL_WARN = 0.5  # in flight, warn when one main-loop iteration takes longer than this many seconds and name the slowest feature; during a stall the drone keeps the last speed it received
ASK_TIMEOUT = 1.0      # seconds ask() waits for a reply when no timeout is given; led_setup() uses it to check the expansion board before takeoff
LOW_BATTERY = 10       # land automatically when the battery drops below this value, in %
SELF_LAND_TIME = 3     # in flight, if the motor running time stays unchanged this many seconds and the height is below GROUND_HEIGHT, the drone is taken to have landed by itself; the motor time counts in 1 s steps, so don't set this below 2
GROUND_HEIGHT = 10     # below this height, in cm, the drone counts as on the ground
LOG_DIR = 'logs'       # folder for log files (next to main.py), for tracing problems after a real flight; None = no log

# Parameters used by move() to confirm that an action finished
MOVE_TIMEOUT = 10      # max seconds to wait for the drone's completion reply after sending an action command
TAKEOFF_TIMEOUT = 20   # takeoff takes longer: max seconds to wait for its completion reply, same as djitellopy
MOVE_MAX_TRIES = 3     # max number of sends when a command is judged lost
MOVED_SPEED = 1        # a speed of 1 or more in MOVED_SAMPLES readings in a row counts as moving; one or two readings may just be hover drift
MOVED_SAMPLES = 3
FAST_SPEED = 3         # a speed of 3 or more counts as moving right away
MOVED_YAW = 20         # yaw changed by 20 degrees or more: rotating in place, e.g. a cw command
FLIP_ANGLE = 45        # pitch or roll beyond 45 degrees can only be a flip
KEEPALIVE_INTERVAL = 5 # while waiting for a completion reply, send rc 0 0 0 0 once the drone has been still this many seconds, so the Tello doesn't auto-land after 15 s without commands
STILL_TIME = 1.0       # the drone counts as settled once its speed stays 0 and its heading stays unchanged this many seconds
STILL_YAW = 2          # a heading change of at most this many degrees between two readings (0.1 s apart) counts as unchanged
STILL_MAX_WAIT = 5     # max seconds to wait for the drone to settle, so constant drift can't make it wait forever
############################################

FEATURE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'features')

me = None
# Data shared between modules
S = {
    'img': None,          # this frame in BGR; None when video is not loaded
    'img_rgb': None,      # the same frame in RGB, for MediaPipe
    'img_stale': False,   # video frozen: no new frame for VIDEO_STALE_TIME s, so S['img'] is old and must not be used for gestures or faces
    'lines': [],          # text lines to show at the top left of this frame, added with overlay()
    'danger': False,      # front too close; set by alarm(), cleared on takeoff
    'max_forward': None,  # longest single forward move in a mission, in cm; longer moves are split, with a distance check before each part; set by tof
    'mission': None,      # name of the running mission
}

# ==================== Log file ====================
# Terminal messages often scroll by too fast during a real flight and are gone once the window closes. So the following is time-stamped and saved to logs/date_time.log:
#   every printed message, commands sent by ask() and their replies (with the wait in ms and any skipped replies), rc changes, key presses, missions starting and ending,
#   and the drone state once per second
log_file = None
log_lock = threading.Lock()

# Write to the log file only, not to the terminal
def write_log(text):
    if log_file is None:
        return
    now = time.time()
    with log_lock:
        try:
            log_file.write('%s.%03d %s\n' % (time.strftime('%H:%M:%S', time.localtime(now)), now % 1 * 1000, text))
            log_file.flush()
        except (OSError, ValueError):
            pass

# Also write everything printed to the log file
class LogTee:
    def __init__(self, stream, tag):
        self.stream = stream
        self.tag = tag
        self.buf = ''
        self.lock = threading.Lock()

    def write(self, text):
        self.stream.write(text)
        with self.lock:
            self.buf += text
            lines = self.buf.split('\n')
            self.buf = lines.pop()
        for line in lines:
            write_log(self.tag + line)
        return len(text)

    def flush(self):
        self.stream.flush()

    def __getattr__(self, name):  # attributes such as encoding and isatty come from the original stream
        return getattr(self.stream, name)

def start_log():
    global log_file
    if not LOG_DIR:
        return
    folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), LOG_DIR)
    path = os.path.join(folder, time.strftime('%Y%m%d_%H%M%S') + '.log')
    try:
        os.makedirs(folder, exist_ok=True)
        log_file = open(path, 'w', encoding='utf-8')
    except OSError as e:
        print('Could not create the log file (%s); no log this time' % e)
        return
    sys.stdout = LogTee(sys.stdout, '')
    sys.stderr = LogTee(sys.stderr, '[stderr] ')
    print('Log file: %s' % path)

def log_state():
    write_log('state ' + ' '.join('%s=%s' % (k, tello_state(k)) for k in
                             ('h', 'tof', 'bat', 'time', 'temph', 'vgx', 'vgy', 'vgz', 'yaw', 'pitch', 'roll')))

# ==================== Errors found before takeoff ====================
# Problems found while loading modules, checking settings, connecting and initializing are collected and listed together at the end, each with a fix
ERRORS = []  # each entry is (reason, fix)

def error(reason, fix):
    ERRORS.append((reason, fix))

def report_errors(connected):
    for i, (reason, fix) in enumerate(ERRORS, 1):
        lines = reason.split('\n')
        print('\n[Error %d] %s' % (i, lines[0]))
        for line in lines[1:]:
            print('         ' + line)
        for line in fix.split('\n'):
            print('    → ' + line)
    if connected:
        print('\n%d problem(s) found. The drone did not take off and the program ends. Fix them and run again' % len(ERRORS))
    else:
        print('\n%d problem(s) found. The program did not connect to the drone. Fix them and run again (python main.py --dry-run checks without connecting)'
              % len(ERRORS))

# A feature module raises this error when its setup fails; the framework lists the reason together with the fix
class FeatureError(Exception):
    def __init__(self, reason, fix):
        super().__init__(reason)
        self.reason = reason
        self.fix = fix

# ==================== Feature registration ====================
# Every module ends with a register() call that puts its functions into these hooks
HOOKS = ('setup', 'sense', 'control', 'after_control', 'before_step', 'alarm', 'draw', 'reset', 'cleanup', 'preview')
FEATURES = {}  # registered features: name → settings
loading_from = None  # module file being loaded; None means code pasted directly into main.py

def feature_source():
    return loading_from or 'the code pasted into main.py'

# priority: lower numbers run first; within one hook, a later function can override an earlier one, e.g. gesture 30 overrides face 20
#   give one number, or a dict to set each hook separately, e.g. {'sense': 0, 'draw': 100}; hooks not listed get 50
def register(name, needs=(), priority=50, actions=(), help='', **hooks):
    source = feature_source()
    if name in FEATURES:
        error("Feature '%s' is registered twice (%s, %s)" % (name, FEATURES[name]['source'], source),
              "A feature can exist only once: search main.py for register('%s' and delete the extra copy" % name)
        return
    unknown = [h for h in hooks if h not in HOOKS]
    if unknown:
        guesses = []
        for h in unknown:
            close = difflib.get_close_matches(h, HOOKS, n=1)
            guesses.append("'%s'%s" % (h, " (did you mean '%s'?)" % close[0] if close else ''))
        error("%s: register('%s', ...) has unknown hooks: %s" % (source, name, ', '.join(guesses)),
              'Rename them to one of these (the names left of the equals sign):\n' + ' '.join(HOOKS))
        return
    FEATURES[name] = {'name': name, 'source': source, 'needs': list(needs), 'priority': priority,
                      'actions': list(actions), 'help': help, 'hooks': hooks}

# Define an action triggered by a key or a typed command
#   key is a pygame key name such as '9' or 'z'; word is the command typed in text mode; text is the description
#   instant=False: run as a mission in a background thread; use this for every action that sends commands and waits for replies
#   instant=True: run directly in the main loop; only for short actions that send no commands, such as taking a photo
def action(key, word, text, fn, instant=False):
    return {'key': key, 'word': word, 'text': text, 'fn': fn, 'instant': instant}

def hook_priority(f, hook):
    p = f['priority']
    return p.get(hook, 50) if isinstance(p, dict) else p

# Seconds each hook took in this main-loop iteration, e.g. {'led.after_control': 1.02}; used to find the cause of a stall
hook_time = {}

# Call one hook of every feature in priority order
def call(hook, *args):
    timing = threading.current_thread() is threading.main_thread()  # time only the main loop, not the mission thread
    for f in sorted(FEATURES.values(), key=lambda f: hook_priority(f, hook)):
        fn = f['hooks'].get(hook)
        if fn:
            start = time.time()
            fn(*args)
            if timing:
                name = '%s.%s' % (f['name'], hook)
                hook_time[name] = hook_time.get(name, 0) + time.time() - start

def all_actions():
    return [a for f in FEATURES.values() for a in f['actions']]

# ==================== Tools for feature modules ====================
class MissionAborted(Exception):
    pass

# Whether a feature is loaded
def has(name):
    return name in FEATURES

# Add a line of text at the top left of the window; OpenCV can only draw ASCII text, so write it in English
# color is (blue, green, red), e.g. (0, 255, 0) is green, (0, 0, 255) is red, (0, 255, 255) is yellow
def overlay(text, color=(0, 255, 0)):
    S['lines'].append((text, color))

# Send a command and wait for its reply; returns the reply text, or None on timeout
# Doesn't use djitellopy's send_read_command: it waits 7 s when there is no reply and checks only every 0.1 s, which would stall the main loop
# djitellopy matches replies only by order and can't tell which command a reply belongs to, so expect checks the reply format:
#   expect is the start of the reply, such as 'tof', or a check function; replies that don't match are late replies to earlier commands and are skipped
# Skipped replies are written to the log with the wait time, so an unexpected reply format shows up in the log; pass a list as skipped to also collect them
def ask(cmd, timeout=ASK_TIMEOUT, expect=None, skipped=None):
    responses = me.get_own_udp_object()['responses']
    # Clear the list first. A late reply to the previous command left in it would be taken as the reply to this one
    if responses:
        write_log('Cleared late replies %s' % [r.decode('utf-8', errors='replace').strip() for r in list(responses)])
    responses.clear()
    seen = []  # replies skipped by this call
    reply = None
    start = time.time()
    me.send_command_without_return(cmd)
    while reply is None and time.time() - start < timeout:
        if not responses:
            time.sleep(0.005)
            continue
        r = responses.pop(0).decode('utf-8', errors='replace').strip()
        if expect is None or (r.startswith(expect) if isinstance(expect, str) else expect(r)):
            reply = r
        else:
            seen.append(r)
    note = ', skipped %s' % seen if seen else ''
    if reply is None:
        write_log('%s → no reply (waited %.1f s%s)' % (cmd, timeout, note))
    else:
        write_log('%s → %s (%d ms%s)' % (cmd, reply, (time.time() - start) * 1000, note))
    if skipped is not None:
        skipped += seen
    return reply

# Replies to action commands are only ok or an error message; action commands are e.g. takeoff, forward, cw, flip
def is_action_reply(reply):
    r = reply.lower()
    return r == 'ok' or r.startswith(('error', 'unknown', 'out of range'))

# Replies to query commands are numbers; query commands are e.g. speed?, battery?, sdk?
def is_number_reply(reply):
    try:
        float(reply)
        return True
    except ValueError:
        return False

# Check the battery before a mission action; returns False and prints why when it is below minimum % or unknown
#   what names the action, e.g. battery_ok(50, 'flip') prints "Battery 45% is below 50%, cannot flip"
def battery_ok(minimum, what):
    bat = tello_state('bat')
    if bat is None:
        print('Battery unknown, cannot %s; try again' % what)
        return False
    if bat < minimum:
        print('Battery %d%% is below %d%%, cannot %s' % (bat, minimum, what))
        return False
    return True

# Report a danger such as the front being too close: record the state and notify every feature, e.g. so the LED turns red; the caller decides whether to land
def alarm(text):
    S['danger'] = True
    print(text)
    call('alarm')

# ==================== Missions: actions that wait for a completion reply, run in a background thread ====================
mission_thread = None
abort = threading.Event()  # once set, the mission stops before its next step
mission_settled = False    # whether this mission has already waited for the drone to settle

def busy():
    return mission_thread is not None and mission_thread.is_alive()

# Run a long action in a background thread; if a mission is already running, do nothing and return False
def run_mission(name, fn):
    global mission_thread
    if busy():
        print('"%s" is still running, wait for it to finish' % S['mission'])
        return False
    abort.clear()
    S['mission'] = name
    write_log('Mission start: %s' % name)
    mission_thread = threading.Thread(target=mission_main, args=(name, fn), daemon=True)
    mission_thread.start()
    return True

def mission_main(name, fn):
    global mission_settled
    aborted = False
    try:
        # The Tello keeps using the last rc values it received, so send rc 0 first to stop it. Waiting to settle is left to step_once before the first move,
        # so missions that don't move, such as queries, don't wait for nothing
        mission_settled = False
        if me.is_flying:
            me.send_rc_control(0, 0, 0, 0)
        fn()
    except MissionAborted as e:
        print('Aborted "%s": %s' % (name, e))
        aborted = True
    except Exception as e:
        # A single command failed, e.g. it returned error: just show the error and keep hovering
        print('"%s" failed: %s' % (name, e))
    # When a mission is aborted, land once this step has stopped. Reasons to abort: q, open palm, front too close, front distance unavailable, quitting
    if (aborted or abort.is_set()) and me.is_flying:
        land_now()
    write_log('Mission end: %s' % name)
    S['mission'] = None
    try:
        call('reset')
    except Exception as e:
        print('reset failed:', e)

# Abort the running mission: set the abort flag and send stop, so the current action halts immediately and the drone hovers
def stop_mission():
    if abort.is_set():
        return
    abort.set()
    print('Aborting "%s", landing after it stops' % S['mission'])
    # Don't send stop while a takeoff or landing is running, also inside a mission: it must finish, and the stop's ok would be taken as its completion reply
    # After sending stop, don't wait for its reply, because the mission is waiting for its own reply;
    # it's fine if the mission takes this ok: it will think the step finished and notice the abort before the next step
    if watching not in ('takeoff', 'land'):
        me.send_command_without_return('stop')

# Request a landing: if a mission is running, abort it and let it land; otherwise land directly
# Uses in_air(): even if the recorded state is wrong (e.g. wrongly marked as landed), pressing q always lands
def request_land():
    if busy():
        if S['mission'] != 'land':
            stop_mission()
    elif in_air():
        print('Landing')
        run_mission('land', land_now)

# Stop moving and hover first, then land, for a smoother landing; called by the mission thread or when the program ends
# Takeoff and landing both go through move(): if the completion reply is lost, it judges by whether the drone moved, so it won't wrongly think the drone is still in the air or still on the ground
def land_now():
    try:
        me.send_rc_control(0, 0, 0, 0)  # stop all movement
        time.sleep(1)                    # hover 1 s to let the drone stabilize
        move('land', abortable=False)
        me.is_flying = False
    except Exception as e:
        print('Landing failed:', e)
        # The land command was rejected, but the drone is already on the ground, e.g. it landed by itself on low battery
        h = tello_state('h')
        if h is not None and h < GROUND_HEIGHT:
            me.is_flying = False

def takeoff_now():
    S['danger'] = False  # clear the front-too-close state on takeoff
    move('takeoff', timeout=TAKEOFF_TIMEOUT, abortable=False)
    me.is_flying = True
    # When takeoff finishes, a gesture already showing in front of the camera doesn't count; the same applies when combo or snail take off by themselves
    call('reset')

# Call from a mission that needs to fly: take off first if still on the ground
def ensure_flying():
    if not me.is_flying:
        takeoff_now()

# ==================== Use the state packet to tell whether the drone is in the air ====================
# me.is_flying is updated only when this program takes off or lands. The Tello can land by itself, e.g. after 15 s without a command or on low battery;
# then the program never sent land, me.is_flying is still True, and pressing e only prints "Already in the air"
# So also watch the motor running time in the state packet (time; SDK 3.0 user guide: Motor running time): it goes up by 1 each second while the motors spin and stops when they stop
motor_time = None          # last motor running time read, in seconds
motor_time_changed = None  # when it was last seen increasing; None = no motor spin seen since the program started

# Read a field of the state packet; returns None if the field is missing. Every state read goes through here
# djitellopy's getters such as me.get_height() raise an error when a field is missing (e.g. a state packet failed to parse), which would break the main loop or a mission
def tello_state(key):
    return me.get_current_state().get(key)

# Whether the motors have been spinning within the last SELF_LAND_TIME seconds; returns None if the state packet has no motor time, meaning unknown
def motors_running():
    global motor_time, motor_time_changed
    t = tello_state('time')
    if t is None:
        return None
    if motor_time is not None and t != motor_time:
        motor_time_changed = time.time()
    motor_time = t
    return motor_time_changed is not None and time.time() - motor_time_changed < SELF_LAND_TIME

# Used when landing and quitting to decide whether to land: in the air if the recorded state says so, or if the motors are spinning and the drone is off the ground
# The height condition excludes the first seconds after landing: the motors just stopped, so the motor time still counts as recently increasing
def in_air():
    h = tello_state('h')
    return me.is_flying or (motors_running() is True and h is not None and h >= GROUND_HEIGHT)

# Runs every main-loop iteration: when the drone has landed by itself, mark it as on the ground so it can take off again
def check_self_landed():
    running = motors_running()
    h = tello_state('h')
    # Not checked during a mission, which handles landing itself if it fails; also not checked when unknown (running is None)
    # The height must also be below GROUND_HEIGHT: when no state packets arrive, the motor time stops too, and looking at it alone would mistake a disconnect for a landing
    if me.is_flying and not busy() and running is False and h is not None and h < GROUND_HEIGHT:
        me.is_flying = False
        print('The drone landed by itself (it may have touched the ground, got no command for 15 s, or run low on battery); you can take off again')

low_battery_handled = False  # whether this flight has already landed for low battery

# Runs every main-loop iteration: land automatically, once per flight, when the battery drops below LOW_BATTERY in flight
def check_low_battery():
    global low_battery_handled
    bat = tello_state('bat')
    if not me.is_flying:
        low_battery_handled = False
    elif not low_battery_handled and bat is not None and bat < LOW_BATTERY:
        print('Battery at %d%%, below %d%%; landing automatically' % (bat, LOW_BATTERY))
        low_battery_handled = True
        request_land()

# One mission step: check for abort, call every feature's before_step (e.g. the LED changes, ToF measures), print the step, then send it with move() and confirm it finished
# A forward move longer than S['max_forward'] is split into parts, and before_step runs again before each part
def step(cmd):
    parts = cmd.split()
    limit = S['max_forward']
    if limit and parts[0] == 'forward' and int(parts[1]) > limit:
        dist = int(parts[1])
        n = math.ceil(dist / limit)
        for i in range(n):
            # split evenly into n parts, e.g. forward 120 becomes 40, 40, 40
            step_once('forward %d' % (dist // n + (1 if i < dist % n else 0)))
    else:
        step_once(cmd)

def step_once(cmd):
    global mission_settled
    if abort.is_set():
        raise MissionAborted('abort requested')
    # Before the first move of a mission, wait for the drone to settle; otherwise it starts with leftover speed from manual flight,
    # and move() would also mistake that leftover speed for the action having run
    if not mission_settled:
        wait_until_still()
        mission_settled = True
    call('before_step', cmd)
    if abort.is_set():  # requested while settling or during before_step
        raise MissionAborted('abort requested')
    print('Step: %s' % cmd)
    move(cmd)

# ==================== Confirm that an action finished ====================
# watching is the command move() is waiting on while the background watcher runs, None otherwise; moved records whether the drone moved during watching
watching = None
moved = False

# Difference between two angles in degrees, e.g. 350 and 10 differ by 20, not 340
def yaw_diff(a, b):
    return abs((a - b + 180) % 360 - 180)

# Current motion from the state packet: (speed, yaw, tilt), or None while a field is missing
#   speed is the fastest of the forward/back, left/right and up/down speeds; tilt is the larger of pitch and roll, in degrees
def motion():
    fields = [tello_state(k) for k in ('vgx', 'vgy', 'vgz', 'yaw', 'pitch', 'roll')]
    if None in fields:
        return None
    vgx, vgy, vgz, yaw, pitch, roll = fields
    return max(abs(vgx), abs(vgy), abs(vgz)), yaw, max(abs(pitch), abs(roll))

# Watch the drone in the background; moved becomes True as soon as it moves once during watching
# A separate thread is needed because the program is busy waiting for the completion reply and can't check the drone state at the same time
# yaw0 is the heading when the command was sent; if it was unknown (None), the first reading is used
def watch(yaw0):
    global moved
    run_len = 0  # how many readings in a row have shown movement
    last_motion = last_keepalive = time.time()  # last time movement was seen, last time rc 0 0 0 0 was sent
    yaw = yaw0
    while watching:
        m = motion()
        if m is None:
            run_len = 0  # a missing reading breaks the run
        else:
            speed, new_yaw, tilt = m
            if yaw0 is None:
                yaw0 = yaw = new_yaw
            if speed >= MOVED_SPEED or yaw_diff(new_yaw, yaw) > STILL_YAW:
                last_motion = time.time()
            yaw = new_yaw
            # Count only consecutive movement readings; a single still reading starts over
            run_len = run_len + 1 if speed >= MOVED_SPEED else 0
            if (run_len >= MOVED_SAMPLES                     # translation, e.g. forward
                    or speed >= FAST_SPEED                   # brief high speed, e.g. a flip
                    or yaw_diff(new_yaw, yaw0) >= MOVED_YAW  # rotating in place, e.g. cw
                    or tilt >= FLIP_ANGLE):                  # flip
                moved = True
        # The drone has been still for a while: either the command was lost on the way, or the action finished and its reply was lost; either way the drone is idle
        # Send rc 0 0 0 0 to keep it hovering, otherwise the Tello auto-lands after 15 s
        # rc gets no reply, so it can't be mistaken for this command's reply; it isn't sent while moving, so it won't interrupt a running action
        if time.time() - max(last_motion, last_keepalive) >= KEEPALIVE_INTERVAL:
            me.send_rc_control(0, 0, 0, 0)
            last_keepalive = time.time()
        time.sleep(0.1)  # check every 0.1 s, about the rate at which the Tello reports its state

# Wait for the drone to settle: until its speed is zero and its heading stops changing
def wait_until_still():
    deadline = time.time() + STILL_MAX_WAIT
    still_since = time.time()  # when it became still
    yaw = tello_state('yaw')
    while time.time() - still_since < STILL_TIME and time.time() < deadline:
        time.sleep(0.1)
        m = motion()
        if m is None:
            still_since = time.time()  # a missing reading doesn't count as still; restart the timer
            continue
        speed, new_yaw, _ = m
        if speed >= MOVED_SPEED or yaw is None or yaw_diff(new_yaw, yaw) > STILL_YAW:
            still_since = time.time()  # the drone moved again; restart the timer
        yaw = new_yaw

# Send an action command and return only after confirming the drone finished it
# Messages can be lost: if the command is lost on the way out, the drone stays put and the command should be resent; if the reply is lost on the way back, the drone already did the action and resending would make it do it again
# The computer only knows it got no ok, so it first checks whether the drone moved before deciding to resend
# abortable=False is for takeoff and landing: they must finish even when an abort is requested, because the drone must finish taking off before it can land, and landing is itself the result of aborting
def move(cmd, timeout=MOVE_TIMEOUT, abortable=True):
    global watching, moved
    skipped = []  # replies received while waiting that were neither ok nor an error; printed together if every try fails, to show an unexpected reply format
    for attempt in range(1, MOVE_MAX_TRIES + 1):
        if abortable and abort.is_set():
            raise MissionAborted('abort requested')
        if attempt > 1:
            print('%s: the drone did not move, the command was probably lost; resending (retry %d)' % (cmd, attempt - 1))

        # Start the watcher thread in the background, running alongside the wait below
        watching, moved = cmd, False
        watch_thread = threading.Thread(target=watch, args=(tello_state('yaw'),), daemon=True)
        watch_thread.start()

        # Send the command and wait up to timeout seconds for the drone's completion reply; stop watching once there is a result
        # Only ok or an error message is accepted; expansion board replies such as led ok or tof 481, and late query replies, are never taken as a completion reply
        try:
            response = ask(cmd, timeout, expect=is_action_reply, skipped=skipped)
        finally:
            watching = None
            watch_thread.join()

        # Case 1: got the completion reply; the action is done
        if response is not None and response.lower() == 'ok':
            return

        # Case 2: got an error message; the Tello rejected the command
        if response is not None:
            raise TelloException('%s failed: %s' % (cmd, response))

        # Case 3: no completion reply, but the drone moved while watching: the command arrived and ran, and the reply was lost on the way back
        # Resending would make the drone do it twice, so wait for it to settle and go on to the next step
        if moved:
            wait_until_still()
            print('%s: the completion reply did not come back, but the drone did move; going on to the next step' % cmd)
            return

        # Case 4: no completion reply and no movement at all: the command was lost on the way out; the drone is still in place, so resend it in the next round

    # No response after MOVE_MAX_TRIES sends: treat it as an abort if one was requested while waiting, otherwise as a lost connection
    if abortable and abort.is_set():
        raise MissionAborted('abort requested')
    raise TelloException('%s got no response after %d sends%s' % (cmd, MOVE_MAX_TRIES,
                                                  ' (unrecognized replies received meanwhile: %s)' % skipped if skipped else ''))

# ==================== Paste feature modules here ====================
# Paste the whole content of features/xxx.py below this line, in any order; don't also list pasted modules in LOAD


# ==================== End of feature modules ====================

# Import names of the packages in requirements.txt
REQUIRED_PACKAGES = ('cv2', 'mediapipe', 'numpy', 'pygame', 'djitellopy', 'av', 'matplotlib')

# djitellopy needs opencv-python and mediapipe needs opencv-contrib-python. Both install into the same cv2 folder and overwrite each other's files
# Matching versions are fine; upgrading or removing only one of them can break cv2. Headless versions have no window support, so cv2.imshow fails
# Only print a hint and don't block takeoff: cv2 may still work, and you may not be able to go online and reinstall right then
def check_opencv_packages():
    from importlib.metadata import version, PackageNotFoundError
    found = {}
    for p in ('opencv-python', 'opencv-contrib-python', 'opencv-python-headless', 'opencv-contrib-python-headless'):
        try:
            found[p] = version(p)
        except PackageNotFoundError:
            pass
    headless = [p for p in found if p.endswith('headless')]
    if len(set(found.values())) > 1 or headless:
        print('[Note] Conflicting OpenCV packages: %s' % ', '.join('%s %s' % kv for kv in found.items()))
        print('       These packages share one cv2 folder and must have the same version%s. When online, run in a terminal:'
              % ('; also, headless versions have no window support' if headless else ''))
        if headless:
            print('       pip uninstall -y %s' % ' '.join(headless))
        print('       pip install --force-reinstall --no-deps opencv-python==4.11.0.86 opencv-contrib-python==4.11.0.86')

# ==================== Name conflict check ====================
# All modules share main.py's global scope: when a name is reused, the later one silently replaces the earlier one, and odd problems only show up in flight
# For example, ask = 1 in a module breaks the framework's ask(). So before loading, collect the top-level names of every module and compare them with the framework and the other modules
# name → (who defined it, kind, feature name); kind is 'def' (function, class, variable), 'const' (parameter: ALL CAPS, assigned a number or string) or 'import'
NAME_OWNERS = {}

def top_names(body):
    found = {}
    for node in body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            found[node.name] = 'def'
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            for a in node.names:
                found[a.asname or a.name.split('.')[0]] = 'import'
        elif isinstance(node, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
            constant = isinstance(node, ast.Assign) and isinstance(node.value, ast.Constant)
            for target in node.targets if isinstance(node, ast.Assign) else [node.target]:
                # Only ALL-CAPS names count as parameters; lowercase ones like running = True or me = None are the program's own variables
                found.update((n.id, 'const' if constant and n.id.isupper() else 'def')
                             for n in ast.walk(target) if isinstance(n, ast.Name))
        elif isinstance(node, (ast.If, ast.Try, ast.For, ast.While, ast.With)):
            for part in [node.body, getattr(node, 'orelse', []), getattr(node, 'finalbody', [])]:
                found.update(top_names(part))
            for handler in getattr(node, 'handlers', []):
                found.update(top_names(handler.body))
    return found

# Register the names defined by owner; a clash with the framework or an earlier module is recorded as an error; returns True if there is no conflict
#   Different modules importing the same package is not a conflict, e.g. both write import cv2
#   A module may change the framework's parameters (assigned a number or string, e.g. KEY_SPEED = 50); only a note is printed, e.g. for a "slow mode" feature
#   Changing other framework variables with global inside a function is also a conflict, e.g. global running
def claim_names(owner, tree, feature='myfeat'):
    ok = True
    for name, kind in top_names(tree.body).items():
        prev = NAME_OWNERS.get(name)
        if prev is None:
            NAME_OWNERS[name] = (owner, kind, feature)
        elif prev[0] == 'main.py' and prev[1] == 'const' and kind == 'const':
            print('[Note] %s changes the main.py parameter %s' % (owner, name))
        elif kind != 'import' or prev[1] != 'import':
            # Rename on the side whose name doesn't start with its own feature name, e.g. if a pasted module uses gesture_active, change the pasted module
            fix_owner, fix_feature = owner, feature
            if name.lower().startswith(feature.lower() + '_') and prev[0] != 'main.py':
                fix_owner, fix_feature = prev[0], prev[2]
            error('%s: the name %s clashes with %s' % (owner, name, prev[0]),
                  'All modules share one global scope; when a name is reused, the later one replaces the earlier one and odd problems show up only in flight\n'
                  'In %s, rename every %s to a name starting with the feature name, e.g. %s_%s' % (fix_owner, name, fix_feature, name.lower()))
            ok = False
    if owner != 'main.py':
        for name in sorted({n for node in ast.walk(tree) if isinstance(node, ast.Global) for n in node.names}):
            prev = NAME_OWNERS.get(name)
            if prev and prev[0] == 'main.py' and prev[1] != 'const':
                error('%s uses global to change %s in main.py' % (owner, name),
                      'The framework itself uses this variable, and changing it breaks the framework; use your own variable, named with the feature name first')
                ok = False
    return ok

# Register the framework and the modules pasted into main.py; pasted code is split at each register(...) and checked one module at a time
def claim_pasted_names():
    with open(os.path.abspath(__file__), encoding='utf-8') as f:
        lines = f.read().split('\n')
    start = next((i for i, l in enumerate(lines) if l.startswith('# ==================== Paste feature modules here')), None)
    end = next((i for i, l in enumerate(lines) if l.startswith('# ==================== End of feature modules')), None)
    if start is None or end is None or end < start:
        claim_names('main.py', ast.parse('\n'.join(lines)))  # the markers were edited away; treat the whole file as the framework
        return
    claim_names('main.py', ast.parse('\n'.join(lines[:start] + lines[end + 1:])))
    body = []
    for node in ast.parse('\n'.join(lines[start + 1:end])).body:
        body.append(node)
        call = node.value if isinstance(node, ast.Expr) else None
        if (isinstance(call, ast.Call) and getattr(call.func, 'id', None) == 'register' and call.args
                and isinstance(call.args[0], ast.Constant)):
            claim_names("'%s' pasted into main.py" % call.args[0].value, ast.Module(body=body, type_ignores=[]),
                        call.args[0].value)
            body = []
    if body:
        claim_names('code pasted into main.py', ast.Module(body=body, type_ignores=[]))

# Load the modules in LOAD: run each module file in main.py's global scope, the same as pasting it above
def load_features():
    global loading_from
    available = sorted(f[:-3] for f in os.listdir(FEATURE_DIR) if f.endswith('.py') and f != 'template.py')
    seen = set()
    for name in LOAD:
        if name in seen:
            error("'%s' is listed twice in LOAD" % name, "Remove the extra one: LOAD = %s" % list(dict.fromkeys(LOAD)))
            continue
        seen.add(name)
        if name in FEATURES:
            error("'%s' is already pasted into main.py and also listed in LOAD" % name,
                  "Pick one: remove '%s' from LOAD, or delete the pasted %s section from main.py" % (name, name))
            continue
        path = os.path.join(FEATURE_DIR, name + '.py')
        rel = 'features/%s.py' % name
        if not os.path.isfile(path):
            close = difflib.get_close_matches(name, available, n=1)
            error("Feature module '%s' not found (%s does not exist)" % (name, rel),
                  ("Did you mean '%s'?\n" % close[0] if close else '') + 'Available modules: ' + ' '.join(available))
            continue
        # Always specify utf-8; the Windows default encoding (such as cp950) misreads non-ASCII characters
        with open(path, encoding='utf-8') as f:
            source = f.read()
        loading_from = rel
        try:
            # Pass the file name to compile so errors show the line number in features/xxx.py
            code = compile(source, path, 'exec')
            # Don't run it if a name clashes with the framework or another module: running it would replace framework functions, and even the error message might fail to print
            if claim_names(rel, ast.parse(source), name):
                exec(code, globals())
        except SyntaxError as e:
            error('%s line %s: syntax error: %s\n%s' % (rel, e.lineno, e.msg, (e.text or '').rstrip()),
                  'Check this line and the one before it: are brackets and quotes paired, is there a colon after if / def / for?\n'
                  'Is the indentation aligned? (the same number of spaces at each level, no tabs mixed in)')
        except ImportError as e:
            # Only a missing top-level package counts as not installed; a mistyped submodule or an error inside a package is shown as the original error
            top = (e.name or '').split('.')[0]
            if isinstance(e, ModuleNotFoundError) and top and importlib.util.find_spec(top) is None:
                install = 'pip install -r requirements.txt, in the project folder' if top in REQUIRED_PACKAGES else 'pip install %s' % top
                error('%s needs the package %s, which is not installed' % (rel, top),
                      'Run in a terminal: %s\n' % install +
                      'If it is already installed, make sure you run in the tello environment (conda activate tello, or pick tello at the bottom right of VS Code)')
            else:
                error('%s failed to load (%s: %s)' % (rel, type(e).__name__, e),
                      'Check the import name for typos; if the package itself fails, reinstall the versions listed under "Installation" in the README')
        except Exception as e:
            frames = [fr for fr in traceback.extract_tb(e.__traceback__) if fr.filename == path]
            where = 'line %d: %s' % (frames[-1].lineno, frames[-1].line) if frames else ''
            if isinstance(e, AssertionError):
                fix = 'A parameter is out of range: fix the parameter at the top of this module as the error message says'
            elif isinstance(e, NameError):
                fix = 'A name is mistyped, or something from another module is used without loading that module'
            else:
                fix = 'Fix this line as the error message says'
            error('%s failed to load (%s: %s)\n%s' % (rel, type(e).__name__, e, where), fix)
        finally:
            loading_from = None

# Built-in keys of key mode: action → pygame key name; the menu and the conflict check follow this table
BUILTIN_KEYS = {'take off': 'e', 'land': 'q', 'quit': 'ESCAPE',
                'forward': 'UP', 'back': 'DOWN', 'left': 'LEFT', 'right': 'RIGHT',
                'up': 'w', 'down': 's', 'turn left': 'a', 'turn right': 'd'}
# Built-in commands of text mode; the help shows the first word of each
TAKEOFF_WORDS = ('t', 'takeoff')
LAND_WORDS = ('l', 'land')
QUIT_WORDS = ('q', 'quit', 'exit', 'end')
HELP_WORDS = ('h', 'help')

# Keys and commands reserved by the framework; feature modules can't use them
RESERVED_KEYS = {k: action for action, k in BUILTIN_KEYS.items()}
RESERVED_WORDS = {**dict.fromkeys(TAKEOFF_WORDS, 'take off'), **dict.fromkeys(LAND_WORDS, 'land'),
                  **dict.fromkeys(QUIT_WORDS, 'quit'), **dict.fromkeys(HELP_WORDS, 'help')}
# In text mode, commands starting with these words are sent as SDK (software development kit) action commands, e.g. forward 50, cw 90
SDK_MOVES = ('forward', 'back', 'left', 'right', 'up', 'down', 'cw', 'ccw', 'flip')

# Pre-takeoff check: missing required features, key or command conflicts
def check_features():
    # Missing required features: one message per missing feature
    missing = {}
    for name, f in FEATURES.items():
        for need in f['needs']:
            if need not in FEATURES:
                missing.setdefault(need, []).append(name)
    for need, users in missing.items():
        error('%s: %s must be loaded first' % (', '.join("'%s'" % u for u in users), "'%s'" % need),
              "Add '%s' to LOAD, e.g. LOAD = %s\n" % (need, list(dict.fromkeys(LOAD)) + [need]) +
              'or paste the whole features/%s.py into the "Paste feature modules here" section of main.py' % need)

    acts = [(name, a) for name, f in FEATURES.items() for a in f['actions']]
    if INPUT_MODE == 'key':
        check_keys(acts)
    elif INPUT_MODE == 'text':
        check_words(acts)

# Hint for a key name that pygame doesn't have
def key_hint(k):
    if hasattr(pygame, 'K_' + k.lower()):
        return "did you mean '%s'? Letter keys are lowercase" % k.lower()
    if hasattr(pygame, 'K_' + k.upper()):
        return "did you mean '%s'? Special keys are uppercase" % k.upper()
    return "letter keys are lowercase ('z'), number keys are '0' to '9', special keys are uppercase ('SPACE', 'RETURN', 'TAB')"

def check_keys(acts):
    seen = {}  # built-in key → action
    for action, k in BUILTIN_KEYS.items():
        if not hasattr(pygame, 'K_' + k):
            error("Built-in key '%s' (%s) does not exist (pygame has no K_%s)" % (k, action, k),
                  'In BUILTIN_KEYS in main.py: ' + key_hint(k))
        elif k in seen:
            error("Built-in actions '%s' and '%s' both use key '%s'" % (seen[k], action, k),
                  'In BUILTIN_KEYS in main.py, give each action its own key')
        seen[k] = action
    used = {}      # key → (feature, action description)
    problems = []  # each entry is (reason, feature, key)
    for name, a in acts:
        k = a['key']
        if not hasattr(pygame, 'K_' + k):
            error("'%s' (%s) uses key '%s', which does not exist (pygame has no K_%s)" % (name, a['text'], k, k),
                  "In %s, change action('%s', ...): %s" % (FEATURES[name]['source'], k, key_hint(k)))
        elif k in RESERVED_KEYS:
            problems.append(("'%s' (%s) uses key '%s', which is the framework's %s key" % (name, a['text'], k, RESERVED_KEYS[k]), name, k))
        elif k in used:
            other, other_text = used[k]
            problems.append(("'%s' (%s) and '%s' (%s) both use key '%s'" % (other, other_text, name, a['text'], k), name, k))
        else:
            used[k] = (name, a['text'])
    free = [k for k in '1234567890abcdefghijklmnopqrstuvwxyz' if k not in RESERVED_KEYS and k not in used]
    for reason, name, k in problems:
        error(reason, "In %s, change '%s' in action('%s', ...) to an unused key\nUnused keys: %s"
              % (FEATURES[name]['source'], k, k, ' '.join(free)))

def check_words(acts):
    used = {}  # command → (feature, action description)
    for name, a in acts:
        w = a['word']
        if w in RESERVED_WORDS or w in SDK_MOVES:
            meaning = RESERVED_WORDS.get(w, 'SDK action')
            error("'%s' (%s) uses the command '%s', which is the framework's %s command" % (name, a['text'], w, meaning),
                  "In %s, replace '%s' in action(..., '%s', ...) with another word" % (FEATURES[name]['source'], w, w))
        elif w in used:
            other, other_text = used[w]
            error("'%s' (%s) and '%s' (%s) both use the command '%s'" % (other, other_text, name, a['text'], w),
                  "In %s, replace '%s' in action(..., '%s', ...) with another word" % (FEATURES[name]['source'], w, w))
        else:
            used[w] = (name, a['text'])

# After connecting, run every feature's setup in priority order; on failure record the reason and the fix
def run_setups():
    for f in sorted(FEATURES.values(), key=lambda f: hook_priority(f, 'setup')):
        fn = f['hooks'].get('setup')
        if not fn:
            continue
        try:
            fn()
        except FeatureError as e:
            error("'%s' failed to initialize: %s" % (f['name'], e.reason), e.fix)
        except Exception as e:
            error("'%s' failed to initialize (%s: %s)" % (f['name'], type(e).__name__, e),
                  'Find the cause from the error message; if this feature is not needed, remove %s from LOAD and you can fly' % f['name'])

def print_menu():
    print('Features: %s' % ' '.join(FEATURES))
    if INPUT_MODE == 'key':
        k = BUILTIN_KEYS
        print('Controls (press keys in the pygame window):')
        print('  %s take off   %s land (during a mission: abort and land)   %s quit' % (k['take off'], k['land'], k['quit']))
        print('  %s/%s/%s/%s forward/back/left/right   %s/%s up/down   %s/%s turn left/right'
              % (k['forward'], k['back'], k['left'], k['right'], k['up'], k['down'], k['turn left'], k['turn right']))
        for a in all_actions():
            print('  %-6s %s' % (a['key'], a['text']))
    else:
        print('Controls (type a command and press Enter):')
        print('  %s take off   %s land (during a mission: abort and land)   %s quit   %s show this help'
              % (TAKEOFF_WORDS[0], LAND_WORDS[0], QUIT_WORDS[0], HELP_WORDS[0]))
        print('  SDK action commands such as forward 50 or cw 90 run as missions')
        for a in all_actions():
            print('  %-6s %s' % (a['word'], a['text']))
    for f in FEATURES.values():
        if f['help']:
            print('  ' + f['help'])

# ==================== Input ====================
running = True

def builtin_takeoff():
    if me.is_flying:
        print('Already in the air (if the drone actually landed by itself, the program notices in about %d s; take off again after that)' % SELF_LAND_TIME)
    else:
        run_mission('takeoff', takeoff_now)

def trigger(a):
    if a['instant']:
        try:
            a['fn']()
        except Exception as e:
            print('"%s" failed: %s' % (a['text'], e))
    else:
        run_mission(a['word'], a['fn'])

# Record the keys pressed between the previous iteration and this one. kp.getKey() only checks whether a key is held right now,
# so a quick tap can be missed when frame processing is slow; key-down events are therefore also taken from pygame's event queue
key_downs = set()
def collect_key_downs():
    global key_downs
    try:
        key_downs = {e.key for e in pygame.event.get(pygame.KEYDOWN)}
    except pygame.error:
        key_downs = set()  # when the simulator presses keys with --keys there is no pygame window, so no events

# A key counts once when it is down this iteration and was not down the previous one; holding it doesn't repeat. Each press is logged
key_prev = {}
def pressed(key):
    down = kp.getKey(key)
    was = key_prev.get(key, False)
    key_prev[key] = down
    hit = (down and not was) or getattr(pygame, 'K_' + key) in key_downs
    if hit:
        write_log('Pressed %s' % key)
    return hit

# Key mode: read the keyboard and return four speeds [left/right, forward/back, up/down, yaw], range -100 to 100
def read_keys():
    global running
    collect_key_downs()  # must run before kp.getKey, because getKey empties the event queue
    def held(action):    # whether the built-in key of this action is held down
        return kp.getKey(BUILTIN_KEYS[action])
    lr, fb, ud, yv = 0, 0, 0, 0                  # no key held: all four speeds are 0 and the drone hovers
    if held('left'): lr = -KEY_SPEED             # negative left/right value: the drone moves left
    elif held('right'): lr = KEY_SPEED           # positive left/right value: the drone moves right
    if held('forward'): fb = KEY_SPEED           # positive forward/back value: the drone moves forward
    elif held('back'): fb = -KEY_SPEED           # negative forward/back value: the drone moves back
    if held('up'): ud = KEY_SPEED                # positive up/down value: the drone rises
    elif held('down'): ud = -KEY_SPEED           # negative up/down value: the drone descends
    if held('turn left'): yv = -KEY_YAW_SPEED    # negative yaw value: the drone turns left
    elif held('turn right'): yv = KEY_YAW_SPEED  # positive yaw value: the drone turns right

    if pressed(BUILTIN_KEYS['take off']): builtin_takeoff()
    if pressed(BUILTIN_KEYS['land']): request_land()
    if pressed(BUILTIN_KEYS['quit']): running = False
    for a in all_actions():
        if pressed(a['key']):
            trigger(a)
    return [lr, fb, ud, yv]

# Text mode: input() blocks until Enter, which would freeze the window inside the main loop, so a separate thread reads input and puts each command in a queue
text_queue = queue.Queue()
def text_reader():
    while True:
        try:
            line = input()
        except EOFError:
            # No more input to read (e.g. Ctrl+Z then Enter); quit, the same as typing a quit command
            text_queue.put(QUIT_WORDS[0])
            return
        text_queue.put(line)

def handle_text(line):
    global running
    cmd = line.strip().lower()
    if not cmd:
        return
    if cmd in QUIT_WORDS:
        running = False
    elif cmd in TAKEOFF_WORDS:
        builtin_takeoff()
    elif cmd in LAND_WORDS:
        request_land()
    elif cmd in HELP_WORDS:
        print_menu()
    elif cmd.split()[0] in SDK_MOVES:
        # Check the format first: moves and rotations need an integer after them, flip needs one of l, r, f, b
        parts = cmd.split()
        if parts[0] == 'flip':
            valid = len(parts) == 2 and parts[1] in ('l', 'r', 'f', 'b')
        else:
            valid = len(parts) == 2 and parts[1].isdigit()
        if not valid:
            print('Bad command format: %s (e.g. forward 50, cw 90, flip f)' % cmd)
            return
        run_mission(cmd, lambda: step(cmd))
    else:
        for a in all_actions():
            if a['word'] == cmd:
                trigger(a)
                return
        print('Unknown command: %s (type h for help)' % cmd)

# Commands typed during a mission are queued and run in order when it finishes
# Land, quit and help, plus instant actions that don't move the drone such as photo and path, are handled right away
TEXT_NOW = LAND_WORDS + QUIT_WORDS + HELP_WORDS
text_pending = collections.deque()

def is_instant_word(cmd):
    return any(a['instant'] and a['word'] == cmd for a in all_actions())

def read_text():
    while not text_queue.empty():
        line = text_queue.get()
        cmd = line.strip().lower()
        if cmd in TEXT_NOW or is_instant_word(cmd):
            # Not queued: handled right away even if commands are waiting; landing also cancels the queued commands
            if cmd in LAND_WORDS and text_pending:
                print('Cancelled %d queued command(s)' % len(text_pending))
                text_pending.clear()
            handle_text(line)
        else:
            text_pending.append(line)
    while text_pending and not busy():
        handle_text(text_pending.popleft())
    return [0, 0, 0, 0]  # text mode has no manual movement, so send rc 0 0 0 0 to hover, which also keeps the Tello from auto-landing after 15 s without commands

# ==================== Main program ====================
def main_loop():
    last_rc = None       # last rc written to the log; logged only when it changes
    last_state_log = 0   # last time the drone state was written to the log
    while running:
        loop_start = time.time()
        hook_time.clear()
        S['lines'] = []
        call('sense')  # runs every iteration: read the frame, detect gestures, etc.
        start = time.time()
        vals = read_keys() if INPUT_MODE == 'key' else read_text()  # read input as four speeds [left/right, forward/back, up/down, yaw]
        hook_time['input'] = time.time() - start
        if not running:
            break
        check_self_landed()  # if the drone landed by itself, mark it as on the ground so it can take off again

        # Each feature adjusts vals in priority order: face 20, gesture 30, ToF 90
        if me.is_flying and not busy():  # only when the drone is in the air and no mission is running
            call('control', vals)
        # No rc during a mission, so it won't compete with the mission's commands for replies; the Tello also ignores rc while executing an action
        if not busy():  # whenever no mission is running, even on the ground
            # Send the speeds before after_control: the LED waits for the expansion board's reply, so doing it afterwards means the drone already has this iteration's speeds while waiting
            me.send_rc_control(vals[0], vals[1], vals[2], vals[3])  # send the four speeds to the drone
            if vals != last_rc:
                write_log('rc %d %d %d %d' % tuple(vals))
                last_rc = list(vals)
            call('after_control', vals)  # e.g. the LED switches arrows according to the final vals
        else:
            last_rc = None  # always log the first rc after a mission

        check_low_battery()  # land automatically when the battery is low

        if time.time() - last_state_log >= 1:
            last_state_log = time.time()
            log_state()

        if S['img'] is not None:
            call('draw', S['img'])  # draw boxes and text; video shows the window last

        # During a main-loop stall new speeds can't be sent and the drone keeps flying at the last speed it got, so print a warning naming the cause
        took = time.time() - loop_start
        if took > LOOP_STALL_WARN and me.is_flying and not busy():
            slowest = max(hook_time, key=hook_time.get)
            print('Main loop stalled %.1f s; the slowest was %s (%.1f s); meanwhile the drone kept its last speed'
                  % (took, slowest, hook_time[slowest]))
        time.sleep(LOOP_INTERVAL)

# Quit: abort the mission, wait for the mission thread to end, land if still flying, then let each feature clean up
# The mission thread is a daemon thread; if the program exits without waiting for it, the drone would be left in mid-air
def shutdown():
    if busy():
        if S['mission'] != 'land':  # if it is landing, just wait for the landing to finish; no need to abort
            stop_mission()
        print('Waiting for "%s" to finish…' % S['mission'])
        mission_thread.join()
    # Uses in_air(): even if the recorded state is wrong, quitting always lands
    # If in_air() itself fails (e.g. a module overwrote a name it uses), fall back to me.is_flying; an error must never skip the landing
    try:
        airborne = in_air()
    except Exception as e:
        print('Error while checking whether the drone is in the air (%s); using the recorded state instead' % e)
        airborne = me.is_flying
    if airborne:
        land_now()
    for name, f in FEATURES.items():
        fn = f['hooks'].get('cleanup')
        if fn:
            try:
                fn()
            except Exception as e:
                print('%s cleanup failed: %s' % (name, e))
    try:
        me.end()
    except Exception:
        pass

def main():
    global me, LOAD, INPUT_MODE
    for arg in sys.argv[1:]:
        if arg.startswith('--load='):
            LOAD = [n for n in arg[len('--load='):].split(',') if n]
        elif arg.startswith('--input='):
            INPUT_MODE = arg[len('--input='):]
        elif arg != '--dry-run':
            close = difflib.get_close_matches(arg.split('=')[0], ['--load', '--input', '--dry-run'], n=1)
            error("Unknown argument '%s'" % arg,
                  ("Did you mean '%s'?\n" % close[0] if close else '') +
                  'Available arguments: --load=module,module, --input=key or --input=text, --dry-run')
    if INPUT_MODE not in ('key', 'text'):
        error("INPUT_MODE is '%s'; it must be 'key' or 'text'" % INPUT_MODE,
              "Change INPUT_MODE at the top of main.py, or add --input=key or --input=text when running\n"
              "'key' = press keys in the pygame window, 'text' = type commands in the terminal")
    # Modules pasted into main.py are already registered, with their problems recorded in ERRORS; load the modules in LOAD here, then check everything together
    check_opencv_packages()
    claim_pasted_names()
    load_features()
    check_features()
    if ERRORS:
        report_errors(connected=False)
        return
    print_menu()
    if '--dry-run' in sys.argv:
        call('preview')
        return

    start_log()
    write_log('Features: %s, input mode: %s' % (' '.join(FEATURES), INPUT_MODE))
    if INPUT_MODE == 'key':
        kp.init()
    Tello.LOGGER.setLevel(logging.WARNING)  # silence the endless rc 0 0 0 0 messages
    print('Connecting... (if it fails, the reason is shown after about 20 s)')
    try:
        me = Tello()
        me.connect()
    except Exception as e:
        error('Cannot connect to the drone (%s: %s)' % (type(e).__name__, e),
              '1. Connect the computer to the Wi-Fi of the drone, TELLO-xxxxxx or RMTT-xxxxxx\n'
              '2. The drone must be on, with its light blinking; if it was just turned on, wait 10 s and try again\n'
              '3. Close other programs connected to the drone (another main.py, the Tello app, the simulator); only one can connect at a time\n'
              '4. If it still fails, restart the drone')
        report_errors(connected=False)
        return
    print('Battery: %s%%' % tello_state('bat'))
    try:
        run_setups()
        if ERRORS:
            report_errors(connected=True)
            return
        if INPUT_MODE == 'text':
            threading.Thread(target=text_reader, daemon=True).start()
        main_loop()
    except KeyboardInterrupt:
        print('\n KeyboardInterrupt\n')
    except Exception:
        traceback.print_exc()
    finally:
        shutdown()

if __name__ == '__main__':
    main()
