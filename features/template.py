# ==================== Feature: template; copy this file to write a new feature ====================
# Rules:
#   1. Start every parameter, variable and function name with the feature name, e.g. MYFEAT_SPEED, myfeat_draw
#      All modules share main.py's global scope; a name without the feature name may clash with another module, and the one loaded later replaces the earlier one
#      At startup the program checks this: a top-level name that clashes with main.py or another module, or a main.py variable changed with global, is listed as an error and the drone doesn't take off
#      Assigning a number or string to a main.py parameter, e.g. KEY_SPEED = 30, is allowed and only prints a note
#   2. No need to import main.py; these tools can be used directly:
#        me                 the Tello object
#        S                  shared data, e.g. S['img'] is the BGR frame, S['danger'] means the front is too close, S['mission'] is the running mission
#                           when S['img_stale'] is True the video is frozen and S['img'] is an old frame; don't use it to decide how to fly
#        tello_state(key)   read the drone state, e.g. tello_state('h') is the height (cm), tello_state('bat') the battery; returns None if the field is missing
#        write_log(text)    write to the log file (logs folder) only, not the terminal
#        ask(cmd, timeout, expect)  send a command and wait for its reply; returns the reply text, or None on timeout
#                           expect is the start of the reply, e.g. 'tof', or a check function; replies that don't match are taken as late replies to other commands and skipped
#        battery_ok(minimum, what)  check the battery before a mission action, e.g. battery_ok(50, 'flip'); returns False and prints why when it is too low or unknown
#        step(cmd)          send one action command in a mission, e.g. 'forward 50', and return after confirming it finished
#        ensure_flying()    in a mission, take off first if still on the ground
#        land_now()         land, in a mission
#        request_land()     request a landing from the main loop; aborts the mission first if one is running
#        alarm(text)        report a danger: sets S['danger'] and calls every feature's alarm hook
#        overlay(text)      add a line of text at the top left of the window, English only
#        busy()             whether a mission is running
#        has(name)          whether a feature is loaded
#        action(key, word, text, fn, instant=False)  define an action triggered by a key or a typed command
#   3. Import the packages you use at the top of the module yourself, e.g. import cv2
#   4. Finish with a register() call; hooks you don't need can be left out

# ---- Parameters ----
MYFEAT_VALUE = 10

# ---- Hooks, all optional ----

# Runs once after connecting: load models, open streams, set the initial lights
# If the feature can't work, e.g. the hardware doesn't reply, raise FeatureError('reason', 'fix'); the drone won't take off and both texts are shown
def myfeat_setup():
    pass

# Runs every main-loop iteration, whether flying or not and whether a mission is running or not: read frames, detect things
def myfeat_sense():
    pass

# Runs every iteration in flight when no mission is running: modify vals = [left/right, forward/back, up/down, yaw], range -100 to 100
# Runs in ascending priority order, and later ones can override earlier results, e.g. face 20, gesture 30, ToF 90
def myfeat_control(vals):
    pass

# Runs after rc is sent when no mission is running: vals are the values sent this iteration, e.g. the LED switches arrows by them
# Being after rc, the drone already has this iteration's speeds while this waits for the expansion board's reply
def myfeat_after_control(vals):
    pass

# Runs before each mission step is sent; cmd is e.g. 'forward 40' or 'cw 90'
# To block this step, raise MissionAborted('reason'); the mission aborts and the drone lands
def myfeat_before_step(cmd):
    pass

# Runs when a feature calls alarm(), e.g. ToF finds the front too close
def myfeat_alarm():
    pass

# Runs every frame when there is video: draw on img or add text with overlay(); video has priority 100 and shows the window last
def myfeat_draw(img):
    pass

# Runs after takeoff and after every mission: reset state such as timers and errors
def myfeat_reset():
    pass

# Runs when the program ends: release resources
def myfeat_cleanup():
    pass

# Called by python main.py --dry-run: no connection; print a preview, e.g. the snail path map
def myfeat_preview():
    pass

# ---- Actions triggered by keys or commands ----
def myfeat_do():
    ensure_flying()
    step('up %d' % (MYFEAT_VALUE * 2))

register('myfeat',
         needs=[],                # features that must be loaded first, e.g. ['video']
         priority=50,             # or {'control': 40, 'draw': 60}
         actions=[action('m', 'myfeat', 'template action: rise', myfeat_do)],
         help='',                 # extra help text, printed below the key list
         setup=myfeat_setup, sense=myfeat_sense, control=myfeat_control,
         after_control=myfeat_after_control, before_step=myfeat_before_step,
         alarm=myfeat_alarm, draw=myfeat_draw, reset=myfeat_reset,
         cleanup=myfeat_cleanup, preview=myfeat_preview)
# ==================== End of template ====================
