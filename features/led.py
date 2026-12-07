# ==================== Feature: LED direction lights, requires the RoboMaster TT expansion board ====================
# The top LED is green and the 8x8 dot matrix shows an arrow for the current direction; forward/back, left/right and yaw are blue, up/down is purple, and the matrix is off when not moving
# With tof loaded, being too close turns the light red and shows a red X until the next takeoff
# In manual flight the lights follow the last speeds sent; in a mission they follow each step's command

import time

LED_MOVE_HZ = 1.5   # scroll rate of the matrix pattern, range 0.1 to 2.5 Hz
# Max seconds to wait for the expansion board's reply. In manual flight the main loop stalls while waiting, so after a key is released the drone may keep its speed this much longer
# Normal reply times are in the log as "EXT mled ... → matrix ok (xx ms)"; adjust based on real flights
LED_TIMEOUT = 0.5
LED_RETRY_TIME = 1.0  # after a failed command, wait this many seconds before resending, so not every iteration stalls
LED_MAX_FAILS = 5     # stop updating the lights after this many failures in a row, e.g. a loose expansion board cable, so the main loop doesn't keep stalling

assert 0.1 <= LED_MOVE_HZ <= 2.5, 'LED_MOVE_HZ must be between 0.1 and 2.5 Hz'

# Each matrix pattern has 64 characters for the 8x8 matrix; r is red, b blue, p purple, 0 off
LED_UP_ARROW = ("000bb000"
                "00bbbb00"
                "0bbbbbb0"
                "bbbbbbbb"
                "000bb000"
                "000bb000"
                "000bb000"
                "000bb000")
LED_DOWN_ARROW = ("000bb000"
                  "000bb000"
                  "000bb000"
                  "000bb000"
                  "bbbbbbbb"
                  "0bbbbbb0"
                  "00bbbb00"
                  "000bb000")
LED_LEFT_ARROW = ("000b0000"
                  "00bb0000"
                  "0bbb0000"
                  "bbbbbbbb"
                  "bbbbbbbb"
                  "0bbb0000"
                  "00bb0000"
                  "000b0000")
LED_RIGHT_ARROW = ("0000b000"
                   "0000bb00"
                   "0000bbb0"
                   "bbbbbbbb"
                   "bbbbbbbb"
                   "0000bbb0"
                   "0000bb00"
                   "0000b000")
LED_X_PATTERN = ("r000000r"
                 "0r0000r0"
                 "00r00r00"
                 "000rr000"
                 "000rr000"
                 "00r00r00"
                 "0r0000r0"
                 "r000000r")
LED_BLANK = "0" * 64

# light state → (scroll direction, pattern); scroll direction u is up, d down, l left, r right
LED_ARROWS = {
    'forward': ('u', LED_UP_ARROW),                   # "forward": blue up arrow, scrolling up
    'back': ('d', LED_DOWN_ARROW),                    # "back": blue down arrow, scrolling down
    'left': ('l', LED_LEFT_ARROW),                    # "left": blue left arrow, scrolling left
    'right': ('r', LED_RIGHT_ARROW),                  # "right": blue right arrow, scrolling right
    'rise': ('u', LED_UP_ARROW.replace('b', 'p')),    # "rise": the up arrow with blue b changed to purple p, scrolling up
    'fall': ('d', LED_DOWN_ARROW.replace('b', 'p')),  # "fall": the down arrow with blue b changed to purple p, scrolling down
}
# mission command → light state, e.g. 'up': 'rise' means the up command shows "rise"; cw, ccw and flip are not listed and show "idle"
LED_STEP_STATES = {'forward': 'forward', 'back': 'back', 'left': 'left', 'right': 'right',
                   'up': 'rise', 'down': 'fall'}

led_state = None     # light state the expansion board is showing; None = unknown, e.g. the last command failed, so the next one is always sent
led_top = None       # current top LED color (R, G, B); None = unknown
led_retry_time = 0   # after a failed command, don't resend before this time
led_fails = 0        # failures in a row; reset by one success

# Send a command to the expansion board; returns True only on ok
# Reply prefix: the led command replies led ok; for mled the SDK 3.0 user guide says mled ok, but the official firmware and real drones reply matrix ok, so both are accepted
# Replies with another prefix are late replies to other commands; skip them and keep waiting
def led_send(cmd):
    global led_fails, led_retry_time
    prefix = ('matrix', 'mled') if cmd.startswith('mled') else ('led',)
    reply = ask('EXT ' + cmd, LED_TIMEOUT, expect=lambda r: r.startswith(prefix))
    if reply is not None and 'ok' in reply.lower():
        led_fails = 0
        return True
    led_fails += 1
    led_retry_time = time.time() + LED_RETRY_TIME
    if led_fails >= LED_MAX_FAILS:
        print('The expansion board did not reply correctly %d times in a row; the lights will no longer update. Check the expansion board cable' % led_fails)
    else:
        print('The expansion board did not reply correctly to "EXT %s" (reply: %s); resending in %.0f s' % (cmd[:20] + '…' if len(cmd) > 20 else cmd, reply, LED_RETRY_TIME))
    return False

# Change the lights: send only when the state changes or the last command failed; sending every iteration would wait for a reply every iteration and slow the main loop
def led_show(state):
    global led_state, led_top
    if state == led_state or led_fails >= LED_MAX_FAILS or time.time() < led_retry_time:
        return
    if state == 'danger':                          # too close: top LED red, matrix shows a still red X, command format mled g pattern
        top, matrix = (255, 0, 0), 'mled g ' + LED_X_PATTERN
    elif state == 'idle':                          # not moving: top LED green, matrix all off
        top, matrix = (0, 255, 0), 'mled g ' + LED_BLANK
    else:                                          # moving: top LED green, matrix scrolls the arrow, command format mled direction g rate pattern
        direction, pattern = LED_ARROWS[state]     # look up the scroll direction and arrow pattern for the state
        top, matrix = (0, 255, 0), 'mled %s g %s %s' % (direction, LED_MOVE_HZ, pattern)
    led_state = None  # mark as unknown before sending: if it fails midway, it is resent next time
    # Send the top LED color only when it changes, format led R G B, each 0 to 255; most states are green, so usually only the matrix is sent, halving the wait
    if top != led_top:
        led_top = None
        if not led_send('led %d %d %d' % top):
            return
        led_top = top
    if led_send(matrix):
        led_state = state

# Before takeoff, make sure the expansion board replies, then turn off the matrix and light the top LED green
# Ask up to 3 times, so a single lost packet isn't mistaken for a missing expansion board
def led_setup():
    global led_top
    for _ in range(3):
        reply = ask('EXT led 0 255 0', expect='led')
        if reply is not None and 'ok' in reply.lower():
            break
    else:
        raise FeatureError('The expansion board did not reply to the LED command (reply: %s)' % reply,
                           '1. Make sure this is a RoboMaster TT (with the expansion board and 8x8 matrix on top); a plain Tello has no LED\n'
                           '2. Check the cable between the expansion board and the drone, then restart the drone\n'
                           '3. If the LED is not needed, remove led from LOAD')
    led_top = (0, 255, 0)  # the top LED is already green, so led_show doesn't need to send it
    led_show('idle')

# Manual flight: show the light state for the speeds about to be sent, which already include gestures and face tracking
# Checked from top to bottom; only the first match is shown
def led_after_control(vals):
    lr, fb, ud, yv = vals  # left/right, forward/back, up/down and yaw speeds
    if S['danger']: led_show('danger')    # front too close: show "danger" until the next takeoff
    elif fb > 0: led_show('forward')      # forward/back value > 0 means forward: show "forward"
    elif fb < 0: led_show('back')         # forward/back value < 0 means back: show "back"
    elif lr < 0: led_show('left')         # left/right value < 0 means moving left: show "left"
    elif lr > 0: led_show('right')        # left/right value > 0 means moving right: show "right"
    elif yv < 0: led_show('right')        # yaw value < 0 means turning left: show "right"
    elif yv > 0: led_show('left')         # yaw value > 0 means turning right: show "left"
    elif ud > 0: led_show('rise')         # up/down value > 0 means rising: show "rise"
    elif ud < 0: led_show('fall')         # up/down value < 0 means descending: show "fall"
    else: led_show('idle')                # all four values are 0: show "idle"

# Missions: before each step is sent, show the light state for that step's command
def led_before_step(cmd):
    led_show(LED_STEP_STATES.get(cmd.split()[0], 'idle'))  # look up the state by the command's first word, e.g. forward in forward 40; show "idle" if there is none

def led_alarm():
    led_show('danger')

register('led', setup=led_setup, after_control=led_after_control,
         before_step=led_before_step, alarm=led_alarm)
# ==================== End of LED ====================
