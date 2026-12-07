# Tuning Guide

Use this document to change how the program behaves. Section 1 shows which function handles each feature, section 2 lists the parameters and code to adjust, and section 3 covers keys and commands.

The framework is in `main.py` and the features are in the `features` folder; for a module pasted into `main.py`, edit the pasted copy. After a change, run `pytest` and `python main.py --dry-run` to catch broken code, out-of-range parameters and key conflicts, then test with the [simulator](README.md#simulator-options) before flying the real drone.

The main loop sends four speed values `vals` to the drone every iteration, each from −100 to 100; 0 means no movement, and all four apply at the same time:

| Variable | Position | Meaning | Positive | Negative |
|---|---|---|---|---|
| `lr` | `vals[0]` | left/right | move right | move left |
| `fb` | `vals[1]` | forward/back | forward | back |
| `ud` | `vals[2]` | up/down | up | down |
| `yv` | `vals[3]` | yaw | turn right | turn left |

## 1. Features and functions

One table per module, listing the function behind each feature and when it runs.

### Main program main.py

| Feature | Function | When it runs |
|---|---|---|
| read the keyboard into speed values | `read_keys()` | every iteration in key mode |
| read typed commands | `read_text()`, `handle_text()` | every iteration in text mode |
| main loop | `main_loop()` | all the time after connecting |
| take off | `builtin_takeoff()`, `takeoff_now()` | e; called by `ensure_flying()` when a mission starts on the ground |
| land | `request_land()`, `land_now()` | q, open palm, low battery, front too close |
| run a mission | `run_mission()`, `mission_main()` | feature keys such as flips, combo, snail |
| run one mission step | `step()`, `step_once()` | every action in a mission |
| confirm an action finished | `move()`, `watch()`, `wait_until_still()` | every action command sent |
| send a command and wait for the reply | `ask()` | LED, ToF, queries, and every action command through `move()` |
| raise an alarm | `alarm()` | ToF finds the front too close |
| check the battery | `battery_ok()` | before a flip, the combo or the snail |
| read the drone state | `tello_state()`, `motion()` | every state read; a missing field reads as None |
| quit | `shutdown()` | ESC, q in text mode, Ctrl+C, or a program error |

Each main-loop iteration does these nine things in order, then pauses `LOOP_INTERVAL` (0.05 s). Some steps are skipped in some states:

| Step | Function | On the ground | Flying, no mission | During a mission |
|---|---|---|---|---|
| 1. get the frame, detect gestures | each module's `sense` | runs | runs | runs |
| 2. read input into speed values | `read_keys()` or `read_text()` | runs | runs | runs |
| 3. check whether the drone landed by itself | `check_self_landed()` | skipped | runs | skipped |
| 4. adjust the speed values | each module's `control` | skipped | runs | skipped |
| 5. send the speed values | `me.send_rc_control()` | runs | runs | skipped |
| 6. show lights for the speed values | each module's `after_control` | runs | runs | skipped |
| 7. check the battery | `check_low_battery()` | skipped | runs | runs |
| 8. draw boxes and text, show the window | each module's `draw` | runs | runs | runs |
| 9. warn when this iteration took over 0.5 s | `main_loop()` | skipped | runs | skipped |

- On the ground, gestures and faces don't change the speed values; w and s still switch the LED arrows, and the drone doesn't move.
- During a mission, `before_step` sets the LED before each step instead.
- While an LED command waits for the expansion board's reply, the main loop stalls and the drone keeps the speeds sent in step 5.

Drone movement comes in two kinds, manual flight and missions, which go through different functions:

| Item | Manual flight | Mission |
|---|---|---|
| includes | arrow keys, w, s, a, d, gestures, face tracking | takeoff, landing, flips, combo, snail, SDK commands typed in text mode |
| what the drone receives | speed values every iteration | one SDK action command at a time, e.g. `forward 50` |
| function deciding the lights | `led_after_control()` | `led_before_step()` |
| function avoiding collisions | `tof_control()` | `tof_before_step()` |
| how many run at once | any number | one at a time |

### Queries, flips, combo

| Feature | Function | When it runs |
|---|---|---|
| query speed, battery, SDK version | `query_speed()`, `query_battery()`, `query_sdk()` | keys 1, 2, 3 |
| send a query and wait for a numeric reply | `query_ask()` | called by the three functions above |
| show the query result in the window | `query_draw()` | every frame; requires `video` |
| flip | `flip_do()` | keys 4, 5, 6, 7: left, right, forward, back |
| combo | `combo_do()` | key 8 |

### Snail

| Feature | Function | When it runs |
|---|---|---|
| build the command list | `snail_plan()` | before flying and previewing |
| take off, fly the path, land | `snail_fly()` | key 9 |
| print the command list and path map | `snail_preview()` | key 0, or `--dry-run` |

### LED lights

| Feature | Function | When it runs |
|---|---|---|
| check the expansion board replies, light green | `led_setup()` | once after connecting |
| lights in manual flight | `led_after_control()` | every iteration with no mission, also on the ground |
| lights in missions | `led_before_step()` | before each mission step is sent |
| red X on danger | `led_alarm()` | when another module calls `alarm()` |
| send light commands | `led_show()`, `led_send()` | only when the lights change |

### ToF collision avoidance

| Feature | Function | When it runs |
|---|---|---|
| check distances can be measured, set the split limit | `tof_setup()` | once after connecting |
| collision avoidance in manual flight | `tof_control()` | every iteration in flight with no mission |
| collision avoidance in missions | `tof_before_step()` | before forward moves and forward flips in missions |
| measure the distance ahead | `tof_read()`, `tof_read_retry()`, `tof_valid()` | called by the two functions above |
| show the distance in the window | `tof_draw()` | every frame |
| clear the failure count | `tof_reset()` | after takeoff and after a mission |

### Video

| Feature | Function | When it runs |
|---|---|---|
| detect the color format, open the video stream | `video_setup()` | first, after connecting |
| get the frame, compute FPS (frames per second), show the battery | `video_sense()` | first in every iteration |
| write all text, show the window | `video_draw()` | last in every iteration |
| close the window | `video_cleanup()` | when the program ends |

### Face tracking

| Feature | Function | When it runs |
|---|---|---|
| load the face classifier | `face_setup()` | once after connecting |
| detect faces, set the yaw speed | `face_control()` | every iteration in flight with no mission |
| draw the face box, show the status | `face_draw()` | every frame |
| reset the error | `face_reset()` | after takeoff and after a mission |

### Gestures

| Feature | Function | When it runs |
|---|---|---|
| create the hand detection model | `gesture_setup()` | once after connecting |
| detect hands, time how long a gesture is held, land on an open palm | `gesture_sense()` | every iteration, also on the ground and during missions |
| judge the gesture from the hand landmarks | `gesture_judge()` | called by `gesture_sense()` |
| turn the gesture into speed values | `gesture_control()` | every iteration in flight with no mission |
| draw the hand skeleton, show the gesture | `gesture_draw()` | every frame |
| block a gesture still showing at takeoff | `gesture_reset()` | after takeoff and after a mission |

### Photos

| Feature | Function | When it runs |
|---|---|---|
| create the photo folder | `photo_setup()` | once after connecting |
| copy this frame before anything is drawn on it | `photo_sense()` | every iteration, after `video` gets the frame |
| save it as an image file | `photo_take()` | key z |

## 2. Key parameters and code

One table per module: ALL-CAPS items are parameters at the top of the file, the others are code inside functions. Tuning notes follow where needed.

### Main program main.py

| Item | Where | Default | Notes |
|---|---|---|---|
| features to load | `LOAD` | example list | list of module names |
| control mode | `INPUT_MODE` | `'key'` | `'key'` is the keyboard, `'text'` is typed commands |
| manual speed | `KEY_SPEED` | 50 | speed of the arrow keys and w, s, range 10 to 100; keep it low indoors |
| manual yaw speed | `KEY_YAW_SPEED` | 50 | speed of a, d, range 10 to 100 |
| main loop interval | `LOOP_INTERVAL` | 0.05 s | pause at the end of each iteration |
| main loop stall warning | `LOOP_STALL_WARN` | 0.5 s | in flight, warn when one iteration takes longer and name the slowest function |
| reply wait time | `ASK_TIMEOUT` | 1.0 s | default wait of `ask()`, used to check the expansion board before takeoff |
| auto-landing battery | `LOW_BATTERY` | 10% | in flight, land automatically below this value |
| log folder | `LOG_DIR` | `'logs'` | next to `main.py`; `None` saves no log |
| self-landing detection time | `SELF_LAND_TIME` | 3 s | when the motor running time stays unchanged this long and the height is below `GROUND_HEIGHT`, the Tello is taken to have landed by itself |
| ground height | `GROUND_HEIGHT` | 10 cm | below this height the drone counts as on the ground |
| action completion wait | `MOVE_TIMEOUT` | 10 s | how long each mission step and landing waits for the completion reply |
| takeoff completion wait | `TAKEOFF_TIMEOUT` | 20 s | how long takeoff waits for the completion reply |
| command resends | `MOVE_MAX_TRIES` | 3 | max sends when a command is judged lost |
| auto-landing prevention interval | `KEEPALIVE_INTERVAL` | 5 s | while waiting for a completion reply, send a stop-moving command once the drone has been still this long; must be below 7.5 s, half the Tello's 15 s auto-landing |
| settle time | `STILL_TIME` | 1.0 s | the drone must stay still this long to count as settled |
| heading tolerance | `STILL_YAW` | 2 degrees | a heading change of at most this between two readings, 0.1 s apart, counts as unchanged |
| settle wait limit | `STILL_MAX_WAIT` | 5 s | the longest wait for settling |
| movement detection | `MOVED_SPEED`, `MOVED_SAMPLES`, `FAST_SPEED`, `MOVED_YAW`, `FLIP_ANGLE` | | used by `watch()` to tell whether the drone moved; changing them is not recommended |
| condition for adjusting speed values | `if me.is_flying and not busy():` in `main_loop()` | in flight with no mission | each module's `control` runs only under this condition |
| hover time before landing | `time.sleep(1)` in `land_now()` | 1 s | stop moving and hover this long before landing |
| how forward moves are split in missions | `math.ceil(dist / limit)` in `step()` | split evenly | splits only when `tof` is loaded |
| module run order | `priority` in each module's `register(...)` | `face` 20, `gesture` 30, `tof` 90 | lower numbers run first; later ones override earlier speed values |

Notes:

- `LOOP_INTERVAL`: smaller reacts slightly faster and uses more CPU; with vision modules loaded, image processing dominates the delay.
- `MOVE_TIMEOUT`: must exceed the longest single action. Too short: an action still running counts as a lost reply and only adds a settling wait. Too long: a lost command is resent later.
- `STILL_TIME`: smaller starts missions sooner, but the first step may carry speed left over from manual flight.

### Queries, flips, combo

| Item | Where | Default | Notes |
|---|---|---|---|
| query wait time | `QUERY_TIMEOUT` | 3 s | can be raised to 5 on unstable networks |
| flip battery threshold | `FLIP_MIN_BATTERY` | 50% | no flips below this battery level; the Tello refuses below 50%, so only raising it has an effect |
| combo battery threshold | `COMBO_MIN_BATTERY` | 50% | no combo below this battery level; lower it only after removing the flips from `COMBO_STEPS` |
| combo steps | `COMBO_STEPS` | `['up 30', 'cw 360', 'flip f', 'flip b', 'down 30']` | SDK action commands run in order |
| takeoff check for flips | `if not me.is_flying:` in `flip_do()` | only prints a hint on the ground | flips require being in the air |
| takeoff for the combo | `ensure_flying()` in `combo_do()` | takes off first when on the ground | hovers after the combo, without landing |

#### Writing `COMBO_STEPS`

Any SDK action command works: moves of 20 to 500 cm, turns of 1 to 360 degrees, flips `flip l`, `flip r`, `flip f`, `flip b`.

```python
COMBO_STEPS = ['up 50', 'cw 180', 'flip l', 'ccw 180', 'down 50']
```

With `led` and `tof` loaded, every step still changes the lights and checks the distance ahead first.

### Snail

| Item | Where | Default | Notes |
|---|---|---|---|
| cell side length | `SNAIL_CELL` | 20 cm | range 20 to 50 |
| number of segments | `SNAIL_SEGMENTS` | 10 | at least 1; the last segment can't exceed 500 cm |
| takeoff battery threshold | `SNAIL_MIN_BATTERY` | 30% | doesn't take off below this battery level |
| direction | `SNAIL_CLOCKWISE` | `True` | `True` is clockwise; `False` is counterclockwise and flips the path map vertically |
| length of each segment | `n * SNAIL_CELL` in `snail_plan()` | segment n goes forward n cells | |
| turn angle | `90` in `snail_plan()` | 90 degrees | no turn after the last segment |
| what happens at the end | `land_now()` in `snail_fly()` | lands | delete this line to hover at the end |

#### Flight distance and area size

| Item | Formula | With the defaults |
|---|---|---|
| last segment | `SNAIL_CELL × SNAIL_SEGMENTS`, no more than 500 cm | 200 cm |
| total distance | `SNAIL_CELL × SNAIL_SEGMENTS × (SNAIL_SEGMENTS + 1) ÷ 2` | 1100 cm |
| area size | printed with the path map by `python main.py --dry-run --load=snail` | about 200 × 220 cm |

### LED lights

| Item | Where | Default | Notes |
|---|---|---|---|
| arrow scroll rate | `LED_MOVE_HZ` | 1.5 Hz | range 0.1 to 2.5 |
| wait for the expansion board | `LED_TIMEOUT` | 0.5 s | when a reply is lost, the main loop stalls at most this long; set it from the reply times in the log |
| resend interval after a failure | `LED_RETRY_TIME` | 1.0 s | wait this long after a failure before resending, so not every iteration stalls |
| failures before giving up | `LED_MAX_FAILS` | 5 | after this many failures in a row, e.g. a loose cable, stop updating the lights |
| matrix patterns | `LED_UP_ARROW`, `LED_DOWN_ARROW`, etc. | arrows in four directions and a red X | 64 characters, row by row from the top left: `r` red, `b` blue, `p` purple, `0` off |
| pattern and scroll direction of each state | `LED_ARROWS` | forward scrolls up, back scrolls down, and so on | |
| color of the up/down arrows | `.replace('b', 'p')` in `LED_ARROWS` | purple | changes the blue arrow's `b` to purple `p` |
| lights in missions | `LED_STEP_STATES` | `forward`, `back`, `left`, `right`, `up`, `down` | `cw`, `ccw` and `flip` are not listed and turn the matrix off |
| order of the light checks | order of the `if` / `elif` in `led_after_control()` | top to bottom, danger first | only the first match is shown |
| lights when not moving | the final `else` in `led_after_control()` | matrix off | |
| top LED color | `top` in `led_show()`, e.g. `(0, 255, 0)`, `(255, 0, 0)` | green, red | the three numbers are red, green, blue, each 0 to 255 |
| how the matrix shows | `'mled %s g %s %s'` in `led_show()` | scrolling | change it to `'mled g ' + pattern` for a still image |

Notes:

- Matrix commands are sent only when the light state changes or the last command failed; the top LED only when its color changes.
- Several states can share one pattern, e.g. forward and rise both use `LED_UP_ARROW`; changing it changes them all.
- The red X stays until the next takeoff, and no arrow is shown meanwhile.
- In manual flight, turning left shows the `right` state and turning right the `left` state (`yv < 0`, `yv > 0` in `led_after_control()`); swap them to match the turn direction.

#### Expansion board command format

`led_show()` sends these three commands, each prefixed with `EXT`:

| Command | Effect | Example | Reply on success |
|---|---|---|---|
| `led R G B` | set the top LED color, each number 0 to 255 | `led 0 255 0` is green | `led ok` |
| `mled g pattern` | show a still pattern on the matrix | `mled g` with `LED_BLANK` turns the matrix off | `matrix ok` |
| `mled direction g rate pattern` | scroll a pattern on the matrix; direction is `u`, `d`, `l` or `r` | `mled u g 1.5` with the up arrow | `matrix ok` |

### ToF collision avoidance

The ToF (time-of-flight) sensor on the front of the expansion board measures the distance ahead.

| Item | Where | Default | Notes |
|---|---|---|---|
| landing distance | `TOF_LIMIT_MM` | 300 mm | land when the distance ahead is below this; at most 800 |
| measuring interval | `TOF_INTERVAL` | 0 s | 0 measures every iteration; larger speeds up the window but reacts later |
| longest single forward move in a mission | `TOF_MAX_FORWARD` | 50 cm | range below |
| room needed for a forward flip | `TOF_FLIP_NEED_MM` | 600 mm | before a forward flip, at least this much must be clear ahead |
| measurement wait | `TOF_TIMEOUT` | 0.5 s | raise to 1.0 on unstable networks; a lost packet then stalls the main loop longer |
| failures before landing | `TOF_MAX_FAILS` | 3 | after this many failed measurements in a row, manual flight lands and missions abort; smaller reacts sooner, larger tolerates more packet loss |
| speed values on a forced landing | `vals[:] = [0, 0, 0, 0]` in `tof_control()` | all set to 0 | overrides the keyboard, face and gesture speeds |
| room needed for a forward move | `need` in `tof_before_step()` | forward distance × 10 + `TOF_LIMIT_MM` | in mm |
| valid distance | `0 < dist < 8000` in `tof_valid()` | | the expansion board replies 8191 when out of range |

Notes:

- `TOF_LIMIT_MM`: the drone flies on for up to one iteration after crossing it, about 10 cm at 50 cm/s and 0.2 s per iteration. Raise it, e.g. to 400 or 600, to stop earlier; vision modules slow the loop and call for a larger value.

#### Range of `TOF_MAX_FORWARD`

From 40, so each split part is at least the Tello's 20 cm minimum move, to `(1200 − TOF_LIMIT_MM) ÷ 10`, so each part plus `TOF_LIMIT_MM` stays within the ToF's 1.2 m range. Larger means fewer pauses in missions and a smaller safety margin. Out-of-range values are reported when the module loads, with the value to use.

| `TOF_LIMIT_MM` | upper limit of `TOF_MAX_FORWARD` |
|---|---|
| 300 (default) | 90 |
| 400 | 80 |
| 600 | 60 |
| 800 (maximum) | 40 |

#### Splitting examples

| `TOF_MAX_FORWARD` | `forward 200` | `forward 140` |
|---|---|---|
| 50 (default) | 50, 50, 50, 50 | 47, 47, 46 |
| 80 | 67, 67, 66 | 70, 70 |

### Video

| Item | Where | Default | Notes |
|---|---|---|---|
| frame size | `VIDEO_WIDTH`, `VIDEO_HEIGHT` | 640, 480 px | keep the 4:3 ratio |
| frame color format | `VIDEO_FRAME_IS_RGB` | `None` | `None` detects it automatically; set `True` or `False` only if red and blue look swapped |
| frozen video detection time | `VIDEO_STALE_TIME` | 1.0 s | with no new frame for this long, gestures and face tracking pause |
| text position and line spacing | `(10, 20 + 25 * i)` in `video_draw()` | 10 px from the left, 25 px per line | |
| text size and thickness | `0.6`, `1` in `video_draw()` | 0.6, 1 | the first is the font size, the second the line thickness |
| text color | `color` when a module calls `overlay()` | green | the three numbers are blue, green, red, e.g. `(0, 0, 255)` is red |
| run order | `priority` in `register(...)` | `setup`, `sense` 0, `draw` 100 | gets the frame first, shows it after every module has drawn |

Notes:

- A smaller frame, e.g. 480 × 360, raises the FPS but misses distant faces and hands.
- Face tracking works in pixels: when the frame width is halved, double `FACE_PID[0]` and halve `FACE_CENTER_THRESHOLD`.
- `VIDEO_STALE_TIME`: the drone acts on a frozen frame for at most this long; too small, and a slight Wi-Fi delay counts as frozen.

### Face tracking

The yaw speed is computed with PID (proportional-integral-derivative) control to keep the face in the center of the frame.

| Item | Where | Default | Notes |
|---|---|---|---|
| proportional term P | `FACE_PID[0]` | 0.4 | the larger the error, the faster it turns; at an error of 100 px the speed is about 40 |
| derivative term D | `FACE_PID[1]` | 0.4 | the faster the error changes, the more extra correction, to reduce wobbling |
| integral term I | `FACE_PID[2]` | 0 | not used by the program; changing it has no effect |
| center tolerance | `FACE_CENTER_THRESHOLD` | 15 px | stops turning when the face is this close to the center |
| search window scale step | `1.1` in `detectMultiScale(gray, 1.1, 4)` | 1.1 | closer to 1 is more thorough but slower |
| minimum overlapping boxes | `4` in `detectMultiScale(gray, 1.1, 4)` | 4 | larger gives fewer false detections but misses more faces |
| face tracked | `max(faces, key=...)` in `face_control()` | the face with the largest area | |
| speed value controlled | `vals[3]` in `face_control()` | yaw | turns right when the face is on the right |

Notes:

- Too large a P overshoots and wobbles side to side around the face; lowering P to 0.25 and raising `FACE_CENTER_THRESHOLD` to 30 steadies it, with less precise centering.
- Too large a D shakes the drone whenever the detection box jitters, and swings it more as the main loop slows, e.g. with `gesture` and `tof` loaded too.

Tuning order:

1. Set D to 0.
2. Raise P, e.g. toward 0.6, until just before it starts to wobble.
3. Slowly raise D until the wobbling stops.

### Gestures

| Item | Where | Default | Notes |
|---|---|---|---|
| gesture speed | `GESTURE_SPEED` | 30 | range 10 to 100, shared by up/down and yaw |
| gesture hold time | `GESTURE_HOLD_TIME` | 0.5 s | up/down and turning gestures must be held this long to take effect |
| landing gesture hold time | `GESTURE_LAND_HOLD_TIME` | 1.0 s | an open palm must be held this long to land |
| detection threshold | `GESTURE_DETECTION_CONFIDENCE` | 0.5 | MediaPipe detection threshold, range 0 to 1 |
| tracking threshold | `GESTURE_TRACKING_CONFIDENCE` | 0.5 | MediaPipe tracking threshold, range 0 to 1 |
| number of hands detected | `max_num_hands=2` in `gesture_setup()` | 2 | both hands get a skeleton drawn; gestures are judged from the first hand only |
| finger straightness | `fingers` in `gesture_judge()` | tip farther from the wrist than the second joint | |
| index finger length | `GESTURE_POINT_LEN` | 0.7 × palm size | the index finger counts as straight only beyond this; `Index` in the window shows the current multiple |
| index finger angle tolerance | `GESTURE_POINT_ANGLE` | 30 degrees | more than this off up/down/left/right doesn't count; pointing diagonally has no effect |
| speed value of the turning gestures | `vals[3]` in `gesture_control()` | yaw | change it to `vals[0]` to move left/right instead |
| speed value of the up/down gestures | `vals[2]` in `gesture_control()` | up/down | change it to `vals[1]` to move forward/back instead |
| landing condition for an open palm | `me.is_flying` in `gesture_sense()` | lands only in the air | |

Notes:

- Accidental triggers: raise the hold time to 1.0 and the tracking threshold to 0.8; higher thresholds also make real hands harder to detect.
- Too slow: lower the hold time to 0.3.

#### Hand landmark numbers

`lm[n]` in `gesture_judge()` is one of MediaPipe's 21 landmarks, with the wrist at 0. `x` and `y` are fractions from 0 to 1; multiply by the frame width and height for pixels. A smaller y is higher up.

| Finger | Base | Second joint | Tip |
|---|---|---|---|
| thumb | 2 | none | 4 |
| index | 5 | 6 | 8 |
| middle | 9 | 10 | 12 |
| ring | 13 | 14 | 16 |
| little | 17 | 18 | 20 |

### Photos

| Item | Where | Default | Notes |
|---|---|---|---|
| photo folder | `PHOTO_DIR` | `'Resources/Images'` | relative to the folder the program is run from; run it next to `main.py` to save where expected |
| file name | `time.time()` in `photo_take()` | the current time in seconds | |
| when the frame is copied | `priority=10` in `register(...)` | after `video`, before other modules draw | photos have no boxes or text |
| how it runs | `instant=True` in `action(...)` | directly in the main loop | photos work during missions too |

## 3. Keys and commands

Feature module keys and commands are set in each module, and the framework's built-in ones in `main.py`; the menu follows both. Key names are written as in pygame: letters in lowercase (`'j'`), numbers as strings (`'4'`), special keys in uppercase (`'SPACE'`, `'RETURN'`, `'TAB'`).

After a change, run `python main.py --dry-run`: a key name that doesn't exist, or a key or command that clashes with another, is reported, and key conflicts list the keys still free. Commands are checked only in text mode: `python main.py --dry-run --input=text`.

### Feature module keys and commands

At the end of each module, `register(...)` defines actions with `action(key, command, description, function)`, where `key` is pressed in key mode and `command` is typed in text mode. For example, to flip left with `j` and the command `flipl`, change `'4'` and `'fl'` in `flip.py`:

```python
action('4', 'fl', 'flip left', lambda: flip_do('l')),
```

### Built-in keys in key mode

The keys for takeoff, landing, movement and quitting are in `BUILTIN_KEYS` in `main.py`. Movement keys act while held; take off, land and quit act once per press. For example, to take off with `r`, change `'take off': 'e'` to `'take off': 'r'`:

```python
BUILTIN_KEYS = {'take off': 'e', 'land': 'q', 'quit': 'ESCAPE',
                'forward': 'UP', 'back': 'DOWN', 'left': 'LEFT', 'right': 'RIGHT',
                'up': 'w', 'down': 's', 'turn left': 'a', 'turn right': 'd'}
```

### Built-in commands in text mode

The takeoff, landing, quit and help commands are tuples in `main.py`; the help shows the first word of each.

```python
TAKEOFF_WORDS = ('t', 'takeoff')
LAND_WORDS = ('l', 'land')
QUIT_WORDS = ('q', 'quit', 'exit', 'end')
HELP_WORDS = ('h', 'help')
```

Built-in words are matched against the whole line before SDK action commands: with `up` added, `up` runs the built-in action and `up 30` is still sent as an SDK command.
