# Tello Modular Flight

`main.py` is a framework program for the Tello and RoboMaster TT drones. It loads the feature modules listed in `LOAD` and combines them into different applications. Each feature is a separate file in the `features` folder. Features never call each other, so any of them can be combined.

This document covers installation, running and controls. To tune parameters, change keys or modify the code, see the [Tuning Guide](TUNING.md).

## 1. Project structure

```
README.md             usage guide (this document)
TUNING.md             tuning guide: parameters, keys and how the code works
LICENSE               MIT license
requirements.txt      package versions
main.py               main program
features/             feature modules
  query.py            query speed, battery and SDK version
  flip.py             flips in four directions
  combo.py            combo move
  snail.py            snail-shell (spiral) flight
  led.py              LED direction lights, requires the RoboMaster TT expansion board
  tof.py              ToF collision avoidance, requires the RoboMaster TT expansion board
  video.py            camera view
  face.py             face tracking
  gesture.py          gesture control
  photo.py            photos
  template.py         template for writing new features
keypress.py           reads the pygame keyboard
tellosim.py           drone simulator
tests/                automated tests
logs/                 log files, created when the program runs
Resources/Images/     photos, created by the photo module
```

## 2. Choosing features

### How to load features

There are three ways to choose features. They work the same and can be mixed:

| Method | Example |
|---|---|
| Edit `LOAD` at the top of `main.py` (most common) | `LOAD = ['snail', 'led', 'tof']` |
| Give them on the command line, without editing the file | `python main.py --load=snail,led,tof` |
| Copy the whole module file and paste it into `main.py` | below `# ==== Paste feature modules here ====` |

### Available modules

There is no limit on the number of features; all 10 modules can be loaded at once. The real limit is performance: `face` and `gesture` analyze every frame, so the more you load, the lower the FPS and the slower the controls and collision avoidance react. Don't load vision features you don't need.

| Module | Feature | Requires | Expansion board |
|---|---|---|---|
| `query` | query speed, battery and SDK version | | |
| `flip` | flips in four directions | | |
| `combo` | combo move | | |
| `snail` | snail-shell flight | | |
| `led` | LED direction lights | | RoboMaster TT expansion board |
| `tof` | ToF collision avoidance | | RoboMaster TT expansion board |
| `video` | camera view | | |
| `face` | face tracking | `video` | |
| `gesture` | gesture control | `video` | |
| `photo` | photos | `video` | |

### `LOAD` examples

| Combination | LOAD |
|---|---|
| query + flips + combo + snail + LED + ToF | `['query', 'flip', 'combo', 'snail', 'led', 'tof']` |
| query + flips + combo + snail + vision | `['query', 'flip', 'combo', 'snail', 'video', 'face', 'gesture', 'photo']` |
| query + flips + combo + LED + ToF + vision | `['query', 'flip', 'combo', 'led', 'tof', 'video', 'face', 'gesture', 'photo']` |
| snail + LED + ToF + vision | `['snail', 'led', 'tof', 'video', 'face', 'gesture', 'photo']` |

## 3. Running

### Installation

The program is tested with Python 3.9.4 and the package versions in `requirements.txt`:

| Package | Used for |
|---|---|
| `djitellopy` | controlling the Tello |
| `av` | decoding the video stream for djitellopy |
| `opencv-python` | image processing, showing the window, face detection |
| `mediapipe` | gesture recognition |
| `numpy` | numeric computation |
| `pygame` | reading the keyboard |
| `matplotlib` | provides the face photo in the simulator's `--camera test` scene |
| `pytest` | running the automated tests |

`djitellopy` needs `opencv-python` and `mediapipe` needs `opencv-contrib-python`. Both share the `cv2` folder, so keep their versions equal and don't upgrade or remove only one; if they differ, the program prints the fix command at startup.

To create the environment, run these in an Anaconda Prompt, in the project folder:

1. Create and activate a conda environment named `tello`:
   ```
   conda create -n tello python=3.9.4
   conda activate tello
   ```
2. Install the packages:
   ```
   pip install -r requirements.txt
   ```
3. Check that every module loads; if a package is missing, the program lists it with the install command:
   ```
   python main.py --dry-run --load=query,flip,combo,snail,led,tof,video,face,gesture,photo
   ```

After that, run `conda activate tello` in every new terminal; in VS Code, pick the tello environment at the bottom right.

### Commands

Check with `--dry-run` first, then test with the simulator, and only then connect to the real drone:

| Command | Purpose |
|---|---|
| `python main.py --dry-run` | no connection; only checks the modules and lists the keys; with `snail` loaded it also prints the path map and area size |
| `python tellosim.py main.py` | test with the simulator; its panel shows the height, lights and a top view |
| `python main.py` | connect to the real drone |
| `python main.py --input=text` | control by typing commands, the same as setting `INPUT_MODE` to `'text'` |
| `pytest` | run the unit tests in the `tests` folder |
| `pytest --sim` | also run the scenario tests, which fly the program in the simulator; takes a few minutes |

### Simulator options

All simulator options can be combined with `--load=` and `--input=`. General options:

| Option | Purpose |
|---|---|
| `--camera test` | use the built-in scene as the camera view: a face photo 20 degrees to the right, no hands |
| `--camera webcam` | use the computer's webcam as the camera view, e.g. to test gestures |
| `--wall 150` | put a wall 150 cm straight ahead of the takeoff point, to test collision avoidance |
| `--battery 40` | set the starting battery, to test battery thresholds |
| `--no-kit` | simulate a plain Tello without the expansion board |
| `--keys "e@1 UP@8-10 q@14"` | no pygame window; press keys automatically, timed from when the program starts reading keys: `key@seconds` taps a key, `key@start-end` holds it |
| `--verbose` | show every command sent |

These options simulate unstable Wi-Fi, to check how the program reacts:

| Option | Simulated situation |
|---|---|
| `--drop-cmd forward` | the first command starting with `forward` is lost on the way to the drone; each use drops one more |
| `--drop-reply cw` | the reply to the first command starting with `cw` is lost on the way back to the computer; each use drops one more |
| `--slow-reply "EXT mled=1.5"` | replies to commands starting with `EXT mled` arrive 1.5 s late |
| `--loss 0.1` | every command and reply has a 10% chance of being lost, except `rc` commands |
| `--seed 1` | fix the random numbers of `--loss`, so the losses fall in the same places every run |
| `--drop-dense` | don't respond to commands sent too densely, like a real drone |
| `--no-video` | simulate a firewall blocking the video, so no frame ever arrives |
| `--freeze-video 8-12` | freeze the video from 8 to 12 s, so the program keeps getting the same old frame; time counts from simulator start |

The simulator can't reveal the following real drone behavior. Watch for it on the real drone, and check the log file when something goes wrong (see "Log files" in section 5):

- The simulator always replies after 20 ms, while a real drone's reply time varies with the Wi-Fi; packets are lost or delayed only as the options above specify.
- In the simulator, descending with `rc` stops at 20 cm; whether a real drone lands by itself when it keeps descending onto the ground is unconfirmed.
- Reply formats follow the SDK user guide, the firmware and real drone logs; a real drone may still reply differently in untested cases.
- Speeds and action times are estimates, and the program shares one Python process with the simulator, so the FPS is lower than with a real drone.
- The camera view only shifts and scales the source image, and the video freezes only with `--freeze-video`.

With `@start-end` seconds, `--drop-cmd` and `--drop-reply` drop every matching packet in that time window, counted from simulator start; an empty command prefix means all commands:

| Example | Simulated situation |
|---|---|
| `--drop-reply "EXT tof?@8-60"` | from 8 to 60 s, every ToF reply is lost |
| `--drop-cmd "@20-26" --drop-reply "@20-26"` | from 20 to 26 s, every command and reply is lost, like a 6 s Wi-Fi outage |

Run `python tellosim.py --help` to see all options.

### Connecting to the real drone

Before connecting to the real drone, do three things:

1. After turning the drone on, connect the computer's Wi-Fi to `TELLO-xxxxxx` or `RMTT-xxxxxx`.
2. Close other programs connected to the drone, such as another `main.py`, the simulator or the Tello app.
3. The first time the video opens, Windows Firewall asks for permission; click "Allow".

After `python main.py` starts, the program goes through these four steps, also in the simulator:

1. Load modules
2. Check settings, then print the keys for this run
3. Connect to the drone, then print the battery
4. Initialize each feature

If any step has problems, the program lists all of them and exits, and the drone doesn't take off; see "Error handling".

## 4. Controls

### Key mode

Key mode is the default; press keys in the pygame window. Feature keys work only when their module is loaded, and the help printed at startup lists only the loaded features. Features behave differently on the ground:

- Flips require being in the air; pressing them on the ground only shows a hint.
- The combo and snail take off by themselves when started on the ground.
- The snail lands automatically when its path is done.

| Key | Action | Module |
|---|---|---|
| e | take off | |
| q | land; during a mission it aborts the mission, stops, then lands | |
| ESC | quit; lands first if still flying | |
| ↑ ↓ ← → | forward, back, left, right | |
| w / s | up / down | |
| a / d | turn left / turn right | |
| 1 / 2 / 3 | query speed / battery / SDK version | `query` |
| 4 / 5 / 6 / 7 | flip left / right / forward / back | `flip` |
| 8 | combo | `combo` |
| 9 | snail-shell flight | `snail` |
| 0 | print the snail path map; the drone doesn't move | `snail` |
| z | take a photo | `photo` |

### Text mode

After `python main.py --input=text`, type commands in the terminal and press Enter. Text mode has no hold-to-move controls; use commands such as `forward 50` to move.

| Command | Action |
|---|---|
| t | take off |
| l | land; during a mission it aborts the mission, stops, then lands |
| q | quit |
| h | print the help again |
| `forward 50`, `cw 90`, `flip f`, etc. | run an SDK action command |
| sp / ba / sdk | query speed / battery / SDK version |
| fl / fr / ff / fb | flip left / right / forward / back |
| combo / snail / path / photo | combo / snail / path map / photo |

### Gestures

Gestures work only after takeoff. A gesture already showing when a takeoff or mission finishes doesn't count: drop your hand or change the gesture first, and the next gesture takes effect.

| Gesture | Action | Hold for |
|---|---|---|
| only the index finger extended, pointing up | rise | 0.5 s |
| only the index finger extended, pointing down | descend | 0.5 s |
| only the index finger extended, pointing to the left or right of the frame | turn left or right | 0.5 s |
| open palm | land, even during a mission | 1 s |

The index finger must be fully straight and point roughly up, down, left or right; more than 30 degrees off (pointing diagonally) doesn't count.

## 5. Rules in flight

### Missions

Flips, the combo, the snail, queries, takeoff, landing and SDK commands typed in text mode are missions, and only one can run at a time:

- In key mode, pressing another feature key during a mission shows "is still running, wait for it to finish", and that key press is ignored.
- In text mode, commands typed during a mission are queued and run in order after it finishes; l, q and h are not queued, and l cancels the queued commands.
- Photos and the path map are not missions; z and 0, or typing photo and path, run immediately even during a mission.
- During a mission, all manual flight pauses: movement keys, face tracking and gesture movement; the window keeps updating.
- During a mission, pressing q or ESC or showing an open palm makes the drone stop and hover immediately, then land; a takeoff or landing in progress is completed first.

### Control priority

When several loaded features control the drone at the same time, the priority is:

| Movement | Priority, high to low |
|---|---|
| yaw | gestures, face tracking, keyboard a/d |
| up/down | gestures, keyboard w/s |
| forward/back/left/right | arrow keys only |
| front too close | ToF overrides everything and forces a landing |

The features also use different speeds (rc values from −100 to 100):

| Source | Speed | Parameter |
|---|---|---|
| arrow keys, w/s | 50 | `KEY_SPEED` |
| a/d | 50 | `KEY_YAW_SPEED` |
| gestures (up/down and turning) | 30 | `GESTURE_SPEED` |
| face tracking (turning) | proportional to how far the face is off center, up to 100 | `FACE_PID` |
| missions | move by distance, at the speed set in the drone (query it with key 1) | |

When the face is in the center, face tracking stops the turning, so a/d doesn't turn the drone either.

### Safety features

| Feature | What it does |
|---|---|
| ToF collision avoidance | in manual flight, measures the distance ahead every iteration and lands below 30 cm or after 3 failed measurements in a row; below 30 cm with `led` loaded, the light turns red and shows a red X, cleared at the next takeoff |
| Collision avoidance in missions | measures before every forward move or forward flip; aborts the mission and lands if there isn't enough room, or if 3 measurements in a row fail |
| Splitting long moves | forward moves in missions are split into parts of at most 50 cm, measuring before each part |
| Low battery | lands automatically below 10% battery |
| Smooth landing | stops moving and hovers 1 s before landing |
| Preventing auto-landing | while waiting for a completion reply, sends a stop-moving command once the drone has been still for 5 s, so it keeps hovering |
| Safe exit | on ESC, Ctrl+C or a program error, aborts the mission and waits for the landing before closing the video stream |
| Detecting self-landing | when the Tello lands by itself (e.g. no command for 15 s, battery too low), the motor running time shows it, the program marks it as on the ground, and e can take off again |
| Always able to land | pressing q or quitting checks whether the motors are spinning as well as the recorded state, so it lands even if the program wrongly thinks it is on the ground |
| Frozen video | with no new frame for over 1 s, gestures and face tracking pause, so a frozen frame can't keep the drone rising or turning |
| Main loop stall warning | in flight, when one main-loop iteration takes over 0.5 s, prints how long it stalled and which feature took longest; during the stall the drone keeps the last speed it received |

### Log files

Once loading modules and checking settings pass, every run of `main.py` except `--dry-run` creates a `date_time.log` in the `logs` folder and prints its name. Each line has a millisecond time stamp, and the log records:

| Content | Example |
|---|---|
| every message printed in the terminal | `The drone landed by itself …` |
| commands sent, their replies and the wait time | `EXT mled g 0000… → matrix ok (35 ms)` |
| commands without a reply, and skipped replies | `EXT mled u g 1.5 … → no reply (waited 0.5 s, skipped ['tof 481'])` |
| `rc` sent when the speeds change | `rc 0 50 0 0` |
| the drone state once per second | `state h=80 tof=90 bat=76 time=12 temph=68 …` |
| keys pressed, except movement keys, and missions starting and ending | `Pressed q`, `Mission start: land` |

When something goes wrong on the real drone, open the newest file in `logs` and read back from the time of the problem.

## 6. On-screen information

With `video` loaded, the top left of the window shows, from top to bottom:

| Text | Meaning |
|---|---|
| `Battery: 78%` | live battery, read from the drone's state packets every frame, without sending commands |
| `FPS: 12` | how many times per second the window updates; the lower it is, the slower the controls and collision avoidance react |
| `Temp: 68C` | highest mainboard temperature; the SDK 3.0 user guide says the drone shuts down when too hot |
| `VIDEO FROZEN 1.2s` (red) | the video is frozen and gestures and face tracking are paused; `FPS` doesn't drop when the video freezes |
| `Face: Found`, `Face: None` | face tracking found or didn't find a face |
| `Face: Landed`, `Face: paused` | the drone is still on the ground, or face tracking is paused during a mission |
| `Hands: 1` | the number of hands detected |
| `Index: 0.45 (point >= 0.70)` | index finger length as a multiple of the palm size; it counts as straight at the value on the right; used for tuning `GESTURE_POINT_LEN` |
| `Gesture: UP` | the gesture in effect |
| `Gesture: UP ignored (change hand first)` | the gesture was already showing when a takeoff or mission finished, and doesn't count |
| `Speed: 100 cm/s` etc. | the result of the last 1, 2 or 3 query; not updated automatically |
| `Front: 850 mm` | distance ahead measured by the ToF; red means too close |
| `Front: out of range` | no valid ToF reading: nothing within about 1.2 m, or the reading failed |
| `Mission: snail` | the running mission |

After a battery query, both `Battery:` and `Battery?:` appear; the live battery is the first one. Without `video` there is no window; the terminal shows the battery at startup, before the snail takes off, and in battery messages.

## 7. Error handling

### Errors before takeoff

Each of the four startup steps listed in "Connecting to the real drone" checks the following; any problem ends the program and the drone doesn't take off:

| Step | What is checked |
|---|---|
| Load modules | typos in LOAD, modules loaded twice, modules both pasted and listed in LOAD, syntax errors, missing packages, out-of-range parameters, names clashing between modules or with `main.py` |
| Check settings | missing required modules, key or command conflicts, key names that don't exist, mistyped command-line arguments |
| Connect to the drone | whether the drone can be reached |
| Initialize | whether the expansion board answers `led` and `tof`, whether the video stream opens, whether the face classifier loads |

The program lists every problem at once, each with the reason and a fix, for example:

```
[Error 1] 'face', 'photo': 'video' must be loaded first
    → Add 'video' to LOAD, e.g. LOAD = ['face', 'photo', 'video']
    → or paste the whole features/video.py into the "Paste feature modules here" section of main.py
```

For a typo in LOAD the program guesses the name you meant; a syntax error shows the line number; a key conflict lists the keys still free. After fixing, run `python main.py --dry-run` to confirm the problems are gone before connecting to the drone.

### Failures and aborts

Problems in flight don't end the program. When a mission runs into trouble:

| Case | Cause | What the drone does |
|---|---|---|
| Failure | a step was rejected by the Tello, or the connection was lost | hovers in place and can still be flown with the keyboard; except the snail, which lands first and then prints the error |
| Abort | q, ESC or an open palm, or ToF found the front unsafe | lands |

The tables below list the messages the terminal may print, grouped by kind; `…` stands for a command name or value that varies.

### Commands that can't run

| Terminal message | Cause | What the drone does |
|---|---|---|
| `"…" is still running, wait for it to finish` | another feature key was pressed during a mission | ignores the key press and continues the mission |
| `Bad command format: …` | in text mode, an SDK command has the wrong format, e.g. `forward` without a distance | nothing |
| `Unknown command: … (type h for help)` | in text mode, the command is neither built in, an SDK command, nor a loaded feature's command | nothing |
| `Take off before flipping` | a flip key was pressed on the ground | nothing |
| `Already in the air (…)` | e was pressed in flight; if the drone actually landed by itself, the program notices only about 3 s later | nothing; press e again after it notices |
| `Battery …% is below …%, cannot …`, `Battery unknown, cannot …` | the battery is below the threshold of a flip (50%), the combo (50%) or the snail (30%), or has no reading | nothing |
| `"…" failed: … failed: error` | the Tello rejected a step of the mission | stops the mission and hovers in place |

### Communication problems

| Terminal message | Cause | What the drone does |
|---|---|---|
| `…: the drone did not move, the command was probably lost; resending (retry 1)` | the command was lost on the way to the drone | resends it, at most 3 sends in total |
| `…: the completion reply did not come back, but the drone did move; going on to the next step` | the completion reply was lost on the way back to the computer | waits for the drone to settle, then goes on to the next step |
| `"…" failed: … got no response after 3 sends` | the connection was lost; if "unrecognized replies received meanwhile" follows, the drone replied with something the program didn't recognize | stops the mission |
| `The expansion board did not reply correctly to "EXT …" (reply: …); resending in 1 s` | an LED command got no correct reply, e.g. a lost packet | the main loop stalls at most 0.5 s; resent after 1 s, and the lights may show the old pattern meanwhile |
| `The expansion board did not reply correctly 5 times in a row; the lights will no longer update…` | the expansion board keeps not replying, e.g. a loose cable | stops sending LED commands; flying is not affected |
| `Main loop stalled … s; the slowest was …` | in flight, one main-loop iteration took over 0.5 s | the drone keeps the last speed it received during the stall; the message names the slowest feature |
| `Video frozen (…)`, `Video resumed` | no new frame for over 1 s, usually unstable Wi-Fi | gestures and face tracking pause; the keyboard still works |
| `Landing failed: …` | the land command didn't succeed, e.g. the drone already landed by itself | if the drone is actually on the ground, the program marks it as landed; otherwise it tries to land once more when the program ends |

The first two messages also appear for takeoff and landing.

### Aborts and automatic landing

| Terminal message | Cause | What the drone does |
|---|---|---|
| `Aborting "…", landing after it stops` | q, ESC or an open palm during a mission | stops, then lands |
| `Cancelled … queued command(s)` | in text mode, l was typed during a mission | cancels the queued commands, then aborts the mission and lands |
| `Front … mm, not enough for …` | before a forward move or forward flip in a mission, the ToF found too little room ahead | aborts the mission and lands |
| `Aborted "…": cannot measure the distance ahead, so … cannot be confirmed safe` | before a forward move or forward flip in a mission, 3 measurements in a row failed | aborts the mission and lands |
| `Front … mm, too close, forcing a landing!` | in manual flight, the ToF found the front too close | lands |
| `Cannot measure the distance ahead … times in a row, forcing a landing!` | in manual flight, 3 ToF measurements in a row failed, e.g. the expansion board cable came loose | lands |
| `Gesture: open palm → land` | an open palm was detected | lands |
| `Battery at …%, below 10%; landing automatically` | the battery dropped below 10% | lands |
| `Landing` | q, an open palm, low battery or a ToF forced landing, with no mission running | lands |
| `The drone landed by itself (…); you can take off again` | the Tello landed by itself, e.g. no command for 15 s or battery too low | already on the ground; the program marks it as landed, and e can take off again |

### Program errors and interruptions

| Terminal message | Cause | What the drone does |
|---|---|---|
| an error starting with `Traceback` | a bug in the program | aborts the mission and lands, then the program ends |
| `KeyboardInterrupt` | Ctrl+C was pressed in the terminal | aborts the mission, waits for the drone to stop and land, then the program ends |

## 8. Writing a new feature

When no existing module does what you need, add one from the template `features/template.py`:

1. Copy `features/template.py` under a new name, e.g. `spin.py`, and replace every `myfeat` in it with the new name. Every parameter, variable and function name must start with the feature name, e.g. `SPIN_SPEED`, `spin_do`: all modules share one global scope, and when names clash the module loaded later replaces the earlier one. At startup the program compares the top-level names of every module and lists an error, without taking off, when one clashes with `main.py` or another module; the same goes for changing a `main.py` variable with `global` inside a function. Assigning a number or string to a `main.py` parameter, e.g. `KEY_SPEED = 30`, is allowed and only prints a note.
2. Fill in the hook functions you need and delete the rest:
   - To trigger an action with a key or command, fill in `actions=[action('m', 'spin', 'description', function)]`, and send commands in the action with `step('cw 90')`.
   - To keep influencing the flight, fill in `control(vals)` and modify `vals = [left/right, forward/back, up/down, yaw]`.
   - To do something before each mission step, fill in `before_step(cmd)`.
   - To show text in the window, fill in `draw(img)` and add a line of English with `overlay('text')`.
3. Add the new module to `LOAD`, check it with `python main.py --dry-run`, then test it with the simulator.

A module doesn't need to import `main.py`; it can use the framework's tools such as `me`, `S`, `step`, `ask` and `request_land` directly. The full list and usage are at the top of the template.
