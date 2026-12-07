"""
tellosim.py: a virtual Tello / RoboMaster TT drone simulator

Runs your drone program without a real drone, with no changes to the program itself.
The simulator catches the UDP packets the program sends and lets a "virtual drone" handle and answer them, just like a real connection.

Supports:
  - programs written with djitellopy (e.g. main.py)
  - programs that send SDK commands over a plain UDP socket; several drones can be simulated at once
  - the RoboMaster TT expansion board: top LED, 8x8 dot matrix, front ToF (EXT commands)
  - camera view: the computer's webcam (or a built-in test scene) serves as the drone camera,
    and the view moves as the drone turns, rises, descends and moves around

Usage (run in the folder containing main.py, one at a time):
  python tellosim.py main.py --load=snail,led   arguments the simulator doesn't know are passed to the program
  python tellosim.py my_flight.py               works for other drone programs too; give a file name or path

  Use the keyboard in the program's pygame window as usual; if the program has no quit key, press Ctrl+C in the terminal to end the simulation.

Common options:
  --camera webcam|test|PATH           drone camera source: webcam, test, or an image / video path (default webcam; falls back to the test scene if it can't open)
  --wall 150                          put a wall 150 cm straight ahead of the takeoff point, to test front ToF collision avoidance
  --battery 80                        starting battery (%)
  --no-kit                            no TT expansion kit (a plain Tello); EXT commands get no reply
  --takeoff-time 5                    seconds takeoff takes before replying ok
  --keys "e@1 UP@8-10 q@14"           press keys automatically, without a pygame window: KEY@sec = tap, KEY@sec-sec = hold
                                      (time counts from when the program calls kp.init(); takeoff takes about 5 s, and movement keys have no effect meanwhile)
  --duration 20                       end the program this many seconds after it starts
                                      (with --keys but no --duration, it ends 5 s after the last key is released)
  --headless                          show no windows (neither the program's OpenCV windows nor the simulator panel)
  --snapshot last.png                 at the end, save the program's last cv2.imshow frame to a file
  --verbose                           show every command received (including rc and queries)

Communication faults (to test how the program handles unstable Wi-Fi):
  --drop-cmd "forward"                drop the first command starting with forward, as if lost on the way to the drone
                                      (repeatable; each one drops one command, e.g. three of them drop three in a row)
  --drop-reply "cw"                   drop the reply to the first command starting with cw, as if lost on the way back
                                      (the drone did receive and run it, the computer just never gets the ok; repeatable)
  --drop-reply "EXT tof?@8-60"        with @start-end seconds: drop every match in that time window (time counts from simulator start)
  --drop-cmd "@15-21" --drop-reply "@15-21"
                                      an empty command prefix means all commands: every command and reply between 15 and 21 s is lost,
                                      simulating a 6 s Wi-Fi outage
  --slow-reply "EXT mled=1.5"         replies to commands starting with EXT mled arrive 1.5 s late (repeatable)
  --loss 0.1                          every command (except rc) and every reply has a 10% chance of being lost
  --seed 1                            random seed for --loss; fixed, the losses fall in the same places every run
  --drop-dense                        when a command is sent less than 0.1 s after the previous one, before its reply,
                                      a real drone may not respond: the simulator ignores that command
  --no-video                          streamon replies ok, but no video is sent (simulates a firewall blocking the video)
  --freeze-video 8-12                 freeze the video from 8 to 12 s (time counts from simulator start; repeatable):
                                      as on a real drone with unstable Wi-Fi, djitellopy keeps returning the same old frame without an error

Real drone behavior simulated (based on the Tello SDK 2.0 / RoboMaster TT SDK 3.0 user guides and community reports):
  - command must be sent first to enter SDK mode; until then no other command gets a reply
  - one action command at a time: an action command received before the current one finishes replies error and doesn't run
  - takeoff, moves and turns reply ok only when finished; rc commands get no reply
  - a flip turns the drone a full circle, so pitch or roll passes through large angles
  - after running a command, it auto-lands if no command arrives for 15 s
  - streamon must be sent before there is video
  - state packets go to the computer's port 8890 every 0.1 s; EXT tof? replies the distance ahead (mm), 8191 beyond 1.2 m (real drone log)
  - the expansion board's top LED replies led ok and the dot matrix replies matrix ok, based on the official firmware source and real drone tests
    (the SDK 3.0 user guide says mled ok, which differs from real drones)

What the simulator can't reveal is listed under "Simulator options" in README.md.
The simulator only provides the environment; the tests in the tests folder judge whether the program behaves correctly.
"""
import argparse
import math
import multiprocessing
import os
import queue
import random
import re
import runpy
import socket
import sys
import threading
import time
import traceback
import types
import heapq
import _thread

REAL_SOCKET = socket.socket

# ========== Virtual environment parameters ==========
CONTROL_PORT = 8889        # port where the drone receives commands
STATE_PORT = 8890          # port where the computer receives state packets
PC_IP = "192.168.10.2"     # IP of the computer on the virtual network
REPLY_LATENCY = 0.02       # reply latency (s)
HOVER_HEIGHT = 80          # hover height after takeoff (cm)
MIN_HEIGHT = 20            # lowest height in flight (cm)
LAND_TIME = 3.0            # time landing takes (s)
MOVE_OVERHEAD = 0.8        # extra acceleration/deceleration time for move and turn commands (s)
ROTATE_SPEED = 90.0        # cw / ccw turn rate (deg/s)
RC_SPEED = 1.0             # rc forward/back/left/right/up/down: 1 unit = 1 cm/s
RC_YAW_RATE = 1.0          # rc yaw: 1 unit = 1 deg/s
AUTO_LAND_SECONDS = 15     # auto-land after this many seconds without a command
TOF_MAX_CM = 120           # max front ToF range (cm); beyond it the reply is TOF_OUT_OF_RANGE
TOF_OUT_OF_RANGE = 8191    # front ToF reply when nothing is in range
VIEW_W, VIEW_H = 960, 720  # Tello video resolution
FOV_H = 82.6               # Tello horizontal field of view (deg)
PPD = VIEW_W / FOV_H       # pixels per degree
PX_PER_CM = 2.5            # pixels an object 1.5 m away moves in the view per 1 cm of vertical or sideways movement
SUBJECT_DIST = 150.0       # the subject is assumed to be 1.5 m away (for scaling with forward/back movement)
PANO_W = int(360 * PPD)    # width of the test scene panorama (one full turn)
PANO_H = VIEW_H + 600      # panorama height (300 px above and below for rising/descending)
PANO_CX, PANO_CY = PANO_W // 2, PANO_H // 2

COLOR_NAMES = {(0, 0, 0): "off", (255, 0, 0): "red", (0, 255, 0): "green", (0, 0, 255): "blue",
               (255, 255, 0): "yellow", (255, 0, 255): "purple", (0, 255, 255): "cyan", (255, 255, 255): "white"}


def color_name(rgb):
    return COLOR_NAMES.get(tuple(rgb), "RGB(%d,%d,%d)" % tuple(rgb))


def describe_pattern(pattern):
    if not pattern.strip("0"):
        return "all off"
    names = {"r": "red", "b": "blue", "p": "purple"}
    return ", ".join("%s %d dots" % (names[c], pattern.count(c)) for c in "rbp" if pattern.count(c))


# ========== Output messages ==========
class SimLog:
    def __init__(self, verbose):
        self.verbose = verbose
        self.lock = threading.Lock()
        self.warnings = {}   # (who, key) -> [message, count]
        self.quiet = False

    def info(self, who, text):
        if self.quiet:
            return
        with self.lock:
            print("[SIM %s] %s" % (who, text), flush=True)

    def debug(self, who, text):
        if self.verbose:
            self.info(who, text)

    def warn(self, who, text, key=None):
        key = (who, key or text)
        with self.lock:
            first = key not in self.warnings
            if first:
                self.warnings[key] = [text, 0]
            self.warnings[key][1] += 1
        if first or self.verbose:
            self.info(who, "[Note] " + text)


# ========== Timer: run a function after a given time ==========
class Scheduler(threading.Thread):
    def __init__(self, log):
        super().__init__(daemon=True, name="sim-scheduler")
        self.log = log
        self.heap = []
        self.cond = threading.Condition()
        self.count = 0

    def call_later(self, delay, fn, *args):
        with self.cond:
            self.count += 1
            heapq.heappush(self.heap, (time.time() + delay, self.count, fn, args))
            self.cond.notify()

    def run(self):
        while True:
            with self.cond:
                while not self.heap or self.heap[0][0] > time.time():
                    self.cond.wait(None if not self.heap else self.heap[0][0] - time.time())
                _, _, fn, args = heapq.heappop(self.heap)
            try:
                fn(*args)
            except Exception:
                self.log.info("simulator", "internal error:\n" + traceback.format_exc())


# ========== Virtual UDP socket (replaces socket.socket in the program) ==========
class VirtualUDPSocket:
    def __init__(self, net):
        self.net = net
        self.port = None
        self.inbox = queue.Queue()
        self.timeout = None
        self.closed = False
        self.remote = None

    def bind(self, address):
        port = int(address[1]) or self.net.ephemeral_port()
        self.net.bind(self, port)
        self.port = port

    def sendto(self, data, *args):
        address = args[-1]
        if self.closed:
            raise OSError(10038, "An operation was attempted on something that is not a socket (socket closed)")
        if self.port is None:
            self.bind(("", 0))
        self.net.send(bytes(data), (PC_IP, self.port), (address[0], int(address[1])))
        return len(data)

    def recvfrom(self, bufsize, flags=0):
        deadline = None if self.timeout is None else time.time() + self.timeout
        while True:
            if self.closed:
                raise OSError(10038, "An operation was attempted on something that is not a socket (socket closed)")
            try:
                data, address = self.inbox.get(timeout=0.1)  # check every 0.1 s so Ctrl+C can interrupt
                return data[:bufsize], address
            except queue.Empty:
                if deadline is not None and time.time() >= deadline:
                    raise socket.timeout("timed out")

    def recv(self, bufsize, flags=0):
        return self.recvfrom(bufsize)[0]

    def connect(self, address):
        self.remote = (address[0], int(address[1]))

    def send(self, data, flags=0):
        return self.sendto(data, self.remote)

    def settimeout(self, value):
        self.timeout = value

    def gettimeout(self):
        return self.timeout

    def setblocking(self, flag):
        self.timeout = None if flag else 0.0

    def setsockopt(self, *args):
        pass

    def getsockopt(self, *args):
        return 0

    def getsockname(self):
        return ("0.0.0.0", self.port or 0)

    def fileno(self):
        return -1

    def close(self):
        if not self.closed:
            self.closed = True
            self.net.unbind(self)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


class SocketFactory:
    """Replaces socket.socket: UDP goes over the virtual network, everything else (TCP etc.) uses a real socket."""
    net = None

    def __new__(cls, family=socket.AF_INET, type=socket.SOCK_STREAM, proto=0, fileno=None):
        if family == socket.AF_INET and type == socket.SOCK_DGRAM and fileno is None:
            return VirtualUDPSocket(cls.net)
        return REAL_SOCKET(family, type, proto, fileno)


# ========== Virtual network ==========
class VirtualNetwork:
    def __init__(self, sim):
        self.sim = sim
        self.lock = threading.Lock()
        self.ports = {}
        self.drones = {}
        self.next_port = 50000

    def ephemeral_port(self):
        with self.lock:
            self.next_port += 1
            return self.next_port

    def bind(self, sock, port):
        with self.lock:
            if port in self.ports and self.ports[port] is not sock and not self.ports[port].closed:
                raise OSError(10048, "Only one usage of each socket address (protocol/network address/port) is normally permitted.")
            self.ports[port] = sock

    def unbind(self, sock):
        with self.lock:
            if self.ports.get(sock.port) is sock:
                del self.ports[sock.port]

    def drone(self, ip, create=True):
        with self.lock:
            if ip not in self.drones and create:
                self.drones[ip] = VirtualTello(self.sim, ip)
                self.sim.log.info(ip, "virtual drone created (the program sent its first packet to this IP)")
            return self.drones.get(ip)

    def send(self, data, src, dst):
        ip, port = dst
        if port == CONTROL_PORT:
            self.drone(ip).receive(data, src)
        else:
            self.sim.log.warn("network", "packet to %s:%d has no receiver (the drone receives commands only on port %d)" % (ip, port, CONTROL_PORT), key="dst:%s:%d" % dst)

    def deliver(self, data, src, port):
        with self.lock:
            sock = self.ports.get(port)
        if sock is not None and not sock.closed:
            sock.inbox.put((data, src))


# ========== Communication faults: drop or delay commands and replies as the options say ==========
class Faults:
    def __init__(self, opts):
        self.t0 = time.time()  # time windows count from simulator start
        self.drop_cmd = [self._rule(r) for r in opts.drop_cmd or []]      # "drop command" rules
        self.drop_reply = [self._rule(r) for r in opts.drop_reply or []]  # "drop reply" rules
        self.slow = []                                                     # (command prefix, delay in seconds)
        for item in opts.slow_reply or []:
            prefix, sep, seconds = item.rpartition("=")
            if not sep or not prefix:
                raise ValueError("--slow-reply must be \"command prefix=seconds\", e.g. \"EXT mled=1.5\": %s" % item)
            self.slow.append((prefix, float(seconds)))
        self.freeze = []                                                   # time windows of frozen video (start s, end s)
        for item in opts.freeze_video or []:
            m = re.fullmatch(r"(\d+(?:\.\d+)?)-(\d+(?:\.\d+)?)", item)
            if not m or float(m.group(1)) >= float(m.group(2)):
                raise ValueError("--freeze-video must be \"start-end\" in seconds, e.g. 8-12: %s" % item)
            self.freeze.append((float(m.group(1)), float(m.group(2))))
        if not 0 <= opts.loss < 1:
            raise ValueError("--loss must be between 0 and 1: %s" % opts.loss)
        self.loss = opts.loss
        self.rng = random.Random(opts.seed)
        self.lock = threading.Lock()
        self.counts = {"cmd": 0, "reply": 0, "slow": 0, "dense": 0}

    # "command prefix": drop the first match, then the rule is used up
    # "command prefix@start-end": drop every match in that time window; an empty prefix means all commands (simulates a Wi-Fi outage)
    @staticmethod
    def _rule(text):
        m = re.fullmatch(r"(.*)@(\d+(?:\.\d+)?)-(\d+(?:\.\d+)?)", text)
        if m:
            start, end = float(m.group(2)), float(m.group(3))
            if start >= end:
                raise ValueError("the start of a time window must be before its end: %s" % text)
            return [m.group(1), start, end]
        if "@" in text:
            raise ValueError("a time window must be \"command prefix@start-end\", e.g. \"EXT tof?@8-60\": %s" % text)
        return [text, None, None]

    def _take(self, rules, cmd):
        now = time.time() - self.t0
        with self.lock:
            for i, (prefix, start, end) in enumerate(rules):
                if not cmd.startswith(prefix):
                    continue
                if start is None:
                    del rules[i]
                    return True
                if start <= now < end:
                    return True
        return False

    def _chance(self):
        with self.lock:
            return self.loss > 0 and self.rng.random() < self.loss

    # Whether this command is lost on the way to the drone; returns the reason if so, otherwise None
    def lose_cmd(self, cmd):
        if self._take(self.drop_cmd, cmd):
            reason = "--drop-cmd"
        elif not cmd.startswith("rc ") and self._chance():
            reason = "--loss"
        else:
            return None
        self.counts["cmd"] += 1
        return reason

    # Whether the reply to this command is lost on the way back to the computer; cmd is the command this reply belongs to
    def lose_reply(self, cmd):
        if cmd and self._take(self.drop_reply, cmd):
            reason = "--drop-reply"
        elif self._chance():
            reason = "--loss"
        else:
            return None
        self.counts["reply"] += 1
        return reason

    # Whether the video is frozen right now (--freeze-video)
    def video_frozen(self):
        now = time.time() - self.t0
        return any(start <= now < end for start, end in self.freeze)

    def delay(self, cmd):
        for prefix, seconds in self.slow:
            if cmd and cmd.startswith(prefix):
                self.counts["slow"] += 1
                return seconds
        return 0.0


# ========== Virtual drone ==========
ACTIONS =("takeoff", "land", "up", "down", "left", "right", "forward", "back", "cw", "ccw", "flip", "go")
OK_NO_EFFECT = ("mon", "moff", "mdirection", "motoron", "motoroff", "setfps", "setbitrate", "setresolution", "port", "wifisetchannel")


class VirtualTello:
    def __init__(self, sim, ip):
        self.sim = sim
        self.ip = ip
        self.log = sim.log
        self.lock = threading.RLock()
        self.kit = not sim.opts.no_kit
        self.battery = float(sim.opts.battery)
        self.sdk = False
        self.flying = False
        self.height = 0.0
        self.yaw = 0.0
        self.x = 0.0              # positive to the right (cm), relative to the heading at takeoff
        self.y = 0.0              # positive forward (cm)
        self.vel = (0.0, 0.0, 0.0)
        self.speed = 100
        self.stream_on = False
        self.rc = (0, 0, 0, 0)
        self.action = None
        self.motor_time = 0.0
        now = time.time()
        self.last_input = now
        self.last_done = now
        self.state_to = None
        self.led = {"mode": "solid", "c1": (0, 0, 0), "c2": (0, 0, 0), "hz": 0.0}
        self.matrix = {"mode": "off", "pattern": "", "dir": "", "hz": 0.0, "t0": now, "text": "", "color": ""}
        self.prev_cmd = None      # (command, time sent, replied yet)
        self.last_cmd = ""
        self.last_reply = ""
        self.rc_log = (0.0, None)
        self.wall_hit = False
        self.stats = {"cmds": 0, "rc": 0, "takeoff": 0, "land": 0, "autoland": 0, "rejected": 0, "max_h": 0.0}

    # ---------- Receiving commands ----------
    def receive(self, data, src):
        try:
            cmd = data.decode("utf-8").strip()
        except UnicodeDecodeError:
            self.log.warn(self.ip, "received unreadable data (not UTF-8 text)")
            return
        reason = self.sim.faults.lose_cmd(cmd)
        if reason:
            self.log.info(self.ip, "[fault] command \"%s\" lost on the way to the drone (%s)" % (cmd, reason))
            return
        now = time.time()
        with self.lock:
            self.stats["cmds"] += 1
            self.last_input = now
            if not cmd.startswith("rc "):
                dense = self._check_spacing(cmd, now)
                if dense and self.sim.opts.drop_dense:
                    self.sim.faults.counts["dense"] += 1
                    self.log.info(self.ip, "[fault] \"%s\" sent too densely; like a real drone, no reply and not executed (--drop-dense)" % cmd)
                    return
                self.prev_cmd = [cmd, now, False]
                self.last_cmd = cmd
            if cmd != "command" and not self.sdk:
                self.log.warn(self.ip, "received \"%s\" before command entered SDK mode; a real drone would not reply" % cmd, key="before_sdk")
                return
            reply = self._handle(cmd, src, now)
        if reply is not None:
            self._reply(reply, src, cmd)

    # Returns True if this command is sent less than 0.1 s after the previous one, before its reply (commands too dense)
    def _check_spacing(self, cmd, now):
        prev = self.prev_cmd
        if prev and not prev[2] and now - prev[1] < 0.1:
            if not self.sim.opts.drop_dense:
                self.log.warn(self.ip, "\"%s\" was sent after \"%s\" (%.3f s later) before its reply arrived; djitellopy's comments say a real drone may not respond to commands sent too densely"
                              % (cmd, prev[0], now - prev[1]), key="spacing:%s>%s" % (prev[0], cmd))
            return True
        return False

    # cmd is the command this reply belongs to, used for --drop-reply and --slow-reply
    def _reply(self, text, src, cmd=None):
        reason = self.sim.faults.lose_reply(cmd)
        if reason:
            # the drone did receive and handle it; only the reply never reached the computer
            with self.lock:
                if self.prev_cmd:
                    self.prev_cmd[2] = True
            self.log.info(self.ip, "[fault] \"%s\": its reply \"%s\" was lost on the way back to the computer (%s)" % (cmd, text, reason))
            return
        delay = self.sim.faults.delay(cmd)
        if delay:
            self.log.info(self.ip, "[fault] \"%s\": its reply \"%s\" arrived %.1f s late (--slow-reply)" % (cmd, text, delay))

        def send():
            with self.lock:
                self.last_reply = text
                if self.prev_cmd:
                    self.prev_cmd[2] = True
            self.log.debug(self.ip, "reply %s" % text)
            self.sim.net.deliver(text.encode("utf-8"), (self.ip, CONTROL_PORT), src[1])
        self.sim.scheduler.call_later(REPLY_LATENCY + delay, send)

    def _handle(self, cmd, src, now):
        parts = cmd.split()
        name = parts[0] if parts else ""
        args = parts[1:]
        if name != "rc":
            self.log.debug(self.ip, "received %s" % cmd)
        if name == "command":
            if not self.sdk:
                self.log.info(self.ip, "received command: entering SDK mode, sending state packets every 0.1 s")
            self.sdk = True
            self.state_to = src[0]
            return "ok"
        if name == "rc":
            return self._rc(args, now)
        if name == "emergency":
            self.action = None
            if self.flying:
                self.log.warn(self.ip, "received emergency: motors stopped at once; a real drone would fall out of the sky", key="emergency")
            self.flying = False
            self.height = 0.0
            self.rc = (0, 0, 0, 0)
            return "ok"
        if name == "stop":
            if self.action and self.action["name"] not in ("takeoff", "land"):
                self.log.info(self.ip, "received stop: stopping \"%s\" and hovering in place" % self.action["cmd"])
                self.action = None
                self.last_done = now
            self.rc = (0, 0, 0, 0)
            return "ok" if self.flying else "error"
        if name == "EXT":
            return self._ext(cmd[4:].strip())
        if name.endswith("?"):
            return self._read(name)
        if name in ("streamon", "streamoff"):
            on = name == "streamon"
            if on and self.sim.opts.no_video:
                self.log.warn(self.ip, "received streamon: replying ok but sending no video (--no-video, simulating a firewall blocking the video)", key="no_video")
                return "ok"
            if on != self.stream_on:
                self.log.info(self.ip, "video stream %s" % ("on" if on else "off"))
            self.stream_on = on
            return "ok"
        if name == "speed":
            try:
                value = int(float(args[0]))
            except (IndexError, ValueError):
                return "error"
            if not 10 <= value <= 100:
                self.log.warn(self.ip, "speed %s is out of range 10-100" % args[0], key="speed_range")
                return "error"
            self.speed = value
            return "ok"
        if name in ACTIONS:
            return self._start_action(name, args, cmd, src, now)
        if name in OK_NO_EFFECT:
            self.log.info(self.ip, "received %s (the simulator just replies ok, with no simulated effect)" % cmd)
            return "ok"
        if name in ("curve", "jump", "throwfly", "wifi", "ap", "reboot", "multiwifi"):
            self.log.warn(self.ip, "the simulator does not support \"%s\"; replying error" % name, key="unsupported:" + name)
            return "error"
        self.log.warn(self.ip, "unknown command \"%s\"" % cmd, key="unknown:" + name)
        return "unknown command: " + cmd

    def _rc(self, args, now):
        self.stats["rc"] += 1
        try:
            values = tuple(max(-100, min(100, int(float(v)))) for v in args)
            if len(values) != 4:
                raise ValueError
        except ValueError:
            self.log.warn(self.ip, "bad rc command format: rc %s (needs 4 numbers)" % " ".join(args), key="rc_format")
            return None
        if not self.flying or self.action is not None:
            self.rc = (0, 0, 0, 0)   # on the ground or during an action, rc has no effect
            return None
        if values != self.rc:
            self.log.debug(self.ip, "rc %d %d %d %d" % values)
            last_time, last_values = self.rc_log
            if not self.log.verbose and (now - last_time >= 1.0 or values == (0, 0, 0, 0)) and values != last_values:
                self.log.info(self.ip, "rc left/right %d, forward/back %d, up/down %d, yaw %d" % values)
                self.rc_log = (now, values)
        self.rc = values
        return None

    def _read(self, name):
        if name == "battery?":
            return str(int(self.battery))
        if name == "speed?":
            return str(self.speed)
        if name == "time?":
            return str(int(self.motor_time))
        if name == "height?":
            return str(int(self.height))
        if name == "temp?":
            return "60"
        if name == "attitude?":
            return "pitch:%d;roll:%d;yaw:%d;" % (self.attitude() + (int(self.yaw),))
        if name == "baro?":
            return str(int(self.height / 100))
        if name == "tof?":
            return "%dmm" % ((int(self.height) + 10 if self.flying else 10) * 10)
        if name == "wifi?":
            return "90"
        if name == "sdk?":
            return "30"
        if name == "sn?":
            return "0TQZSIMULATOR01"
        if name == "hardware?":
            return "RMTT" if self.kit else "TELLO"
        self.log.warn(self.ip, "unknown query command \"%s\"" % name, key="unknown:" + name)
        return "unknown command: " + name

    # ---------- RoboMaster TT expansion board ----------
    def _ext(self, sub):
        if not self.kit:
            self.log.warn(self.ip, "no expansion kit (--no-kit): EXT command \"%s\" gets no reply" % sub, key="no_kit")
            return None
        p = sub.split()
        if not p:
            return "error"
        if sub == "tof?":
            return "tof %d" % self.front_tof_mm()
        if p[0] == "led":
            return self._ext_led(p[1:])
        if p[0] == "mled":
            return self._ext_mled(p[1:], sub)
        if sub == "version?":
            return "esp32v1.0.0.0"
        self.log.warn(self.ip, "unknown expansion command \"EXT %s\"" % sub, key="ext_unknown:" + p[0])
        return "error"

    def _ext_led(self, a):
        try:
            if len(a) == 3:
                c1 = tuple(int(v) for v in a)
                led = {"mode": "solid", "c1": c1, "c2": (0, 0, 0), "hz": 0.0}
                text = "top LED: %s" % color_name(c1)
            elif len(a) == 5 and a[0] == "br":
                c1 = tuple(int(v) for v in a[2:5])
                led = {"mode": "breath", "c1": c1, "c2": (0, 0, 0), "hz": float(a[1])}
                text = "top LED: %s breathing %s Hz" % (color_name(c1), a[1])
            elif len(a) == 8 and a[0] == "bl":
                c1, c2 = tuple(int(v) for v in a[2:5]), tuple(int(v) for v in a[5:8])
                led = {"mode": "blink", "c1": c1, "c2": c2, "hz": float(a[1])}
                text = "top LED: %s / %s alternating %s Hz" % (color_name(c1), color_name(c2), a[1])
            else:
                raise ValueError
            if not all(0 <= v <= 255 for v in led["c1"] + led["c2"]):
                raise ValueError
        except ValueError:
            self.log.warn(self.ip, "bad LED command format: EXT led %s" % " ".join(a), key="led_format")
            return "led error"
        if led != self.led:
            self.log.info(self.ip, text)
        self.led = led
        return "led ok"

    def _ext_mled(self, a, sub):
        bad = lambda: (self.log.warn(self.ip, "bad dot matrix command format: EXT %s" % sub, key="mled_format"), "matrix error")[1]
        valid = lambda s: len(s) <= 64 and not set(s) - set("rbp0")
        now = time.time()
        if not a:
            return bad()
        if a[0] == "g" and len(a) == 2:
            if not valid(a[1]):
                self.log.warn(self.ip, "dot matrix patterns may only use r, b, p, 0, up to 64 characters: %s" % a[1], key="mled_pattern")
                return "matrix error"
            new = {"mode": "static", "pattern": a[1].ljust(64, "0"), "dir": "", "hz": 0.0, "t0": now, "text": "", "color": ""}
            text = "matrix: still pattern (%s)" % describe_pattern(new["pattern"])
        elif a[0] in ("l", "r", "u", "d") and len(a) >= 4:
            try:
                hz = float(a[2])
            except ValueError:
                return bad()
            if not 0.1 <= hz <= 2.5:
                self.log.warn(self.ip, "dot matrix scroll rate %s is out of range 0.1-2.5 Hz" % a[2], key="mled_hz")
                return "matrix error"
            arrow = {"l": "left", "r": "right", "u": "up", "d": "down"}[a[0]]
            if a[1] == "g":
                if len(a) != 4 or not valid(a[3]):
                    self.log.warn(self.ip, "dot matrix patterns may only use r, b, p, 0, up to 64 characters: %s" % a[3], key="mled_pattern")
                    return "matrix error"
                new = {"mode": "scroll", "pattern": a[3].ljust(64, "0"), "dir": a[0], "hz": hz, "t0": now, "text": "", "color": ""}
                text = "matrix: pattern scrolling %s %s Hz (%s)" % (arrow, a[2], describe_pattern(new["pattern"]))
            elif a[1] in ("r", "b", "p"):
                words = " ".join(a[3:])
                if len(words) > 70:
                    return bad()
                new = {"mode": "text", "pattern": "", "dir": a[0], "hz": hz, "t0": now, "text": words, "color": a[1]}
                text = "matrix: text \"%s\" scrolling %s" % (words, arrow)
            else:
                return bad()
        elif a[0] == "s" and len(a) == 3 and a[1] in ("r", "b", "p"):
            if a[2] != "heart" and len(a[2]) != 1:
                self.log.warn(self.ip, "mled s can only show one ASCII character or heart: %s" % a[2], key="mled_char")
                return "matrix error"
            new = {"mode": "char", "pattern": "", "dir": "", "hz": 0.0, "t0": now, "text": a[2], "color": a[1]}
            text = "matrix: showing \"%s\"" % a[2]
        elif a[0] in ("sc", "sg", "sl"):
            self.log.info(self.ip, "received EXT %s (boot animation / brightness setting; the simulator just replies ok)" % sub)
            return "matrix ok"
        else:
            return bad()
        old = dict(self.matrix, t0=0)
        if dict(new, t0=0) != old:
            self.log.info(self.ip, text)
            self.matrix = new
        return "matrix ok"

    def front_tof_mm(self):
        wall = self.sim.opts.wall
        if wall is None:
            return TOF_OUT_OF_RANGE
        c = math.cos(math.radians(self.yaw))
        if c <= 0.5:                      # nose not facing the wall
            return TOF_OUT_OF_RANGE
        d = (wall - self.y) / c
        if d > TOF_MAX_CM:
            return TOF_OUT_OF_RANGE
        return max(0, int(d * 10))

    # ---------- Action commands ----------
    def _start_action(self, name, args, cmd, src, now):
        if self.action is not None:
            self.stats["rejected"] += 1
            self.log.warn(self.ip, "\"%s\" was sent while \"%s\" was still running: a real drone runs one command at a time, so this one replies error and doesn't run"
                          % (cmd, self.action["cmd"]), key="busy:%s>%s" % (self.action["name"], name))
            return "error"
        target = {"height": self.height, "yaw": self.yaw, "x": self.x, "y": self.y}
        if name == "takeoff":
            if self.flying:
                self.log.warn(self.ip, "received takeoff while already flying; replying error", key="takeoff_flying")
                return "error"
            if self.battery < 10:
                self.log.warn(self.ip, "battery %d%% too low; takeoff refused" % self.battery, key="low_battery")
                return "error"
            duration = self.sim.opts.takeoff_time
            target["height"] = HOVER_HEIGHT
            self.flying = True
            self.stats["takeoff"] += 1
            self.log.info(self.ip, "taking off (replies ok in about %.0f s)" % duration)
        elif name == "land":
            if not self.flying:
                self.log.warn(self.ip, "received land while on the ground; replying error", key="land_ground")
                return "error"
            duration = LAND_TIME
            target["height"] = 0.0
            self.log.info(self.ip, "landing")
        else:
            if not self.flying:
                self.log.warn(self.ip, "received \"%s\" while on the ground; replying error" % cmd, key="ground:" + name)
                return "error"
            try:
                if name in ("up", "down", "left", "right", "forward", "back"):
                    dist = int(args[0])
                    if not 20 <= dist <= 500:
                        raise ValueError("the distance for %s must be 20-500 cm" % name)
                    duration = dist / self.speed + MOVE_OVERHEAD
                    if name == "up":
                        target["height"] += dist
                    elif name == "down":
                        target["height"] = max(MIN_HEIGHT, self.height - dist)
                    else:
                        fwd = {"forward": dist, "back": -dist}.get(name, 0)
                        right = {"right": dist, "left": -dist}.get(name, 0)
                        target["x"], target["y"] = self._move(fwd, right)
                elif name in ("cw", "ccw"):
                    deg = int(args[0])
                    if not 1 <= deg <= 360:
                        raise ValueError("the angle for %s must be 1-360 degrees" % name)
                    duration = deg / ROTATE_SPEED + MOVE_OVERHEAD
                    target["yaw"] = self.yaw + (deg if name == "cw" else -deg)
                elif name == "flip":
                    if args[0] not in ("l", "r", "f", "b"):
                        raise ValueError("the flip direction must be l, r, f or b")
                    if self.battery < 50:
                        self.log.warn(self.ip, "battery below 50%: a real drone can't flip; replying error", key="flip_battery")
                        return "error"
                    duration = 2.0
                elif name == "go":
                    x, y, z, speed = (int(v) for v in args[:4])
                    if len(args) > 4:
                        raise ValueError("the simulator does not support the mission pad version of go")
                    if not (all(-500 <= v <= 500 for v in (x, y, z)) and 10 <= speed <= 100) or all(-20 <= v <= 20 for v in (x, y, z)):
                        raise ValueError("go coordinates or speed out of range")
                    duration = math.sqrt(x * x + y * y + z * z) / speed + MOVE_OVERHEAD
                    target["x"], target["y"] = self._move(x, -y)
                    target["height"] = max(MIN_HEIGHT, self.height + z)
            except (IndexError, ValueError) as e:
                self.log.warn(self.ip, "bad parameters for \"%s\": %s" % (cmd, e if str(e) else "wrong format"), key="param:" + name)
                return "error"
            self.log.info(self.ip, "running %s (about %.1f s)" % (cmd, duration))
        self.rc = (0, 0, 0, 0)
        self.action = {"name": name, "cmd": cmd, "start": now, "dur": duration, "reply_to": src,
                       "from": {"height": self.height, "yaw": self.yaw, "x": self.x, "y": self.y}, "to": target}
        return None

    def _move(self, fwd, right):
        h = math.radians(self.yaw)
        return (self.x + fwd * math.sin(h) + right * math.cos(h),
                self.y + fwd * math.cos(h) - right * math.sin(h))

    # ---------- Physics update (every 0.02 s) ----------
    def update(self, now, dt):
        with self.lock:
            old = (self.x, self.y, self.height)
            if self.action:
                a = self.action
                p = min(1.0, (now - a["start"]) / a["dur"])
                for k in ("height", "yaw", "x", "y"):
                    setattr(self, k, a["from"][k] + (a["to"][k] - a["from"][k]) * p)
                if p >= 1.0:
                    self._finish_action(now)
            elif self.flying:
                lr, fb, ud, yv = self.rc
                self.yaw += yv * RC_YAW_RATE * dt
                self.height = max(MIN_HEIGHT, min(3000.0, self.height + ud * RC_SPEED * dt))
                self.x, self.y = self._move(fb * RC_SPEED * dt, lr * RC_SPEED * dt)
            self.yaw = (self.yaw + 180) % 360 - 180
            if dt > 0:
                self.vel = ((self.x - old[0]) / dt, (self.y - old[1]) / dt, (self.height - old[2]) / dt)
            if self.flying:
                self.motor_time += dt
                self.battery = max(0.0, self.battery - dt / 8.0)   # in flight, about 1% per 8 s
                self.stats["max_h"] = max(self.stats["max_h"], self.height)
                wall = self.sim.opts.wall
                if wall is not None and self.y > wall - 10:
                    self.y = wall - 10
                    if not self.wall_hit:
                        self.wall_hit = True
                        self.log.warn(self.ip, "hit the wall %d cm ahead! A real drone would very likely crash; the simulator stops the flight" % wall, key="wall_hit")
                        self.action = None
                        self.flying = False
                        self.height = 0.0
                elif self.battery < 5 and not self.action:
                    self.log.warn(self.ip, "battery below 5%, auto-landing", key="battery_land")
                    self._auto_land(now)
                elif not self.action and now - max(self.last_input, self.last_done) > AUTO_LAND_SECONDS:
                    self.log.warn(self.ip, "no command for %d s, auto-landing (the real drone's safety feature)" % AUTO_LAND_SECONDS, key="autoland")
                    self._auto_land(now)
            elif self.sdk:
                self.battery = max(0.0, self.battery - dt / 120.0)

    def _auto_land(self, now):
        self.stats["autoland"] += 1
        self.rc = (0, 0, 0, 0)
        self.action = {"name": "land", "cmd": "auto-land", "start": now, "dur": LAND_TIME, "reply_to": None,
                       "from": {"height": self.height, "yaw": self.yaw, "x": self.x, "y": self.y},
                       "to": {"height": 0.0, "yaw": self.yaw, "x": self.x, "y": self.y}}

    def _finish_action(self, now):
        a = self.action
        self.action = None
        self.last_done = now
        if a["name"] == "land":
            self.flying = False
            self.height = 0.0
            self.stats["land"] += 1
            self.log.info(self.ip, "landed" if a["reply_to"] else "auto-landing finished")
        elif a["name"] == "takeoff":
            self.log.info(self.ip, "takeoff finished, height %d cm" % self.height)
        else:
            self.log.info(self.ip, "%s finished" % a["cmd"])
        if a["reply_to"]:
            self._reply("ok", a["reply_to"], a["cmd"])

    # (pitch, roll) in degrees: 0 except during a flip, which turns the drone a full circle about one axis
    def attitude(self):
        a = self.action
        if not a or a["name"] != "flip":
            return 0, 0
        p = min(1.0, (time.time() - a["start"]) / a["dur"])
        angle = int((360 * p + 180) % 360 - 180)
        direction = a["cmd"].split()[1]
        sign = 1 if direction in ("b", "r") else -1
        return (sign * angle, 0) if direction in ("f", "b") else (0, sign * angle)

    def state_string(self):
        with self.lock:
            tof = int(self.height) + 10 if self.flying else 10
            vx, vy, vz = (int(v / 10) for v in self.vel)
            return ("mid:-2;x:-200;y:-200;z:-200;mpry:0,0,0;pitch:%d;roll:%d;yaw:%d;vgx:%d;vgy:%d;vgz:%d;templ:60;temph:63;"
                    "tof:%d;h:%d;bat:%d;baro:%.2f;time:%d;agx:0.00;agy:0.00;agz:-1000.00;\r\n"
                    % (self.attitude() + (int(self.yaw), vy, vx, vz, tof, int(self.height), int(self.battery),
                                          self.height / 100, int(self.motor_time))))

    def snapshot(self):
        with self.lock:
            status = self.action["cmd"] if self.action else ("FLYING" if self.flying else ("LANDED" if self.sdk else "NO SDK MODE"))
            return {"ip": self.ip, "status": status, "flying": self.flying, "height": self.height, "yaw": self.yaw,
                    "x": self.x, "y": self.y, "battery": self.battery, "rc": self.rc, "stream": self.stream_on,
                    "tof": self.front_tof_mm() if self.kit else None, "led": dict(self.led), "matrix": dict(self.matrix),
                    "last_cmd": self.last_cmd, "last_reply": self.last_reply, "wall": self.sim.opts.wall, "kit": self.kit}


# ========== Virtual camera ==========
class SimCamera:
    def __init__(self, sim, source):
        self.sim = sim
        self.source = source
        self.mode = None
        self.lock = threading.Lock()
        self.live = None
        self.pano = None
        self.cv2 = None
        self.np = None

    def start(self):
        if self.mode is not None:
            return
        import cv2
        import numpy as np
        self.cv2, self.np = cv2, np
        src = self.source
        if src == "webcam":
            cap = cv2.VideoCapture(0, cv2.CAP_DSHOW) if os.name == "nt" else cv2.VideoCapture(0)
            ok, frame = cap.read() if cap.isOpened() else (False, None)
            if ok:
                self.sim.log.info("camera", "using the computer's webcam as the drone camera (the view follows the drone's turns and height)")
                self._start_live(cap, frame, loop=False)
                return
            cap.release()
            self.sim.log.warn("camera", "cannot open the webcam; using the built-in test scene (--camera test)")
            src = "test"
        if src == "test":
            self.pano = self._build_test_scene()
            self.mode = "test"
            self.sim.log.info("camera", "using the built-in test scene: 0 degrees is straight ahead of the nose, with a face photo at +20 degrees to the right")
            return
        if os.path.isfile(src):
            img = cv2.imread(src)
            if img is not None:
                with self.lock:
                    self.live = img
                self.mode = "live"
                self.sim.log.info("camera", "using image %s as the drone camera" % src)
                return
            cap = cv2.VideoCapture(src)
            ok, frame = cap.read()
            if ok:
                self.sim.log.info("camera", "using video %s as the drone camera (loops when it ends)" % src)
                self._start_live(cap, frame, loop=True)
                return
        self.sim.log.warn("camera", "cannot read the camera source \"%s\"; using the built-in test scene" % self.source)
        self.pano = self._build_test_scene()
        self.mode = "test"

    def _start_live(self, cap, first, loop):
        with self.lock:
            self.live = first
        self.mode = "live"

        def grab():
            delay = 1 / 30
            while True:
                ok, frame = cap.read()
                if not ok:
                    if loop:
                        cap.set(self.cv2.CAP_PROP_POS_FRAMES, 0)
                        continue
                    time.sleep(0.1)
                    continue
                with self.lock:
                    self.live = frame
                if loop:
                    time.sleep(delay)
        threading.Thread(target=grab, daemon=True, name="sim-camera").start()

    def _build_test_scene(self):
        cv2, np = self.cv2, self.np
        pano = np.zeros((PANO_H, PANO_W, 3), np.uint8)
        for row in range(PANO_H):                          # gradient from the wall (top) to the floor (bottom)
            t = row / PANO_H
            pano[row] = (200 - 90 * t, 205 - 80 * t, 210 - 60 * t) if row < PANO_CY + 260 else (90, 100, 115)
        for deg in range(-180, 180, 15):                   # a tick line every 15 degrees
            x = int(PANO_CX + deg * PPD) % PANO_W
            cv2.line(pano, (x, PANO_CY - 330), (x, PANO_CY + 260), (150, 150, 150), 1)
            cv2.putText(pano, "%+d" % deg if deg else "0 (front)", (x + 4, PANO_CY - 300), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (80, 80, 80), 2)
        try:
            import matplotlib.cbook
            face = cv2.imread(matplotlib.cbook.get_sample_data("grace_hopper.jpg", asfileobj=False))
        except Exception:
            face = None
        if face is not None:
            h = 380
            face = cv2.resize(face, (int(face.shape[1] * h / face.shape[0]), h))
            cx, cy = int(PANO_CX + 20 * PPD), PANO_CY - 40
            x0, y0 = cx - face.shape[1] // 2, cy - h // 2
            pano[y0:y0 + h, x0:x0 + face.shape[1]] = face
        else:
            cv2.putText(pano, "(no face sample image)", (int(PANO_CX + 20 * PPD) - 150, PANO_CY), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
        return np.concatenate([pano, pano[:, :2 * VIEW_W]], axis=1)   # extra copy on the right, for wrapping around

    def view(self, s):
        """Compute the camera view from the drone's position, height and heading (RGB, 720x960)."""
        cv2, np = self.cv2, self.np
        zoom = max(0.5, min(3.0, SUBJECT_DIST / max(SUBJECT_DIST - s["y"], 30.0)))
        w, h = VIEW_W / zoom, VIEW_H / zoom
        cx = PANO_CX + s["yaw"] * PPD + s["x"] * PX_PER_CM
        cy = PANO_CY - (s["height"] - HOVER_HEIGHT) * PX_PER_CM
        x0, y0 = cx - w / 2, cy - h / 2
        if self.mode == "test":
            src, sx, sy = self.pano, 1.0, 1.0
            x0 %= PANO_W
            ox, oy = 0.0, 0.0
        else:
            with self.lock:
                src = self.live
            fh, fw = src.shape[:2]
            place_w = 70 * PPD                             # the webcam image is placed straight ahead, about 70 degrees wide
            place_h = place_w * fh / fw
            sx, sy = fw / place_w, fh / place_h
            ox, oy = PANO_CX - place_w / 2, PANO_CY - place_h / 2
        m = np.float32([[w / VIEW_W * sx, 0, (x0 - ox) * sx], [0, h / VIEW_H * sy, (y0 - oy) * sy]])
        out = cv2.warpAffine(src, m, (VIEW_W, VIEW_H), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
        return cv2.cvtColor(out, cv2.COLOR_BGR2RGB)


class VirtualFrameRead:
    """Replaces djitellopy's BackgroundFrameRead: frames come from the virtual camera instead of the drone's UDP port 11111."""
    sim = None

    def __init__(self, tello, address, with_queue=False, maxsize=32):
        import numpy as np
        from collections import deque
        sim = self.sim
        self.drone = sim.net.drone(tello.address[0], create=False)
        self.lock = threading.Lock()
        self._frame = np.zeros([300, 400, 3], dtype=np.uint8)   # like djitellopy, the first frame is black
        self.frames = deque([], maxsize)
        self.with_queue = with_queue
        self.stopped = False
        deadline = time.time() + 5                              # djitellopy fails if it gets no frame within 5 s
        while not (self.drone and self.drone.stream_on):
            if time.time() > deadline:
                if sim.opts.no_video:
                    sim.log.warn(tello.address[0], "no video ever arrived (--no-video); fails after 5 s without a frame", key="no_stream")
                else:
                    sim.log.warn(tello.address[0], "video read before streamon was sent; fails after 5 s without a frame (same on a real drone)", key="no_stream")
                from djitellopy.tello import TelloException
                raise TelloException("Failed to grab video frames from video stream")
            time.sleep(0.1)
            self.drone = sim.net.drone(tello.address[0], create=False)
        sim.camera.start()
        self.worker = threading.Thread(target=self.update_frame, daemon=True, name="sim-video")

    def start(self):
        self.worker.start()

    def update_frame(self):
        time.sleep(0.5)                                         # decoder warm-up
        while not self.stopped:
            if self.drone.stream_on and not self.sim.faults.video_frozen():
                frame = self.sim.camera.view(self.drone.snapshot())
                with self.lock:
                    if self.with_queue:
                        self.frames.append(frame)
                    else:
                        self._frame = frame
            time.sleep(1 / 30)

    def get_queued_frame(self):
        with self.lock:
            try:
                return self.frames.popleft()
            except IndexError:
                return None

    @property
    def frame(self):
        if self.with_queue:
            return self.get_queued_frame()
        with self.lock:
            return self._frame

    @frame.setter
    def frame(self, value):
        with self.lock:
            self._frame = value

    def stop(self):
        self.stopped = True


# ========== Simulator panel (a separate process, so it doesn't affect the program's OpenCV windows) ==========
def panel_main(q):
    import cv2
    import numpy as np
    snap = None
    while True:
        try:
            while True:
                msg = q.get_nowait()
                if msg is None:
                    cv2.destroyAllWindows()
                    return
                snap = msg
        except queue.Empty:
            pass
        cv2.imshow("Virtual Tello (tellosim.py)", render_panel(snap, cv2, np))
        cv2.waitKey(50)


def render_panel(snap, cv2, np):
    col_w, h = 330, 500
    drones = snap or []
    img = np.full((h, col_w * max(1, len(drones)), 3), 30, np.uint8)
    if not drones:
        cv2.putText(img, "Waiting for the program", (20, 280), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
        cv2.putText(img, "to send commands...", (20, 310), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
        return img
    now = time.time()
    font = cv2.FONT_HERSHEY_SIMPLEX
    for i, d in enumerate(drones):
        ox = i * col_w
        put = lambda text, y, color=(220, 220, 220), scale=0.5: cv2.putText(img, text, (ox + 12, y), font, scale, color, 1)
        cv2.line(img, (ox, 0), (ox, h), (80, 80, 80), 1)
        put(d["ip"], 26, (255, 255, 255), 0.65)
        status_color = (80, 220, 80) if d["status"] == "FLYING" else ((0, 200, 255) if d["status"] not in ("LANDED", "NO SDK MODE") else (180, 180, 180))
        put(d["status"][:28], 52, status_color, 0.6)
        tof = d["tof"]
        tof_text = "-" if tof is None else ("out of range" if tof == TOF_OUT_OF_RANGE else "%d mm" % tof)
        lines = ["Height : %d cm" % d["height"], "Yaw    : %+d deg" % d["yaw"], "Battery: %d %%" % d["battery"],
                 "Pos    : x %+d  y %+d cm" % (d["x"], d["y"]), "Front ToF: " + tof_text,
                 "Video  : " + ("ON" if d["stream"] else "OFF"), "rc     : %d %d %d %d" % d["rc"],
                 "Last   : " + d["last_cmd"][:24], "Reply  : " + d["last_reply"][:24]]
        for k, text in enumerate(lines):
            put(text, 82 + k * 22, (230, 230, 230) if k != 4 or tof in (None, TOF_OUT_OF_RANGE) or tof > 400 else (60, 60, 255))
        if d["kit"]:
            led = d["led"]
            c = led["c1"]
            if led["mode"] == "blink" and int(now * led["hz"] * 2) % 2:
                c = led["c2"]
            elif led["mode"] == "breath":
                k = (math.sin(now * led["hz"] * 2 * math.pi) + 1) / 2
                c = tuple(int(v * k) for v in c)
            put("Top LED", 300)
            cv2.circle(img, (ox + 110, 295), 13, (int(c[2]), int(c[1]), int(c[0])), -1)
            cv2.circle(img, (ox + 110, 295), 13, (120, 120, 120), 1)
            draw_matrix(img, d["matrix"], ox + 12, 325, now, cv2)
        draw_map(img, d, ox + 175, 325, cv2)
    return img


def draw_matrix(img, m, x0, y0, now, cv2):
    colors = {"r": (60, 60, 255), "b": (255, 140, 40), "p": (230, 70, 230), "0": (55, 55, 55)}
    cell = 18
    pattern = m["pattern"] if m["mode"] in ("static", "scroll") else "0" * 64
    shift = int((now - m["t0"]) * m["hz"]) if m["mode"] == "scroll" else 0
    for r in range(8):
        for c in range(8):
            sr, sc = r, c
            if m["dir"] == "l":
                sc = (c + shift) % 8
            elif m["dir"] == "r":
                sc = (c - shift) % 8
            elif m["dir"] == "u":
                sr = (r + shift) % 8
            elif m["dir"] == "d":
                sr = (r - shift) % 8
            ch = pattern[sr * 8 + sc]
            cv2.rectangle(img, (x0 + c * cell + 1, y0 + r * cell + 1), (x0 + (c + 1) * cell - 1, y0 + (r + 1) * cell - 1), colors[ch], -1)
    if m["mode"] in ("text", "char"):
        cv2.putText(img, m["text"][:10], (x0 + 8, y0 + 85), cv2.FONT_HERSHEY_SIMPLEX, 0.8, colors.get(m["color"], (255, 255, 255)), 2)
    cv2.putText(img, "8x8 matrix", (x0, y0 + 8 * cell + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 180, 180), 1)


def draw_map(img, d, x0, y0, cv2):
    size, scale = 140, 140 / 600.0                 # top view: 600 cm square
    cv2.rectangle(img, (x0, y0), (x0 + size, y0 + size), (90, 90, 90), 1)
    cx, cy = x0 + size // 2, y0 + size - 30
    cv2.circle(img, (cx, cy), 3, (150, 150, 150), -1)
    if d["wall"] is not None:
        wy = int(cy - d["wall"] * scale)
        if y0 <= wy <= y0 + size:
            cv2.line(img, (x0, wy), (x0 + size, wy), (60, 60, 255), 2)
    px, py = int(cx + d["x"] * scale), int(cy - d["y"] * scale)
    px, py = max(x0, min(x0 + size, px)), max(y0, min(y0 + size, py))
    h = math.radians(d["yaw"])
    cv2.line(img, (px, py), (int(px + 14 * math.sin(h)), int(py - 14 * math.cos(h))), (80, 220, 80), 2)
    cv2.circle(img, (px, py), 5, (80, 220, 80) if d["flying"] else (180, 180, 180), -1)
    cv2.putText(img, "top view", (x0, y0 + size + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 180, 180), 1)


# ========== Simulator core ==========
class Simulator:
    def __init__(self, opts):
        self.opts = opts
        self.log = SimLog(opts.verbose)
        self.faults = Faults(opts)
        self.scheduler = Scheduler(self.log)
        self.net = VirtualNetwork(self)
        self.camera = SimCamera(self, opts.camera)
        self.panel_q = None
        self.panel = None
        self.t0 = time.time()
        self.time_up = False
        self.last_shown = None

    def start(self):
        if not self.opts.headless and not self.opts.no_panel:
            ctx = multiprocessing.get_context("spawn")
            self.panel_q = ctx.Queue(maxsize=3)
            self.panel = ctx.Process(target=panel_main, args=(self.panel_q,), daemon=True)
            self.panel.start()
        self.scheduler.start()
        threading.Thread(target=self._physics, daemon=True, name="sim-physics").start()

    def _physics(self):
        last = time.time()
        tick = 0
        while True:
            time.sleep(0.02)
            now = time.time()
            dt, last = now - last, now
            tick += 1
            drones = list(self.net.drones.values())
            for d in drones:
                d.update(now, dt)
                if tick % 5 == 0 and d.sdk and d.state_to:
                    self.net.deliver(d.state_string().encode("ascii"), (d.ip, CONTROL_PORT), STATE_PORT)
            if tick % 5 == 0 and self.panel_q is not None:
                try:
                    self.panel_q.put_nowait([d.snapshot() for d in drones])
                except queue.Full:
                    pass

    def install(self, keys):
        SocketFactory.net = self.net
        socket.socket = SocketFactory
        try:
            import djitellopy.tello as dt
            VirtualFrameRead.sim = self
            dt.BackgroundFrameRead = VirtualFrameRead
        except ImportError:
            pass
        if keys is not None:
            # main.py imports the keyboard module as keypress; other programs may import it as KeyPressModule
            sys.modules["keypress"] = sys.modules["KeyPressModule"] = make_fake_keyboard(self, keys)
        if self.opts.headless or self.opts.snapshot:
            import cv2
            real_imshow = cv2.imshow

            def imshow(name, image):
                self.last_shown = image.copy()
                if not self.opts.headless:
                    real_imshow(name, image)
            cv2.imshow = imshow
            if self.opts.headless:
                cv2.waitKey = lambda delay=0: (time.sleep(max(delay, 1) / 1000.0), -1)[1]
                cv2.destroyAllWindows = lambda: None
                cv2.destroyWindow = lambda name: None
                cv2.namedWindow = lambda *a, **k: None

    def time_is_up(self, reason):
        if self.time_up:
            return
        self.time_up = True
        self.log.info("simulator", "time is up (%s), interrupting the program" % reason)
        _thread.interrupt_main()

    def stop_panel(self):
        if self.panel is not None:
            try:
                self.panel_q.put(None, timeout=0.5)
                self.panel.join(1.0)
            except Exception:
                pass
            if self.panel.is_alive():
                self.panel.terminate()


def make_fake_keyboard(sim, timeline):
    os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"
    import pygame
    module = types.ModuleType("keypress")
    state = {"t0": None}
    seen = set()  # timeline entries the program has already read as pressed

    def init():
        # key times count from when the program calls kp.init() (skipping load time such as import mediapipe)
        state["t0"] = time.time()
        sim.log.info("keyboard", "using automatic keys (--keys) without a pygame window; time counts from now")
        for key, a, b in timeline:
            sim.scheduler.call_later(a, sim.log.info, "keyboard", "pressed %s (at %.1f s)" % (key, a))
        if sim.opts.duration is None:
            end = max(b for _, _, b in timeline) + 5
            sim.scheduler.call_later(end, sim.time_is_up, "5 s after the last key was released")

    def getKey(keyName):
        getattr(pygame, "K_{}".format(keyName))       # like the real keypress module, a mistyped key name raises an error
        if state["t0"] is None:
            return False
        t = time.time() - state["t0"]
        for i, (k, a, b) in enumerate(timeline):
            # a press stays down until the program has read it once, so a main loop slower than the press can't miss it
            if k == keyName and a <= t and (t < b or i not in seen):
                seen.add(i)
                return True
        return False

    module.init = init
    module.getKey = getKey
    return module


def parse_keys(text):
    os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"
    import pygame
    timeline = []
    for token in re.split(r"[,\s]+", text.strip()):
        if not token:
            continue
        m = re.fullmatch(r"([A-Za-z0-9_]+)@(\d+(?:\.\d+)?)(?:-(\d+(?:\.\d+)?))?", token)
        if not m:
            raise ValueError("cannot read \"%s\"; the format is KEY@sec or KEY@start-end, e.g. e@1 or UP@8-10" % token)
        key, a = m.group(1), float(m.group(2))
        b = float(m.group(3)) if m.group(3) else a + 0.3
        if not hasattr(pygame, "K_" + key):
            raise ValueError("\"%s\" is not a pygame key name (e.g. e, q, UP, LEFT, ESCAPE)" % key)
        timeline.append((key, a, b))
    return timeline


def print_summary(sim, program, outcome, detail, leftover):
    log = sim.log
    log.quiet = True
    print("\n" + "=" * 20 + "  Result  " + "=" * 20, flush=True)
    print("Program: %s → %s" % (os.path.basename(program), outcome))
    if detail:
        print(detail.rstrip())
    for ip, d in sorted(sim.net.drones.items()):
        s = d.stats
        state = "still flying" if d.flying else "on the ground"
        print("\nVirtual drone %s:" % ip)
        print("  %d commands received (%d of them rc); %d takeoffs, %d landings (%d of them auto-landings); max %d cm; battery left %d%%"
              % (s["cmds"], s["rc"], s["takeoff"], s["land"], s["autoland"], s["max_h"], d.battery))
        print("  At the end: %s%s" % (state, " (the simulator's time ran out and it ended the program)" if sim.time_up and d.flying else ""))
        if d.flying and not sim.time_up:
            print("  [Note] the drone was still flying when the program ended; a real drone would auto-land after %d s" % AUTO_LAND_SECONDS)
        for (who, _), (text, n) in log.warnings.items():
            if who == ip:
                print("  [Note] %s%s" % (text, " (%d times)" % n if n > 1 else ""))
    others = [(who, text, n) for (who, _), (text, n) in log.warnings.items() if who not in sim.net.drones]
    if others or leftover:
        print("\nOther:")
    for who, text, n in others:
        print("  [Note] %s: %s%s" % (who, text, " (%d times)" % n if n > 1 else ""))
    if leftover:
        print("  [Note] after the program's main flow ended, %d thread(s) were still running (%s); in a real run the program would not exit by itself and would have to be closed by hand"
              % (len(leftover), ", ".join(leftover)))
    if not sim.net.drones:
        print("\nThe program sent no packets to the drone.")
    c = sim.faults.counts
    if any(c.values()):
        print("\nCommunication faults: %d commands dropped, %d replies dropped, %d replies delayed, %d too-dense commands ignored"
              % (c["cmd"], c["reply"], c["slow"], c["dense"]))
    print("=" * 50, flush=True)


def main():
    try:
        sys.stdout.reconfigure(errors="replace")
        sys.stderr.reconfigure(errors="replace")
    except AttributeError:
        pass
    parser = argparse.ArgumentParser(description="Virtual Tello / RoboMaster TT drone simulator",
                                     formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__,
                                     allow_abbrev=False)
    parser.add_argument("program", help="the drone program to run, e.g. main.py")
    parser.add_argument("--camera", default="webcam", help="camera source: webcam, test, or an image / video path (default webcam)")
    parser.add_argument("--wall", type=float, default=None, help="put a wall this many cm straight ahead of the takeoff point")
    parser.add_argument("--battery", type=float, default=80, help="starting battery (%%), default 80")
    parser.add_argument("--no-kit", action="store_true", help="no TT expansion kit")
    parser.add_argument("--takeoff-time", type=float, default=5.0, help="seconds takeoff takes, default 5")
    parser.add_argument("--keys", default=None, help='press keys automatically, e.g. "e@1 UP@8-10 q@14"')
    parser.add_argument("--duration", type=float, default=None, help="end the program after this many seconds")
    parser.add_argument("--headless", action="store_true", help="show no windows")
    parser.add_argument("--no-panel", action="store_true", help="don't show the simulator panel")
    parser.add_argument("--snapshot", default=None, help="at the end, save the program's last displayed frame as an image")
    parser.add_argument("--verbose", action="store_true", help="show every command received")
    parser.add_argument("--drop-cmd", action="append", metavar="PREFIX",
                        help="drop the first command starting with this (repeatable, one per use); with @start-end seconds, drop all matches in that window")
    parser.add_argument("--drop-reply", action="append", metavar="PREFIX",
                        help="drop the first reply to a command starting with this (repeatable, one per use); with @start-end seconds, drop all matches in that window")
    parser.add_argument("--slow-reply", action="append", metavar="PREFIX=SEC",
                        help="delay the replies to commands starting with this by some seconds (repeatable)")
    parser.add_argument("--loss", type=float, default=0.0, help="chance each command (except rc) and reply is lost, 0 to 1")
    parser.add_argument("--seed", type=int, default=None, help="random seed for --loss")
    parser.add_argument("--drop-dense", action="store_true", help="like a real drone, don't respond to commands sent too densely")
    parser.add_argument("--no-video", action="store_true", help="streamon replies ok but no video is sent")
    parser.add_argument("--freeze-video", action="append", metavar="START-END",
                        help="freeze the video for this time window; djitellopy keeps returning the same old frame (repeatable)")
    # Arguments the simulator doesn't know (e.g. --load=snail,led) are passed unchanged to the program
    opts, program_args = parser.parse_known_args()

    program = os.path.abspath(opts.program)
    if not os.path.isfile(program):
        parser.error("program not found: %s" % opts.program)
    try:
        keys = parse_keys(opts.keys) if opts.keys else None
    except ValueError as e:
        parser.error(str(e))
    if opts.snapshot:
        opts.snapshot = os.path.abspath(opts.snapshot)
    try:
        Faults(opts)  # check the format of the fault options first
    except ValueError as e:
        parser.error(str(e))

    sim = Simulator(opts)
    sim.start()
    sim.install(keys)
    if opts.duration:
        end_text = ", ending automatically after %.0f s" % opts.duration
        sim.scheduler.call_later(opts.duration, sim.time_is_up, "%.0f s" % opts.duration)
    elif keys:
        end_text = ", ending automatically 5 s after the last key is released"
    else:
        end_text = ", press Ctrl+C to end"
    print("[SIM] running %s (virtual drone ready%s)" % (os.path.basename(program), end_text), flush=True)

    sys.argv = [program] + program_args
    sys.path.insert(0, os.path.dirname(program))
    os.chdir(os.path.dirname(program))
    sim.t0 = time.time()
    detail = ""
    try:
        runpy.run_path(program, run_name="__main__")
        outcome = "main flow finished"
    except KeyboardInterrupt:
        outcome = "the simulator's time ran out and interrupted the program" if sim.time_up else "interrupted with Ctrl+C"
    except SystemExit as e:
        outcome = "the program called exit(%s)" % e.code
    except BaseException:
        outcome = "the program stopped on an error"
        detail = traceback.format_exc()

    leftover = []
    try:
        deadline = time.time() + 3
        while time.time() < deadline:
            alive = [t for t in threading.enumerate() if t is not threading.main_thread() and not t.daemon and t.is_alive()]
            if not alive:
                break
            time.sleep(0.1)
        leftover = [getattr(t, "_target", None).__name__ if getattr(t, "_target", None) else t.name for t in alive]
    except KeyboardInterrupt:
        pass
    time.sleep(0.2)
    if opts.snapshot and sim.last_shown is not None:
        import cv2
        cv2.imwrite(opts.snapshot, sim.last_shown)
        print("[SIM] saved the last frame as %s" % opts.snapshot)
    print_summary(sim, program, outcome, detail, leftover)
    sim.stop_panel()
    sys.stdout.flush()
    os._exit(1 if detail else 0)


if __name__ == "__main__":
    main()
