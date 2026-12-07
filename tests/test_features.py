# Decision logic of the feature modules: ToF, LED, gestures and queries
import math
import time
from types import SimpleNamespace

import pytest


def load(M, name):
    M.LOAD = [name]
    M.load_features()
    assert not M.ERRORS


# ==================== ToF collision avoidance ====================
@pytest.fixture
def tof(M):
    """Runs tof_control once per scripted reply (None = no reply); records what it asks, alarms and lands"""
    load(M, 'tof')
    rec = SimpleNamespace(replies=[], asked=[], alarms=[], landings=0, vals=None)

    def ask(cmd, timeout=None, expect=None, skipped=None):
        rec.asked.append(cmd)
        return rec.replies.pop(0) if rec.replies else None

    def request_land():
        rec.landings += 1
    M.ask, M.alarm, M.request_land = ask, rec.alarms.append, request_land

    def run(*replies):
        rec.replies[:] = replies
        for _ in replies:
            rec.vals = [10, 50, 0, 0]
            M.tof_control(rec.vals)
        return rec
    return run


def test_tof_lands_after_max_failures(tof, capsys):
    rec = tof(None, None, None)
    assert rec.landings == 1 and rec.vals == [0, 0, 0, 0] and not rec.alarms
    assert 'Cannot measure the distance ahead 3 times in a row, forcing a landing!' in capsys.readouterr().out


@pytest.mark.parametrize('reading', ['tof 500', 'tof 8191'], ids=['distance', 'out of range'])
def test_tof_a_reading_restarts_the_count(tof, reading):
    assert tof(None, None, reading, None, None).landings == 0


def test_tof_unreadable_reply_counts_as_a_failure(tof):
    assert tof('tof abc', None, None).landings == 1


def test_tof_reset_restarts_the_count(M, tof):
    tof(None, None)
    M.FEATURES['tof']['hooks']['reset']()
    assert tof(None, None).landings == 0


def test_tof_too_close_lands_with_the_alarm(tof):
    rec = tof('tof 200')
    assert rec.landings == 1 and rec.alarms and rec.vals == [0, 0, 0, 0]


def test_tof_read_retry_asks_max_failures_times(M, tof):
    rec = tof()
    assert M.tof_read_retry() is None and len(rec.asked) == M.TOF_MAX_FAILS == 3


# ==================== LED ====================
@pytest.fixture
def led(M):
    """Loads led; the expansion board answers every command; returns the list of commands sent"""
    load(M, 'led')
    sent = []

    def ask(cmd, timeout=None, expect=None, skipped=None):
        sent.append(cmd)
        return 'matrix ok' if cmd.startswith('EXT mled') else 'led ok'
    M.ask = ask
    return sent


@pytest.mark.parametrize('vals, scroll, color', [
    ([0, 50, 0, 0], 'u', 'b'), ([0, -50, 0, 0], 'd', 'b'), ([-50, 0, 0, 0], 'l', 'b'), ([50, 0, 0, 0], 'r', 'b'),
    ([0, 0, 0, -50], 'r', 'b'), ([0, 0, 0, 50], 'l', 'b'),  # turning shows the opposite side
    ([0, 0, 50, 0], 'u', 'p'), ([0, 0, -50, 0], 'd', 'p'),
    ([0, 50, 0, 50], 'u', 'b'),                              # forward/back comes first
])
def test_led_arrow_for_the_speeds(M, led, vals, scroll, color):
    M.led_after_control(vals)
    words = led[-1].split()  # EXT mled <scroll> g <Hz> <pattern>
    assert words[:4] == ['EXT', 'mled', scroll, 'g']
    assert color in words[5] and set(words[5]) <= {color, '0'}


def test_led_idle_and_danger(M, led):
    M.led_after_control([0, 0, 0, 0])
    assert led[-1] == 'EXT mled g ' + '0' * 64
    count = len(led)
    M.led_after_control([0, 0, 0, 0])
    assert len(led) == count  # nothing is resent while the lights stay the same
    M.S['danger'] = True
    M.led_after_control([0, 50, 0, 0])
    assert led[-2:] == ['EXT led 255 0 0', 'EXT mled g ' + M.LED_X_PATTERN]


def test_led_backs_off_and_gives_up(M, capsys):
    load(M, 'led')
    asked = []
    M.ask = lambda cmd, *args, **kwargs: asked.append(cmd)  # the expansion board never replies
    M.LED_RETRY_TIME = 0.2
    M.led_show('forward')
    M.led_show('back')
    assert len(asked) == 1  # waits LED_RETRY_TIME before resending
    for state in ['forward', 'back'] * 4:
        time.sleep(0.25)
        M.led_show(state)
    assert len(asked) == M.LED_MAX_FAILS == 5
    out = capsys.readouterr().out
    assert out.count('did not reply correctly to') == 4 and 'did not reply correctly 5 times in a row' in out


# ==================== Gestures ====================
# Landmark positions in a 100 x 100 frame: wrist 0, index 5-6-8, middle 9-10-12, ring 13-14-16, little 17-18-20
INDEX_UP = {0: (50, 80), 5: (45, 60), 6: (45, 52), 8: (45, 40), 9: (50, 58), 10: (50, 50), 12: (50, 61),
            13: (55, 60), 14: (55, 52), 16: (55, 62), 17: (60, 62), 18: (60, 55), 20: (60, 64)}
OPEN_PALM = {**INDEX_UP, 12: (50, 38), 16: (55, 40), 20: (60, 45)}
FIST = {**INDEX_UP, 8: (45, 62)}
BENT_INDEX = {**INDEX_UP, 8: (45, 48)}


def hand(points, turn=0):
    """MediaPipe-like results for one hand, turned clockwise by turn degrees around the wrist"""
    cx, cy = points[0]
    c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
    landmarks = []
    for i in range(21):
        x, y = points.get(i, points[0])  # landmarks the judgement doesn't use sit at the wrist
        landmarks.append(SimpleNamespace(x=(cx + (x - cx) * c - (y - cy) * s) / 100,
                                         y=(cy + (x - cx) * s + (y - cy) * c) / 100))
    return SimpleNamespace(multi_hand_landmarks=[SimpleNamespace(landmark=landmarks)])


@pytest.mark.parametrize('points, turn, gesture', [
    (INDEX_UP, 0, 'UP'), (INDEX_UP, 90, 'RIGHT'), (INDEX_UP, 180, 'DOWN'), (INDEX_UP, 270, 'LEFT'),
    (INDEX_UP, 45, None), (OPEN_PALM, 0, 'LAND'), (FIST, 0, None), (BENT_INDEX, 0, None),
], ids=['up', 'right', 'down', 'left', 'diagonal', 'open palm', 'fist', 'bent index'])
def test_gesture_judge(M, points, turn, gesture):
    load(M, 'gesture')
    assert M.gesture_judge(hand(points, turn), 100, 100) == gesture


def test_gesture_judge_without_a_hand(M):
    load(M, 'gesture')
    assert M.gesture_judge(SimpleNamespace(multi_hand_landmarks=None), 100, 100) is None


# ==================== Queries ====================
def test_query_replies(M, capsys):
    load(M, 'query')
    replies = {'speed?': '100.0', 'battery?': '60', 'sdk?': None}
    M.ask = lambda cmd, *args, **kwargs: replies[cmd]
    M.query_speed()
    M.query_battery()
    out = capsys.readouterr().out
    assert 'Current speed setting: 100 cm/s' in out and 'Battery remaining: 60%' in out
    with pytest.raises(M.TelloException, match=r'sdk\? did not reply correctly'):
        M.query_sdk()
