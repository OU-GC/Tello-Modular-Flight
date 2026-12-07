# Flight logic in main.py: state reads, confirming actions, missions and the automatic landings
import io
import threading
import time

import pytest

from conftest import FULL


# ==================== Reading the drone state ====================
def run_watch(M, states, yaw0, dt=0.1):
    """Feed one state per dt to watch(); returns whether it saw the drone move"""
    errors = []

    def target():
        try:
            M.watch(yaw0)
        except Exception as e:
            errors.append(e)
    M.watching, M.moved = 'cmd', False
    M.me.state = states[0]
    thread = threading.Thread(target=target)
    thread.start()
    for s in states:
        M.me.state = s
        time.sleep(dt)
    M.watching = None
    thread.join()
    assert not errors
    return M.moved


def test_motion_needs_every_field(M):
    M.me.state = {}
    assert M.motion() is None
    M.me.state = {k: v for k, v in FULL.items() if k != 'pitch'}
    assert M.motion() is None
    M.me.state = dict(FULL, vgx=-5, roll=-50)
    assert M.motion() == (5, 0, 50)


@pytest.mark.parametrize('states, yaw0, moved', [
    ([{} if i % 3 == 1 else dict(FULL, yaw=5 * i) for i in range(12)], None, True),             # turn, heading unknown, readings missing
    ([dict(FULL, yaw=v) for v in (170, 175, 180, -175, -170, -170)], 170, True),                # turn across ±180
    ([dict(FULL), {}] + [dict(FULL, pitch=80)] * 3 + [dict(FULL)], 0, True),                     # flip
    ([{} if i % 2 else dict(FULL, vgx=1 if i % 4 == 0 else 0) for i in range(12)], 0, False),   # hover drift
    ([dict(FULL, vgx=1) if i % 3 == 0 else {} for i in range(13)], 0, False),                   # a missing reading breaks the run
], ids=['turn', 'turn across 180', 'flip', 'drift', 'speed split by missing readings'])
def test_watch(M, states, yaw0, moved):
    assert run_watch(M, states, yaw0) is moved


def test_watch_keeps_the_drone_hovering_while_readings_are_missing(M):
    M.KEEPALIVE_INTERVAL = 0.3
    run_watch(M, [{}] * 10, None)
    assert len(M.me.rc) >= 2


def timed_wait(M, changes):
    """Run wait_until_still() while changes, (seconds, state) pairs, are fed in; returns how long it waited"""
    def feed():
        t0 = time.time()
        for at, s in changes:
            time.sleep(max(0, at - (time.time() - t0)))
            M.me.state = s
    threading.Thread(target=feed, daemon=True).start()
    start = time.time()
    M.wait_until_still()
    return time.time() - start


def test_wait_until_still(M):
    M.STILL_TIME, M.STILL_MAX_WAIT = 0.5, 2
    assert 0.5 <= timed_wait(M, []) < 0.9
    assert 0.9 <= timed_wait(M, [(0.3, {}), (0.6, dict(FULL))]) < 1.5  # missing readings restart the timer
    assert 2 <= timed_wait(M, [(0, {})]) < 2.4


def test_battery_ok(M, capsys):
    M.me.state = {}
    assert not M.battery_ok(50, 'flip')
    M.me.state = dict(FULL, bat=45)
    assert not M.battery_ok(50, 'flip')
    M.me.state = dict(FULL, bat=50)
    assert M.battery_ok(50, 'flip')
    out = capsys.readouterr().out
    assert 'Battery unknown, cannot flip' in out and 'Battery 45% is below 50%, cannot flip' in out


# ==================== Confirming that an action finished ====================
def test_ask_skips_replies_to_other_commands(M):
    M.log_file = io.StringIO()
    M.me.replies['EXT tof?'] = [(0.01, 'ok'), (0.03, 'tof 481')]
    skipped = []
    assert M.ask('EXT tof?', 0.5, expect='tof', skipped=skipped) == 'tof 481'
    assert skipped == ['ok']
    assert 'EXT tof? → tof 481' in M.log_file.getvalue() and "skipped ['ok']" in M.log_file.getvalue()


def test_ask_clears_late_replies_and_times_out(M):
    M.log_file = io.StringIO()
    M.me.responses.append(b'tof 300')
    M.me.replies['EXT tof?'] = [(0.01, 'led ok')]
    assert M.ask('EXT tof?', 0.2, expect='tof') is None
    log = M.log_file.getvalue()
    assert "Cleared late replies ['tof 300']" in log and "no reply (waited 0.2 s, skipped ['led ok'])" in log


def test_move_resends_a_lost_command(M, capsys):
    M.me.replies['forward 50'] = [(0.05, 'tof 100')]
    with pytest.raises(M.TelloException, match=r"got no response after 3 sends .*\['tof 100', 'tof 100', 'tof 100'\]"):
        M.move('forward 50', timeout=0.3)
    assert capsys.readouterr().out.count('resending') == 2


def test_move_goes_on_when_the_reply_is_lost_but_the_drone_moved(M, capsys):
    M.STILL_TIME = 0.3
    threading.Timer(0.15, M.me.state.update, kwargs={'yaw': 30}).start()
    M.move('cw 30', timeout=0.6)
    assert 'the completion reply did not come back, but the drone did move' in capsys.readouterr().out
    assert M.me.sent == ['cw 30']


def test_move_raises_on_an_error_reply(M):
    M.me.replies['flip f'] = [(0.02, 'error')]
    with pytest.raises(M.TelloException, match='flip f failed: error'):
        M.move('flip f', timeout=0.5)


# ==================== Missions ====================
@pytest.mark.parametrize('limit, cmd, steps', [
    (50, 'forward 200', ['forward 50'] * 4),
    (50, 'forward 140', ['forward 47', 'forward 47', 'forward 46']),
    (80, 'forward 140', ['forward 70', 'forward 70']),
    (50, 'forward 50', ['forward 50']),
    (50, 'back 200', ['back 200']),
    (None, 'forward 200', ['forward 200']),
])
def test_step_splits_long_forward_moves(M, monkeypatch, limit, cmd, steps):
    sent = []
    monkeypatch.setattr(M, 'step_once', sent.append)
    M.S['max_forward'] = limit
    M.step(cmd)
    assert sent == steps


def test_an_aborted_step_is_not_sent_or_printed(M, monkeypatch, capsys):
    M.mission_settled = True
    M.abort.set()
    with pytest.raises(M.MissionAborted):
        M.step_once('forward 50')
    M.abort.clear()
    monkeypatch.setattr(M, 'call', lambda hook, *args: M.abort.set())  # abort requested during before_step
    with pytest.raises(M.MissionAborted):
        M.step_once('forward 50')
    assert 'Step:' not in capsys.readouterr().out
    assert M.me.sent == []


@pytest.mark.parametrize('watching, sent', [('takeoff', False), ('land', False), ('forward 50', True), (None, True)])
def test_stop_is_not_sent_during_takeoff_or_landing(M, watching, sent):
    M.S['mission'] = 'combo'
    M.watching = watching
    M.stop_mission()
    assert ('stop' in M.me.sent) is sent


# ==================== Landing ====================
def test_land_now_when_land_is_rejected(M, monkeypatch, capsys):
    def reject(*args, **kwargs):
        raise M.TelloException('land failed: error')
    monkeypatch.setattr(M, 'move', reject)
    monkeypatch.setattr(M.time, 'sleep', lambda s: None)
    M.me.state = {}
    M.land_now()
    assert M.me.is_flying is True  # height unknown
    M.me.state = dict(FULL, h=0)
    M.land_now()
    assert M.me.is_flying is False
    assert 'Landing failed' in capsys.readouterr().out


def test_self_landing_is_detected(M, monkeypatch, capsys):
    M.SELF_LAND_TIME = 0.3
    M.me.state = dict(FULL, time=10)
    M.check_self_landed()
    M.me.state = dict(FULL, time=11)  # motors spinning
    M.check_self_landed()
    time.sleep(0.4)                   # then the motor time stops
    M.check_self_landed()
    assert M.me.is_flying is True     # still high up: state packets stopped, not a landing
    M.me.state = dict(FULL, time=11, h=0)
    monkeypatch.setattr(M, 'busy', lambda: True)
    M.check_self_landed()
    assert M.me.is_flying is True     # a mission handles its own landing
    monkeypatch.setattr(M, 'busy', lambda: False)
    M.check_self_landed()
    assert M.me.is_flying is False and 'The drone landed by itself' in capsys.readouterr().out


def test_in_air_uses_the_motors_and_the_height(M):
    M.me.is_flying = False
    M.me.state = dict(FULL, time=10)
    M.in_air()
    M.me.state = dict(FULL, time=11)
    assert M.in_air() is True         # recorded as landed, but the motors spin above the ground
    M.me.state = dict(FULL, time=12, h=0)
    assert M.in_air() is False        # motors just stopping on the ground
    M.me.is_flying = True
    assert M.in_air() is True


def test_low_battery_lands_once_per_flight(M, monkeypatch, capsys):
    landings = []
    monkeypatch.setattr(M, 'request_land', lambda: landings.append(True))
    M.me.state = dict(FULL, bat=9)
    M.check_low_battery()
    M.check_low_battery()
    assert landings == [True]
    M.me.is_flying = False
    M.check_low_battery()
    M.me.is_flying = True             # the next flight
    M.check_low_battery()
    assert landings == [True, True]
    assert capsys.readouterr().out.count('Battery at 9%, below 10%; landing automatically') == 2
