# tellosim.py's own logic: its options, the automatic keyboard and the attitude it reports
import re
import time
from types import SimpleNamespace

import pytest

import tellosim


def options(**changes):
    """Simulator options at their defaults, with changes"""
    opts = dict(camera='test', wall=None, battery=80, no_kit=False, takeoff_time=5.0, keys=None, duration=None,
                headless=True, no_panel=True, snapshot=None, verbose=False, drop_cmd=None, drop_reply=None,
                slow_reply=None, loss=0.0, seed=None, drop_dense=False, no_video=False, freeze_video=None)
    opts.update(changes)
    return SimpleNamespace(**opts)


def test_parse_keys():
    assert tellosim.parse_keys('e@1 UP@8-10') == [('e', 1.0, pytest.approx(1.3)), ('UP', 8.0, 10.0)]
    for bad in ('e1', 'esc@1'):
        with pytest.raises(ValueError):
            tellosim.parse_keys(bad)


def test_drop_rules():
    faults = tellosim.Faults(options(drop_cmd=['forward', 'EXT tof?@20-26']))
    assert faults.lose_cmd('forward 50') and not faults.lose_cmd('forward 50')  # a plain prefix drops one command
    faults.t0 = time.time() - 21
    assert faults.lose_cmd('EXT tof?') and faults.lose_cmd('EXT tof?')         # a time window drops every match in it
    faults.t0 = time.time() - 30
    assert not faults.lose_cmd('EXT tof?')
    for bad in ('x@5-3', 'x@5'):
        with pytest.raises(ValueError):
            tellosim.Faults(options(drop_cmd=[bad]))


def test_keys_stay_pressed_until_read():
    sim = SimpleNamespace(log=SimpleNamespace(info=lambda *args: None), opts=options(duration=10),
                          scheduler=SimpleNamespace(call_later=lambda *args: None), time_is_up=lambda *args: None)
    kb = tellosim.make_fake_keyboard(sim, [('e', 0.0, 0.1), ('UP', 0.0, 5.0)])
    assert kb.getKey('e') is False  # before init()
    kb.init()
    time.sleep(0.2)                 # the tap has ended without being read
    assert kb.getKey('e') is True and kb.getKey('e') is False
    assert kb.getKey('UP') is True and kb.getKey('UP') is True
    with pytest.raises(AttributeError):
        kb.getKey('esc')


def attitude(drone):
    m = re.search(r'pitch:(-?\d+);roll:(-?\d+)', drone.state_string())
    return int(m.group(1)), int(m.group(2))


@pytest.mark.parametrize('direction, axis', [('f', 0), ('b', 0), ('l', 1), ('r', 1)])
def test_a_flip_turns_pitch_or_roll(direction, axis):
    drone = tellosim.VirtualTello(tellosim.Simulator(options()), '192.168.10.1')
    drone.sdk = drone.flying = True
    assert attitude(drone) == (0, 0)
    drone._start_action('flip', [direction], 'flip ' + direction, ('192.168.10.2', 9000), time.time())
    drone.action['start'] -= drone.action['dur'] / 4  # a quarter of the way through
    angles = attitude(drone)
    assert 80 <= abs(angles[axis]) <= 100 and angles[1 - axis] == 0
