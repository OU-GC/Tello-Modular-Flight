# Scenario tests: the whole program flies in tellosim (run with pytest --sim)
# Only safety behaviors whose outcome depends on timing between the program and the drone
import pytest

pytestmark = pytest.mark.sim

LANDED = '[SIM 192.168.10.1] landed'


def test_q_during_an_automatic_takeoff_lands(sim):
    out = sim('--load=combo', '--keys', '8@1 q@3', '--duration', '25')
    assert 'Landing failed' not in out and 'Step:' not in out
    assert out.index('takeoff finished') < out.index(LANDED) < out.index('time is up')


def test_lost_commands_and_replies_in_a_mission(sim):
    out = sim('--load=combo', '--keys', '8@1', '--drop-cmd', 'up', '--drop-reply', 'cw', '--drop-reply', 'flip f',
              '--duration', '55')
    assert 'up 30: the drone did not move, the command was probably lost; resending (retry 1)' in out
    assert 'cw 360: the completion reply did not come back, but the drone did move' in out
    assert 'flip f: the completion reply did not come back, but the drone did move' in out
    assert out.count('running cw 360') == 1 and out.count('running flip f') == 1
    assert out.count('Step:') == 5


def test_tof_failure_in_flight_lands(sim):
    out = sim('--load=tof', '--keys', 'e@1 UP@8-30', '--drop-reply', 'EXT tof?@15-60', '--duration', '30')
    assert 'Cannot measure the distance ahead 3 times in a row, forcing a landing!' in out and LANDED in out


def test_a_wall_ahead_lands_before_hitting_it(sim):
    out = sim('--load=tof', '--wall', '150', '--keys', 'e@1 UP@8-20', '--duration', '30')
    assert 'too close, forcing a landing!' in out and LANDED in out and 'hit the wall' not in out


def test_l_cancels_queued_text_commands_and_lands(sim):
    out = sim('--load=flip', '--input=text', '--duration', '40',
              typed=[(3, 't'), (14, 'forward 50'), (14.2, 'cw 90'), (14.4, 'cw 90'), (14.8, 'l'), (22, 'q')])
    assert 'Cancelled 2 queued command(s)' in out and LANDED in out and 'running cw 90' not in out
