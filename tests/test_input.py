# Input in main.py and keypress.py: keys, typed commands and their conflict checks
import pygame
import pytest


def press(key):
    pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=key))


# ==================== Key mode ====================
def test_keypress_module():
    import keypress as kp
    kp.init()
    assert kp.getKey('e') is False
    with pytest.raises(AttributeError):
        kp.getKey('esc')
    press(pygame.K_e)
    kp.getKey('e')
    assert not pygame.event.get(pygame.KEYDOWN)  # getKey empties the event queue


def test_read_keys_takes_presses_from_the_event_queue(M):
    M.kp.init()
    calls = []
    M.builtin_takeoff = lambda: calls.append('takeoff')
    M.request_land = lambda: calls.append('land')
    press(pygame.K_e)
    assert M.read_keys() == [0, 0, 0, 0] and calls == ['takeoff']
    M.read_keys()
    assert calls == ['takeoff']  # a press counts once
    press(pygame.K_q)
    M.read_keys()
    assert calls == ['takeoff', 'land']
    press(pygame.K_ESCAPE)
    M.read_keys()
    assert M.running is False


def test_builtin_key_errors(M):
    M.BUILTIN_KEYS = dict(M.BUILTIN_KEYS, quit='esc', land='w')
    M.check_keys([])
    reasons = ' '.join(reason for reason, _ in M.ERRORS)
    assert "'esc' (quit) does not exist" in reasons and "'land' and 'up' both use key 'w'" in reasons


def test_feature_key_conflict_lists_free_keys(M):
    M.FEATURES['flip'] = {'source': 'features/flip.py'}
    M.check_keys([('flip', M.action('e', 'fl', 'flip left', None)), ('flip', M.action('5', 'fr', 'flip right', None))])
    (reason, fix), = M.ERRORS
    assert "framework's take off key" in reason
    free = fix.split('Unused keys: ')[1].split()
    assert '4' in free and not {'5', 'e', 'q', 'w'} & set(free)


# ==================== Text mode ====================
def test_text_commands(M, monkeypatch, capsys):
    missions, actions = [], []
    monkeypatch.setattr(M, 'run_mission', lambda name, fn: missions.append(name))
    monkeypatch.setattr(M, 'builtin_takeoff', lambda: actions.append('takeoff'))
    M.INPUT_MODE = 'text'
    M.FEATURES['x'] = {'help': '', 'actions': [M.action('m', 'go', 'go', lambda: actions.append('go'), instant=True)]}
    for line in ('forward', 'flip x', 'cw 9o', 'xyz', 'Forward 50', ' t ', 'go', 'h', 'q'):
        M.handle_text(line)
    out = capsys.readouterr().out
    assert out.count('Bad command format') == 3 and 'Unknown command: xyz (type h for help)' in out
    assert missions == ['forward 50'] and actions == ['takeoff', 'go']
    assert 'Controls (type a command and press Enter)' in out and M.running is False


def test_text_commands_wait_for_the_mission_and_l_cancels_them(M, monkeypatch, capsys):
    state = {'busy': False}
    started, landings = [], []

    def run_mission(name, fn):
        started.append(name)
        state['busy'] = True
    monkeypatch.setattr(M, 'busy', lambda: state['busy'])
    monkeypatch.setattr(M, 'run_mission', run_mission)
    monkeypatch.setattr(M, 'request_land', lambda: landings.append(True))
    for line in ('forward 50', 'cw 90', 'ccw 90'):
        M.text_queue.put(line)
    M.read_text()
    assert started == ['forward 50']  # the others wait
    state['busy'] = False
    M.read_text()
    assert started == ['forward 50', 'cw 90']  # run in order, one at a time
    M.text_queue.put('l')
    M.read_text()
    assert landings == [True] and 'Cancelled 1 queued command(s)' in capsys.readouterr().out
    state['busy'] = False
    M.read_text()
    assert started == ['forward 50', 'cw 90']


def test_text_command_conflicts(M):
    M.FEATURES.update(a={'source': 'a.py', 'actions': [M.action('m', 'up', 'x', None), M.action('n', 't', 'y', None)]},
                      b={'source': 'b.py', 'actions': [M.action('o', 'go', 'z', None), M.action('p', 'go', 'w', None)]})
    M.check_words([(name, a) for name, f in M.FEATURES.items() for a in f['actions']])
    reasons = ' '.join(reason for reason, _ in M.ERRORS)
    assert "uses the command 'up', which is the framework's SDK action command" in reasons
    assert "uses the command 't', which is the framework's take off command" in reasons
    assert "both use the command 'go'" in reasons
