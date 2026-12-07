# tellosim.py provides the environment; these tests judge whether the program behaves correctly
#   Unit tests (pytest): one rule at a time; FakeTello feeds the state packets and replies each test scripts
#   Scenario tests (pytest --sim): the whole program flies in tellosim; only for safety behaviors whose outcome depends on
#   timing between the program and the drone
#   Tests check results: return values, commands sent, messages printed and the flight state the program records
import importlib.util
import os
import shutil
import subprocess
import sys
import threading
import time

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.environ['SDL_VIDEODRIVER'] = 'dummy'  # pygame without a window
os.environ['PYGAME_HIDE_SUPPORT_PROMPT'] = '1'

FULL = dict(vgx=0, vgy=0, vgz=0, yaw=0, pitch=0, roll=0, h=80, bat=60, time=10)  # a state packet of a hovering drone


class FakeTello:
    """Stands in for djitellopy's Tello; it has no flight rules, only what each test puts in"""
    def __init__(self):
        self.state = dict(FULL)  # the latest state packet
        self.responses = []      # replies waiting to be read, like djitellopy's list
        self.replies = {}        # command → [(delay in s, reply)] sent back after the command
        self.sent = []
        self.rc = []
        self.is_flying = True

    def get_current_state(self):
        return self.state

    def get_own_udp_object(self):
        return {'responses': self.responses}

    def send_rc_control(self, *vals):
        self.rc.append(vals)

    def send_command_without_return(self, cmd):
        self.sent.append(cmd)
        for delay, reply in self.replies.get(cmd, []):
            threading.Timer(delay, self.responses.append, args=(reply.encode(),)).start()


def load_main(path=os.path.join(ROOT, 'main.py')):
    spec = importlib.util.spec_from_file_location('main', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def M():
    """A fresh main.py for every test, so tests can't affect each other"""
    m = load_main()
    m.me = FakeTello()
    return m


@pytest.fixture
def sim(tmp_path):
    """Runs main.py in tellosim from a copy of the project, so logs and photos stay out of it"""
    for name in ('main.py', 'keypress.py', 'tellosim.py'):
        shutil.copy(os.path.join(ROOT, name), tmp_path)
    shutil.copytree(os.path.join(ROOT, 'features'), tmp_path / 'features')

    def run(*options, typed=()):
        """typed: (seconds, line) pairs typed into the terminal, for text mode"""
        out_path = tmp_path / 'out.txt'
        with open(out_path, 'w', encoding='utf-8') as out:
            p = subprocess.Popen([sys.executable, 'tellosim.py', 'main.py', '--headless', *options], cwd=tmp_path,
                                 stdin=subprocess.PIPE, stdout=out, stderr=subprocess.STDOUT, text=True,
                                 env=dict(os.environ, PYTHONIOENCODING='utf-8'))
            start = time.time()
            for at, line in typed:
                time.sleep(max(0, at - (time.time() - start)))
                p.stdin.write(line + '\n')
                p.stdin.flush()
            p.stdin.close()
            p.wait(timeout=180)
        return out_path.read_text(encoding='utf-8', errors='replace')
    return run


def pytest_addoption(parser):
    parser.addoption('--sim', action='store_true', help='also run the scenario tests in tellosim (a few minutes)')


def pytest_configure(config):
    config.addinivalue_line('markers', 'sim: scenario test that flies the whole program in tellosim')
    # Deprecation notices from pygame, matplotlib and their dependencies, not from this project
    config.addinivalue_line('filterwarnings', 'ignore::DeprecationWarning')
    config.addinivalue_line('filterwarnings', 'ignore:pkg_resources is deprecated:UserWarning')


def pytest_collection_modifyitems(config, items):
    if config.getoption('--sim'):
        return
    skip = pytest.mark.skip(reason='scenario test; run with pytest --sim')
    for item in items:
        if 'sim' in item.keywords:
            item.add_marker(skip)
