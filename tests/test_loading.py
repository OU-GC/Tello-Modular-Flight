# Loading modules and checking settings in main.py: problems are reported before connecting to the drone
import os
import shutil
import subprocess
import sys

from conftest import ROOT, load_main

ALL_MODULES = 'query,flip,combo,snail,led,tof,video,face,gesture,photo'


def run_main(*args):
    result = subprocess.run([sys.executable, 'main.py', *args], cwd=ROOT, capture_output=True, encoding='utf-8',
                            errors='replace', timeout=120, env=dict(os.environ, PYTHONIOENCODING='utf-8'))
    return result.stdout


def test_dry_run_loads_every_module():
    out = run_main('--dry-run', '--load=' + ALL_MODULES)
    assert 'Features: ' in out and '[Error' not in out


def test_command_line_errors():
    out = run_main('--dry-run', '--load=flip', '--lod=x', '--input=voice')
    assert "Unknown argument '--lod=x'" in out and "Did you mean '--load'?" in out
    assert "INPUT_MODE is 'voice'" in out


def test_load_errors(M):
    M.LOAD = ['flp', 'query', 'query']
    M.load_features()
    reasons = ' '.join(reason for reason, _ in M.ERRORS)
    fixes = ' '.join(fix for _, fix in M.ERRORS)
    assert "Feature module 'flp' not found" in reasons and "Did you mean 'flip'?" in fixes
    assert "'query' is listed twice in LOAD" in reasons


def test_missing_package_hints(M, monkeypatch, tmp_path):
    monkeypatch.setitem(sys.modules, 'mediapipe', None)  # "import mediapipe" fails as if not installed
    M.LOAD = ['gesture']
    M.load_features()
    assert 'pip install -r requirements.txt' in M.ERRORS[-1][1]
    (tmp_path / 'xmod.py').write_text("import totally_missing_pkg\nregister('xmod')\n")
    M.FEATURE_DIR, M.LOAD = str(tmp_path), ['xmod']
    M.load_features()
    assert 'pip install totally_missing_pkg' in M.ERRORS[-1][1]


def pasted_copy(tmp_path, code):
    """A copy of main.py with code pasted into the "Paste feature modules here" section"""
    shutil.copytree(os.path.join(ROOT, 'features'), tmp_path / 'features')
    with open(os.path.join(ROOT, 'main.py'), encoding='utf-8') as f:
        text = f.read()
    i = text.index('\n', text.index('# Paste the whole content of features/xxx.py below this line')) + 1
    (tmp_path / 'main.py').write_text(text[:i] + code + text[i:], encoding='utf-8')
    return load_main(str(tmp_path / 'main.py'))


def test_pasted_module(tmp_path):
    with open(os.path.join(ROOT, 'features', 'flip.py'), encoding='utf-8') as f:
        M = pasted_copy(tmp_path, f.read())
    M.claim_pasted_names()
    M.LOAD = ['query']
    M.load_features()
    M.check_features()
    assert not M.ERRORS and set(M.FEATURES) == {'flip', 'query'}
    M.LOAD = ['flip']
    M.load_features()
    assert 'already pasted into main.py and also listed in LOAD' in M.ERRORS[-1][0]


def test_pasted_name_clash(tmp_path):
    M = pasted_copy(tmp_path, "ask = 1\nregister('bad')\n")
    M.claim_pasted_names()
    assert 'the name ask clashes with main.py' in M.ERRORS[0][0]
