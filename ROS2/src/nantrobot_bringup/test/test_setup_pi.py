import os
from pathlib import Path
import subprocess

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/setup_pi.sh'
CMDLINE = 'console=serial0,115200 console=tty1 root=PARTUUID=abc rootfstype=ext4 rootwait\n'


def make_pi(tmp_path, model):
    boot = tmp_path / 'boot'
    boot.mkdir()
    (boot / 'config.txt').write_text('[pi4]\narm_boost=1\n')
    (boot / 'cmdline.txt').write_text(CMDLINE)
    (tmp_path / 'model').write_bytes(model.encode() + b'\0')
    return boot


def run(tmp_path, boot, user='robot'):
    log = tmp_path / 'calls'
    stub = tmp_path / 'stub'
    stub.write_text(f'#!/bin/sh\necho "$0 $*" >> {log}\n')
    stub.chmod(0o755)
    env = {**os.environ, 'BOOT_DIR': str(boot), 'MODEL_FILE': str(tmp_path / 'model'),
           'SYSTEMCTL': str(stub), 'USERMOD': str(stub), 'SUDO_USER': user}
    result = subprocess.run([str(SCRIPT)], env=env, capture_output=True, text=True, check=True)
    return result.stdout, log.read_text() if log.exists() else ''


def test_pi4_enables_the_full_uart_and_frees_it_from_the_console(tmp_path):
    boot = make_pi(tmp_path, 'Raspberry Pi 4 Model B Rev 1.5')
    out, calls = run(tmp_path, boot)
    config = (boot / 'config.txt').read_text().splitlines()
    assert config[config.index('[all]'):][-2:] == ['enable_uart=1', 'dtoverlay=disable-bt']
    assert (boot / 'cmdline.txt').read_text() == 'console=tty1 root=PARTUUID=abc rootfstype=ext4 rootwait\n'
    assert (boot / 'config.txt.nantrobot.bak').read_text() == '[pi4]\narm_boost=1\n'
    assert 'disable --now serial-getty@ttyAMA0.service' in calls
    assert '-aG dialout robot' in calls
    assert 'serial_port: /dev/serial0' in out
    assert 'Reboot to apply' in out


def test_running_again_changes_nothing(tmp_path):
    boot = make_pi(tmp_path, 'Raspberry Pi 4 Model B Rev 1.5')
    run(tmp_path, boot)
    before = {name: (boot / name).read_text() for name in ('config.txt', 'cmdline.txt')}
    out, _ = run(tmp_path, boot)
    assert {name: (boot / name).read_text() for name in before} == before
    assert 'already set up' in out


def test_pi5_enables_uart0(tmp_path):
    boot = make_pi(tmp_path, 'Raspberry Pi 5 Model B Rev 1.0')
    out, _ = run(tmp_path, boot)
    config = (boot / 'config.txt').read_text().splitlines()
    assert 'dtparam=uart0=on' in config
    assert 'dtoverlay=disable-bt' not in config
    assert 'serial_port: /dev/ttyAMA0' in out


def test_refuses_anything_but_a_pi(tmp_path):
    boot = make_pi(tmp_path, 'Generic x86 PC')
    env = {**os.environ, 'BOOT_DIR': str(boot), 'MODEL_FILE': str(tmp_path / 'model')}
    result = subprocess.run([str(SCRIPT)], env=env, capture_output=True, text=True)
    assert result.returncode != 0
    assert (boot / 'config.txt').read_text() == '[pi4]\narm_boost=1\n'
