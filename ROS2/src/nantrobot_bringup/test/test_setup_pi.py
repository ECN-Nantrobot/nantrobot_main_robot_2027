import getpass
import os
from pathlib import Path
import shutil
import subprocess

PACKAGE = Path(__file__).resolve().parents[1]
SCRIPT = PACKAGE / 'scripts/setup_pi.sh'
CONFIG = '[pi5]\narm_boost=1\n'
CMDLINE = 'console=serial0,115200 console=tty1 root=PARTUUID=abc rootfstype=ext4 rootwait\n'


class Pi:
    def __init__(self, root, model='Raspberry Pi 5 Model B Rev 1.0'):
        self.root = root
        self.boot_dir = root / 'boot'
        self.boot_dir.mkdir()
        (self.boot_dir / 'config.txt').write_text(CONFIG)
        (self.boot_dir / 'cmdline.txt').write_text(CMDLINE)
        (root / 'model').write_bytes(model.encode() + b'\0')
        self.kernel_cmdline = root / 'kernel_cmdline'
        self.uart = root / 'ttyAMA0'
        self.boot()
        self.systemd = root / 'systemd'
        self.systemd.mkdir()
        self.workspace = root / 'ws'
        share = self.workspace / 'install/nantrobot_bringup/share/nantrobot_bringup/systemd'
        share.mkdir(parents=True)
        shutil.copy(PACKAGE / 'systemd/nantrobot.service', share)
        self.calls = root / 'calls'
        self.stub = root / 'stub'
        self.stub.write_text(f'#!/bin/sh\necho "$*" >> {self.calls}\n')
        self.stub.chmod(0o755)

    def boot(self):
        """Start the kernel from the boot files, as a reboot would."""
        self.kernel_cmdline.write_text(self.text('cmdline.txt'))
        if 'dtparam=uart0=on' in self.text('config.txt').splitlines():
            self.uart.touch()
        else:
            self.uart.unlink(missing_ok=True)

    def run(self, *args, check=True):
        if self.calls.exists():
            self.calls.unlink()
        env = {**os.environ, 'BOOT_DIR': str(self.boot_dir), 'MODEL_FILE': str(self.root / 'model'),
               'KERNEL_CMDLINE': str(self.kernel_cmdline), 'UART': str(self.uart),
               'SYSTEMD_DIR': str(self.systemd), 'WORKSPACE': str(self.workspace),
               'SYSTEMCTL': str(self.stub), 'USERMOD': str(self.stub)}
        result = subprocess.run([str(SCRIPT), *args], env=env, capture_output=True, text=True, check=check)
        calls = self.calls.read_text().splitlines() if self.calls.exists() else []
        return result, calls

    def text(self, name):
        return (self.boot_dir / name).read_text()


def test_first_run_enables_uart0_installs_the_service_and_reboots(tmp_path):
    pi = Pi(tmp_path)
    _, calls = pi.run()
    assert pi.text('config.txt').splitlines()[-3:] == ['[all]', '# Added by nantrobot setup_pi.sh', 'dtparam=uart0=on']
    assert pi.text('cmdline.txt') == 'console=tty1 root=PARTUUID=abc rootfstype=ext4 rootwait\n'
    assert (pi.boot_dir / 'config.txt.nantrobot.bak').read_text() == CONFIG
    assert (pi.boot_dir / 'cmdline.txt.nantrobot.bak').read_text() == CMDLINE
    service = (pi.systemd / 'nantrobot.service').read_text().splitlines()
    assert f'User={getpass.getuser()}' in service
    assert f'Environment=WORKSPACE={pi.workspace}' in service
    if getpass.getuser() != 'root':
        assert f'-aG dialout {getpass.getuser()}' in calls
    assert 'enable nantrobot.service' in calls
    assert calls[-1] == 'reboot'


def test_after_the_reboot_the_check_passes_and_a_run_changes_nothing(tmp_path):
    pi = Pi(tmp_path)
    pi.run()
    pi.boot()
    assert pi.run('--check')[0].returncode == 0
    before = {name: pi.text(name) for name in ('config.txt', 'cmdline.txt')}
    result, calls = pi.run()
    assert {name: pi.text(name) for name in before} == before
    assert 'reboot' not in calls
    assert not any(call.startswith('enable') for call in calls)
    assert 'Pi set up' in result.stdout


def test_an_installed_service_is_left_alone(tmp_path):
    pi = Pi(tmp_path)
    (pi.systemd / 'nantrobot.service').write_text('custom\n')
    pi.run()
    assert (pi.systemd / 'nantrobot.service').read_text() == 'custom\n'


def test_installs_the_service_without_rebooting_when_the_uart_already_works(tmp_path):
    pi = Pi(tmp_path)
    pi.run()
    pi.boot()
    (pi.systemd / 'nantrobot.service').unlink()
    _, calls = pi.run()
    assert 'enable nantrobot.service' in calls
    assert 'reboot' not in calls


def test_check_fails_until_the_pi_runs_set_up_and_changes_nothing(tmp_path):
    pi = Pi(tmp_path)
    assert pi.run('--check', check=False)[0].returncode == 1
    assert pi.text('config.txt') == CONFIG
    assert not (pi.systemd / 'nantrobot.service').exists()
    pi.run()
    assert pi.run('--check', check=False)[0].returncode == 1, 'set up, but not rebooted yet'
    pi.boot()
    assert pi.run('--check')[0].returncode == 0
    (pi.systemd / 'nantrobot.service').unlink()
    assert pi.run('--check', check=False)[0].returncode == 1


def test_check_fails_while_the_kernel_has_a_console_on_the_uart(tmp_path):
    pi = Pi(tmp_path)
    pi.run()
    pi.boot()
    pi.kernel_cmdline.write_text('console=ttyAMA0,115200 ' + pi.kernel_cmdline.read_text())
    assert pi.run('--check', check=False)[0].returncode == 1


def test_check_passes_on_anything_but_a_pi5(tmp_path):
    pi = Pi(tmp_path, model='Generic x86 PC')
    assert pi.run('--check')[0].returncode == 0


def test_does_not_reboot_again_when_the_changes_do_not_take_effect(tmp_path):
    pi = Pi(tmp_path)
    assert pi.run()[1][-1] == 'reboot'
    # Rebooted, but the kernel came up as before, as if the firmware read other boot files.
    result, calls = pi.run(check=False)
    assert result.returncode != 0
    assert 'reboot' not in calls
    assert 'Check' in result.stderr


def test_refuses_anything_but_a_pi5(tmp_path):
    pi = Pi(tmp_path, model='Raspberry Pi 4 Model B Rev 1.5')
    result, calls = pi.run(check=False)
    assert result.returncode != 0
    assert pi.text('config.txt') == CONFIG
    assert not (pi.systemd / 'nantrobot.service').exists()
    assert calls == []
