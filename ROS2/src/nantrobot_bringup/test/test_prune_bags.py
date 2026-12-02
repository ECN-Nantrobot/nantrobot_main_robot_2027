import os
from pathlib import Path
import subprocess

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/prune_bags.sh'


def make_bag(root, name, age_s, size_kb=1024):
    bag = root / name
    bag.mkdir()
    (bag / 'metadata.yaml').write_text('rosbag2_bagfile_information:\n')
    (bag / f'{name}_0.mcap').write_bytes(bytes(size_kb * 1024))
    stamp = bag.stat().st_mtime - age_s
    os.utime(bag, (stamp, stamp))
    return bag


def prune(root, max_mb):
    return subprocess.run([str(SCRIPT)], env={**os.environ, 'BAG_DIR': str(root), 'BAG_MAX_MB': str(max_mb)},
                          capture_output=True, text=True, check=True)


def test_deletes_the_oldest_bags_first_and_keeps_the_newest(tmp_path):
    bags = [make_bag(tmp_path, f'bag{i}', age_s=(4 - i) * 100) for i in range(4)]  # bag0 is oldest
    prune(tmp_path, 2)
    assert not bags[0].exists()
    assert bags[3].exists()
    used_kb = int(subprocess.run(['du', '-sk', str(tmp_path)], capture_output=True, text=True).stdout.split()[0])
    assert used_kb <= 2 * 1024


def test_leaves_everything_when_under_the_cap(tmp_path):
    bags = [make_bag(tmp_path, f'bag{i}', age_s=i) for i in range(3)]
    prune(tmp_path, 100)
    assert all(bag.exists() for bag in bags)


def test_never_deletes_a_folder_that_is_not_a_bag(tmp_path):
    other = tmp_path / 'notes'
    other.mkdir()
    (other / 'keep.txt').write_bytes(bytes(3 * 1024 * 1024))
    os.utime(other, (1, 1))   # the oldest folder, but not a bag
    bag = make_bag(tmp_path, 'bag', age_s=10)
    prune(tmp_path, 1)
    assert (other / 'keep.txt').exists()
    assert bag.exists()


def test_a_missing_folder_is_not_an_error(tmp_path):
    prune(tmp_path / 'missing', 1)
