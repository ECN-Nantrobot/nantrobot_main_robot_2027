import time

from _mcu import ClockSync

MS = 1_000_000


def test_converts_around_midpoint():
    clock = ClockSync()
    request = clock.start(1000 * MS)
    clock.accept(request, 7, 10000, 1004 * MS)
    assert clock.convert(7, 9000, 1005 * MS) == (1001 * MS, False)
    assert clock.convert(7, 12000, 1005 * MS) == (1004 * MS, False)


def test_mapping_survives_until_retries_run_out():
    clock = ClockSync(reply_timeout_ms=20, retries=1)
    request = clock.start(1000 * MS)
    clock.accept(request, 7, 10000, 1004 * MS)
    # A later round fails: the old mapping holds while retries remain.
    first = clock.start(5000 * MS)
    time.sleep(0.03)
    retry = clock.retry(5030 * MS)
    assert retry not in (None, first)
    assert clock.convert(7, 12000, 5030 * MS) == (1004 * MS, False)
    # The last retry goes unanswered: the MCU clock is no longer trusted.
    time.sleep(0.03)
    assert clock.retry(5060 * MS) is None
    assert not clock.pending()
    assert clock.convert(7, 12000, 5060 * MS)[0] is None


def test_reboot_requires_new_reply_and_rejects_old_id():
    clock = ClockSync()
    old = clock.start(1000 * MS)
    clock.accept(old, 1, 8000, 1002 * MS)
    assert clock.convert(2, 100, 1010 * MS) == (None, True)
    fresh = clock.start(1011 * MS)
    clock.accept(old, 1, 8000, 1012 * MS)
    assert clock.convert(1, 8000, 1012 * MS)[0] is None
    clock.accept(fresh, 2, 200, 1013 * MS)
    assert clock.convert(2, 200, 1014 * MS) == (1012 * MS, False)


def test_reply_deadline_and_retries():
    clock = ClockSync(retries=3)
    sent = 1000 * MS
    request = clock.start(sent)
    clock.accept(request, 3, 0, sent + 101 * MS)
    assert clock.convert(3, 0, sent + 101 * MS)[0] is None
    for _ in range(3):
        time.sleep(0.11)
        sent += 110 * MS
        retry = clock.retry(sent)
        assert retry is not None and retry != request
        request = retry
    time.sleep(0.11)
    assert clock.retry(sent + 110 * MS) is None
    assert not clock.pending()
