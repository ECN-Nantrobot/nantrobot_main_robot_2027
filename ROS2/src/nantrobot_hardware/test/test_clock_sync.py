import time

from _mcu import ClockSync

MS = 1_000_000


def test_converts_around_midpoint_and_expires():
    clock = ClockSync(100)
    request = clock.start(1000 * MS)
    clock.accept(request, 7, 10000, 1004 * MS)
    assert clock.convert(7, 9000, 1005 * MS) == (1001 * MS, False)
    assert clock.convert(7, 12000, 1005 * MS) == (1004 * MS, False)
    assert clock.convert(7, 12000, 1103 * MS) == (None, True)


def test_reboot_requires_new_reply_and_rejects_old_id():
    clock = ClockSync(3000)
    old = clock.start(1000 * MS)
    clock.accept(old, 1, 8000, 1002 * MS)
    assert clock.convert(2, 100, 1010 * MS) == (None, True)
    fresh = clock.start(1011 * MS)
    clock.accept(old, 1, 8000, 1012 * MS)
    assert clock.convert(1, 8000, 1012 * MS)[0] is None
    clock.accept(fresh, 2, 200, 1013 * MS)
    assert clock.convert(2, 200, 1014 * MS) == (1012 * MS, False)



def test_reply_deadline_and_five_retries():
    clock = ClockSync(3000)
    sent = 1000 * MS
    request = clock.start(sent)
    clock.accept(request, 3, 0, sent + 101 * MS)
    assert clock.convert(3, 0, sent + 101 * MS)[0] is None
    for _ in range(5):
        time.sleep(0.11)
        sent += 110 * MS
        retry = clock.retry(sent)
        assert retry is not None and retry != request
        request = retry
    time.sleep(0.11)
    assert clock.retry(sent + 110 * MS) is None
    assert not clock.pending()
