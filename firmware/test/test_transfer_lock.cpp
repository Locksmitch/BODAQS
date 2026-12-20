// test_transfer_lock.cpp - timing rule of the automatic transfer lock (TransferLock.h)

#include <cstdio>

#include "TransferLock.h"

int runTransferLockTests() {
    int passed = 0;
    int failed = 0;

    auto check = [&](bool condition, const char* description) {
        if (condition) {
            ++passed;
        } else {
            std::printf("    FAIL: test_transfer_lock: %s\n", description);
            ++failed;
        }
    };

    TransferLock lock;
    check(!lock.active() && !lock.expired(0), "starts clear and cannot expire");
    check(!lock.expired(1000000), "a clear lock never reports expired");

    lock.touch(1000);
    check(lock.active(), "a request sets the lock");
    check(!lock.expired(1000), "not expired at once");
    check(!lock.expired(1000 + TransferLock::kTimeoutMs - 1), "not expired just before the timeout");
    check(lock.expired(1000 + TransferLock::kTimeoutMs), "expired exactly at the timeout");
    check(lock.expired(1000 + TransferLock::kTimeoutMs + 5000), "stays expired until it is cleared");

    lock.touch(1000 + 50000);
    check(!lock.expired(1000 + TransferLock::kTimeoutMs), "a later request keeps it alive");
    check(lock.expired(1000 + 50000 + TransferLock::kTimeoutMs), "and the timeout counts from the last request");

    lock.clear();
    check(!lock.active() && !lock.expired(5000000), "clear ends it at once");

    // millis() wraps about every 49.7 days: the rule must survive it.
    TransferLock wrap;
    const uint32_t nearEnd = 0xFFFFFFFFu - 10000u;
    wrap.touch(nearEnd);
    check(!wrap.expired(nearEnd + 30000u), "30 s later across the wrap is not expired");
    check(wrap.expired(nearEnd + 60000u), "60 s later across the wrap is expired");

    check(TransferLock::kTimeoutMs == 60000, "timeout is 60 seconds");

    std::printf("Transfer lock: %d passed, %d failed\n", passed, failed);
    return failed;
}
