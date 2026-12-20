#pragma once
// TransferLock.h - the timing rule behind the automatic file-transfer lock.
//
// The lock is set by transfer requests (never by the user). Each further
// request keeps it alive; it ends kTimeoutMs after the last one. Kept free of
// hardware code so it is covered by host tests (test/test_transfer_lock.cpp).

#include <stdint.h>

struct TransferLock {
  static constexpr uint32_t kTimeoutMs = 60000;

  void touch(uint32_t nowMs) { active_ = true; lastMs_ = nowMs; }
  void clear() { active_ = false; }
  bool active() const { return active_; }

  // True when the lock is set but no transfer request has arrived for kTimeoutMs.
  // Unsigned subtraction keeps this correct when millis() wraps around.
  bool expired(uint32_t nowMs) const {
    return active_ && static_cast<uint32_t>(nowMs - lastMs_) >= kTimeoutMs;
  }

 private:
  bool     active_ = false;
  uint32_t lastMs_ = 0;
};
