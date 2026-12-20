#pragma once

#include <Arduino.h>

typedef bool (*UploadModeLoggingActiveFn)();

// Automatic file-transfer lock (still called "upload mode" in the API).
//
// There is no user switch. A transfer request sets the lock, each further
// request keeps it alive, and it ends 60 s after the last one (see
// TransferLock.h), when Wi-Fi stops, or when a recording starts. While it is
// set, settings edits and manual file changes are refused.
namespace UploadModeManager {

  void begin(UploadModeLoggingActiveFn isLoggingFn = nullptr);
  bool isActive();
  bool canEnter();
  bool enter();                  // legacy endpoint: same as a transfer request
  bool noteTransfer();           // a transfer request arrived; false while logging
  void exit(bool quiet = false); // clear the lock (quiet: no status text change)
  void tick();                   // call from the main loop: ends the lock when idle
  const char* stateLabel();

} // namespace UploadModeManager
