#include "UploadModeManager.h"

#include "DebugLog.h"
#include "TransferLock.h"
#include "UI.h"
#include "WebServerManager.h"
#include "WiFiManager.h"

#define UPLOAD_LOGI(...) LOGI_TAG("Upload", __VA_ARGS__)
#define UPLOAD_LOGW(...) LOGW_TAG("Upload", __VA_ARGS__)

namespace {
  UploadModeLoggingActiveFn s_isLogging = nullptr;
  TransferLock s_lock;

  bool loggingActive_() {
    return s_isLogging && s_isLogging();
  }
}

void UploadModeManager::begin(UploadModeLoggingActiveFn isLoggingFn) {
  s_isLogging = isLoggingFn;
  s_lock.clear();
}

bool UploadModeManager::isActive() {
  return s_lock.active();
}

bool UploadModeManager::canEnter() {
  return !loggingActive_();
}

bool UploadModeManager::noteTransfer() {
  if (loggingActive_()) {
    return false;
  }
  const bool wasActive = s_lock.active();
  s_lock.touch(millis());
  if (!wasActive) {
    UPLOAD_LOGI("transfer lock set\n");
    UI::status("Upload mode");
    WiFiManager::refreshDiscovery();
  }
  return true;
}

bool UploadModeManager::enter() {
  if (!noteTransfer()) {
    UPLOAD_LOGW("enter refused: logging active\n");
    return false;
  }
  return true;
}

void UploadModeManager::exit(bool quiet) {
  if (!s_lock.active()) {
    return;
  }

  s_lock.clear();
  UPLOAD_LOGI("transfer lock cleared\n");
  if (!quiet) UI::status("Ready");
  WiFiManager::refreshDiscovery();
}

void UploadModeManager::tick() {
  if (!s_lock.active()) return;
  if (s_lock.expired(millis()) || !WebServerManager::isRunning()) {
    // Quiet while recording: do not overwrite the "Logging" status text.
    exit(loggingActive_());
  }
}

const char* UploadModeManager::stateLabel() {
  return s_lock.active() ? "upload" : "normal";
}
