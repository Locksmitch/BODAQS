// Host fixture: production ButtonManager and onToggleLogging with fake time,
// pins and a stop() that blocks while the user keeps pressing Enter.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#define IRAM_ATTR
#define portMUX_TYPE int
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
#define portENTER_CRITICAL_ISR(m) ((void)(m))
#define portEXIT_CRITICAL_ISR(m) ((void)(m))
#define INPUT 0
#define INPUT_PULLUP 1
#define CHANGE 2
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)

namespace board { constexpr int BOARD_MAX_BUTTONS = 10; }

static unsigned long nowMs = 1000;
static bool pins[40];
static void (*isr)(void*);
static void* isrArg[40];
unsigned long millis() { return nowMs; }
int digitalRead(uint8_t pin) { return pins[pin]; }
void pinMode(uint8_t, int) {}
int digitalPinToInterrupt(uint8_t pin) { return pin; }
void attachInterruptArg(int pin, void (*fn)(void*), void* arg, int) { isr = fn; isrArg[pin] = arg; }

// PRODUCTION_BUTTON_HEADER
// PRODUCTION_BUTTON_MANAGER

static std::vector<std::string> trace;
static std::function<void()> duringStop;
static int starts = 0, stops = 0;

namespace UI {
  enum { TARGET_SERIAL, LVL_INFO, LVL_ERROR };
  void println(const char*, const char*, int, int) {}
  void toast(const char* text, int, int) { trace.push_back(text); }
  void status(const char*) {}
  void loop() {}
}
namespace LoggingManager {
  enum class StopReason { UserRequest };
  bool running = false;
  bool isRunning() { return running; }
  bool start() { running = true; ++starts; return true; }
  void stop(StopReason, const char*) {
    running = false; ++stops;
    trace.push_back("stop");
    nowMs += 1000;
    if (duringStop) duringStop();
    nowMs += 5000;
  }
}
static const char* evName(ButtonEvent) { return "PRESSED"; }
namespace ButtonActions { void onToggleLogging(ButtonEvent event); }
// PRODUCTION_TOGGLE

constexpr uint8_t ENTER = 4, NAV = 5;
static ButtonEvent boundEvent;
static std::vector<ButtonEvent> navEvents;
static void onEnter(ButtonEvent ev) { if (ev == boundEvent) ButtonActions::onToggleLogging(ev); }
static void onNav(ButtonEvent ev) { navEvents.push_back(ev); }

static void edge(bool down) { nowMs += 100; pins[ENTER] = !down; isr(isrArg[ENTER]); }
static void loops(int ms) { for (int t = 0; t < ms; t += 10) { nowMs += 10; ButtonManager_loop(); } }
static void tap() { edge(true); loops(50); edge(false); loops(500); }

static void runCase(ButtonEvent bound, std::function<void()> presses, bool heldAfter) {
  boundEvent = bound; starts = stops = 0; trace.clear(); LoggingManager::running = false;
  duringStop = nullptr;
  tap(); CHECK(starts == 1 && LoggingManager::running);
  duringStop = presses;
  tap(); CHECK(stops == 1);
  if (heldAfter) { loops(2000); edge(false); }
  loops(2000);
  CHECK(starts == 1);                      // no extra recording
  CHECK(!LoggingManager::running);
  duringStop = nullptr;
  tap(); CHECK(starts == 2);               // the next real press still works
  tap(); CHECK(stops == 2 && !LoggingManager::running);
}

int main() {
  for (bool& p : pins) p = true;           // active low, idle high
  ButtonManager_register(ENTER, BUTTON_INTERRUPT, 20, onEnter);
  ButtonManager_register(NAV, BUTTON_POLL, 20, onNav);

  for (ButtonEvent bound : {BUTTON_PRESSED, BUTTON_RELEASED}) {
    runCase(bound, nullptr, false);
    // Tapped once, and impatiently several times, while stop() is busy.
    runCase(bound, [] { edge(false); edge(true); edge(false); }, false);
    runCase(bound, [] { for (int i = 0; i < 5; ++i) { edge(false); edge(true); } edge(false); }, false);
    // Pressed while stop() is busy and still down when it returns.
    runCase(bound, [] { edge(false); edge(true); }, true);
  }
  runCase(BUTTON_CLICK, [] { edge(true); edge(false); }, false);

  // Hold-bound toggle (mark button): still held when stop() returns.
  boundEvent = BUTTON_HELD; starts = stops = 0; duringStop = nullptr;
  edge(true); loops(1000); edge(false); loops(500); CHECK(starts == 1);
  edge(true); loops(3000); CHECK(stops == 1);
  edge(false); loops(1000); CHECK(starts == 1 && !LoggingManager::running);

  // Polled buttons: a press held across discard is ignored, the next one works.
  navEvents.clear();
  ButtonManager_setPollingEnabled(false);
  pins[NAV] = false; ButtonManager_discardPending(); ButtonManager_setPollingEnabled(true);
  loops(2000); pins[NAV] = true; loops(500);
  CHECK(navEvents.empty());
  pins[NAV] = false; loops(50); pins[NAV] = true; loops(500);
  CHECK(navEvents.size() == 3 && navEvents[0] == BUTTON_PRESSED &&
        navEvents[1] == BUTTON_RELEASED && navEvents[2] == BUTTON_CLICK);

  std::puts("button stop runtime checks passed");
}
