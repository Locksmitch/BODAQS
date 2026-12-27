"""Exercise button handling around a blocking log stop with hardware mocked."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

from runtime_test_helpers import definition


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="g++")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]

    def source(name):
        text = (root / "src" / name).read_text(encoding="utf-8")
        return re.sub(r"^#include[^\n]*\n", "", text, flags=re.MULTILINE)

    # "Stopping..." must follow the sensors releasing the OLED's bus and
    # precede the file close and Wi-Fi reconnect that block the main loop.
    stop = definition(source("LoggingManager.cpp"), "void LoggingManager::stop(")
    order = [stop.index(text) for text in (
        "s_running = false;", "SensorManager::onLoggingStop();", 'UI::toast("Stopping..."',
        "StorageManager_drainQueuedSamples();", "StorageManager_stopLog();",
        "WiFiManager::resumeAfterLogging();")]
    assert order == sorted(order), "stop message is not between bus release and slow work"

    fixture = (root / "test/button_stop_runtime_fixture.cpp").read_text(encoding="utf-8")
    fixture = fixture.replace("// PRODUCTION_BUTTON_HEADER", source("ButtonManager.h"))
    fixture = fixture.replace("// PRODUCTION_BUTTON_MANAGER", source("ButtonManager.cpp"))
    fixture = fixture.replace("// PRODUCTION_TOGGLE", definition(
        source("ButtonActions.cpp"), "void ButtonActions::onToggleLogging("))
    with tempfile.TemporaryDirectory(prefix="bodaqs-button-stop-") as temp:
        cpp = Path(temp) / "runtime.cpp"
        exe = Path(temp) / "runtime.exe"
        cpp.write_text(fixture, encoding="utf-8")
        subprocess.run([args.compiler, "-std=gnu++2a", "-Wall", "-Wextra", "-Wno-unused-function",
                        str(cpp), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
