import logging
import sys
import threading

try:
    from functools import cache
except ImportError:
    from functools import lru_cache

    cache = lru_cache(maxsize=None)


@cache
def is_headless():
    """Detects if pynput global keyboard listener cannot be used."""
    try:
        import pynput  # noqa: F401

        return False
    except Exception:
        return True


def _start_stdin_fallback(events: dict):
    stop_flag = threading.Event()

    def _reader():
        print("[keyboard] Using terminal input mode: type s/e/r/q + Enter")
        while not stop_flag.is_set():
            line = sys.stdin.readline()
            if not line:
                break
            ch = line.strip().lower()[:1]
            if ch == "s":
                events["start_recording"] = True
            elif ch == "e":
                events["finish_current_recording"] = True
            elif ch == "r":
                events["finish_current_recording"] = True
                events["rerecord_episode"] = True
            elif ch == "q":
                events["stop_recording"] = True
                break

    thread = threading.Thread(target=_reader, daemon=True)
    thread.start()

    class _StdinListener:
        def stop(self):
            stop_flag.set()

    return _StdinListener()


def init_keyboard_listener():
    events = {
        "rerecord_episode": False,
        "stop_recording": False,
        "start_recording": False,
        "finish_current_recording": False,
    }

    if is_headless():
        logging.warning("pynput unavailable or headless display; falling back to terminal stdin (s/e/r/q + Enter).")
        return _start_stdin_fallback(events), events

    from pynput import keyboard

    def on_press(key):
        try:
            if hasattr(key, "char") and key.char:
                ch = key.char.lower()
                if ch == "e":
                    events["finish_current_recording"] = True
                elif ch == "r":
                    events["finish_current_recording"] = True
                    events["rerecord_episode"] = True
                elif ch == "q":
                    events["stop_recording"] = True
                elif ch == "s":
                    events["start_recording"] = True
        except Exception as exc:
            print(f"Error handling key press: {exc}")

    try:
        listener = keyboard.Listener(on_press=on_press)
        listener.start()
        return listener, events
    except Exception:
        return _start_stdin_fallback(events), events
