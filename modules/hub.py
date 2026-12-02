"""hub.py — pengganti Redis in-process untuk telemetri & perintah web."""
import queue
import threading

class _PubSub:
    def __init__(self, bus):
        self.bus = bus
        self.q = queue.Queue(maxsize=2)
        self.bus.add_sub(self)

    def subscribe(self, channel):
        pass

    def get_message(self, timeout=0.1):
        try:
            return self.q.get(timeout=timeout)
        except queue.Empty:
            return None


class InProcessBus:
    def __init__(self):
        self.subs = []
        self._lock = threading.Lock()
        self.latest_telemetry = None
        self.latest_vision = None

    def add_sub(self, sub):
        with self._lock:
            self.subs.append(sub)

    def remove_sub(self, sub):
        with self._lock:
            if sub in self.subs:
                self.subs.remove(sub)

    def publish(self, channel, message_json):
        if channel == "asv_telemetry":
            self.latest_telemetry = message_json
        elif channel == "asv_vision":
            self.latest_vision = message_json
        item = {"type": "message", "channel": channel, "data": message_json}
        with self._lock:
            for s in self.subs:
                try:
                    s.q.put_nowait(item)
                except queue.Full:
                    try: s.q.get_nowait()
                    except queue.Empty: pass
                    try: s.q.put_nowait(item)
                    except queue.Full: pass

    def pubsub(self):
        return _PubSub(self)

    def close(self):
        pass

    def ping(self):
        return True


_BUS = InProcessBus()


def get_bus():
    return _BUS
