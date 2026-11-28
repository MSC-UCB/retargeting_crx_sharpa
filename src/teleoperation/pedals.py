"""Optional Linux PCsensor input; no ROS imports or robot ownership.

Verified unit: left A (30) resumes, middle B (48) pauses, right C (46) exits.
Only dedicated FootSwitch event devices are opened; regular keyboard input is untouched.
"""

from pathlib import Path
import os
import select
import struct
import threading
import time


EVENT = struct.Struct('@llHHi')
KEY_ACTIONS = {30: 'resume', 48: 'pause', 46: 'exit'}
GRAB = 0x40044590  # EVIOCGRAB; imported fcntl lazily for non-Linux/offline imports.


class PedalInput:
    """One input thread, owned and closed by the execution flow.

    Permission/grab/open errors refuse startup. Disconnects and reader/callback failures
    terminate the session. Closing never automatically reconnects or resumes anything.
    """

    def __init__(self, paths=None):
        self.paths = paths
        self._fds, self._buffers = {}, {}
        self._pressed, self._last_press = set(), {}
        self._done = threading.Event()
        self._thread = None
        self.error = None

    def start(self, callback):
        import fcntl

        if self._thread is not None or self._done.is_set():
            raise RuntimeError('Pedal reader cannot be restarted')
        paths = (tuple(Path('/dev/input/by-id').glob('usb-PCsensor_FootSwitch-event*'))
                 if self.paths is None else tuple(map(Path, self.paths)))
        if not paths:
            raise RuntimeError('PCsensor FootSwitch not found; connect it before using --pedals')
        try:
            for path in sorted(paths):
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
                self._fds[fd], self._buffers[fd] = path, b''
                fcntl.ioctl(fd, GRAB, 1)
            self._thread = threading.Thread(target=self._run, args=(callback,),
                                            name='sharpa_pedals', daemon=True)
            self._thread.start()
        except (OSError, RuntimeError) as exc:
            self.close()
            raise RuntimeError(
                f'Cannot read/grab PCsensor pedal: {exc}. Check device permissions and '
                'close other pedal readers; see the README pedal setup.') from exc

    def _decode(self, fd, payload):
        data = self._buffers[fd] + payload
        size = len(data) - len(data) % EVENT.size
        actions = set()
        for offset in range(0, size, EVENT.size):
            _, _, kind, code, value = EVENT.unpack_from(data, offset)
            if kind == 0 and code == 3:  # SYN_DROPPED: keys/releases may have been lost.
                raise OSError('FootSwitch input overflow; restart the session')
            if kind != 1 or code not in KEY_ACTIONS or value not in (0, 1):
                continue  # EV_KEY only; held-key repeats never resume.
            key = fd, code
            if value == 0:
                self._pressed.discard(key)
                continue
            already_down = any(other_code == code for _, other_code in self._pressed)
            self._pressed.add(key)
            now = time.monotonic()
            if already_down or now - self._last_press.get(code, -float('inf')) < .15:
                continue
            self._last_press[code] = now
            actions.add(KEY_ACTIONS[code])
        self._buffers[fd] = data[size:]
        return actions

    def _run(self, callback):
        try:
            while not self._done.is_set():
                ready, _, _ = select.select(tuple(self._fds), (), (), .01)
                actions = set()
                for fd in ready:
                    for _ in range(8):  # Bound a noisy device; process stop keys promptly.
                        if self._done.is_set():
                            break
                        try:
                            payload = os.read(fd, EVENT.size * 64)
                        except BlockingIOError:
                            break
                        if not payload:
                            raise OSError(f'FootSwitch disconnected: {self._fds[fd]}')
                        actions.update(self._decode(fd, payload))
                # Simultaneous keys cannot resume over a pause/exit request.
                action = next((a for a in ('exit', 'pause', 'resume') if a in actions), None)
                if action is not None and not self._done.is_set():
                    callback(action, f'{action} pedal')
                    if action == 'exit':
                        return
        except Exception as exc:
            if not self._done.is_set():
                self.error = str(exc)
                try:
                    callback('fault', self.error)
                except Exception:
                    pass  # The flow latches its output gate before contacting the backend.

    def close(self):
        import fcntl

        self._done.set()
        thread = self._thread
        if thread is not None and thread.ident is not None and thread is not threading.current_thread():
            thread.join(timeout=2.)
        for fd in tuple(self._fds):
            try:
                fcntl.ioctl(fd, GRAB, 0)
            except OSError:
                pass
            os.close(fd)
        self._fds.clear()
        self._buffers.clear()
        self._pressed.clear()
