"""Records one push-to-talk utterance with an external capture command.

No ROS imports. The default command is ALSA's arecord writing raw samples to
stdout; anything that writes signed 16-bit mono PCM at the configured rate to
stdout works, which is how the tests feed a file instead of a microphone.
"""

from __future__ import annotations

import subprocess
import threading


class Recorder:
    """Captures audio between start() and stop().

    Args:
        command: The capture command and its arguments.
        max_bytes: Recording stops growing past this, a bound on a stuck button.
    """

    def __init__(self, command: list[str], max_bytes: int) -> None:
        self._command = command
        self._max_bytes = max_bytes
        self._process: subprocess.Popen[bytes] | None = None
        self._chunks: list[bytes] = []
        self._reader: threading.Thread | None = None

    @property
    def recording(self) -> bool:
        """Whether a capture is in progress."""
        return self._process is not None

    def start(self) -> None:
        """Begins capturing; does nothing if already recording."""
        if self._process is not None:
            return
        self._chunks = []
        self._process = subprocess.Popen(
            self._command, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
        )
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def stop(self) -> bytes:
        """Ends the capture and returns the samples recorded."""
        process, reader = self._process, self._reader
        self._process = self._reader = None
        if process is None:
            return b""
        process.terminate()
        try:
            process.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            process.kill()
        if reader is not None:
            reader.join(timeout=1.0)
        data = b"".join(self._chunks)
        # An odd byte would split a sample; drop it.
        return data[: len(data) - len(data) % 2]

    def _read(self) -> None:
        process = self._process
        if process is None or process.stdout is None:
            return
        size = 0
        while chunk := process.stdout.read(3200):
            if size < self._max_bytes:
                self._chunks.append(chunk)
                size += len(chunk)
