import time
from pathlib import Path

from voice_bridge.audio import Recorder


def test_the_recorder_returns_what_the_command_wrote(tmp_path: Path) -> None:
    clip = tmp_path / "clip.raw"
    clip.write_bytes(bytes(range(256)) * 25 + b"x")
    recorder = Recorder(["cat", str(clip)], max_bytes=1 << 20)
    recorder.start()
    time.sleep(0.2)
    data = recorder.stop()
    assert data == clip.read_bytes()[:-1]
    assert not recorder.recording


def test_recording_stops_growing_past_the_limit() -> None:
    recorder = Recorder(["head", "-c", "100000", "/dev/zero"], max_bytes=6400)
    recorder.start()
    time.sleep(0.2)
    assert len(recorder.stop()) == 6400


def test_stop_without_start_is_empty() -> None:
    assert Recorder(["true"], max_bytes=10).stop() == b""
