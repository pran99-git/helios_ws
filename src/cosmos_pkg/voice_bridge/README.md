# voice_bridge

Push-to-talk voice commands for [`cosmos_bridge`](../cosmos_bridge/README.md).
Hold the gamepad's talk button, say "go to the red crate", release. The words
go to cosmos_bridge exactly as if they had been typed.

**Status:** untested with a real microphone.

## Architecture

```
  /joy (button 0 held) ──► Recorder: arecord -> raw PCM
                                   │ released (0.3 s to 15 s)
                                   v
                        one worker thread, newest recording waiting
                                   │
                        stt_client ──HTTP──► voice_server (Whisper)
                                   │ "Rover, go to the red crate."
                                   v
                        cosmos_bridge.commands
                        ┌──────────┴──────────┐
         goto, explore, home, stop          ignore
                        │                     │
               /cosmos/goal_text           log only
                  (the words)

  every transcript ──► /voice/transcript
```

Upstream: the gamepad (`joy_node` from terminal 1), a microphone, and
[`voice_server`](../voice_server/README.md). Downstream: `cosmos_bridge`, which
parses the same words again, grounds the target and sends the goal to
`rl_supervisor`.

## Commands

The words are parsed by `cosmos_bridge/commands.py`; the full table is in
[cosmos_bridge's README](../cosmos_bridge/README.md#commands). In short:

| Say | Result |
|---|---|
| "go to the red crate", "rover, find the blue bin" | target set |
| "explore", "go home" | explore frontiers, or drive back to where the bridge started |
| "take a left", "rotate 360", "go back a bit" | a fixed move, through the collision monitor |
| "stop", "cancel", "okay, stop" | target cleared, mission cancelled |
| anything else | logged on `/voice/transcript`, not sent |

**Voice stop cancels the mission; it is not an emergency stop.** The e-stop
stays on the gamepad.

## Files

| File | What | ROS? |
|---|---|---|
| `voice_bridge/voice_bridge_node.py` | Button edges, publishing, one worker thread for transcription | yes |
| `voice_bridge/audio.py` | Recorder around any PCM-to-stdout capture command | no |
| `voice_bridge/stt_client.py` | HTTP client for voice_server | no |
| `config/voice_bridge.yaml` | Every parameter, commented, with units | |
| `launch/voice_bridge.launch.py` | The node with its config | |

## Interfaces

| Topic | Type | Direction |
|---|---|---|
| `/joy` | `sensor_msgs/Joy` | in; `talk_button` held = recording |
| `/cosmos/goal_text` | `std_msgs/String` | out; the transcript, when it is a command |
| `/voice/transcript` | `std_msgs/String` | out; every transcript, commands or not |

Presses shorter than `min_seconds` (0.3 s) are dropped as accidental, and
recording is cut at `max_seconds` (15 s). A command spoken while the last is
still transcribing waits its turn; only the newest waiting one is kept.

## Build and test

```bash
colcon build --packages-up-to voice_bridge --symlink-install
cd src/cosmos_pkg/voice_bridge && python3 -m pytest -q test
```

The tests need no microphone, server or ROS context.

## Run

Needs a USB microphone; the Orin has no built-in input. Check it with
`arecord -l` and set `capture_command` in the config if it is not the ALSA
default. Start [`voice_server`](../voice_server/README.md#setup-and-run) first, then:

```bash
ros2 launch voice_bridge voice_bridge.launch.py
ros2 topic echo /voice/transcript
```

Without a microphone, the node accepts any command that writes 16 kHz mono
16-bit PCM, for example a recorded clip:

```bash
ros2 run voice_bridge voice_bridge_node --ros-args -p "capture_command:=['cat','clip.raw']"
```
