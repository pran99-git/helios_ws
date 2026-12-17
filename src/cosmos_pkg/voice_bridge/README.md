# voice_bridge

Push-to-talk voice commands for [`cosmos_bridge`](../cosmos_bridge/README.md).
Hold the gamepad's talk button, say "go to the red crate", release. The words
go to cosmos_bridge exactly as if they had been typed.

## Architecture

```
  /joy (button 0 held) ──► Recorder: arecord -> raw PCM
                                   │ released
                                   v
                        stt_client ──HTTP──► voice_server (Whisper)
                                   │ "Rover, go to the red crate."
                                   v
                        cosmos_bridge.commands
                        ┌──────────┴──────────┐
             goto, explore, home, stop      ignore
                        │                     │
               /cosmos/goal_text           log only
                  (the words)

  every transcript ──► /voice/transcript
```

Upstream: the gamepad (`joy_node` from terminal 1), a microphone, and
[`voice_server`](../voice_server/README.md). Downstream: `cosmos_bridge`, which
grounds the target and sends the goal to `rl_supervisor`.

## Commands

Parsing lives in `cosmos_bridge/commands.py`, which reads
typed goals the same way. Going is matched strictly and stopping generously: a missed stop costs a
repeat, a wrong goal sends the rover somewhere nobody asked for.

| Kind | Starts with (after an optional "rover", "hey rover" or "please") | Example |
|---|---|---|
| goto | go to, go find, drive to, head to, navigate to, take me to, find, look for, search for | "find the blue bin please" -> `the blue bin` |
| explore | explore | "explore the room" |
| home | go, come, head, drive or return + home or start; the whole sentence | "go back to start" |
| stop | stop, halt, hold, wait, pause, cancel, abort, stand down, never mind, freeze, don't move; or just "top" | "cancel that" |
| ignore | anything else | "what time is it" |

"top" and "hold" are there because Whisper hears a lone "stop" and "halt" that
way. **Voice stop cancels the mission; it is not an emergency stop.** The
e-stop stays on the gamepad.

## Files

| File | What | ROS? |
|---|---|---|
| `voice_bridge/voice_bridge_node.py` | Button edges, publishing, a worker thread per utterance | yes |
| `voice_bridge/audio.py` | Recorder around any PCM-to-stdout capture command | no |
| `voice_bridge/stt_client.py` | HTTP client for voice_server | no |
| `config/voice_bridge.yaml` | Every parameter, commented, with units | |
| `launch/voice_bridge.launch.py` | The node with its config | |

## Interfaces

| Topic | Type | Direction |
|---|---|---|
| `/joy` | `sensor_msgs/Joy` | in; `talk_button` held = recording |
| `/cosmos/goal_text` | `std_msgs/String` | out; the command as heard |
| `/voice/transcript` | `std_msgs/String` | out; every transcript, commands or not |

Presses shorter than 0.3 s are dropped as accidental, and recording is cut at
15 s. A command spoken while the last is still transcribing waits its turn;
only the newest waiting one is kept.

## Build and test

```bash
colcon build --packages-up-to voice_bridge --symlink-install
cd src/cosmos_pkg/voice_bridge && python3 -m pytest -q test
```

The tests need no microphone, server or ROS context.

## Run

Needs a USB microphone; the Orin has no built-in input. Check it with
`arecord -l` and set `capture_command` in the config if it is not the ALSA
default. Start `voice_server` first, then:

```bash
ros2 launch voice_bridge voice_bridge.launch.py
ros2 topic echo /voice/transcript
```

Without a microphone, the node accepts any command that writes 16 kHz mono
PCM, for example a recorded clip:

```bash
ros2 run voice_bridge voice_bridge_node --ros-args -p "capture_command:=['cat','clip.raw']"
```
