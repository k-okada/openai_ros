openai_ros
==========

ROS1/ROS2 wrapper for (OpenAI Python Library)[https://pypi.org/project/openai/].

Both ROS versions build an isolated Python environment for this package
rather than touching the ambient one -- ROS1 via `catkin_virtualenv`
(`requirements.txt`), ROS2 via [`uv`](https://docs.astral.sh/uv/)
(`pyproject.toml`/`uv.lock`, synced into `share/openai_ros/venv` at build
time; `uv` itself is fetched automatically, pinned, nothing to install by
hand). Both pin `openai==2.0.0` on python3.8/3.9 interpreters (e.g. a stock
Ubuntu 20.04) and `openai==3.60.0` on python3.10+ (e.g. ROS1 on Ubuntu 24.04,
or any current ROS2 distro) via a `python_version` marker -- openai's own
`Requires-Python` has crept up release over release, so one pin can't cover
both.

How to start program
--------------------

### ROS1

Start from the sample launch file:

```
$ export OPENAI_API_KEY="xxxxxxxxx"
$ roslaunch openai_ros openai.launch model:=gpt-4o-mini
```

or pass the key explicitly instead of relying on the environment variable:

```
$ roslaunch openai_ros openai.launch key:="xxxxxxxx" model:=gpt-4o-mini
```

or put the following within your own launch file:

```
  <group ns="openai">
    <node pkg="openai_ros" type="openai_node.py" name="openai" output="screen">
      <rosparam command="load" file="openai_credentials.json" />
    </node>
  </group>
```
The contents of `openai_credentials.json` look like:
```
key: xxxxxxxxx
max_tokens: 256
model: gpt-4o-mini
```

When you want to use Azure OpenAI, run:

```
$ roslaunch openai_ros openai.launch endpoint:="https://xxxxxxx.azure.com" key:="<api key>" model:="<deployed chat model instance name>"
```

When you use Azure OpenAI, first prepare a chat or completion model instance
deployment to start the node (e.g. `gpt-4o-mini`), and prepare other model
instances according to which functionalities you want to use (e.g.
embedding, audio generation and so on).

And when you want to use [llama-cpp-python][], run:

```
$ roslaunch openai_ros openai.launch endpoint:=http://localhost:8000/v1 key:=dummy model:="<model name you used for server>"
```

(see ["Local vision-language models"](#local-vision-language-models-via-llamacpp)
below for `local_llm:=true`, an alternative that runs llama.cpp for you
instead of requiring a separately-started server.)

### ROS2

The same source runs under ROS2 as-is (`scripts/impl.py` holds the ROS-agnostic
OpenAI-calling code; `scripts/ros1_node.py`/`scripts/ros2_node.py` are thin,
version-specific wiring that `scripts/openai_node.py` dispatches to based on
`$ROS_VERSION`). [`launch/openai.launch.xml`](launch/openai.launch.xml) is the
ROS2 port of `openai.launch` above (same args):

```
$ export OPENAI_API_KEY="xxxxxxxxx"
$ ros2 launch openai_ros openai.launch.xml model:=gpt-4o-mini
```

or start the node directly with `ros2 run` instead:

```
$ export OPENAI_API_KEY="xxxxxxxxx"
$ ros2 run openai_ros openai_node.py --ros-args -p key:="$OPENAI_API_KEY" -p model:=gpt-4o-mini
```

Put it in a namespace if you don't want its services sitting at the root:

```
$ ros2 run openai_ros openai_node.py --ros-args -r __ns:=/openai -p key:="$OPENAI_API_KEY" -p model:=gpt-4o-mini
```
(every service below is then under `/openai/...` instead of `/...`)

Azure and llama-cpp-python work the same way as ROS1 above, just pass
`-p endpoint:=... -p azure_api_version:=...` etc. as `-p` params instead of
launch args.

### Local vision-language models (via llama.cpp)

`launch/openai.launch`/`openai.launch.xml`'s `local_llm` option serves one of
a few small Qwen3-VL models locally with
[llama.cpp](https://github.com/ggml-org/llama.cpp)'s own OpenAI-compatible
server (`llama-server`) instead of talking to the real OpenAI API, then
starts `openai_node.py` pointed at it -- same `endpoint` mechanism as the
llama-cpp-python example above, no code changes needed:

```
$ roslaunch openai_ros openai.launch local_llm:=true model:=qwen3vl-4b
```
```
$ ros2 launch openai_ros openai.launch.xml local_llm:=true model:=qwen3vl-4b
```

(`key`/`endpoint`/`azure_api_version` are unused in this mode.) `llama-server`
itself is a prebuilt CUDA binary (~1.1GB, mostly cuBLAS) that
`serve_local_vlm.sh` fetches into `$ROS_HOME/openai_ros/llama_cpp` (`~/.ros`
by default -- not `~/.cache`, which is a dumping ground shared by every
other tool on a shared workstation) on first launch, same as the GGUF model
files below -- not installed by `CMakeLists.txt`/vendored into any `.deb`
built from this package, and not a Python dependency either (an earlier
attempt via `vllm` hit repeated dependency conflicts in this package's own
`--system-site-packages` venv on top of ~9GB of torch/CUDA wheels; llama.cpp
avoids that whole class of problem). Building the package (`catkin
build`/`colcon build --packages-select openai_ros`) only builds the rest of
the package; the first `roslaunch`/`ros2 launch` with `local_llm:=true` after
that is what actually downloads llama.cpp itself.

| `model` alias | GGUF repo | language model | approx. size (Q4_K_M + mmproj F16) |
|---|---|---|---|
| `qwen3vl-2b` | `Qwen/Qwen3-VL-2B-Instruct-GGUF` | `Qwen3VL-2B-Instruct-Q4_K_M.gguf` | ~1.9GB |
| `qwen3vl-4b` (default) | `Qwen/Qwen3-VL-4B-Instruct-GGUF` | `Qwen3VL-4B-Instruct-Q4_K_M.gguf` | ~3.3GB |
| `qwen3vl-8b` | `Qwen/Qwen3-VL-8B-Instruct-GGUF` | `Qwen3VL-8B-Instruct-Q4_K_M.gguf` | ~6.2GB |

(see [`serve_local_vlm.sh`](scripts/serve_local_vlm.sh) for the exact
alias-to-file mapping). Each GGUF file is downloaded by `serve_local_vlm.sh`
into `$ROS_HOME/openai_ros/gguf` on first launch and reused from there on
every later one -- no separate caching step needed. First launch of a new
model can take a few minutes (GGUF download); `startup_timeout` (default
900s) controls how long `launch_openai_node_when_ready.sh` waits on
llama-server's `/health` endpoint before giving up and starting
`openai_node.py` anyway.

This only covers `chat_completions` (including vision -- `image_url` content
parts work the same as against the real API) and `get_response` (routed
through the same chat endpoint). Qwen3-VL is an image-*understanding* model,
not an image-generation, text-to-speech, or embedding one, so
`generate_image`, `audio_speech`, and `get_embedding` will all error against
this endpoint.

### Parameters

These are the same names as both the `.launch` args above and the ROS2 `-p` params.

| name | default | meaning |
|---|---|---|
| `key` | `$OPENAI_API_KEY` (ROS1 `optenv` only; pass it explicitly under ROS2) | API key |
| `model` | `gpt-4o-mini` | chat/completion model id. Also used for the one-time startup probe below |
| `max_tokens` | `256` | `max_tokens` used by the legacy `get_response` service only -- `chat_completions` takes its own `max_tokens` per request |
| `endpoint` | `''` (talk to `api.openai.com`) | `base_url` override: an Azure endpoint, or any OpenAI-compatible server such as llama-cpp-python |
| `backend` | auto-detected from `endpoint`'s hostname | force `openai` or `azure` when that auto-detection would guess wrong |
| `azure_api_version` | `2024-07-01-preview` | only used when `backend` is `azure` |

At startup the node calls `client.models.list()` and refuses to start (no
services get registered) if `model` isn't in that list -- check the node's own
log for the full list of models your key/endpoint actually has access to. It
then probes `chat.completions.create` once to tell a modern "chat" backend
apart from a legacy text-completion-only one; that result decides whether
`chat_completions`/`audio_speech` exist at all (see below). Either way, the
available model list is also published once, latched, on `available_models`
(`openai_ros/msg/StringArray`).

OpenAI retires model ids over time (e.g. `gpt-3.5-turbo`, `dall-e-3` and
`gpt-image-1` are all gone as of 2026-11-30, replaced by `gpt-4o-mini`/
`gpt-image-1-mini` and newer) -- if the node refuses to start, or
`generate_image`/`chat_completions` comes back empty/`finish_reason: "error"`,
check `available_models` or the node's startup log first, don't assume it's a
code bug.

How to use service
-------------------

Every service below has a full, runnable example -- both ROS1 and ROS2, every
field, correct error handling -- in [`samples/test.py`](samples/test.py). Run
it with `python3 samples/test.py` under ROS1, or `ROS_VERSION=2 python3
samples/test.py` under ROS2, against a node you already started above. The
snippets here are trimmed down for readability.

### `get_response` (`openai_ros/srv/Completion`)

Always registered. The simplest service: wraps a single `prompt` string,
routed to whichever of the legacy completions API or the chat API the startup
probe detected.

- request: `prompt` (string), `temperature` (float32)
- response: `finish_reason`, `text`, `model`, `completion_tokens`, `prompt_tokens`, `total_tokens`

cmdline:
```
$ rosservice call /get_response '{prompt: "Write a poem about OpenAI", temperature: 0.7}'
```
```
$ ros2 service call /get_response openai_ros/srv/Completion "{prompt: 'Write a poem about OpenAI', temperature: 0.7}"
```

python (ROS1):
```python
import rospy
from openai_ros.srv import Completion
rospy.wait_for_service('/get_response')
call = rospy.ServiceProxy('/get_response', Completion)
res = call(prompt='Write a poem about OpenAI', temperature=0.7)
print(res.text)
```

### `chat_completions` (`openai_ros/srv/ChatCompletions`)

Only registered when the startup probe detected a "chat" endpoint (true for
essentially every current model). Takes a full OpenAI `messages` array as a
JSON string, so this is the one to use for system prompts, multi-turn history,
and [vision](https://platform.openai.com/docs/guides/vision/quick-start) (an
`image_url` content part -- either a real URL or a
`data:image/...;base64,...` one).

- request: `model`, `messages` (JSON string, e.g. `'[{"role": "user", "content": "hi"}]'`), `max_tokens` (int32, `0` = unset), `frequency_penalty` (float32), `temperature` (float32)
- response: `finish_reason`, `content`, `model`, `completion_tokens`, `prompt_tokens`, `total_tokens`

On an API error, this returns `finish_reason: "error"` (content empty,
token counts `-1`) instead of raising -- it never leaves the caller's service
call hanging.

cmdline:
```
$ rosservice call /chat_completions '{model: "gpt-4o-mini", messages: "[{\"role\": \"user\", \"content\": \"Say this is a test\"}]", temperature: 0.7, max_tokens: 0, frequency_penalty: 0.0}'
```
```
$ ros2 service call /chat_completions openai_ros/srv/ChatCompletions "{model: 'gpt-4o-mini', messages: '[{\"role\": \"user\", \"content\": \"Say this is a test\"}]', temperature: 0.7}"
```

python (ROS2):
```python
import rclpy
from openai_ros.srv import ChatCompletions
rclpy.init()
node = rclpy.create_node('openai_client')
client = node.create_client(ChatCompletions, '/chat_completions')
client.wait_for_service()
future = client.call_async(ChatCompletions.Request(
    model='gpt-4o-mini',
    messages='[{"role": "user", "content": "Say this is a test"}]',
    temperature=0.7))
rclpy.spin_until_future_complete(node, future)
print(future.result().content)
```

### `audio_speech` (`openai_ros/srv/AudioSpeech`)

Only registered alongside `chat_completions` (same detection). Text-to-speech.

- request: `model` (e.g. `tts-1`), `voice` (e.g. `alloy`), `input`, `response_format` (optional, e.g. `mp3`)
- response: `content` -- **base64-encoded** audio bytes. Unlike `generate_image`
  below, this one is *not* pre-decoded: `base64.b64decode()` it yourself before
  writing to a file.

cmdline:
```
$ rosservice call /audio_speech '{model: "tts-1", voice: "alloy", input: "Hello there", response_format: ""}'
```
```
$ ros2 service call /audio_speech openai_ros/srv/AudioSpeech "{model: 'tts-1', voice: 'alloy', input: 'Hello there', response_format: ''}"
```

python:
```python
import base64
res = call(model='tts-1', voice='alloy', input='Hello there', response_format='')
with open('out.mp3', 'wb') as f:
    f.write(base64.b64decode(res.content))
```

### `get_embedding` (`openai_ros/srv/Embedding`)

Always registered.

- request: `input`, `model` (e.g. `text-embedding-ada-002`)
- response: `embedding` (float64[]), `model`, `prompt_tokens`, `total_tokens`

cmdline:
```
$ rosservice call /get_embedding '{input: "Write a poem about OpenAI", model: "text-embedding-ada-002"}'
```
```
$ ros2 service call /get_embedding openai_ros/srv/Embedding "{input: 'Write a poem about OpenAI', model: 'text-embedding-ada-002'}"
```

### `generate_image` (`openai_ros/srv/GenerateImage`)

Always registered. Generates an image, or *edits* one when `reference_image`
is supplied (edits need a model that supports it, e.g. `gpt-image-1-mini`).

- request: `model` (e.g. `gpt-image-1-mini`), `prompt`, `size`/`quality`/`background` (all optional, `''` = model default), `reference_image` (`uint8[]`, optional raw image bytes to edit instead of generating from scratch), `reference_image_format` (e.g. `png`, only used together with `reference_image`)
- response: `content` -- raw image bytes, **already base64-decoded**. Write it
  straight to a `.png` file; don't `base64.b64decode()` it again.

On an API error this returns an empty `content` -- check for that rather than
assuming a response means a file came back, and check the node's own log for
the actual error (e.g. an invalid/retired model name).

cmdline:
```
$ rosservice call /generate_image '{model: "gpt-image-1-mini", prompt: "a cute robot dog, isometric illustration", size: "", quality: "", background: "", reference_image: [], reference_image_format: ""}'
```
```
$ ros2 service call /generate_image openai_ros/srv/GenerateImage "{model: 'gpt-image-1-mini', prompt: 'a cute robot dog, isometric illustration', size: '', quality: '', background: '', reference_image: [], reference_image_format: ''}"
```

python:
```python
res = call(model='gpt-image-1-mini', prompt='a cute robot dog, isometric illustration',
           size='', quality='', background='', reference_image=[], reference_image_format='')
if res.content:
    with open('out.png', 'wb') as f:
        f.write(bytes(res.content))
else:
    print("generation failed, check the openai_node log")
```

[llama-cpp-python]: https://github.com/abetlen/llama-cpp-python

### Spoken conversation (Realtime API, `realtime_node.py`)

`realtime_node.py` talks with the [OpenAI Realtime API](https://developers.openai.com/api/docs/guides/realtime-websocket)
over a WebSocket: the audio of the microphone goes to the model as it comes, and the answer comes back as streaming
audio and text, without waiting for the whole answer. The turns are detected by the API (server VAD), and when the
user starts to speak during an answer (barge-in), the answer stops.

```
# ROS1
export OPENAI_API_KEY="xxxxxxxxx"
roslaunch openai_ros realtime.launch language:=ja instructions:="日本語で短く答えてください。"
# ROS2
ros2 launch openai_ros realtime.launch.xml language:=ja instructions:="日本語で短く答えてください。"
```

The launch files run `audio_capture` (the microphone, `launch_audio_capture`, `capture_device`) and `audio_play` (the
speaker, `launch_audio_play`, `play_device`) of [audio_common](https://github.com/ros-drivers/audio_common) with the
node, on `audio_capture_topic` (`/audio_capture/audio`) and `audio_play_topic` (`/audio_play/audio`); give
`launch_audio_capture:=false audio_capture_topic:=/your/audio` to use another source of audio (or
`launch_audio_play:=false audio_play_topic:=...` another player).

At the start they print the audio devices of the computer (`list_audio_devices:=false` not to), the default with `*`
and the one given with `<-`, also the virtual ones of PipeWire / PulseAudio (e.g. of `module-echo-cancel`), e.g.

```
audio devices (* the default, <- the one given):
  ALSA capture (capture_device:=plughw:CARD,DEV, or empty for the default through PipeWire/PulseAudio):
      plughw:1,0  Generic: ALC1220 Analog, nothing plugged
      plughw:3,0  ArrayUAC10: USB Audio
  PulseAudio sources (capture_device:=pulse or empty, pactl set-default-source NAME):
      alsa_input.usb-SEEED_ReSpeaker_4_Mic_Array__UAC1.0_-00.analog-surround-21  ReSpeaker 4 Mic Array (UAC1.0) Analog Surround 2.1 (plughw:3,0)
    * ec_source                                                                  Echo-Cancel Source (virtual)  <- capture_device
  ALSA playback (play_device:=plughw:CARD,DEV, or empty for the default through PipeWire/PulseAudio):
      plughw:0,3  NVidia: HDMI 0
      plughw:3,0  ArrayUAC10: USB Audio  <- play_device
  PulseAudio sinks (play_device:=pulse or empty, pactl set-default-sink NAME):
    * alsa_output.usb-SEEED_ReSpeaker_4_Mic_Array__UAC1.0_-00.analog-stereo  ReSpeaker 4 Mic Array (UAC1.0) Analog Stereo (plughw:3,0)
  plughw:CARD,DEV converts the rate and the format (hw:CARD,DEV does not); CARD may be the id (e.g. plughw:ArrayUAC10,0), which stays the same when the cards are numbered otherwise
WARNING: play_device:="plughw:3,0": plughw:3,0 is used by pipewire (pid 2456), and cannot be opened; go through it instead: play_device:="" (or pulse) with its default sink set to this card (pactl set-default-sink ..., see the list above)
```

- They also warn when two PulseAudio sources or sinks have the same name (e.g. `module-echo-cancel` loaded twice: a
  client may get either), and when a virtual source gives only zeros (e.g. its master was gone when the device was
  plugged again): unload the module and load it once again.
- Give `capture_device` / `play_device` as `plughw:CARD,DEV` of the list (`arecord -l`, `aplay -l`), CARD by its number or its
  id (`plughw:ArrayUAC10,0` of a ReSpeaker, the same after it is plugged again): `hw:CARD,DEV` fails
  unless the hardware takes the format as it is (the answer is 24 kHz S16LE mono), `plughw` converts it.
- Empty is the default ALSA device. `audio_capture` and `audio_play` of ROS1 use ALSA (`alsasrc`), so on a computer
  with PulseAudio only, e.g. WSL (WSLg), install `libasound2-plugins` and point the default device at it
  (`printf 'pcm.!default pulse\nctl.!default pulse\n' > ~/.asoundrc`), or give `capture_device:=pulse play_device:=pulse`.

| Topic | Type | |
|---|---|---|
| `~input_audio` (subscribed, `audio_capture_topic` in the launch files) | `audio_common_msgs/AudioData` | the microphone, wave S16LE of `input_sample_rate` (16000) and `input_channels` (1); resampled to the 24 kHz mono of the API |
| `~input_text` (subscribed) | `std_msgs/String` | a turn of text, answered as a spoken turn |
| `~output_audio` (`audio_play_topic` in the launch files) | `audio_common_msgs/AudioData` | the answer, 24 kHz S16LE mono (`~output_audio_info`), published at the pace of real time |
| `~output_audio_info` (latched) | `audio_common_msgs/AudioInfo` | the format of `~output_audio` |
| `~input_transcript`, `~input_transcript_delta` | `std_msgs/String` | the transcription of the user, final and streaming |
| `~output_text`, `~output_text_delta` | `std_msgs/String` | the transcript (or text) of the answer, final and streaming |
| `~speaking` (latched) | `std_msgs/Bool` | true while the answer is played, e.g. for the self cancellation of other speech recognizers |
| `~interrupt` | `std_msgs/Empty` | the answer was interrupted by the user (barge-in) |
| `~cancel` (subscribed) | `std_msgs/Empty` | stop the current answer as a barge-in does (e.g. when another recognizer hears the user) |
| `speech_recognition_topic` (subscribed, if given) | `speech_recognition_msgs/SpeechRecognitionCandidates` | the text of a speech recognizer, as a text turn (see below) |
| `speech_recognition_topic` + `/interim` (subscribed, if given) | `std_msgs/String` | its interim results: the first one while the answer is played stops it (`barge_in`), once per answer |

| Parameter | Default | |
|---|---|---|
| `key` | `$OPENAI_API_KEY` | |
| `model` | `gpt-realtime-2.1` | e.g. `gpt-realtime-2.1-mini` for less cost |
| `url` | `wss://api.openai.com/v1/realtime` | |
| `voice` | `marin` | can't change after the first answer of a session |
| `instructions` | | the system instructions (they replace the default one of `language`, so say the language there too) |
| `language` | | ISO-639-1 language of the user (e.g. `ja`) for the transcription, or empty to detect it; with no `instructions`, the model is also asked to answer in it |
| `output_modality` | `audio` | `audio` (speech and its transcript) or `text` (text only) |
| `transcription_model` | `gpt-4o-mini-transcribe` | the transcription of the user (`~input_transcript`), or empty for none |
| `turn_detection` | `server_vad` | `server_vad` or `semantic_vad` |
| `input_sample_rate`, `input_channels` | `16000`, `1` | the format of `~input_audio` (S16LE) |
| `playback_lead` | `0.2` | seconds of the answer published ahead of its playback |
| `silence_warning` | `10.0` | warn when the input audio is silent (e.g. no microphone, or the monitor of a speaker) or does not come (e.g. audio_capture died, its device stalled) this long, seconds; 0.0 not to |
| `vad_threshold` | `0.5` | how loud a turn must be for the server VAD (0..1); 0.7-0.8 not to take the echo of the answer or the people around for a turn |
| `noise_reduction` | `far_field` | noise reduction of the input audio: `far_field` (a robot, a laptop), `near_field` (a headset), or empty |
| `ignore_blank` | `false` | answer and barge in only on a turn whose transcript is not blank, not on noise or the echo of the answer (it waits for the transcript: about 0.3-1 s later) |
| `barge_in` | `true` | the user speaking during the answer stops it; `false`: the microphone is sent as silence while the answer is played (and `echo_tail` after it), so the echo is never heard, but nor the user during the answer (with `speech_recognition_topic`, its interim results do not stop it) |
| `echo_tail` | `0.5` | seconds after the answer during which `barge_in` false still silences the microphone (the echo of the room, and what `audio_play` has not played yet) |
| `speech_recognition_topic` | | the text of a speech recognizer (e.g. `/speech_to_text` of ros_speech_recognition, or of the speech recognition of aibo-sdk) as text turns, instead of the audio input (`use_audio_input:=false` of the launch files) |
| `expect_audio_input` | `true` | `false` when the user is heard by `speech_recognition_topic`: `~input_audio` is not watched then |
| `log_level` | `info` | `debug` logs the transcript of the user and the answer (`realtime: input_transcript: ...`, `realtime: output_text: ...`) by `rospy.logdebug` / `get_logger().debug` |

The answer comes from the API faster than real time, while `audio_play` plays what it is given and can't drop what
it has queued. So `~output_audio` is published at the pace of real time, only `playback_lead` seconds ahead of the
playback; on a barge-in the rest of the answer is dropped (the playback stops within `playback_lead`) and the
conversation is truncated to what was played (`conversation.item.truncate`), so that the model knows where it was
interrupted. Measured with a spoken Japanese question (both ROS1 and ROS2, `gpt-realtime-2.1`): the first audio of
the answer about 1.0–1.1 s after the end of the question (including the 0.5 s of silence of the server VAD), and the
playback stopped about 0.25 s after the start of a barge-in.

The node warns when nobody subscribes to `~output_audio` or (with the audio input) nobody publishes `~input_audio`
(e.g. `audio_play` or `audio_capture` not running, or on another topic), and when the input audio is silent or does
not come (`silence_warning`). When the WebSocket is closed by the API (e.g. its 60 minutes limit of a session), the
node connects again, to a new session without the conversation so far.

The DEBUG logs can also be turned on while the node runs: `rosservice call /realtime/set_logger_level rosout debug`
(ROS1, or `rqt_logger_level`), `ros2 service call /realtime/set_logger_levels ...` or launch with
`log_level:=debug` (ROS2).

The test (`test/test_realtime.test` of ROS1, `test/test_realtime_launch_test.py` of ROS2) runs the node against a mock
of the API (`test/mock_realtime_server.py`), without network or key.

#### With ReSpeaker

The [ReSpeaker Mic Array v2.0](https://wiki.seeedstudio.com/ReSpeaker_Mic_Array_v2.0/) cancels the echo of what it
plays from its own speaker jack: `realtime_speech_respeaker.launch(.xml)` takes its echo-cancelled audio
(`/respeaker/audio`, the channel 0 of its 6 channels firmware, by `respeaker_node.py` of
[respeaker_ros](https://github.com/jsk-ros-pkg/jsk_3rdparty/tree/master/respeaker_ros), not a dependency of
openai_ros) instead of `audio_capture`, and plays the answer from the ReSpeaker, so that the robot does not take its
own voice for the user, and the barge-in still works.

```
# respeaker_node.py opens the ReSpeaker itself: PipeWire / PulseAudio keeps only its output
pactl set-card-profile alsa_card.usb-SEEED_ReSpeaker_4_Mic_Array__UAC1.0_-00 output:analog-stereo
pactl set-default-sink alsa_output.usb-SEEED_ReSpeaker_4_Mic_Array__UAC1.0_-00.analog-stereo
# ROS1
roslaunch openai_ros realtime_speech_respeaker.launch log_level:=debug
# ROS2
ros2 launch openai_ros realtime_speech_respeaker.launch.xml log_level:=debug
```

Its arguments: `key`, `model`, `voice`, `instructions`, `language` (`ja`), `play_device` (empty: the default of
PipeWire / PulseAudio, the ReSpeaker as above), `barge_in`, `echo_tail`, `vad_threshold`, `ignore_blank`,
`log_level` as `realtime.launch`, and of the echo cancellation of the ReSpeaker, written to it at start
([jsk_3rdparty#607](https://github.com/jsk-ros-pkg/jsk_3rdparty/pull/607)): `agc` (`AGCONOFF`, `true`; `false` not to
amplify the residual echo), `echo_suppression` (`ECHOONOFF`, `true`), `gamma_e`, `gamma_etail` (`GAMMA_E`,
`GAMMA_ETAIL`, `1.0`, 0.0..3.0, the over-subtraction of the echo), `gamma_enl` (`GAMMA_ENL`, `1.0`, of the non-linear
echo). The others (`AECFREEZEONOFF`, ...) are parameters of `respeaker_node.py` (dynamic_reconfigure,
`/respeaker/respeaker_node`).

#### With ros_speech_recognition (pattern B)

The user can also be heard by [ros_speech_recognition](https://github.com/jsk-ros-pkg/jsk_3rdparty/tree/master/ros_speech_recognition)
(e.g. Google Cloud Speech-to-Text streaming), while the Realtime API only answers: `realtime_node.py` takes the
recognized text as a text turn (`speech_recognition_topic`, `use_audio_input:=false` of `realtime.launch`), its own
audio input unused, and the answer is spoken as above.

```
microphone -> ros_speech_recognition -> /speech_to_text (SpeechRecognitionCandidates)
  -> realtime_node.py (Realtime API) -> /audio_play/audio -> audio_play -> speaker
ros_speech_recognition -> /speech_to_text/interim (while the answer is played) -> realtime_node.py (the answer stops)
```

```
# ROS1
export OPENAI_API_KEY="xxxxxxxxx"
roslaunch openai_ros speech_realtime.launch google_cloud_credentials_json:=/path/to/credentials.json
# ROS2
ros2 launch openai_ros speech_realtime.launch.xml google_cloud_credentials_json:=/path/to/credentials.json
```

ros_speech_recognition is not a dependency of openai_ros (install it, or build jsk_3rdparty, to use these launch
files). Their arguments: `engine` (`GoogleCloudStream`), `recognition_language` (`ja-JP`, of ros_speech_recognition),
`google_cloud_credentials_json`, `launch_audio_capture`, `audio_topic`, `capture_device`, `barge_in` (`true`),
`self_cancellation` (`false`), and `key`, `model`, `url`, `voice`, `instructions`, `language` (`ja`, of the
Realtime API), `launch_audio_play`, `play_device`, `log_level` as `realtime.launch`.

`barge_in`: the first interim text (`/speech_to_text/interim`, `~voice_interim_topic` of ros_speech_recognition,
`GoogleCloudStream` only) while the answer is played stops it, once per answer.

- Latency: `GoogleCloudStream` gives the result when the words have not changed for `~google_cloud_endpoint_stable_s`
  (1.0 s by default, a parameter of ros_speech_recognition) after the user stops, and then the first audio of the
  answer comes about 0.5–0.8 s after the text turn; so a little slower than the server VAD of the Realtime API alone,
  for a recognizer of your choice (and its texts) instead.
- `GoogleCloudStream` needs [jsk_3rdparty#606](https://github.com/jsk-ros-pkg/jsk_3rdparty/pull/606): without it, a
  result also repeats the phrases recognized earlier in the stream, and the model is asked them again.
- Self cancellation vs. barge-in: the recognizer hears the speaker too, and would take the answer for the user.
  `self_cancellation:=true` stops the recognition while the answer is played (`~tts_topic_names` of
  `/audio_play/audio`, which needs [jsk_3rdparty#586](https://github.com/jsk-ros-pkg/jsk_3rdparty/pull/586), and
  is set by the ROS1 launch file only), but then the user can't stop the answer by speaking (no barge-in). The default,
  `barge_in:=true self_cancellation:=false`, needs audio without the answer in it: an echo-cancelled `audio_topic`,
  e.g. `/aec/output` of an acoustic echo canceller, a microphone array with AEC (e.g. ReSpeaker), or a source of
  PulseAudio's `module-echo-cancel` (`pactl load-module module-echo-cancel` and capture from it), or a headset.

The test (`test/test_speech_realtime.test` of ROS1, `test/test_speech_realtime_launch_test.py` of ROS2) runs
`realtime_node.py` with `speech_recognition_topic` against the mock, publishing the results of a recognizer as
ros_speech_recognition does.
