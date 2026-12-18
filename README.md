openai_ros
==========

ROS1/ROS2 wrapper for the [OpenAI Python Library](https://pypi.org/project/openai/)
and OpenAI-compatible servers, including Azure OpenAI and local llama.cpp.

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

### OpenAI, Azure OpenAI and local servers

The chat node (`openai.launch`) and the realtime node (`realtime.launch`,
[below](#spoken-conversation-realtime-api-realtime_nodepy)) take the same `key`, `backend` and `model`;
only where to connect is named differently: `endpoint` (an HTTP base URL) for chat, `url` (the WebSocket URL)
for realtime.

| | chat (`openai.launch`) | realtime (`realtime.launch`) |
|---|---|---|
| OpenAI | `model:=gpt-4o-mini` | `model:=gpt-realtime-2.1` |
| Azure OpenAI | `endpoint:=https://<resource>.openai.azure.com` `model:=<deployment>` | `url:=wss://<resource>.openai.azure.com/openai/v1/realtime` `model:=<deployment>` |
| local llama.cpp | `backend:=llama endpoint:=http://localhost:8000/v1 model:=<server model>`, or `local_llm:=true` | `backend:=llama url:=ws://localhost:8080/v1/realtime model:=<server model>`, turns delimited by `~record` |

- `key`: if empty, OpenAI and Azure use `$OPENAI_API_KEY` (export the Azure key there for Azure); `llama` sends
  no key unless `key` is given.
- `backend`: `auto` (default) selects `azure` when the host ends with `.azure.com`, `openai` otherwise. Set
  `backend:=azure` for an Azure custom domain, still with its `endpoint`/`url`: `backend` never changes where to
  connect, and `backend:=azure` without an Azure `endpoint`/`url` is an error.
- `model`: on Azure, the name of your deployment, not the model id.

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
$ roslaunch openai_ros openai.launch backend:=llama endpoint:=http://localhost:8000/v1 model:="<model name you used for server>"
```

For a local server that requires authentication, also set `key`. With
`backend:=llama`, an empty key does not fall back to `OPENAI_API_KEY`.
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
| `key` | empty | API key; `openai` and `azure` fall back to `$OPENAI_API_KEY` if empty; `llama` uses a placeholder if empty |
| `model` | `gpt-4o-mini` | chat/completion model id. Also used for the one-time startup probe below |
| `max_tokens` | `256` | `max_tokens` used by the legacy `get_response` service only -- `chat_completions` takes its own `max_tokens` per request |
| `endpoint` | `''` (talk to `api.openai.com`) | `base_url` override: an Azure endpoint, or any OpenAI-compatible server such as llama-cpp-python |
| `backend` | `auto` | `auto` selects `azure` for `.azure.com` hostnames and `openai` otherwise; set `openai`, `azure`, or `llama` explicitly (e.g. for custom Azure domains or local servers). `backend` never changes `endpoint`: `azure` needs the Azure endpoint, `llama` the local server |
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
or a supported compatible server over a WebSocket: the answer comes back as streaming audio and text.
With OpenAI and Azure, turns are detected by the API (server VAD), and when the user starts speaking during an
answer (barge-in), the answer stops. Local llama.cpp uses manually delimited turns as described below.
`realtime.launch` (ROS1) / `realtime.launch.xml`
(ROS2) run it with the microphone and the speaker:

```
export OPENAI_API_KEY="xxxxxxxxx"
# ROS1
roslaunch openai_ros realtime.launch language:=ja
# ROS2
ros2 launch openai_ros realtime.launch.xml language:=ja
```

#### Azure and local Realtime servers

For Azure, create a Realtime deployment and use its deployment name as `model`:

```
roslaunch openai_ros realtime.launch \
  url:="wss://<resource>.openai.azure.com/openai/v1/realtime" \
  key:="<azure-api-key>" model:="<deployment>"
```

`backend:=auto` selects Azure from the hostname and sends the key in `api-key`.
For an Azure custom domain use `backend:=azure` explicitly, still with its `url`
(`backend:=azure` alone does not change `url`, and is an error with the default OpenAI URL). `backend:=openai`
uses `Authorization: Bearer`. Azure/OpenAI fall back to `OPENAI_API_KEY` if
`key` is empty; provide the appropriate provider's key.

For local conversation, **start a llama-server separately** with a Realtime
conversation-capable audio model (e.g. LFM3-Audio or LFM3-Omni) and its
required projector. See the [llama.cpp Realtime documentation](https://github.com/ggml-org/llama.cpp/blob/b13004/tools/server/README.md#websocket-v1realtime-realtime-transcription).
The `local_llm:=true` Chat launcher starts Qwen3-VL, not a Realtime audio server.
Point the Realtime node at the separately started server:

```
# ROS1
roslaunch openai_ros realtime.launch backend:=llama \
  url:=ws://localhost:8080/v1/realtime model:="<server-model-name>"
# ROS2
ros2 launch openai_ros realtime.launch.xml backend:=llama \
  url:=ws://localhost:8080/v1/realtime model:="<server-model-name>"
```

`backend:=llama` does not use `OPENAI_API_KEY`; set `key` explicitly if the
server requires a Bearer key. Audio is sent only while `~record` is true.
Start recording before speaking and stop it afterwards:

```
# ROS1
rostopic pub -1 /realtime/record std_msgs/Bool "data: true"
rostopic pub -1 /realtime/record std_msgs/Bool "data: false"
# ROS2
ros2 topic pub --once /realtime/record std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /realtime/record std_msgs/msg/Bool "{data: false}"
```

Wait for the answer to finish before starting the next recording. There is no
local VAD or automatic barge-in, and llama.cpp does not support truncating the
conversation to the audio already played. `~cancel` stops the current answer,
but its context may differ from what the listener heard. `turn_detection`,
`transcription_model`, `noise_reduction`, `ignore_blank`, and `voice` do not
configure the llama backend; conversation-mode input transcripts may not be
available. Output audio is resampled to 24 kHz. Full-duplex and transcription-only
models use different protocols and are not supported by this manual-turn mode.
External speech-recognition text input and `~input_text` remain available.

#### How the user is heard

```
microphone:=audio_capture (default) --+
microphone:=respeaker                 +--> audio_capture_topic --> realtime_node.py --> audio_play_topic --> audio_play
microphone:=none (another source)   --+         |                       ^
                                                +--> ros_speech_recognition (speech_recognition:=ros_speech_recognition)
                                                       --> /speech_to_text (its text) --+
```

| Arguments | The microphone | The user is heard by |
|---|---|---|
| (default) | `audio_capture` of [audio_common](https://github.com/ros-drivers/audio_common) (`capture_device`) | the Realtime API |
| `microphone:=respeaker` | a ReSpeaker Mic Array v2.0, its echo cancelled ([below](#the-echo-of-the-answer)) | the Realtime API |
| `microphone:=none audio_capture_topic:=/your/audio` | another source of `audio_common_msgs/AudioData` | the Realtime API |
| `speech_recognition:=ros_speech_recognition` (with any `microphone`) | as above | [ros_speech_recognition](https://github.com/jsk-ros-pkg/jsk_3rdparty/tree/master/ros_speech_recognition), its text to the Realtime API, which only answers ([below](#with-ros_speech_recognition)) |
| `speech_recognition:=topic` (`microphone:=none` if not needed) | as above | another recognizer on `speech_to_text_topic` (e.g. that of aibo-sdk) |

The answer is played by `audio_play` (`play_device`); `launch_audio_play:=false audio_play_topic:=...` for another
player. It is in the voice of the Realtime API, or, with `speech_synthesis:=voicevox`, read aloud by VOICEVOX
([below](#with-voicevox)). respeaker_ros and ros_speech_recognition (jsk_3rdparty) are not dependencies of
openai_ros: install them, or build jsk_3rdparty, to use `microphone:=respeaker` or
`speech_recognition:=ros_speech_recognition`.

#### Launch arguments

| Argument | Default | |
|---|---|---|
| `backend`, `key`, `model`, `url`, `voice`, `instructions`, `language`, `output_modality`, `transcription_model`, `turn_detection`, `playback_lead`, `silence_warning`, `vad_threshold`, `noise_reduction`, `ignore_blank`, `barge_in`, `echo_tail`, `log_level` | | the [parameters of `realtime_node.py`](#realtime_nodepy) |
| `microphone` | `audio_capture` | `audio_capture`, `respeaker` or `none` |
| `audio_capture_topic` | `/audio_capture/audio` | the audio of the microphone (wave S16LE) |
| `capture_device` | | the microphone of `audio_capture`, e.g. `plughw:1,0` ([audio devices](#audio-devices)) |
| `sample_rate`, `channels` | `16000`, `1` | of the microphone |
| `agc`, `echo_suppression`, `gamma_e`, `gamma_etail`, `gamma_enl` | `true`, `true`, `1.0`, `1.0`, `1.0` | the echo cancellation of the ReSpeaker ([below](#the-echo-of-the-answer)) |
| `speech_recognition` | `realtime` | who hears the user: `realtime` (the Realtime API), `ros_speech_recognition`, or `topic` (another recognizer on `speech_to_text_topic`); `true` and `false` are taken as `ros_speech_recognition` and `realtime` |
| `engine`, `recognition_language`, `google_cloud_credentials_json`, `self_cancellation` | `GoogleCloudStream`, `ja-JP`, , `false` | of ros_speech_recognition |
| `speech_to_text_topic` | `/speech_to_text` | the text of the recognizer (`speech_recognition_msgs/SpeechRecognitionCandidates`), and its `/interim` for the barge-in |
| `speech_synthesis` | `realtime` | `realtime`: the answer in the voice of the Realtime API; `voicevox`: its text read aloud by VOICEVOX ([below](#with-voicevox)) |
| `voicevox_default_speaker`, `voicevox_use_docker`, `voicevox_use_gpu`, `voicevox_remote_only`, `voicevox_host`, `voicevox_port` | | of VOICEVOX ([below](#with-voicevox)) |
| `launch_audio_play`, `audio_play_topic`, `play_device` | `true`, `/audio_play/audio`, | the speaker |
| `list_audio_devices` | `true` | print the audio devices at the start |

#### Audio devices

At the start, the launch files print the audio devices of the computer (`list_audio_devices:=false` not to): ALSA
and PipeWire / PulseAudio, the default with `*` and the one given with `<-`, also the virtual ones (e.g. of
`module-echo-cancel`), and warn about `capture_device` and `play_device`:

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

- Give `plughw:CARD,DEV` (`arecord -l`, `aplay -l`), CARD by its number or its id (`plughw:ArrayUAC10,0` stays the
  same when the device is plugged again): `hw:CARD,DEV` fails unless the hardware takes the format as it is (the
  answer is 24 kHz S16LE mono).
- Empty is the default, which goes through PipeWire / PulseAudio if it runs: a device it holds can't be opened by
  `plughw` (the warning above), so set its default instead (`pactl set-default-source` / `set-default-sink`).
- WSL (WSLg) has PulseAudio only, while `audio_capture` and `audio_play` of ROS1 use ALSA: install
  `libasound2-plugins` and point the default device at it (`printf 'pcm.!default pulse\nctl.!default pulse\n' >
  ~/.asoundrc`), or give `capture_device:=pulse play_device:=pulse`.
- The warnings also tell nothing plugged into the jacks of the device, the default source being the monitor of a
  speaker (not a microphone), two PulseAudio sources or sinks of the same name (e.g. `module-echo-cancel` loaded
  twice), and a virtual source giving only zeros (e.g. its master gone when the device was plugged again).

#### The echo of the answer

The microphone hears the answer from the speaker too, and the Realtime API would take it for the user: the answer
stops at once (`realtime: interrupted after 600 ms of the answer`) and a turn of its own words comes
(`input_transcript: お問い合わせ。`). From the best:

1. An echo-cancelled microphone. A ReSpeaker Mic Array v2.0 cancels the echo of what it plays from its own speaker
   jack: `microphone:=respeaker` takes its echo-cancelled audio (its channel 0, by `respeaker_node.py` of
   [respeaker_ros](https://github.com/jsk-ros-pkg/jsk_3rdparty/tree/master/respeaker_ros), which opens the device
   itself), and the answer is played from it:

   ```
   # PipeWire / PulseAudio keeps only the output of the ReSpeaker, which plays the answer
   pactl set-card-profile alsa_card.usb-SEEED_ReSpeaker_4_Mic_Array__UAC1.0_-00 output:analog-stereo
   pactl set-default-sink alsa_output.usb-SEEED_ReSpeaker_4_Mic_Array__UAC1.0_-00.analog-stereo
   roslaunch openai_ros realtime.launch microphone:=respeaker language:=ja agc:=false gamma_e:=2.0
   ```

   Its echo cancellation is tuned by `agc` (`AGCONOFF`; `false` not to amplify the residual echo),
   `echo_suppression` (`ECHOONOFF`), `gamma_e`, `gamma_etail` (`GAMMA_E`, `GAMMA_ETAIL`, 0.0..3.0) and `gamma_enl`
   (`GAMMA_ENL`, 0.0..5.0), the over-subtraction of the echo (and of the voice of the user with it), written to the
   ReSpeaker at start ([jsk_3rdparty#607](https://github.com/jsk-ros-pkg/jsk_3rdparty/pull/607); the others are
   parameters of `/respeaker/respeaker_node`). A lower volume of the speaker, farther from the microphones, helps most.
2. The echo cancellation of PipeWire / PulseAudio (WebRTC) for any microphone and speaker: the answer played to
   `ec_sink` is cancelled from `ec_source`. Load it once (again after the devices are plugged again), and leave
   `capture_device` and `play_device` empty:

   ```
   pactl unload-module module-echo-cancel 2>/dev/null
   pactl load-module module-echo-cancel aec_method=webrtc source_master=SOURCE sink_master=SINK \
     source_name=ec_source sink_name=ec_sink channels=1     # SOURCE, SINK of pactl list short sources / sinks
   pactl set-default-source ec_source; pactl set-default-sink ec_sink
   ```
3. Less sensitive turns: `vad_threshold:=0.7`-`0.8` (the echo is quieter than the user), `ignore_blank:=true` (a turn
   whose transcript is blank is not answered, nor stops the answer).
4. No barge-in: `barge_in:=false` sends the microphone as silence while the answer is played and `echo_tail` (0.5 s)
   after it; the echo is never heard, nor the user during the answer (`log_level:=debug`: `realtime: the microphone
   muted ...` / `... back`).

#### With ros_speech_recognition

`speech_recognition:=ros_speech_recognition` runs ros_speech_recognition (e.g. Google Cloud Speech-to-Text
streaming) on the microphone, and its text (`/speech_to_text`) is a text turn of `realtime_node.py`, whose own audio
input is unused:

```
roslaunch openai_ros realtime.launch speech_recognition:=ros_speech_recognition language:=ja google_cloud_credentials_json:=/path/to/credentials.json
```

- Barge-in: the first interim text (`/speech_to_text/interim`, `GoogleCloudStream` only) while the answer is played
  stops it, once per answer (`barge_in`).
- Latency: `GoogleCloudStream` gives the result when the words have not changed for `~google_cloud_endpoint_stable_s`
  (1.0 s, of ros_speech_recognition) after the user stops, and the first audio of the answer comes about 0.5–0.8 s
  after it; a little slower than the server VAD of the Realtime API alone, for a recognizer of your choice.
- `GoogleCloudStream` needs [jsk_3rdparty#606](https://github.com/jsk-ros-pkg/jsk_3rdparty/pull/606): without it, a
  result also repeats the phrases recognized earlier in the stream.
- The echo: the recognizer hears the answer too. An echo-cancelled microphone ([above](#the-echo-of-the-answer)), or
  `self_cancellation:=true`, which stops the recognition while the answer is played (`~tts_topic_names` of
  `audio_play_topic`, [jsk_3rdparty#586](https://github.com/jsk-ros-pkg/jsk_3rdparty/pull/586), ROS1 only), but
  then the user can't stop the answer by speaking.

#### With VOICEVOX

`speech_synthesis:=voicevox` reads the text answer aloud by
[VOICEVOX](https://github.com/jsk-ros-pkg/jsk_3rdparty/tree/master/3rdparty/voicevox) (jsk_3rdparty, not a dependency
of openai_ros), a sentence at a time, instead of the voice of the Realtime API. The barge-in stops it as well.

```
roslaunch openai_ros realtime.launch speech_synthesis:=voicevox language:=ja
roslaunch openai_ros realtime.launch speech_synthesis:=voicevox voicevox_default_speaker:=3  # ずんだもん
roslaunch openai_ros realtime.launch speech_synthesis:=voicevox speech_recognition:=ros_speech_recognition google_cloud_credentials_json:=/path/to/credentials.json
```

| Argument | Default | |
|---|---|---|
| `voicevox_default_speaker` | `$VOICEVOX_DEFAULT_SPEAKER_ID` or `2` | the speaker, e.g. `3` for ずんだもん (`list_speakers.py` of voicevox) |
| `voicevox_use_docker` | `true` | the engine in the official Docker image; `false` for the one built into the voicevox package |
| `voicevox_use_gpu` | `false` | the GPU image of the Docker engine |
| `voicevox_remote_only`, `voicevox_host`, `voicevox_port` | `false`, `localhost`, `50021` | `voicevox_remote_only:=true`: the engine at `voicevox_host`:`voicevox_port` (e.g. on another machine) |

The credit of the voice, e.g. 「VOICEVOX:ずんだもん」, is needed where the speech is published.

#### `realtime_node.py`

| Topic | Type | |
|---|---|---|
| `~input_audio` (subscribed, `audio_capture_topic` of the launch files) | `audio_common_msgs/AudioData` | the microphone, wave S16LE of `input_sample_rate` (16000) and `input_channels` (1); resampled to the 24 kHz mono of the API |
| `~input_text` (subscribed) | `std_msgs/String` | a turn of text |
| `~cancel` (subscribed) | `std_msgs/Empty` | stop the current answer as a barge-in does |
| `~record` (subscribed) | `std_msgs/Bool` | for `backend:=llama`, true starts an audio turn and false ends it and requests a response |
| `speech_recognition_topic` (subscribed, if given) | `speech_recognition_msgs/SpeechRecognitionCandidates` | the text of a speech recognizer, as a text turn |
| `speech_recognition_topic` + `/interim` (subscribed, if given) | `std_msgs/String` | its interim results, for the barge-in |
| `~output_audio` (`audio_play_topic` of the launch files) | `audio_common_msgs/AudioData` | the answer, 24 kHz S16LE mono, published at the pace of real time |
| `~output_audio_info` (latched) | `audio_common_msgs/AudioInfo` | the format of `~output_audio` |
| `~input_transcript`, `~input_transcript_delta` | `std_msgs/String` | the transcription of the user, final and streaming |
| `~output_text`, `~output_text_delta` | `std_msgs/String` | the transcript (or text) of the answer, final and streaming |
| `tts_action` (action client, if given) | `sound_play/SoundRequestAction` (ROS2: `sound_play_msgs/action/SoundRequest`) | the text answer read aloud, a sentence a goal |
| `~speaking` (latched) | `std_msgs/Bool` | true while the answer is played (or read aloud by `tts_action`) |
| `~interrupt` | `std_msgs/Empty` | the answer was interrupted by the user (barge-in) |

| Parameter | Default | |
|---|---|---|
| `backend` | `auto` | `auto` detects Azure from `.azure.com`, otherwise OpenAI; `openai`, `azure`, or `llama` selects explicitly |
| `key` | empty | cloud backends fall back to `$OPENAI_API_KEY`; `llama` uses no key unless explicitly supplied |
| `model` | `gpt-realtime-2.1` | e.g. `gpt-realtime-2.1-mini` for less cost |
| `url` | `wss://api.openai.com/v1/realtime` | or of Azure OpenAI, `wss://<resource>.openai.azure.com/openai/v1/realtime` (`key`: its API key, sent in the `api-key` header; `model`: the name of a deployment of a realtime model) |
| `voice` | `marin` | can't change after the first answer of a session |
| `instructions` | | the system instructions (they replace the default one of `language`, so say the language there too) |
| `language` | | ISO-639-1 language of the user (e.g. `ja`) for the transcription, or empty to detect it; with no `instructions`, the model is also asked to answer in it |
| `output_modality` | `audio` | `audio` (speech and its transcript) or `text` (text only) |
| `transcription_model` | `gpt-4o-mini-transcribe` | the transcription of the user (`~input_transcript`), or empty for none |
| `turn_detection` | `server_vad` | `server_vad` or `semantic_vad` |
| `vad_threshold` | `0.5` | how loud a turn must be for the server VAD (0..1) |
| `noise_reduction` | `far_field` | the noise reduction of the API: `far_field` (a robot, a laptop), `near_field` (a headset), or empty |
| `ignore_blank` | `false` | answer and barge in only on a turn whose transcript is not blank (it waits for the transcript, about 0.3–1 s) |
| `barge_in` | `true` | the user speaking during the answer stops it; `false`: the microphone is sent as silence while the answer is played (with `speech_recognition_topic`, its interim results do not stop it) |
| `echo_tail` | `0.5` | seconds after the answer during which `barge_in` false still silences the microphone |
| `input_sample_rate`, `input_channels` | `16000`, `1` | the format of `~input_audio` (S16LE) |
| `playback_lead` | `0.2` | seconds of the answer published ahead of its playback |
| `speech_recognition_topic` | | the text of a speech recognizer as text turns, instead of the audio input |
| `tts_action` | | the action of sound_play's `SoundRequest` (e.g. `/voicevox/robotsound_jp`) which reads the text answer aloud (with `output_modality` `text`), instead of the audio of the API; empty for none |
| `tts_speaker` | | the voice of `tts_action` (`arg2` of `SoundRequest`, of VOICEVOX a speaker id), read for each sentence; empty for the default of the server |
| `tts_volume` | `1.0` | the volume of `tts_action` |
| `tts_max_chars` | `40` | a long sentence is sent to `tts_action` from a comma after this many characters (0: at the end of the sentence only) |
| `expect_audio_input` | `true` | `false` when the user is heard by `speech_recognition_topic`: `~input_audio` is not watched then |
| `silence_warning` | `10.0` | warn when the input audio is silent (e.g. no microphone, the monitor of a speaker) or does not come (e.g. `audio_capture` died, its device stalled) this long, seconds; 0.0 not to |
| `log_level` | `info` | `debug` for the transcripts and the data on the topics |

- Logs: at the start, the instructions given to the model and the topics subscribed and published (resolved, with
  their roles and types); with `log_level:=debug`, the transcript of the user and the answer (`realtime:
  input_transcript: ...`, `realtime: output_text: ...`), the first data on each input, and the text inputs with their
  topics. The DEBUG logs can also be turned on while the node runs: `rosservice call /realtime/set_logger_level
  rosout debug` (ROS1, or `rqt_logger_level`).
- Warnings: nobody subscribing to `~output_audio` or (with the audio input) publishing `~input_audio`, and the input
  audio silent or not coming (`silence_warning`).
- The answer comes from the API faster than real time, while `audio_play` plays what it is given and can't drop what
  it has queued. So `~output_audio` is published at the pace of real time, only `playback_lead` seconds ahead of the
  playback; on a barge-in the rest of the answer is dropped (the playback stops within `playback_lead`) and the
  conversation is truncated to what was played (`conversation.item.truncate`), so that the model knows where it was
  interrupted. Measured with a spoken Japanese question (ROS1 and ROS2, `gpt-realtime-2.1`): the first audio of the
  answer about 1.0–1.1 s after the end of the question (including the 0.5 s of silence of the server VAD), and the
  playback stopped about 0.25 s after the start of a barge-in.
- When the WebSocket is closed by the API (e.g. its 60 minutes limit of a session), the node connects again, to a
  new session without the conversation so far.

The tests run the node against a mock of the API (`test/mock_realtime_server.py`), without network or key:
`test/test_realtime.test`, `test/test_realtime_ignore_blank.test`, `test/test_speech_realtime.test`,
`test/test_realtime_tts.test` (`tts_action`, with a fake action of the synthesizer) (ROS1) and their
`*_launch_test.py` (ROS2).
