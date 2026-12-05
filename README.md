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
