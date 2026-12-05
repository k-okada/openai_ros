#!/usr/bin/env python3

import argparse
import base64
import json
import os
import time

from openai_ros.msg import StringArray
from openai_ros.srv import AudioSpeech, ChatCompletions, Embedding, GenerateImage

ROS_VERSION = int(os.environ.get('ROS_VERSION', '1'))

if ROS_VERSION == 2:
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
else:
    import rospy


_node = None  # set by ServiceCaller.__init__ under ROS2; only one instance ever exists in this script


def log(msg):
    "ROS's own logger, not print() -- rclpy/rospy's default console formatter already colors by severity level."
    if ROS_VERSION == 2:
        _node.get_logger().info(msg)
    else:
        rospy.loginfo(msg)


def log_error(msg):
    if ROS_VERSION == 2:
        _node.get_logger().error(msg)
    else:
        rospy.logerr(msg)


def log_warn(msg):
    if ROS_VERSION == 2:
        _node.get_logger().warn(msg)
    else:
        rospy.logwarn(msg)


def log_chat_result(ret):
    "ChatCompletions/Completion's error path (impl.py's except branches) returns finish_reason='error' instead of raising, so check for that rather than assuming ret.content/.text is real. The .srv files stay unmodified from master, so there's no field to carry the actual exception text back here -- see the openai node's own log for that."
    if ret.finish_reason == "error":
        log_error(">> ERROR (see the openai node's own log for details)")
    else:
        log(">> {}".format(ret.content if hasattr(ret, 'content') else ret.text))


class ServiceCaller:
    "Thin ROS1/ROS2-agnostic blocking service-call wrapper, so every api_reference_* function below reads the same under either ROS version."

    def __init__(self):
        global _node
        self.available_models = []  # populated once the node's latched/latched-equivalent publish arrives -- see _set_available_models
        if ROS_VERSION == 2:
            rclpy.init()
            self.node = rclpy.create_node('say_this_is_a_test')
            _node = self.node
            # Must match openai_node's own publisher QoS (depth=1,
            # TRANSIENT_LOCAL) -- a default-QoS (VOLATILE) subscriber can
            # still connect to a TRANSIENT_LOCAL publisher, but won't
            # receive the one historical message it already latched before
            # this subscription existed.
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.node.create_subscription(StringArray, 'available_models', self._set_available_models, qos)
        else:
            rospy.init_node('say_this_is_a_test')
            rospy.Subscriber('available_models', StringArray, self._set_available_models)
        self._names = {}  # id(proxy) -> service name, for call()'s timing log

    def _set_available_models(self, msg):
        self.available_models = list(msg.data)

    def proxy(self, name, srv_type):
        if ROS_VERSION == 2:
            client = self.node.create_client(srv_type, name)
            client.wait_for_service()
        else:
            rospy.wait_for_service(name)
            client = rospy.ServiceProxy(name, srv_type)
        self._names[id(client)] = name
        return client

    def call(self, proxy, srv_type, **kwargs):
        requested_model = kwargs.get('model')
        if requested_model and self.available_models and requested_model not in self.available_models:
            shown = self.available_models[:10]
            more = "" if len(self.available_models) <= 10 else ", ... ({} more)".format(len(self.available_models) - 10)
            log_warn("requested model '{}' is not in available_models ({}{}) -- the openai node you're talking to may be configured for a different backend than you expect".format(requested_model, shown, more))
        start = time.monotonic()
        if ROS_VERSION == 2:
            future = proxy.call_async(srv_type.Request(**kwargs))
            rclpy.spin_until_future_complete(self.node, future)
            result = future.result()
        else:
            result = proxy(srv_type._request_class(**kwargs))
        elapsed = time.monotonic() - start
        log("   ({} took {:.2f}s)".format(self._names.get(id(proxy), '?'), elapsed))
        return result


##
def api_reference_making_requests(caller, chat_completion, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/making-requests")
    messages = '[{"role": "user", "content": "Say this is a test!"}]'
    log("{}".format(messages))
    ret = caller.call(chat_completion, ChatCompletions, model=model, messages=messages, temperature=0.7)
    log_chat_result(ret)


##
def api_reference_audio(caller, audio_speech, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/audio")
    ret = caller.call(audio_speech, AudioSpeech, model=model,
                      input='The quick brown fox jumped over the lazy dog.', voice='alloy')
    if not ret.content:
        log_error(">> ERROR: audio_speech_servicer returned no content (see the openai node's own log for details)")
        return
    with open('audio_speech.mp3', 'wb') as f:
        f.write(base64.b64decode(ret.content))
    log(">> write to audio_speech.mp3")


##
def api_reference_embedding(caller, get_embedding, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/embeddings")
    ret = caller.call(get_embedding, Embedding, model=model, input='The food was delicious and the waiter...')
    if not ret.embedding:
        log_error(">> ERROR: embedding_servicer returned no data (see the openai node's own log for details)")
        return
    log(">> {} floats, model={}, first 5: {}".format(len(ret.embedding), ret.model, ret.embedding[:5]))


##
def api_reference_chat_create(caller, chat_completion, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/chat/create")
    messages = '[{"role": "system", "content": "You are a helpful assistant."}, {"role": "user", "content": "Hello!"}]'
    log("{}".format(messages))
    ret = caller.call(chat_completion, ChatCompletions, model=model, messages=messages, temperature=1.0)
    log_chat_result(ret)


##
def guides_vision(caller, chat_completion, model):
    log("-- Example from https://platform.openai.com/docs/guides/vision/quick-start")
    # the previous example image (Gfp-wisconsin-madison-the-nature-boardwalk.jpg)
    # was deleted from Wikimedia Commons (404 on the file page itself) --
    # confirmed via direct curl, not an OpenAI-side fetch issue.
    messages = json.dumps([{"role": "user", "content": [{"type": "text", "text": "What's in this image?"}, {"type": "image_url", "image_url": {"url": "https://upload.wikimedia.org/wikipedia/commons/thumb/3/3f/Fronalpstock_big.jpg/1920px-Fronalpstock_big.jpg"}}]}])
    log("{}".format(messages))
    ret = caller.call(chat_completion, ChatCompletions, model=model, messages=messages, temperature=1.0)
    log_chat_result(ret)

    ##
    imagepath = '/usr/share/backgrounds/ryan-stone-skykomish-river.jpg'
    if not os.path.exists(imagepath):
        log("{} not exists. Please install ubuntu-wallpapers-focal".format(imagepath))
    else:
        import cv2
        img = cv2.imread(imagepath)
        _, buf = cv2.imencode('.jpg', img)
        messages = json.dumps([{"role": "user", "content": [{"type": "text", "text": "What's in this image?"}, {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64,{}".format(base64.b64encode(buf).decode('utf-8'))}}]}])
        log("{}".format(messages[0:255]))
        ret = caller.call(chat_completion, ChatCompletions, model=model, messages=messages, temperature=1.0, max_tokens=300)
        log_chat_result(ret)


##
def api_reference_generate_image(caller, generate_image, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/images")
    ret = caller.call(generate_image, GenerateImage, model=model,
                      prompt='A cute robot dog, isometric illustration',
                      size='', quality='', background='',
                      reference_image=[], reference_image_format='')
    if not ret.content:
        log_error(">> ERROR: generate_image_servicer returned no content (see the openai node's own log for details)")
        return
    with open('generated_image.png', 'wb') as f:
        f.write(bytes(ret.content))
    log(">> write to generated_image.png")


def main(mode,
         model_embedding,
         model_chat,
         model_chat_vision,
         model_audio_speech,
         model_image_gen):
    caller = ServiceCaller()

    if mode == "chat":
        chat_completion = caller.proxy('/chat_completions', ChatCompletions)
        audio_speech = caller.proxy('/audio_speech', AudioSpeech)

    get_embedding = caller.proxy('/get_embedding', Embedding)

    if mode == "chat":
        if model_chat is not None:
            api_reference_making_requests(caller, chat_completion, model=model_chat)
            api_reference_chat_create(caller, chat_completion, model=model_chat)
        if model_audio_speech is not None:
            api_reference_audio(caller, audio_speech, model_audio_speech)
        if model_chat_vision is not None:
            guides_vision(caller, chat_completion, model=model_chat_vision)
    if model_embedding:
        api_reference_embedding(caller, get_embedding, model=model_embedding)
    if model_image_gen:
        generate_image = caller.proxy('/generate_image', GenerateImage)
        api_reference_generate_image(caller, generate_image, model=model_image_gen)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", default="chat", choices=["chat", "legacy"])
    parser.add_argument("--model-embedding", default="text-embedding-ada-002")
    parser.add_argument("--disable-embedding", action="store_true")
    parser.add_argument("--model-chat", default="gpt-4o-mini")
    parser.add_argument("--disable-chat", action="store_true")
    parser.add_argument("--model-chat-vision", default="gpt-4o-mini")
    parser.add_argument("--disable-chat-vision", action="store_true")
    parser.add_argument("--model-audio-speech", default="tts-1")
    parser.add_argument("--disable-audio-speech", action="store_true")
    # gpt-image-1-mini (and gpt-image-1/gpt-image-1.5/chatgpt-image-latest)
    # retired 2026-12-01; gpt-image-2 is OpenAI's own replacement.
    parser.add_argument("--model-image-gen", default="gpt-image-2")
    parser.add_argument("--disable-image-gen", action="store_true")
    args = parser.parse_args()
    print(args)
    main(
        mode=args.mode,
        model_embedding=args.model_embedding if args.disable_embedding is False else None,
        model_chat=args.model_chat if args.disable_chat is False else None,
        model_chat_vision=args.model_chat_vision if args.disable_chat_vision is False else None,
        model_audio_speech=args.model_audio_speech if args.disable_audio_speech is False else None,
        model_image_gen=args.model_image_gen if args.disable_image_gen is False else None,
        )
