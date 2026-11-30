#!/usr/bin/env python3

import argparse
import base64
import json
import os

from openai_ros.srv import AudioSpeech, ChatCompletions, Embedding, GenerateImage

ROS_VERSION = int(os.environ.get('ROS_VERSION', '1'))

if ROS_VERSION == 2:
    import rclpy
else:
    import rospy


def log(msg):
    if ROS_VERSION == 2:
        print(msg)
    else:
        rospy.loginfo(msg)


class ServiceCaller:
    "Thin ROS1/ROS2-agnostic blocking service-call wrapper, so every api_reference_* function below reads the same under either ROS version."

    def __init__(self):
        if ROS_VERSION == 2:
            rclpy.init()
            self.node = rclpy.create_node('say_this_is_a_test')
        else:
            rospy.init_node('say_this_is_a_test')

    def proxy(self, name, srv_type):
        if ROS_VERSION == 2:
            client = self.node.create_client(srv_type, name)
            client.wait_for_service()
            return client
        else:
            rospy.wait_for_service(name)
            return rospy.ServiceProxy(name, srv_type)

    def call(self, proxy, srv_type, **kwargs):
        if ROS_VERSION == 2:
            future = proxy.call_async(srv_type.Request(**kwargs))
            rclpy.spin_until_future_complete(self.node, future)
            return future.result()
        else:
            return proxy(srv_type._request_class(**kwargs))


##
def api_reference_making_requests(caller, chat_completion, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/making-requests")
    messages = '[{"role": "user", "content": "Say this is a test!"}]'
    log("{}".format(messages))
    ret = caller.call(chat_completion, ChatCompletions, model=model, messages=messages, temperature=0.7)
    log(">> {}".format(ret.content))


##
def api_reference_audio(caller, audio_speech, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/audio")
    ret = caller.call(audio_speech, AudioSpeech, model=model,
                      input='The quick brown fox jumped over the lazy dog.', voice='alloy')
    with open('audio_speech.mp3', 'wb') as f:
        f.write(base64.b64decode(ret.content))
    log(">> write to audio_speech.mp3")


##
def api_reference_embedding(caller, get_embedding, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/embeddings")
    ret = caller.call(get_embedding, Embedding, model=model, input='The food was delicious and the waiter...')
    log("Result: {}".format(ret))


##
def api_reference_chat_create(caller, chat_completion, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/chat/create")
    messages = '[{"role": "system", "content": "You are a helpful assistant."}, {"role": "user", "content": "Hello!"}]'
    log("{}".format(messages))
    ret = caller.call(chat_completion, ChatCompletions, model=model, messages=messages, temperature=1.0)
    log(">> {}".format(ret.content))


##
def guides_vision(caller, chat_completion, model):
    log("-- Example from https://platform.openai.com/docs/guides/vision/quick-start")
    messages = json.dumps([{"role": "user", "content": [{"type": "text", "text": "What's in this image?"}, {"type": "image_url", "image_url": {"url": "https://upload.wikimedia.org/wikipedia/commons/thumb/d/dd/Gfp-wisconsin-madison-the-nature-boardwalk.jpg/2560px-Gfp-wisconsin-madison-the-nature-boardwalk.jpg"}}]}])
    log("{}".format(messages))
    ret = caller.call(chat_completion, ChatCompletions, model=model, messages=messages, temperature=1.0)
    log(">> {}".format(ret.content))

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
        log(">> {}".format(ret.content))


##
def api_reference_generate_image(caller, generate_image, model):
    log("-- Example from https://platform.openai.com/docs/api-reference/images")
    ret = caller.call(generate_image, GenerateImage, model=model,
                      prompt='A cute robot dog, isometric illustration',
                      size='', quality='', background='',
                      reference_image=[], reference_image_format='')
    if not ret.content:
        log(">> generate_image_servicer returned no content (see the openai node's own log for the error)")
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
    parser.add_argument("--model-chat", default="gpt-3.5-turbo")
    parser.add_argument("--disable-chat", action="store_true")
    parser.add_argument("--model-chat-vision", default="gpt-4o-mini")
    parser.add_argument("--disable-chat-vision", action="store_true")
    parser.add_argument("--model-audio-speech", default="tts-1")
    parser.add_argument("--disable-audio-speech", action="store_true")
    parser.add_argument("--model-image-gen", default="gpt-image-1-mini")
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
