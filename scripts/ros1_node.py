#!/usr/bin/env python3
"""ROS1 (rospy) wiring for openai_ros: message/service imports, node/param
setup, service registration. The actual OpenAI-calling logic lives in
impl.py -- this file only converts between ROS service request/response
objects and impl.py's plain dict-in/dict-out servicers.
"""

import rospy

import impl
from openai_ros.msg import StringArray
from openai_ros.srv import (AudioSpeech, AudioSpeechResponse, ChatCompletions,
                            ChatCompletionsResponse, Completion,
                            CompletionResponse, Embedding, EmbeddingResponse,
                            GenerateImage, GenerateImageResponse)


class _RospyLogger:
    "Minimal .info/.warning/.error/.debug shim so impl.py never needs to know it's talking to rospy."

    def info(self, msg):
        rospy.loginfo(msg)

    def warning(self, msg):
        rospy.logwarn(msg)

    def error(self, msg):
        rospy.logerr(msg)

    def debug(self, msg):
        rospy.logdebug(msg)


def _fill(res, result):
    for k, v in result.items():
        setattr(res, k, v)
    return res


def legacy_servicer(req):
    return _fill(CompletionResponse(), impl.legacy_servicer(req))


def chat_servicer(req):
    return _fill(CompletionResponse(), impl.chat_servicer(req))


def chat_completions_servicer(req):
    return _fill(ChatCompletionsResponse(), impl.chat_completions_servicer(req))


def audio_speech_servicer(req):
    return _fill(AudioSpeechResponse(), impl.audio_speech_servicer(req))


def embedding_servicer(req):
    return _fill(EmbeddingResponse(), impl.embedding_servicer(req))


def generate_image_servicer(req):
    return _fill(GenerateImageResponse(), impl.generate_image_servicer(req))


def main():
    pub = rospy.Publisher('available_models', StringArray, queue_size=1, latch=True)
    rospy.init_node('openai_node', anonymous=True)
    endpoint = rospy.get_param("~endpoint", None)
    backend = rospy.get_param("~backend", None)  # openai or azure or None.

    ok = impl.setup(_RospyLogger(), backend=backend, endpoint_url=endpoint, key=rospy.get_param('~key', '') or None,
                    azure_api_version=rospy.get_param('~azure_api_version', '2024-07-01-preview'),
                    max_tokens_=rospy.get_param('~max_tokens', default=256),
                    model_=rospy.get_param('~model', default='gpt-4o-mini'))
    if not ok:
        return

    pub.publish(StringArray(data=impl.available_models))

    if impl.endpoint == "legacy":
        rospy.Service('get_response', Completion, legacy_servicer)
    else:
        rospy.Service('get_response', Completion, chat_servicer)

    if impl.endpoint == "chat":
        rospy.Service('chat_completions', ChatCompletions, chat_completions_servicer)
        rospy.Service('audio_speech', AudioSpeech, audio_speech_servicer)

    rospy.Service("get_embedding", Embedding, embedding_servicer)
    rospy.Service("generate_image", GenerateImage, generate_image_servicer)

    rospy.spin()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
