#!/usr/bin/env python3
"""ROS2 (rclpy) wiring for openai_ros: message/service imports, node/param
setup, service registration. The actual OpenAI-calling logic lives in
impl.py -- this file only converts between ROS service request/response
objects and impl.py's plain dict-in/dict-out servicers.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

import impl
from openai_ros.msg import StringArray
from openai_ros.srv import AudioSpeech, ChatCompletions, Completion, Embedding, GenerateImage


def _fill(res, result):
    for k, v in result.items():
        setattr(res, k, v)
    return res


class OpenAINode(Node):

    def __init__(self):
        super().__init__('openai_node')
        self.pub = self.create_publisher(
            StringArray, 'available_models',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        endpoint = self._get_param('endpoint', '') or None
        backend = self._get_param('backend', '') or None  # openai or azure or None.
        # None (not ''): OpenAI()/AzureOpenAI() only fall back to the
        # OPENAI_API_KEY env var when api_key is None -- an explicit ''
        # short-circuits that fallback and fails even with the env var set.
        key = self._get_param('key', '') or None

        ok = impl.setup(self.get_logger(), backend=backend, endpoint_url=endpoint, key=key,
                        azure_api_version=self._get_param('azure_api_version', '2024-07-01-preview'),
                        max_tokens_=self._get_param('max_tokens', 256),
                        model_=self._get_param('model', 'gpt-4o-mini'))
        if not ok:
            return

        self.pub.publish(StringArray(data=impl.available_models))

        if impl.endpoint == "legacy":
            self.create_service(Completion, 'get_response', self._legacy_servicer)
        else:
            self.create_service(Completion, 'get_response', self._chat_servicer)

        if impl.endpoint == "chat":
            self.create_service(ChatCompletions, 'chat_completions', self._chat_completions_servicer)
            self.create_service(AudioSpeech, 'audio_speech', self._audio_speech_servicer)

        self.create_service(Embedding, 'get_embedding', self._embedding_servicer)
        self.create_service(GenerateImage, 'generate_image', self._generate_image_servicer)

    def _get_param(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _legacy_servicer(self, req, res):
        return _fill(res, impl.legacy_servicer(req))

    def _chat_servicer(self, req, res):
        return _fill(res, impl.chat_servicer(req))

    def _chat_completions_servicer(self, req, res):
        return _fill(res, impl.chat_completions_servicer(req))

    def _audio_speech_servicer(self, req, res):
        return _fill(res, impl.audio_speech_servicer(req))

    def _embedding_servicer(self, req, res):
        return _fill(res, impl.embedding_servicer(req))

    def _generate_image_servicer(self, req, res):
        return _fill(res, impl.generate_image_servicer(req))


def main():
    rclpy.init()
    node = OpenAINode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # normal exit on Ctrl-C/SIGINT
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
