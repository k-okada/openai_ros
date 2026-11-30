#!/usr/bin/env python3

import base64
import io
import json
import os
from typing import Optional

from openai import AzureOpenAI, OpenAI

ROS_VERSION = int(os.environ.get('ROS_VERSION', '1'))

if ROS_VERSION == 2:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile

    from openai_ros.msg import StringArray
    from openai_ros.srv import AudioSpeech, ChatCompletions, Completion, Embedding

    class OpenAINode(Node):

        def __init__(self):
            super().__init__('openai_node')
            self.pub = self.create_publisher(
                StringArray, 'available_models',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

            endpoint: Optional[str] = self._get_param('endpoint', '') or None
            backend: Optional[str] = self._get_param('backend', '') or None  # openai or azure or None.

            if backend is not None:
                self.get_logger().debug("Backend is set to " + backend)
            elif endpoint is not None and endpoint.split("/")[2].endswith('azure.com'):
                backend = "azure"
            else:
                backend = "openai"

            self.get_logger().info("Using " + backend + " backend")

            if backend == "openai":
                if not endpoint:
                    self.client = OpenAI(api_key=self._get_param('key', ''))
                else:
                    self.client = OpenAI(api_key=self._get_param('key', ''), base_url=endpoint)
            elif backend == "azure":
                self.client = AzureOpenAI(
                    api_key=self._get_param('key', ''),
                    azure_endpoint=endpoint,
                    api_version=self._get_param('azure_api_version', '2024-07-01-preview'),
                )
            else:
                self.get_logger().error("Invalid backend: " + backend)
                return

            self.max_tokens = self._get_param('max_tokens', 256)
            self.model = self._get_param('model', 'gpt-3.5-turbo')

            models_msg = StringArray()
            for m in self.client.models.list():
                models_msg.data.append(m.id)

            if self.model not in models_msg.data:
                self.get_logger().error(self.model + " is not an available model")
                self.get_logger().error(str(models_msg.data))
                return

            self.pub.publish(models_msg)

            endpoint = "chat"
            try:
                self.client.chat.completions.create(
                    model=self.model, messages=[{"role": "user", "content": "ignore this message"}], max_tokens=1)
            except Exception as e:
                self.get_logger().warning(str(e))
                endpoint = "legacy"

            self.get_logger().info("Using " + self.model + " though " + endpoint + " endpoint")

            if endpoint == "legacy":
                self.create_service(Completion, 'get_response', self.legacy_servicer)
            else:
                self.create_service(Completion, 'get_response', self.chat_servicer)

            if endpoint == "chat":
                self.create_service(ChatCompletions, 'chat_completions', self.chat_completions_servicer)
                self.create_service(AudioSpeech, 'audio_speech', self.audio_speech_servicer)

            self.create_service(Embedding, 'get_embedding', self.embedding_servicer)

        def _get_param(self, name, default):
            self.declare_parameter(name, default)
            return self.get_parameter(name).value

        def legacy_servicer(self, req, res):
            response = self.client.completions.create(
                model=self.model, prompt=req.prompt, temperature=req.temperature, max_tokens=self.max_tokens)

            res.finish_reason = response.choices[0].finish_reason
            res.text = response.choices[0].text
            res.model = response.model
            res.completion_tokens = response.usage.completion_tokens
            res.prompt_tokens = response.usage.prompt_tokens
            res.total_tokens = response.usage.total_tokens
            if not isinstance(res.completion_tokens, int):
                res.completion_tokens = -1
            return res

        def chat_servicer(self, req, res):
            response = self.client.chat.completions.create(
                model=self.model, messages=[{"role": "user", "content": req.prompt}],
                temperature=req.temperature, max_tokens=self.max_tokens)

            res.finish_reason = response.choices[0].finish_reason
            res.text = response.choices[0].message.content
            res.model = response.model
            res.completion_tokens = response.usage.completion_tokens
            res.prompt_tokens = response.usage.prompt_tokens
            res.total_tokens = response.usage.total_tokens
            if not isinstance(res.completion_tokens, int):
                res.completion_tokens = -1
            return res

        def chat_completions_servicer(self, req, res):
            kwargs = dict(model=req.model, messages=json.loads(req.messages),
                          temperature=req.temperature, frequency_penalty=req.frequency_penalty)
            if req.max_tokens > 0:
                kwargs['max_tokens'] = req.max_tokens
            response = self.client.chat.completions.create(**kwargs)

            res.finish_reason = response.choices[0].finish_reason
            res.content = response.choices[0].message.content
            res.model = response.model
            res.completion_tokens = response.usage.completion_tokens
            res.prompt_tokens = response.usage.prompt_tokens
            res.total_tokens = response.usage.total_tokens
            if not isinstance(res.completion_tokens, int):
                res.completion_tokens = -1
            return res

        def audio_speech_servicer(self, req, res):
            try:
                kwargs = dict(model=req.model, input=req.input, voice=req.voice)
                if len(req.response_format) > 0:
                    kwargs['response_format'] = req.response_format
                response = self.client.audio.speech.create(**kwargs)
                res.content = base64.b64encode(response.content)
            except Exception as e:
                self.get_logger().error("audio_speech_servicer failed: {}".format(e))
            return res

        def embedding_servicer(self, req, res):
            response = self.client.embeddings.create(input=[req.input], model=req.model)
            res.embedding = response.data[0].embedding
            res.model = response.model
            res.prompt_tokens = response.usage.prompt_tokens
            res.total_tokens = response.usage.total_tokens
            return res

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

else:
    import rospy

    from openai_ros.msg import StringArray
    from openai_ros.srv import (AudioSpeech, AudioSpeechResponse, ChatCompletions,
                                ChatCompletionsResponse, Completion,
                                CompletionResponse, Embedding, EmbeddingResponse)

    class OpenAINode:

        def __init__(self):
            self.pub = rospy.Publisher('available_models', StringArray, queue_size=1, latch=True)
            rospy.init_node('openai_node', anonymous=True)

            endpoint: Optional[str] = rospy.get_param("~endpoint", None)
            backend: Optional[str] = rospy.get_param("~backend", None)  # openai or azure or None.

            if backend is not None:
                rospy.logdebug("Backend is set to " + backend)
            elif (endpoint is not None and len(endpoint) != 0) and endpoint.split("/")[2].endswith('azure.com'):
                backend = "azure"
            else:
                backend = "openai"

            rospy.loginfo("Using " + backend + " backend")

            if backend == "openai":
                if endpoint is None or len(endpoint) == 0:
                    self.client = OpenAI(api_key=rospy.get_param('~key'))
                else:
                    self.client = OpenAI(
                        api_key=rospy.get_param('~key'),
                        base_url=endpoint,
                    )
            elif backend == "azure":
                self.client = AzureOpenAI(
                    api_key=rospy.get_param("~key"),
                    azure_endpoint=endpoint,
                    api_version=rospy.get_param("~azure_api_version", "2024-07-01-preview"),
                )
            else:
                rospy.logerr("Invalid backend: " + backend)
                return

            self.max_tokens = rospy.get_param('~max_tokens', default=256)
            self.model = rospy.get_param('~model', default='gpt-3.5-turbo')

            models_msg = StringArray()
            for m in self.client.models.list():
                models_msg.data.append(m.id)

            if self.model not in models_msg.data:
                rospy.logerr(self.model + " is not an available model")
                rospy.logerr(models_msg.data)
                return

            self.pub.publish(models_msg)

            endpoint = "chat"
            try:
                self.client.chat.completions.create(
                    model=self.model, messages=[{"role": "user", "content": "ignore this message"}], max_tokens=1)
            except:
                endpoint = "legacy"

            rospy.loginfo("Using " + self.model + " though " + endpoint + " endpoint")

            if endpoint == "legacy":
                rospy.Service('get_response', Completion, self.legacy_servicer)
            else:
                rospy.Service('get_response', Completion, self.chat_servicer)

            if endpoint == "chat":
                rospy.Service('chat_completions', ChatCompletions, self.chat_completions_servicer)
                rospy.Service('audio_speech', AudioSpeech, self.audio_speech_servicer)

            rospy.Service("get_embedding", Embedding, self.embedding_servicer)

        def legacy_servicer(self, req):
            res = CompletionResponse()

            response = self.client.completions.create(
                model=self.model, prompt=req.prompt, temperature=req.temperature, max_tokens=self.max_tokens)

            res.finish_reason = response.choices[0].finish_reason
            res.text = response.choices[0].text
            res.model = response.model
            res.completion_tokens = response.usage.completion_tokens
            res.prompt_tokens = response.usage.prompt_tokens
            res.total_tokens = response.usage.total_tokens

            # When response is not working, completion_tokens is None, which chase error on CompleteResponse format(int32)
            if not isinstance(res.completion_tokens, int):
                res.completion_tokens = -1
            return res

        def chat_servicer(self, req):
            res = CompletionResponse()

            response = self.client.chat.completions.create(
                model=self.model, messages=[{"role": "user", "content": req.prompt}],
                temperature=req.temperature, max_tokens=self.max_tokens)

            res.finish_reason = response.choices[0].finish_reason
            res.text = response.choices[0].message.content
            res.model = response.model
            res.completion_tokens = response.usage.completion_tokens
            res.prompt_tokens = response.usage.prompt_tokens
            res.total_tokens = response.usage.total_tokens

            # When response is not working, completion_tokens is None, which chase error on CompleteResponse format(int32)
            if not isinstance(res.completion_tokens, int):
                res.completion_tokens = -1
            return res

        def chat_completions_servicer(self, req):
            # Confirmed real incident: an uncaught exception here (e.g. a
            # transient OpenAI API error) leaves this service call's
            # future pending forever on the CALLER's side, hanging the
            # caller's VQA loop indefinitely on the very next trigger --
            # the process stays alive (near-0% CPU) but never answers
            # again. Always return a response, matching
            # audio_speech_servicer's own try/except right below.
            res = ChatCompletionsResponse()

            try:
                kwargs = dict(model=req.model, messages=json.loads(req.messages),
                              temperature=req.temperature, frequency_penalty=req.frequency_penalty)
                if req.max_tokens > 0:
                    kwargs['max_tokens'] = req.max_tokens
                response = self.client.chat.completions.create(**kwargs)

                res.finish_reason = response.choices[0].finish_reason
                res.content = response.choices[0].message.content
                res.model = response.model
                res.completion_tokens = response.usage.completion_tokens
                res.prompt_tokens = response.usage.prompt_tokens
                res.total_tokens = response.usage.total_tokens
                # When response is not working, completion_tokens is None, which chase error on CompleteResponse format(int32)
                if not isinstance(res.completion_tokens, int):
                    res.completion_tokens = -1
            except Exception as e:
                rospy.logerr("chat_completions_servicer failed: {}".format(e))
                res.finish_reason = "error"
                res.content = ""
                res.completion_tokens = -1
                res.prompt_tokens = -1
                res.total_tokens = -1
            return res

        def audio_speech_servicer(self, req):
            res = AudioSpeechResponse()

            try:
                kwargs = dict(model=req.model, input=req.input, voice=req.voice)
                if len(req.response_format) > 0:
                    kwargs['response_format'] = req.response_format
                response = self.client.audio.speech.create(**kwargs)
                res.content = base64.b64encode(response.content)
            except Exception as e:
                rospy.logerr("audio_speech_servicer failed: {}".format(e))
            return res

        def embedding_servicer(self, req):
            res = EmbeddingResponse()
            response = self.client.embeddings.create(
                input=[req.input],
                model=req.model,
            )
            res.embedding = response.data[0].embedding
            res.model = response.model
            res.prompt_tokens = response.usage.prompt_tokens
            res.total_tokens = response.usage.total_tokens
            return res

    def main():
        node = OpenAINode()
        rospy.spin()

if __name__ == '__main__':
    if ROS_VERSION == 2:
        main()
    else:
        try:
            main()
        except rospy.ROSInterruptException:
            pass
