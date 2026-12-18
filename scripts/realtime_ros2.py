#!/usr/bin/env python3
"""ROS2 (rclpy) wiring of realtime_node.py: parameters, topics, and the
callbacks of realtime_impl.RealtimeClient, which does the rest."""

import os
import time

import rclpy
import rclpy.logging
from audio_common_msgs.msg import AudioData, AudioInfo
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from speech_recognition_msgs.msg import SpeechRecognitionCandidates
from std_msgs.msg import Bool, Empty, String

import realtime_impl


def _type_name(type_):
    "e.g. audio_common_msgs/msg/AudioData"
    return '{}/msg/{}'.format(type_.__module__.split('.')[0], type_.__name__)


class RealtimeNode(Node):

    def __init__(self):
        super().__init__('realtime')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pubs = {name: self.create_publisher(String, '~/' + name, 100)
                     for name in ('input_transcript', 'input_transcript_delta', 'output_text', 'output_text_delta')}
        self.pub_audio = self.create_publisher(AudioData, '~/output_audio', 100)
        self.pub_info = self.create_publisher(AudioInfo, '~/output_audio_info', latched)
        self.pub_speaking = self.create_publisher(Bool, '~/speaking', latched)
        self.pub_interrupt = self.create_publisher(Empty, '~/interrupt', 1)
        self.pub_info.publish(AudioInfo(channels=1, sample_rate=realtime_impl.API_RATE, sample_format='S16LE',
                                        bitrate=realtime_impl.API_RATE * 16, coding_format='wave'))
        self.pub_speaking.publish(Bool(data=False))

        p = self._get_param
        # ~log_level (debug, info, ...) of this node only, e.g. debug for the transcripts and the answers in the log
        level = getattr(rclpy.logging.LoggingSeverity, str(p('log_level', 'info')).upper(), None)
        if level is not None:
            self.get_logger().set_level(level)
        # ~expect_audio_input false: the user is heard by a speech recognizer (~speech_recognition_topic),
        # not by ~input_audio, which is not watched then
        expect_audio_input = p('expect_audio_input', True)
        barge_in = p('barge_in', True)
        silence_warning = p('silence_warning', 10.0)
        # optional: the text answer (~output_modality text) spoken by the action of sound_play's SoundRequest (e.g.
        # /voicevox/robotsound_jp of voicevox), instead of the audio of the API; empty (default) for none
        tts_action = p('tts_action', '')
        # ~tts_speaker: an id (int) or a name (str), read for each sentence
        self.declare_parameter('tts_speaker', '', ParameterDescriptor(dynamic_typing=True))
        tts_say = self._make_tts_say(tts_action, float(p('tts_volume', 1.0))) if tts_action else None
        backend = p('backend', 'auto')
        key = p('key', '')
        if backend != 'llama':
            key = key or os.environ.get('OPENAI_API_KEY', '')
        self.client = realtime_impl.RealtimeClient(
            self.get_logger(), key, backend=backend,
            model=p('model', 'gpt-realtime-2.1'), url=p('url', realtime_impl.DEFAULT_URL), voice=p('voice', 'marin'),
            instructions=p('instructions', ''), output_modalities=[p('output_modality', 'audio')],
            transcription_model=p('transcription_model', 'gpt-4o-mini-transcribe'), language=p('language', ''),
            turn_detection=p('turn_detection', 'server_vad'), input_rate=p('input_sample_rate', 16000),
            input_channels=p('input_channels', 1), playback_lead=p('playback_lead', 0.2),
            silence_warning=silence_warning if expect_audio_input else 0.0, vad_threshold=p('vad_threshold', 0.5),
            noise_reduction=p('noise_reduction', 'far_field'), ignore_blank=p('ignore_blank', False),
            barge_in=barge_in, echo_tail=p('echo_tail', 0.5), tts_say=tts_say,
            tts_max_chars=p('tts_max_chars', 40),
            on_input_transcript_delta=lambda s: self.pubs['input_transcript_delta'].publish(String(data=s)),
            on_input_transcript=lambda s: self.pubs['input_transcript'].publish(String(data=s)),
            on_output_text_delta=lambda s: self.pubs['output_text_delta'].publish(String(data=s)),
            on_output_text=lambda s: self.pubs['output_text'].publish(String(data=s)),
            on_output_audio=lambda data: self.pub_audio.publish(AudioData(data=data)),
            on_speaking=lambda speaking: self.pub_speaking.publish(Bool(data=speaking)),
            on_interrupt=lambda: self.pub_interrupt.publish(Empty()),
            on_error=lambda e: None)
        self.client.start_retrying(rclpy.ok)
        self.topics = realtime_impl.TopicLog(self.get_logger())
        self.sub_input_audio = self._subscribe(
            '~/input_audio', AudioData, lambda msg: self.client.append_audio(bytes(msg.data)), qos=100)
        self.client.input_topic = '~/input_audio ({})'.format(self.sub_input_audio.topic_name)  # for the warnings
        self._subscribe('~/input_text', String, lambda msg: self.client.send_text(msg.data), text=lambda msg: msg.data)
        self._subscribe('~/cancel', Empty, lambda msg: self.client.cancel(), qos=1, text=lambda msg: 'cancel')
        self._subscribe('~/record', Bool, lambda msg: self.client.record(msg.data), qos=1,
                        text=lambda msg: str(msg.data))

        # optional: the text of a speech recognizer (speech_recognition_msgs/SpeechRecognitionCandidates, e.g.
        # ros_speech_recognition or the speech recognition of aibo-sdk) as text turns, and its interim results
        # (/interim) for barge_in, instead of the audio input; empty (default) for none
        speech_topic = p('speech_recognition_topic', '')
        if speech_topic:
            self._speech_relay = realtime_impl.SpeechRelay(self.client, self.get_logger().debug, barge_in)
            self._subscribe(speech_topic, SpeechRecognitionCandidates,
                            lambda msg: self._speech_relay.candidates(list(msg.transcript)),
                            text=lambda msg: msg.transcript[0] if msg.transcript else '',
                            role='~/speech_recognition_topic')
            self._subscribe(speech_topic + '/interim', String, lambda msg: self._speech_relay.interim(msg.data),
                            text=lambda msg: msg.data, role='~/speech_recognition_topic/interim')
        for role, pub in (('~/output_audio', self.pub_audio), ('~/input_transcript', self.pubs['input_transcript']),
                          ('~/output_text', self.pubs['output_text']), ('~/speaking', self.pub_speaking),
                          ('~/interrupt', self.pub_interrupt)):
            self.topics.add(False, role, _type_name(pub.msg_type), topic=pub.topic_name)
        if tts_action:
            self.topics.add(False, '~/tts_action', 'sound_play_msgs/action/SoundRequest', topic=tts_action)
        self.topics.log()

        self.wiring = realtime_impl.WiringCheck(
            self.get_logger(), self.pub_audio.topic_name,
            self.client.input_topic if expect_audio_input else None)
        self.create_timer(5.0, lambda: self.wiring(
            self.pub_audio.get_subscription_count() > 0,
            self.count_publishers(self.sub_input_audio.topic_name) > 0))

    def _make_tts_say(self, action, volume):
        """say(text, cancelled) of realtime_impl.TextSpeaker by the action (sound_play_msgs/action/SoundRequest,
        SAY PLAY_ONCE, as voicevox serves) in the voice ~tts_speaker. It runs in the thread of TextSpeaker, while
        rclpy.spin() completes its futures."""
        from rclpy.action import ActionClient
        from sound_play_msgs.action import SoundRequest as SoundRequestAction
        from sound_play_msgs.msg import SoundRequest
        client = ActionClient(self, SoundRequestAction, action)

        def wait(future, cancelled):
            while not future.done():
                if cancelled() or not rclpy.ok():
                    return False
                time.sleep(0.02)
            return True

        def say(text, cancelled):
            while not client.wait_for_server(timeout_sec=5.0):
                if cancelled() or not rclpy.ok():
                    return
                self.get_logger().warning('realtime: waiting for the action {} of ~tts_action'.format(action))
            goal = SoundRequestAction.Goal(sound_request=SoundRequest(
                sound=SoundRequest.SAY, command=SoundRequest.PLAY_ONCE, volume=volume, arg=text,
                arg2=str(self.get_parameter('tts_speaker').value)))
            # the action of voicevox rejects a goal while it still speaks, e.g. the one just cancelled
            deadline = time.monotonic() + 10.0
            while True:
                future = client.send_goal_async(goal)
                if not wait(future, cancelled):
                    return
                handle = future.result()
                if handle.accepted:
                    break
                if time.monotonic() > deadline:
                    self.get_logger().error('realtime: the goal of ~tts_action was rejected: {}'.format(text))
                    return
                time.sleep(0.1)
            if not wait(handle.get_result_async(), cancelled):
                handle.cancel_goal_async()
        return say

    def _subscribe(self, name, type_, callback, qos=10, text=None, role=None):
        entry, logged = self.topics.add(True, role or name, _type_name(type_), callback, text)
        sub = self.create_subscription(type_, name, logged, qos)
        entry['topic'] = sub.topic_name
        return sub

    def _get_param(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value


def main():
    rclpy.init()
    node = RealtimeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # normal exit on Ctrl-C/SIGINT
    finally:
        node.client.close()
        node.destroy_node()
        rclpy.try_shutdown()
