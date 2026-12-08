#!/usr/bin/env python3
"""ROS2 (rclpy) wiring of realtime_node.py: parameters, topics, and the
callbacks of realtime_impl.RealtimeClient, which does the rest."""

import os

import rclpy
import rclpy.logging
from audio_common_msgs.msg import AudioData, AudioInfo
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from speech_recognition_msgs.msg import SpeechRecognitionCandidates
from std_msgs.msg import Bool, Empty, String

import realtime_impl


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
        self.client = realtime_impl.RealtimeClient(
            self.get_logger(), p('key', '') or os.environ.get('OPENAI_API_KEY', ''),
            model=p('model', 'gpt-realtime-2.1'), url=p('url', realtime_impl.DEFAULT_URL), voice=p('voice', 'marin'),
            instructions=p('instructions', ''), output_modalities=[p('output_modality', 'audio')],
            transcription_model=p('transcription_model', 'gpt-4o-mini-transcribe'), language=p('language', ''),
            turn_detection=p('turn_detection', 'server_vad'), input_rate=p('input_sample_rate', 16000),
            input_channels=p('input_channels', 1), playback_lead=p('playback_lead', 0.2),
            silence_warning=silence_warning if expect_audio_input else 0.0, vad_threshold=p('vad_threshold', 0.5),
            noise_reduction=p('noise_reduction', 'far_field'), ignore_blank=p('ignore_blank', False),
            barge_in=barge_in, echo_tail=p('echo_tail', 0.5),
            on_input_transcript_delta=lambda s: self.pubs['input_transcript_delta'].publish(String(data=s)),
            on_input_transcript=lambda s: self.pubs['input_transcript'].publish(String(data=s)),
            on_output_text_delta=lambda s: self.pubs['output_text_delta'].publish(String(data=s)),
            on_output_text=lambda s: self.pubs['output_text'].publish(String(data=s)),
            on_output_audio=lambda data: self.pub_audio.publish(AudioData(data=data)),
            on_speaking=lambda speaking: self.pub_speaking.publish(Bool(data=speaking)),
            on_interrupt=lambda: self.pub_interrupt.publish(Empty()),
            on_error=lambda e: None)
        self.client.start_retrying(rclpy.ok)
        self.sub_input_audio = self.create_subscription(
            AudioData, '~/input_audio', lambda msg: self.client.append_audio(bytes(msg.data)), 100)
        self.client.input_topic = '~/input_audio ({})'.format(self.sub_input_audio.topic_name)  # for the warnings
        self.create_subscription(String, '~/input_text', lambda msg: self.client.send_text(msg.data), 10)
        self.create_subscription(Empty, '~/cancel', lambda msg: self.client.cancel(), 1)

        # optional: the text of a speech recognizer (speech_recognition_msgs/SpeechRecognitionCandidates, e.g.
        # ros_speech_recognition or the speech recognition of aibo-sdk) as text turns, and its interim results
        # (/interim) for barge_in, instead of the audio input; empty (default) for none
        speech_topic = p('speech_recognition_topic', '')
        if speech_topic:
            self._speech_relay = realtime_impl.SpeechRelay(self.client, self.get_logger().debug, barge_in)
            self.create_subscription(
                SpeechRecognitionCandidates, speech_topic,
                lambda msg: self._speech_relay.candidates(list(msg.transcript)), 10)
            self.create_subscription(
                String, speech_topic + '/interim', lambda msg: self._speech_relay.interim(msg.data), 10)

        self.wiring = realtime_impl.WiringCheck(
            self.get_logger(), self.pub_audio.topic_name,
            self.client.input_topic if expect_audio_input else None)
        self.create_timer(5.0, lambda: self.wiring(
            self.pub_audio.get_subscription_count() > 0,
            self.count_publishers(self.sub_input_audio.topic_name) > 0))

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
