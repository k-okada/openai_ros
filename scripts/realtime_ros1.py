#!/usr/bin/env python3
"""ROS1 (rospy) wiring of realtime_node.py: parameters, topics, and the
callbacks of realtime_impl.RealtimeClient, which does the rest."""

import logging
import os

import rospy
from audio_common_msgs.msg import AudioData, AudioInfo
from speech_recognition_msgs.msg import SpeechRecognitionCandidates
from std_msgs.msg import Bool, Empty, String

import realtime_impl


class _RospyLogger:
    "Minimal .info/.warning/.error/.debug shim so realtime_impl.py never needs to know it's talking to rospy."

    def info(self, msg):
        rospy.loginfo(msg)

    def warning(self, msg):
        rospy.logwarn(msg)

    def error(self, msg):
        rospy.logerr(msg)

    def debug(self, msg):
        rospy.logdebug(msg)


def make_tts_say(action, volume):
    """say(text, cancelled) of realtime_impl.TextSpeaker by the action (sound_play/SoundRequestAction, SAY
    PLAY_ONCE, as voicevox serves) in the voice ~tts_speaker (read for each sentence, so that it can be changed at
    runtime; empty: the default of the server)."""
    import actionlib
    from sound_play.msg import SoundRequest, SoundRequestAction, SoundRequestGoal
    client = actionlib.SimpleActionClient(action, SoundRequestAction)

    def say(text, cancelled):
        while not client.wait_for_server(rospy.Duration(5.0)):
            if cancelled() or rospy.is_shutdown():
                return
            rospy.logwarn('realtime: waiting for the action {} of ~tts_action'.format(action))
        client.send_goal(SoundRequestGoal(sound_request=SoundRequest(
            sound=SoundRequest.SAY, command=SoundRequest.PLAY_ONCE, volume=volume, arg=text,
            arg2=str(rospy.get_param('~tts_speaker', '')))))
        while not client.wait_for_result(rospy.Duration(0.05)):
            if cancelled() or rospy.is_shutdown():
                client.cancel_goal()
                return
    return say


def main():
    rospy.init_node('realtime')
    p = lambda name, default: rospy.get_param('~' + name, default)
    # ~log_level (debug, info, ...), e.g. debug for the transcripts and the answers in the log
    logging.getLogger('rosout').setLevel(getattr(logging, str(p('log_level', 'info')).upper(), logging.INFO))
    pubs = {name: rospy.Publisher('~' + name, String, queue_size=100)
            for name in ('input_transcript', 'input_transcript_delta', 'output_text', 'output_text_delta')}
    pub_audio = rospy.Publisher('~output_audio', AudioData, queue_size=100)
    pub_info = rospy.Publisher('~output_audio_info', AudioInfo, queue_size=1, latch=True)
    pub_speaking = rospy.Publisher('~speaking', Bool, queue_size=1, latch=True)
    pub_interrupt = rospy.Publisher('~interrupt', Empty, queue_size=1)
    pub_info.publish(AudioInfo(channels=1, sample_rate=realtime_impl.API_RATE, sample_format='S16LE',
                               bitrate=realtime_impl.API_RATE * 16, coding_format='wave'))
    pub_speaking.publish(Bool(data=False))

    # ~expect_audio_input false: the user is heard by a speech recognizer (~speech_recognition_topic),
    # not by ~input_audio, which is not watched then
    expect_audio_input = p('expect_audio_input', True)
    barge_in = p('barge_in', True)
    logger = _RospyLogger()
    # optional: the text answer (~output_modality text) spoken by the action of sound_play's SoundRequest (e.g.
    # /voicevox/robotsound_jp of voicevox), instead of the audio of the API; empty (default) for none
    tts_action = p('tts_action', '')
    tts_say = make_tts_say(tts_action, p('tts_volume', 1.0)) if tts_action else None
    backend = p('backend', 'auto')
    key = p('key', '')
    if backend != 'llama':
        key = key or os.environ.get('OPENAI_API_KEY', '')
    client = realtime_impl.RealtimeClient(
        logger, key, backend=backend,
        model=p('model', 'gpt-realtime-2.1'), url=p('url', realtime_impl.DEFAULT_URL), voice=p('voice', 'marin'),
        instructions=p('instructions', ''), output_modalities=[p('output_modality', 'audio')],
        transcription_model=p('transcription_model', 'gpt-4o-mini-transcribe'), language=p('language', ''),
        turn_detection=p('turn_detection', 'server_vad'), input_rate=p('input_sample_rate', 16000),
        input_channels=p('input_channels', 1), playback_lead=p('playback_lead', 0.2),
        silence_warning=p('silence_warning', 10.0) if expect_audio_input else 0.0,
        vad_threshold=p('vad_threshold', 0.5),
        noise_reduction=p('noise_reduction', 'far_field'), ignore_blank=p('ignore_blank', False),
        barge_in=barge_in, echo_tail=p('echo_tail', 0.5), tts_say=tts_say, tts_max_chars=p('tts_max_chars', 40),
        on_input_transcript_delta=lambda s: pubs['input_transcript_delta'].publish(String(data=s)),
        on_input_transcript=lambda s: pubs['input_transcript'].publish(String(data=s)),
        on_output_text_delta=lambda s: pubs['output_text_delta'].publish(String(data=s)),
        on_output_text=lambda s: pubs['output_text'].publish(String(data=s)),
        on_output_audio=lambda data: pub_audio.publish(AudioData(data=data)),
        on_speaking=lambda speaking: pub_speaking.publish(Bool(data=speaking)),
        on_interrupt=lambda: pub_interrupt.publish(Empty()),
        on_error=lambda e: None)
    if not client.start_retrying(lambda: not rospy.is_shutdown()):
        return
    topics = realtime_impl.TopicLog(logger)

    def subscribe(name, type_, callback, text=None, queue_size=10, role=None):
        entry, logged = topics.add(True, role or name, type_._type, callback, text)
        sub = rospy.Subscriber(name, type_, logged, queue_size=queue_size)
        entry['topic'] = sub.resolved_name
        return sub

    sub_audio = subscribe('~input_audio', AudioData, lambda msg: client.append_audio(msg.data), queue_size=100)
    client.input_topic = '~input_audio ({})'.format(sub_audio.resolved_name)  # for the warnings
    subscribe('~input_text', String, lambda msg: client.send_text(msg.data), text=lambda msg: msg.data)
    subscribe('~cancel', Empty, lambda msg: client.cancel(), text=lambda msg: 'cancel')
    subscribe('~record', Bool, lambda msg: client.record(msg.data), text=lambda msg: str(msg.data))

    # optional: the text of a speech recognizer (speech_recognition_msgs/SpeechRecognitionCandidates, e.g.
    # ros_speech_recognition or the speech recognition of aibo-sdk) as text turns, and its interim results
    # (/interim) for barge_in, instead of the audio input; empty (default) for none
    speech_topic = p('speech_recognition_topic', '')
    if speech_topic:
        relay = realtime_impl.SpeechRelay(client, rospy.logdebug, barge_in)
        subscribe(speech_topic, SpeechRecognitionCandidates, lambda msg: relay.candidates(msg.transcript),
                  text=lambda msg: msg.transcript[0] if msg.transcript else '', role='~speech_recognition_topic')
        subscribe(speech_topic + '/interim', String, lambda msg: relay.interim(msg.data), text=lambda msg: msg.data,
                  role='~speech_recognition_topic/interim')
    for role, pub in (('~output_audio', pub_audio), ('~input_transcript', pubs['input_transcript']),
                      ('~output_text', pubs['output_text']), ('~speaking', pub_speaking),
                      ('~interrupt', pub_interrupt)):
        topics.add(False, role, pub.type, topic=pub.resolved_name)
    if tts_action:
        topics.add(False, '~tts_action', 'sound_play/SoundRequestAction', topic=rospy.resolve_name(tts_action))
    topics.log()

    wiring = realtime_impl.WiringCheck(logger, pub_audio.resolved_name,
                                       client.input_topic if expect_audio_input else None)
    rospy.Timer(rospy.Duration(5.0), lambda event: wiring(pub_audio.get_num_connections() > 0,
                                                          sub_audio.get_num_connections() > 0))
    rospy.on_shutdown(client.close)
    rospy.spin()
