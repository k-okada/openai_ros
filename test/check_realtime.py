#!/usr/bin/env python3
"""The check of realtime_node.py against mock_realtime_server.py, for ROS1
(test_realtime.test) and ROS2 (test_realtime_launch_test.py): publishes 16 kHz
"microphone" audio in real time and a text turn, and checks the topics of the
node and the client events the mock received (its LOG, the first argument).
Exits 0 when all pass, 1 otherwise (ROS2), or runs as a unittest (ROS1).

MODE (the second argument, or ~mode): default, or ignore_blank for the node
run with ignore_blank:=true barge_in:=false vad_threshold:=0.8: the blank turn
of the mock is deleted and not answered, the other one is answered when the
node asks for it, and the microphone (a tone then) is sent as silence while
the answer is played."""

import math
import os
import re
import struct
import sys
import threading
import time
import unittest

ROS_VERSION = int(os.environ.get('ROS_VERSION', '1'))
BYTES_PER_SEC = 24000 * 2  # the output audio of the node
# seconds after the interrupt during which the audio published before it may still arrive
IN_FLIGHT = 0.3


class Recorder(object):

    def __init__(self):
        self.lock = threading.Lock()
        self.strings = {}  # topic -> [str]
        self.speaking = []  # [(time, bool)]
        self.audio = []  # [(time, bytes)]
        self.interrupts = []  # [time]
        self.warnings = []  # [str] of the warnings of the node (rosout)

    def string(self, name, data):
        with self.lock:
            self.strings.setdefault(name, []).append(data)


def run_check(recorder, publish_audio, publish_text, log_path, wait, mode='default'):
    "The checks, ROS-agnostic: returns a list of the failures."
    if mode == 'ignore_blank':
        return run_check_ignore_blank(recorder, publish_audio, publish_text, log_path, wait)
    failures = []
    stop = threading.Event()
    start = time.time()

    def mic():
        # 20 ms of 16 kHz S16LE silence (the mock counts the bytes, it has no VAD)
        # on the clock, not by sleeps, so that a slow loop catches up as a real microphone would not fall behind
        frame = b'\0\0' * 320
        start = time.time()
        sent = 0
        while not stop.is_set():
            while sent * 0.02 < time.time() - start:
                publish_audio(frame)
                sent += 1
            time.sleep(0.005)

    thread = threading.Thread(target=mic, daemon=True)
    thread.start()
    try:
        if not wait(lambda: recorder.interrupts, 30):
            failures.append('no ~interrupt (barge-in) within 30 s')
        time.sleep(1.0)
        publish_text('テスト')
        if not wait(lambda: 'テキストの答えです' in recorder.strings.get('output_text', []), 15):
            failures.append('no ~output_text of the text turn: {}'.format(recorder.strings.get('output_text')))
        # the "microphone" is silent: the node warns about it after its ~silence_warning (2 s in the tests)
        if not wait(lambda: any('silent' in w for w in recorder.warnings), max(0.0, start + 10 - time.time())):
            failures.append('no warning of the silent input audio: {}'.format(recorder.warnings))
    finally:
        stop.set()
    # the "microphone" stopped: the node warns that no input audio comes, after its ~silence_warning (2 s)
    if not wait(lambda: any('no input audio' in w for w in recorder.warnings), 6):
        failures.append('no warning of no input audio after the microphone stopped: {}'.format(recorder.warnings))

    s = recorder.strings
    if ''.join(s.get('input_transcript_delta', [])) != 'こんにちは':
        failures.append('~input_transcript_delta: {}'.format(s.get('input_transcript_delta')))
    if s.get('input_transcript') != ['こんにちは']:
        failures.append('~input_transcript: {}'.format(s.get('input_transcript')))
    if 'こんにちは、何かお手伝いできますか？' not in s.get('output_text', []):
        failures.append('~output_text of the spoken turn: {}'.format(s.get('output_text')))
    if 'こんにちは、何かお手伝いできますか？' not in ''.join(s.get('output_text_delta', [])):
        failures.append('~output_text_delta: {}'.format(s.get('output_text_delta')))
    if not recorder.audio:
        failures.append('no ~output_audio')
    elif recorder.interrupts:
        # paced in real time: when interrupted, the published audio is at most playback_lead (0.2 s) ahead of
        # the time since its first chunk, and nothing of the 2 s answer comes after the interrupt
        t0 = recorder.audio[0][0]
        ti = recorder.interrupts[0]
        before = sum(len(d) for t, d in recorder.audio if t <= ti) / float(BYTES_PER_SEC)
        # ~output_audio and ~interrupt are different topics, whose order of arrival is not kept (ROS2): the audio
        # published just before the interrupt may arrive just after it, so only what arrives later counts
        after = sum(len(d) for t, d in recorder.audio if t > ti + IN_FLIGHT) / float(BYTES_PER_SEC)
        if before > (ti - t0) + 0.2 + 0.1:
            failures.append('~output_audio not paced: {:.2f} s published in {:.2f} s'.format(before, ti - t0))
        if after > 0.05:
            failures.append('~output_audio {:.1f} s after the interrupt: {:.2f} s'.format(IN_FLIGHT, after))
        if before >= 2.0:
            failures.append('the whole answer was published before the barge-in ({:.2f} s)'.format(before))
    if not any(v for _, v in recorder.speaking) or recorder.speaking[-1][1]:
        failures.append('~speaking: {}'.format([v for _, v in recorder.speaking]))

    events = [line.split() for line in open(log_path)]
    types = [e[0] for e in events]
    sessions = [' '.join(e[1:]) for e in events if e[0] == 'session.update']
    if sessions != ['threshold=0.5 create_response=None interrupt_response=None noise_reduction=far_field']:
        failures.append('session.update: {}'.format(sessions))
    for t in ('session.update', 'input_audio_buffer.append', 'conversation.item.truncate', 'conversation.item.create',
              'response.create'):
        if t not in types:
            failures.append('the mock did not receive {}'.format(t))
    truncates = [int(e[1]) for e in events if e[0] == 'conversation.item.truncate']
    if truncates and not 0 < truncates[0] < 2000:
        failures.append('audio_end_ms of conversation.item.truncate: {}'.format(truncates[0]))
    return failures


def mic_thread(publish_audio, frame, stop):
    "publish the 20 ms frame of 16 kHz S16LE on the clock until stop is set"
    def run():
        start = time.time()
        sent = 0
        while not stop.is_set():
            while sent * 0.02 < time.time() - start:
                publish_audio(frame)
                sent += 1
            time.sleep(0.005)
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    return thread


def run_check_ignore_blank(recorder, publish_audio, publish_text, log_path, wait):
    failures = []
    stop = threading.Event()
    # a tone, which barge_in:=false sends as silence while the answer is played
    mic_thread(publish_audio, b''.join(struct.pack('<h', int(3000 * math.sin(2 * math.pi * 440 * i / 16000)))
                                       for i in range(320)), stop)
    try:
        if not wait(lambda: 'こんにちは、何かお手伝いできますか？' in recorder.strings.get('output_text', []), 30):
            failures.append('no ~output_text of the spoken turn: {}'.format(recorder.strings.get('output_text')))
        # the answer (2 s) is played, and the microphone is sent again after it
        if not wait(lambda: any(v for _, v in recorder.speaking) and not recorder.speaking[-1][1], 10):
            failures.append('~speaking: {}'.format([v for _, v in recorder.speaking]))
        time.sleep(1.5)
        publish_text('テスト')
        if not wait(lambda: 'テキストの答えです' in recorder.strings.get('output_text', []), 15):
            failures.append('no ~output_text of the text turn: {}'.format(recorder.strings.get('output_text')))
    finally:
        stop.set()

    s = recorder.strings
    if s.get('input_transcript') != ['こんにちは']:
        failures.append('~input_transcript (without the blank one): {}'.format(s.get('input_transcript')))
    if recorder.interrupts:
        failures.append('~interrupt without a barge-in: {}'.format(len(recorder.interrupts)))
    lines = [line.split() for line in open(log_path)]
    sessions = [' '.join(e[1:]) for e in lines if e[0] == 'session.update']
    if sessions != ['threshold=0.8 create_response=False interrupt_response=False noise_reduction=far_field']:
        failures.append('session.update: {}'.format(sessions))
    if ['conversation.item.delete', 'item_in0'] not in lines:
        failures.append('the blank turn was not deleted (conversation.item.delete item_in0)')
    # response.create: one for the spoken turn, one for the text turn, none for the blank one
    creates = sum(1 for e in lines if e[0] == 'response.create')
    if creates != 2:
        failures.append('response.create {} times, not 2'.format(creates))
    appends = ''.join('s' if e[1] == 'sound' else '0' for e in lines if e[0] == 'input_audio_buffer.append')
    # sound, then silence while the answer is played (2 s, about 100 appends), then sound again
    if not re.search(r's0{50,}s', appends):
        failures.append('the microphone was not silenced while the answer was played: {}'.format(appends))
    return failures


def ros1_main():
    import rospy
    import rostest
    from audio_common_msgs.msg import AudioData
    from rosgraph_msgs.msg import Log
    from std_msgs.msg import Bool, Empty, String

    class TestRealtime(unittest.TestCase):

        def test_realtime(self):
            rospy.init_node('check_realtime')
            r = Recorder()
            for name in ('input_transcript', 'input_transcript_delta', 'output_text', 'output_text_delta'):
                rospy.Subscriber('/realtime/' + name, String, lambda m, n=name: r.string(n, m.data))
            rospy.Subscriber('/realtime/speaking', Bool, lambda m: r.speaking.append((time.time(), m.data)))
            sub_audio = rospy.Subscriber('/realtime/output_audio', AudioData,
                                         lambda m: r.audio.append((time.time(), m.data)))
            rospy.Subscriber('/realtime/interrupt', Empty, lambda m: r.interrupts.append(time.time()))
            rospy.Subscriber('/rosout', Log,
                             lambda m: r.warnings.append(m.msg) if m.name == '/realtime' and m.level == Log.WARN
                             else None)
            pub_audio = rospy.Publisher('/audio', AudioData, queue_size=100)
            pub_text = rospy.Publisher('/realtime/input_text', String, queue_size=1)

            def wait(cond, timeout):
                end = time.time() + timeout
                while not rospy.is_shutdown() and time.time() < end:
                    if cond():
                        return True
                    time.sleep(0.05)
                return cond()

            # also connected to ~output_audio before the turn, so that its first chunks are timed when they come
            self.assertTrue(wait(lambda: pub_audio.get_num_connections() > 0 and pub_text.get_num_connections() > 0
                                 and sub_audio.get_num_connections() > 0, 60), 'realtime_node.py did not subscribe')
            failures = run_check(r, lambda d: pub_audio.publish(AudioData(data=d)),
                                 lambda s: pub_text.publish(String(data=s)), rospy.get_param('~log'), wait,
                                 rospy.get_param('~mode', 'default'))
            self.assertEqual(failures, [])

    rostest.rosrun('openai_ros', 'check_realtime', TestRealtime)


def ros2_main():
    import rclpy
    from audio_common_msgs.msg import AudioData
    from rcl_interfaces.msg import Log
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool, Empty, String

    rclpy.init()
    node = rclpy.create_node('check_realtime')
    r = Recorder()
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for name in ('input_transcript', 'input_transcript_delta', 'output_text', 'output_text_delta'):
        node.create_subscription(String, '/realtime/' + name, lambda m, n=name: r.string(n, m.data), 100)
    node.create_subscription(Bool, '/realtime/speaking', lambda m: r.speaking.append((time.time(), m.data)), latched)
    sub_audio = node.create_subscription(AudioData, '/realtime/output_audio',
                                         lambda m: r.audio.append((time.time(), bytes(m.data))), 100)
    node.create_subscription(Empty, '/realtime/interrupt', lambda m: r.interrupts.append(time.time()), 10)
    node.create_subscription(Log, '/rosout', lambda m: r.warnings.append(m.msg)
                             if m.name == 'realtime' and m.level == Log.WARN else None, 100)
    pub_audio = node.create_publisher(AudioData, '/audio', 100)
    pub_text = node.create_publisher(String, '/realtime/input_text', 1)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    def wait(cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if cond():
                return True
            time.sleep(0.05)
        return cond()

    # also matched with ~output_audio before the turn: a late match delivered its first chunks in a burst, which
    # looked unpaced (0.78 s in 0.02 s)
    if not wait(lambda: pub_audio.get_subscription_count() > 0 and pub_text.get_subscription_count() > 0
                and sub_audio.get_publisher_count() > 0, 60):
        print('realtime_node.py did not subscribe', flush=True)
        return 1
    failures = run_check(r, lambda d: pub_audio.publish(AudioData(data=d)),
                         lambda s: pub_text.publish(String(data=s)), sys.argv[1], wait,
                         sys.argv[2] if len(sys.argv) > 2 else 'default')
    for f in failures:
        print('FAIL: ' + f, flush=True)
    print('PASS' if not failures else 'FAILED', flush=True)
    executor.shutdown()
    rclpy.try_shutdown()
    return 1 if failures else 0


if __name__ == '__main__':
    if ROS_VERSION == 2:
        sys.exit(ros2_main())
    else:
        ros1_main()
