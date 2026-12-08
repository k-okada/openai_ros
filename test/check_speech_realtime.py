#!/usr/bin/env python3
"""The check of ~speech_recognition_topic and ~cancel of realtime_node.py against
mock_realtime_server.py (TEXT_AUDIO_SECONDS 3), for ROS1
(test_speech_realtime.test) and ROS2 (test_speech_realtime_launch_test.py):
publishes the results of a speech recognizer as ros_speech_recognition does
(/speech_to_text, /speech_to_text/interim) and checks the topics of the node
and the client events the mock received (its LOG, the first argument). Exits 0
when all pass, 1 otherwise (ROS2), or runs as a unittest (ROS1)."""

import os
import sys
import time
import unittest

from check_realtime import BYTES_PER_SEC, IN_FLIGHT, Recorder

ROS_VERSION = int(os.environ.get('ROS_VERSION', '1'))
ANSWER = 3.0  # seconds of the audio answer of the mock to a text turn


def run_check(recorder, publish_candidates, publish_interim, log_path, wait):
    "The checks, ROS-agnostic: returns a list of the failures."
    failures = []
    # the user speaks while nothing is spoken: no barge-in
    publish_interim('散歩に')
    time.sleep(1.0)
    if recorder.interrupts:
        failures.append('~interrupt by an interim text while not speaking')
    publish_candidates(['  散歩に行きましょう  ', '散歩に行きます'])
    if not wait(lambda: recorder.audio and any(v for _, v in recorder.speaking), 15):
        failures.append('no ~output_audio nor ~speaking of the answer to the recognized text')
        return failures
    time.sleep(0.5)
    # the user speaks during the answer: barge-in, once
    publish_interim('止まって')
    publish_interim('止まってください')
    if not wait(lambda: recorder.interrupts, 5):
        failures.append('no ~interrupt by an interim text while speaking')
    time.sleep(1.0)
    publish_candidates(['  '])
    publish_candidates([])
    if not wait(lambda: 'テキストの答えです' in recorder.strings.get('output_text', []), 5):
        failures.append('no ~output_text of the answer: {}'.format(recorder.strings.get('output_text')))
    time.sleep(1.0)

    if recorder.interrupts:
        ti = recorder.interrupts[0]
        before = sum(len(d) for t, d in recorder.audio if t <= ti) / float(BYTES_PER_SEC)
        after = sum(len(d) for t, d in recorder.audio if t > ti + IN_FLIGHT) / float(BYTES_PER_SEC)
        if after > 0.05:
            failures.append('~output_audio {:.1f} s after the interrupt: {:.2f} s'.format(IN_FLIGHT, after))
        if before >= ANSWER:
            failures.append('the whole answer was published before the barge-in ({:.2f} s)'.format(before))
    if len(recorder.interrupts) != 1:
        failures.append('~interrupt: {} times'.format(len(recorder.interrupts)))
    if not recorder.speaking or recorder.speaking[-1][1]:
        failures.append('~speaking: {}'.format([v for _, v in recorder.speaking]))

    events = [line.rstrip('\n').split(' ', 1) for line in open(log_path)]
    creates = [e[1] for e in events if e[0] == 'conversation.item.create']
    if creates != ['散歩に行きましょう']:
        failures.append('the text turns the mock received: {}'.format(creates))
    cancels = [e for e in events if e[0] == 'response.cancel']
    if len(cancels) != 1:
        failures.append('the mock received response.cancel {} times'.format(len(cancels)))
    truncates = [int(e[1]) for e in events if e[0] == 'conversation.item.truncate']
    if len(truncates) != 1 or not 0 < truncates[0] < ANSWER * 1000:
        failures.append('audio_end_ms of conversation.item.truncate: {}'.format(truncates))
    return failures


def ros1_main():
    import rospy
    import rostest
    from audio_common_msgs.msg import AudioData
    from speech_recognition_msgs.msg import SpeechRecognitionCandidates
    from std_msgs.msg import Bool, Empty, String

    class TestSpeechRealtime(unittest.TestCase):

        def test_speech_realtime(self):
            rospy.init_node('check_speech_realtime')
            r = Recorder()
            rospy.Subscriber('/realtime/output_text', String, lambda m: r.string('output_text', m.data))
            rospy.Subscriber('/realtime/speaking', Bool, lambda m: r.speaking.append((time.time(), m.data)))
            sub_audio = rospy.Subscriber('/realtime/output_audio', AudioData,
                                         lambda m: r.audio.append((time.time(), m.data)))
            rospy.Subscriber('/realtime/interrupt', Empty, lambda m: r.interrupts.append(time.time()))
            pub_candidates = rospy.Publisher('/speech_to_text', SpeechRecognitionCandidates, queue_size=10)
            pub_interim = rospy.Publisher('/speech_to_text/interim', String, queue_size=10)

            def wait(cond, timeout):
                end = time.time() + timeout
                while not rospy.is_shutdown() and time.time() < end:
                    if cond():
                        return True
                    time.sleep(0.05)
                return cond()

            self.assertTrue(wait(lambda: pub_candidates.get_num_connections() > 0
                                 and pub_interim.get_num_connections() > 0
                                 and sub_audio.get_num_connections() > 0, 60), 'the nodes did not subscribe')
            time.sleep(2.0)  # the recognition to realtime_node.py
            failures = run_check(r, lambda ts: pub_candidates.publish(SpeechRecognitionCandidates(transcript=ts)),
                                 lambda s: pub_interim.publish(String(data=s)), rospy.get_param('~log'), wait)
            self.assertEqual(failures, [])

    rostest.rosrun('openai_ros', 'check_speech_realtime', TestSpeechRealtime)


def ros2_main():
    import threading

    import rclpy
    from audio_common_msgs.msg import AudioData
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from speech_recognition_msgs.msg import SpeechRecognitionCandidates
    from std_msgs.msg import Bool, Empty, String

    rclpy.init()
    node = rclpy.create_node('check_speech_realtime')
    r = Recorder()
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/realtime/output_text', lambda m: r.string('output_text', m.data), 100)
    node.create_subscription(Bool, '/realtime/speaking', lambda m: r.speaking.append((time.time(), m.data)), latched)
    sub_audio = node.create_subscription(AudioData, '/realtime/output_audio',
                                         lambda m: r.audio.append((time.time(), bytes(m.data))), 100)
    node.create_subscription(Empty, '/realtime/interrupt', lambda m: r.interrupts.append(time.time()), 10)
    pub_candidates = node.create_publisher(SpeechRecognitionCandidates, '/speech_to_text', 10)
    pub_interim = node.create_publisher(String, '/speech_to_text/interim', 10)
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

    if not wait(lambda: pub_candidates.get_subscription_count() > 0 and pub_interim.get_subscription_count() > 0
                and sub_audio.get_publisher_count() > 0, 60):
        print('the nodes did not subscribe', flush=True)
        return 1
    time.sleep(2.0)  # the recognition to realtime_node.py
    failures = run_check(r, lambda ts: pub_candidates.publish(SpeechRecognitionCandidates(transcript=ts)),
                         lambda s: pub_interim.publish(String(data=s)), sys.argv[1], wait)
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
