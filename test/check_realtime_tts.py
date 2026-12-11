#!/usr/bin/env python3
"""The check of ~tts_action of realtime_node.py (~output_modality text, the
text answer read aloud by an action of sound_play's SoundRequest, as
realtime.launch speech_synthesis:=voicevox does) with
~speech_recognition_topic against mock_realtime_server.py (answering ANSWER
in text), for ROS1 (test_realtime_tts.test) and ROS2
(test_realtime_tts_launch_test.py): serves a fake action of the speech
synthesizer on /fake_tts, which takes GOAL_SECONDS to speak a goal,
publishes the results of a speech recognizer as ros_speech_recognition does,
and checks the goals, ~speaking, ~interrupt, and the client events the mock
received (its LOG, the first argument). Exits 0 when all pass, 1 otherwise
(ROS2), or runs as a unittest (ROS1)."""

import os
import sys
import threading
import time
import unittest

ROS_VERSION = int(os.environ.get('ROS_VERSION', '1'))
ANSWER = 'こんにちは。散歩に行きましょう！いい天気ですね。'  # the mock sends it in two deltas
SENTENCES = ['こんにちは。', '散歩に行きましょう！', 'いい天気ですね。']
GOAL_SECONDS = 1.0


class FakeTTS(object):
    "What the fake action was asked: goals [{'text', 'start', 'end', 'status'}], and the topics of the node."

    def __init__(self):
        self.lock = threading.Lock()
        self.goals = []
        self.speaking = []  # [(time, bool)] of ~speaking
        self.interrupts = []  # [time] of ~interrupt

    def execute(self, text, cancel_requested):
        "Speak text for GOAL_SECONDS, or until cancel_requested(): True when spoken."
        goal = {'text': text, 'start': time.time(), 'end': None, 'status': None}
        with self.lock:
            self.goals.append(goal)
        end = time.time() + GOAL_SECONDS
        while time.time() < end:
            if cancel_requested():
                goal['status'] = 'preempted'
                break
            time.sleep(0.02)
        else:
            goal['status'] = 'succeeded'
        goal['end'] = time.time()
        return goal['status'] == 'succeeded'


def run_check(tts, publish_candidates, publish_interim, log_path, wait):
    "The checks, ROS-agnostic: returns a list of the failures."
    failures = []
    # the user speaks while nothing is spoken: nothing to stop
    publish_interim('散歩')
    time.sleep(0.5)
    publish_candidates(['散歩に行きたい'])
    if not wait(lambda: tts.goals, 15):
        failures.append('no goal of ~tts_action for the answer')
        return failures
    if tts.goals[0]['text'] != SENTENCES[0]:
        failures.append('the first goal: {}'.format(tts.goals[0]['text']))
    if not any(v for _, v in tts.speaking):
        failures.append('no ~speaking true while the answer is read aloud')
    if tts.interrupts:
        failures.append('~interrupt by an interim text while not speaking')
    time.sleep(0.3)
    # the user speaks during the answer: barge-in, the goal is cancelled and the rest of the answer dropped
    publish_interim('止まって')
    publish_interim('止まってください')
    if not wait(lambda: tts.goals[0]['status'] == 'preempted', 5):
        failures.append('the first goal was not cancelled by the barge-in: {}'.format(tts.goals[0]['status']))
    time.sleep(2.0)
    if len(tts.goals) != 1:
        failures.append('goals after the barge-in: {}'.format([g['text'] for g in tts.goals[1:]]))
    if len(tts.interrupts) != 1:
        failures.append('~interrupt: {} times'.format(len(tts.interrupts)))
    if not tts.speaking or tts.speaking[-1][1]:
        failures.append('~speaking after the barge-in: {}'.format([v for _, v in tts.speaking]))

    # the next turn of the user is answered again, a sentence at a time, one after another
    n = len(tts.goals)
    publish_candidates(['もう一度'])
    if not wait(lambda: len(tts.goals) >= n + 3 and all(g['end'] for g in tts.goals)
                and tts.speaking and not tts.speaking[-1][1], 20):
        failures.append('the goals of the second answer: {}'.format([g['text'] for g in tts.goals[n:]]))
    goals = tts.goals[n:]
    if [g['text'] for g in goals] != SENTENCES:
        failures.append('the sentences of the second answer: {}'.format([g['text'] for g in goals]))
    if any(g['status'] != 'succeeded' for g in goals):
        failures.append('the goals of the second answer: {}'.format([g['status'] for g in goals]))
    for a, b in zip(goals, goals[1:]):
        if b['start'] < a['end'] - 0.05:
            failures.append('the goals overlap: {} and {}'.format(a['text'], b['text']))
    speaking = [v for t, v in tts.speaking if t >= goals[0]['start'] - 1.0] if goals else []
    if speaking != [True, False]:
        failures.append('~speaking during the second answer: {}'.format(speaking))

    events = [line.rstrip('\n').split(' ', 1) for line in open(log_path)]
    creates = [e[1] for e in events if e[0] == 'conversation.item.create']
    if creates != ['散歩に行きたい', 'もう一度']:
        failures.append('the text turns the mock received: {}'.format(creates))
    if [e for e in events if e[0] == 'conversation.item.truncate']:
        failures.append('conversation.item.truncate of a text answer')
    return failures


def wait_for(cond, timeout, ok=lambda: True):
    end = time.time() + timeout
    while ok() and time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return cond()


def ros1_main():
    import actionlib
    import rospy
    import rostest
    from sound_play.msg import SoundRequestAction, SoundRequestResult
    from speech_recognition_msgs.msg import SpeechRecognitionCandidates
    from std_msgs.msg import Bool, Empty, String

    class TestRealtimeTTS(unittest.TestCase):

        def test_realtime_tts(self):
            rospy.init_node('check_realtime_tts')
            tts = FakeTTS()

            def execute(goal):
                if tts.execute(goal.sound_request.arg, server.is_preempt_requested):
                    server.set_succeeded(SoundRequestResult())
                else:
                    server.set_preempted(SoundRequestResult())

            server = actionlib.SimpleActionServer('/fake_tts', SoundRequestAction, execute_cb=execute,
                                                  auto_start=False)
            server.start()
            rospy.Subscriber('/realtime/speaking', Bool, lambda m: tts.speaking.append((time.time(), m.data)))
            rospy.Subscriber('/realtime/interrupt', Empty, lambda m: tts.interrupts.append(time.time()))
            pub_candidates = rospy.Publisher('/speech_to_text', SpeechRecognitionCandidates, queue_size=10)
            pub_interim = rospy.Publisher('/speech_to_text/interim', String, queue_size=10)
            wait = lambda cond, timeout: wait_for(cond, timeout, lambda: not rospy.is_shutdown())
            self.assertTrue(wait(lambda: pub_candidates.get_num_connections() > 0
                                 and pub_interim.get_num_connections() > 0, 60), 'the node did not subscribe')
            time.sleep(2.0)  # the node is connected to the mock when it subscribes
            failures = run_check(tts, lambda ts: pub_candidates.publish(SpeechRecognitionCandidates(transcript=ts)),
                                 lambda s: pub_interim.publish(String(data=s)), rospy.get_param('~log'), wait)
            self.assertEqual(failures, [])

    rostest.rosrun('openai_ros', 'check_realtime_tts', TestRealtimeTTS)


def ros2_main():
    import rclpy
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sound_play_msgs.action import SoundRequest as SoundRequestAction
    from speech_recognition_msgs.msg import SpeechRecognitionCandidates
    from std_msgs.msg import Bool, Empty, String

    rclpy.init()
    node = rclpy.create_node('check_realtime_tts')
    tts = FakeTTS()

    def execute(handle):
        if tts.execute(handle.request.sound_request.arg, lambda: handle.is_cancel_requested):
            handle.succeed()
        else:
            handle.canceled()
        return SoundRequestAction.Result()

    ActionServer(node, SoundRequestAction, '/fake_tts', execute,
                 cancel_callback=lambda handle: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup())
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Bool, '/realtime/speaking', lambda m: tts.speaking.append((time.time(), m.data)),
                             latched)
    node.create_subscription(Empty, '/realtime/interrupt', lambda m: tts.interrupts.append(time.time()), 10)
    pub_candidates = node.create_publisher(SpeechRecognitionCandidates, '/speech_to_text', 10)
    pub_interim = node.create_publisher(String, '/speech_to_text/interim', 10)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    if not wait_for(lambda: pub_candidates.get_subscription_count() > 0
                    and pub_interim.get_subscription_count() > 0, 60):
        print('the node did not subscribe', flush=True)
        return 1
    time.sleep(2.0)  # the node is connected to the mock when it subscribes
    failures = run_check(tts, lambda ts: pub_candidates.publish(SpeechRecognitionCandidates(transcript=ts)),
                         lambda s: pub_interim.publish(String(data=s)), sys.argv[1], wait_for)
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
