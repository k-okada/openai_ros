#!/usr/bin/env python3
"""A mock of the OpenAI Realtime API (WebSocket) for the tests of
realtime_node.py, no network nor key: usage mock_realtime_server.py PORT LOG
[TEXT_AUDIO_SECONDS [TEXT_ANSWER]].

It answers like the server VAD of the API: after 0.6 s of appended audio, a
turn of the user (speech_started, speech_stopped, its transcription, and an
answer of 2 s of audio, sent at once, faster than real time, with its
transcript); 0.5 s of audio after that answer, a barge-in (speech_started)
during its playback. A text turn (conversation.item.create, response.create)
is answered in text (TEXT_ANSWER, by default テキストの答えです, in two
deltas), or, with TEXT_AUDIO_SECONDS (not 0), in audio of that length
(and its transcript), whose response.done comes after that time in real time,
or at once as cancelled by response.cancel. Each client event type (and
audio_end_ms of conversation.item.truncate, the text of
conversation.item.create, the item_id of conversation.item.delete, the
turn_detection and noise_reduction of session.update, silent or sound of
input_audio_buffer.append) is written to LOG, a line each.

When session.update turns create_response of turn_detection off (ignore_blank
of the node), the turns of the user are not answered by the server: the first
one is blank (its transcript is empty), the second one is answered as above
when the client asks for it (response.create), and there is no barge-in.
"""

import base64
import itertools
import json
import math
import struct
import sys
import threading

from websockets.sync.server import serve

RATE = 24000
ids = itertools.count()


def event(**kwargs):
    kwargs['event_id'] = 'event_{}'.format(next(ids))
    return json.dumps(kwargs)


def tone(seconds):
    return b''.join(struct.pack('<h', int(8000 * math.sin(2 * math.pi * 440 * i / RATE)))
                    for i in range(int(RATE * seconds)))


def answer(ws, response_id, item_id, text, audio_seconds, done=True):
    ws.send(event(type='response.created', response={'id': response_id, 'status': 'in_progress'}))
    if audio_seconds:
        audio = tone(audio_seconds)
        chunk = RATE * 2 // 10  # 100 ms
        for i in range(0, len(audio), chunk):
            ws.send(event(type='response.output_audio.delta', response_id=response_id, item_id=item_id,
                          output_index=0, content_index=0,
                          delta=base64.b64encode(audio[i:i + chunk]).decode('ascii')))
        for part in (text[:len(text) // 2], text[len(text) // 2:]):
            ws.send(event(type='response.output_audio_transcript.delta', response_id=response_id, item_id=item_id,
                          output_index=0, content_index=0, delta=part))
        ws.send(event(type='response.output_audio_transcript.done', response_id=response_id, item_id=item_id,
                      output_index=0, content_index=0, transcript=text))
    else:
        for part in (text[:len(text) // 2], text[len(text) // 2:]):
            ws.send(event(type='response.output_text.delta', response_id=response_id, item_id=item_id,
                          output_index=0, content_index=0, delta=part))
        ws.send(event(type='response.output_text.done', response_id=response_id, item_id=item_id,
                      output_index=0, content_index=0, text=text))
    if done:
        ws.send(event(type='response.done', response={'id': response_id, 'status': 'completed'}))


def main():
    argv = [a for a in sys.argv[1:] if ':=' not in a]  # without __name:= and __log:= of roslaunch
    port = int(argv[0])
    log = open(argv[1], 'w', buffering=1)
    text_audio_seconds = float(argv[2]) if len(argv) > 2 else 0
    text_answer = argv[3] if len(argv) > 3 else 'テキストの答えです'

    def handler(ws):
        appended = 0  # bytes of 24 kHz audio
        state = 'listening'
        mark = 0
        texts = itertools.count(2)
        pending = {}  # response_id -> Timer of its response.done, of the text turn answered in audio
        lock = threading.Lock()
        create_response = True

        def done(response_id, status):
            with lock:
                if pending.pop(response_id, None) is not None:
                    ws.send(event(type='response.done', response={'id': response_id, 'status': status}))

        for message in ws:
            e = json.loads(message)
            t = e['type']
            if t == 'conversation.item.truncate':
                t += ' {}'.format(e.get('audio_end_ms'))
            elif t == 'conversation.item.delete':
                t += ' {}'.format(e.get('item_id'))
            elif t == 'session.update':
                audio_input = e['session'].get('audio', {}).get('input', {})
                turn = audio_input.get('turn_detection') or {}
                t += ' threshold={} create_response={} interrupt_response={} noise_reduction={}'.format(
                    turn.get('threshold'), turn.get('create_response'), turn.get('interrupt_response'),
                    (audio_input.get('noise_reduction') or {}).get('type'))
                create_response = turn.get('create_response', True)
            elif t == 'input_audio_buffer.append':
                t += ' silent' if not any(base64.b64decode(e['audio'])) else ' sound'
            elif t == 'conversation.item.create':
                t += ' ' + ''.join(c.get('text', '') for c in e['item'].get('content', []))
            log.write(t + '\n')
            t = e['type']
            if t == 'session.update':
                ws.send(event(type='session.updated', session=e['session']))
            elif t == 'input_audio_buffer.append':
                appended += len(base64.b64decode(e['audio']))
                if not create_response:
                    # ignore_blank: a blank turn, then a turn answered when the client asks for it
                    if state in ('listening', 'blank') and appended >= RATE * 2 * (0.6 if state == 'listening' else 1.2):
                        item_id = 'item_in0' if state == 'listening' else 'item_in1'
                        transcript = '' if state == 'listening' else 'こんにちは'
                        ws.send(event(type='input_audio_buffer.speech_started', audio_start_ms=100, item_id=item_id))
                        ws.send(event(type='input_audio_buffer.speech_stopped', audio_end_ms=600, item_id=item_id))
                        ws.send(event(type='conversation.item.input_audio_transcription.completed', item_id=item_id,
                                      content_index=0, transcript=transcript))
                        state = 'blank' if state == 'listening' else 'waiting'
                elif state == 'listening' and appended >= RATE * 2 * 0.6:
                    ws.send(event(type='input_audio_buffer.speech_started', audio_start_ms=100, item_id='item_in1'))
                    ws.send(event(type='input_audio_buffer.speech_stopped', audio_end_ms=600, item_id='item_in1'))
                    ws.send(event(type='conversation.item.input_audio_transcription.delta', item_id='item_in1',
                                  content_index=0, delta='こんに'))
                    ws.send(event(type='conversation.item.input_audio_transcription.delta', item_id='item_in1',
                                  content_index=0, delta='ちは'))
                    ws.send(event(type='conversation.item.input_audio_transcription.completed', item_id='item_in1',
                                  content_index=0, transcript='こんにちは'))
                    answer(ws, 'resp_1', 'item_out1', 'こんにちは、何かお手伝いできますか？', 2.0)
                    state = 'answered'
                    mark = appended
                elif state == 'answered' and appended - mark >= RATE * 2 * 0.5:
                    # barge-in during the playback of the answer
                    ws.send(event(type='input_audio_buffer.speech_started', audio_start_ms=1200, item_id='item_in2'))
                    state = 'interrupted'
            elif t == 'response.create' and state == 'waiting':
                answer(ws, 'resp_1', 'item_out1', 'こんにちは、何かお手伝いできますか？', 2.0)
                state = 'answered'
            elif t == 'response.create':
                n = next(texts)
                response_id = 'resp_{}'.format(n)
                if text_audio_seconds:
                    timer = threading.Timer(text_audio_seconds, done, (response_id, 'completed'))
                    with lock:
                        pending[response_id] = timer
                        answer(ws, response_id, 'item_out{}'.format(n), text_answer, text_audio_seconds,
                               done=False)
                    timer.start()
                else:
                    answer(ws, response_id, 'item_out{}'.format(n), text_answer, 0)
            elif t == 'response.cancel':
                for response_id in list(pending):
                    pending[response_id].cancel()
                    done(response_id, 'cancelled')

    with serve(handler, '127.0.0.1', port) as server:
        server.serve_forever()


if __name__ == '__main__':
    main()
