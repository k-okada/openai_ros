"""ROS-independent provider and realtime protocol regression tests."""

import array
import base64
import json
import logging
import queue
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from websockets.sync.server import serve

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import impl
import realtime_impl


class ProviderTests(unittest.TestCase):
    def client(self, backend='llama', **kwargs):
        client = realtime_impl.RealtimeClient(
            logging.getLogger('test'), '', backend=backend, url='ws://localhost:8080/v1/realtime',
            input_rate=24000, silence_warning=0, **kwargs)
        client.ws = Mock()
        client.running = True
        return client

    def test_chat_provider_selection(self):
        for backend, url, expected in (
                ('auto', '', 'OpenAI'),
                ('auto', 'https://resource.openai.azure.com', 'AzureOpenAI'),
                ('azure', 'https://custom.example', 'AzureOpenAI'),
                ('llama', 'http://localhost:8080/v1', 'OpenAI')):
            with self.subTest(backend=backend, url=url), \
                    patch.object(impl, 'OpenAI') as openai, patch.object(impl, 'AzureOpenAI') as azure:
                constructor = openai if expected == 'OpenAI' else azure
                constructor.return_value.models.list.return_value = [Mock(id='test-model')]
                self.assertTrue(impl.setup(logging.getLogger('test'), backend, url, model_='test-model'))
                constructor.assert_called_once()
                if backend == 'llama':
                    self.assertEqual(constructor.call_args.kwargs['base_url'], url)
                    self.assertEqual(constructor.call_args.kwargs['api_key'], 'not-needed-for-local-llama-cpp')

    def test_chat_key_falls_back_to_openai_api_key(self):
        for backend, url, constructor_name, expected in (
                ('auto', '', 'OpenAI', 'env-key'),
                ('auto', 'https://resource.openai.azure.com', 'AzureOpenAI', 'env-key'),
                ('llama', 'http://localhost:8080/v1', 'OpenAI', 'not-needed-for-local-llama-cpp')):
            with self.subTest(backend=backend, url=url), \
                    patch.dict(impl.os.environ, {'OPENAI_API_KEY': 'env-key'}), \
                    patch.object(impl, 'OpenAI') as openai, patch.object(impl, 'AzureOpenAI') as azure:
                constructor = openai if constructor_name == 'OpenAI' else azure
                constructor.return_value.models.list.return_value = [Mock(id='test-model')]
                self.assertTrue(impl.setup(logging.getLogger('test'), backend, url, model_='test-model'))
                self.assertEqual(constructor.call_args.kwargs['api_key'], expected)

    def test_azure_requires_url(self):
        with patch.object(impl, 'AzureOpenAI') as azure:
            self.assertFalse(impl.setup(logging.getLogger('test'), 'azure', '', model_='test-model'))
            azure.assert_not_called()
        with self.assertRaises(ValueError):
            realtime_impl.RealtimeClient(logging.getLogger('test'), 'key', backend='azure', silence_warning=0)

    def test_realtime_authentication(self):
        for backend, url, key, expected in (
                ('auto', realtime_impl.DEFAULT_URL, 'test-key', {'Authorization': 'Bearer test-key'}),
                ('auto', 'wss://resource.openai.azure.com/openai/v1/realtime', 'test-key', {'api-key': 'test-key'}),
                ('azure', 'wss://custom.example/realtime', 'test-key', {'api-key': 'test-key'}),
                ('llama', 'ws://localhost:8080/v1/realtime', '', {}),
                ('llama', 'ws://localhost:8080/v1/realtime', 'test-key', {'Authorization': 'Bearer test-key'})):
            with self.subTest(backend=backend, url=url), \
                    patch.object(realtime_impl, 'connect') as connect, \
                    patch.object(realtime_impl.threading, 'Thread'):
                client = realtime_impl.RealtimeClient(logging.getLogger('test'), key, backend=backend,
                                                      url=url, silence_warning=0)
                client.start()
                self.assertEqual(connect.call_args.kwargs['additional_headers'], expected)

    def test_manual_audio_turn(self):
        client = self.client()
        events = []
        client.send = events.append
        pcm = array.array('h', [1000] * 480).tobytes()
        client.append_audio(pcm)
        self.assertEqual(events, [])
        client.record(True)
        client.append_audio(pcm)
        client.record(False)
        client.record(False)
        client.append_audio(pcm)
        self.assertEqual([event['type'] for event in events],
                         ['input_audio_buffer.append', 'input_audio_buffer.commit', 'response.create'])
        self.assertEqual(base64.b64decode(events[0]['audio']), pcm)
        with self.assertLogs('test', level='WARNING'):
            client.record(True)
        self.assertFalse(client.recording)
        client._handle({'type': 'response.created', 'response': {'id': 'answer'}})
        client._handle({'type': 'response.done', 'response': {'id': 'answer', 'status': 'completed'}})
        client.record(True)
        self.assertTrue(client.recording)

    def test_empty_recording_and_active_response(self):
        client = self.client()
        events = []
        client.send = events.append
        client.record(True)
        with self.assertLogs('test', level='WARNING'):
            client.record(False)
        self.assertEqual(events, [])
        client.response_active = True
        with self.assertLogs('test', level='WARNING'):
            client.record(True)
        self.assertFalse(client.recording)

    def test_llama_session_and_cancel(self):
        with self.assertLogs('test', level='WARNING'):
            client = self.client(ignore_blank=True)
        self.assertFalse(client.ignore_blank)
        session = client.session_config()
        self.assertIsNone(session['audio']['input']['turn_detection'])
        self.assertNotIn('transcription', session['audio']['input'])
        self.assertNotIn('noise_reduction', session['audio']['input'])
        self.assertNotIn('voice', session['audio']['output'])
        client.response_active = True
        client.play_item = ('answer', 0)
        client.play_buffer.extend(b'\0\0' * 480)
        events = []
        client.send = events.append
        client.cancel()
        self.assertEqual(events, [{'type': 'response.cancel'}])
        self.assertEqual(client.play_buffer, b'')

    def test_cloud_cancel_preserves_truncation(self):
        client = self.client('openai')
        client.response_active = True
        client.play_item = ('answer', 0)
        events = []
        client.send = events.append
        client.cancel()
        self.assertEqual([event['type'] for event in events], ['response.cancel', 'conversation.item.truncate'])

    def test_llama_output_resampling(self):
        client = self.client()
        client._handle({'type': 'session.updated',
                        'session': {'audio': {'output': {'format': {'rate': 16000}}}}})
        client._handle({'type': 'response.created', 'response': {'id': 'answer'}})
        data = array.array('h', [1000] * 1601).tobytes()
        client._handle({'type': 'response.output_audio.delta', 'item_id': 'answer',
                        'delta': base64.b64encode(data).decode('ascii')})
        self.assertAlmostEqual(len(client.play_buffer) / (24000 * 2), 0.1, places=3)
        self.assertEqual(set(array.array('h', client.play_buffer)), {1000})

    def test_llama_websocket_audio_turn(self):
        events = queue.Queue()
        answered = threading.Event()

        def handler(ws):
            events.put(json.loads(ws.recv()))
            ws.send(json.dumps({'type': 'session.created',
                                'session': {'audio': {'output': {'format': {'rate': 24000}}}}}))
            for _ in range(3):
                events.put(json.loads(ws.recv()))
            ws.send(json.dumps({'type': 'response.created', 'response': {'id': 'answer'}}))
            ws.send(json.dumps({'type': 'response.output_text.delta', 'delta': 'hello'}))
            ws.send(json.dumps({'type': 'response.output_text.done', 'text': 'hello'}))
            ws.send(json.dumps({'type': 'response.done', 'response': {'id': 'answer', 'status': 'completed'}}))
            answered.wait(5)

        with serve(handler, '127.0.0.1', 0) as server:
            worker = threading.Thread(target=server.serve_forever)
            worker.start()
            client = realtime_impl.RealtimeClient(
                logging.getLogger('test'), '', backend='llama',
                url='ws://127.0.0.1:{}/v1/realtime'.format(server.socket.getsockname()[1]),
                model='test-model', input_rate=24000, silence_warning=0,
                on_output_text=lambda text: answered.set() if text == 'hello' else None)
            try:
                client.start()
                client.record(True)
                client.append_audio(array.array('h', [1000] * 480).tobytes())
                client.record(False)
                self.assertTrue(answered.wait(5))
                received = [events.get(timeout=5) for _ in range(4)]
                self.assertEqual([event['type'] for event in received],
                                 ['session.update', 'input_audio_buffer.append',
                                  'input_audio_buffer.commit', 'response.create'])
            finally:
                answered.set()
                client.close()
                server.shutdown()
                worker.join(timeout=5)


if __name__ == '__main__':
    unittest.main()
