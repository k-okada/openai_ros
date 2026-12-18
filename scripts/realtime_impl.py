#!/usr/bin/env python3
"""ROS-agnostic client of the OpenAI Realtime API (WebSocket), shared by
realtime_ros1.py and realtime_ros2.py, the same split as impl.py and
ros1_node.py / ros2_node.py.

The microphone audio (PCM S16LE of any rate and channels) is resampled to
the 24 kHz mono PCM of the API and appended to its input buffer; the server
VAD of the API detects the turns and answers. The answer comes back as
streaming events: the transcript of the user (input_transcript_delta /
input_transcript), the transcript or text of the assistant (output_text_delta
/ output_text) and its audio.

The audio of the answer arrives faster than real time, while audio_play (or
any player of audio_common_msgs/AudioData) plays whatever it is given and
cannot drop what it has queued. So the audio is published at the pace of
real time, only `playback_lead` seconds ahead of what is played, and when the
user starts to speak during an answer (barge-in, input_audio_buffer.
speech_started), the rest of the answer is dropped here: the playback stops
within `playback_lead`, and the conversation is truncated to the audio which
was actually played (conversation.item.truncate), so the model knows where it
was interrupted.

With `tts_say` (and output_modalities text), the text of the answer is spoken
by another speech synthesizer instead (TextSpeaker, e.g. by the action of
VOICEVOX), a sentence at a time as soon as it is complete; `speaking`, the
barge-ins and the cancel stop it as they stop the audio of the API.
"""

import array
import base64
import collections
import json
import sys
import threading
import time
from urllib.parse import urlparse

from websockets.sync.client import connect

API_RATE = 24000  # Hz, the audio/pcm of the Realtime API: 16 bit, mono, little endian
DEFAULT_URL = 'wss://api.openai.com/v1/realtime'
# the peak (of 32767) under which the input audio is taken as silent: the noise of a microphone with nothing
# connected to it (e.g. 12), far under that of a quiet room
SILENCE_PEAK = 64


# the names of the ISO-639-1 languages for the instructions of language (others are given by their code)
LANGUAGE_NAMES = {
    'ja': 'Japanese', 'en': 'English', 'zh': 'Chinese', 'ko': 'Korean', 'fr': 'French', 'de': 'German',
    'es': 'Spanish', 'it': 'Italian', 'pt': 'Portuguese', 'ru': 'Russian', 'ar': 'Arabic', 'hi': 'Hindi',
    'th': 'Thai', 'vi': 'Vietnamese', 'id': 'Indonesian', 'nl': 'Dutch', 'pl': 'Polish', 'tr': 'Turkish',
}


class Resampler(object):
    "Linear resampler of 16 bit PCM, mono or mixed down from interleaved channels, keeping its phase over chunks."

    def __init__(self, in_rate, out_rate=API_RATE, channels=1):
        self.step = float(in_rate) / out_rate
        self.channels = channels
        self.pos = 0.0  # position of the next output sample in the input stream, from the first kept sample
        self.prev = None  # the last input sample of the previous chunk

    def __call__(self, data):
        samples = array.array('h')
        samples.frombytes(data[:len(data) - len(data) % (2 * self.channels)])
        if sys.byteorder == 'big':
            samples.byteswap()
        if self.channels > 1:
            c = self.channels
            samples = array.array('h', (sum(samples[i:i + c]) // c for i in range(0, len(samples), c)))
        if self.step == 1.0:
            out = samples
        else:
            src = ([self.prev] if self.prev is not None else []) + samples.tolist()
            out = array.array('h')
            pos = self.pos
            while pos + 1 < len(src):
                i = int(pos)
                frac = pos - i
                out.append(int(src[i] + (src[i + 1] - src[i]) * frac))
                pos += self.step
            if src:
                # keep the last sample, so that the next chunk interpolates from it
                self.pos = pos - (len(src) - 1)
                self.prev = src[-1]
        if sys.byteorder == 'big':
            out.byteswap()
        return out.tobytes()


class RealtimeClient(object):
    """One session of the Realtime API. Callbacks (all optional, called from the
    threads of this client): on_input_transcript_delta(str),
    on_input_transcript(str), on_output_text_delta(str), on_output_text(str),
    on_output_audio(bytes of 24 kHz S16LE mono), on_speaking(bool),
    on_interrupt(), on_event(dict) for every server event, on_error(str).
    tts_say(text, cancelled): speaks a sentence of the text answer (see
    TextSpeaker), or None for the audio of the API."""

    def __init__(self, logger, key, model='gpt-realtime-2.1', url=DEFAULT_URL, voice='marin', instructions='',
                 output_modalities=('audio',), transcription_model='gpt-4o-mini-transcribe', language='',
                 turn_detection='server_vad', input_rate=16000, input_channels=1, playback_lead=0.2,
                 silence_warning=10.0, vad_threshold=0.5, noise_reduction='far_field', ignore_blank=False,
                 barge_in=True, echo_tail=0.5, tts_say=None, tts_max_chars=40, backend='auto', **callbacks):
        self.logger = logger
        self.key = key
        self.model = model
        self.url = url
        if backend == 'auto':
            backend = 'azure' if (urlparse(url).hostname or '').endswith('.azure.com') else 'openai'
        if backend not in ('openai', 'azure', 'llama'):
            raise ValueError('realtime: unknown backend: {}'.format(backend))
        if backend == 'llama' and url == DEFAULT_URL:
            raise ValueError('realtime: the llama backend requires a local server URL')
        if backend == 'azure' and url == DEFAULT_URL:
            raise ValueError('realtime: the azure backend requires an Azure URL, '
                             'e.g. wss://<resource>.openai.azure.com/openai/v1/realtime')
        self.backend = backend
        self.recording = False
        self.recorded_audio = False
        self.response_pending = False
        self.record_lock = threading.Lock()
        self.output_rate = API_RATE
        self.output_resampler = None
        self.voice = voice
        self.instructions = instructions
        self.output_modalities = list(output_modalities)
        self.transcription_model = transcription_model
        self.language = language
        self.turn_detection = turn_detection
        self.playback_lead = playback_lead
        # the server VAD: how loud a turn must be (0..1, higher not to take the echo of the answer or the people
        # around for a turn), and the noise reduction of the input audio ('near_field', 'far_field' or '')
        self.vad_threshold = vad_threshold
        self.noise_reduction = noise_reduction
        # ignore_blank: the server neither answers a turn nor stops the answer by itself; this client does, when
        # the transcript of the turn is not blank (a noise or the echo of the answer), at the cost of waiting for it
        self.ignore_blank = (ignore_blank and backend != 'llama'
                             and bool(transcription_model) and turn_detection == 'server_vad')
        if ignore_blank and not self.ignore_blank:
            logger.warning('realtime: ignore_blank needs server-side transcription and server_vad: ignored')
        # barge_in false: the microphone is sent as silence while the answer is played and echo_tail seconds after
        # it (the echo of the room, and what audio_play has not played yet), so the echo of the answer is never
        # heard, nor the user who speaks during it
        self.barge_in = barge_in
        self.echo_tail = echo_tail
        self.spoke_at = None  # time.monotonic() when the last answer was played to its end
        self.muted = False  # the microphone is sent as silence now (barge_in false)
        self.callbacks = callbacks
        # the text answer spoken by another speech synthesizer (tts_say), instead of the audio of the API
        self.text_speaker = None
        if tts_say is not None:
            if 'text' not in self.output_modalities:
                logger.warning('realtime: tts_say speaks the text answer: output_modality should be text')
            self.text_speaker = TextSpeaker(tts_say, self._set_speaking, logger, tts_max_chars)
            threading.Thread(target=self.text_speaker.run, daemon=True).start()
        self.response_id = None  # of the response being generated
        self.resampler = Resampler(input_rate, API_RATE, input_channels)
        # warn once when the input audio has been silent this long (seconds, 0.0 not to), e.g. of a microphone not
        # connected, muted, or of the monitor of a sink, until it is not silent anymore
        self.silence_warning = silence_warning
        self.silent_seconds = 0.0
        self.silence_warned = False
        # and when no input audio comes at all for as long, e.g. audio_capture died or its device stalled
        self.audio_at = None  # time.monotonic() of the last input audio, or of the start
        self.no_audio_warned = False
        self.input_topic = 'the input audio'  # its topic for the warnings, set by realtime_ros1.py / realtime_ros2.py
        self.ws = None
        self.send_lock = threading.Lock()
        self.running = False
        self.generation = 0  # bumped each start(), so a stale _play thread from before a reconnect exits
        self.reconnect_ok = None  # the ok() of the start_retrying() call, reused to auto-reconnect on a drop
        # playback: the audio of the current answer not published yet, and what was published of it
        self.play_lock = threading.Lock()
        self.play_buffer = bytearray()
        self.play_item = None  # (item_id, content_index) of the audio being played
        self.played_bytes = 0  # of play_item, published so far
        self.play_start = None  # time.monotonic() when play_item started to be published
        self.response_active = False
        self.dropped_item = None  # item_id of an interrupted answer, whose late audio is dropped
        self.speaking = False
        self.speech_started_at = None  # time.monotonic() of the end of the last user turn, for the latency log

    def _callback(self, name, *args):
        cb = self.callbacks.get('on_' + name)
        if cb is not None:
            try:
                cb(*args)
            except Exception as e:
                self.logger.error('realtime: on_{} failed: {}'.format(name, e))

    def session_config(self):
        session = {
            'type': 'realtime',
            'output_modalities': self.output_modalities,
            'audio': {
                'input': {
                    'format': {'type': 'audio/pcm', 'rate': API_RATE},
                    'turn_detection': self.turn_detection_config(),
                },
                'output': {
                    'format': {'type': 'audio/pcm', 'rate': API_RATE},
                    'voice': self.voice,
                },
            },
        }
        if self.noise_reduction:
            session['audio']['input']['noise_reduction'] = {'type': self.noise_reduction}
        if self.transcription_model:
            transcription = {'model': self.transcription_model}
            if self.language:
                transcription['language'] = self.language
            session['audio']['input']['transcription'] = transcription
        instructions = self.instructions
        if not instructions and self.language:
            # language only hints the transcription of the user; without instructions the model
            # may answer in English, so ask for the language of the user
            name = LANGUAGE_NAMES.get(self.language.split('-')[0].lower(), self.language)
            instructions = 'Always speak and answer in {}, the language of the user.'.format(name)
        if not self.instructions and self.text_speaker is not None:
            # the text is read aloud by a speech synthesizer, which would read markdown and the like as it is
            instructions = (instructions + ' ' if instructions else '') + (
                'Your answers are read aloud by a speech synthesizer: answer briefly, in plain spoken sentences, '
                'without markdown, lists, emoji or URLs.')
        if instructions:
            session['instructions'] = instructions
        if self.backend == 'llama':
            session['audio']['input'].pop('transcription', None)
            session['audio']['input'].pop('noise_reduction', None)
            session['audio']['input']['turn_detection'] = None
            session['audio']['output'].pop('voice', None)
        return session

    def turn_detection_config(self):
        if not self.turn_detection:
            return None
        config = {'type': self.turn_detection}
        if self.turn_detection == 'server_vad':
            config['threshold'] = self.vad_threshold
        if self.ignore_blank:
            config['create_response'] = False
            config['interrupt_response'] = False
        return config

    def start(self):
        url = self.url + ('&' if '?' in self.url else '?') + 'model=' + self.model
        headers = ({'api-key': self.key} if self.backend == 'azure'
                   else {'Authorization': 'Bearer ' + self.key}) if self.key else {}
        self.ws = connect(url, additional_headers=headers, max_size=None, open_timeout=30)
        self.generation += 1
        generation = self.generation
        # a reconnect starts a brand new API session with no memory of the
        # previous one's conversation, and any playback state left over from
        # a connection that dropped mid-answer no longer applies
        with self.play_lock:
            self.play_buffer = bytearray()
            self.play_item = None
            self.played_bytes = 0
            self.play_start = None
            self.response_active = False
            self.dropped_item = None
        with self.record_lock:
            self.recording = False
            self.recorded_audio = False
            self.response_pending = False
        self.output_rate = API_RATE
        self.output_resampler = None
        if self.text_speaker is not None:
            self.text_speaker.cancel()
        self._set_speaking(False)
        self.running = True
        session = self.session_config()
        self.send({'type': 'session.update', 'session': session})
        threading.Thread(target=self._receive, daemon=True).start()
        threading.Thread(target=self._play, args=(generation,), daemon=True).start()
        self.audio_at = time.monotonic()
        if self.silence_warning:
            threading.Thread(target=self._watch_audio, args=(generation,), daemon=True).start()
        self.logger.info('realtime: connected to {} ({})'.format(self.url, self.model))
        # what the model is told: ~instructions, or the default one of ~language
        self.logger.info('realtime: instructions: {}'.format(session.get('instructions', '(none)')))

    def start_retrying(self, ok, interval=3.0):
        "start(), again every interval seconds while it fails and ok() (e.g. not shutdown); True when connected."
        self.reconnect_ok = ok
        while ok():
            try:
                self.start()
                return True
            except Exception as e:
                self.logger.warning('realtime: failed to connect to {}, retrying: {}'.format(self.url, e))
                time.sleep(interval)
        return False

    def _reconnect(self):
        self.logger.warning('realtime: reconnecting (new session -- prior conversation context is lost)')
        self.start_retrying(self.reconnect_ok)

    def close(self):
        self.running = False
        if self.text_speaker is not None:
            self.text_speaker.stop()
        self.reconnect_ok = None  # a deliberate close must not trigger a reconnect
        if self.ws is not None:
            # Confirmed real incident: ws.close() can hang indefinitely (seen
            # stuck inside its own recv_events_thread.join(), well past its
            # documented close_timeout) if the connection's receive side is
            # already wedged -- exactly the state we're trying to get out of.
            # Do it on a daemon thread with our own bound, so a shutdown (or a
            # reconnect) is never held hostage by a connection that won't
            # close cleanly.
            def _do_close():
                try:
                    self.ws.close()
                except Exception:
                    pass
            t = threading.Thread(target=_do_close, daemon=True)
            t.start()
            t.join(timeout=5.0)
            if t.is_alive():
                self.logger.warning('realtime: ws.close() did not finish within 5s, abandoning it')

    def send(self, event):
        with self.send_lock:
            self.ws.send(json.dumps(event))

    def append_audio(self, data):
        "Append microphone audio (S16LE of input_rate and input_channels)."
        if not self.running:
            return
        self.audio_at = time.monotonic()
        if self.no_audio_warned:
            self.no_audio_warned = False
            self.logger.info('realtime: the input audio comes again')
        pcm = self.resampler(bytes(data))
        self._check_silence(pcm)
        if not self.barge_in and pcm:
            muted = self.speaking or (self.spoke_at is not None and time.monotonic() - self.spoke_at < self.echo_tail)
            if muted != self.muted:
                self.muted = muted
                self.logger.debug('realtime: the microphone {} (barge_in false)'.format(
                    'muted while the answer is played' if muted else
                    'back, {:.1f} s after the answer'.format(time.monotonic() - self.spoke_at)))
            if muted:
                pcm = bytes(len(pcm))
        if pcm:
            with self.record_lock:
                if self.backend == 'llama' and not self.recording:
                    return
                self.send({'type': 'input_audio_buffer.append', 'audio': base64.b64encode(pcm).decode('ascii')})
                self.recorded_audio = True

    def record(self, recording):
        """Start or finish a manually delimited llama.cpp audio turn."""
        if self.backend != 'llama':
            self.logger.warning('realtime: manual recording is only supported by the llama backend')
            return
        if not self.running:
            self.logger.warning('realtime: cannot record while disconnected')
            return
        with self.record_lock:
            if recording == self.recording:
                return
            if recording:
                if self.response_pending or self.response_active or self.speaking:
                    self.logger.warning('realtime: wait for the current response to finish before recording')
                    return
                self.recorded_audio = False
                self.recording = True
            else:
                self.recording = False
                if not self.recorded_audio:
                    self.logger.warning('realtime: no audio was recorded')
                    return
                self.send({'type': 'input_audio_buffer.commit'})
                self.response_pending = True
                self.send({'type': 'response.create'})
                self.speech_started_at = time.monotonic()

    def _watch_audio(self, generation):
        while self.running and self.generation == generation:
            since = time.monotonic() - self.audio_at
            if since >= self.silence_warning and not self.no_audio_warned:
                self.no_audio_warned = True
                self.logger.warning(
                    'realtime: no input audio for {:.0f} s on {}: is audio_capture running, and does its '
                    'device deliver (rostopic hz)? A device used by PipeWire may stall: plug it again, or set the '
                    'profile of its card off and on (pactl set-card-profile)'.format(since, self.input_topic))
            time.sleep(0.5)

    def _check_silence(self, pcm):
        if not self.silence_warning or not pcm:
            return
        samples = array.array('h')
        samples.frombytes(pcm)
        if sys.byteorder == 'big':
            samples.byteswap()
        if max(max(samples), -min(samples)) >= SILENCE_PEAK:
            if self.silence_warned:
                self.logger.info('realtime: the input audio is not silent anymore')
            self.silent_seconds = 0.0
            self.silence_warned = False
            return
        self.silent_seconds += len(samples) / float(API_RATE)
        if self.silent_seconds >= self.silence_warning and not self.silence_warned:
            self.silence_warned = True
            self.logger.warning(
                'realtime: the input audio is silent for {:.0f} s on {} (peak under {} of 32767): is the microphone '
                'connected and not muted, and is capture_device:= of audio_capture it (not the monitor of a speaker)? '
                'See the audio devices printed at the start'.format(
                    self.silent_seconds, self.input_topic, SILENCE_PEAK))

    def send_text(self, text):
        "A user turn of text, answered as configured (audio and its transcript, or text)."
        if not self.running:
            return
        if self.backend == 'llama' and self.recording:
            self.logger.warning('realtime: finish recording before sending a text turn')
            return
        self.send({'type': 'conversation.item.create',
                   'item': {'type': 'message', 'role': 'user', 'content': [{'type': 'input_text', 'text': text}]}})
        # Confirmed real incident: a recognizer that republishes a result
        # (e.g. the same text again, or a fast follow-up) can call this
        # again while the previous answer is still being generated --
        # response.create then gets rejected by the server with
        # conversation_already_has_active_response. Treat this new turn like
        # a barge-in: cancel the one in progress (same as cancel() below) and
        # answer the new turn instead, rather than silently dropping it or
        # letting the stale response finish talking over it.
        if self.response_active:
            self.logger.debug('realtime: canceling the response in progress for this new text turn')
            self.cancel()
        self.send({'type': 'response.create'})
        self.speech_started_at = time.monotonic()

    def cancel(self):
        "Stop the current answer as a barge-in does, e.g. by ~cancel when the speech is recognized elsewhere."
        if not self.running:
            return
        if self.response_active:
            self.send({'type': 'response.cancel'})
        self._interrupt(None)

    # playback

    def _set_speaking(self, speaking):
        if speaking != self.speaking:
            self.speaking = speaking
            if not speaking:
                self.spoke_at = time.monotonic()
            self._callback('speaking', speaking)

    def _play(self, generation):
        bytes_per_sec = API_RATE * 2
        chunk = int(bytes_per_sec * 0.02) // 2 * 2  # 20 ms
        while self.running and self.generation == generation:
            data = None
            with self.play_lock:
                if self.play_buffer:
                    if self.play_start is None:
                        self.play_start = time.monotonic()
                    # publish while what was published is less than playback_lead ahead of the clock
                    ahead = self.played_bytes / float(bytes_per_sec) - (time.monotonic() - self.play_start)
                    if ahead < self.playback_lead:
                        data = bytes(self.play_buffer[:chunk])
                        del self.play_buffer[:chunk]
                        self.played_bytes += len(data)
                        self._set_speaking(True)
                elif self.play_start is not None and not self.response_active:
                    # the answer was published: speaking until it is played
                    if self.played_bytes / float(bytes_per_sec) <= time.monotonic() - self.play_start:
                        self.play_start = None
                        self.played_bytes = 0
                        self.play_item = None
                        self._set_speaking(False)
            if data:
                self._callback('output_audio', data)
            else:
                time.sleep(0.005)

    def _interrupt(self, event):
        "The user started to speak (barge-in): drop the rest of the answer and truncate it to what was played."
        if self.text_speaker is not None:
            # the text answer spoken by tts_say: stop it, and drop the rest of its text still to come
            if self.text_speaker.cancel(self.response_id):
                self.logger.info('realtime: interrupted the answer spoken by the speech synthesizer')
                self._callback('interrupt')
            return
        with self.play_lock:
            item = self.play_item
            played = self.played_bytes
            dropped = len(self.play_buffer)
            heard_ms = 0
            if self.play_start is not None:
                # what was published less what audio_play still had ahead of the clock
                heard_ms = int(1000 * min(played / float(API_RATE * 2), time.monotonic() - self.play_start))
            self.play_buffer = bytearray()
            if item is not None:
                self.dropped_item = item[0]
            self.play_item = None
            self.played_bytes = 0
            self.play_start = None
            interrupted = item is not None and (dropped > 0 or self.response_active or self.speaking)
            self._set_speaking(False)
        # the response itself is cancelled by the server VAD (interrupt_response, true by default), or by cancel()
        if interrupted:
            self.logger.info('realtime: interrupted after {} ms of the answer'.format(heard_ms))
            if self.backend != 'llama':
                self.send({'type': 'conversation.item.truncate', 'item_id': item[0], 'content_index': item[1],
                           'audio_end_ms': heard_ms})
            self._callback('interrupt')

    def _answer_turn(self, item_id, transcript):
        "ignore_blank: drop a blank turn, or stop the answer being played (a barge-in) and answer the turn."
        if not transcript.strip():
            self.logger.debug('realtime: ignored a blank turn')
            if item_id:
                self.send({'type': 'conversation.item.delete', 'item_id': item_id})
            return
        self._callback('input_transcript', transcript)
        if self.response_active:
            self.send({'type': 'response.cancel'})
        self._interrupt(None)
        self.send({'type': 'response.create'})

    # server events

    def _receive(self):
        while self.running:
            try:
                message = self.ws.recv()
            except Exception as e:
                dropped = self.running  # False already means close() did this deliberately
                if dropped:
                    self.logger.error('realtime: connection closed: {}'.format(e))
                    self._callback('error', str(e))
                self.running = False
                if dropped and self.reconnect_ok is not None:
                    # an involuntary drop (e.g. the API's own 60-minute session
                    # limit) -- reconnect with a brand new session, rather than
                    # going silent until something else restarts this node
                    threading.Thread(target=self._reconnect, daemon=True).start()
                break
            try:
                event = json.loads(message)
                self._handle(event)
            except Exception as e:
                self.logger.error('realtime: failed to handle an event: {}'.format(e))

    def _handle(self, event):
        t = event.get('type', '')
        self._callback('event', event)
        if t in ('session.created', 'session.updated') and self.backend == 'llama':
            audio = event.get('session', {}).get('audio', {})
            rate = audio.get('output', {}).get('format', {}).get('rate')
            if rate is not None:
                if not isinstance(rate, int) or rate <= 0:
                    raise ValueError('realtime: invalid output sample rate: {}'.format(rate))
                if rate != self.output_rate:
                    self.output_rate = rate
                    self.output_resampler = Resampler(rate, API_RATE) if rate != API_RATE else None
        elif t == 'input_audio_buffer.speech_started':
            if not self.ignore_blank:
                self._interrupt(event)
        elif t == 'input_audio_buffer.speech_stopped':
            self.speech_started_at = time.monotonic()
        elif t == 'conversation.item.input_audio_transcription.delta':
            self._callback('input_transcript_delta', event.get('delta', ''))
        elif t == 'conversation.item.input_audio_transcription.completed':
            self.logger.debug('realtime: input_transcript: {}'.format(event.get('transcript', '')))
            if self.ignore_blank:
                self._answer_turn(event.get('item_id'), event.get('transcript', ''))
            else:
                self._callback('input_transcript', event.get('transcript', ''))
        elif t == 'conversation.item.input_audio_transcription.failed' and self.ignore_blank:
            self._answer_turn(event.get('item_id'), '')
        elif t == 'response.created':
            self.response_pending = False
            self.response_active = True
            self.response_id = event.get('response', {}).get('id')
            if self.output_rate != API_RATE:
                self.output_resampler = Resampler(self.output_rate, API_RATE)
        elif t == 'response.output_audio.delta':
            with self.play_lock:
                if event.get('item_id') is not None and event.get('item_id') == self.dropped_item:
                    return  # the audio of the interrupted answer still in flight
                data = base64.b64decode(event.get('delta', ''))
                if self.output_resampler is not None:
                    data = self.output_resampler(data)
                if self.play_item is None:
                    self.play_item = (event.get('item_id'), event.get('content_index', 0))
                    if self.speech_started_at is not None:
                        self.logger.info('realtime: first audio {:.2f} s after the end of the turn'.format(
                            time.monotonic() - self.speech_started_at))
                        self.speech_started_at = None
                self.play_buffer.extend(data)
        elif t in ('response.output_audio_transcript.delta', 'response.output_text.delta'):
            if t == 'response.output_text.delta' and self.text_speaker is not None:
                if self.speech_started_at is not None:
                    self.logger.info('realtime: first text {:.2f} s after the end of the turn'.format(
                        time.monotonic() - self.speech_started_at))
                    self.speech_started_at = None
                self.text_speaker.delta(event.get('delta', ''), event.get('response_id'))
            self._callback('output_text_delta', event.get('delta', ''))
        elif t == 'response.output_audio_transcript.done':
            self.logger.debug('realtime: output_text: {}'.format(event.get('transcript', '')))
            self._callback('output_text', event.get('transcript', ''))
        elif t == 'response.output_text.done':
            self.logger.debug('realtime: output_text: {}'.format(event.get('text', '')))
            if self.text_speaker is not None:
                self.text_speaker.done(event.get('response_id'))
            self._callback('output_text', event.get('text', ''))
        elif t == 'response.done':
            self.response_active = False
            if self.text_speaker is not None:
                # e.g. cancelled before its text was done: nothing more of it is to come
                self.text_speaker.done(event.get('response', {}).get('id'))
            status = event.get('response', {}).get('status')
            if status not in ('completed', 'cancelled'):
                self.logger.warning('realtime: response {}: {}'.format(
                    status, event.get('response', {}).get('status_details')))
        elif t == 'error':
            self.response_pending = False
            error = event.get('error', {})
            self.logger.error('realtime: {} {}'.format(error.get('code'), error.get('message')))
            self._callback('error', str(error.get('message')))


# the text answer split into sentences for TextSpeaker
SENTENCE_ENDS = u'。．！？!?\n'
SENTENCE_PAUSES = u'、，,'
OPENING_BRACKETS = u'「『（('
CLOSING_BRACKETS = u'」』）)"\'”'
MARKUP = u'*#`'  # of markdown, which the model may write and a speech synthesizer would read


def split_sentences(text, max_chars=0):
    """(the complete sentences of text, the rest): a sentence ends at 。！？ (and the closing brackets after
    them) out of 「」, a newline, or a period before a space; past max_chars characters (0: never), also at a
    comma. The characters of markdown are removed from the sentences."""
    sentences = []
    start = i = 0
    depth = 0  # of the brackets open: no sentence ends within 「...」, but at a newline
    while i < len(text):
        c = text[i]
        if c in OPENING_BRACKETS:
            depth += 1
        elif c in CLOSING_BRACKETS and depth > 0:
            depth -= 1
        end = c == '\n' or (depth == 0 and (
            c in SENTENCE_ENDS or (c == '.' and i + 1 < len(text) and text[i + 1].isspace())))
        pause = max_chars > 0 and depth == 0 and c in SENTENCE_PAUSES and i + 1 - start >= max_chars
        if end or pause:
            j = i + 1
            while j < len(text) and (text[j] in SENTENCE_ENDS or text[j] in CLOSING_BRACKETS):
                j += 1
            depth = 0
            sentence = ''.join(ch for ch in text[start:j] if ch not in MARKUP).strip()
            if sentence:
                sentences.append(sentence)
            start = i = j
        else:
            i += 1
    return sentences, text[start:]


class TextSpeaker(object):
    """The text answer of the Realtime API (output_modalities text) spoken by
    another speech synthesizer, e.g. VOICEVOX by its action of sound_play's
    SoundRequest: the text is streamed (delta()) and spoken a sentence at a
    time as soon as each one is complete, by say(text, cancelled), called one
    after another in a thread of its own (run()), which returns when the
    sentence is spoken, or soon after cancelled() becomes true. done() ends
    the text of a response and speaks what is left of it. set_speaking(bool)
    is true from the first text of the answer until its last sentence is
    spoken, as the audio of the API sets RealtimeClient.speaking. cancel()
    stops the sentence being spoken and drops the rest of the answer, and the
    text of the response still to come (by its response_id). No ROS
    dependency: the ROS1/ROS2 wiring gives say()."""

    def __init__(self, say, set_speaking, logger, max_chars=40):
        self.say = say
        self.set_speaking = set_speaking
        self.logger = logger
        self.max_chars = max_chars
        self.cond = threading.Condition()
        self.queue = collections.deque()
        self.buffer = ''
        self.response_id = None  # of the text being spoken
        self.dropped = collections.deque(maxlen=8)  # the response_id of the answers cancelled
        self.response_done = True  # the whole text of the answer was received
        self.generation = 0  # counts the cancels, so that the sentence being spoken knows it was cancelled
        self.saying = False
        self.speaking = False
        self.running = True

    def _set_speaking(self, speaking):
        if speaking != self.speaking:
            self.speaking = speaking
            self.set_speaking(speaking)

    def _enqueue(self, sentences):
        for s in sentences:
            self.logger.debug('realtime: tts: {}'.format(s))
            self.queue.append(s)
        self.cond.notify_all()

    def delta(self, text, response_id=None):
        "A part of the text of the answer response_id."
        with self.cond:
            if not text or (response_id is not None and response_id in self.dropped):
                return
            self.response_id = response_id
            self.response_done = False
            self._set_speaking(True)
            sentences, self.buffer = split_sentences(self.buffer + text, self.max_chars)
            self._enqueue(sentences)

    def done(self, response_id=None):
        "The text of the answer response_id is all received: speak what is left of it."
        with self.cond:
            if response_id is not None and (response_id in self.dropped or response_id != self.response_id):
                return
            rest = ''.join(ch for ch in self.buffer if ch not in MARKUP).strip()
            self.buffer = ''
            self._enqueue([rest] if rest else [])
            self.response_done = True

    def cancel(self, response_id=None):
        """Stop the answer being spoken, drop the rest of it, and the text of response_id (the response being
        generated) still to come: True when something was being spoken or still to be spoken."""
        with self.cond:
            busy = self.speaking or bool(self.queue) or self.saying
            for r in (self.response_id, response_id):
                if r is not None and r not in self.dropped:
                    self.dropped.append(r)
            if busy:
                self.logger.debug('realtime: tts: cancelled, {} sentences dropped'.format(len(self.queue)))
            self.generation += 1
            self.queue.clear()
            self.buffer = ''
            self.response_done = True
            self._set_speaking(False)
            self.cond.notify_all()
            return busy

    def stop(self):
        with self.cond:
            self.running = False
            self.generation += 1
            self.cond.notify_all()

    def run(self):
        while True:
            with self.cond:
                while self.running and not self.queue:
                    if self.response_done:
                        self._set_speaking(False)
                    self.cond.wait()
                if not self.running:
                    return
                text = self.queue.popleft()
                generation = self.generation
                self.saying = True
            try:
                self.say(text, lambda: self.generation != generation or not self.running)
            except Exception as e:
                self.logger.error('realtime: tts: failed to say {}: {}'.format(text, e))
            finally:
                with self.cond:
                    self.saying = False


class SpeechRelay:
    """Feeds a speech_recognition_msgs/SpeechRecognitionCandidates-based
    recognizer's output into a RealtimeClient as text turns, with optional
    barge-in from its interim (partial) results -- replacing a separate
    relay node/process (used to be speech_to_realtime.py): since this runs
    in the same process as the RealtimeClient, it reads/calls it directly
    (self.client.speaking, send_text(), cancel()) instead of a round trip
    through ROS topics. candidates(transcripts)/interim(text) are called by
    the ROS1/ROS2 wiring from their own subscriptions; this class itself
    has no ROS dependency, same split as RealtimeClient above."""

    def __init__(self, client, logger, barge_in=True):
        self.client = client
        self.logger = logger
        self.barge_in = barge_in
        self.cancelled = False  # the current answer was already barge-in cancelled

    def candidates(self, transcripts):
        "The first transcript of a finished recognition, if not empty, as a text turn."
        text = transcripts[0].strip() if transcripts else ''
        if text:
            self.cancelled = False  # this utterance is done; a new barge-in may cancel the next answer
            self.client.send_text(text)

    def interim(self, text):
        "The user speaks (an interim/partial result): stop the answer being spoken, once."
        if self.barge_in and self.client.speaking and not self.cancelled and text.strip():
            self.cancelled = True
            self.logger('speech: barge-in by "{}"'.format(text.strip()))
            self.client.cancel()


class TopicLog(object):
    """The topics of the node, listed at start (INFO) so that one sees where
    it waits and publishes, and the first data on each input (DEBUG) so that
    one sees which ones come; the text inputs are logged (DEBUG) each with
    their topic and type. add() returns the entry (its 'topic' set by the
    ROS1/ROS2 wiring once resolved) and the callback to subscribe with."""

    def __init__(self, logger):
        self.logger = logger
        self.entries = []

    def add(self, subscribed, role, type_, callback=None, text=None, topic=None):
        entry = {'subscribed': subscribed, 'role': role, 'type': type_, 'topic': topic or role, 'seen': False}
        self.entries.append(entry)
        if callback is None:
            return entry, None

        def logged(msg):
            if not entry['seen']:
                entry['seen'] = True
                self.logger.debug('realtime: the first data on {} ({}, {})'.format(entry['topic'], role, type_))
            if text is not None:
                self.logger.debug('realtime: {} ({}): {}'.format(entry['topic'], type_, text(msg)))
            callback(msg)
        return entry, logged

    def log(self):
        for entry in self.entries:
            self.logger.info('realtime: {} {} ({}, {})'.format(
                'subscribes' if entry['subscribed'] else 'publishes', entry['topic'], entry['role'], entry['type']))


class WiringCheck(object):
    """Warn when nobody subscribes to the audio of the answer, or (with the
    audio input) nobody publishes the input audio: neither fails at the ROS
    layer, so "nothing is wired up" (e.g. audio_play or audio_capture not
    running, or on another topic) looks the same as a quiet conversation.
    Called periodically by the ROS1/ROS2 wiring with the counts, since
    either side can come or go later; logged only on a change."""

    def __init__(self, logger, output_topic, input_topic=None):
        self.logger = logger
        self.output_topic = output_topic
        self.input_topic = input_topic  # None: no audio input expected (e.g. use_audio_input false)
        self.no_output = False
        self.no_input = False

    def __call__(self, has_output_subscriber, has_input_publisher):
        if not has_output_subscriber and not self.no_output:
            self.logger.warning(
                'realtime: nobody subscribes to {}: the answer has nowhere to play (is a player of '
                'audio_common_msgs/AudioData, e.g. audio_play, running on this topic?)'.format(self.output_topic))
        elif has_output_subscriber and self.no_output:
            self.logger.info('realtime: {} has a subscriber now'.format(self.output_topic))
        self.no_output = not has_output_subscriber
        if self.input_topic is None:
            return
        if not has_input_publisher and not self.no_input:
            self.logger.warning(
                'realtime: nobody publishes {}: no audio of the microphone reaches the API (is a source of '
                'audio_common_msgs/AudioData, e.g. audio_capture, running on this topic?)'.format(self.input_topic))
        elif has_input_publisher and self.no_input:
            self.logger.info('realtime: {} has a publisher now'.format(self.input_topic))
        self.no_input = not has_input_publisher
