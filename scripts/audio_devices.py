#!/usr/bin/env python3
"""List the audio devices of this computer for audio_capture (device) and
audio_play (play_device) of realtime.launch / speech_realtime.launch, and warn
when the given ones are not found: ALSA cards (/proc/asound/pcm) and, if
there is one, the PulseAudio (or PipeWire) server, e.g. of WSL.
usage: audio_devices.py --capture=DEVICE --play=DEVICE (either may be empty; ROS arguments are ignored)"""

import os
import re
import shutil
import subprocess
import sys


def alsa_pcms():
    "[(card, device, name, playback, capture)] of /proc/asound/pcm"
    pcms = []
    try:
        with open('/proc/asound/pcm') as f:
            for line in f:
                m = re.match(r'(\d+)-(\d+): ([^:]*):', line)
                if m:
                    pcms.append((int(m.group(1)), int(m.group(2)), m.group(3).strip(),
                                 'playback' in line, 'capture' in line))
    except OSError:
        pass
    return pcms


def card_ids():
    "{index: id} of the ALSA cards (e.g. 3: 'ArrayUAC10'), the id names the card however it is numbered"
    ids = {}
    try:
        with open('/proc/asound/cards') as f:
            for line in f:
                m = re.match(r' *(\d+) \[(\S+) *\]', line)
                if m:
                    ids[int(m.group(1))] = m.group(2)
    except OSError:
        pass
    return ids


def card_index(card):
    "the index of an ALSA card given by its index or its id (plughw:Generic,0), or None"
    if card.isdigit():
        return int(card)
    return next((i for i, c in card_ids().items() if c == card), None)


def jacks(card):
    "{name: plugged} of the jacks of an ALSA card (e.g. 'Mic Jack': False), empty if they are not known"
    if not shutil.which('amixer'):
        return {}
    try:
        out = subprocess.run(['amixer', '-c', str(card), 'contents'], capture_output=True, text=True, timeout=3)
    except (OSError, subprocess.SubprocessError):
        return {}
    found, name = {}, None
    for line in out.stdout.splitlines():
        m = re.match(r"numid=\d+,iface=CARD,name='(.* Jack)'", line)
        if m:
            name = m.group(1)
        elif name and line.strip().startswith(': values='):
            found[name] = line.strip().endswith('=on')
            name = None
    return found


def unplugged(card, dev, name, playback):
    "the jacks of the device, if there are some and none of them is plugged (else None)"
    if re.search(r'Digital|SPDIF|IEC958', name):
        return None  # optical or coaxial, whose jack is not detected
    if playback:
        # HDMI/DP,pcm=3 Jack of the device 3; Headphone, Line Out ... of analog outputs (not the SPDIF phantom)
        hdmi = re.compile(r'HDMI/DP,pcm={} Jack'.format(dev))
        js = {n: v for n, v in jacks(card).items() if hdmi.match(n)} or {
            n: v for n, v in jacks(card).items()
            if re.search(r'Headphone|Line Out|Speaker|Headset', n) and 'HDMI' not in n}
    else:
        js = {n: v for n, v in jacks(card).items()
              if re.search(r'Mic|Headset|Line Jack', n) and 'Line Out' not in n}
    if js and not any(js.values()):
        return ', '.join(sorted(js))
    return None


def user(card, dev, playback):
    "'name (pid N)' of the process which has the device open, or None"
    try:
        with open('/proc/asound/card{}/pcm{}{}/sub0/status'.format(card, dev, 'p' if playback else 'c')) as f:
            m = re.search(r'owner_pid\s*:\s*(\d+)', f.read())
        if not m:
            return None
        with open('/proc/{}/stat'.format(m.group(1))) as f:
            stat = f.read()
        # audio_capture or audio_play of the same launch (a child of the same roslaunch), which may open it first
        if int(stat.rsplit(')', 1)[1].split()[1]) == os.getppid():
            return None
        return '{} (pid {})'.format(stat[stat.index('(') + 1:stat.rindex(')')], m.group(1))
    except OSError:
        return None


def pulse_default(kind):
    "the default source or sink of the PulseAudio server, or None"
    try:
        out = subprocess.run(['pactl', 'info'], capture_output=True, text=True, timeout=3)
    except (OSError, subprocess.SubprocessError):
        return None
    m = re.search(r'^Default {}: (\S+)'.format('Source' if kind == 'sources' else 'Sink'), out.stdout, re.M)
    return m.group(1) if m else None


def pulse(kind):
    """[{index, name, description, card, device}] of the PulseAudio (or PipeWire) sources or sinks, without the monitors
    of the sinks (not microphones); card and device of ALSA, None for a virtual one (e.g. module-echo-cancel,
    module-remap-source, pw-loopback); None without a server"""
    if not shutil.which('pactl'):
        return None
    try:
        out = subprocess.run(['pactl', 'list', kind], capture_output=True, text=True, timeout=3,
                             env=dict(os.environ, LC_ALL='C'))
    except (OSError, subprocess.SubprocessError):
        return None
    if out.returncode != 0:
        return None
    entries = []
    for block in re.split(r'\n(?=\S)', out.stdout):
        name = re.search(r'^\s*Name: (.*)$', block, re.M)
        if not name or name.group(1).endswith('.monitor'):
            continue
        prop = lambda key: (re.search(r'^\s*{} = "(.*)"$'.format(re.escape(key)), block, re.M) or [None, None])[1]
        description = re.search(r'^\s*Description: (.*)$', block, re.M)
        card, device = prop('alsa.card'), prop('alsa.device')
        index = re.match(r'\S+ #(\d+)', block)
        entries.append({'index': index.group(1) if index else None,
                        'name': name.group(1), 'description': description.group(1) if description else '',
                        'card': int(card) if card and card.isdigit() and prop('device.api') == 'alsa' else None,
                        'device': int(device) if device and device.isdigit() else 0})
    return entries


def only_zeros(index, seconds=1.0):
    "a PulseAudio source (by its index) gives only zeros, e.g. a virtual one whose master is gone; None if unknown"
    if not shutil.which('parecord'):
        return None
    try:
        out = subprocess.run(['timeout', str(seconds), 'parecord', '-d', index, '--raw', '--format=s16le',
                              '--channels=1', '--rate=16000', '--latency-msec=20'],
                             capture_output=True, timeout=seconds + 3)
    except (OSError, subprocess.SubprocessError):
        return None
    if len(out.stdout) < 320:
        return None  # nothing came in time: can't tell
    return not any(out.stdout)


def pulse_warnings(kind, entries):
    "warnings about the PulseAudio sources or sinks: the same name twice, a virtual source of only zeros"
    warnings = []
    names = [e['name'] for e in entries]
    for name in sorted(set(n for n in names if names.count(n) > 1)):
        warnings.append('{} PulseAudio {} are named {} (e.g. module-echo-cancel loaded twice): which one a client '
                        'gets is not known; pactl unload-module the module, and load it once'.format(
                            names.count(name), kind, name))
    if kind == 'sources':
        for e in entries:
            if e['card'] is None and e['index'] and only_zeros(e['index']):
                warnings.append('the virtual source {} (#{}) gives only zeros: its master may be gone (e.g. the '
                                'device was plugged again and renamed); load its module again'.format(
                                    e['name'], e['index']))
    return warnings


def alsa_default_goes_to_pulse():
    "the default ALSA device is that of PipeWire or PulseAudio (pipewire-alsa, or ~/.asoundrc)"
    for path in ('/usr/share/alsa/alsa.conf.d/99-pipewire-default.conf', '/etc/alsa/conf.d/99-pipewire-default.conf',
                 '/etc/alsa/conf.d/99-pulseaudio-default.conf', '/usr/share/alsa/alsa.conf.d/99-pulseaudio-default.conf'):
        if os.path.exists(path):
            return True
    try:
        with open(os.path.expanduser('~/.asoundrc')) as f:
            return bool(re.search(r'pulse|pipewire', f.read()))
    except OSError:
        return False


def check(device, playback, pcms, has_pulse, default_source=None):
    "a warning for the device (of ALSA, as audio_capture and audio_play take), or None"
    if not device or device in ('pulse', 'default'):
        if not device and not pcms and not has_pulse:
            return 'the default ALSA device is used, but no ALSA card nor PulseAudio is found'
        if device == 'pulse' and not has_pulse:
            return 'device "pulse" needs a PulseAudio server and libasound2-plugins'
        if not playback and default_source and default_source.endswith('.monitor'):
            return ('the default source of PulseAudio is {}, the monitor of a speaker, not a microphone: '
                    'pactl set-default-source with a source of the list above, or give capture_device:=plughw:CARD,DEV'
                    .format(default_source))
        return None
    m = re.match(r'(plug)?hw:(?:CARD=)?([^,]+)(?:,(?:DEV=)?(\d+))?$', device)
    if not m:
        return None  # e.g. a name of ~/.asoundrc, which can't be checked here
    card, dev = card_index(m.group(2)), int(m.group(3) or 0)
    found = [p for p in pcms if p[0] == card and p[1] == dev and (p[3] if playback else p[4])]
    if not found:
        return '{} is not a {} device of ALSA (see the list above)'.format(device, 'playback' if playback else 'capture')
    used = user(card, dev, playback)
    if used:
        hint = ''
        if re.match(r'pipewire|pulseaudio|wireplumber', used):
            hint = ('; go through it instead: {}:="" (or pulse) with its {} set to this card '
                    '(pactl set-default-{} ..., see the list above)').format(
                        'play_device' if playback else 'capture_device', 'default sink' if playback else 'default source',
                        'sink' if playback else 'source')
        return '{} is used by {}, and cannot be opened{}'.format(device, used, hint)
    jack = unplugged(card, dev, found[0][2], playback)
    if jack:
        return 'nothing is plugged into {} of {} ({}): {}'.format(
            jack, device, found[0][2], 'it is silent' if not playback else 'nothing will be heard')
    if not m.group(1):
        return ('{0} opens the hardware as it is: it fails unless it supports the format exactly ({1}); '
                'plug{0} converts the rate and the format'.format(
                    device, '24 kHz S16LE mono of the answer' if playback else 'the rate and channels of audio_capture'))
    return None


def table(rows, given):
    "the lines of [(marked default, name, text, given)] aligned, the default with *, the given one with <-"
    width = max((len(name) for _, name, _, _ in rows), default=0)
    return ['    {} {:<{}}  {}{}'.format('*' if default else ' ', name, width, text, '  <- ' + given if mark else '')
            for default, name, text, mark in rows] or ['      none']


def main():
    options = dict(a[2:].split('=', 1) for a in sys.argv[1:] if a.startswith('--') and '=' in a)
    capture = options.get('capture', '')
    play = options.get('play', '')
    pcms = alsa_pcms()
    ids = card_ids()
    via_pulse = alsa_default_goes_to_pulse()
    pulses = {kind: pulse(kind) for kind in ('sources', 'sinks')}
    has_pulse = pulses['sources'] is not None
    defaults = {kind: pulse_default(kind) if has_pulse else None for kind in ('sources', 'sinks')}
    lines = ['audio devices (* the default, <- the one given):']
    for title, playback, given, kind in (('capture', False, capture, 'sources'), ('playback', True, play, 'sinks')):
        name = 'play_device' if playback else 'capture_device'
        default = next((e for e in pulses[kind] or [] if e['name'] == defaults[kind]), None)
        # the default ALSA device: that of the default of PipeWire / PulseAudio, or the first card
        if via_pulse and has_pulse:
            alsa_default = (default['card'], default['device']) if default and default['card'] is not None else None
        else:
            alsa_default = (int(os.environ.get('ALSA_CARD', '0')) if os.environ.get('ALSA_CARD', '0').isdigit()
                            else card_index(os.environ['ALSA_CARD']), 0)
        m = re.match(r'(?:plug)?hw:(?:CARD=)?([^,]+)(?:,(?:DEV=)?(\d+))?$', given)
        given_alsa = (card_index(m.group(1)), int(m.group(2) or 0)) if m else None
        rows = []
        for c, d, n, _, _ in [p for p in pcms if (p[3] if playback else p[4])]:
            text = '{}: {}{}'.format(ids.get(c, c), n, ', nothing plugged' if unplugged(c, d, n, playback) else '')
            rows.append(((c, d) == alsa_default, 'plughw:{},{}'.format(c, d), text,
                         (c, d) == given_alsa or (not given and not via_pulse and (c, d) == alsa_default)))
        lines.append('  ALSA {} ({}:=plughw:CARD,DEV{}):'.format(
            title, name, ', or empty for the default' + (' through PipeWire/PulseAudio' if via_pulse else '')))
        lines += table(rows, name)
        if has_pulse:
            rows = [(e['name'] == defaults[kind], e['name'], e['description'] + (
                ' (plughw:{},{})'.format(e['card'], e['device']) if e['card'] is not None
                else ' (virtual)'), e['name'] == defaults[kind] and (
                    given == 'pulse' or (not given and via_pulse))) for e in pulses[kind]]
            lines.append('  PulseAudio {} ({}:=pulse{}, pactl set-default-{} NAME):'.format(
                kind, name, ' or empty' if via_pulse else '', kind[:-1]))
            lines += table(rows, name)
    if os.path.exists('/mnt/wslg/PulseServer'):
        lines.append('  WSL: use the PulseAudio of WSLg (RDPSource / RDPSink)')
    lines.append('  plughw:CARD,DEV converts the rate and the format (hw:CARD,DEV does not); CARD may be the id (e.g. '
                 'plughw:{},0), which stays the same when the cards are numbered otherwise'.format(
                     ids.get(max(ids), 'Generic') if ids else 'Generic'))
    print('\n'.join(lines), flush=True)
    for device, playback, name in ((capture, False, 'capture_device'), (play, True, 'play_device')):
        warning = check(device, playback, pcms, has_pulse, defaults['sources'])
        if warning:
            print('WARNING: {}:="{}": {}'.format(name, device, warning), file=sys.stderr, flush=True)
    for kind in ('sources', 'sinks'):
        for warning in pulse_warnings(kind, pulses[kind] or []):
            print('WARNING: {}'.format(warning), file=sys.stderr, flush=True)


if __name__ == '__main__':
    main()
