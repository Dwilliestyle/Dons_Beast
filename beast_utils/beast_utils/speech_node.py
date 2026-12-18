#!/usr/bin/env python3
"""
speech_node.py
--------------
Central text-to-speech node for the Beast.
(Same node as the RasPRover; the voice assistant speaks on its own, see voice_assistant.py.)

Any node can make the robot talk by publishing a std_msgs/String on /speak.
Messages are spoken one at a time (queued), so two nodes never fight over
the USB sound card.

Subscribed Topics:
  /speak   (std_msgs/String)

Parameters:
  tts_engine          'piper' or 'espeak'
  piper_python        path to the Piper venv's python
  piper_data_dir      folder holding the .onnx voice files
  piper_voice         voice name, e.g. en_US-lessac-medium
  piper_sample_rate   must match the voice's .onnx.json (usually 22050)
  piper_length_scale  <1.0 = faster speech, >1.0 = slower
  audio_device        ALSA device for aplay
  max_queue           messages waiting beyond this are dropped
"""

import fcntl
import queue
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# Shared with voice_assistant.py: whoever holds this lock owns the sound card,
# the other waits its turn instead of failing with 'Device or resource busy'.
AUDIO_LOCK = '/tmp/beast_audio.lock'


class SpeechNode(Node):

    def __init__(self):
        super().__init__('speech_node')

        self.declare_parameter('tts_engine', 'piper')
        self.declare_parameter('piper_python', '/home/don/piper_venv/bin/python')
        self.declare_parameter('piper_data_dir', '/home/don/piper_voices')
        self.declare_parameter('piper_voice', 'en_US-norman-medium')
        self.declare_parameter('piper_sample_rate', 22050)
        self.declare_parameter('piper_length_scale', 1.0)
        self.declare_parameter('audio_device', 'plughw:USBAudio,0')
        self.declare_parameter('max_queue', 3)

        self.tts_engine = self.get_parameter('tts_engine').value
        self.piper_python = self.get_parameter('piper_python').value
        self.piper_data_dir = self.get_parameter('piper_data_dir').value
        self.piper_voice = self.get_parameter('piper_voice').value
        self.piper_sample_rate = self.get_parameter('piper_sample_rate').value
        self.piper_length_scale = self.get_parameter('piper_length_scale').value
        self.audio_device = self.get_parameter('audio_device').value

        self.queue = queue.Queue(maxsize=self.get_parameter('max_queue').value)
        threading.Thread(target=self._worker, daemon=True).start()

        self.create_subscription(String, 'speak', self.speak_callback, 10)

        self.get_logger().info(f'Speech node started — engine: {self.tts_engine}'
                               + (f' ({self.piper_voice})' if self.tts_engine == 'piper' else ''))

    # ------------------------------------------------------------------
    def speak_callback(self, msg: String):
        text = msg.data.strip()
        if not text:
            return
        try:
            self.queue.put_nowait(text)
        except queue.Full:
            self.get_logger().warn(f'Speech queue full, dropping: "{text}"')

    # ------------------------------------------------------------------
    def _commands(self, text):
        if self.tts_engine == 'piper':
            tts_cmd = [
                self.piper_python, '-m', 'piper',
                '--data-dir', self.piper_data_dir,
                '-m', self.piper_voice,
                '--length-scale', str(self.piper_length_scale),
                '--output-raw', '--', text,
            ]
            aplay_cmd = ['aplay', '-D', self.audio_device,
                         '-r', str(self.piper_sample_rate),
                         '-f', 'S16_LE', '-c', '1', '-t', 'raw']
        else:
            tts_cmd = ['espeak', '--stdout', '-v', 'en-us', '-s', '150',
                       '-p', '70', '-a', '120', text]
            aplay_cmd = ['aplay', '-D', self.audio_device]
        return tts_cmd, aplay_cmd

    def _worker(self):
        """Speaks queued messages one at a time."""
        while True:
            text = self.queue.get()
            try:
                tts_cmd, aplay_cmd = self._commands(text)
                lock = open(AUDIO_LOCK, 'w')
                fcntl.flock(lock, fcntl.LOCK_EX)     # wait until the sound card is free
                tts_proc = subprocess.Popen(
                    tts_cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
                )
                aplay_proc = subprocess.Popen(
                    aplay_cmd, stdin=tts_proc.stdout,
                    stdout=subprocess.DEVNULL, stderr=subprocess.PIPE
                )
                tts_proc.stdout.close()  # let aplay see EOF / SIGPIPE
                err = aplay_proc.communicate()[1]   # wait until finished speaking
                tts_proc.wait()
                lock.close()                          # releases the lock
                if aplay_proc.returncode != 0:
                    self.get_logger().error(f'aplay failed: {err.decode(errors="ignore")}')
                elif tts_proc.returncode != 0:
                    self.get_logger().error(f'{self.tts_engine} exited with code {tts_proc.returncode}')
                else:
                    self.get_logger().info(f'Said: "{text}"')
            except Exception as e:
                self.get_logger().error(f'Speech failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = SpeechNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()