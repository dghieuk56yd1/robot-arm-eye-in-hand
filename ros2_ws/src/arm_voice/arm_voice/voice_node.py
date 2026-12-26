"""Voice commands in Vietnamese, offline (sherpa-onnx Zipformer), push to talk.

Keys:  m       microphone on; m again = microphone off, and the robot does what was said in between
       Enter   stop the arm at once
       a sentence + Enter   the same commands, typed ("gap qua cam")

  microphone (arecord) -> silero VAD (cuts sentences) -> Zipformer -> commands.parse_recording()
    -> /arm/command (std_msgs/String): "pick orange" | "home" | "stop" | "open"
  /arm/say (messages from ibvs_node) -> shown here
"""
import codecs
import collections
import os
import subprocess
import sys
import tempfile
import termios
import threading
import time
import tty

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from arm_voice.commands import SPOKEN, hotwords, parse, parse_recording, parse_spoken, spoken_name

RATE = 16000
BLOCK = 512              # samples the VAD takes at a time (32 ms)
BEFORE = 5               # blocks kept from just before m was pressed (people start talking early)
AFTER = 10               # blocks still recorded after m: the last word is on its way through the sound card
LONGEST = 400            # blocks (13 s) at the end of a recording that are recognised as one sentence
KEY_REPEAT = 0.7         # s: a held key sends m again and again, Enter often follows m by habit


class VoiceNode(Node):
    def __init__(self):
        super().__init__("voice")
        self.declare_parameter("model", "")          # folder made by scripts/install_voice.sh
        self.declare_parameter("mic", "default")     # ALSA name, list them with: arecord -L
        self.pub = self.create_publisher(String, "/arm/command", 10)
        self.create_subscription(String, "/arm/say", self.on_say, 10)
        self.create_timer(0.1, lambda: None)         # spin() must wake up now and then to notice Ctrl+C
        self.mic_proc = None
        self.mic_ready = False                       # also False again once the node is closing
        self.mic_on = False
        self.dropped = False                         # Enter was pressed during a recording
        self.terminal = None                         # terminal settings to put back at the end
        threading.Thread(target=self.typed, daemon=True).start()
        threading.Thread(target=self.listen, daemon=True).start()

    def on_say(self, msg):
        text = msg.data
        for cls, vi in SPOKEN.items():
            text = text.replace(cls, vi)
        print(f"  Robot: {text}", flush=True)

    def send(self, cmd: str):
        print(f"  Lệnh: {spoken_name(cmd)}", flush=True)
        self.pub.publish(String(data=cmd))

    # ------------------------------------------------------------------ keyboard
    def typed(self):
        if not sys.stdin.isatty():
            for line in sys.stdin:
                self.entered(line.strip())
            return
        self.terminal = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin)                     # keys arrive one by one, Ctrl+C still works
        utf8, line, last_m = codecs.getincrementaldecoder("utf-8")("ignore"), "", -1e9
        while True:
            data = os.read(sys.stdin.fileno(), 64)
            if not data:
                return
            keys, now = utf8.decode(data), time.monotonic()
            if keys.startswith("\x1b"):              # arrow keys and the like
                continue
            if not line and keys and not keys.strip("mM\r\n"):
                if "m" in keys.lower():
                    if now - last_m > KEY_REPEAT:
                        self.toggle()
                    last_m = now
                elif now - last_m > KEY_REPEAT:
                    self.entered("")
                continue
            for k in keys:
                if k in "\r\n":
                    print(flush=True)
                    self.entered(line.strip())
                    line = ""
                elif k in "\x7f\b":
                    if line:
                        line = line[:-1]
                        print("\b \b", end="", flush=True)
                elif k.isprintable():
                    line += k
                    print(k, end="", flush=True)

    def entered(self, line: str):
        if not line:
            self.send("stop")
            if self.mic_on:                          # what was being said no longer counts
                self.dropped, self.mic_on = True, False
                print("  ○ Micro tắt", flush=True)
        elif line.lower() == "m":
            self.toggle()
        else:
            cmd = parse(line, typed=True)
            if cmd:
                self.send(cmd)
            else:
                print("  Không hiểu. Ví dụ: gap chai | gap qua cam | gap qua bong | ve nha | dung lai | tha ra",
                      flush=True)

    def toggle(self):
        if not self.mic_ready:
            print("  Micro chưa sẵn sàng, gõ lệnh rồi Enter vẫn được", flush=True)
            return
        self.mic_on = not self.mic_on
        print("\n  ● MICRO BẬT, mời nói. Nói xong bấm m" if self.mic_on else "  ○ Micro tắt", flush=True)

    # ------------------------------------------------------------------ microphone
    def load(self, path):
        """(recogniser, sentence cutter)"""
        import sherpa_onnx
        if not os.path.isdir(path):
            raise FileNotFoundError(f"chưa có mô hình giọng nói: {path}")
        with tempfile.NamedTemporaryFile("w", suffix=".txt", encoding="utf-8") as f:
            f.write("\n".join(h.upper() for h in hotwords()))
            f.flush()
            p = lambda n: os.path.join(path, n)  # noqa: E731
            rec = sherpa_onnx.OfflineRecognizer.from_transducer(
                encoder=p("encoder.onnx"), decoder=p("decoder.onnx"), joiner=p("joiner.onnx"), tokens=p("tokens.txt"),
                num_threads=2, decoding_method="modified_beam_search", hotwords_file=f.name, hotwords_score=2.5,
                modeling_unit="bpe", bpe_vocab=p("bpe.vocab"))
        c = sherpa_onnx.VadModelConfig()
        c.silero_vad.model = p("silero_vad.onnx")
        c.silero_vad.min_silence_duration = 0.35
        c.silero_vad.min_speech_duration = 0.2
        c.silero_vad.max_speech_duration = 8.0
        c.sample_rate = RATE
        return rec, sherpa_onnx.VoiceActivityDetector(c, buffer_size_in_seconds=30)

    @staticmethod
    def hear(rec, samples) -> str:
        quiet = np.zeros(RATE // 5, np.float32)
        s = rec.create_stream()
        s.accept_waveform(RATE, np.concatenate([quiet, samples, quiet]))
        rec.decode_stream(s)
        return s.result.text.lower().strip()

    def listen(self):
        try:
            rec, vad = self.load(self.get_parameter("model").value)
            self.mic_proc = subprocess.Popen(
                ["arecord", "-q", "-D", self.get_parameter("mic").value, "-f", "S16_LE",
                 "-r", str(RATE), "-c", "1", "-t", "raw"], stdout=subprocess.PIPE, start_new_session=True)
        except Exception as exc:  # noqa: BLE001 - typing still works
            print(f"!! Không nghe được ({exc}). Chạy ./scripts/install_voice.sh. Vẫn gõ lệnh được.", flush=True)
            return
        self.mic_ready = True
        print("\nMicro đang TẮT.\n"
              "  m       bật micro, nói câu lệnh, rồi bấm m lần nữa để robot làm\n"
              "  Enter   dừng tay ngay\n"
              "  Câu lệnh: gắp cái chai | gắp quả cam | gắp quả bóng | về nhà | dừng lại | mở kẹp\n"
              "  Không nói được thì gõ, ví dụ: gap qua cam rồi Enter", flush=True)
        before = collections.deque(maxlen=BEFORE)
        audio, sentences, stopped, left = None, [], False, 0     # audio = the recording, None = microphone off
        while rclpy.ok():
            data = self.mic_proc.stdout.read(2 * BLOCK)
            if len(data) < 2 * BLOCK:
                if self.mic_ready:
                    print("!! Mất micro. Vẫn gõ lệnh được.", flush=True)
                self.mic_ready = self.mic_on = False
                return
            block = np.frombuffer(data, np.int16).astype(np.float32) / 32768
            if audio is None:
                if not self.mic_on:
                    before.append(block)                         # not listened to
                    continue
                audio, sentences, stopped, left = collections.deque(before, LONGEST), [], False, AFTER
                vad.reset()
                for b in before:
                    vad.accept_waveform(b)
            if self.dropped:
                self.dropped, audio = False, None
                continue
            audio.append(block)
            vad.accept_waveform(block)
            if not self.mic_on:
                left -= 1
                if left == 0:
                    vad.flush()                                  # also the sentence that is still running
            while not vad.empty():
                text = self.hear(rec, np.array(vad.front.samples, np.float32))
                vad.pop()
                if text:
                    sentences.append(text)
                    print(f"  (nghe: {text})", flush=True)
                if parse_spoken(text) == "stop":                 # does not wait for the second m
                    stopped = True
                    self.send("stop")
            if left == 0:
                self.finish(rec, np.concatenate(audio), sentences, stopped)
                audio = None
                before.clear()

    def finish(self, rec, samples, sentences, stopped):
        """The microphone was switched off: do what was said."""
        whole = self.hear(rec, samples)
        cmd = parse_recording(whole, sentences)
        if cmd == "stop" and stopped:
            return
        if cmd:
            self.send(cmd)
        elif np.abs(samples).max() < 0.01:
            print("  Micro gần như không có tiếng: chọn lại micro ở Settings > Sound > Input", flush=True)
        else:
            print(f"  Không nghe ra câu lệnh (nghe được: {whole or '...'}). Bấm m rồi nói lại", flush=True)

    def close(self):
        if self.terminal:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.terminal)
        self.pub.publish(String(data="stop"))        # nobody is listening any more: stop the arm
        time.sleep(0.3)
        self.mic_ready = False
        if self.mic_proc:
            self.mic_proc.terminate()


def main():
    # own Ctrl+C handling: ROS must still be up to stop the arm
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = VoiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
