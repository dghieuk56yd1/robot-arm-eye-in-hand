"""Voice commands in Vietnamese, offline (sherpa-onnx Zipformer). Typing them + Enter works too.

  microphone (arecord) -> silero VAD (cuts sentences) -> Zipformer -> commands.parse_spoken() -> /arm/command (std_msgs/String)
  /arm/say (messages from ibvs_node) -> shown here
"""
import os
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from arm_voice.commands import SPOKEN, hotwords, parse, parse_spoken

RATE = 16000


class VoiceNode(Node):
    def __init__(self):
        super().__init__("voice")
        self.declare_parameter("model", "")          # folder made by scripts/install_voice.sh
        self.declare_parameter("mic", "default")     # ALSA name, list them with: arecord -L
        self.pub = self.create_publisher(String, "/arm/command", 10)
        self.create_subscription(String, "/arm/say", self.on_say, 10)
        self.mic_proc = None
        self.mic_on = True
        threading.Thread(target=self.typed, daemon=True).start()
        threading.Thread(target=self.listen, daemon=True).start()

    def on_say(self, msg):
        text = msg.data
        for cls, vi in SPOKEN.items():
            text = text.replace(cls, vi)
        print(f"  Robot: {text}", flush=True)

    def send(self, cmd: str, heard: str):
        print(f"  Nghe: {heard}", flush=True)
        self.pub.publish(String(data=cmd))

    def typed(self):
        for line in sys.stdin:
            line = line.strip()
            if not line:
                self.send("stop", "Enter")
            elif line.lower() == "m":
                self.mic_on = not self.mic_on
                print("  Micro: " + ("BẬT" if self.mic_on else "TẮT (gõ m để bật lại)"), flush=True)
            else:
                cmd = parse(line, typed=True)
                if cmd:
                    self.send(cmd, line)
                else:
                    print("  Không hiểu. Ví dụ: gắp chai | gắp quả cam | gắp quả bóng | về nhà | dừng lại | mở kẹp",
                          flush=True)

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

    def listen(self):
        try:
            rec, vad = self.load(self.get_parameter("model").value)
            self.mic_proc = subprocess.Popen(
                ["arecord", "-q", "-D", self.get_parameter("mic").value, "-f", "S16_LE",
                 "-r", str(RATE), "-c", "1", "-t", "raw"], stdout=subprocess.PIPE, start_new_session=True)
        except Exception as exc:  # noqa: BLE001 - typing still works
            print(f"!! Không nghe được ({exc}). Chạy ./scripts/install_voice.sh. Vẫn gõ lệnh được.", flush=True)
            return
        print("Đang nghe. Nói: gắp chai | gắp quả cam | gắp quả bóng | về nhà | dừng lại | mở kẹp\n"
              "Enter: dừng ngay.   m + Enter: tắt/bật micro", flush=True)
        tail = np.zeros(RATE // 5, np.float32)
        while rclpy.ok():
            data = self.mic_proc.stdout.read(2 * 512)            # the VAD works on 512 samples (32 ms)
            if len(data) < 1024:
                print("!! Mất micro. Vẫn gõ lệnh được.", flush=True)
                return
            if not self.mic_on:
                vad.reset()
                continue
            vad.accept_waveform(np.frombuffer(data, np.int16).astype(np.float32) / 32768)
            while not vad.empty():
                s = rec.create_stream()
                s.accept_waveform(RATE, np.concatenate([tail, np.array(vad.front.samples, np.float32), tail]))
                vad.pop()
                rec.decode_stream(s)
                text = s.result.text.lower().strip()
                cmd = parse_spoken(text)
                if cmd:
                    self.send(cmd, text)
                elif text:
                    print(f"  (nghe: {text})", flush=True)

    def close(self):
        self.pub.publish(String(data="stop"))        # nobody is listening any more: stop the arm
        time.sleep(0.3)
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
