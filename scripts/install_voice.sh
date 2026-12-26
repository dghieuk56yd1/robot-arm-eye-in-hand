#!/bin/bash
# Cài phần ra lệnh bằng giọng nói tiếng Việt, chạy không cần Internet (chạy 1 lần):   ./scripts/install_voice.sh
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$REPO/voice_model"
URL=https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models
N=sherpa-onnx-zipformer-vi-30M-int8-2026-02-09
command -v arecord >/dev/null || sudo apt-get install -y alsa-utils
python3 -m pip install --user sherpa-onnx sentencepiece
if [ ! -f "$OUT/bpe.vocab" ]; then      # bpe.vocab is written last: it is there = the folder is complete
  T="$(mktemp -d)"                      # in /tmp, Ubuntu cleans it by itself
  mkdir -p "$OUT"
  curl -fL "$URL/$N.tar.bz2" -o "$T/m.tar.bz2"
  curl -fL "$URL/silero_vad.onnx" -o "$OUT/silero_vad.onnx"
  python3 -m tarfile -e "$T/m.tar.bz2" "$T"
  for p in encoder decoder joiner; do mv "$T/$N/$p"*.onnx "$OUT/$p.onnx"; done
  mv "$T/$N/tokens.txt" "$OUT/"
  python3 - "$T/$N/bpe.model" "$OUT/bpe.vocab" <<'PY'
import sys
import sentencepiece
p = sentencepiece.SentencePieceProcessor()
p.load(sys.argv[1])
with open(sys.argv[2], "w", encoding="utf-8") as f:
    f.writelines(f"{p.id_to_piece(i)}\t{p.get_score(i)}\n" for i in range(p.get_piece_size()))
PY
fi
python3 -c "import sherpa_onnx; print('Giọng nói: OK')"
