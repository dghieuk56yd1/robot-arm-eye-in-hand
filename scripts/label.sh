#!/bin/bash
# Chụp ảnh từ camera trên tay và khoanh vật để train (cần camera.sh đang chạy):   ./scripts/label.sh
source "$(dirname "$0")/_env.sh"
cd "$REPO" && exec python3 tools/label.py
