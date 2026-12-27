#!/bin/bash
# Quay video hoặc chụp ảnh từ camera trên tay, khoanh vật để train (camera phải đang chạy: start.sh hoặc camera.sh):   ./scripts/label.sh
source "$(dirname "$0")/_env.sh"
cd "$REPO" && exec python3 tools/label.py
