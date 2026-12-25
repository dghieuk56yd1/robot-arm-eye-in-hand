#!/bin/bash
# One-time: YOLO (ultralytics) + ByteTrack deps for the system Python used by ROS 2 Humble.
# numpy<2 keeps cv_bridge working. Large download (PyTorch), run it early.
set -e
python3 -m pip install --user --upgrade pip
# No NVIDIA card (e.g. an office laptop): small CPU-only PyTorch + OpenVINO (faster on a CPU)
if ! grep -qs 0x10de /sys/bus/pci/devices/*/vendor; then
  python3 -m pip install --user torch torchvision --index-url https://download.pytorch.org/whl/cpu || true
  python3 -m pip install --user "numpy<2" openvino || true
fi
python3 -m pip install --user "numpy<2" "ultralytics>=8.1" "lap>=0.5.12"
# colcon on Humble needs setuptools < 80, recent torch needs >= 77.0.3
python3 -m pip install --user "setuptools>=77.0.3,<80" "packaging>=24.2"   # new setuptools needs new packaging
python3 -c "import ultralytics, numpy, setuptools, torch; print('ultralytics', ultralytics.__version__, 'numpy', numpy.__version__, 'setuptools', setuptools.__version__, 'cuda', torch.cuda.is_available())"
