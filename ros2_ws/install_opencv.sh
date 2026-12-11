#!/bin/bash
# Builds the local OpenCV (/usr/local) used by aero_pursuit (cv::TrackerVit, >= 4.9).
# Inference runs on OpenCV DNN's native engine (built-in ONNX importer, OpenCV backend
# with a CPU/OpenCL target); ONNX Runtime/CUDA are not needed.
#   OPENCV_VERSION=4.9.0  WITH_CONTRIB=1 (extra modules; not used by aero_pursuit)
set -e

OPENCV_VERSION=${OPENCV_VERSION:-4.9.0}
WITH_CONTRIB=${WITH_CONTRIB:-0}
SRC_DIR=${SRC_DIR:-$HOME}

# 1. System dependencies
sudo apt update && sudo apt install -y build-essential cmake git pkg-config \
  libjpeg-dev libpng-dev libtiff-dev libavcodec-dev libavformat-dev libswscale-dev \
  libv4l-dev libxvidcore-dev libx264-dev libgtk-3-dev libatlas-base-dev gfortran \
  ocl-icd-opencl-dev

# 2. Sources
cd "$SRC_DIR"
rm -rf opencv opencv_contrib
git clone --depth 1 -b "$OPENCV_VERSION" https://github.com/opencv/opencv.git
EXTRA_ARGS=()
if [ "$WITH_CONTRIB" = "1" ]; then
  git clone --depth 1 -b "$OPENCV_VERSION" https://github.com/opencv/opencv_contrib.git
  EXTRA_ARGS+=(-D OPENCV_EXTRA_MODULES_PATH="$SRC_DIR/opencv_contrib/modules")
fi

# 3. Configuration (TrackerVit: video + dnn modules; OpenCL for the GPU backend)
mkdir -p "$SRC_DIR/opencv/build" && cd "$SRC_DIR/opencv/build"
cmake -D CMAKE_BUILD_TYPE=RELEASE \
      -D CMAKE_INSTALL_PREFIX=/usr/local \
      -D WITH_OPENCL=ON \
      -D BUILD_TESTS=OFF \
      -D BUILD_PERF_TESTS=OFF \
      -D BUILD_EXAMPLES=OFF \
      "${EXTRA_ARGS[@]}" ..

# 4. Build and install
make -j"$(nproc)"
sudo make install
sudo ldconfig

echo "OpenCV $OPENCV_VERSION installed in /usr/local."
