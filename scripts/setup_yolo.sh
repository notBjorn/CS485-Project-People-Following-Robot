#!/usr/bin/env bash
# One-time setup for YOLO (people_follower/object_detection).
#
# Creates a Python virtual environment at .venv-yolo with Ultralytics (PyTorch with
# CUDA, about 3 GB). Both are git-ignored. object_detection uses the household-object
# model committed in src/people_follower/models; pass a model name (e.g. yolo26n.pt) to
# also download a stock YOLO model into models/.
# Ubuntu 24.04 doesn't allow pip installs into the system Python, hence the venv; it
# is made with --system-site-packages so it still sees ROS 2 (rclpy, cv_bridge).
#
# --notebooks also installs JupyterLab, FiftyOne and Matplotlib for the notebooks in
# notebooks/object_detection:  ./scripts/setup_yolo.sh --notebooks
#
# Needs python3.12-venv:  sudo apt install python3.12-venv
# Run again any time to update; it is safe to repeat.
set -e
source "$(dirname "$0")/env.sh"
NOTEBOOKS=false
MODEL=""
for arg in "$@"; do
    case "$arg" in
        --notebooks) NOTEBOOKS=true ;;
        *) MODEL="$arg" ;;
    esac
done

if ! python3 -c 'import ensurepip' 2>/dev/null; then
    echo "Python can't create virtual environments yet. Install it with:"
    echo "  sudo apt install python3.12-venv"
    exit 1
fi

if [ ! -x "$YOLO_VENV/bin/python" ]; then
    echo "Creating $YOLO_VENV ..."
    python3 -m venv --system-site-packages "$YOLO_VENV"
fi

echo "Installing Ultralytics (first time: several minutes, ~3 GB) ..."
"$YOLO_VENV/bin/python" -m pip install --upgrade pip
# numpy<2: ROS Jazzy's cv_bridge is built against Ubuntu's NumPy 1.x and fails to
# import next to NumPy 2. Headless OpenCV, so pip's OpenCV doesn't bring its own Qt.
"$YOLO_VENV/bin/python" -m pip install --upgrade ultralytics "numpy<2" opencv-python-headless

if $NOTEBOOKS; then
    echo "Installing JupyterLab, FiftyOne and Matplotlib for the notebooks ..."
    "$YOLO_VENV/bin/python" -m pip install --upgrade jupyterlab fiftyone "numpy<2"
    # Ubuntu's Matplotlib 3.6 is too old for Jupyter's inline plots, and pip counts it
    # as installed, so install the venv's own copy (and its kiwisolver) over it. Same for
    # Jinja2: Ubuntu's 3.1.2 is too old for pandas' table styling.
    "$YOLO_VENV/bin/python" -m pip install --upgrade --ignore-installed --no-deps matplotlib kiwisolver jinja2 markupsafe
    # Ubuntu's matplotlib-3.6.3-nspkg.pth loads its own mpl_toolkits at startup, which
    # breaks the newer Matplotlib's 3D plots. Loading the venv's copy first fixes it.
    site="$("$YOLO_VENV/bin/python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
    touch "$site/mpl_toolkits/__init__.py"
    echo "import mpl_toolkits  # load the venv's copy before Ubuntu's matplotlib-3.6.3-nspkg.pth does" \
        > "$site/00-mpl-toolkits-venv-first.pth"
fi

if [ -n "$MODEL" ]; then
    echo "Downloading $MODEL into $PROJECT_ROOT/models ..."
    mkdir -p "$PROJECT_ROOT/models"
    (cd "$PROJECT_ROOT/models" && "$YOLO_VENV/bin/python" -c "from ultralytics import YOLO; YOLO('$MODEL')")
fi

echo
echo "Checking the install:"
"$YOLO_VENV/bin/python" - <<PY
import numpy, torch, ultralytics, cv2
from cv_bridge import CvBridge
import rclpy
print(f"  ultralytics {ultralytics.__version__}, torch {torch.__version__}, numpy {numpy.__version__}, cv2 {cv2.__version__}")
print(f"  GPU: {torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'not available, will use the CPU'}")
print("  ROS 2 rclpy and cv_bridge import fine")
PY
[ -n "$MODEL" ] && ls -l "$PROJECT_ROOT/models/$MODEL"
echo "Done. Run ./scripts/build.sh, then ./scripts/launch_object_detection.sh"
