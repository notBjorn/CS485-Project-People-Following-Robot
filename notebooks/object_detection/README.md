# Object detection: current model vs HomeObjects-3K + Open Images

Compares the robot's current YOLO model (`homeobjects_pilot_best.pt`, 12 household
classes from HomeObjects-3K) with one trained on HomeObjects-3K plus 10 classes from
Open Images V7: person, bathtub, toilet, sink, nightstand, chest of drawers, cup,
refrigerator, oven and microwave.

| Notebook | What it does | Time |
|---|---|---|
| `1_prepare_datasets.ipynb` | Downloads HomeObjects-3K and the Open Images subset, converts them to YOLO format with shared class ids, writes the training YAMLs | ~30-60 min the first time (downloads) |
| `2_train.ipynb` | Trains `homeobjects-only` (12 classes, a fair re-run of the current model) and `merged` (22 classes) with identical settings | ~2-3.5 h on an RTX 3070 |
| `3_compare_models.ipynb` | Scores all three on HomeObjects val, Open Images val, TIAGo camera frames from the Gazebo house, and speed | ~5 min |

`household.py` holds the shared paths, class lists and Open Images name mapping.
Everything downloaded or trained goes in `datasets/` and `runs/` at the project root
(both git-ignored).

## Running

```bash
./scripts/setup_yolo.sh --notebooks      # once: YOLO + JupyterLab, FiftyOne, Matplotlib
source scripts/env.sh                    # only needed to capture sim frames in notebook 3
.venv-yolo/bin/jupyter lab notebooks/object_detection
```

setup_yolo.sh keeps NumPy below 2 (ROS 2 Jazzy's `cv_bridge` doesn't work with NumPy 2)
and works around Ubuntu's old system Matplotlib.
