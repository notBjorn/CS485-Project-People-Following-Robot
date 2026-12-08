"""Shared settings and helpers for the object detection notebooks.

Classes 0-11 are HomeObjects-3K's, in its order (the same as the current model,
src/people_follower/models/homeobjects_pilot_best.pt). Classes 12+ are new, taken from
Open Images V7. Keeping 0-11 unchanged means a class id means the same thing in every
model, so per-class results line up.
"""

import os
import random
import shutil
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DATA = PROJECT_ROOT / 'datasets'               # git-ignored
RUNS = PROJECT_ROOT / 'runs' / 'household'     # git-ignored

HOMEOBJECTS = DATA / 'homeobjects-3K'
HOMEOBJECTS_URL = 'https://github.com/ultralytics/assets/releases/download/v0.0.0/homeobjects-3K.zip'
OI_ZOO = DATA / 'open-images-zoo'              # raw Open Images download (FiftyOne)
OI_YOLO = DATA / 'open-images-household'       # Open Images subset in YOLO format, our ids
SIM_FRAMES = DATA / 'sim-frames'               # camera frames from the Gazebo house
EVAL = DATA / 'eval'                           # per-model evaluation copies (see eval_set)

CURRENT_MODEL = PROJECT_ROOT / 'src' / 'people_follower' / 'models' / 'homeobjects_pilot_best.pt'

HOMEOBJECTS_CLASSES = [
    'bed', 'sofa', 'chair', 'table', 'lamp', 'tv', 'laptop', 'wardrobe', 'window',
    'door', 'potted plant', 'photo frame',
]

# New class -> the Open Images classes that mean it. Images are downloaded per new class.
NEW_CLASSES = {
    'person': ['Person', 'Man', 'Woman', 'Boy', 'Girl'],
    'bathtub': ['Bathtub'],
    'toilet': ['Toilet'],
    'sink': ['Sink'],
    'nightstand': ['Nightstand'],
    'chest of drawers': ['Chest of drawers'],
    'cup': ['Coffee cup', 'Mug'],
    'refrigerator': ['Refrigerator'],
    'oven': ['Oven'],
    'microwave': ['Microwave oven'],
}

# Open Images classes that mean one of the HomeObjects classes. The downloaded images
# often contain these too (a bathroom photo with a door), and they're labelled with them
# so the model isn't taught that, say, a chair in an Open Images photo is background.
OI_FOR_HOMEOBJECTS = {
    'bed': ['Bed'],
    'sofa': ['Couch', 'Sofa bed', 'Studio couch'],
    'chair': ['Chair'],
    'table': ['Table', 'Coffee table', 'Kitchen & dining room table'],
    'lamp': ['Lamp'],
    'tv': ['Television'],
    'laptop': ['Laptop'],
    'wardrobe': ['Wardrobe'],
    'window': ['Window'],
    'door': ['Door'],
    'potted plant': ['Houseplant'],
    'photo frame': ['Picture frame'],
}

ALL_CLASSES = HOMEOBJECTS_CLASSES + list(NEW_CLASSES)
CLASS_ID = {name: i for i, name in enumerate(ALL_CLASSES)}
OI_TO_ID = {oi: CLASS_ID[ours]
            for table in (OI_FOR_HOMEOBJECTS, NEW_CLASSES)
            for ours, ois in table.items() for oi in ois}

IMAGE_EXTS = {'.jpg', '.jpeg', '.png', '.bmp', '.webp'}


def write_yaml(path, names, train=None, val=None):
    """Write an Ultralytics dataset YAML. train/val: one path or a list of paths."""
    import yaml
    data = {'names': dict(enumerate(names))}
    if train is not None:
        data['train'] = [str(p) for p in train] if isinstance(train, (list, tuple)) else str(train)
    if val is not None:
        data['val'] = [str(p) for p in val] if isinstance(val, (list, tuple)) else str(val)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    return path


def labels_dir(images_dir):
    """Where Ultralytics looks for an image folder's labels (.../images/x -> .../labels/x)."""
    parts = list(Path(images_dir).parts)
    i = len(parts) - 1 - parts[::-1].index('images')
    parts[i] = 'labels'
    return Path(*parts)


def eval_set(name, images_dir, model_names):
    """Make an evaluation copy of a dataset that only has the classes a model knows.

    Ultralytics validation needs the dataset's classes to match the model's. Every
    model here uses the same ids for the same classes, so it's enough to drop labels the
    model has no class for. Images are linked, not copied. Returns the YAML path.
    """
    images_dir = Path(images_dir)
    keep = set(range(len(model_names)))
    out = EVAL / name
    if out.exists():
        shutil.rmtree(out)
    (out / 'images').mkdir(parents=True)
    (out / 'labels').mkdir(parents=True)
    src_labels = labels_dir(images_dir)
    for img in sorted(images_dir.iterdir()):
        if img.suffix.lower() not in IMAGE_EXTS:
            continue
        os.symlink(img.resolve(), out / 'images' / img.name)
        lbl = src_labels / (img.stem + '.txt')
        lines = []
        if lbl.exists():
            lines = [l for l in lbl.read_text().splitlines()
                     if l.strip() and int(l.split()[0]) in keep]
        (out / 'labels' / (img.stem + '.txt')).write_text('\n'.join(lines) + ('\n' if lines else ''))
    return write_yaml(out / 'data.yaml', model_names, train=out / 'images', val=out / 'images')


def count_instances(images_dir, names):
    """Images and boxes per class in a YOLO dataset folder: {class: (images, boxes)}."""
    images = {n: 0 for n in names}
    boxes = {n: 0 for n in names}
    for lbl in labels_dir(images_dir).glob('*.txt'):
        ids = [int(l.split()[0]) for l in lbl.read_text().splitlines() if l.strip()]
        for i in ids:
            boxes[names[i]] += 1
        for i in set(ids):
            images[names[i]] += 1
    return {n: (images[n], boxes[n]) for n in names}


def sample_images(folder, n, seed=0):
    files = sorted(p for p in Path(folder).iterdir() if p.suffix.lower() in IMAGE_EXTS)
    random.Random(seed).shuffle(files)
    return files[:n]
