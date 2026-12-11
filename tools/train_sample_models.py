"""Train the three tiny sample models that have no public TFLite Micro counterpart.

    python -I tools/train_sample_models.py [OUT_DIR]

writes to OUT_DIR (default samples/models):

* waveform_denoise.tflite  - tflite_waveform: float32 [1, 256] -> float32 [1, 256],
  a 1-D convolution that removes white noise from a sum of sines (samples scaled
  to -1..1).
* text_intent.tflite + text_vocab.txt - tflite_text: int32 [1, 16] token ids ->
  float32 [1, 3] logits (on, off, query) for short smart-home commands.
* segment_shapes.tflite - tflite_segmentation: float32 [1, 64, 64, 3] image
  (0..1) -> float32 [1, 64, 64, 3] class scores (background, circle, square).

The data is synthetic and generated here, so the models are licence free. They
show the input and output layout of each component; they are not meant to be
accurate on real data. Only operators that TFLite Micro supports are used.
"""

from pathlib import Path
import random
import sys

import numpy as np
import tensorflow as tf

SAMPLES = 256
TEXT_LENGTH = 16
IMAGE = 64
SEED = 7


class Embed(tf.keras.layers.Layer):
    """Embedding through tf.gather; Keras 3's Embedding adds SELECT, which TFLite Micro lacks."""

    def __init__(self, vocabulary: int, width: int, **kwargs):
        super().__init__(**kwargs)
        self.vocabulary, self.width = vocabulary, width

    def build(self, input_shape):
        self.table = self.add_weight(
            shape=(self.vocabulary, self.width), initializer="uniform", name="table"
        )

    def call(self, ids):
        return tf.gather(self.table, ids)


class Upsample(tf.keras.layers.Layer):
    """Nearest-neighbour x2 through tf.image.resize; UpSampling2D adds TILE, which TFLite Micro lacks."""

    def call(self, x):
        shape = x.shape
        return tf.image.resize(x, (shape[1] * 2, shape[2] * 2), method="nearest")


def convert(model: tf.keras.Model, path: Path) -> None:
    converter = tf.lite.TFLiteConverter.from_keras_model(model)
    path.write_bytes(converter.convert())
    print(f"{path}: {path.stat().st_size} bytes")


def waveform(out: Path) -> None:
    rng = np.random.default_rng(SEED)
    t = np.arange(SAMPLES) / 16000.0

    def batch(count: int) -> tuple[np.ndarray, np.ndarray]:
        clean = np.zeros((count, SAMPLES))
        for k in range(count):
            for _ in range(rng.integers(1, 4)):
                clean[k] += rng.uniform(0.1, 0.4) * np.sin(
                    2 * np.pi * rng.uniform(200, 2000) * t + rng.uniform(0, 6.28)
                )
        noisy = clean + rng.normal(0, 0.15, clean.shape)
        return noisy.astype("float32"), clean.astype("float32")

    x, y = batch(4000)
    inputs = tf.keras.Input((SAMPLES,), batch_size=1)
    h = tf.keras.layers.Reshape((SAMPLES, 1))(inputs)
    h = tf.keras.layers.Conv1D(16, 9, padding="same", activation="relu")(h)
    h = tf.keras.layers.Conv1D(16, 9, padding="same", activation="relu")(h)
    h = tf.keras.layers.Conv1D(1, 9, padding="same")(h)
    outputs = tf.keras.layers.Reshape((SAMPLES,))(h)
    model = tf.keras.Model(inputs, outputs)
    model.compile("adam", "mse")
    model.fit(x, y, epochs=8, batch_size=64, verbose=0)
    print("waveform mse", model.evaluate(*batch(200), verbose=0))
    convert(model, out / "waveform_denoise.tflite")


ON = ["turn on the {d}", "switch on the {d}", "please turn the {d} on", "enable the {d}", "start the {d}", "{d} on please"]
OFF = ["turn off the {d}", "switch off the {d}", "please turn the {d} off", "disable the {d}", "stop the {d}", "{d} off please"]
QUERY = ["is the {d} on", "what is the {d} status", "is the {d} running", "how is the {d}", "check the {d}", "tell me about the {d}"]
DEVICES = ["light", "fan", "heater", "tv", "lamp", "radio", "kettle", "pump", "oven", "boiler", "speaker", "router"]


def text(out: Path) -> None:
    random.seed(SEED)
    sentences = []
    for label, templates in enumerate((ON, OFF, QUERY)):
        for template in templates:
            for device in DEVICES:
                sentences.append((template.format(d=device), label))
    words = sorted({w for s, _ in sentences for w in s.split()})
    vocab = ["[PAD]", "[UNK]", "[CLS]", "[SEP]", *words]
    (out / "text_vocab.txt").write_text("\n".join(vocab) + "\n", encoding="utf-8")
    index = {w: i for i, w in enumerate(vocab)}

    def encode(sentence: str) -> list[int]:
        ids = [index["[CLS]"], *(index.get(w, index["[UNK]"]) for w in sentence.split()), index["[SEP]"]]
        return ids + [index["[PAD]"]] * (TEXT_LENGTH - len(ids))

    x = np.array([encode(s) for s, _ in sentences], dtype="int32")
    y = np.array([label for _, label in sentences])
    inputs = tf.keras.Input((TEXT_LENGTH,), batch_size=1, dtype="int32")
    h = Embed(len(vocab), 16)(inputs)
    h = tf.keras.layers.Conv1D(24, 3, padding="same", activation="relu")(h)
    h = tf.keras.layers.GlobalMaxPooling1D()(h)
    outputs = tf.keras.layers.Dense(3)(h)
    model = tf.keras.Model(inputs, outputs)
    model.compile("adam", tf.keras.losses.SparseCategoricalCrossentropy(from_logits=True), metrics=["accuracy"])
    model.fit(x, y, epochs=60, batch_size=16, verbose=0)
    print("text accuracy", model.evaluate(x, y, verbose=0)[1])
    convert(model, out / "text_intent.tflite")


def segmentation(out: Path) -> None:
    rng = np.random.default_rng(SEED)
    yy, xx = np.mgrid[:IMAGE, :IMAGE]

    def batch(count: int) -> tuple[np.ndarray, np.ndarray]:
        images = rng.uniform(0.0, 0.3, (count, IMAGE, IMAGE, 3)).astype("float32")
        labels = np.zeros((count, IMAGE, IMAGE), dtype="int32")
        for k in range(count):
            for _ in range(rng.integers(1, 3)):
                cx, cy = rng.integers(12, IMAGE - 12, 2)
                r = rng.integers(6, 12)
                colour = rng.uniform(0.6, 1.0, 3)
                if rng.random() < 0.5:
                    mask, cls = (xx - cx) ** 2 + (yy - cy) ** 2 < r * r, 1
                else:
                    mask, cls = (abs(xx - cx) < r) & (abs(yy - cy) < r), 2
                images[k][mask] = colour
                labels[k][mask] = cls
        return images, labels

    x, y = batch(1500)
    inputs = tf.keras.Input((IMAGE, IMAGE, 3), batch_size=1)
    h = tf.keras.layers.Conv2D(12, 3, padding="same", activation="relu")(inputs)
    h = tf.keras.layers.Conv2D(16, 3, strides=2, padding="same", activation="relu")(h)
    h = tf.keras.layers.Conv2D(24, 3, strides=2, padding="same", activation="relu")(h)
    h = Upsample()(h)
    h = tf.keras.layers.Conv2D(16, 3, padding="same", activation="relu")(h)
    h = Upsample()(h)
    h = tf.keras.layers.Conv2D(12, 3, padding="same", activation="relu")(h)
    outputs = tf.keras.layers.Conv2D(3, 1, activation="softmax")(h)
    model = tf.keras.Model(inputs, outputs)
    model.compile("adam", "sparse_categorical_crossentropy", metrics=["accuracy"])
    model.fit(x, y, epochs=12, batch_size=32, verbose=0)
    vx, vy = batch(100)
    print("segmentation pixel accuracy", model.evaluate(vx, vy, verbose=0)[1])
    convert(model, out / "segment_shapes.tflite")


if __name__ == "__main__":
    target = Path(sys.argv[1] if len(sys.argv) > 1 else "samples/models")
    target.mkdir(parents=True, exist_ok=True)
    tf.keras.utils.set_random_seed(SEED)
    waveform(target)
    text(target)
    segmentation(target)
