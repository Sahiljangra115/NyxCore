#!/usr/bin/env python3
"""
Shared helpers for the Wraith offline pipeline.

scripts/model_params.json is the single source of truth for the per-topic
Mahalanobis models. main/model_params.h is GENERATED from it via
write_model_header(); firmware and every evaluation script therefore always
agree on constants.
"""

import json
import math
import re
from pathlib import Path

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPTS_DIR.parent
MODEL_JSON_PATH = SCRIPTS_DIR / "model_params.json"
MODEL_HEADER_PATH = REPO_ROOT / "main" / "model_params.h"
AE_HEADER_PATH = REPO_ROOT / "main" / "ae_params.h"

HEARTBEAT_TIMEOUT_S = 3
HEARTBEAT_TIMEOUT_US = HEARTBEAT_TIMEOUT_S * 1_000_000

# Regular expression to match ANSI escape codes (colors)
ANSI_ESCAPE_RE = re.compile(r'\x1B(?:[@-Z\\-_]|\[[0-?]*[ -/]*[@-~])')


def parse_serial_log(filepath):
    """Parse Rate/Jitter/Var/Gap lines from an ESP32 serial calibration log.

    Returns a list of [rate_hz, jitter_ms, payload_var, gap_rate] rows.
    """
    features = []
    with open(filepath, 'r') as f:
        for line in f:
            clean_line = ANSI_ESCAPE_RE.sub('', line)
            if 'wraith: Rate:' not in clean_line:
                continue
            parts = clean_line.strip().split('|')
            if len(parts) < 4:
                continue
            try:
                rate = float(parts[0].split('Rate:')[1].replace('Hz', '').strip())
                jitter = float(parts[1].split('Jitter:')[1].replace('ms', '').strip())
                var = float(parts[2].split('Var:')[1].strip())
                gap = float(parts[3].split('Gap:')[1].strip())
                features.append([rate, jitter, var, gap])
            except (ValueError, IndexError):
                continue
    return features


def load_models(path=MODEL_JSON_PATH):
    """Load per-topic Mahalanobis models from the JSON source of truth."""
    with open(path) as fp:
        return json.load(fp)


def save_models(models, path=MODEL_JSON_PATH):
    with open(path, "w") as fp:
        json.dump(models, fp, indent=2)
        fp.write("\n")


def mahalanobis_distance(model, x):
    """Full-matrix Mahalanobis distance, mirrors main/anomaly.c."""
    diff = [x[i] - model["mean"][i] for i in range(4)]
    d2 = 0.0
    for i in range(4):
        row_sum = 0.0
        for j in range(4):
            row_sum += model["inv_cov"][i][j] * diff[j]
        d2 += diff[i] * row_sum
    return math.sqrt(max(d2, 0.0))


def anomaly_level(model, distance):
    """Distance -> level, mirrors main/anomaly.c (0=OK, 1=WARN, 2=ERROR)."""
    if distance >= model["error_threshold"]:
        return 2
    if distance >= model["warn_threshold"]:
        return 1
    return 0


def level_for(model, x):
    return anomaly_level(model, mahalanobis_distance(model, x))


# ---------------------------------------------------------------------------
# Stage B mirror. Weights are parsed straight out of main/ae_params.h so the
# Python side can never drift from what the firmware actually runs.
# ---------------------------------------------------------------------------

_FLOATS_RE = re.compile(r"[-+]?\d+\.\d+")


def load_ae_params(path=AE_HEADER_PATH):
    text = Path(path).read_text()

    def block(name):
        m = re.search(rf"{name}\S*\s*=\s*\{{(.*?)\}};", text, re.DOTALL)
        return [float(v) for v in _FLOATS_RE.findall(m.group(1))]

    flat_enc = block("enc_weights")
    flat_dec = block("dec_weights")
    return {
        "enc_weights": [flat_enc[i * 4:(i + 1) * 4] for i in range(3)],
        "enc_bias": block("enc_bias"),
        "dec_weights": [flat_dec[i * 3:(i + 1) * 3] for i in range(4)],
        "dec_bias": block("dec_bias"),
        # float32-rounded so threshold comparisons match the firmware exactly
        "warn_threshold": float(np.float32(_FLOATS_RE.search(
            re.search(r"AE_WARN_THRESHOLD\s*=\s*([-\d.]+)f", text).group(1)).group(0))),
        "error_threshold": float(np.float32(_FLOATS_RE.search(
            re.search(r"AE_ERROR_THRESHOLD\s*=\s*([-\d.]+)f", text).group(1)).group(0))),
    }


def ae_score(model, x, ae):
    """Mirror of autoencoder_score() in main/autoencoder.c.

    Computed in float32 like the firmware (tanhf etc.), so samples near the
    thresholds classify identically on-device and offline.
    """
    inp = ae_normalize(model, x)
    enc_w = np.asarray(ae["enc_weights"], dtype=np.float32)
    enc_b = np.asarray(ae["enc_bias"], dtype=np.float32)
    dec_w = np.asarray(ae["dec_weights"], dtype=np.float32)
    dec_b = np.asarray(ae["dec_bias"], dtype=np.float32)
    hidden = np.tanh(enc_w @ inp + enc_b)
    out = dec_w @ hidden + dec_b
    diff = inp - out
    return float(np.dot(diff, diff))


def ae_level(score, ae):
    if score >= ae["error_threshold"]:
        return 2
    if score >= ae["warn_threshold"]:
        return 1
    return 0


def level_for_dual(model, x, ae):
    """Combined per-topic level, mirrors the firmware: max of both stages."""
    return max(level_for(model, x), ae_level(ae_score(model, x, ae), ae))


def ae_norm_for(model):
    """Per-topic autoencoder normalization bounds, derived from the model mean.

    Rate range = 2x healthy baseline so healthy traffic lands at 0.5 for
    every topic (a shared [0,1] input space is what lets one autoencoder
    serve all topics). Jitter/var/gap use fixed physical ranges.
    """
    return {
        "norm_min": [0.0, 0.0, 0.0, 0.0],
        "norm_range": [2.0 * model["mean"][0], 20.0, 1000.0, 1.0],
    }


def ae_normalize(model, x):
    """Mirror of the firmware's per-topic normalization + clamp (float32)."""
    norm = ae_norm_for(model)
    v = ((np.asarray(x, dtype=np.float32) - np.asarray(norm["norm_min"], dtype=np.float32))
         / np.asarray(norm["norm_range"], dtype=np.float32))
    return np.clip(v, np.float32(0.0), np.float32(1.0))


def write_model_header(models, path=MODEL_HEADER_PATH):
    """Regenerate main/model_params.h from the JSON models."""
    lines = [
        "#ifndef MODEL_PARAMS_H",
        "#define MODEL_PARAMS_H",
        "",
        '#include "anomaly.h"',
        '#include "autoencoder.h"',
        "",
        "// Per-topic Mahalanobis models + autoencoder normalization bounds.",
        "//",
        "// GENERATED FILE -- do not hand-edit.",
        "// Source of truth: scripts/model_params.json",
        "// Regenerate with:  python3 scripts/compute_mahalanobis.py",
        "",
    ]
    for topic, m in models.items():
        mean = ", ".join(f"{v:.6f}f" for v in m["mean"])
        lines.append(f"static const mahalanobis_model_t {topic}_model = {{")
        lines.append(f"    .mean = {{{mean}}},")
        lines.append("    .inv_cov = {")
        for row in m["inv_cov"]:
            row_str = ", ".join(f"{v:.6f}f" for v in row)
            lines.append(f"        {{{row_str}}},")
        lines.append("    },")
        lines.append(f"    .warn_threshold = {m['warn_threshold']:.4f}f,")
        lines.append(f"    .error_threshold = {m['error_threshold']:.4f}f,")
        lines.append("};")
        lines.append("")
        norm = ae_norm_for(m)
        nmin = ", ".join(f"{v:.6f}f" for v in norm["norm_min"])
        nrange = ", ".join(f"{v:.6f}f" for v in norm["norm_range"])
        lines.append(f"static const ae_norm_t {topic}_ae_norm = {{")
        lines.append(f"    .norm_min = {{{nmin}}},")
        lines.append(f"    .norm_range = {{{nrange}}},")
        lines.append("};")
        lines.append("")
    lines.append("#endif // MODEL_PARAMS_H")
    with open(path, "w") as fp:
        fp.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    # Self-check: JSON loads, distance math matches a hand-computed case.
    models = load_models()
    assert set(models) == {"cmd_vel", "scan", "odom"}
    m = models["cmd_vel"]
    assert mahalanobis_distance(m, m["mean"]) == 0.0
    # rate off by 3 with unit inverse variance -> distance 3 -> WARN
    x = [m["mean"][0] + 3.0, m["mean"][1], m["mean"][2], m["mean"][3]]
    d = mahalanobis_distance(m, x)
    assert abs(d - 3.0) < 1e-6 and anomaly_level(m, d) == 1
    # Stage B mirror: healthy mean scores OK, gross anomaly flags, all topics
    ae = load_ae_params()
    assert len(ae["enc_weights"]) == 3 and len(ae["dec_weights"]) == 4
    for topic, mod in models.items():
        assert ae_level(ae_score(mod, mod["mean"], ae), ae) == 0, topic
        gross = [mod["mean"][0] * 0.2, 85.0, 2000.0, 0.75]
        assert level_for_dual(mod, gross, ae) == 2, topic
    print("wraith_common self-check OK")
