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
    # NaN fails every >= comparison and would fall through to 0 (healthy).
    # main/anomaly.c escalates instead; mirror that or the two disagree
    # exactly on corrupted input.
    if math.isnan(distance):
        return 2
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
    # Same NaN escalation as main/autoencoder.c.
    if math.isnan(score):
        return 2
    if score >= ae["error_threshold"]:
        return 2
    if score >= ae["warn_threshold"]:
        return 1
    return 0


def level_for_dual(model, x, ae):
    """Combined per-topic level, mirrors the firmware: max of both stages."""
    return max(level_for(model, x), ae_level(ae_score(model, x, ae), ae))


def silence_level(last_msg_t, now_t, monitor_start_t, last_level, timeout):
    """Heartbeat verdict for one topic, mirrors multi_monitor_compute().

    Returns (level, timed_out). `last_msg_t` is None when no message has
    arrived yet, in which case the wait is measured from monitor start.
    Units are the caller's (seconds or microseconds), as long as `timeout`
    matches. Firmware compares strictly greater-than, so a topic exactly at
    the timeout is still considered alive.

    All three evaluators used to reimplement this inline, which meant a test
    could report 100% while agreeing only with its own copy of the rule.
    """
    if last_msg_t is not None:
        elapsed = now_t - last_msg_t
        timed_out = elapsed > timeout
        return (2 if timed_out else last_level), timed_out
    waited = now_t - monitor_start_t
    timed_out = waited > timeout
    return (2 if timed_out else last_level), timed_out


# Half-width, in sigmas, of the autoencoder's unclamped input window. Stage A
# calls 5 sigma an ERROR, so 6 leaves the whole decision band inside the
# window and saturates only where the verdict is already unambiguous.
AE_NORM_SIGMA_SPAN = 6.0


def model_sigma(model):
    """Marginal std dev per feature, from the inverse covariance diagonal.

    ponytail: assumes a near-diagonal inv_cov, which is what calibration
    currently produces. Invert the full matrix and take sqrt of the diagonal
    if real calibration ever yields strong cross-correlations.
    """
    return [1.0 / math.sqrt(model["inv_cov"][i][i]) for i in range(4)]


def ae_norm_for(model):
    """Per-topic autoencoder normalization bounds, derived from the model.

    Every feature is standardized by the topic's own mean and sigma:
    healthy sits at 0.5 and +/- AE_NORM_SIGMA_SPAN sigma spans [0, 1]. That
    puts ALL THREE topics on an identical healthy point in input space,
    which is the property that makes one shared autoencoder defensible.

    The previous scheme standardized only the rate (range = 2x baseline) and
    left jitter/var/gap on fixed physical ranges. Rate did land at 0.5, but
    jitter did not: healthy normalized to 0.075 / 0.100 / 0.025 for
    cmd_vel / scan / odom, so the three topics sat in different
    reconstruction regimes. Measured healthy scores were 1.4e-12, 7.3e-4 and
    2.9e-3, the last being 29% of the WARN threshold on perfectly healthy
    traffic. The shared model was only nominally shared.

    NOTE: norm_min goes negative for features whose healthy mean is near
    zero (payload variance, gap rate). That is intended and the firmware
    handles it; the clamp in autoencoder_score() still bounds the result.
    """
    sigma = model_sigma(model)
    span = AE_NORM_SIGMA_SPAN
    return {
        "norm_min": [model["mean"][i] - span * sigma[i] for i in range(4)],
        "norm_range": [2.0 * span * sigma[i] for i in range(4)],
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
    healthy_scores = []
    for topic, mod in models.items():
        # Normalization must put every topic on the SAME healthy point,
        # otherwise "one shared autoencoder" is not actually shared.
        assert all(abs(v - 0.5) < 1e-6 for v in ae_normalize(mod, mod["mean"])), topic
        s = ae_score(mod, mod["mean"], ae)
        healthy_scores.append(s)
        assert ae_level(s, ae) == 0, topic
        gross = [mod["mean"][0] * 0.2, 85.0, 2000.0, 0.75]
        assert level_for_dual(mod, gross, ae) == 2, topic
    assert max(healthy_scores) - min(healthy_scores) < 1e-9, healthy_scores
    # NaN escalates in both stages, same as the firmware
    nan_x = [float("nan"), m["mean"][1], m["mean"][2], m["mean"][3]]
    assert anomaly_level(m, mahalanobis_distance(m, nan_x)) == 2
    assert ae_level(ae_score(m, nan_x, ae), ae) == 2
    # Silence helper: strictly-greater-than timeout, start-time fallback
    assert silence_level(9, 12, 0, 0, 3) == (0, False)
    assert silence_level(9, 13, 0, 0, 3) == (2, True)
    assert silence_level(None, 3, 0, 0, 3) == (0, False)
    assert silence_level(None, 4, 0, 0, 3) == (2, True)
    print("wraith_common self-check OK")
