#!/usr/bin/env python3
"""
Train the Stage B tiny autoencoder (4 -> 3 -> 4, float32) on a serial
calibration log and write main/ae_params.h directly (no hand-pasting).

Thresholds are taken from a held-out validation split, not the training set,
to avoid overfitting them low (the old over-aggression failure mode).
"""

import argparse
import sys

import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim

import wraith_common

AE_HEADER_PATH = wraith_common.REPO_ROOT / "main" / "ae_params.h"


class TinyAutoencoder(nn.Module):
    def __init__(self):
        super().__init__()
        self.encoder = nn.Linear(4, 3)
        self.decoder = nn.Linear(3, 4)

    def forward(self, x):
        z = torch.tanh(self.encoder(x))
        return self.decoder(z)


def write_ae_header(enc_w, enc_b, dec_w, dec_b, warn, error, provenance,
                    path=AE_HEADER_PATH):
    def row(vals):
        return ", ".join(f"{v:.6f}f" for v in vals)

    lines = [
        "#ifndef AE_PARAMS_H",
        "#define AE_PARAMS_H",
        "",
        "// Autoencoder (Stage B) trained constants, float32. 31 parameters, 124 B.",
        "// Weights are shared across topics; per-topic normalization bounds",
        "// live in model_params.h (generated alongside the Mahalanobis models).",
        "// Every feature is sigma-standardized there, so all three topics present",
        "// the same healthy point (0.5 in all four dims) to this one model.",
        "//",
        "// GENERATED FILE -- do not hand-edit.",
        "// Regenerate with: python3 scripts/train_autoencoder.py <log> --topic <name>",
        "//",
        f"// PROVENANCE: {provenance}",
        "",
        "static const float enc_weights[3][4] = {",
    ]
    for i in range(3):
        lines.append(f"    {{{row(enc_w[i])}}},")
    lines += [
        "};",
        f"static const float enc_bias[3] = {{{row(enc_b)}}};",
        "",
        "static const float dec_weights[4][3] = {",
    ]
    for i in range(4):
        lines.append(f"    {{{row(dec_w[i])}}},")
    lines += [
        "};",
        f"static const float dec_bias[4] = {{{row(dec_b)}}};",
        "",
        f"static const float AE_WARN_THRESHOLD = {warn:.6f}f;",
        f"static const float AE_ERROR_THRESHOLD = {error:.6f}f;",
        "",
        "#endif // AE_PARAMS_H",
    ]
    with open(path, "w") as fp:
        fp.write("\n".join(lines) + "\n")


def main():
    parser = argparse.ArgumentParser(description="Train Stage B tiny autoencoder")
    parser.add_argument("logfile", nargs="?",
                        help="ESP32 serial calibration log (omit with --synthetic)")
    parser.add_argument("--topic", required=True, choices=["cmd_vel", "scan", "odom"],
                        help="topic the calibration log was recorded from "
                             "(selects per-topic normalization bounds)")
    parser.add_argument("--synthetic", type=int, metavar="N",
                        help="skip the log and draw N healthy samples from the "
                             "topic's model (mean + sigma from inv_cov). Produces "
                             "PLACEHOLDER weights. Needed because the firmware "
                             "emits no parseable calibration log yet, so without "
                             "this the weights cannot be regenerated at all when "
                             "the normalization changes.")
    # 500 was undertrained: loss stalled at 0.005 against a theoretical floor
    # of ~0.0017 (a 3-latent model must lose one principal direction of a 4-D
    # blob and no more). Undertrained weights inflate the validation
    # percentiles, which silently pushes the thresholds up and blunts Stage B.
    parser.add_argument("--epochs", type=int, default=4000)
    parser.add_argument("--val-fraction", type=float, default=0.2,
                        help="held-out fraction used only for thresholds")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--dry-run", action="store_true",
                        help="train and report but do not write ae_params.h")
    args = parser.parse_args()

    topic_model = wraith_common.load_models()[args.topic]

    if args.synthetic:
        if args.logfile:
            print("ERROR: pass a logfile or --synthetic, not both.")
            sys.exit(1)
        sigma = wraith_common.model_sigma(topic_model)
        rng_syn = np.random.default_rng(args.seed)
        raw_data = rng_syn.normal(topic_model["mean"], sigma, size=(args.synthetic, 4))
        print(f"Drew {len(raw_data)} SYNTHETIC healthy samples for {args.topic} "
              f"(mean={topic_model['mean']}, sigma={sigma})")
        print("These weights are placeholders. They encode the normalization, "
              "not real traffic structure.")
    else:
        if not args.logfile:
            print("ERROR: need a calibration log, or --synthetic N.")
            sys.exit(1)
        raw_data = np.array(wraith_common.parse_serial_log(args.logfile))
        print(f"Loaded {len(raw_data)} samples from {args.logfile}")

    if len(raw_data) < 10:
        print("ERROR: Need at least 10 samples to train model.")
        sys.exit(1)

    # Per-topic normalization, same bounds the firmware uses (model_params.h).
    # Every feature is sigma-standardized, so healthy lands at 0.5 in all four
    # dimensions for every topic and the weights transfer across topics.
    norm = wraith_common.ae_norm_for(topic_model)
    mins = np.array(norm["norm_min"])
    ranges = np.array(norm["norm_range"])

    data = np.clip((raw_data - mins) / ranges, 0.0, 1.0)

    # Held-out split: thresholds must come from data the model never trained on.
    rng = np.random.default_rng(args.seed)
    idx = rng.permutation(len(data))
    n_val = max(1, int(len(data) * args.val_fraction))
    val_t = torch.FloatTensor(data[idx[:n_val]])
    train_t = torch.FloatTensor(data[idx[n_val:]])
    print(f"Split: {len(train_t)} train / {len(val_t)} validation")

    torch.manual_seed(args.seed)
    model = TinyAutoencoder()
    optimizer = optim.Adam(model.parameters(), lr=0.01)
    criterion = nn.MSELoss()

    print("Training autoencoder...")
    for epoch in range(args.epochs):
        model.train()
        optimizer.zero_grad()
        output = model(train_t)
        loss = criterion(output, train_t)
        loss.backward()
        optimizer.step()
        if (epoch + 1) % 100 == 0:
            print(f"  Epoch {epoch+1}/{args.epochs}, Loss: {loss.item():.6f}")

    # Thresholds from validation reconstruction errors.
    model.eval()
    with torch.no_grad():
        recon = model(val_t)
        errors = torch.sum((val_t - recon) ** 2, dim=1).numpy()

    warn_threshold = float(np.percentile(errors, 95))
    error_threshold = float(np.percentile(errors, 99))

    # Safeguard thresholds if they are extremely close to zero, then keep the
    # tiers strictly separated (flooring warn alone can collapse warn == error).
    if warn_threshold < 0.005:
        warn_threshold = 0.01
    if error_threshold < 0.01:
        error_threshold = 0.03
    error_threshold = max(error_threshold, warn_threshold + 0.01)

    print(f"\nModel Thresholds (from validation split):")
    print(f"  WARN:  {warn_threshold:.6f}")
    print(f"  ERROR: {error_threshold:.6f}")

    if args.dry_run:
        print("\n--dry-run: ae_params.h left untouched.")
        return

    provenance = (
        f"SYNTHETIC PLACEHOLDER, {args.synthetic} Gaussian samples drawn from the "
        f"{args.topic} model (seed {args.seed}). Not real traffic. Retrain on "
        f"measured features before quoting any result."
        if args.synthetic else
        f"trained on {args.logfile}, topic {args.topic}, seed {args.seed}"
    )
    write_ae_header(
        model.encoder.weight.detach().numpy(),
        model.encoder.bias.detach().numpy(),
        model.decoder.weight.detach().numpy(),
        model.decoder.bias.detach().numpy(),
        warn_threshold, error_threshold, provenance,
    )
    print(f"\nWrote {AE_HEADER_PATH}")
    print("Rebuild + flash the firmware to apply.")


if __name__ == '__main__':
    main()
