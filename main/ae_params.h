#ifndef AE_PARAMS_H
#define AE_PARAMS_H

// Autoencoder (Stage B) trained constants, float32. 31 parameters, 124 B.
// Weights are shared across topics; per-topic normalization bounds
// live in model_params.h (generated alongside the Mahalanobis models).
// Every feature is sigma-standardized there, so all three topics present
// the same healthy point (0.5 in all four dims) to this one model.
//
// GENERATED FILE -- do not hand-edit.
// Regenerate with: python3 scripts/train_autoencoder.py <log> --topic <name>
//
// PROVENANCE: SYNTHETIC PLACEHOLDER, 4000 Gaussian samples drawn from the cmd_vel model (seed 42). Not real traffic. Retrain on measured features before quoting any result.

static const float enc_weights[3][4] = {
    {0.146315f, 0.342735f, 0.064723f, -1.102143f},
    {0.456795f, 0.736701f, -0.032926f, 0.234180f},
    {0.243804f, -0.524699f, 1.007155f, 0.133276f},
};
static const float enc_bias[3] = {0.379316f, -0.279018f, 0.083960f};

static const float dec_weights[4][3] = {
    {0.136516f, 0.796077f, 0.433211f},
    {0.190317f, 0.993763f, -0.232277f},
    {0.177490f, 0.268236f, 1.040037f},
    {-0.839146f, 0.431102f, 0.046004f},
};
static const float dec_bias[4] = {-0.033111f, 0.199446f, -0.111047f, 0.395941f};

static const float AE_WARN_THRESHOLD = 0.024169f;
static const float AE_ERROR_THRESHOLD = 0.040401f;

#endif // AE_PARAMS_H
