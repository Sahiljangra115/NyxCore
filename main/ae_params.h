#ifndef AE_PARAMS_H
#define AE_PARAMS_H

// Autoencoder (Stage B) trained constants, float32.
// Weights are shared across topics; per-topic normalization bounds live in
// model_params.h (generated alongside the Mahalanobis models).
//
// GENERATED FILE -- do not hand-edit.
// Regenerate with: python3 scripts/train_autoencoder.py <log> --topic <name>
//
// NOTE: current weights are synthetic placeholders trained on mock
// calibration traffic. Retrain on real per-topic features in Phase R2.

static const float enc_weights[3][4] = {
    {-0.644980f, 0.237093f, 0.207535f, -0.266281f},
    {-0.175836f, -0.330293f, 0.183678f, 0.358405f},
    {0.267053f, 0.062360f, 0.312296f, 0.453631f},
};
static const float enc_bias[3] = {-0.525121f, -0.478903f, -0.023518f};

static const float dec_weights[4][3] = {
    {-0.680519f, -0.545555f, -0.148472f},
    {-0.159786f, 0.178561f, 0.016624f},
    {0.172769f, -0.201931f, 0.359315f},
    {-0.640382f, 0.367240f, -0.211682f},
};
static const float dec_bias[4] = {-0.235773f, 0.059210f, -0.030713f, -0.216515f};

static const float AE_WARN_THRESHOLD = 0.010000f;
static const float AE_ERROR_THRESHOLD = 0.030000f;

#endif // AE_PARAMS_H
