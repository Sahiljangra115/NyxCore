#ifndef AUTOENCODER_H
#define AUTOENCODER_H

// Per-topic feature normalization bounds for the shared autoencoder.
// Every feature is standardized by that topic's own mean and sigma: healthy
// lands at 0.5 and +/- 6 sigma spans [0, 1]. All three topics therefore
// present an identical healthy point to the shared forward pass, which is
// what makes one set of weights valid for all of them.
// norm_min is negative for features whose healthy mean sits near zero
// (payload variance, gap rate). That is intended; the clamp bounds it.
typedef struct {
    float norm_min[4];
    float norm_range[4];
} ae_norm_t;

// Computes the reconstruction error of a 4-feature sample vector,
// normalized with the given per-topic bounds
float autoencoder_score(const float features[4], const ae_norm_t *norm);

// Maps reconstruction error to classification level: 0 = OK, 1 = WARN, 2 = ERROR
int autoencoder_level(float score);

#endif // AUTOENCODER_H
