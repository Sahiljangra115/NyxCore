#ifndef AUTOENCODER_H
#define AUTOENCODER_H

// Per-topic feature normalization bounds for the shared autoencoder.
// Topics publish at different healthy baselines (20/10/50 Hz), so each maps
// its features into the same [0,1] space before the shared forward pass;
// healthy rate lands at 0.5 when range = 2x baseline.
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
