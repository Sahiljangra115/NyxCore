#ifndef AUTOENCODER_H
#define AUTOENCODER_H

// Computes the reconstruction error of a 4-feature sample vector
float autoencoder_score(const float features[4]);

// Maps reconstruction error to classification level: 0 = OK, 1 = WARN, 2 = ERROR
int autoencoder_level(float score);

#endif // AUTOENCODER_H
