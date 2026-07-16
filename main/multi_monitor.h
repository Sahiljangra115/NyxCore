#ifndef MULTI_MONITOR_H
#define MULTI_MONITOR_H

#include "anomaly.h"
#include "autoencoder.h"
#include <stdbool.h>
#include <stdint.h>

#define MAX_TOPICS 4
#define TOPIC_NAME_MAX 64
#define HEARTBEAT_TIMEOUT_US 3000000 // 3.0 seconds in microseconds
#define SILENCE_SENTINEL_SCORE 999.0f // score override for a silent topic

typedef struct {
    char topic_name[TOPIC_NAME_MAX];
    mahalanobis_model_t model;   // Stage A
    ae_norm_t ae_norm;           // Stage B per-topic normalization
    int64_t last_msg_time_us;
    float last_score;            // Stage A Mahalanobis distance
    int last_level;              // Stage A level
    float last_ae_score;         // Stage B reconstruction error
    int last_ae_level;           // Stage B level
    bool active;
    bool silent;
} monitored_topic_t;

typedef struct {
    monitored_topic_t topics[MAX_TOPICS];
    uint8_t num_topics;
    int64_t monitor_start_time_us; // first compute timestamp (used for startup no-message timeout)
    float aggregate_score;         // worst Stage A score across topics
    float aggregate_ae_score;      // worst Stage B score across topics
    int aggregate_level;           // worst per-topic level, both stages considered
} multi_monitor_t;

// Initialize the multi-topic monitor structure
void multi_monitor_init(multi_monitor_t *mm);

// Reset runtime state (scores, silence flags, timestamps) keeping registered topics
void multi_monitor_reset(multi_monitor_t *mm);

// Add a topic to be monitored, with its Stage A model and Stage B normalization
int multi_monitor_add_topic(multi_monitor_t *mm, const char *name,
                            const mahalanobis_model_t *model,
                            const ae_norm_t *ae_norm);

// Record the receipt of a feature message on a specific topic index
void multi_monitor_record_message(multi_monitor_t *mm, uint8_t idx, int64_t ts_us);

// Evaluate all monitored topics, checking for silence and updating aggregate status
void multi_monitor_compute(multi_monitor_t *mm, int64_t now_us);

#endif // MULTI_MONITOR_H
