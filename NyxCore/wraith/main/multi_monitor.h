#ifndef MULTI_MONITOR_H
#define MULTI_MONITOR_H

#include "anomaly.h"
#include <stdbool.h>
#include <stdint.h>

#define MAX_TOPICS 4
#define TOPIC_NAME_MAX 64
#define HEARTBEAT_TIMEOUT_US 3000000 // 3.0 seconds in microseconds

typedef struct {
    char topic_name[TOPIC_NAME_MAX];
    mahalanobis_model_t model;
    int64_t last_msg_time_us;
    float last_score;
    int last_level;
    bool active;
    bool silent;
} monitored_topic_t;

typedef struct {
    monitored_topic_t topics[MAX_TOPICS];
    uint8_t num_topics;
    int64_t monitor_start_time_us; // first compute timestamp (used for startup no-message timeout)
    float aggregate_score;
    int aggregate_level;
} multi_monitor_t;

// Initialize the multi-topic monitor structure
void multi_monitor_init(multi_monitor_t *mm);

// Add a topic to be monitored alongside its baseline model
int multi_monitor_add_topic(multi_monitor_t *mm, const char *name, const mahalanobis_model_t *model);

// Record the receipt of a feature message on a specific topic index
void multi_monitor_record_message(multi_monitor_t *mm, uint8_t idx, int64_t ts_us);

// Evaluate all monitored topics, checking for silence, calculating distance, and updating aggregate status
void multi_monitor_compute(multi_monitor_t *mm, int64_t now_us);

#endif // MULTI_MONITOR_H
