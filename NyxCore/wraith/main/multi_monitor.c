#include "multi_monitor.h"
#include <string.h>
#include "esp_log.h"

static const char *TAG = "multi_mon";

void multi_monitor_init(multi_monitor_t *mm)
{
    memset(mm, 0, sizeof(multi_monitor_t));
}

int multi_monitor_add_topic(multi_monitor_t *mm, const char *name, const mahalanobis_model_t *model)
{
    if (mm->num_topics >= MAX_TOPICS) {
        ESP_LOGE(TAG, "Cannot register topic %s: Max limit %d reached", name, MAX_TOPICS);
        return -1;
    }

    uint8_t idx = mm->num_topics;
    strncpy(mm->topics[idx].topic_name, name, TOPIC_NAME_MAX - 1);
    mm->topics[idx].topic_name[TOPIC_NAME_MAX - 1] = '\0';
    memcpy(&mm->topics[idx].model, model, sizeof(mahalanobis_model_t));
    mm->topics[idx].active = true;
    mm->topics[idx].last_msg_time_us = 0; // Initialize as 0 (waiting for first message)
    mm->topics[idx].silent = false;
    mm->topics[idx].last_score = 0.0f;
    mm->topics[idx].last_level = 0;
    
    mm->num_topics++;
    ESP_LOGI(TAG, "Registered monitored topic [%d]: %s", idx, name);
    return idx;
}

void multi_monitor_record_message(multi_monitor_t *mm, uint8_t idx, int64_t ts_us)
{
    if (idx >= mm->num_topics) return;
    
    mm->topics[idx].last_msg_time_us = ts_us;
    mm->topics[idx].silent = false;
}

void multi_monitor_compute(multi_monitor_t *mm, int64_t now_us)
{
    float max_score = 0.0f;
    int max_level = 0;

    // Latch compute start time for startup "no first message" timeout handling.
    if (mm->monitor_start_time_us == 0) {
        mm->monitor_start_time_us = now_us;
    }

    for (uint8_t i = 0; i < mm->num_topics; i++) {
        monitored_topic_t *t = &mm->topics[i];
        if (!t->active) continue;

        // TODO 1: Check for heartbeat silence timeout.
        // - If t->last_msg_time_us is 0, we have never received a message yet.
        //   After startup grace (HEARTBEAT_TIMEOUT_US), flag as silent/error.
        // - If t->last_msg_time_us is > 0, calculate elapsed time: now_us - t->last_msg_time_us.
        // - If elapsed time > HEARTBEAT_TIMEOUT_US, set t->silent = true, score = 999.0f, level = 2.
        // - Otherwise, t->silent = false.
        if (t->last_msg_time_us > 0) {
            int64_t elapsed_us = now_us - t->last_msg_time_us;
            if (elapsed_us > HEARTBEAT_TIMEOUT_US) {
                t->silent = true;
                t->last_score = 999.0f;
                t->last_level = 2;
                ESP_LOGW(TAG, "SILENCE DETECTED on topic %s (%lld ms elapsed)",
                         t->topic_name, (long long)(elapsed_us / 1000));
            } else {
                t->silent = false;
            }
        } else {
            int64_t waited_us = now_us - mm->monitor_start_time_us;
            if (waited_us > HEARTBEAT_TIMEOUT_US) {
                t->silent = true;
                t->last_score = 999.0f;
                t->last_level = 2;
                ESP_LOGW(TAG, "NO DATA on topic %s since monitor start (%lld ms)",
                         t->topic_name, (long long)(waited_us / 1000));
            } else {
                t->silent = false;
            }
        }

        // TODO 2: If the topic is NOT silent, compute its anomaly level.
        // Wait, how do we score the topic if we don't have its raw message buffer?
        // Ah, in this callback-based model, we already compute the distance when a message is received!
        // So t->last_score and t->last_level are updated directly in the subscriber callback in wraith.c.
        // Here, we just read t->last_score and t->last_level!
        // But if it IS silent, make sure you override them (score = 999.0f, level = 2).

        // TODO 3: Track the worst-case score and level (Max Aggregation).
        // - If t->last_score > max_score, update max_score = t->last_score.
        // - If t->last_level > max_level, update max_level = t->last_level.
        if (t->last_score > max_score) {
            max_score = t->last_score;
        }
        if (t->last_level > max_level) {
            max_level = t->last_level;
        }

        ESP_LOGI(TAG, "  Topic [%s] - Score: %.4f | Level: %d %s",
                 t->topic_name, t->last_score, t->last_level,
                 t->silent ? "(SILENT!)" : "");
    }

    // TODO 4: Save the final aggregated results back to the manager
    mm->aggregate_score = max_score;
    mm->aggregate_level = max_level;
}
