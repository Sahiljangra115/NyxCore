#include "multi_monitor.h"
#include <string.h>
#include "esp_log.h"

static const char *TAG = "multi_mon";

void multi_monitor_init(multi_monitor_t *mm)
{
    memset(mm, 0, sizeof(multi_monitor_t));
}

void multi_monitor_reset(multi_monitor_t *mm)
{
    // Clear runtime state (scores, silence, timestamps) but keep the
    // registered topics and their models. Called on lifecycle activate so a
    // deactivate/activate cycle does not inherit stale silence verdicts.
    mm->monitor_start_time_us = 0;
    mm->aggregate_score = 0.0f;
    mm->aggregate_ae_score = 0.0f;
    mm->aggregate_level = 0;
    for (uint8_t i = 0; i < mm->num_topics; i++) {
        mm->topics[i].last_msg_time_us = 0;
        mm->topics[i].last_score = 0.0f;
        mm->topics[i].last_level = 0;
        mm->topics[i].last_ae_score = 0.0f;
        mm->topics[i].last_ae_level = 0;
        mm->topics[i].silent = false;
    }
}

int multi_monitor_add_topic(multi_monitor_t *mm, const char *name,
                            const mahalanobis_model_t *model,
                            const ae_norm_t *ae_norm)
{
    if (mm->num_topics >= MAX_TOPICS) {
        ESP_LOGE(TAG, "Cannot register topic %s: Max limit %d reached", name, MAX_TOPICS);
        return -1;
    }

    uint8_t idx = mm->num_topics;
    strncpy(mm->topics[idx].topic_name, name, TOPIC_NAME_MAX - 1);
    mm->topics[idx].topic_name[TOPIC_NAME_MAX - 1] = '\0';
    memcpy(&mm->topics[idx].model, model, sizeof(mahalanobis_model_t));
    memcpy(&mm->topics[idx].ae_norm, ae_norm, sizeof(ae_norm_t));
    mm->topics[idx].active = true;
    mm->topics[idx].last_msg_time_us = 0; // 0 = waiting for first message
    mm->topics[idx].silent = false;
    mm->topics[idx].last_score = 0.0f;
    mm->topics[idx].last_level = 0;
    mm->topics[idx].last_ae_score = 0.0f;
    mm->topics[idx].last_ae_level = 0;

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

// Marks a topic silent, overriding stale scores with sentinels.
static void flag_silent(monitored_topic_t *t, int64_t elapsed_us, const char *why)
{
    if (!t->silent) {
        // Log only on the transition into silence, not every tick.
        ESP_LOGW(TAG, "%s on topic %s (%lld ms elapsed)",
                 why, t->topic_name, (long long)(elapsed_us / 1000));
    }
    t->silent = true;
    t->last_score = SILENCE_SENTINEL_SCORE;
    t->last_level = 2;
    t->last_ae_score = SILENCE_SENTINEL_SCORE;
    t->last_ae_level = 2;
}

void multi_monitor_compute(multi_monitor_t *mm, int64_t now_us)
{
    float max_score = 0.0f;
    float max_ae_score = 0.0f;
    int max_level = 0;

    // Latch compute start time for startup "no first message" timeout handling.
    if (mm->monitor_start_time_us == 0) {
        mm->monitor_start_time_us = now_us;
    }

    for (uint8_t i = 0; i < mm->num_topics; i++) {
        monitored_topic_t *t = &mm->topics[i];
        if (!t->active) continue;

        // Heartbeat silence check. Scores themselves are updated in the
        // subscriber callbacks; this pass only overrides them on silence.
        if (t->last_msg_time_us > 0) {
            int64_t elapsed_us = now_us - t->last_msg_time_us;
            if (elapsed_us > HEARTBEAT_TIMEOUT_US) {
                flag_silent(t, elapsed_us, "SILENCE DETECTED");
            } else {
                t->silent = false;
            }
        } else {
            int64_t waited_us = now_us - mm->monitor_start_time_us;
            if (waited_us > HEARTBEAT_TIMEOUT_US) {
                flag_silent(t, waited_us, "NO DATA since monitor start");
            } else {
                t->silent = false;
            }
        }

        // Worst-case (max) aggregation across topics and both stages.
        int topic_level = (t->last_level > t->last_ae_level) ? t->last_level : t->last_ae_level;
        if (t->last_score > max_score) max_score = t->last_score;
        if (t->last_ae_score > max_ae_score) max_ae_score = t->last_ae_score;
        if (topic_level > max_level) max_level = topic_level;

        ESP_LOGD(TAG, "  Topic [%s] - Mah: %.4f (L%d) | AE: %.4f (L%d) %s",
                 t->topic_name, t->last_score, t->last_level,
                 t->last_ae_score, t->last_ae_level,
                 t->silent ? "(SILENT!)" : "");
    }

    mm->aggregate_score = max_score;
    mm->aggregate_ae_score = max_ae_score;
    mm->aggregate_level = max_level;
}
