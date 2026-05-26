# Phase 6 — Multi-Topic Monitoring & Hardening

## Objective

Extend wraith to monitor N topics simultaneously, aggregate per-topic anomaly scores into a single diagnostic, handle silent topics, and stress-test for 8+ hours. This phase turns prototype into something deployable.

## Estimated Time: 7-10 days (bonus phase)

---

## Prerequisites

- Phase 4 or 5 complete (anomaly detection working on single topic)
- Understanding of memory constraints

---

## Concepts You Need to Understand

### Multi-Topic Architecture

```
                    ESP32-S3
┌──────────────────────────────────────────┐
│                                          │
│  /cmd_vel ──▶ [monitor_0] ──▶ score_0   │
│  /scan    ──▶ [monitor_1] ──▶ score_1   │     ┌─────────────┐
│  /odom    ──▶ [monitor_2] ──▶ score_2  ─┼───▶│ /diagnostics │
│                                          │     └─────────────┘
│  Aggregator: max(scores)                 │
└──────────────────────────────────────────┘
```

Each topic gets own `topic_monitor_t` + own anomaly model.

### Memory Per Topic

- `topic_monitor_t` (WINDOW_SIZE=64): ~1.5KB
- Anomaly model: ~88 bytes
- Subscription buffer: ~256 bytes
- **~2KB per topic**

With 80-100KB app budget: 8-10 topics comfortably.

### Silent Topic Detection

Circular buffer goes stale when topic stops. Separate heartbeat mechanism:

```
Last msg from /cmd_vel: 1500ms ago
Timeout: 1000ms
→ WARN: /cmd_vel silent
```

### Aggregation: Start with Max

`aggregate_score = max(score_0, ..., score_N)` — any single bad topic triggers alarm.

---

## Step-by-Step Execution

### Step 6.1 — Multi-Monitor Module

Create `main/multi_monitor.h`:

```c
#ifndef MULTI_MONITOR_H
#define MULTI_MONITOR_H

#include "feature_extract.h"
#include "anomaly.h"

#define MAX_TOPICS 8
#define TOPIC_NAME_MAX 64
#define HEARTBEAT_TIMEOUT_MS 2000

typedef struct {
    char topic_name[TOPIC_NAME_MAX];
    topic_monitor_t monitor;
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
    float aggregate_score;
    int aggregate_level;
} multi_monitor_t;

void multi_monitor_init(multi_monitor_t *mm);
int multi_monitor_add_topic(multi_monitor_t *mm, const char *name, const mahalanobis_model_t *model);
void multi_monitor_record(multi_monitor_t *mm, uint8_t idx, int64_t ts_us, uint32_t size, int32_t seq);
void multi_monitor_compute(multi_monitor_t *mm, int64_t now_us);

#endif
```

Create `main/multi_monitor.c`:

```c
#include "multi_monitor.h"
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "multi_mon";

void multi_monitor_init(multi_monitor_t *mm)
{
    memset(mm, 0, sizeof(multi_monitor_t));
}

int multi_monitor_add_topic(multi_monitor_t *mm, const char *name, const mahalanobis_model_t *model)
{
    if (mm->num_topics >= MAX_TOPICS) return -1;

    uint8_t idx = mm->num_topics;
    strncpy(mm->topics[idx].topic_name, name, TOPIC_NAME_MAX - 1);
    topic_monitor_init(&mm->topics[idx].monitor);
    memcpy(&mm->topics[idx].model, model, sizeof(mahalanobis_model_t));
    mm->topics[idx].active = true;
    mm->topics[idx].last_msg_time_us = esp_timer_get_time();
    mm->num_topics++;
    return idx;
}

void multi_monitor_record(multi_monitor_t *mm, uint8_t idx, int64_t ts_us, uint32_t size, int32_t seq)
{
    if (idx >= mm->num_topics) return;
    monitored_topic_t *t = &mm->topics[idx];
    topic_monitor_record(&t->monitor, ts_us, size, seq);
    t->last_msg_time_us = ts_us;
    t->silent = false;
}

void multi_monitor_compute(multi_monitor_t *mm, int64_t now_us)
{
    float max_score = 0.0f;
    int max_level = 0;
    const char *lvl[] = {"OK", "WARN", "ERROR"};

    for (uint8_t i = 0; i < mm->num_topics; i++) {
        monitored_topic_t *t = &mm->topics[i];
        if (!t->active) continue;

        int64_t silence_ms = (now_us - t->last_msg_time_us) / 1000;
        if (silence_ms > HEARTBEAT_TIMEOUT_MS) {
            t->silent = true;
            t->last_score = 999.0f;
            t->last_level = 2;
            ESP_LOGW(TAG, "SILENT: %s (%lld ms)", t->topic_name, silence_ms);
        } else {
            feature_vector_t fv = topic_monitor_compute(&t->monitor);
            t->last_score = mahalanobis_distance(&t->model, &fv);
            t->last_level = anomaly_level(&t->model, t->last_score);
        }

        if (t->last_score > max_score) {
            max_score = t->last_score;
            max_level = t->last_level;
        }

        ESP_LOGI(TAG, "  [%s] score=%.3f %s%s",
                 t->topic_name, t->last_score, lvl[t->last_level],
                 t->silent ? " SILENT" : "");
    }

    mm->aggregate_score = max_score;
    mm->aggregate_level = max_level;
}
```

### Step 6.2 — Create Multiple Test Publishers

```bash
# Terminal A: 30Hz
ros2 topic pub /cmd_vel std_msgs/msg/Int32 "{data: 0}" --rate 30

# Terminal B: 10Hz
ros2 topic pub /scan std_msgs/msg/Int32 "{data: 0}" --rate 10

# Terminal C: 50Hz
ros2 topic pub /odom std_msgs/msg/Int32 "{data: 0}" --rate 50
```

### Step 6.3 — Update wraith.c

```c
#include "multi_monitor.h"

static multi_monitor_t mm;
static rcl_subscription_t subs[MAX_TOPICS];
static std_msgs__msg__Int32 recv_msgs[MAX_TOPICS];

void sub_cb_0(const void *m) {
    const std_msgs__msg__Int32 *msg = m;
    multi_monitor_record(&mm, 0, esp_timer_get_time(), sizeof(*msg), msg->data);
}
void sub_cb_1(const void *m) {
    const std_msgs__msg__Int32 *msg = m;
    multi_monitor_record(&mm, 1, esp_timer_get_time(), sizeof(*msg), msg->data);
}
void sub_cb_2(const void *m) {
    const std_msgs__msg__Int32 *msg = m;
    multi_monitor_record(&mm, 2, esp_timer_get_time(), sizeof(*msg), msg->data);
}

// In micro_ros_task():
multi_monitor_init(&mm);
multi_monitor_add_topic(&mm, "/cmd_vel", &model_30hz);
multi_monitor_add_topic(&mm, "/scan", &model_10hz);
multi_monitor_add_topic(&mm, "/odom", &model_50hz);

const char *topics[] = {"/cmd_vel", "/scan", "/odom"};
void (*cbs[])(const void*) = {sub_cb_0, sub_cb_1, sub_cb_2};

for (int i = 0; i < 3; i++) {
    RCCHECK(rclc_subscription_init_best_effort(
        &subs[i], &lifecycle_node.node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        topics[i]));
    RCCHECK(rclc_executor_add_subscription(
        &executor, &subs[i], &recv_msgs[i], cbs[i], ON_NEW_DATA));
}

// Timer callback:
void feature_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    if (!monitoring_active) return;

    multi_monitor_compute(&mm, esp_timer_get_time());

    const char *lvl[] = {"OK", "WARN", "ERROR"};
    const char *msg[] = {"nominal", "degraded", "critical"};

    ESP_LOGI(TAG, "AGGREGATE | score=%.3f | %s",
             mm.aggregate_score, lvl[mm.aggregate_level]);

    // Publish to /diagnostics (same pattern as Phase 4)
}
```

### Step 6.4 — Calibrate Each Topic Separately

```bash
# Run compute_mahalanobis.py for each topic's data separately
python3 ~/compute_mahalanobis.py ~/calibration_cmd_vel.log
python3 ~/compute_mahalanobis.py ~/calibration_scan.log
python3 ~/compute_mahalanobis.py ~/calibration_odom.log
```

### Step 6.5 — Add Heap Monitoring

```c
// In timer callback, every 60 ticks:
static int tick = 0;
if (++tick % 60 == 0) {
    ESP_LOGI(TAG, "HEAP | free=%lu min=%lu",
             esp_get_free_heap_size(),
             esp_get_minimum_free_heap_size());
}
```

### Step 6.6 — 8-Hour Stress Test

```bash
# Start everything, let run overnight
# Check serial log next morning for:
# 1. HEAP values — free should be stable (no downward trend)
# 2. No "Guru Meditation" crashes
# 3. Scores stable for healthy traffic (no drift)
# 4. WiFi reconnection events (should recover automatically)
```

### Step 6.7 — WiFi Reconnection

```c
// Periodically check agent connectivity
if (!rmw_uros_ping_agent(100, 3)) {
    ESP_LOGW(TAG, "Agent lost — reconnecting");
    // Handle reconnection
}
```

---

## Success Criteria

- [ ] 3+ topics monitored simultaneously
- [ ] Per-topic scores independent
- [ ] Aggregate = worst-case topic
- [ ] Silent detection works (stop one publisher → WARN)
- [ ] 8+ hours stable, no memory leak
- [ ] Heap stays flat
- [ ] WiFi dropout handled
- [ ] Each topic calibrated separately

---

## Troubleshooting

### Out of memory
- Reduce WINDOW_SIZE to 32
- Use PSRAM: `heap_caps_malloc(size, MALLOC_CAP_SPIRAM)`

### Executor out of handles
```c
rclc_executor_init(&executor, &support.context, 6 + num_topics, &allocator);
```

### Score drift over hours
- Buffer index bug. Reset stats periodically.
- WiFi jitter changes. Re-calibrate if needed.

### Memory leak
- Check `esp_get_minimum_free_heap_size()` trend
- Likely: micro-ROS message alloc not freed
- Use `heap_caps_check_integrity_all(true)`
