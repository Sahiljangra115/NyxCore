# Phase 2 — Feature Extraction

## Objective

Subscribe to a test topic on the ESP32-S3 and compute four behavioral features in real-time: publish rate, jitter, payload variance, and gap rate. Output the raw feature vector to serial. This is the sensing layer — the model in later phases consumes these features.

## Estimated Time: 5-7 days

---

## Prerequisites

- Phase 1 complete (lifecycle node working, state transitions verified)
- Test publisher running on host (we'll create one)

---

## Concepts You Need to Understand

### What Are We Measuring?

We're not reading the *content* of messages. We're measuring the *behavior* of the message stream:

```
Message stream over time:

  msg1    msg2      msg3  msg4        msg5    msg6
   |       |         |     |           |       |
   ▼       ▼         ▼     ▼           ▼       ▼
───┼───────┼─────────┼─────┼───────────┼───────┼──▶ time
   33ms    34ms      32ms  31ms        48ms    33ms
        ↑                          ↑
     normal gap                 abnormal gap (jitter!)
```

Four features, each a single number:

| Feature | What It Measures | Healthy Value (example) | Sick Value |
|---------|-----------------|------------------------|------------|
| `rate_hz` | Messages per second | 30.0 | 22.0 (dropping) |
| `jitter_ms` | Std dev of inter-message timing | 1.2ms | 8.5ms (erratic) |
| `payload_var` | Variance of message sizes in bytes | 0.0 (fixed size) | 150.0 (inconsistent) |
| `gap_rate` | Fraction of missing sequence numbers | 0.0 (no drops) | 0.15 (15% lost) |

### What is a Circular Buffer?

A fixed-size array that overwrites the oldest entry when full. Perfect for "last N timestamps":

```
Buffer size = 5, tracking inter-message gaps (ms):

Step 1: [33, _, _, _, _]   ← first gap recorded
Step 2: [33, 34, _, _, _]
Step 3: [33, 34, 32, _, _]
Step 4: [33, 34, 32, 31, _]
Step 5: [33, 34, 32, 31, 48]  ← full
Step 6: [35, 34, 32, 31, 48]  ← overwrote oldest (33)
         ^write pointer
```

We compute statistics (mean, std dev) over whatever's in the buffer. This gives us a rolling window.

### What is a FreeRTOS Timer?

A software timer that calls a function at a fixed interval. We use a 1Hz timer (fires every 1 second) to:
1. Read the circular buffer
2. Compute the 4 features
3. Log them to serial

The timer runs independently of message reception.

### What is QoS (Quality of Service)?

QoS settings control how ROS 2 delivers messages. For monitoring, we use:
- **BEST_EFFORT** reliability — don't retry failed deliveries (we're observing, not consuming)
- **VOLATILE** durability — don't store messages for late joiners
- **Keep last 1** history — only care about the latest

This minimizes overhead on the MCU.

---

## Step-by-Step Execution

### Step 2.1 — Create a Test Publisher on Host

Create a predictable publisher on Ubuntu to test against:

```bash
source /opt/ros/jazzy/setup.bash

# Publish Int32 at 30Hz (every 33ms)
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 42}" --rate 30
```

This gives you a known-good 30Hz stream to monitor.

### Step 2.2 — Add Feature Extraction Headers

Create `main/feature_extract.h`:

```c
#ifndef FEATURE_EXTRACT_H
#define FEATURE_EXTRACT_H

#include <stdint.h>
#include <stdbool.h>

#define WINDOW_SIZE 64  // samples in rolling window (~2 seconds at 30Hz)

typedef struct {
    int64_t timestamps[WINDOW_SIZE];
    uint32_t sizes[WINDOW_SIZE];
    int32_t seq_numbers[WINDOW_SIZE];
    uint16_t write_idx;
    uint16_t count;
    int64_t last_timestamp;
    int32_t last_seq;
    bool first_msg;
} topic_monitor_t;

typedef struct {
    float rate_hz;
    float jitter_ms;
    float payload_var;
    float gap_rate;
} feature_vector_t;

void topic_monitor_init(topic_monitor_t *mon);
void topic_monitor_record(topic_monitor_t *mon, int64_t timestamp_us, uint32_t payload_size, int32_t seq_num);
feature_vector_t topic_monitor_compute(topic_monitor_t *mon);

#endif
```

### Step 2.3 — Implement Feature Extraction

Create `main/feature_extract.c`:

```c
#include "feature_extract.h"
#include <math.h>
#include <string.h>

void topic_monitor_init(topic_monitor_t *mon)
{
    memset(mon, 0, sizeof(topic_monitor_t));
    mon->first_msg = true;
    mon->last_seq = -1;
}

void topic_monitor_record(topic_monitor_t *mon, int64_t timestamp_us, uint32_t payload_size, int32_t seq_num)
{
    if (mon->first_msg) {
        mon->first_msg = false;
        mon->last_timestamp = timestamp_us;
        mon->last_seq = seq_num;
        return;
    }

    int64_t gap = timestamp_us - mon->last_timestamp;
    mon->timestamps[mon->write_idx] = gap;
    mon->sizes[mon->write_idx] = payload_size;
    mon->seq_numbers[mon->write_idx] = seq_num;

    mon->write_idx = (mon->write_idx + 1) % WINDOW_SIZE;
    if (mon->count < WINDOW_SIZE) {
        mon->count++;
    }

    mon->last_timestamp = timestamp_us;
    mon->last_seq = seq_num;
}

feature_vector_t topic_monitor_compute(topic_monitor_t *mon)
{
    feature_vector_t fv = {0};

    if (mon->count < 2) {
        return fv;
    }

    uint16_t n = mon->count;

    // --- rate_hz ---
    double sum_gaps = 0;
    for (uint16_t i = 0; i < n; i++) {
        sum_gaps += (double)mon->timestamps[i];
    }
    double mean_gap_us = sum_gaps / n;
    if (mean_gap_us > 0) {
        fv.rate_hz = (float)(1000000.0 / mean_gap_us);
    }

    // --- jitter_ms ---
    double sum_sq_diff = 0;
    for (uint16_t i = 0; i < n; i++) {
        double diff = (double)mon->timestamps[i] - mean_gap_us;
        sum_sq_diff += diff * diff;
    }
    double variance_us = sum_sq_diff / n;
    fv.jitter_ms = (float)(sqrt(variance_us) / 1000.0);

    // --- payload_var ---
    double sum_sizes = 0;
    for (uint16_t i = 0; i < n; i++) {
        sum_sizes += (double)mon->sizes[i];
    }
    double mean_size = sum_sizes / n;
    double sum_size_sq = 0;
    for (uint16_t i = 0; i < n; i++) {
        double diff = (double)mon->sizes[i] - mean_size;
        sum_size_sq += diff * diff;
    }
    fv.payload_var = (float)(sum_size_sq / n);

    // --- gap_rate ---
    if (n >= 2) {
        int32_t total_expected = 0;
        int32_t total_missing = 0;
        uint16_t start = (mon->count == WINDOW_SIZE) ? mon->write_idx : 0;
        int32_t prev_seq = mon->seq_numbers[start];
        for (uint16_t i = 1; i < n; i++) {
            uint16_t idx = (start + i) % WINDOW_SIZE;
            int32_t curr_seq = mon->seq_numbers[idx];
            int32_t actual_gap = curr_seq - prev_seq;
            if (actual_gap > 0) {
                total_expected += actual_gap;
                total_missing += (actual_gap - 1);
            }
            prev_seq = curr_seq;
        }
        if (total_expected > 0) {
            fv.gap_rate = (float)total_missing / (float)total_expected;
        }
    }

    return fv;
}
```

### Step 2.4 — Integrate into Lifecycle Node

Update `main/wraith.c`:

```c
#include <string.h>
#include <stdio.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rclc_lifecycle/rclc_lifecycle.h>
#include <std_msgs/msg/int32.h>

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#include <microros_transports.h>
#endif

#include "feature_extract.h"

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed: line %d, rc=%d\n",__LINE__,(int)temp_rc);vTaskDelete(NULL);}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Soft fail: line %d, rc=%d\n",__LINE__,(int)temp_rc);}}

static const char *TAG = "wraith";

static topic_monitor_t monitor;
static rcl_subscription_t subscriber;
static std_msgs__msg__Int32 recv_msg;
static rcl_timer_t feature_timer;
static bool monitoring_active = false;

// Called on each received message
void subscription_callback(const void *msgin)
{
    if (!monitoring_active) return;

    const std_msgs__msg__Int32 *msg = (const std_msgs__msg__Int32 *)msgin;
    int64_t now_us = esp_timer_get_time();
    uint32_t payload_size = sizeof(std_msgs__msg__Int32);

    topic_monitor_record(&monitor, now_us, payload_size, msg->data);
}

// Fires every 1 second
void feature_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (!monitoring_active) return;

    feature_vector_t fv = topic_monitor_compute(&monitor);

    ESP_LOGI(TAG, "FEATURES | rate=%.1f Hz | jitter=%.2f ms | payload_var=%.1f | gap_rate=%.3f",
             fv.rate_hz, fv.jitter_ms, fv.payload_var, fv.gap_rate);
}

rcl_ret_t on_configure(void)
{
    ESP_LOGI(TAG, ">>> CONFIGURE: Initializing feature monitor");
    topic_monitor_init(&monitor);
    return RCL_RET_OK;
}

rcl_ret_t on_activate(void)
{
    ESP_LOGI(TAG, ">>> ACTIVATE: Starting monitoring");
    monitoring_active = true;
    return RCL_RET_OK;
}

rcl_ret_t on_deactivate(void)
{
    ESP_LOGI(TAG, ">>> DEACTIVATE: Stopping monitoring");
    monitoring_active = false;
    return RCL_RET_OK;
}

rcl_ret_t on_cleanup(void)
{
    ESP_LOGI(TAG, ">>> CLEANUP: Resetting monitor");
    topic_monitor_init(&monitor);
    return RCL_RET_OK;
}

void micro_ros_task(void *arg)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;

    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
    rmw_init_options_t* rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    RCCHECK(rmw_uros_options_set_udp_address(
        CONFIG_MICRO_ROS_AGENT_IP,
        CONFIG_MICRO_ROS_AGENT_PORT,
        rmw_options));
#endif

    RCCHECK(rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator));

    rclc_lifecycle_node_t lifecycle_node;
    RCCHECK(rclc_make_node_a_lifecycle_node(
        &lifecycle_node, "wraith", "", &support, &allocator, true));

    rclc_lifecycle_register_on_configure(&lifecycle_node, on_configure);
    rclc_lifecycle_register_on_activate(&lifecycle_node, on_activate);
    rclc_lifecycle_register_on_deactivate(&lifecycle_node, on_deactivate);
    rclc_lifecycle_register_on_cleanup(&lifecycle_node, on_cleanup);

    // Subscribe with BEST_EFFORT QoS
    RCCHECK(rclc_subscription_init_best_effort(
        &subscriber,
        &lifecycle_node.node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "/test_topic"));

    // 1Hz feature timer
    RCCHECK(rclc_timer_init_default(
        &feature_timer,
        &support,
        RCL_MS_TO_NS(1000),
        feature_timer_callback));

    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 8, &allocator));
    RCCHECK(rclc_lifecycle_add_to_executor(&lifecycle_node, &executor));
    RCCHECK(rclc_executor_add_subscription(
        &executor, &subscriber, &recv_msg, subscription_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&executor, &feature_timer));

    ESP_LOGI(TAG, "Wraith ready. Subscribed to /test_topic.");

    while (1) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        usleep(10000);
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
#endif

    xTaskCreatePinnedToCore(micro_ros_task, "micro_ros_task", 25000, NULL, 5, NULL, 1);
}
```

### Step 2.5 — Update CMakeLists.txt

```cmake
idf_component_register(
    SRCS "wraith.c" "feature_extract.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES micro_ros_espidf_component
)
```

### Step 2.6 — Build and Test

```bash
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

**Terminal 1 — Agent:**
```bash
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6
```

**Terminal 2 — Test publisher (30Hz):**
```bash
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 0}" --rate 30
```

**Terminal 3 — Lifecycle:**
```bash
ros2 lifecycle set /wraith configure
ros2 lifecycle set /wraith activate
```

**Expected serial output (every 1 second):**
```
FEATURES | rate=29.8 Hz | jitter=1.20 ms | payload_var=0.0 | gap_rate=0.000
FEATURES | rate=30.1 Hz | jitter=1.15 ms | payload_var=0.0 | gap_rate=0.000
```

### Step 2.7 — Degradation Tests

**Test 1: Slow publisher**
```bash
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 0}" --rate 15
```
Expected: `rate` drops to ~15 Hz.

**Test 2: Stop publisher**
Expected: `rate` drops toward 0.

**Test 3: Restart publisher**
Expected: `rate` recovers to ~30 Hz within 2-3 seconds.

---

## Success Criteria

- [ ] Subscription to /test_topic works from ESP32
- [ ] Feature timer fires every 1 second
- [ ] rate_hz shows ~30 for 30Hz publisher
- [ ] jitter_ms < 3ms for stable publisher
- [ ] Rate changes immediately reflected
- [ ] Stopping publisher causes rate drop
- [ ] No memory leaks over 5 minutes

---

## Troubleshooting

### Features all show 0.0
- Node in Active state? `ros2 lifecycle get /wraith`
- Topic name exactly `/test_topic`?
- Same ROS 2 network (same agent)?

### rate_hz wildly wrong
- `esp_timer_get_time()` returns microseconds on ESP32-S3
- Add debug prints in `topic_monitor_record`

### ESP32 crashes on message receive
- Increase task stack to 32000
- Check subscription buffer isn't NULL

### Jitter high for stable publisher
- WiFi adds ~1-5ms jitter — normal
- Values under 5ms are fine
- Anomaly model learns this baseline
