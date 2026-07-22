#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
#include <assert.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rclc_lifecycle/rclc_lifecycle.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <diagnostic_msgs/msg/diagnostic_status.h>
#include <diagnostic_msgs/msg/key_value.h>
#include "anomaly.h"
#include "autoencoder.h"
#include "multi_monitor.h"
#include "model_params.h"

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#include <rmw_microros/rmw_microros.h>
#include <uros_network_interfaces.h>
#endif

// A watchdog whose failure mode is silent death defeats its own purpose:
// on any unrecoverable RCL error, reboot so the node comes back by itself
// (e.g. agent unreachable at boot, WiFi drop during session init).
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){ \
    ESP_LOGE(TAG, "RCL failure at line %d: %d. Restarting in 5 s.", __LINE__, (int)temp_rc); \
    vTaskDelay(pdMS_TO_TICKS(5000)); \
    esp_restart(); }}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Continuing.\n",__LINE__,(int)temp_rc);}}

#define NUM_MONITORED_TOPICS 3
_Static_assert(NUM_MONITORED_TOPICS <= MAX_TOPICS, "monitored topics exceed MAX_TOPICS");

static const char *TAG = "wraith";

// --- Global Multi-Topic Monitor Variables ---
static multi_monitor_t mm;
static rcl_subscription_t subs[NUM_MONITORED_TOPICS];
static std_msgs__msg__Float32MultiArray msg_buffers[NUM_MONITORED_TOPICS];
static float sub_data_buffers[NUM_MONITORED_TOPICS][4];
// layout.dim needs real backing storage: with capacity 0 / NULL data, a
// publisher that fills in layout dimensions makes deserialization drop the
// message or write through the NULL pointer.
static std_msgs__msg__MultiArrayDimension sub_dim_buffers[NUM_MONITORED_TOPICS][1];
static char sub_dim_label_buffers[NUM_MONITORED_TOPICS][8];
static rcl_timer_t diag_timer;

static volatile bool is_active = false;

// --- Global Diagnostics Publisher Variables ---
// Key-values: aggregate + per-topic scores, both stages (Mahalanobis + AE)
#define NUM_DIAG_KV (2 * (NUM_MONITORED_TOPICS + 1))
static rcl_publisher_t diag_publisher;
static diagnostic_msgs__msg__DiagnosticStatus diag_msg;
static diagnostic_msgs__msg__KeyValue diag_key_values[NUM_DIAG_KV];

// Global static string buffers to prevent stack deallocation crashes
static char diag_value_buffers[NUM_DIAG_KV][16];
static char diag_name_buffer[16];
static char diag_message_buffer[16];

// ============================================================
// TELEMETRY CALLBACK (shared; topic index passed as context)
// ============================================================

static void feature_callback(const void * msgin, void * context)
{
    if (!is_active) return;
    const std_msgs__msg__Float32MultiArray * msg = (const std_msgs__msg__Float32MultiArray *) msgin;
    if (msg->data.size != 4) {
        // Malformed payload is an upstream defect, not silence: say so instead
        // of letting the heartbeat timeout misreport it 3 s later.
        ESP_LOGW(TAG, "Dropping malformed feature array (size=%u, expected 4)",
                 (unsigned)msg->data.size);
        return;
    }

    int idx = (int)(intptr_t)context;
    monitored_topic_t *t = &mm.topics[idx];

    // Stage A: Mahalanobis distance against the learned baseline
    float score = mahalanobis_distance(&t->model, msg->data.data);
    t->last_score = score;
    t->last_level = anomaly_level(&t->model, score);

    // Stage B: autoencoder reconstruction error (per-topic normalization)
    float ae = autoencoder_score(msg->data.data, &t->ae_norm);
    t->last_ae_score = ae;
    t->last_ae_level = autoencoder_level(ae);

    multi_monitor_record_message(&mm, (uint8_t)idx, esp_timer_get_time());
}

// ============================================================
// DIAGNOSTIC TIMER CALLBACK (1-second periodic)
// ============================================================

void diag_timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
    (void) last_call_time;
    if (timer != NULL && is_active) {
        // 1. Run multi-topic evaluations (heartbeat checks & max aggregation)
        multi_monitor_compute(&mm, esp_timer_get_time());

        // 2. Format diagnostics message based on aggregate worst-case status
        diag_msg.level = (uint8_t)mm.aggregate_level;
        if (mm.aggregate_level == 2) {
            strcpy(diag_message_buffer, "critical");
        } else if (mm.aggregate_level == 1) {
            strcpy(diag_message_buffer, "degraded");
        } else {
            strcpy(diag_message_buffer, "nominal");
        }
        diag_msg.message.size = strlen(diag_message_buffer);

        // Log aggregate health only when it changes (the actual event of interest)
        static int prev_level = -1;
        if (mm.aggregate_level != prev_level) {
            ESP_LOGI(TAG, "Aggregate health -> %s (level %d, score %.3f)",
                     diag_message_buffer, mm.aggregate_level, mm.aggregate_score);
            prev_level = mm.aggregate_level;
        }

        // 3. Format scores into static value string buffers
        // Layout: [agg_mah, agg_ae, topic0_mah, topic0_ae, topic1_mah, ...]
        snprintf(diag_value_buffers[0], sizeof(diag_value_buffers[0]), "%.3f", mm.aggregate_score);
        snprintf(diag_value_buffers[1], sizeof(diag_value_buffers[1]), "%.3f", mm.aggregate_ae_score);
        for (int i = 0; i < NUM_MONITORED_TOPICS; i++) {
            snprintf(diag_value_buffers[2 * i + 2], sizeof(diag_value_buffers[0]),
                     "%.3f", mm.topics[i].last_score);
            snprintf(diag_value_buffers[2 * i + 3], sizeof(diag_value_buffers[0]),
                     "%.3f", mm.topics[i].last_ae_score);
        }
        for (int i = 0; i < NUM_DIAG_KV; i++) {
            diag_key_values[i].value.size = strlen(diag_value_buffers[i]);
        }

        // 4. Log heap details periodically (every 10 ticks = 10 seconds)
        static uint32_t tick = 0;
        if (++tick % 10 == 0) {
            ESP_LOGI(TAG, "HEAP | free=%lu min_free=%lu",
                     (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)esp_get_minimum_free_heap_size());
        }

        // 5. Publish diagnostics
        RCSOFTCHECK(rcl_publish(&diag_publisher, &diag_msg, NULL));
    }
}

// ============================================================
// LIFECYCLE CALLBACKS (API expects int (*)(void) return type)
// ============================================================
// Note: model constants are compiled into the firmware (model_params.h);
// configure is a hook reserved for future runtime model loading.

int on_configure(void)
{
    ESP_LOGI(TAG, ">>> CONFIGURE: (models are compiled in; nothing to load)");
    return RCL_RET_OK;
}

int on_activate(void)
{
    ESP_LOGI(TAG, ">>> ACTIVATE: Resetting monitor state, enabling scoring");
    // Fresh start: without this, a deactivate/activate cycle inherits stale
    // silence verdicts (score 999 / level 2) and publishes a false critical.
    multi_monitor_reset(&mm);
    is_active = true;
    return RCL_RET_OK;
}

int on_deactivate(void)
{
    ESP_LOGI(TAG, ">>> DEACTIVATE: Disabling timers and pausing ingestion");
    is_active = false;
    return RCL_RET_OK;
}

int on_cleanup(void)
{
    ESP_LOGI(TAG, ">>> CLEANUP: Deallocating structures and resetting nodes");
    is_active = false;
    return RCL_RET_OK;
}

// ============================================================
// MICRO-ROS MAIN TASK
// ============================================================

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

    // Create standard node
    rcl_node_t my_node;
    RCCHECK(rclc_node_init_default(&my_node, "wraith", "", &support));

    // Make it a lifecycle node
    rcl_lifecycle_state_machine_t state_machine = rcl_lifecycle_get_zero_initialized_state_machine();
    rclc_lifecycle_node_t lifecycle_node;
    RCCHECK(rclc_make_node_a_lifecycle_node(
        &lifecycle_node,
        &my_node,
        &state_machine,
        &allocator,
        true  // enable communication interface
    ));

    // --- Initialize Multi-Monitor ---
    const mahalanobis_model_t *models[NUM_MONITORED_TOPICS] = {
        &cmd_vel_model, &scan_model, &odom_model
    };
    const ae_norm_t *ae_norms[NUM_MONITORED_TOPICS] = {
        &cmd_vel_ae_norm, &scan_ae_norm, &odom_ae_norm
    };
    const char *monitor_names[NUM_MONITORED_TOPICS] = {"/cmd_vel", "/scan", "/odom"};

    multi_monitor_init(&mm);
    for (int i = 0; i < NUM_MONITORED_TOPICS; i++) {
        if (multi_monitor_add_topic(&mm, monitor_names[i], models[i], ae_norms[i]) < 0) {
            ESP_LOGE(TAG, "Failed to add %s monitor topic. Restarting in 5 s.", monitor_names[i]);
            vTaskDelay(pdMS_TO_TICKS(5000));
            esp_restart();
        }
    }

    // --- Initialize Subscription Message Buffers ---
    for (int i = 0; i < NUM_MONITORED_TOPICS; i++) {
        msg_buffers[i].data.data = sub_data_buffers[i];
        msg_buffers[i].data.size = 0;
        msg_buffers[i].data.capacity = 4;
        sub_dim_buffers[i][0].label.data = sub_dim_label_buffers[i];
        sub_dim_buffers[i][0].label.size = 0;
        sub_dim_buffers[i][0].label.capacity = sizeof(sub_dim_label_buffers[i]);
        msg_buffers[i].layout.dim.data = sub_dim_buffers[i];
        msg_buffers[i].layout.dim.size = 0;
        msg_buffers[i].layout.dim.capacity = 1;
    }

    // --- Initialize Subscriptions ---
    const char *topic_names[NUM_MONITORED_TOPICS] = {
        "/wraith/features/cmd_vel", "/wraith/features/scan", "/wraith/features/odom"
    };
    // Best Effort QoS: with Reliable, an agent drop fills the XRCE-DDS
    // reliable stream with unacked messages and stalls the executor,
    // defeating the self-recovery intent (D4).
    for (int i = 0; i < NUM_MONITORED_TOPICS; i++) {
        RCCHECK(rclc_subscription_init_best_effort(
            &subs[i],
            &my_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
            topic_names[i]
        ));
    }

    // --- Diagnostics Publisher Preallocation & Init ---
    RCCHECK(rclc_publisher_init_best_effort(
        &diag_publisher,
        &my_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(diagnostic_msgs, msg, DiagnosticStatus),
        "/diagnostics"
    ));

    // Name field
    strcpy(diag_name_buffer, "wraith");
    diag_msg.name.data = diag_name_buffer;
    diag_msg.name.size = strlen(diag_name_buffer);
    diag_msg.name.capacity = sizeof(diag_name_buffer);

    // Message field
    diag_msg.message.data = diag_message_buffer;
    diag_msg.message.size = 0;
    diag_msg.message.capacity = sizeof(diag_message_buffer);

    // Key-value pairs: aggregate + per-topic scores, both stages
    const char *keys[NUM_DIAG_KV] = {
        "agg_score", "agg_ae",
        "cmd_vel_score", "cmd_vel_ae",
        "scan_score", "scan_ae",
        "odom_score", "odom_ae",
    };
    for (int i = 0; i < NUM_DIAG_KV; i++) {
        diag_key_values[i].key.data = (char *)keys[i];
        diag_key_values[i].key.size = strlen(keys[i]);
        diag_key_values[i].key.capacity = strlen(keys[i]) + 1;

        diag_key_values[i].value.data = diag_value_buffers[i];
        diag_key_values[i].value.size = 0;
        diag_key_values[i].value.capacity = sizeof(diag_value_buffers[i]);
    }

    diag_msg.values.data = diag_key_values;
    diag_msg.values.size = NUM_DIAG_KV;
    diag_msg.values.capacity = NUM_DIAG_KV;

    // --- Initialize Diagnostic Timer (1-second period) ---
    RCCHECK(rclc_timer_init_default(
        &diag_timer,
        &support,
        RCL_MS_TO_NS(1000),
        diag_timer_callback
    ));

    // Executor: 3 lifecycle services + 3 subscriptions + 1 timer = 7 (+3 headroom = 10)
    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 10, &allocator));

    // Register lifecycle services with the executor. Each server stores its
    // request/response objects in its context; sharing one context across the
    // three servers makes them clobber each other's buffers.
    static rclc_lifecycle_service_context_t service_contexts[3];
    for (int i = 0; i < 3; i++) {
        service_contexts[i].lifecycle_node = &lifecycle_node;
    }
    RCCHECK(rclc_lifecycle_init_get_state_server(&service_contexts[0], &executor));
    RCCHECK(rclc_lifecycle_init_get_available_states_server(&service_contexts[1], &executor));
    RCCHECK(rclc_lifecycle_init_change_state_server(&service_contexts[2], &executor));

    // Register lifecycle callbacks
    RCCHECK(rclc_lifecycle_register_on_configure(&lifecycle_node, &on_configure));
    RCCHECK(rclc_lifecycle_register_on_activate(&lifecycle_node, &on_activate));
    RCCHECK(rclc_lifecycle_register_on_deactivate(&lifecycle_node, &on_deactivate));
    RCCHECK(rclc_lifecycle_register_on_cleanup(&lifecycle_node, &on_cleanup));

    // One shared callback for all subscriptions; topic index rides in context
    for (int i = 0; i < NUM_MONITORED_TOPICS; i++) {
        RCCHECK(rclc_executor_add_subscription_with_context(
            &executor,
            &subs[i],
            &msg_buffers[i],
            feature_callback,
            (void *)(intptr_t)i,
            ON_NEW_DATA
        ));
    }

    // Register diagnostic timer with the executor
    RCCHECK(rclc_executor_add_timer(&executor, &diag_timer));

    ESP_LOGI(TAG, "Wraith multi-topic lifecycle node started. Monitoring %d topics. State: UNCONFIGURED",
             NUM_MONITORED_TOPICS);

    while (1) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        usleep(10000);
    }

    RCCHECK(rclc_lifecycle_node_fini(&lifecycle_node, &allocator));
    RCCHECK(rcl_node_fini(&my_node));
    RCCHECK(rclc_executor_fini(&executor));
    RCCHECK(rclc_support_fini(&support));
}

// ============================================================
// APP MAIN
// ============================================================

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
    ESP_ERROR_CHECK(uros_network_interface_initialize());
#endif

    // Pinning the micro-ROS execution task to Core 1 with 25KB stack
    xTaskCreatePinnedToCore(micro_ros_task, "micro_ros_task", 25000, NULL, 5, NULL, 1);
}
