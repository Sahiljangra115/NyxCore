#include <string.h>
#include <stdio.h>
#include <unistd.h>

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

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#include <rmw_microros/rmw_microros.h>
#include <uros_network_interfaces.h>
#endif

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Aborting.\n",__LINE__,(int)temp_rc);vTaskDelete(NULL);}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Continuing.\n",__LINE__,(int)temp_rc);}}

static const char *TAG = "wraith";

// --- Global Multi-Topic Monitor Variables ---
static multi_monitor_t mm;
static rcl_subscription_t subs[3];
static std_msgs__msg__Float32MultiArray msg_buffers[3];
static float sub_data_buffers[3][4];
static rcl_timer_t diag_timer;

static volatile bool is_active = false;

// --- Global Diagnostics Publisher Variables ---
static rcl_publisher_t diag_publisher;
static diagnostic_msgs__msg__DiagnosticStatus diag_msg;
static diagnostic_msgs__msg__KeyValue diag_key_values[4];

// Global static string buffers to prevent stack deallocation crashes
static char diag_value_buffers[4][16];
static char diag_name_buffer[16];
static char diag_message_buffer[16];

// --- Per-Topic Mahalanobis Models ---

static const mahalanobis_model_t cmd_vel_model = {
    .mean = {20.000000f, 1.500000f, 0.000000f, 0.000000f},
    .inv_cov = {
        {1.000000f, 0.000000f, 0.000000f, 0.000000f},
        {0.000000f, 0.250000f, 0.000000f, 0.000000f},
        {0.000000f, 0.000000f, 0.010000f, 0.000000f},
        {0.000000f, 0.000000f, 0.000000f, 100.000000f},
    },
    .warn_threshold = 3.0000f,
    .error_threshold = 5.0000f,
};

static const mahalanobis_model_t scan_model = {
    .mean = {10.000000f, 2.000000f, 0.000000f, 0.000000f},
    .inv_cov = {
        {1.000000f, 0.000000f, 0.000000f, 0.000000f},
        {0.000000f, 0.250000f, 0.000000f, 0.000000f},
        {0.000000f, 0.000000f, 0.010000f, 0.000000f},
        {0.000000f, 0.000000f, 0.000000f, 100.000000f},
    },
    .warn_threshold = 3.0000f,
    .error_threshold = 5.0000f,
};

static const mahalanobis_model_t odom_model = {
    .mean = {50.000000f, 0.500000f, 0.000000f, 0.000000f},
    .inv_cov = {
        {1.000000f, 0.000000f, 0.000000f, 0.000000f},
        {0.000000f, 0.250000f, 0.000000f, 0.000000f},
        {0.000000f, 0.000000f, 0.010000f, 0.000000f},
        {0.000000f, 0.000000f, 0.000000f, 100.000000f},
    },
    .warn_threshold = 3.0000f,
    .error_threshold = 5.0000f,
};

// ============================================================
// TELEMETRY CALLBACKS (one per topic)
// ============================================================

void cmd_vel_callback(const void * msgin)
{
    if (!is_active) return;
    const std_msgs__msg__Float32MultiArray * msg = (const std_msgs__msg__Float32MultiArray *) msgin;
    if (msg->data.size != 4) return;

    float score = mahalanobis_distance(&(mm.topics[0].model), msg->data.data);
    int level = anomaly_level(&(mm.topics[0].model), score);

    mm.topics[0].last_score = score;
    mm.topics[0].last_level = level;
    multi_monitor_record_message(&mm, 0, esp_timer_get_time());
}

void scan_callback(const void * msgin)
{
    if (!is_active) return;
    const std_msgs__msg__Float32MultiArray * msg = (const std_msgs__msg__Float32MultiArray *) msgin;
    if (msg->data.size != 4) return;

    float score = mahalanobis_distance(&(mm.topics[1].model), msg->data.data);
    int level = anomaly_level(&(mm.topics[1].model), score);

    mm.topics[1].last_score = score;
    mm.topics[1].last_level = level;
    multi_monitor_record_message(&mm, 1, esp_timer_get_time());
}

void odom_callback(const void * msgin)
{
    if (!is_active) return;
    const std_msgs__msg__Float32MultiArray * msg = (const std_msgs__msg__Float32MultiArray *) msgin;
    if (msg->data.size != 4) return;

    float score = mahalanobis_distance(&(mm.topics[2].model), msg->data.data);
    int level = anomaly_level(&(mm.topics[2].model), score);

    mm.topics[2].last_score = score;
    mm.topics[2].last_level = level;
    multi_monitor_record_message(&mm, 2, esp_timer_get_time());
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

        // 3. Format scores into static value string buffers
        snprintf(diag_value_buffers[0], sizeof(diag_value_buffers[0]), "%.3f", mm.aggregate_score);
        snprintf(diag_value_buffers[1], sizeof(diag_value_buffers[1]), "%.3f", mm.topics[0].last_score);
        snprintf(diag_value_buffers[2], sizeof(diag_value_buffers[2]), "%.3f", mm.topics[1].last_score);
        snprintf(diag_value_buffers[3], sizeof(diag_value_buffers[3]), "%.3f", mm.topics[2].last_score);

        for (int i = 0; i < 4; i++) {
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

// Callback function pointer array for executor registration loop
static void (*topic_callbacks[3])(const void *) = {
    cmd_vel_callback,
    scan_callback,
    odom_callback
};

// ============================================================
// LIFECYCLE CALLBACKS (API expects int (*)(void) return type)
// ============================================================

int on_configure(void)
{
    ESP_LOGI(TAG, ">>> CONFIGURE: Initializing memory and loading configurations");
    return RCL_RET_OK;
}

int on_activate(void)
{
    ESP_LOGI(TAG, ">>> ACTIVATE: Enabling publishers, timers, and data subscription");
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
    multi_monitor_init(&mm);
    if (multi_monitor_add_topic(&mm, "/cmd_vel", &cmd_vel_model) < 0) {
        ESP_LOGE(TAG, "Failed to add /cmd_vel monitor topic");
        vTaskDelete(NULL);
    }
    if (multi_monitor_add_topic(&mm, "/scan", &scan_model) < 0) {
        ESP_LOGE(TAG, "Failed to add /scan monitor topic");
        vTaskDelete(NULL);
    }
    if (multi_monitor_add_topic(&mm, "/odom", &odom_model) < 0) {
        ESP_LOGE(TAG, "Failed to add /odom monitor topic");
        vTaskDelete(NULL);
    }

    // --- Initialize Subscription Message Buffers ---
    for (int i = 0; i < 3; i++) {
        msg_buffers[i].data.data = sub_data_buffers[i];
        msg_buffers[i].data.size = 0;
        msg_buffers[i].data.capacity = 4;
    }

    // --- Initialize 3 Subscriptions ---
    const char *topic_names[] = {"/wraith/features/cmd_vel", "/wraith/features/scan", "/wraith/features/odom"};
    for (int i = 0; i < 3; i++) {
        RCCHECK(rclc_subscription_init_default(
            &subs[i],
            &my_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
            topic_names[i]
        ));
    }

    // --- Diagnostics Publisher Preallocation & Init ---
    RCCHECK(rclc_publisher_init_default(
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

    // Key-value pairs: aggregate + per-topic scores
    const char *keys[4] = {"agg_score", "cmd_vel_score", "scan_score", "odom_score"};
    for (int i = 0; i < 4; i++) {
        diag_key_values[i].key.data = (char *)keys[i];
        diag_key_values[i].key.size = strlen(keys[i]);
        diag_key_values[i].key.capacity = strlen(keys[i]) + 1;

        diag_key_values[i].value.data = diag_value_buffers[i];
        diag_key_values[i].value.size = 0;
        diag_key_values[i].value.capacity = sizeof(diag_value_buffers[i]);
    }

    diag_msg.values.data = diag_key_values;
    diag_msg.values.size = 4;
    diag_msg.values.capacity = 4;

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

    // Register lifecycle services with the executor
    rclc_lifecycle_service_context_t service_context;
    service_context.lifecycle_node = &lifecycle_node;
    RCCHECK(rclc_lifecycle_init_get_state_server(&service_context, &executor));
    RCCHECK(rclc_lifecycle_init_get_available_states_server(&service_context, &executor));
    RCCHECK(rclc_lifecycle_init_change_state_server(&service_context, &executor));

    // Register lifecycle callbacks
    RCCHECK(rclc_lifecycle_register_on_configure(&lifecycle_node, &on_configure));
    RCCHECK(rclc_lifecycle_register_on_activate(&lifecycle_node, &on_activate));
    RCCHECK(rclc_lifecycle_register_on_deactivate(&lifecycle_node, &on_deactivate));
    RCCHECK(rclc_lifecycle_register_on_cleanup(&lifecycle_node, &on_cleanup));

    // Register all 3 subscription callbacks with the executor
    for (int i = 0; i < 3; i++) {
        RCCHECK(rclc_executor_add_subscription(
            &executor,
            &subs[i],
            &msg_buffers[i],
            topic_callbacks[i],
            ON_NEW_DATA
        ));
    }

    // Register diagnostic timer with the executor
    RCCHECK(rclc_executor_add_timer(&executor, &diag_timer));

    ESP_LOGI(TAG, "Wraith multi-topic lifecycle node started. Monitoring %d topics. State: UNCONFIGURED", 3);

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
