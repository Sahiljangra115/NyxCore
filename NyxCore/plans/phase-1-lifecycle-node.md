# Phase 1 — Lifecycle Node Skeleton

## Objective

Build a micro-ROS lifecycle node that transitions through Unconfigured → Inactive → Active → Inactive states, controllable from the host. No application logic — just prove the state machine works on ESP32-S3.

## Estimated Time: 3-4 days

---

## Prerequisites

- Phase 0 complete (toolchain working, int32_publisher validated)
- ESP32-S3 publishing to host successfully

---

## Concepts You Need to Understand

### What is a Lifecycle Node?

Regular ROS 2 node starts immediately and runs forever. A **lifecycle node** (managed node) has explicit states:

```
            ┌──────────────┐
            │ Unconfigured │ ← node just booted
            └──────┬───────┘
                   │ configure()
                   ▼
            ┌──────────────┐
     ┌─────▶│   Inactive   │ ← ready but not running
     │      └──────┬───────┘
     │             │ activate()
     │             ▼
     │      ┌──────────────┐
     │      │    Active    │ ← doing actual work
     │      └──────┬───────┘
     │             │ deactivate()
     └─────────────┘
                   │ cleanup() → back to Unconfigured
```

**Why lifecycle nodes matter for this project:**
- Start/stop watchdog remotely without reflashing
- Reconfigure parameters by cycling states
- Standard ROS 2 infrastructure — integrates with existing monitoring
- Host can query watchdog state at any time

### How the Host Controls Lifecycle

```bash
ros2 lifecycle get /wraith          # check state
ros2 lifecycle set /wraith configure   # Unconfigured → Inactive
ros2 lifecycle set /wraith activate    # Inactive → Active
ros2 lifecycle set /wraith deactivate  # Active → Inactive
ros2 lifecycle set /wraith cleanup     # Inactive → Unconfigured
```

### rclc Lifecycle API

micro-ROS uses `rclc_lifecycle` — C implementation of lifecycle interface. You register callbacks:

```c
on_configure()   → load resources, allocate buffers
on_activate()    → start timers, begin processing
on_deactivate()  → stop timers, freeze state
on_cleanup()     → free resources
```

Each returns SUCCESS or FAILURE. FAILURE rejects the transition.

---

## Step-by-Step Execution

### Step 1.1 — Create New Project

```bash
cd ~/microros_ws
idf.py create-project wraith
cd wraith

git clone -b jazzy https://github.com/micro-ROS/micro_ros_espidf_component.git components/micro_ros_espidf_component

idf.py set-target esp32s3
```

### Step 1.2 — Update CMakeLists.txt

`main/CMakeLists.txt`:
```cmake
idf_component_register(
    SRCS "wraith.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES micro_ros_espidf_component
)
```

### Step 1.3 — Write the Lifecycle Node

Create `main/wraith.c`:

```c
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

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rclc_lifecycle/rclc_lifecycle.h>

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#include <microros_transports.h>
#endif

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed: line %d, rc=%d\n",__LINE__,(int)temp_rc);vTaskDelete(NULL);}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Soft fail: line %d, rc=%d\n",__LINE__,(int)temp_rc);}}

static const char *TAG = "wraith";

// ============================================================
// LIFECYCLE CALLBACKS
// ============================================================

rcl_ret_t on_configure(void)
{
    ESP_LOGI(TAG, ">>> CONFIGURE: Loading model weights, setting up buffers");
    // TODO (Phase 4): Load Mahalanobis constants from flash
    // TODO (Phase 5): Load autoencoder weights from flash partition
    return RCL_RET_OK;
}

rcl_ret_t on_activate(void)
{
    ESP_LOGI(TAG, ">>> ACTIVATE: Starting feature extraction and inference");
    // TODO (Phase 2): Start feature extraction timer
    // TODO (Phase 4): Begin anomaly scoring
    return RCL_RET_OK;
}

rcl_ret_t on_deactivate(void)
{
    ESP_LOGI(TAG, ">>> DEACTIVATE: Stopping inference, freezing state");
    // TODO (Phase 2): Stop feature extraction timer
    return RCL_RET_OK;
}

rcl_ret_t on_cleanup(void)
{
    ESP_LOGI(TAG, ">>> CLEANUP: Releasing resources");
    // TODO: Free allocated buffers
    return RCL_RET_OK;
}

// ============================================================
// MAIN TASK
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

    // Create lifecycle node
    rclc_lifecycle_node_t lifecycle_node;
    RCCHECK(rclc_make_node_a_lifecycle_node(
        &lifecycle_node,
        "wraith",
        "",
        &support,
        &allocator,
        true  // publish state changes
    ));

    // Register callbacks
    rclc_lifecycle_register_on_configure(&lifecycle_node, on_configure);
    rclc_lifecycle_register_on_activate(&lifecycle_node, on_activate);
    rclc_lifecycle_register_on_deactivate(&lifecycle_node, on_deactivate);
    rclc_lifecycle_register_on_cleanup(&lifecycle_node, on_cleanup);

    // Executor with enough handles for lifecycle services
    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 5, &allocator));
    RCCHECK(rclc_lifecycle_add_to_executor(&lifecycle_node, &executor));

    ESP_LOGI(TAG, "Wraith lifecycle node started. State: UNCONFIGURED");

    while (1) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        usleep(10000);
    }

    RCCHECK(rclc_lifecycle_node_fini(&lifecycle_node, &allocator));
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
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
#endif

    xTaskCreatePinnedToCore(micro_ros_task, "micro_ros_task", 25000, NULL, 5, NULL, 1);
}
```

### Step 1.4 — Enable Lifecycle in micro-ROS Build

You may need to ensure lifecycle packages are included. Check:
```bash
cat components/micro_ros_espidf_component/colcon.meta
```

If `rclc_lifecycle` is not listed, add to the extra packages config. Usually it's included by default in recent versions.

### Step 1.5 — Configure and Build

```bash
idf.py menuconfig
# Set same WiFi/agent settings as Phase 0

idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

### Step 1.6 — Test Lifecycle from Host

**Terminal 1 — Agent:**
```bash
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6
```

**Terminal 2 — Control:**
```bash
source /opt/ros/jazzy/setup.bash

# Verify node exists
ros2 node list
# → /wraith

# Check state
ros2 lifecycle get /wraith
# → unconfigured [1]

# Walk through all transitions
ros2 lifecycle set /wraith configure
# ESP32 prints ">>> CONFIGURE: ..."
ros2 lifecycle get /wraith
# → inactive [2]

ros2 lifecycle set /wraith activate
# ESP32 prints ">>> ACTIVATE: ..."
ros2 lifecycle get /wraith
# → active [3]

ros2 lifecycle set /wraith deactivate
# ESP32 prints ">>> DEACTIVATE: ..."
ros2 lifecycle get /wraith
# → inactive [2]

ros2 lifecycle set /wraith cleanup
# ESP32 prints ">>> CLEANUP: ..."
ros2 lifecycle get /wraith
# → unconfigured [1]
```

### Step 1.7 — Stress Test

Cycle through all states 5 times rapidly:
```bash
for i in $(seq 1 5); do
  echo "--- Cycle $i ---"
  ros2 lifecycle set /wraith configure
  ros2 lifecycle set /wraith activate
  sleep 2
  ros2 lifecycle set /wraith deactivate
  ros2 lifecycle set /wraith cleanup
done
```

No crashes = success.

---

## Success Criteria

- [ ] `/wraith` appears in `ros2 node list`
- [ ] `ros2 lifecycle get /wraith` returns correct state
- [ ] All 4 transitions work (configure, activate, deactivate, cleanup)
- [ ] Each transition prints log on ESP32 serial
- [ ] No crashes during 5x rapid state cycling
- [ ] Active state stable for 60+ seconds

---

## Troubleshooting

### "ros2 lifecycle" not found
```bash
sudo apt install ros-jazzy-lifecycle-msgs
source /opt/ros/jazzy/setup.bash
```

### Node not in node list
- Agent running?
- ESP32 connected to WiFi?
- Wait 5-10 seconds for discovery

### "rclc_lifecycle.h: No such file"
Lifecycle might need explicit inclusion in micro-ROS build. Check if your component version includes it. May need to rebuild micro-ROS packages:
```bash
cd components/micro_ros_espidf_component
make -f libmicroros.mk clean
make -f libmicroros.mk
```

### Executor crashes
Increase executor handles from 5 to 8. Lifecycle uses multiple service endpoints.

### Transition returns failure
- Check callback return value
- Increase task stack to 32000 if stack overflow
