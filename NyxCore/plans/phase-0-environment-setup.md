# Phase 0 — Environment Setup & Toolchain Validation

## Objective

Get every tool installed, configured, and talking to each other. Flash a "hello world" micro-ROS publisher to the ESP32-S3 and confirm the host can see its messages. This phase produces zero application code — it only proves the pipeline works end-to-end.

## Estimated Time: 3-5 days

(Includes ordering/receiving the board if you don't have it yet)

---

## Prerequisites

- Ubuntu installed (dual-boot)
- ESP-IDF installed (you have this)
- Internet connection
- USB-C cable for board

---

## Concepts You Need to Understand

### What is ROS 2?

ROS 2 (Robot Operating System 2) is a middleware framework for robotics. Think of it like a message bus:

```
┌──────────┐         ┌──────────┐         ┌──────────┐
│  Camera  │──msg──▶│   Topic   │──msg──▶│ Detector │
│   Node   │        │ /camera/  │        │   Node   │
└──────────┘        │   image   │        └──────────┘
                    └──────────┘
```

- **Node** = a process that does one thing (read sensor, run algorithm, control motor)
- **Topic** = a named channel where messages flow (like a radio frequency)
- **Publisher** = a node that sends messages to a topic
- **Subscriber** = a node that listens to messages from a topic
- **DDS** = the underlying transport protocol (like TCP/UDP but for robotics)

Nodes don't know about each other. They just publish/subscribe to topics. This decoupling is the whole point.

### What is micro-ROS?

Regular ROS 2 needs Linux + hundreds of MB of RAM. micro-ROS is a stripped-down version that runs on microcontrollers (like your ESP32-S3). It communicates with the full ROS 2 world through an **agent**:

```
┌─────────────────────────┐         ┌───────────────────────────────┐
│      ESP32-S3           │  WiFi   │        Ubuntu Host             │
│  (micro-ROS client)     │◀──UDP──▶│   (micro-ROS agent)           │
│                         │         │         ↕                      │
│  - Runs your node       │         │   Full ROS 2 network          │
│  - Publishes topics     │         │   - ros2 topic list            │
│  - Subscribes to topics │         │   - ros2 topic echo            │
└─────────────────────────┘         └───────────────────────────────┘
```

The agent is a bridge. It translates between the lightweight XRCE-DDS protocol (MCU side) and full DDS (host side).

### What is XRCE-DDS?

DDS-XRCE (DDS for eXtremely Resource Constrained Environments) is the protocol micro-ROS uses. It's a client-server model:
- Your ESP32 is the **client**
- The micro-ROS agent on your laptop is the **server**
- Communication happens over UDP (WiFi) or Serial (USB)

### What is ESP-IDF?

ESP-IDF is Espressif's official development framework for ESP32 chips. It includes:
- Build system (CMake-based)
- FreeRTOS (real-time OS for the MCU)
- WiFi/BLE drivers
- Flash/partition tools

You already have this installed. We'll use it as the base and add micro-ROS on top.

---

## Step-by-Step Execution

### Step 0.1 — Verify ESP-IDF Version

```bash
idf.py --version
```

You need **v5.2 or higher**. If lower, update:

```bash
cd ~/esp/esp-idf
git fetch
git checkout v5.2.2
git submodule update --init --recursive
./install.sh esp32s3
source export.sh
```

### Step 0.2 — Order the ESP32-S3-DevKitC-1

**Board:** ESP32-S3-DevKitC-1 (N16R8 variant)
- N16 = 16MB Flash
- R8 = 8MB PSRAM
- Price: ~$10-15 USD

**Where to buy:**
- Amazon (fastest shipping)
- AliExpress (cheapest, 1-2 week shipping)
- Mouser/DigiKey (official distributor)

Search for: "ESP32-S3-DevKitC-1 N16R8"

While waiting for the board, you can still install ROS 2 and the micro-ROS agent.

### Step 0.3 — Install ROS 2 Jazzy on Ubuntu

Boot into Ubuntu, then:

```bash
# Set locale
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Add ROS 2 apt repository
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS 2 Jazzy
sudo apt update
sudo apt install ros-jazzy-desktop

# Source ROS 2 in every terminal
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Verify:
```bash
ros2 --help
```

### Step 0.4 — Install Docker (for micro-ROS agent)

```bash
sudo apt install docker.io
sudo systemctl start docker
sudo systemctl enable docker
sudo usermod -aG docker $USER
# LOG OUT AND BACK IN for group change to take effect
```

Verify:
```bash
docker run hello-world
```

### Step 0.5 — Test micro-ROS Agent

```bash
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6
```

Expected output:
```
[1234567890.123456] info     | UDPv4AgentLinux.cpp | init  | running...
[1234567890.123457] info     | Root.cpp           | set_verbose_level | logger setup | verbose_level: 6
```

Press Ctrl+C to stop.

### Step 0.6 — Create a micro-ROS ESP-IDF Project

```bash
mkdir -p ~/microros_ws
cd ~/microros_ws
idf.py create-project wraith_test
cd wraith_test

# Add micro-ROS component
git clone -b jazzy https://github.com/micro-ROS/micro_ros_espidf_component.git components/micro_ros_espidf_component
```

### Step 0.7 — Write the int32 Publisher Test

Replace `main/wraith_test.c`:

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
#include <std_msgs/msg/int32.h>
#include <rmw_microxrcedds_c/config.h>

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#include <microros_transports.h>
#endif

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Aborting.\n",__LINE__,(int)temp_rc);vTaskDelete(NULL);}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Continuing.\n",__LINE__,(int)temp_rc);}}

static const char *TAG = "wraith_test";

rcl_publisher_t publisher;
std_msgs__msg__Int32 msg;

void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
    (void) last_call_time;
    if (timer != NULL) {
        RCSOFTCHECK(rcl_publish(&publisher, &msg, NULL));
        msg.data++;
        ESP_LOGI(TAG, "Published: %d", (int)msg.data);
    }
}

void micro_ros_task(void * arg)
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

    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "wraith_test_node", "", &support));

    RCCHECK(rclc_publisher_init_default(
        &publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "wraith_test_topic"));

    rcl_timer_t timer;
    const unsigned int timer_timeout_ms = 1000;
    RCCHECK(rclc_timer_init_default(
        &timer,
        &support,
        RCL_MS_TO_NS(timer_timeout_ms),
        timer_callback));

    rclc_executor_t executor;
    RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
    RCCHECK(rclc_executor_add_timer(&executor, &timer));

    msg.data = 0;

    while(1) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
        usleep(10000);
    }

    RCCHECK(rcl_publisher_fini(&publisher, &node));
    RCCHECK(rcl_node_fini(&node));
    RCCHECK(rclc_support_fini(&support));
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

    xTaskCreatePinnedToCore(micro_ros_task, "micro_ros_task", 16384, NULL, 5, NULL, 1);
}
```

### Step 0.8 — Configure Build (menuconfig)

```bash
idf.py set-target esp32s3
idf.py menuconfig
```

Set these in menuconfig:
1. **micro-ROS Settings** → Transport: WiFi over UDP
2. **micro-ROS Settings** → WiFi SSID: `<your_wifi_name>`
3. **micro-ROS Settings** → WiFi Password: `<your_wifi_password>`
4. **micro-ROS Settings** → Agent IP: `<your_ubuntu_ip>`
5. **micro-ROS Settings** → Agent Port: `8888`

Find your Ubuntu IP:
```bash
ip addr show | grep "inet " | grep -v 127.0.0.1
```

### Step 0.9 — Build and Flash

```bash
idf.py build
idf.py -p /dev/ttyUSB0 flash
idf.py -p /dev/ttyUSB0 monitor
```

Port might be `/dev/ttyACM0`. Check: `ls /dev/tty*` after plugging in board.

### Step 0.10 — Verify End-to-End

Open 3 terminals:

**Terminal 1 — Agent:**
```bash
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6
```

**Terminal 2 — ROS 2 listener:**
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 topic echo /wraith_test_topic
```

Expected:
```
data: 1
data: 2
data: 3
...
```

**Terminal 3 — Serial monitor (debug):**
```bash
idf.py -p /dev/ttyUSB0 monitor
```

---

## Success Criteria

- [ ] ESP-IDF v5.2+ installed and `idf.py --version` works
- [ ] ROS 2 Jazzy installed, `ros2` command works
- [ ] Docker installed, micro-ROS agent starts without error
- [ ] ESP32-S3 flashed with int32_publisher
- [ ] ESP32 connects to WiFi and reaches agent
- [ ] `ros2 topic list` shows `/wraith_test_topic`
- [ ] `ros2 topic echo` shows incrementing numbers
- [ ] Stable for 60+ seconds without crash

---

## Troubleshooting

### "Permission denied: /dev/ttyUSB0"
```bash
sudo usermod -aG dialout $USER
# Log out and back in
```

### Build fails — "micro_ros_espidf_component not found"
Verify it's in `components/`:
```bash
ls components/micro_ros_espidf_component/CMakeLists.txt
```

### Agent: "no client connected"
- Check ESP32 serial for WiFi status
- Verify agent IP matches Ubuntu IP
- Same WiFi network required
- Firewall: `sudo ufw allow 8888/udp`

### ESP32 crashes — "Guru Meditation Error"
- Stack overflow → increase task stack to 32768
- Check serial for crash backtrace

### First build takes forever
Normal — downloads ~500MB of micro-ROS packages. If interrupted:
```bash
idf.py fullclean
idf.py build
```

### "ros2 topic list" empty
Agent must run BEFORE ESP32 boots. Restart sequence:
1. Stop agent
2. Reboot ESP32
3. Start agent
4. Wait 5 seconds
