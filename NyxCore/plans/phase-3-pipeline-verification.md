# Phase 3 — Pipeline Verification

## Objective

Publish the raw feature vector to `/diagnostics` as a standard ROS 2 DiagnosticStatus message. Verify end-to-end: ESP32 receives messages, computes features, publishes diagnostics, host reads diagnostics. Then deliberately break things and confirm features respond correctly.

## Estimated Time: 3-4 days

---

## Prerequisites

- Phase 2 complete (feature extraction working, serial output verified)
- Comfortable with lifecycle transitions

---

## Concepts You Need to Understand

### What is /diagnostics?

ROS 2 has a standard diagnostics system. Any node can publish using `diagnostic_msgs/DiagnosticStatus`:

```
DiagnosticStatus:
  level:   0=OK, 1=WARN, 2=ERROR
  name:    "wraith"
  message: "nominal"
  values:  [ {key: "rate_hz", value: "30.0"},
             {key: "jitter_ms", value: "1.2"},
             ... ]
```

Standard format — tools like `rqt_robot_monitor` can display it without knowing about wraith.

### Why Verify Before Adding ML?

```
Phase 2          Phase 3           Phase 4
┌──────┐      ┌──────────┐     ┌──────────┐
│ Raw  │ ───▶ │Published │ ──▶ │  ML on   │
│ data │      │& checked │     │  top     │
└──────┘      └──────────┘     └──────────┘
  ↑                ↑                ↑
  Garbage in?    Garbage out?    Model confused?
```

If you skip verification, bugs in feature computation hide inside the model. Fix the pipeline first.

---

## Step-by-Step Execution

### Step 3.1 — Add DiagnosticStatus Message Type

Check if `diagnostic_msgs` is included in micro-ROS:

```bash
grep -r "diagnostic_msgs" components/micro_ros_espidf_component/
```

If not found, add to extra packages config or use the **string fallback**:

```c
// Fallback: publish features as JSON string via std_msgs/String
#include <std_msgs/msg/string.h>

rcl_publisher_t diag_publisher;
std_msgs__msg__String diag_msg;
static char diag_buf[256];

// In timer callback:
snprintf(diag_buf, sizeof(diag_buf),
    "{\"score\":0,\"rate\":%.1f,\"jitter\":%.2f,\"pvar\":%.1f,\"gap\":%.3f}",
    fv.rate_hz, fv.jitter_ms, fv.payload_var, fv.gap_rate);
diag_msg.data.data = diag_buf;
diag_msg.data.size = strlen(diag_buf);
diag_msg.data.capacity = sizeof(diag_buf);
rcl_publish(&diag_publisher, &diag_msg, NULL);
```

If diagnostic_msgs IS available, use the proper type (preferred):

### Step 3.2 — Add Publisher to wraith.c (proper DiagnosticStatus)

```c
#include <diagnostic_msgs/msg/diagnostic_status.h>
#include <diagnostic_msgs/msg/key_value.h>

static rcl_publisher_t diag_publisher;
static diagnostic_msgs__msg__DiagnosticStatus diag_msg;

// In micro_ros_task(), after subscriber init:
RCCHECK(rclc_publisher_init_default(
    &diag_publisher,
    &lifecycle_node.node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(diagnostic_msgs, msg, DiagnosticStatus),
    "/diagnostics"));

diag_msg.name.data = "wraith";
diag_msg.name.size = strlen("wraith");
diag_msg.name.capacity = diag_msg.name.size + 1;
```

### Step 3.3 — Publish Features in Timer Callback

Update `feature_timer_callback`:

```c
void feature_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (!monitoring_active) return;

    feature_vector_t fv = topic_monitor_compute(&monitor);

    ESP_LOGI(TAG, "FEATURES | rate=%.1f | jitter=%.2f | pvar=%.1f | gap=%.3f",
             fv.rate_hz, fv.jitter_ms, fv.payload_var, fv.gap_rate);

    // Simple threshold (Phase 4 replaces with Mahalanobis)
    if (fv.rate_hz < 1.0f) {
        diag_msg.level = 2;  // ERROR
        diag_msg.message.data = "silent";
    } else {
        diag_msg.level = 0;  // OK
        diag_msg.message.data = "nominal";
    }
    diag_msg.message.size = strlen(diag_msg.message.data);
    diag_msg.message.capacity = diag_msg.message.size + 1;

    // Key-value pairs
    static diagnostic_msgs__msg__KeyValue kv[4];
    static char val_bufs[4][16];

    const char *keys[] = {"rate_hz", "jitter_ms", "payload_var", "gap_rate"};
    float vals[] = {fv.rate_hz, fv.jitter_ms, fv.payload_var, fv.gap_rate};

    for (int i = 0; i < 4; i++) {
        kv[i].key.data = (char*)keys[i];
        kv[i].key.size = strlen(keys[i]);
        kv[i].key.capacity = kv[i].key.size + 1;
        snprintf(val_bufs[i], sizeof(val_bufs[i]), "%.3f", vals[i]);
        kv[i].value.data = val_bufs[i];
        kv[i].value.size = strlen(val_bufs[i]);
        kv[i].value.capacity = kv[i].value.size + 1;
    }

    diag_msg.values.data = kv;
    diag_msg.values.size = 4;
    diag_msg.values.capacity = 4;

    RCSOFTCHECK(rcl_publish(&diag_publisher, &diag_msg, NULL));
}
```

### Step 3.4 — Build and Verify

```bash
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

**Host side:**
```bash
# Agent
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6

# Publisher
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 0}" --rate 30

# Activate
ros2 lifecycle set /wraith configure
ros2 lifecycle set /wraith activate

# Read diagnostics
ros2 topic echo /diagnostics
```

Expected:
```yaml
level: 0
name: "wraith"
message: "nominal"
values:
- key: "rate_hz"
  value: "29.800"
- key: "jitter_ms"
  value: "1.200"
- key: "payload_var"
  value: "0.000"
- key: "gap_rate"
  value: "0.000"
```

### Step 3.5 — Degradation Tests

**Test A — Rate drop:**
```bash
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 0}" --rate 10
```
Verify: `rate_hz` drops to ~10.

**Test B — Complete silence:**
Kill publisher (Ctrl+C).
Verify: `rate_hz` → 0. Level → ERROR.

**Test C — Burst traffic:**
```bash
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 0}" --rate 100
```
Verify: `rate_hz` → ~100.

**Test D — Simulate drops (Python):**
Create `~/drop_publisher.py`:
```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
import random

class DropPublisher(Node):
    def __init__(self):
        super().__init__('drop_publisher')
        self.pub = self.create_publisher(Int32, '/test_topic', 10)
        self.seq = 0
        self.timer = self.create_timer(1.0/30.0, self.publish)

    def publish(self):
        if random.random() > 0.15:  # 15% drop rate
            msg = Int32()
            msg.data = self.seq
            self.pub.publish(msg)
        self.seq += 1

def main():
    rclpy.init()
    rclpy.spin(DropPublisher())

if __name__ == '__main__':
    main()
```
```bash
python3 ~/drop_publisher.py
```
Verify: `gap_rate` shows ~0.15.

### Step 3.6 — Calibration Pass

Run healthy traffic (30Hz, no drops) for 5+ minutes. Record data:

```bash
# Save serial log (preferred — simpler to parse)
idf.py -p /dev/ttyUSB0 monitor 2>&1 | tee ~/wraith_calibration.log
# Run for 5 minutes, Ctrl+C
```

Save these numbers — Phase 4 needs them.

---

## Success Criteria

- [ ] DiagnosticStatus publishes to /diagnostics at ~1Hz
- [ ] `ros2 topic echo /diagnostics` shows correct format
- [ ] Rate changes reflected (test 10Hz, 30Hz, 100Hz)
- [ ] Silence detection works (publisher stopped → ERROR)
- [ ] Recovery works (restart → OK)
- [ ] 5-minute calibration data collected and saved
- [ ] No crashes during degradation tests

---

## Troubleshooting

### diagnostic_msgs not found
Use string fallback (Step 3.1). Publish as JSON string on `/wraith/status`.

### Values array empty
micro-ROS strings need `data`, `size`, AND `capacity`. Check each KeyValue.

### Diagnostics show stale data
Check timer fires. Verify executor handle count is enough.

### Rate shows NaN or Inf
Add guard: `if (mean_gap_us > 0)` before division.
