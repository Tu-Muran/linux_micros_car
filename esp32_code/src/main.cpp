#include <Arduino.h>
#include <math.h>
#include <string.h>

#include <micro_ros_platformio.h>
#include <WiFi.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <rmw_microros/time_sync.h>

#include "Move.h"
#include "Kinematics.h"

Move move;
Kinematics kinematics;

// =====================================================
// 全局状态
// =====================================================

// Wi-Fi 初始化完成标志
static volatile bool wifi_ready = false;

// 里程计数据保护
static portMUX_TYPE odom_mux = portMUX_INITIALIZER_UNLOCKED;
static odom_t odom_snapshot = {};

// =====================================================
// micro-ROS
// =====================================================

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;

rcl_node_t node;
rcl_subscription_t subscriber;
geometry_msgs__msg__Twist sub_msg;

rcl_publisher_t odom_publisher;
nav_msgs__msg__Odometry odom_msg;

// =====================================================
// Wi-Fi 配置
// =====================================================

char wifi_ssid[] = "yywifiyy";
char wifi_password[] = "66666666";

const char *host_ip = "10.184.213.206";

const uint16_t agent_port = 8888;
const uint16_t host_port = 8080;

// =====================================================
// LiDAR 配置
// =====================================================

#define LIDAR_RX 4
#define LIDAR_TX 5

#define LIDAR_BAUD 230400
#define LIDAR_RX_BUFFER_SIZE 8192
#define BRIDGE_BUF_SIZE 4096

HardwareSerial lidarSerial(1);
WiFiClient tcp_client;

// =====================================================
// ROS 字符串初始化
// =====================================================

template <typename StringT>
static void set_ros_string(StringT &str, const char *value)
{
  str.data = const_cast<char *>(value);
  str.size = strlen(value);
  str.capacity = str.size + 1;
}

// =====================================================
// Odometry 初始化
// =====================================================

static void init_odom_msg()
{
  set_ros_string(odom_msg.header.frame_id, "odom");
  set_ros_string(odom_msg.child_frame_id, "base_footprint");

  odom_msg.pose.covariance[0] = 0.01;
  odom_msg.pose.covariance[7] = 0.01;
  odom_msg.pose.covariance[14] = 1e6;
  odom_msg.pose.covariance[21] = 1e6;
  odom_msg.pose.covariance[28] = 1e6;
  odom_msg.pose.covariance[35] = 0.05;

  odom_msg.twist.covariance[0] = 0.01;
  odom_msg.twist.covariance[7] = 1e6;
  odom_msg.twist.covariance[14] = 1e6;
  odom_msg.twist.covariance[21] = 1e6;
  odom_msg.twist.covariance[28] = 1e6;
  odom_msg.twist.covariance[35] = 0.05;
}

// =====================================================
// 发布里程计
// =====================================================

static void publish_odom()
{
  odom_t s;

  portENTER_CRITICAL(&odom_mux);
  s = odom_snapshot;
  portEXIT_CRITICAL(&odom_mux);

  int64_t stamp_ns = rmw_uros_epoch_nanos();

  if (stamp_ns > 0)
  {
    odom_msg.header.stamp.sec =
        (int32_t)(stamp_ns / 1000000000LL);

    odom_msg.header.stamp.nanosec =
        (uint32_t)(stamp_ns % 1000000000LL);
  }

  odom_msg.pose.pose.position.x = s.x;
  odom_msg.pose.pose.position.y = s.y;
  odom_msg.pose.pose.position.z = 0.0;

  odom_msg.pose.pose.orientation.x = 0.0;
  odom_msg.pose.pose.orientation.y = 0.0;
  odom_msg.pose.pose.orientation.z = sinf(s.yaw * 0.5f);
  odom_msg.pose.pose.orientation.w = cosf(s.yaw * 0.5f);

  odom_msg.twist.twist.linear.x = s.linear_speed;
  odom_msg.twist.twist.angular.z = s.angular_speed;

  rcl_publish(&odom_publisher, &odom_msg, NULL);
}

// =====================================================
// cmd_vel 回调
// =====================================================

void twist_callback(const void *msg_in)
{
  const geometry_msgs__msg__Twist *t =
      (const geometry_msgs__msg__Twist *)msg_in;

  move.setTarget(t->linear.x, t->angular.z);

  Serial.printf(
      "[TWIST] lin=%.3f ang=%.3f -> tgtL=%.0f tgtR=%.0f mm/s\n",
      t->linear.x,
      t->angular.z,
      move.leftTarget(),
      move.rightTarget());
}

// =====================================================
// micro-ROS 任务
// Core 0
// =====================================================

void microros_task(void *param)
{
  Serial.println("[WIFI] Initializing WiFi transport...");

  IPAddress agent_ip;

  if (!agent_ip.fromString(host_ip))
  {
    Serial.println("[ERROR] Invalid agent IP");
    vTaskDelete(NULL);
    return;
  }

  // 初始化 micro-ROS WiFi transport
  set_microros_wifi_transports(
      wifi_ssid,
      wifi_password,
      agent_ip,
      agent_port);

  Serial.println("[WIFI] Waiting for connection...");

  // 等待 Wi-Fi 连接
  while (WiFi.status() != WL_CONNECTED)
  {
    Serial.printf(
        "[WIFI] status=%d\n",
        WiFi.status());

    delay(500);
  }

  Serial.print("[WIFI] Connected, IP=");
  Serial.println(WiFi.localIP());

  // 通知雷达任务 Wi-Fi 已连接
  wifi_ready = true;

  delay(2000);

  // 初始化 micro-ROS
  allocator = rcl_get_default_allocator();

  rcl_ret_t ret;

  ret = rclc_support_init(
      &support,
      0,
      NULL,
      &allocator);

  if (ret != RCL_RET_OK)
  {
    Serial.printf("[ROS] support init failed: %d\n", ret);
    vTaskDelete(NULL);
    return;
  }

  ret = rclc_node_init_default(
      &node,
      "esp32_car",
      "",
      &support);

  if (ret != RCL_RET_OK)
  {
    Serial.printf("[ROS] node init failed: %d\n", ret);
    vTaskDelete(NULL);
    return;
  }

  ret = rclc_subscription_init_default(
      &subscriber,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
          geometry_msgs,
          msg,
          Twist),
      "/cmd_vel");

  if (ret != RCL_RET_OK)
  {
    Serial.printf("[ROS] subscription init failed: %d\n", ret);
    vTaskDelete(NULL);
    return;
  }

  ret = rclc_publisher_init_default(
      &odom_publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(
          nav_msgs,
          msg,
          Odometry),
      "/odom");

  if (ret != RCL_RET_OK)
  {
    Serial.printf("[ROS] publisher init failed: %d\n", ret);
    vTaskDelete(NULL);
    return;
  }

  init_odom_msg();

  // 与 Agent 对时
  rmw_uros_sync_session(1000);

  ret = rclc_executor_init(
      &executor,
      &support.context,
      1,
      &allocator);

  if (ret != RCL_RET_OK)
  {
    Serial.printf("[ROS] executor init failed: %d\n", ret);
    vTaskDelete(NULL);
    return;
  }

  ret = rclc_executor_add_subscription(
      &executor,
      &subscriber,
      &sub_msg,
      &twist_callback,
      ON_NEW_DATA);

  if (ret != RCL_RET_OK)
  {
    Serial.printf("[ROS] add subscription failed: %d\n", ret);
    vTaskDelete(NULL);
    return;
  }

  Serial.println("[ROS] micro-ROS initialized");

  uint32_t last_odom_ms = 0;
  uint32_t last_ros_log = 0;

  while (true)
  {
    rclc_executor_spin_some(
        &executor,
        RCL_MS_TO_NS(10));

    uint32_t now = millis();

    if (now - last_odom_ms >= 50)
    {
      last_odom_ms = now;
      publish_odom();
    }

    if (now - last_ros_log >= 5000)
    {
      last_ros_log = now;
      Serial.printf(
          "[ROS] running, WiFi=%d, FreeHeap=%u\n",
          WiFi.status(),
          ESP.getFreeHeap());
    }

    delay(1);
  }
}

// =====================================================
// LiDAR TCP 转发任务
// Core 1
// =====================================================

void microros_task1(void *param)
{
  Serial.println("[TCP] Waiting for WiFi...");

  // 必须等待 Wi-Fi 完成初始化
  while (!wifi_ready)
  {
    delay(100);
  }

  Serial.println("[TCP] WiFi ready");

  // 初始化雷达 UART
  lidarSerial.setRxBufferSize(LIDAR_RX_BUFFER_SIZE);

  lidarSerial.begin(
      LIDAR_BAUD,
      SERIAL_8N1,
      LIDAR_RX,
      LIDAR_TX);

  Serial.println("[Setup] lidarSerial initialized");

  static uint8_t buf[BRIDGE_BUF_SIZE];

  uint32_t last_connect_attempt = 0;
  uint32_t last_wifi_log = 0;

  while (true)
  {
    uint32_t now = millis();

    // 定期检查 Wi-Fi
    if (now - last_wifi_log >= 3000)
    {
      last_wifi_log = now;

      Serial.printf(
          "[WIFI] status=%d RSSI=%d FreeHeap=%u\n",
          WiFi.status(),
          WiFi.RSSI(),
          ESP.getFreeHeap());
    }

    // Wi-Fi 断开时，不操作 TCP
    if (WiFi.status() != WL_CONNECTED)
    {
      if (tcp_client.connected())
      {
        tcp_client.stop();
      }

      delay(100);
      continue;
    }

    // TCP 断开，尝试重连
    if (!tcp_client.connected())
    {
      tcp_client.stop();

      if (now - last_connect_attempt >= 2000)
      {
        last_connect_attempt = now;

        Serial.printf(
            "[TCP] Connecting to %s:%u\n",
            host_ip,
            host_port);

        if (tcp_client.connect(host_ip, host_port))
        {
          tcp_client.setNoDelay(true);
          Serial.println("[TCP] Connected");
        }
        else
        {
          Serial.println("[TCP] Connect failed");
        }
      }

      delay(1);
      continue;
    }

    // 读取雷达串口数据
    int avail = lidarSerial.available();

    if (avail > 0)
    {
      size_t to_read = (size_t)avail;

      if (to_read > sizeof(buf))
      {
        to_read = sizeof(buf);
      }

      size_t len = lidarSerial.read(buf, to_read);

      if (len > 0)
      {
        size_t sent = tcp_client.write(buf, len);

        if (sent != len)
        {
          Serial.printf(
              "[TCP] Send incomplete: %u/%u\n",
              (unsigned)sent,
              (unsigned)len);

          tcp_client.stop();

          delay(10);
        }
      }
    }

    delay(1);
  }
}

// =====================================================
// Arduino setup
// =====================================================

void setup()
{
  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("========== ESP32 START ==========");

  Serial.printf(
      "[BOOT] Reset reason=%d\n",
      (int)esp_reset_reason());

  Serial.printf(
      "[BOOT] FreeHeap=%u\n",
      ESP.getFreeHeap());

  move.begin();

  kinematics.setParams(
      Move::MM_PER_TICK,
      Move::WHEEL_TRACK_MM);

  // Core 0: micro-ROS + WiFi 初始化
  BaseType_t ros_result = xTaskCreatePinnedToCore(
      microros_task,
      "microros_task",
      10240,
      NULL,
      1,
      NULL,
      0);

  if (ros_result != pdPASS)
  {
    Serial.println("[ERROR] Failed to create micro-ROS task");
  }

  // Core 1: LiDAR TCP 转发
  BaseType_t lidar_result = xTaskCreatePinnedToCore(
      microros_task1,
      "lidar_tcp_task",
      10240,
      NULL,
      1,
      NULL,
      1);

  if (lidar_result != pdPASS)
  {
    Serial.println("[ERROR] Failed to create LiDAR task");
  }

  Serial.println("[BOOT] Tasks created");
}

// =====================================================
// Arduino loop
// Core 1
// =====================================================

void loop()
{
  move.spinOnce();

  // 里程计更新
  kinematics.update(
      micros(),
      move.leftTicks(),
      move.rightTicks());

  portENTER_CRITICAL(&odom_mux);
  odom_snapshot = kinematics.odom();
  portEXIT_CRITICAL(&odom_mux);

  // 电机状态输出
  static uint32_t last_print = 0;

  uint32_t now = millis();

  if (now - last_print >= 100)
  {
    last_print = now;

    Serial.printf(
        "[SPD] L=%.1f R=%.1f mm/s | tgtL=%.0f tgtR=%.0f | PWM L=%.0f R=%.0f\n",
        move.leftSpeed(),
        move.rightSpeed(),
        move.leftTarget(),
        move.rightTarget(),
        move.leftPwm(),
        move.rightPwm());
  }

  delay(10);
}
