// ============================================================
//  SLAM BOT — main.cpp
//  Publishes : /scan  (sensor_msgs/LaserScan - 3 ToF Rays)
//              /odom  (nav_msgs/Odometry)
//              /tf    (tf2_msgs/TFMessage)
//  Subscribes: /cmd_vel (geometry_msgs/Twist)
//  Odometry source: wheel encoders only (no IMU/MPU).
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <sensor_msgs/msg/laser_scan.h>
#include <nav_msgs/msg/odometry.h>
#include <geometry_msgs/msg/twist.h>

#include "tof.h"
#include "motor.h"

// ─────────────────────────────────────────────
//  WiFi & Agent Configuration
// ─────────────────────────────────────────────
char ssid[] = "ererc_dhrn_2.4";
char psw[] = "CLB2837D55";

IPAddress agent_ip(192, 168, 1, 71);
size_t agent_port = 8888;

// ─────────────────────────────────────────────
//  Publish Rates
// ─────────────────────────────────────────────
const long SCAN_INTERVAL_MS = 100;
const long ODOM_INTERVAL_MS = 20;
const float ODOM_DT = ODOM_INTERVAL_MS / 1000.0f;

// ─────────────────────────────────────────────
//  micro-ROS Handles & Buffers
// ─────────────────────────────────────────────
rcl_publisher_t scan_pub;
rcl_publisher_t odom_pub;
rcl_subscription_t cmd_vel_sub;

sensor_msgs__msg__LaserScan scan_msg;
nav_msgs__msg__Odometry odom_msg;

// NOTE: /tf is intentionally NOT published from firmware — tf2_msgs
// isn't in micro-ROS's default built-in message set here. Instead a
// host-side node subscribes to /odom and broadcasts odom->base_link
// via tf2_ros. See odom_to_tf.py.
geometry_msgs__msg__Twist cmd_msg;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;

// 3 ToF sensors map to 3 laser rays
float ranges[3];
float intensities[3];

// ─────────────────────────────────────────────
//  State Machine
// ─────────────────────────────────────────────
enum AgentState
{
	WAITING_AGENT,
	AGENT_AVAILABLE,
	AGENT_CONNECTED,
	AGENT_DISCONNECTED
} state;

unsigned long last_ping_ms = 0;
unsigned long last_scan_ms = 0;
unsigned long last_odom_ms = 0;
const long PING_INTERVAL = 500;

// ─────────────────────────────────────────────
//  Forward Declarations
// ─────────────────────────────────────────────
bool create_entities();
void destroy_entities();
void wifi_setup();
void init_scan_msg();
void init_odom_msg();
void cmd_vel_callback(const void *msgin);
void publish_scan(ToFReadings readings, int64_t time_ns);
void publish_odom(int64_t time_ns);

// ─────────────────────────────────────────────
//  WiFi Setup
// ─────────────────────────────────────────────
void wifi_setup()
{
	WiFi.setAutoReconnect(true);
	WiFi.persistent(true);
	WiFi.begin(ssid, psw);

	Serial.print("[WiFi] Connecting");
	int attempts = 0;
	while (WiFi.status() != WL_CONNECTED && attempts < 30)
	{
		digitalWrite(2, HIGH);
		delay(250);
		digitalWrite(2, LOW);
		delay(250);
		Serial.print(".");
		attempts++;
	}
	if (WiFi.status() == WL_CONNECTED)
	{
		Serial.println(" Connected!");
		Serial.print("[WiFi] IP: ");
		Serial.println(WiFi.localIP());
		digitalWrite(2, HIGH);
	}
	else
	{
		Serial.println(" FAILED!");
		digitalWrite(2, LOW);
	}
}

// ─────────────────────────────────────────────
//  Message Initializers
// ─────────────────────────────────────────────
void init_scan_msg()
{
	static char frame_id[] = "laser";
	scan_msg.header.frame_id.data = frame_id;
	scan_msg.header.frame_id.size = strlen(frame_id);
	scan_msg.header.frame_id.capacity = strlen(frame_id) + 1;

	scan_msg.angle_min = -1.570796f; // -90 degrees in rad
	scan_msg.angle_max = 1.570796f;	 // +90 degrees in rad
	scan_msg.angle_increment = 1.570796f;
	scan_msg.time_increment = 0.0f;
	scan_msg.scan_time = 0.1f;
	scan_msg.range_min = 0.03f; // 30mm min range for VL53L0X
	scan_msg.range_max = 2.00f; // 2000mm max operational range

	ranges[0] = 0.0f;
	ranges[1] = 0.0f;
	ranges[2] = 0.0f;

	intensities[0] = 50.0f;
	intensities[1] = 50.0f;
	intensities[2] = 50.0f;

	scan_msg.ranges.data = ranges;
	scan_msg.ranges.size = 3;
	scan_msg.ranges.capacity = 3;

	scan_msg.intensities.data = intensities;
	scan_msg.intensities.size = 3;
	scan_msg.intensities.capacity = 3;
}

void init_odom_msg()
{
	static char odom_frame[] = "odom";
	static char base_frame[] = "base_link";

	odom_msg.header.frame_id.data = odom_frame;
	odom_msg.header.frame_id.size = strlen(odom_frame);
	odom_msg.header.frame_id.capacity = strlen(odom_frame) + 1;
	odom_msg.child_frame_id.data = base_frame;
	odom_msg.child_frame_id.size = strlen(base_frame);
	odom_msg.child_frame_id.capacity = strlen(base_frame) + 1;

	odom_msg.pose.covariance[0] = 0.001;
	odom_msg.pose.covariance[7] = 0.001;
	odom_msg.pose.covariance[35] = 0.01;
	odom_msg.twist.covariance[0] = 0.001;
	odom_msg.twist.covariance[35] = 0.01;
}

// ─────────────────────────────────────────────
//  cmd_vel Callback
// ─────────────────────────────────────────────
void cmd_vel_callback(const void *msgin)
{
	const geometry_msgs__msg__Twist *msg =
		(const geometry_msgs__msg__Twist *)msgin;
	cmd_linear_x = msg->linear.x;
	cmd_angular_z = msg->angular.z;
	last_cmd_ms = millis(); // re-arms watchdog
}

// ─────────────────────────────────────────────
//  Publish Helpers
// ─────────────────────────────────────────────
void publish_scan(ToFReadings readings, int64_t time_ns)
{
	scan_msg.header.stamp.sec = (int32_t)(time_ns / 1000000000LL);
	scan_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

	// Helper lambda for converting raw mm to laser_scan float meters
	auto parse_dist = [](uint16_t mm) -> float
	{
		if (mm == 0 || mm >= 8190)
			return scan_msg.range_max;
		float m = mm / 1000.0f;
		if (m < scan_msg.range_min)
			return scan_msg.range_min;
		if (m > scan_msg.range_max)
			return scan_msg.range_max;
		return m;
	};

	// angle_min (-90°) is physically the robot's RIGHT (clockwise from
	// forward = -y in ROS convention); angle_max (+90°) is physically LEFT.
	ranges[0] = parse_dist(readings.right_mm); // -90° = right
	ranges[1] = parse_dist(readings.front_mm); //   0°
	ranges[2] = parse_dist(readings.left_mm);  // +90° = left

	rcl_publish(&scan_pub, &scan_msg, NULL);
}

void publish_odom(int64_t time_ns)
{
	motor_update_odometry(ODOM_DT);

	odom_msg.header.stamp.sec = (int32_t)(time_ns / 1000000000LL);
	odom_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

	odom_msg.pose.pose.position.x = odom_x;
	odom_msg.pose.pose.position.y = odom_y;
	odom_msg.pose.pose.position.z = 0.0;

	odom_msg.pose.pose.orientation.x = 0.0;
	odom_msg.pose.pose.orientation.y = 0.0;
	odom_msg.pose.pose.orientation.z = sinf(odom_theta / 2.0f);
	odom_msg.pose.pose.orientation.w = cosf(odom_theta / 2.0f);

	odom_msg.twist.twist.linear.x = odom_vx;
	odom_msg.twist.twist.angular.z = odom_vtheta;

	rcl_publish(&odom_pub, &odom_msg, NULL);
}

// ─────────────────────────────────────────────
//  Create / Destroy micro-ROS Entities
// ─────────────────────────────────────────────
bool create_entities()
{
	rmw_uros_sync_session(1000);

	if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK)
	{
		Serial.println("[ERR] support init");
		return false;
	}
	if (rclc_node_init_default(&node, "slam_bot_node", "", &support) != RCL_RET_OK)
	{
		Serial.println("[ERR] node init");
		return false;
	}
	if (rclc_publisher_init_default(
			&scan_pub, &node,
			ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
			"scan") != RCL_RET_OK)
	{
		Serial.println("[ERR] scan pub");
		return false;
	}
	if (rclc_publisher_init_default(
			&odom_pub, &node,
			ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
			"/odom") != RCL_RET_OK)
	{
		Serial.println("[ERR] odom pub");
		return false;
	}
	if (rclc_subscription_init_default(
			&cmd_vel_sub, &node,
			ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
			"/cmd_vel") != RCL_RET_OK)
	{
		Serial.println("[ERR] cmd_vel sub");
		return false;
	}
	if (rclc_executor_init(&executor, &support.context, 1, &allocator) != RCL_RET_OK)
	{
		Serial.println("[ERR] executor init");
		return false;
	}
	if (rclc_executor_add_subscription(
			&executor, &cmd_vel_sub, &cmd_msg,
			&cmd_vel_callback, ON_NEW_DATA) != RCL_RET_OK)
	{
		Serial.println("[ERR] add subscription");
		return false;
	}
	return true;
}

void destroy_entities()
{
	rmw_context_t *rmw_ctx = rcl_context_get_rmw_context(&support.context);
	(void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_ctx, 0);

	rcl_publisher_fini(&scan_pub, &node);
	rcl_publisher_fini(&odom_pub, &node);
	rcl_subscription_fini(&cmd_vel_sub, &node);
	rcl_node_fini(&node);
	rclc_executor_fini(&executor);
	rclc_support_fini(&support);

	last_cmd_ms = ULONG_MAX;
}

// ─────────────────────────────────────────────
//  Setup
// ─────────────────────────────────────────────
void setup()
{
	WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

	Serial.begin(115200);
	pinMode(2, OUTPUT);
	digitalWrite(2, LOW);
	delay(2000);

	// Hardware Initializations
	Serial.println("Testing Motors");
	motor_setup();
	Serial.println("Motors complete and Tof Beginning");
	tof_setup();
	Serial.println("Tof Complete");

	wifi_setup();

	set_microros_wifi_transports(ssid, psw, agent_ip, agent_port);
	delay(2000);

	allocator = rcl_get_default_allocator();
	init_scan_msg();
	init_odom_msg();

	state = WAITING_AGENT;
}

// ─────────────────────────────────────────────
//  Main Loop
// ─────────────────────────────────────────────
void loop()
{
	unsigned long now = millis();

	// Poll physical state button
	motor_poll_button();

	// WiFi watchdog
	if (WiFi.status() != WL_CONNECTED)
	{
		Serial.println("[WiFi] Lost — reconnecting...");
		digitalWrite(2, LOW);
		wifi_setup();
		set_microros_wifi_transports(ssid, psw, agent_ip, agent_port);
		delay(500);
		state = WAITING_AGENT;
		return;
	}

	// Read all 3 ToF distance sensors simultaneously
	ToFReadings tof_data = tof_read_all();

	switch (state)
	{
	case WAITING_AGENT:
		if (now - last_ping_ms >= PING_INTERVAL)
		{
			last_ping_ms = now;
			if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
			{
				state = AGENT_AVAILABLE;
				Serial.println("[Agent] Found!");
			}
			else
			{
				Serial.println("[Agent] Waiting...");
			}
		}
		break;

	case AGENT_AVAILABLE:
		if (create_entities())
		{
			state = AGENT_CONNECTED;
			Serial.println("[micro-ROS] Publishing /scan  /odom");
		}
		else
		{
			Serial.println("[micro-ROS] Entity creation failed — retrying...");
			destroy_entities();
			state = WAITING_AGENT;
		}
		break;

	case AGENT_CONNECTED:
	{
		if (rmw_uros_epoch_nanos() < 1000000000000LL)
		{
			rmw_uros_sync_session(10);
		}
		int64_t time_ns = rmw_uros_epoch_nanos();

		if (now - last_scan_ms >= SCAN_INTERVAL_MS)
		{
			last_scan_ms = now;
			publish_scan(tof_data, time_ns);
			Serial.printf("[Scan] L:%u mm  F:%u mm  R:%u mm\n",
						  tof_data.left_mm, tof_data.front_mm, tof_data.right_mm);
		}

		if (now - last_odom_ms >= ODOM_INTERVAL_MS)
		{
			last_odom_ms = now;
			publish_odom(time_ns);
			Serial.printf("[Odom] x=%.3f  y=%.3f  th=%.3f\n",
						  odom_x, odom_y, odom_theta);
		}

		if (rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5)) != RCL_RET_OK)
		{
			Serial.println("[micro-ROS] Agent disconnected!");
			state = AGENT_DISCONNECTED;
			break;
		}

		motor_drive_tick();
		break;
	}

	case AGENT_DISCONNECTED:
		motor_stop_all();
		destroy_entities();
		state = WAITING_AGENT;
		Serial.println("[micro-ROS] Cleaned up — waiting for agent...");
		break;
	}

	delay(5);
}