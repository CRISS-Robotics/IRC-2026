#include <Arduino.h>
#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>

#include <sensor_msgs/msg/imu.h>

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#define RCCHECK(fn) if ((fn) != RCL_RET_OK) { Serial.println("RCL FAIL"); while(1); }
#define RCSOFTCHECK(fn) if (fn != RCL_RET_OK) {}
#define ACCEL_LSB_PER_G 16384.0
#define GYRO_LSB_PER_DPS 131.0
#define DEG2RAD 0.017453292519943295

#define ax_off_imu1 -2654
#define ay_off_imu1 -5995
#define az_off_imu1 4274
#define gx_off_imu1 59
#define gy_off_imu1 12
#define gz_off_imu1 8

#define ax_off_imu2 -3238
#define ay_off_imu2 1823
#define az_off_imu2 2613
#define gx_off_imu2 -253
#define gy_off_imu2 113
#define gz_off_imu2 -1

#define ax_off_imu3 -2766
#define ay_off_imu3 1315
#define az_off_imu3 3399
#define gx_off_imu3 65
#define gy_off_imu3 -13
#define gz_off_imu3 33

// ---------------- micro-ROS ----------------
rcl_node_t node;
rcl_publisher_t imu_pub[3];
rclc_support_t support;

sensor_msgs__msg__Imu imu_msg[3];
Adafruit_MPU6050 imu1, imu2, imu3;

// Converted to SI units
const float ax_bias_imu1 = (ax_off_imu1 / ACCEL_LSB_PER_G) * 9.80665;
const float ay_bias_imu1 = (ay_off_imu1 / ACCEL_LSB_PER_G) * 9.80665;
const float az_bias_imu1 = (az_off_imu1 / ACCEL_LSB_PER_G) * 9.80665;

const float gx_bias_imu1 = (gx_off_imu1 / GYRO_LSB_PER_DPS) * DEG2RAD;
const float gy_bias_imu1 = (gy_off_imu1 / GYRO_LSB_PER_DPS) * DEG2RAD;
const float gz_bias_imu1 = (gz_off_imu1 / GYRO_LSB_PER_DPS) * DEG2RAD;

const float ax_bias_imu2 = (ax_off_imu2 / ACCEL_LSB_PER_G) * 9.80665;
const float ay_bias_imu2 = (ay_off_imu2 / ACCEL_LSB_PER_G) * 9.80665;
const float az_bias_imu2 = (az_off_imu2 / ACCEL_LSB_PER_G) * 9.80665;

const float gx_bias_imu2 = (gx_off_imu2 / GYRO_LSB_PER_DPS) * DEG2RAD;
const float gy_bias_imu2 = (gy_off_imu2 / GYRO_LSB_PER_DPS) * DEG2RAD;
const float gz_bias_imu2 = (gz_off_imu2 / GYRO_LSB_PER_DPS) * DEG2RAD;

const float ax_bias_imu3 = (ax_off_imu3 / ACCEL_LSB_PER_G) * 9.80665;
const float ay_bias_imu3 = (ay_off_imu3 / ACCEL_LSB_PER_G) * 9.80665;
const float az_bias_imu3 = (az_off_imu3 / ACCEL_LSB_PER_G) * 9.80665;

const float gx_bias_imu3 = (gx_off_imu3 / GYRO_LSB_PER_DPS) * DEG2RAD;
const float gy_bias_imu3 = (gy_off_imu3 / GYRO_LSB_PER_DPS) * DEG2RAD;
const float gz_bias_imu3 = (gz_off_imu3 / GYRO_LSB_PER_DPS) * DEG2RAD;

// ---------------- Setup ----------------
void setup()
{
  Serial.begin(115200);
  Wire.begin();

  set_microros_transports();

  delay(5000);

  imu1.begin(0x68, &Wire);
  imu2.begin(0x69, &Wire);
  imu3.begin(0x68, &Wire1);

  rcl_allocator_t allocator = rcl_get_default_allocator();

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "imu_node", "", &support));

  const char * imu_frames[3] = {"imu_1_link", "imu_2_link", "imu_3_link"};

  for (int i = 0; i < 3; i++)
  {
    imu_msg[i].header.frame_id.data = (char *)malloc(strlen(imu_frames[i]) + 1);
    strcpy(imu_msg[i].header.frame_id.data, imu_frames[i]);
    imu_msg[i].header.frame_id.size = strlen(imu_frames[i]);
    imu_msg[i].header.frame_id.capacity = imu_msg[i].header.frame_id.size + 1;

    for (int j = 0; j < 9; j++) 
    {
      imu_msg[i].angular_velocity_covariance[j] = 0.0;
      imu_msg[i].linear_acceleration_covariance[j] = 0.0;
    }
    imu_msg[i].angular_velocity_covariance[0] = 0.01;
    imu_msg[i].angular_velocity_covariance[4] = 0.01;
    imu_msg[i].angular_velocity_covariance[8] = 0.01;

    imu_msg[i].linear_acceleration_covariance[0] = 0.1;
    imu_msg[i].linear_acceleration_covariance[4] = 0.1;
    imu_msg[i].linear_acceleration_covariance[8] = 0.1;

    imu_msg[i].orientation.w = 1.0;
    imu_msg[i].orientation.x = 0.0;
    imu_msg[i].orientation.y = 0.0;
    imu_msg[i].orientation.z = 0.0;
    imu_msg[i].orientation_covariance[0] = -1;
  }
  const char * topics[3] = { "/imu1", "/imu2", "/imu3" };
  for (int i = 0; i < 3; i++)
  {
    RCCHECK(rclc_publisher_init_default(&imu_pub[i], &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), topics[i]));
  }
}

// ---------------- Loop ----------------
void loop()
{
  static unsigned long last_pub = 0;
  if(millis()-last_pub>1000)
  {
    sensors_event_t a[3], g[3], t[3];

    imu1.getEvent(&a[0], &g[0], &t[0]);
    imu2.getEvent(&a[1], &g[1], &t[1]);
    imu3.getEvent(&a[2], &g[2], &t[2]);

    imu_msg[0].linear_acceleration.x = a[0].acceleration.x-ax_bias_imu1;
    imu_msg[0].linear_acceleration.y = a[0].acceleration.y-ay_bias_imu1;
    imu_msg[0].linear_acceleration.z = a[0].acceleration.z-az_bias_imu1;

    imu_msg[0].angular_velocity.x = g[0].gyro.x-gx_bias_imu1;
    imu_msg[0].angular_velocity.y = g[0].gyro.y-gy_bias_imu1;
    imu_msg[0].angular_velocity.z = g[0].gyro.z-gz_bias_imu1;

    imu_msg[1].linear_acceleration.x = a[1].acceleration.x-ax_bias_imu2;
    imu_msg[1].linear_acceleration.y = a[1].acceleration.y-ay_bias_imu2;
    imu_msg[1].linear_acceleration.z = a[1].acceleration.z-az_bias_imu2;

    imu_msg[1].angular_velocity.x = g[1].gyro.x-gx_bias_imu2;
    imu_msg[1].angular_velocity.y = g[1].gyro.y-gy_bias_imu2;
    imu_msg[1].angular_velocity.z = g[1].gyro.z-gz_bias_imu2;

    imu_msg[2].linear_acceleration.x = a[2].acceleration.x-ax_bias_imu3;
    imu_msg[2].linear_acceleration.y = a[2].acceleration.y-ay_bias_imu3;
    imu_msg[2].linear_acceleration.z = a[2].acceleration.z-az_bias_imu3;

    imu_msg[2].angular_velocity.x = g[2].gyro.x-gx_bias_imu3;
    imu_msg[2].angular_velocity.y = g[2].gyro.y-gy_bias_imu3;
    imu_msg[2].angular_velocity.z = g[2].gyro.z-gz_bias_imu3;

    for(int i=0;i<3;i++)
    {
      int64_t now = rmw_uros_epoch_nanos();
      imu_msg[i].header.stamp.sec = now / 1000000000;
      imu_msg[i].header.stamp.nanosec = now % 1000000000;

      RCSOFTCHECK(rcl_publish(&imu_pub[i], &imu_msg[i], NULL));
    }
    last_pub=millis();
  }
}