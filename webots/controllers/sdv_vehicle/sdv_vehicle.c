/*
 * SDV vehicle controller - edge I/O only.
 *
 * This controller no longer drives the vehicle. It:
 *   1. reads the Webots sensors and publishes raw streams to the ECUs,
 *   2. receives the actuation command computed by ECU 1 (Dynamics),
 *   3. applies it to the car and enforces a watchdog fail-safe.
 *
 * Data plane (UDP loopback):
 *   ECU 1 (Dynamics)   : 6001   ECU 2 (Powertrain) : 6002
 *   ECU 3 (ADAS)       : 6003   ECU 4 (Body)       : 6004
 *   Chase camera       : 6005
 * Control plane (UDP loopback):
 *   ECU 1 -> controller: 6010   controller -> ECU 1: 6011
 *
 * Decision making lives in the Decision Maker, command validation in ECU 1.
 *
 * Drive mode:
 *   DRIVE_MODE env var selects the driving pipeline:
 *     0 = AUTO   : pipeline actuel (lockstep + SdvCommand via SDV_CMD_MAGIC)
 *     1 = MANUAL : commandes manuelles (SdvManualCommand via SDV_MANUAL_CMD_MAGIC)
 *   En MANUAL, le lockstep est desactive : la derniere commande manuelle est
 *   appliquee avec un watchdog temps reel (COMMAND_TIMEOUT), frein a fond sinon.
 *   Le champ `mode` de SdvManualCommand permet aussi de basculer AUTO/MANUAL
 *   dynamiquement sans relancer Webots (utile pour l'app Drive).
 */

#include <webots/camera.h>
#include <webots/device.h>
#include <webots/lidar.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>
#include <webots/supervisor.h>
#include <webots/vehicle/car.h>
#include <webots/vehicle/driver.h>

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#include "ecu_bus.h"

enum { X, Y, Z };

#define TIME_STEP 50
#define COMMAND_TIMEOUT 0.5
#define CAMERA_JPEG_QUALITY 85
#define DRIVE_MODE_AUTO 0
#define DRIVE_MODE_MANUAL 1

static int camera_jpeg_quality = CAMERA_JPEG_QUALITY;
static bool camera_jpeg_enabled = true;
/* DRIVE_MODE runtime state: 0=AUTO, 1=MANUAL (env DRIVE_MODE, overridable
 * dynamically via SdvManualCommand.mode). */
static int drive_mode = DRIVE_MODE_AUTO;

// Sensors
static WbDeviceTag camera;
static int camera_width = -1;
static int camera_height = -1;
static double camera_fov = -1.0;
static bool has_camera = false;

static WbDeviceTag sick;
static int sick_width = -1;
static double sick_fov = -1.0;
static bool enable_collision_avoidance = false;

// Articulated body devices (doors / windows / rear dumper)
static WbDeviceTag body_door_motor[SDV_DOOR_COUNT];
static WbDeviceTag body_door_sensor[SDV_DOOR_COUNT];
static WbDeviceTag body_window_motor[SDV_DOOR_COUNT];
static WbDeviceTag body_window_sensor[SDV_DOOR_COUNT];
static WbDeviceTag rear_dumper_motor;
static WbDeviceTag rear_dumper_sensor;

static const double DOOR_OPEN_RAD = 1.05;
static const double WINDOW_TRAVEL_M = 0.30;
static const double REAR_DUMPER_OPEN_RAD = 1.35;

static double clamp(double value, double low, double high);

// SDV bus state
static WbNodeRef robot_node = NULL;
static uint32_t frame_seq = 0;
static uint32_t feedback_seq = 0;

/* ------------------------------------------------------------------------- */
/* ECU bus helpers                                                            */
/* ------------------------------------------------------------------------- */

static size_t send_message(int domain, int kind, double sim_time, const void *payload,
                           size_t payload_len) {
  ecu_bus_send_segments(domain, (uint16_t)kind, frame_seq, sim_time, payload, payload_len,
                        NULL, 0);
  return payload_len;
}

static void send_dynamics(double sim_time) {
  SdvDynamics d;
  const double *position = wb_supervisor_node_get_position(robot_node);
  const double *orientation = wb_supervisor_node_get_orientation(robot_node);
  const double *velocity = wb_supervisor_node_get_velocity(robot_node);

  d.position[X] = position[X];
  d.position[Y] = position[Y];
  d.position[Z] = position[Z];

  // orientation matrix is row-major: R[r][c] = orientation[r * 3 + c]
  double r00 = orientation[0];
  double r10 = orientation[3];
  double r20 = orientation[6];
  double r21 = orientation[7];
  double r22 = orientation[8];
  double sin_pitch = -r20;
  if (sin_pitch > 1.0)
    sin_pitch = 1.0;
  else if (sin_pitch < -1.0)
    sin_pitch = -1.0;

  d.orientation[0] = atan2(r21, r22);  // roll
  d.orientation[1] = asin(sin_pitch);  // pitch
  d.orientation[2] = atan2(r10, r00);  // yaw

  for (int i = 0; i < 3; ++i) {
    d.velocity[i] = velocity[i];
    d.angular_velocity[i] = velocity[3 + i];
  }

  d.speed_kmh = wbu_driver_get_current_speed();
  send_message(SDV_DOMAIN_DYNAMICS, SDV_KIND_STATE, sim_time, &d, sizeof(d));
}

static double estimate_engine_torque(double rpm, double throttle) {
  const double c0 = 34.11;
  const double c1 = 0.136;
  const double c2 = -0.00001461;
  const double min_rpm = 1000.0;
  const double max_rpm = 6500.0;

  if (!isfinite(rpm) || !isfinite(throttle) || rpm >= max_rpm)
    return 0.0;
  double r = rpm < min_rpm ? min_rpm : rpm;
  double torque = c0 + c1 * r + c2 * r * r;
  if (torque < 0.0)
    torque = 0.0;
  return torque * throttle;
}

static void send_powertrain(double sim_time) {
  SdvPowertrain p;
  int control_mode = wbu_driver_get_control_mode();

  p.rpm = (control_mode == TORQUE) ? wbu_driver_get_rpm() : NAN;
  p.gear = (control_mode == TORQUE) ? (int32_t)wbu_driver_get_gear() : -2;
  p.wheel_speed[WBU_CAR_WHEEL_FRONT_RIGHT] = wbu_car_get_wheel_speed(WBU_CAR_WHEEL_FRONT_RIGHT);
  p.wheel_speed[WBU_CAR_WHEEL_FRONT_LEFT] = wbu_car_get_wheel_speed(WBU_CAR_WHEEL_FRONT_LEFT);
  p.wheel_speed[WBU_CAR_WHEEL_REAR_RIGHT] = wbu_car_get_wheel_speed(WBU_CAR_WHEEL_REAR_RIGHT);
  p.wheel_speed[WBU_CAR_WHEEL_REAR_LEFT] = wbu_car_get_wheel_speed(WBU_CAR_WHEEL_REAR_LEFT);
  p.throttle = wbu_driver_get_throttle();
  p.brake = wbu_driver_get_brake_intensity();
  p.torque_nm = estimate_engine_torque(p.rpm, p.throttle);

  send_message(SDV_DOMAIN_POWERTRAIN, SDV_KIND_STATE, sim_time, &p, sizeof(p));
}

static void init_body_devices(void) {
  static const char *door_motor_names[SDV_DOOR_COUNT] = {
      "door_fl_motor", "door_fr_motor", "door_rl_motor", "door_rr_motor"};
  static const char *door_sensor_names[SDV_DOOR_COUNT] = {
      "door_fl_sensor", "door_fr_sensor", "door_rl_sensor", "door_rr_sensor"};
  static const char *window_motor_names[SDV_DOOR_COUNT] = {
      "window_fl_motor", "window_fr_motor", "window_rl_motor", "window_rr_motor"};
  static const char *window_sensor_names[SDV_DOOR_COUNT] = {
      "window_fl_sensor", "window_fr_sensor", "window_rl_sensor", "window_rr_sensor"};

  int doors = 0;
  int windows = 0;
  for (int i = 0; i < SDV_DOOR_COUNT; ++i) {
    body_door_motor[i] = wb_robot_get_device(door_motor_names[i]);
    body_door_sensor[i] = wb_robot_get_device(door_sensor_names[i]);
    body_window_motor[i] = wb_robot_get_device(window_motor_names[i]);
    body_window_sensor[i] = wb_robot_get_device(window_sensor_names[i]);
    if (body_door_motor[i]) {
      wb_motor_set_velocity(body_door_motor[i], 2.0);
      ++doors;
    }
    if (body_door_sensor[i])
      wb_position_sensor_enable(body_door_sensor[i], TIME_STEP);
    if (body_window_motor[i]) {
      wb_motor_set_velocity(body_window_motor[i], 0.4);
      ++windows;
    }
    if (body_window_sensor[i])
      wb_position_sensor_enable(body_window_sensor[i], TIME_STEP);
  }

  rear_dumper_motor = wb_robot_get_device("rear_dumper_motor");
  rear_dumper_sensor = wb_robot_get_device("rear_dumper_sensor");
  if (rear_dumper_motor)
    wb_motor_set_velocity(rear_dumper_motor, 1.5);
  if (rear_dumper_sensor)
    wb_position_sensor_enable(rear_dumper_sensor, TIME_STEP);

  printf("[controller] body devices: %d doors, %d windows, rear dumper=%d\n",
         doors, windows, rear_dumper_motor != 0);
}

static void send_body(double sim_time) {
  SdvBody b;
  b.indicator = (uint8_t)wbu_driver_get_indicator();
  b.hazard = (uint8_t)wbu_driver_get_hazard_flashers();
  b.dipped = (uint8_t)wbu_driver_get_dipped_beams();
  b.antifog = (uint8_t)wbu_driver_get_antifog_lights();
  b.wiper = (int32_t)wbu_driver_get_wiper_mode();

  double current_speed = wbu_driver_get_current_speed();
  if (!isfinite(current_speed))
    current_speed = 0.0;
  for (int i = 0; i < SDV_DOOR_COUNT; ++i) {
    double door_pos = body_door_sensor[i]
                          ? wb_position_sensor_get_value(body_door_sensor[i])
                          : 0.0;
    b.door_open[i] = (fabs(door_pos) > 0.5 * DOOR_OPEN_RAD) ? 1 : 0;

    double win_pos = body_window_sensor[i]
                         ? wb_position_sensor_get_value(body_window_sensor[i])
                         : 0.0;
    b.window_position[i] =
        (uint8_t)lround(clamp(-win_pos / WINDOW_TRAVEL_M * 100.0, 0.0, 100.0));
    b.door_locked[i] = (current_speed > 5.0) ? 1 : 0;
  }

  double dumper_pos =
      rear_dumper_sensor ? wb_position_sensor_get_value(rear_dumper_sensor) : 0.0;
  b.rear_dumper =
      (uint8_t)lround(clamp(dumper_pos / REAR_DUMPER_OPEN_RAD * 100.0, 0.0, 100.0));

  send_message(SDV_DOMAIN_BODY, SDV_KIND_STATE, sim_time, &b, sizeof(b));
}

static void apply_body_command(const SdvBodyCommand *cmd) {
  if (!cmd)
    return;
  wbu_driver_set_indicator((WbuDriverIndicatorState)cmd->indicator);
  wbu_driver_set_hazard_flashers(cmd->hazard != 0);
  wbu_driver_set_dipped_beams(cmd->dipped != 0);
  wbu_driver_set_antifog_lights(cmd->antifog != 0);
  wbu_driver_set_wiper_mode((WbuDriverWiperMode)cmd->wiper);

  for (int i = 0; i < SDV_DOOR_COUNT; ++i) {
    /* +Y is the left side: FL(0) and RL(2) open with a negative Z rotation. */
    double door_target = 0.0;
    if (cmd->door_open[i]) {
      bool left_side = (i == 0 || i == 2);
      door_target = left_side ? -DOOR_OPEN_RAD : DOOR_OPEN_RAD;
    }
    if (body_door_motor[i])
      wb_motor_set_position(body_door_motor[i], door_target);

    double win_target =
        -clamp((double)cmd->window_position[i], 0.0, 100.0) / 100.0 *
        WINDOW_TRAVEL_M;
    if (body_window_motor[i])
      wb_motor_set_position(body_window_motor[i], win_target);
  }

  if (rear_dumper_motor) {
    double target = clamp((double)cmd->rear_dumper, 0.0, 100.0) / 100.0 *
                    REAR_DUMPER_OPEN_RAD;
    wb_motor_set_position(rear_dumper_motor, target);
  }
}

static int recv_message(SdvCommand *cmd, SdvBodyCommand *body_cmd,
                        SdvManualCommand *manual_cmd) {
  static unsigned char incoming_raw[sizeof(SdvCommand)]; /* manual fits too (40B) */
  int n = ecu_bus_recv(incoming_raw, sizeof(incoming_raw));
  if (n <= 0)
    return 0;
  uint32_t magic;
  memcpy(&magic, incoming_raw, sizeof(magic));
  if (magic == SDV_BODY_CMD_MAGIC && n >= (int)sizeof(SdvBodyCommand)) {
    memcpy(body_cmd, incoming_raw, sizeof(SdvBodyCommand));
    apply_body_command(body_cmd);
    return 1;
  }
  if (magic == SDV_MANUAL_CMD_MAGIC && n >= (int)sizeof(SdvManualCommand)) {
    memcpy(manual_cmd, incoming_raw, sizeof(SdvManualCommand));
    /* Bascule dynamique AUTO/MANUAL sans relancer Webots. */
    drive_mode = (manual_cmd->mode == DRIVE_MODE_MANUAL) ? DRIVE_MODE_MANUAL
                                                         : DRIVE_MODE_AUTO;
    return 3;
  }
  if (magic == SDV_CMD_MAGIC && n == (int)sizeof(SdvCommand)) {
    memcpy(cmd, incoming_raw, sizeof(SdvCommand));
    return 2;
  }
  return 0;
}

static void send_sensor(int sensor, int kind, int width, int height, int channels,
                        int encoding, const void *data, size_t data_len, float fov,
                        double sim_time) {
  SdvSensorHeader sensor_header;

  sensor_header.sensor = (uint16_t)sensor;
  sensor_header.width = (uint16_t)width;
  sensor_header.height = (uint16_t)height;
  sensor_header.channels = (uint16_t)channels;
  sensor_header.encoding = (uint32_t)encoding;
  sensor_header.payload_len = (uint32_t)data_len;
  sensor_header.fov = fov;

  ecu_bus_send_segments(SDV_DOMAIN_ADAS, (uint16_t)kind, frame_seq, sim_time, &sensor_header,
                        sizeof(sensor_header), data, data_len);
}

static void send_adas(double sim_time, const unsigned char *camera_image,
                      const float *lidar_ranges) {
  if (has_camera && camera_image) {
    unsigned char *jpeg = NULL;
    unsigned long jpeg_size = 0;
    if (camera_jpeg_enabled &&
        ecu_bus_encode_jpeg(camera_image, camera_width, camera_height,
                            camera_jpeg_quality, &jpeg, &jpeg_size)) {
      send_sensor(SDV_KIND_CAMERA, SDV_KIND_CAMERA, camera_width, camera_height, 3,
                  SDV_ENC_JPEG, jpeg, (size_t)jpeg_size, (float)camera_fov, sim_time);
      free(jpeg);
    } else {
      send_sensor(SDV_KIND_CAMERA, SDV_KIND_CAMERA, camera_width, camera_height, 4,
                  SDV_ENC_BGRA8, camera_image,
                  (size_t)camera_width * camera_height * 4, (float)camera_fov, sim_time);
    }
  }
  if (enable_collision_avoidance && lidar_ranges) {
    send_sensor(SDV_KIND_LIDAR, SDV_KIND_LIDAR, sick_width, 1, 1, SDV_ENC_FLOAT32,
                lidar_ranges, (size_t)sick_width * sizeof(float), (float)sick_fov, sim_time);
  }
}

static void sensor_pose_relative(WbDeviceTag tag, const double *car_position,
                                 const double *car_orientation, double out_position[3],
                                 double out_orientation[9]) {
  WbNodeRef node = wb_supervisor_node_get_from_device(tag);
  if (!node) {
    for (int i = 0; i < 3; ++i)
      out_position[i] = 0.0;
    for (int i = 0; i < 9; ++i)
      out_orientation[i] = (i % 4 == 0) ? 1.0 : 0.0;
    return;
  }

  const double *p = wb_supervisor_node_get_position(node);
  const double *r = wb_supervisor_node_get_orientation(node);
  double delta[3] = {p[0] - car_position[0], p[1] - car_position[1], p[2] - car_position[2]};

  for (int i = 0; i < 3; ++i)
    out_position[i] = car_orientation[i] * delta[0] + car_orientation[3 + i] * delta[1] +
                      car_orientation[6 + i] * delta[2];

  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      double value = 0.0;
      for (int k = 0; k < 3; ++k)
        value += car_orientation[k * 3 + i] * r[k * 3 + j];
      out_orientation[i * 3 + j] = value;
    }
  }
}

static void send_calibration(double sim_time) {
  SdvCalibration c;
  double position[3];
  double orientation[9];
  memset(&c, 0, sizeof(c));

  const double *car_position = wb_supervisor_node_get_position(robot_node);
  const double *car_orientation = wb_supervisor_node_get_orientation(robot_node);

  if (has_camera) {
    sensor_pose_relative(camera, car_position, car_orientation, position, orientation);
    memcpy(c.camera_position, position, sizeof(position));
    memcpy(c.camera_orientation, orientation, sizeof(orientation));
    c.camera_fov = camera_fov;
    c.camera_width = (uint32_t)camera_width;
    c.camera_height = (uint32_t)camera_height;
  }
  if (enable_collision_avoidance) {
    sensor_pose_relative(sick, car_position, car_orientation, position, orientation);
    memcpy(c.lidar_position, position, sizeof(position));
    memcpy(c.lidar_orientation, orientation, sizeof(orientation));
    c.lidar_fov = sick_fov;
    c.lidar_width = (uint32_t)sick_width;
  }
  send_message(SDV_DOMAIN_ADAS, SDV_KIND_CALIBRATION, sim_time, &c, sizeof(c));
}

static void send_feedback(double sim_time) {
  SdvFeedback fb;
  double speed = wbu_driver_get_current_speed();
  double rpm = NAN;
  if (wbu_driver_get_control_mode() == TORQUE)
    rpm = wbu_driver_get_rpm();
  double steering = wbu_driver_get_steering_angle();

  fb.magic = SDV_FB_MAGIC;
  fb.seq = feedback_seq++;
  fb.sim_time = sim_time;
  fb.speed_kmh = isfinite(speed) ? speed : 0.0;
  fb.rpm = isfinite(rpm) ? rpm : NAN;
  fb.gear = wbu_driver_get_gear();
  fb.steering_angle = isfinite(steering) ? steering : 0.0;

  ecu_bus_send_port(SDV_FEEDBACK_PORT, &fb, sizeof(fb));
}

static void send_all_ecus(const unsigned char *camera_image, const float *lidar_ranges) {
  double sim_time = wb_robot_get_time();
  send_dynamics(sim_time);
  send_powertrain(sim_time);
  send_body(sim_time);
  send_adas(sim_time, camera_image, lidar_ranges);
  if ((frame_seq % 20) == 0)
    send_calibration(sim_time);
  send_feedback(sim_time);
  /* frame_seq is advanced by the caller before sending; keep it stable here. */
}

/* ------------------------------------------------------------------------- */

static double clamp(double value, double low, double high) {
  if (!isfinite(value))
    return low;
  if (value < low)
    return low;
  if (value > high)
    return high;
  return value;
}

/* TORQUE mode: the edge controller must drive throttle/brake itself. */
static void select_torque_gear(double speed_kmh) {
  static const double shift_speeds[] = {25.0, 45.0, 70.0, 100.0, 130.0};
  int gear_number = wbu_driver_get_gear_number();
  int gear = 1;
  for (size_t i = 0; i < sizeof(shift_speeds) / sizeof(shift_speeds[0]); ++i) {
    if (speed_kmh > shift_speeds[i])
      ++gear;
  }
  if (gear_number > 0 && gear > gear_number)
    gear = gear_number;
  wbu_driver_set_gear(gear);
}

static void apply_torque_throttle(double target_speed_kmh) {
  static double speed_integral = 0.0;

  double target_speed = clamp(target_speed_kmh, 0.0, 250.0);
  double speed = wbu_driver_get_current_speed();
  select_torque_gear(speed);
  double error = target_speed - speed;

  /* Speed PI converted to throttle range 0..1. */
  static const double dt = 0.05;
  static const double kp = 0.05;
  static const double ki = 0.10;
  speed_integral = clamp(speed_integral + error * dt, -2.0, 2.0);
  double throttle = clamp(kp * error + ki * speed_integral, 0.0, 1.0);

  if (throttle > 0.0) {
    wbu_driver_set_throttle(throttle);
    wbu_driver_set_brake_intensity(0.0);
  } else {
    wbu_driver_set_throttle(0.0);
    wbu_driver_set_brake_intensity(0.4);
  }
}

static void apply_torque_brake(double brake_intensity) {
  wbu_driver_set_throttle(0.0);
  wbu_driver_set_brake_intensity(clamp(brake_intensity, 0.0, 1.0));
}


int main(int argc, char **argv) {
  wbu_driver_init();
  ecu_bus_init();
  ecu_bus_init_rx(SDV_COMMAND_PORT);

  const char *jpeg_quality = getenv("SDV_CAMERA_JPEG_QUALITY");
  if (jpeg_quality) {
    int value = atoi(jpeg_quality);
    if (value == 0)
      camera_jpeg_enabled = false;
    else if (value >= 1 && value <= 100)
      camera_jpeg_quality = value;
  }
  if (camera_jpeg_enabled)
    printf("[controller] camera JPEG quality=%d\n", camera_jpeg_quality);
  else
    printf("[controller] camera JPEG disabled (BGRA raw)\n");

  const char *drive_mode_env = getenv("DRIVE_MODE");
  if (drive_mode_env) {
    int value = atoi(drive_mode_env);
    if (value == DRIVE_MODE_AUTO || value == DRIVE_MODE_MANUAL)
      drive_mode = value;
    else
      fprintf(stderr, "[controller] DRIVE_MODE invalide '%s' (0=AUTO, 1=MANUAL), AUTO par defaut\n",
              drive_mode_env);
  }
  printf("[controller] DRIVE_MODE=%d (%s)\n", drive_mode,
         drive_mode == DRIVE_MODE_MANUAL ? "MANUAL" : "AUTO");

  robot_node = wb_supervisor_node_get_self();

  // Detect and enable the sensors.
  for (int i = 0; i < wb_robot_get_number_of_devices(); ++i) {
    WbDeviceTag device = wb_robot_get_device_by_index(i);
    const char *name = wb_device_get_name(device);
    if (strcmp(name, "Sick LMS 291") == 0)
      enable_collision_avoidance = true;
    else if (strcmp(name, "camera") == 0)
      has_camera = true;
  }

  if (has_camera) {
    camera = wb_robot_get_device("camera");
    wb_camera_enable(camera, TIME_STEP);
    camera_width = wb_camera_get_width(camera);
    camera_height = wb_camera_get_height(camera);
    camera_fov = wb_camera_get_fov(camera);
  }
  if (enable_collision_avoidance) {
    sick = wb_robot_get_device("Sick LMS 291");
    wb_lidar_enable(sick, TIME_STEP);
    sick_width = wb_lidar_get_horizontal_resolution(sick);
    sick_fov = wb_lidar_get_fov(sick);
  }
  init_body_devices();
  // TORQUE mode: driver gear/throttle are explicit, no cruise control.
  wbu_driver_set_gear(1);
  wbu_driver_set_throttle(0.0);
  wbu_driver_set_brake_intensity(1.0);
  printf("[controller] edge I/O only: TORQUE mode, DRIVE_MODE=%d, waiting for ECU1 commands on port %d\n",
         drive_mode, SDV_COMMAND_PORT);
  // Feux et essuie-glaces comme autonomous_vehicle.c (L6).
  wbu_driver_set_hazard_flashers(true);
  wbu_driver_set_dipped_beams(true);
  wbu_driver_set_antifog_lights(true);
  wbu_driver_set_wiper_mode(SLOW);

  int lockstep = 1;
  const char *ls_env = getenv("SDV_LOCKSTEP");
  if (ls_env && strcmp(ls_env, "0") == 0)
    lockstep = 0;
  int lockstep_timeout_ms = 200;
  const char *lt_env = getenv("SDV_LOCKSTEP_TIMEOUT_MS");
  if (lt_env)
    lockstep_timeout_ms = atoi(lt_env);

  /* Trace CSV optionnel. */
  FILE *trace_file = NULL;
  const char *trace_env = getenv("SDV_TRACE");
  if (trace_env && trace_env[0])
    trace_file = fopen(trace_env, "w");
  if (trace_file)
    fprintf(trace_file, "sim_time,steering_applied,cruising_speed,brake,enabled,rtt_ms\n");

  double applied_steering = 0.0;
  double cruising_speed = 50.0;
  uint32_t last_applied_frame = 0;
  int have_command = 0;
  SdvCommand command;
  memset(&command, 0, sizeof(command));
  int have_manual = 0;
  SdvManualCommand manual_command;
  memset(&manual_command, 0, sizeof(manual_command));
  double manual_brake = 1.0;
  struct timespec last_manual_ts;
  clock_gettime(CLOCK_MONOTONIC, &last_manual_ts);
  uint32_t last_seq = 0;
  struct timespec last_rx_ts;
  clock_gettime(CLOCK_MONOTONIC, &last_rx_ts);

  int i = 0;
  while (wbu_driver_step() != -1) {
    double now_sim = wb_robot_get_time();
    struct timespec now_ts;
    clock_gettime(CLOCK_MONOTONIC, &now_ts);

    /* Vider les commandes disponibles (non bloquant). */
    SdvCommand incoming;
    SdvBodyCommand incoming_body;
    SdvManualCommand incoming_manual;
    int kind;
    while ((kind = recv_message(&incoming, &incoming_body, &incoming_manual)) > 0) {
      if (kind == 3) {
        manual_command = incoming_manual;
        last_manual_ts = now_ts;
        have_manual = 1;
        continue;
      }
      if (kind != 2)
        continue;
      if (!have_command || incoming.seq >= last_seq) {
        /* Ignorer les commandes plus anciennes que la frame deja appliquee. */
        if (incoming.frame_seq == 0 || incoming.frame_seq >= last_applied_frame) {
          command = incoming;
          last_seq = incoming.seq;
          last_rx_ts = now_ts;
          have_command = 1;
        }
      }
    }

    int do_period = (i % (int)(TIME_STEP / wb_robot_get_basic_time_step()) == 0);

    if (do_period) {
      const unsigned char *camera_image = NULL;
      const float *sick_data = NULL;
      if (has_camera)
        camera_image = wb_camera_get_image(camera);
      if (enable_collision_avoidance)
        sick_data = wb_lidar_get_range_image(sick);

      /* Envoi de la frame N. */
      frame_seq++;
      uint32_t this_frame = frame_seq;
      send_all_ecus(camera_image, sick_data);

      int applied = 0;
      double rtt_ms = -1.0;

      if (drive_mode == DRIVE_MODE_MANUAL) {
        /* Mode manuel : watchdog temps reel, pas de lockstep ni de PI vitesse. */
        int timeout = 1;
        if (have_manual) {
          double age_ms = (now_ts.tv_sec - last_manual_ts.tv_sec) * 1000.0 +
                          (now_ts.tv_nsec - last_manual_ts.tv_nsec) / 1e6;
          if (age_ms <= COMMAND_TIMEOUT * 1000.0)
            timeout = 0;
        }
        if (timeout) {
          apply_torque_brake(1.0);
          manual_brake = 1.0;
          cruising_speed = 0.0;
          static double last_ms_log = -1e9;
          if (now_sim - last_ms_log >= 1.0) {
            last_ms_log = now_sim;
            fprintf(stderr, "[controller] MANUAL timeout/absence de commande frame %u: frein\n",
                    this_frame);
          }
        } else {
          double steer = manual_command.steering_angle;
          if (!isfinite(steer))
            steer = applied_steering;
          steer = clamp(steer, -0.5, 0.5);
          wbu_driver_set_steering_angle(steer);
          applied_steering = steer;

          int gear = manual_command.gear;
          int gear_max = wbu_driver_get_gear_number();
          if (gear < -1)
            gear = -1;
          if (gear > gear_max)
            gear = gear_max;
          wbu_driver_set_gear(gear);

          double throttle = manual_command.throttle;
          double brake = manual_command.brake;
          if (!isfinite(throttle))
            throttle = 0.0;
          if (!isfinite(brake))
            brake = 1.0;
          throttle = clamp(throttle, 0.0, 1.0);
          brake = clamp(brake, 0.0, 1.0);
          manual_brake = brake;
          /* Le frein est prioritaire sur le throttle. */
          if (brake > 0.0) {
            wbu_driver_set_throttle(0.0);
            wbu_driver_set_brake_intensity(brake);
          } else {
            wbu_driver_set_throttle(throttle);
            wbu_driver_set_brake_intensity(0.0);
          }
          applied = 1;
        }
        static double last_ms_report = -1e9;
        if (now_sim - last_ms_report >= 1.0) {
          last_ms_report = now_sim;
          double show_throttle = isfinite(manual_command.throttle)
                                     ? clamp(manual_command.throttle, 0.0, 1.0)
                                     : 0.0;
          fprintf(stderr,
                  "[controller] MANUAL steer=%+.3f gear=%d throttle=%.2f brake=%.2f%s\n",
                  applied_steering, manual_command.gear, show_throttle, manual_brake,
                  timeout ? " (FAILSAFE)" : "");
        }
      } else if (lockstep) {
        /* Attendre une commande avec frame_seq == this_frame. */
        int waited = 0;
        while (waited < lockstep_timeout_ms) {
          if (have_command && command.frame_seq == this_frame) {
            applied = 1;
            break;
          }
          /* Vider encore les commandes. */
          SdvCommand inc;
          SdvBodyCommand inc_body;
          SdvManualCommand inc_manual;
          int m;
          while ((m = recv_message(&inc, &inc_body, &inc_manual)) > 0) {
            if (m == 3) {
              manual_command = inc_manual;
              last_manual_ts = now_ts;
              have_manual = 1;
              continue;
            }
            if (m != 2)
              continue;
            if (inc.frame_seq == this_frame) {
              command = inc;
              last_seq = inc.seq;
              last_rx_ts = now_ts;
              have_command = 1;
              applied = 1;
              break;
            }
            if (inc.frame_seq > last_applied_frame) {
              command = inc;
              last_seq = inc.seq;
              last_rx_ts = now_ts;
              have_command = 1;
            }
          }
          if (applied)
            break;
          ecu_bus_wait(5);
          waited += 5;
        }

        if (applied) {
          /* RTT reel. */
          struct timespec t;
          clock_gettime(CLOCK_MONOTONIC, &t);
          rtt_ms = (t.tv_sec - last_rx_ts.tv_sec) * 1000.0 +
                   (t.tv_nsec - last_rx_ts.tv_nsec) / 1e6;
          if (rtt_ms < 0) rtt_ms = 0;
          last_applied_frame = this_frame;

          /* apply_command direct, sans slew. */
          double steer = command.steering_angle;
          if (!isfinite(steer))
            steer = 0.0;
          steer = clamp(steer, -0.5, 0.5);
          wbu_driver_set_steering_angle(steer);
          applied_steering = steer;

          if (command.enabled) {
            double ts = clamp(command.target_speed_kmh, 0.0, 250.0);
            apply_torque_throttle(ts);
            cruising_speed = ts;
          } else {
            apply_torque_brake(0.4);
          }
        } else {
          /* Fail-safe pour cette periode. */
          apply_torque_brake(1.0);
          cruising_speed = 0.0;
          static double last_fs_log = -1e9;
          if (now_sim - last_fs_log >= 1.0) {
            last_fs_log = now_sim;
            fprintf(stderr, "[controller] lockstep timeout frame %u\n", this_frame);
          }
        }
      } else {
        /* Mode asynchrone (SDV_LOCKSTEP=0) : watchdog en temps reel. */
        int timeout = 0;
        if (!have_command)
          timeout = 1;
        else {
          double age_ms = (now_ts.tv_sec - last_rx_ts.tv_sec) * 1000.0 +
                          (now_ts.tv_nsec - last_rx_ts.tv_nsec) / 1e6;
          if (age_ms > COMMAND_TIMEOUT * 1000.0)
            timeout = 1;
        }
        if (timeout) {
          apply_torque_brake(1.0);
          cruising_speed = 0.0;
        } else {
          double steer = command.steering_angle;
          if (!isfinite(steer))
            steer = applied_steering;
          steer = clamp(steer, -0.5, 0.5);
          wbu_driver_set_steering_angle(steer);
          applied_steering = steer;
          if (command.enabled) {
            double ts = clamp(command.target_speed_kmh, 0.0, 250.0);
            apply_torque_throttle(ts);
            cruising_speed = ts;
          } else {
            apply_torque_brake(0.4);
          }
        }
      }

      /* Trace. */
      if (trace_file) {
        int en;
        double brake_col;
        if (drive_mode == DRIVE_MODE_MANUAL) {
          en = have_manual ? 1 : 0;
          brake_col = manual_brake;
        } else {
          en = have_command ? (command.enabled ? 1 : 0) : 0;
          brake_col = (applied ? (command.enabled ? 0.0 : 0.4) : 1.0);
        }
        fprintf(trace_file, "%.3f,%.6f,%.2f,%.2f,%d,%.3f\n",
                now_sim, applied_steering, cruising_speed, brake_col, en, rtt_ms);
        fflush(trace_file);
      }

      /* Log RTT p50/p95/max a 1 Hz. */
      static double rtt_samples[1024];
      static int rtt_n = 0;
      if (rtt_ms >= 0) {
        if (rtt_n < 1024) rtt_samples[rtt_n++] = rtt_ms;
      }
      static double last_rtt_log = -1e9;
      if (now_sim - last_rtt_log >= 1.0) {
        last_rtt_log = now_sim;
        if (rtt_n > 0) {
          /* sort copy */
          double tmp[1024];
          memcpy(tmp, rtt_samples, rtt_n*sizeof(double));
          /* insertion sort */
          for (int a=1;a<rtt_n;a++){ double key=tmp[a]; int b=a-1; while(b>=0 && tmp[b]>key){tmp[b+1]=tmp[b];b--;} tmp[b+1]=key; }
          double p50 = tmp[(int)(0.50*(rtt_n-1))];
          double p95 = tmp[(int)(0.95*(rtt_n-1))];
          double mx = tmp[rtt_n-1];
          fprintf(stderr, "[controller] rtt_ms p50=%.1f p95=%.1f max=%.1f n=%d frame=%u\n", p50, p95, mx, rtt_n, this_frame);
          rtt_n = 0;
        }
      }
    }

    ++i;
  }

  if (trace_file)
    fclose(trace_file);

  wbu_driver_cleanup();
  return 0;
}
