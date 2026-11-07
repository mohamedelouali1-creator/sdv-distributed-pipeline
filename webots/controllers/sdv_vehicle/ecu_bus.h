/*
 * SDV ECU data bus
 *
 * The single Webots vehicle controller pushes one message stream per ECU to
 * a local UDP port (127.0.0.1:6001..6005). The ECU processes are plain
 * programs (not Webots controllers) and bind the matching port.
 *
 * Layout of every UDP datagram:
 *
 *   SdvHeader | payload
 *
 * where payload is one of the domain structures below (Dynamics / Powertrain /
 * Body) or a SdvSensorHeader followed by raw sensor data (ADAS).
 */

#ifndef SDV_ECU_BUS_H
#define SDV_ECU_BUS_H

#include <stddef.h>
#include <stdint.h>

#define SDV_MAGIC 0x53445631u /* ASCII "SDV1" */

/* Control plane: ECU1 -> Webots controller command, controller -> ECU1 feedback */
#define SDV_COMMAND_PORT 6010
#define SDV_FEEDBACK_PORT 6011
#define SDV_CMD_MAGIC 0x53445643u /* ASCII "SDVC" */
#define SDV_FB_MAGIC 0x53445646u  /* ASCII "SDVF" */
#define SDV_BODY_CMD_MAGIC 0x53445642u /* ASCII "SDVB" */
#define SDV_MANUAL_CMD_MAGIC 0x5344564Du /* ASCII "SDVM" */

/* Domain / port mapping: domain i -> 127.0.0.1:(6001 + i) */
enum {
  SDV_DOMAIN_DYNAMICS = 0,    /* ECU 1 -> port 6001 */
  SDV_DOMAIN_POWERTRAIN = 1,  /* ECU 2 -> port 6002 */
  SDV_DOMAIN_ADAS = 2,        /* ECU 3 -> port 6003 */
  SDV_DOMAIN_BODY = 3,        /* ECU 4 -> port 6004 */
  SDV_DOMAIN_CAMERA3P = 4,    /* 3rd-person view -> port 6005 */
  SDV_DOMAIN_HCP = 5,         /* unused/obsolete: port 6006 */
  SDV_DOMAIN_DECISION = 6,    /* unused/obsolete: port 6007 */
  SDV_DOMAIN_COMMAND = 7,     /* unused/obsolete: port 6008 */
  SDV_DOMAIN_POWERTRAIN_LINK = 8, /* unused/obsolete: port 6009 */
  SDV_DOMAIN_COUNT = 9
};

/* Message kinds (header.kind) */
enum {
  SDV_KIND_STATE = 0,
  SDV_KIND_CAMERA = 1,
  SDV_KIND_LIDAR = 2,
  SDV_KIND_RADAR = 3,
  SDV_KIND_CALIBRATION = 4,
  SDV_KIND_CAMERA_CHASE = 5,
  SDV_KIND_PERCEPTION = 10,
  SDV_KIND_DECISION = 11,
  SDV_KIND_COMMAND = 12
};

/* Sensor encodings (SdvSensorHeader.encoding) */
enum {
  SDV_ENC_BGRA8 = 0,   /* camera: width*height*4 bytes */
  SDV_ENC_FLOAT32 = 1, /* lidar range image: float32 */
  SDV_ENC_RADAR = 2,   /* array of radar targets */
  SDV_ENC_JPEG = 3     /* camera: JPEG-compressed RGB stream */
};

/* Body door/window indices */
enum {
  SDV_DOOR_ROW1_DRIVER = 0,
  SDV_DOOR_ROW1_PASSENGER = 1,
  SDV_DOOR_ROW2_DRIVER = 2,
  SDV_DOOR_ROW2_PASSENGER = 3,
  SDV_DOOR_COUNT = 4
};

typedef struct __attribute__((packed)) {
  uint32_t magic;       /* SDV_MAGIC */
  uint16_t domain;      /* SDV_DOMAIN_* */
  uint16_t kind;        /* SDV_KIND_* */
  uint32_t seq;         /* frame counter (same for all fragments) */
  double sim_time;      /* Webots simulation time (s) */
  uint32_t payload_len; /* total logical payload length (bytes) */
  uint16_t frag_index;  /* fragment index: 0 .. frag_count-1 */
  uint16_t frag_count;  /* number of fragments (1 = not fragmented) */
  uint32_t frag_offset; /* byte offset of this fragment in the payload */
} SdvHeader;

/* ECU 1 - Dynamics */
typedef struct __attribute__((packed)) {
  double position[3];            /* x, y, z (world, meters) */
  double orientation[3];         /* roll, pitch, yaw (radians) */
  double velocity[3];            /* vx, vy, vz (m/s, world frame) */
  double angular_velocity[3];    /* wx, wy, wz (rad/s, world frame) */
  double speed_kmh;              /* vehicle speed (km/h) */
} SdvDynamics;

/* ECU 2 - Powertrain */
typedef struct __attribute__((packed)) {
  double rpm;            /* engine rpm (TORQUE mode) */
  int32_t gear;          /* -1 reverse, 0 neutral, 1.. forward */
  double wheel_speed[4]; /* rad/s: FR, FL, RR, RL */
  double throttle;       /* 0..1 */
  double brake;          /* brake intensity 0..1 */
  double torque_nm;      /* estimated crankshaft torque (Nm) */
} SdvPowertrain;

/* ECU 3 - ADAS raw sensor payload header */
typedef struct __attribute__((packed)) {
  uint16_t sensor;      /* SDV_KIND_CAMERA / LIDAR / RADAR */
  uint16_t width;
  uint16_t height;
  uint16_t channels;
  uint32_t encoding;    /* SDV_ENC_* */
  uint32_t payload_len; /* raw bytes after this header */
  float fov;            /* horizontal field of view (rad), 0 if N/A */
} SdvSensorHeader;

/* ECU 3 - radar target (same memory layout as WbRadarTarget) */
typedef struct __attribute__((packed)) {
  double distance;       /* radial distance (m) */
  double received_power; /* dBm */
  double speed;          /* relative radial speed (m/s) */
  double azimuth;        /* horizontal angle (rad) */
} SdvRadarTarget;

/* ECU 3 - sensor extrinsics/intrinsics (poses relative to the car frame) */
typedef struct __attribute__((packed)) {
  double camera_position[3];
  double camera_orientation[9]; /* row-major rotation matrix */
  double camera_fov;
  uint32_t camera_width;
  uint32_t camera_height;
  double lidar_position[3];
  double lidar_orientation[9];
  double lidar_fov;
  uint32_t lidar_width;
  double radar_position[3];
  double radar_orientation[9];
  double radar_fov;
} SdvCalibration;

/* ECU 4 - Body */
typedef struct __attribute__((packed)) {
  uint8_t indicator; /* 0 off, 1 right, 2 left */
  uint8_t hazard;    /* 0/1 */
  uint8_t dipped;    /* 0/1 */
  uint8_t antifog;   /* 0/1 */
  int32_t wiper;     /* 0 down, 1 slow, 2 normal, 3 fast */
  uint8_t door_open[SDV_DOOR_COUNT];
  uint8_t window_position[SDV_DOOR_COUNT]; /* percent 0..100 */
  uint8_t door_locked[SDV_DOOR_COUNT];
  uint8_t rear_dumper; /* percent 0..100 (0 closed, 100 fully open) */
} SdvBody;

/* Client apps -> ECU4 -> controller: body command (lights / wipers / doors / windows). */
typedef struct __attribute__((packed)) {
  uint32_t magic;  /* SDV_BODY_CMD_MAGIC */
  uint32_t seq;    /* monotonically increasing */
  uint8_t indicator; /* 0 off, 1 right, 2 left */
  uint8_t hazard;    /* 0/1 */
  uint8_t dipped;    /* 0/1 */
  uint8_t antifog;   /* 0/1 */
  int32_t wiper;     /* 0 down, 1 slow, 2 normal, 3 fast */
  uint8_t door_open[SDV_DOOR_COUNT];      /* 0/1, index: FL, FR, RL, RR */
  uint8_t window_position[SDV_DOOR_COUNT]; /* percent 0..100 (0 closed) */
  uint8_t rear_dumper; /* percent 0..100 (0 closed) */
} SdvBodyCommand;

/* Manual drive command (Drive app -> HCP -> ECU1 -> controller, DRIVE_MODE=1). */
typedef struct __attribute__((packed)) {
  uint32_t magic;          /* SDV_MANUAL_CMD_MAGIC */
  uint32_t seq;            /* monotonically increasing */
  double steering_angle;   /* wheel angle, rad */
  double throttle;         /* 0..1 */
  double brake;            /* 0..1 */
  int32_t gear;            /* -1 reverse, 0 neutral, 1.. forward */
  int32_t mode;            /* 0=AUTO (pipeline actuel), 1=MANUAL */
} SdvManualCommand;

/* ECU 1 -> controller: actuation command computed by ECU Dynamics. */
typedef struct __attribute__((packed)) {
  uint32_t magic;          /* SDV_CMD_MAGIC */
  uint32_t seq;            /* monotonically increasing */
  double steering_angle;   /* wheel angle, rad */
  double target_speed_kmh; /* cruising speed, km/h (renamed from throttle) */
  double brake;            /* 0..1 (unused now, controller derives from enabled) */
  int32_t enabled;         /* 0/1: HCP decision enabled (replaces gear) */
  uint32_t frame_seq;      /* frame id from perception (lockstep) */
} SdvCommand;

/* Controller -> ECU 1: fast control feedback (separate from the ECU streams). */
typedef struct __attribute__((packed)) {
  uint32_t magic;          /* SDV_FB_MAGIC */
  uint32_t seq;            /* feedback counter */
  double sim_time;         /* s */
  double speed_kmh;        /* vehicle speed */
  double rpm;              /* engine rpm */
  int32_t gear;            /* current gear */
  double steering_angle;   /* applied steering angle, rad */
} SdvFeedback;

/* Encode BGRA8 pixels as a JPEG buffer allocated with malloc().
 * The caller owns *out and must free() it. Returns 1 on success. */
int ecu_bus_encode_jpeg(const unsigned char *bgra, int width, int height, int quality,
                        unsigned char **out, unsigned long *out_size);

void ecu_bus_init(void);
void ecu_bus_send(int domain, const void *buffer, size_t length);
void ecu_bus_send_port(int port, const void *buffer, size_t length);
void ecu_bus_init_rx(int port);
int ecu_bus_recv(void *buffer, size_t length);
int ecu_bus_wait(int timeout_ms);

/*
 * Send one logical message split over as many UDP datagrams as needed.
 * The payload is the concatenation of seg0 and seg1 (seg1 may be NULL/0),
 * which avoids copying large sensor buffers.
 */
void ecu_bus_send_segments(int domain, uint16_t kind, uint32_t seq, double sim_time,
                           const void *seg0, size_t len0, const void *seg1, size_t len1);

#endif /* SDV_ECU_BUS_H */
