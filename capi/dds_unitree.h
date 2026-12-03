#ifndef DDS_UNITREE_H
#define DDS_UNITREE_H

#include <dds/dds.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Flat C structs matching the CDR wire layout of the Unitree SDK2 RPC types.
 * These are compatible with unitree_api::msg::dds_::Request_ and Response_.
 *
 * Request_ layout (CDR order):
 *   RequestHeader_.RequestIdentity_.id      (int64)
 *   RequestHeader_.RequestIdentity_.api_id  (int64)
 *   RequestHeader_.RequestLease_.id         (int64)
 *   RequestHeader_.RequestPolicy_.priority  (int32)
 *   RequestHeader_.RequestPolicy_.noreply   (bool)
 *   parameter                               (string)
 *   binary                                  (sequence<uint8>)
 *
 * Response_ layout (CDR order):
 *   ResponseHeader_.RequestIdentity_.id     (int64)
 *   ResponseHeader_.RequestIdentity_.api_id (int64)
 *   ResponseHeader_.ResponseStatus_.code    (int32)
 *   data                                    (string)
 *   binary                                  (sequence<uint8>)
 */

typedef struct {
    uint32_t _maximum;
    uint32_t _length;
    uint8_t *_buffer;
} unitree_seq_uint8_t;

typedef struct {
    int64_t  identity_id;
    int64_t  identity_api_id;
    int64_t  lease_id;
    int32_t  policy_priority;
    uint8_t  policy_noreply;
    char    *parameter;
    unitree_seq_uint8_t binary;
} unitree_request_t;

typedef struct {
    int64_t  identity_id;
    int64_t  identity_api_id;
    int32_t  status_code;
    char    *data;
    unitree_seq_uint8_t binary;
} unitree_response_t;

/*
 * Unitree G1 (HG) low-level control / state types. These match the CDR
 * encoding of unitree_hg::msg::dds_::LowCmd_ and LowState_.
 *
 * The G1 arm_sdk topic ("rt/arm_sdk") accepts a LowCmd_ message and the
 * robot blends the commanded arm motors (indices 15..28) into its sport
 * controller. Motor index 29 carries a "weight" (q field) that controls
 * how strongly arm_sdk overrides locomotion-driven arm motion: 0 = sport
 * mode owns the arms, 1 = arm_sdk fully owns them.
 */
#define UNITREE_HG_NUM_MOTOR 35

typedef struct {
    uint8_t  mode;
    float    q;
    float    dq;
    float    tau;
    float    kp;
    float    kd;
    uint32_t reserve;
} unitree_hg_motor_cmd_t;

typedef struct {
    uint8_t  mode;
    float    q;
    float    dq;
    float    ddq;
    float    tau_est;
    int16_t  temperature[2];
    float    vol;
    uint32_t sensor[2];
    uint32_t motorstate;
    uint32_t reserve[4];
} unitree_hg_motor_state_t;

typedef struct {
    float    quaternion[4];
    float    gyroscope[3];
    float    accelerometer[3];
    float    rpy[3];
    int16_t  temperature;
} unitree_hg_imu_state_t;

typedef struct {
    uint8_t  mode_pr;
    uint8_t  mode_machine;
    unitree_hg_motor_cmd_t motor_cmd[UNITREE_HG_NUM_MOTOR];
    uint32_t reserve[4];
    uint32_t crc;
} unitree_hg_lowcmd_t;

/* LowState_ matches the official unitree_sdk2 IDL:
 * unitree/idl/hg/LowState_.hpp. Note: no BmsState_ field exists in this
 * type (some older community code added one, but the real wire format
 * goes directly from motor_state[35] → wireless_remote[40]). */
typedef struct {
    uint32_t version[2];
    uint8_t  mode_pr;
    uint8_t  mode_machine;
    uint32_t tick;
    unitree_hg_imu_state_t imu_state;
    unitree_hg_motor_state_t motor_state[UNITREE_HG_NUM_MOTOR];
    uint8_t  wireless_remote[40];
    uint32_t reserve[4];
    uint32_t crc;
} unitree_hg_lowstate_t;

extern const dds_topic_descriptor_t unitree_hg_lowcmd_desc;
extern const dds_topic_descriptor_t unitree_hg_lowstate_desc;

/* unitree_hg::msg::dds_::BmsState_ — battery management state. Published on
 * the G1 at "rt/lf/bmsstate" (the hg LowState has no battery field). Fields
 * and order match unitree_sdk2 include/unitree/idl/hg/BmsState_.hpp.
 *   soc  = state of charge, integer percent 0..100
 *   soh  = state of health, integer percent 0..100
 *   current  = pack current, signed (negative = discharging)
 *   bmsvoltage / cell_vol = pack / per-cell voltages (integer, see driver) */
typedef struct {
    uint8_t  version_high;
    uint8_t  version_low;
    uint8_t  fn;
    uint16_t cell_vol[40];
    uint32_t bmsvoltage[3];
    int32_t  current;
    uint8_t  soc;
    uint8_t  soh;
    int16_t  temperature[12];
    uint16_t cycle;
    uint16_t manufacturer_date;
    uint32_t bmsstate[5];
    uint32_t reserve[3];
} unitree_hg_bms_state_t;

extern const dds_topic_descriptor_t unitree_hg_bmsstate_desc;

/* ROS2 sensor_msgs::msg::dds_::PointCloud2_ - flattened to match CDR layout. */
typedef struct {
    char    *name;
    uint32_t offset;
    uint8_t  datatype;
    uint32_t count;
} unitree_point_field_t;

typedef struct {
    uint32_t _maximum;
    uint32_t _length;
    unitree_point_field_t *_buffer;
} unitree_seq_point_field_t;

typedef struct {
    /* Header.stamp */
    int32_t  stamp_sec;
    uint32_t stamp_nanosec;
    /* Header.frame_id */
    char    *frame_id;
    uint32_t height;
    uint32_t width;
    unitree_seq_point_field_t fields;
    uint8_t  is_bigendian;
    uint32_t point_step;
    uint32_t row_step;
    unitree_seq_uint8_t data;
    uint8_t  is_dense;
} unitree_pointcloud2_t;

/* std_msgs::msg::dds_::String_ - a single string field. Used for simple
   control topics such as the utlidar switch ("rt/utlidar/switch"). */
typedef struct {
    char *data;
} unitree_std_string_t;

/*
 * unitree_go::msg::dds_::SportModeState_ — used by the G1 odometer topics
 * rt/odommodestate (500Hz) and rt/lf/odommodestate (20Hz).
 * See: https://support.unitree.com/home/en/G1_developer/odometer_service_interface
 *
 * Nested IMUState_ here uses uint8 temperature (go2 IDL), unlike the HG
 * LowState IMU which uses int16.
 */
typedef struct {
    float   quaternion[4];    /* w, x, y, z */
    float   gyroscope[3];
    float   accelerometer[3];
    float   rpy[3];
    uint8_t temperature;
} unitree_go_imu_state_t;

typedef struct {
    float t_from_start;
    float x;
    float y;
    float yaw;
    float vx;
    float vy;
    float vyaw;
} unitree_go_path_point_t;

typedef struct {
    int32_t  stamp_sec;
    uint32_t stamp_nanosec;
    uint32_t error_code;
    unitree_go_imu_state_t imu_state;
    uint8_t  mode;
    float    progress;
    uint8_t  gait_type;
    float    foot_raise_height;
    float    position[3];
    float    body_height;
    float    velocity[3];
    float    yaw_speed;
    float    range_obstacle[4];
    int16_t  foot_force[4];
    float    foot_position_body[12];
    float    foot_speed_body[12];
    unitree_go_path_point_t path_point[10];
} unitree_go_sport_mode_state_t;

/* sensor_msgs::msg::dds_::Imu_, with the header and the vectors laid out
   flat in field order. The quaternion is x, y, z, w. */
typedef struct {
    int32_t  stamp_sec;
    uint32_t stamp_nanosec;
    char    *frame_id;
    double   orientation[4];
    double   orientation_covariance[9];
    double   angular_velocity[3];
    double   angular_velocity_covariance[9];
    double   linear_acceleration[3];
    double   linear_acceleration_covariance[9];
} unitree_sensor_imu_t;

extern const dds_topic_descriptor_t unitree_request_desc;
extern const dds_topic_descriptor_t unitree_response_desc;
extern const dds_topic_descriptor_t unitree_pointcloud2_desc;
extern const dds_topic_descriptor_t unitree_std_string_desc;
extern const dds_topic_descriptor_t unitree_go_sport_mode_state_desc;
extern const dds_topic_descriptor_t unitree_sensor_imu_desc;

/* Initialize the DDS participant. Returns 0 on success. */
int unitree_dds_init(int domain_id, const char *network_interface);

/* Create a writer+reader pair for an RPC service (e.g. "sport", "videohub").
   Returns 0 on success. writer_out/reader_out receive DDS entity handles. */
int unitree_dds_create_rpc(const char *service_name,
                           dds_entity_t *writer_out,
                           dds_entity_t *reader_out);

/* Publish a Request_ message on the given writer. Returns 0 on success. */
int unitree_dds_write_request(dds_entity_t writer,
                              int64_t req_id, int64_t api_id,
                              const char *params_json);

/* Same as unitree_dds_write_request, plus a binary payload (e.g. PCM audio
 * for the voice service). The payload is serialized by dds_write, so the
 * caller's buffer only needs to stay valid for the duration of the call. */
int unitree_dds_write_request_binary(dds_entity_t writer,
                                     int64_t req_id, int64_t api_id,
                                     const char *params_json,
                                     const uint8_t *data, uint32_t len);

/* Read a Response_ from the given reader (blocking up to timeout_ms).
   On success, sets *out to the response. Caller must call unitree_response_free(). */
int unitree_dds_read_response(dds_entity_t reader, int timeout_ms,
                              unitree_response_t *out);

/* Free memory allocated inside a response by DDS deserialization. */
void unitree_response_free(unitree_response_t *resp);

/* Create a subscriber for a streaming (non-RPC) topic.
   topic_type indicates which topic descriptor to use:
     0 = PointCloud2
     1 = unitree_hg LowState (G1 low-level state)
     2 = unitree_go SportModeState (G1 odometer)
     3 = unitree_hg BmsState (G1 battery, "rt/lf/bmsstate")
   Returns 0 on success and writes the reader handle to *reader_out. */
int unitree_dds_subscribe(const char *topic_name, int topic_type,
                          dds_entity_t *reader_out);

/* Create a publisher for the unitree_hg LowCmd type, on the given topic
   (typically "rt/arm_sdk"). Returns 0 on success. */
int unitree_dds_create_lowcmd_writer(const char *topic_name,
                                     dds_entity_t *writer_out);

/* Publish a LowCmd_ on the given writer. Returns 0 on success.
   The caller is responsible for filling cmd; this function does NOT compute
   any CRC (the rt/arm_sdk topic accepts cmd.crc = 0). */
int unitree_dds_publish_lowcmd(dds_entity_t writer, const unitree_hg_lowcmd_t *cmd);

/* Take the latest LowState_ from a reader created with topic_type=1.
   Returns 0 on success; the caller can read out directly (no allocations). */
int unitree_dds_take_lowstate(dds_entity_t reader, int timeout_ms,
                              unitree_hg_lowstate_t *out);

/* Take the latest SportModeState_ from a reader created with topic_type=2.
   Returns 0 on success; the caller can read out directly (no allocations). */
int unitree_dds_take_sport_mode_state(dds_entity_t reader, int timeout_ms,
                                       unitree_go_sport_mode_state_t *out);

/* Take the latest sensor_msgs Imu_ from a reader created with topic_type=4.
   Returns 0 on success. frame_id is not copied and comes back NULL, so there
   is nothing for the caller to free. */
int unitree_dds_take_sensor_imu(dds_entity_t reader, int timeout_ms,
                                unitree_sensor_imu_t *out);

/* Take the latest BmsState_ from a reader created with topic_type=3.
   Returns 0 on success; the caller can read out directly (no allocations). */
int unitree_dds_take_bmsstate(dds_entity_t reader, int timeout_ms,
                              unitree_hg_bms_state_t *out);

/* Enumerate every remote publication (writer) the participant has discovered.
   Writes newline-separated "topic_name|type_name" entries into buf (NUL
   terminated). Returns the number of entries written, or -1 on error.
   Useful for diagnosing whether an expected topic is being published and on
   the interface we're bound to. */
int unitree_dds_list_publications(char *buf, int buf_size);

/* Like unitree_dds_list_publications, but enumerates remote subscriptions
   (readers). Useful to check whether a node (e.g. the utlidar switch consumer)
   is alive even when it isn't publishing anything. */
int unitree_dds_list_subscriptions(char *buf, int buf_size);

/* Create a publisher for the std_msgs/String type on the given topic
   (typically "rt/utlidar/switch"). Returns 0 on success. */
int unitree_dds_create_string_writer(const char *topic_name,
                                     dds_entity_t *writer_out);

/* Publish a std_msgs/String sample (`data`) on the given writer.
   Returns 0 on success. */
int unitree_dds_publish_string(dds_entity_t writer, const char *data);

/* Delete a writer created by unitree_dds_create_lowcmd_writer or
   unitree_dds_create_string_writer. */
void unitree_dds_close_writer(dds_entity_t writer);

/* Take the latest PointCloud2 from a reader. Returns 0 on success.
   On success, *out is populated and caller must call unitree_pointcloud2_free(). */
int unitree_dds_take_pointcloud2(dds_entity_t reader, int timeout_ms,
                                 unitree_pointcloud2_t *out);

/* Free memory allocated inside a PointCloud2 by DDS deserialization. */
void unitree_pointcloud2_free(unitree_pointcloud2_t *pc);

/* Delete a subscriber created by unitree_dds_subscribe. */
void unitree_dds_close_subscriber(dds_entity_t reader);

/* Delete a writer/reader pair created by unitree_dds_create_rpc. */
void unitree_dds_close_rpc(dds_entity_t writer, dds_entity_t reader);

/* Shut down the DDS participant. */
void unitree_dds_shutdown(void);

#ifdef __cplusplus
}
#endif

#endif
