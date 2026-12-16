/////////////////////////////////////////////////////////////////////////////////////////
//
/////////////////////////////////////////////////////////////////////////////////////////

#include "algoKF1D.h"
#include "sensorGPS2.h"
#include "sensorIMU.h"
#include "fusionOrientation.h"
#include "objRing.h"
#include "sharedBoat.h"
#include "system.h"
#include "telemetry.h"

#include "queue.h"

#include <math.h>

/////////////////////////////////////////////////////////////////////////////////////////

typedef enum {
    RESULT_SUCCESS,
    RESULT_FAILURE
} FusionResult_e;

#define MAGNORTH_DECLINATION_SLC 11 // degrees, actual value is 10.85 but we use ints

// Change the below value to set the magnetic declination
#define MAGNORTH_DECLINATION MAGNORTH_DECLINATION_SLC
#define COMPASS_OFFSET 90

// Heading Correction
#define HDG_GAIN 0.01f
#define HDG_JUMP_RAD 0.5236f
#define HDG_JUMP_COUNT 10

// GPS position/velocity Kalman filter tuning
#define KF_ACCEL_SIGMA_MPS2   0.3   // assumed unmodeled boat acceleration. Lower = smoother and slower to react
#define KF_R_INFLATE          2.0   // the receiver's accuracy estimates are optimistic, scale them up
#define KF_MIN_POS_SIGMA_M    0.5   // floor on position measurement sigma
#define KF_MIN_VEL_SIGMA_MPS  0.05  // floor on velocity measurement sigma
#define KF_GATE_M2            20.0  // reject a fix when the combined (north + east) normalized innovation exceeds this
#define KF_MAX_REJECTS        10u   // consecutive rejected fixes before the filter restarts from the current fix
#define KF_MAX_DT_S           5.0   // gap between fixes beyond which the filter restarts
#define KF_REANCHOR_DIST_M    1000.0 // move the local origin to the boat once it is this far from it

// Meters per second to millimeters per second, clamped to int16_t
#define MPS_TO_MMPS(mps) ((int16_t)fmax(INT16_MIN, fmin(INT16_MAX, lround((mps) * 1000.0))))

/////////////////////////////////////////////////////////////////////////////////////////

TaskHandle_t fusionOrientation_task;

/////////////////////////////////////////////////////////////////////////////////////////

static uint8_t imu_sequence_prev = 0;
static uint8_t gps_sequence_prev = 0;

static int16_t quaternion[SENSOR_IMU_WINDOW][4];
static Ring_o  quaternion_ring;
static int32_t quaternion_sum[4] = {0};

__attribute__((unused)) static float hdg_offset = 0.0;
__attribute__((unused)) static bool hdg_init = false;
__attribute__((unused)) static uint8_t hdg_outliers = 0;

// GPS filter, kept in meters north/east of a local origin
__attribute__((unused)) static KF1D_t kf_n, kf_e;
__attribute__((unused)) static int32_t kf_lat0, kf_lon0 = 0;           // origin, deg * 1e-7
__attribute__((unused)) static double kf_m_per_e7_lat, kf_m_per_e7_lon = 1.0; // meters per 1e-7 deg at the origin
__attribute__((unused)) static bool kf_init = false;
__attribute__((unused)) static uint32_t kf_timestamp_prev = 0;
__attribute__((unused)) static uint8_t kf_rejects = 0;

static RtosInit_e rtosInit_quaternion(void);

static FusionResult_e quaternion_align(int16_t quat[4]);
static FusionResult_e quaternion_normalize(int32_t quat[4], float quat_norm[4]);
static FusionResult_e quaternion_toEuler(float quat[4], int16_t mag[3], int16_t euler[3]);

static void gpsFilter_setOrigin(int32_t lat, int32_t lon);
static void gpsFilter_start(const MetadataGPS2_t *gps);
static void gpsFilter_step(const MetadataGPS2_t *gps);
static void gpsFilter_reanchor(void);
static void gpsFilter_position(double *latitude, double *longitude);
static void gpsFilter_velocity(int16_t *north_mmps, int16_t *east_mmps);
static void gpsFilter_relativeVelocity(uint16_t heading_deg, int16_t *surge_mmps, int16_t *sway_mmps);

// Wraps an angle in radians to [-pi, pi)
__attribute__((unused)) static float wrap_pi(float a) { 
    a = fmodf(a + PI_F, TWO_PI_F); 
    return (a < 0.0f ? a + TWO_PI_F : a) - PI_F; 
}

/////////////////////////////////////////////////////////////////////////////////////////

HardwareInit_e fusionOrientation_hardwareInit(void) {
    fusionOrientation_printf("fusionOrientation_hardwareInit start");
    fusionOrientation_printf("fusionOrientation_hardwareInit complete");
    return HARDWARE_INIT_SUCCESS;
}



RtosInit_e fusionOrientation_rtosInit(void) {
    fusionOrientation_printf("fusionOrientation_rtosInit start");
    RtosInit_e ret = RTOS_INIT_SUCCESS;
    ret += rtosInit_quaternion();
    fusionOrientation_printf("fusionOrientation_rtosInit complete");
    return ret;
}
static RtosInit_e rtosInit_quaternion(void) {
    fusionOrientation_printf("  - init quaternion structures");
    objRing_init(&quaternion_ring, quaternion, sizeof(quaternion[0]), SENSOR_IMU_WINDOW);
    return RTOS_INIT_SUCCESS;
}



void fusionOrientation_handler(void *argument)
{
    fusionOrientation_printf("fusionOrientation_handler start");
    for(;;)
    {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SENSOR_IMU_STALE)) == 0) { fusionOrientation_printf("Fused Orientation stale."); }
        else
        {
            TelemetryBoatRelativeOrientation_t relativeOrientation = {0};
            TelemetryBoatGlobalOrientation_t globalOrientation = {0};

            MetadataIMU_t imu = {0};
            if (!sensorIMU_getMetadata(&imu)) { fusionOrientation_printf("Failed to get IMU metadata"); continue; }
            // A failed read leaves mag at 0,0,0, which turns into a heading of 0 + offsets (101 deg). Publish
            // nothing: the heading PID sees the orientation go stale and lets the arbiter center the rudder
            if (imu.valid == VALIDITY_UNKNOWN || imu.valid >= VALIDITY_UNTRUSTED) { continue; }
            if (imu.sequence != imu_sequence_prev)
            {
                imu_sequence_prev = imu.sequence;

                int16_t quat[4] = {imu.quat[0], imu.quat[1], imu.quat[2], imu.quat[3]};
                if (quaternion_align(quat) != RESULT_SUCCESS) { fusionOrientation_printf("Failed to align quaternion"); continue; }
                for (int i = 0; i < 4; i++) { quaternion_sum[i] += quat[i]; }
                int16_t quat_old[4];
                if (objRing_push(&quaternion_ring, &quat, &quat_old)) { for (int i = 0; i < 4; i++) { quaternion_sum[i] -= quat_old[i]; } }
            }

            relativeOrientation.linA_heave = imu.lnAc[2];
            relativeOrientation.linA_surge = imu.lnAc[1];
            relativeOrientation.linA_sway = imu.lnAc[0];

            float quat_norm[4];
            if (quaternion_normalize(quaternion_sum, quat_norm) != RESULT_SUCCESS) { fusionOrientation_printf("Failed to normalize quaternion"); continue; }
            int16_t euler[3];
            if (quaternion_toEuler(quat_norm, imu.mag, euler) != RESULT_SUCCESS) { fusionOrientation_printf("Failed to convert quaternion to euler"); continue; }
            globalOrientation.angP_roll = ANG_WRAP_180(euler[0]);
            globalOrientation.angP_pitch = ANG_WRAP_180(euler[1]);
            globalOrientation.angP_heading = ANG_WRAP_360(euler[2] + MAGNORTH_DECLINATION + COMPASS_OFFSET);

            MetadataGPS2_t gps = {0};
            if (!sensorGPS2_getMetadata(&gps)) { fusionOrientation_printf("Failed to get GPS2 metadata"); }
            #ifdef CM7_FUSION_ORIENTATION_ADV_POS
            else if (gps.valid != 0 && gps.valid < 0x10 && gps.sequence != gps_sequence_prev)
            {
                gps_sequence_prev = gps.sequence;
                gpsFilter_step(&gps);
            }

            if (kf_init)
            {
                gpsFilter_position(&globalOrientation.latitude, &globalOrientation.longitude);
                gpsFilter_velocity(&globalOrientation.linV_north, &globalOrientation.linV_east);
                gpsFilter_relativeVelocity(globalOrientation.angP_heading, &relativeOrientation.linV_surge, &relativeOrientation.linV_sway);
            }
            #else
            else if (gps.valid != 0 && gps.valid < 0x10 && gps.sequence != gps_sequence_prev)
            {
                gps_sequence_prev = gps.sequence;
                globalOrientation.latitude = gps.pos.lat;
                globalOrientation.longitude = gps.pos.lon;
                globalOrientation.linV_north = gps.vel.north;
                globalOrientation.linV_east = gps.vel.east;
                relativeOrientation.linV_surge = 0;
                relativeOrientation.linV_sway = 0;
            }
            #endif

            telemetry_setBoatRelativeOrientation(&relativeOrientation);
            telemetry_setBoatGlobalOrientation(&globalOrientation);
        }
    }
}

/////////////////////////////////////////////////////////////////////////////////////////

// Sets the local origin and the meters-per-degree scales at its latitude (WGS84)
static void gpsFilter_setOrigin(int32_t lat, int32_t lon) {
    kf_lat0 = lat;
    kf_lon0 = lon;

    double phi = lat * 1e-7 * DEG2RAD;
    kf_m_per_e7_lat = (111132.92 - 559.82 * cos(2.0 * phi) + 1.175 * cos(4.0 * phi)) * 1e-7;
    kf_m_per_e7_lon = (111412.84 * cos(phi) - 93.5 * cos(3.0 * phi)) * 1e-7;
}

// Starts the filter from a single fix, which becomes the origin
static void gpsFilter_start(const MetadataGPS2_t *gps) {
    double p_sigma = fmax(KF_R_INFLATE * gps->pos.accuracy_horizontal / 1000.0, KF_MIN_POS_SIGMA_M);
    double v_sigma = fmax(KF_R_INFLATE * gps->vel.accuracy / 1000.0, KF_MIN_VEL_SIGMA_MPS);

    gpsFilter_setOrigin(gps->pos.lat, gps->pos.lon);
    algoKF1D_init(&kf_n, 0.0, gps->vel.north / 1000.0, p_sigma * p_sigma, v_sigma * v_sigma);
    algoKF1D_init(&kf_e, 0.0, gps->vel.east  / 1000.0, p_sigma * p_sigma, v_sigma * v_sigma);
    kf_timestamp_prev = gps->timestamp;
    kf_rejects = 0;
    kf_init = true;
}

static void gpsFilter_step(const MetadataGPS2_t *gps) {
    if (!kf_init) { gpsFilter_start(gps); return; }

    double dt = (uint32_t)(gps->timestamp - kf_timestamp_prev) / 1000.0;
    if (dt <= 0.0) { return; }
    if (dt > KF_MAX_DT_S) { fusionOrientation_printf("GPS gap of %.1f s, restarting filter", dt); gpsFilter_start(gps); return; }
    kf_timestamp_prev = gps->timestamp;

    double p_sigma = fmax(KF_R_INFLATE * gps->pos.accuracy_horizontal / 1000.0, KF_MIN_POS_SIGMA_M);
    double v_sigma = fmax(KF_R_INFLATE * gps->vel.accuracy / 1000.0, KF_MIN_VEL_SIGMA_MPS);
    double p_var = p_sigma * p_sigma;
    double v_var = v_sigma * v_sigma;
    double accel_var = KF_ACCEL_SIGMA_MPS2 * KF_ACCEL_SIGMA_MPS2;

    // Measurement in meters north/east of the origin and m/s
    double z_pn = (gps->pos.lat - kf_lat0) * kf_m_per_e7_lat;
    double z_pe = (gps->pos.lon - kf_lon0) * kf_m_per_e7_lon;
    double z_vn = gps->vel.north / 1000.0;
    double z_ve = gps->vel.east  / 1000.0;

    algoKF1D_predict(&kf_n, dt, accel_var);
    algoKF1D_predict(&kf_e, dt, accel_var);

    // Both axes are judged together so a fix is either used for both or for neither
    double m2 = algoKF1D_mahalanobis2(&kf_n, z_pn, z_vn, p_var, v_var) + algoKF1D_mahalanobis2(&kf_e, z_pe, z_ve, p_var, v_var);
    if (m2 > KF_GATE_M2)
    {
        fusionOrientation_printf("GPS fix rejected (m2 %.1f)", m2);
        if (++kf_rejects >= KF_MAX_REJECTS) { fusionOrientation_printf("Too many rejected GPS fixes, restarting filter"); gpsFilter_start(gps); }
        return;
    }
    kf_rejects = 0;

    algoKF1D_update(&kf_n, z_pn, z_vn, p_var, v_var);
    algoKF1D_update(&kf_e, z_pe, z_ve, p_var, v_var);

    if (kf_n.p * kf_n.p + kf_e.p * kf_e.p > KF_REANCHOR_DIST_M * KF_REANCHOR_DIST_M) { gpsFilter_reanchor(); }
}

// Moves the origin to the filter's current position. Velocity and covariance do not depend on the origin,
// so they are untouched. The origin is stored in whole 1e-7 deg, so the rounding leftover stays in p.
static void gpsFilter_reanchor(void) {
    int32_t dlat = (int32_t)lround(kf_n.p / kf_m_per_e7_lat);
    int32_t dlon = (int32_t)lround(kf_e.p / kf_m_per_e7_lon);
    double leftover_n = kf_n.p - dlat * kf_m_per_e7_lat;
    double leftover_e = kf_e.p - dlon * kf_m_per_e7_lon;

    gpsFilter_setOrigin(kf_lat0 + dlat, kf_lon0 + dlon);
    kf_n.p = leftover_n;
    kf_e.p = leftover_e;
}

static void gpsFilter_position(double *latitude, double *longitude) {
    *latitude  = (kf_lat0 + kf_n.p / kf_m_per_e7_lat) * 1e-7;
    *longitude = (kf_lon0 + kf_e.p / kf_m_per_e7_lon) * 1e-7;
}

// Filtered ground velocity in the earth frame. linV_down is not filtered, so it is left at 0.
static void gpsFilter_velocity(int16_t *north_mmps, int16_t *east_mmps) {
    *north_mmps = MPS_TO_MMPS(kf_n.v);
    *east_mmps  = MPS_TO_MMPS(kf_e.v);
}

// Rotates the filtered ground velocity (north/east) into the boat frame: surge forward, sway to starboard.
// This is velocity over the ground, so current and leeway show up in it.
static void gpsFilter_relativeVelocity(uint16_t heading_deg, int16_t *surge_mmps, int16_t *sway_mmps) {
    double h = heading_deg * DEG2RAD;
    *surge_mmps = MPS_TO_MMPS( kf_n.v * cos(h) + kf_e.v * sin(h));
    *sway_mmps  = MPS_TO_MMPS(-kf_n.v * sin(h) + kf_e.v * cos(h));
}

/////////////////////////////////////////////////////////////////////////////////////////

static FusionResult_e quaternion_align(int16_t quat[4]) {
    int16_t quat_prev[4];
    if (objRing_get(&quaternion_ring, 0, &quat_prev))
    {
        if (quat[0]*quat_prev[0] + quat[1]*quat_prev[1] + quat[2]*quat_prev[2] + quat[3]*quat_prev[3] < 0)
        {
            quat[0] = -quat[0];
            quat[1] = -quat[1];
            quat[2] = -quat[2];
            quat[3] = -quat[3];
        }
    }
    return RESULT_SUCCESS;
}

static FusionResult_e quaternion_normalize(int32_t quat[4], float quat_norm[4]) {
    float quat_f[4] = {quat[0], quat[1], quat[2], quat[3]};
    float sum_sq = quat_f[0]*quat_f[0] + quat_f[1]*quat_f[1] + quat_f[2]*quat_f[2] + quat_f[3]*quat_f[3];
    float norm = sqrtf(sum_sq);
    if (norm < 1e-6)
        return RESULT_FAILURE;

    float norm_inv = 1 / norm;
    quat_norm[0] = quat[0] * norm_inv;
    quat_norm[1] = quat[1] * norm_inv;
    quat_norm[2] = quat[2] * norm_inv;
    quat_norm[3] = quat[3] * norm_inv;
    return RESULT_SUCCESS;
}

static FusionResult_e quaternion_toEuler(float quat[4], int16_t mag[3], int16_t euler[3]) {
    float roll = atan2f(2.0f * (quat[0]*quat[1] + quat[2]*quat[3]), 1.0f - 2.0f * (quat[1]*quat[1] + quat[2]*quat[2]));
    float sinp = 2.0f * (quat[0]*quat[2] - quat[3]*quat[1]);
    if (sinp >  1.0f) sinp =  1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    float pitch = asinf(sinp);
    float yaw = -1 * atan2f(2.0f * (quat[0]*quat[3] + quat[1]*quat[2]), 1.0f - 2.0f * (quat[2]*quat[2] + quat[3]*quat[3]));
    
    #ifdef CM7_FUSION_ORIENTATION_ADV_HEADING
    float up[3];
    up[0] = 2.0f * (quat[1]*quat[3] - quat[0]*quat[2]);
    up[1] = 2.0f * (quat[2]*quat[3] + quat[0]*quat[1]);
    up[2] = 1.0f - 2.0f * (quat[1]*quat[1] + quat[2]*quat[2]);

    float e_y = mag[2]*up[0] - mag[0]*up[2];
    float n_y = mag[1] - up[1]*(mag[0]*up[0]+mag[1]*up[1] + mag[2]*up[2]);
    float heading = atan2f(e_y, n_y);

    if (!hdg_init) {
        hdg_offset = wrap_pi(heading - yaw);
        hdg_init = true;
        hdg_outliers = 0;
    }
    else {
        float err = wrap_pi(heading - yaw - hdg_offset);
        if (fabsf(err) > HDG_JUMP_RAD) {
            if (++hdg_outliers >= HDG_JUMP_COUNT) {
                hdg_offset += err;
                hdg_outliers = 0;
            }
        }
        else {
            hdg_outliers = 0;
            hdg_offset += HDG_GAIN * err;
        }
    }
    #endif

    euler[0] = (int16_t)(roll * RAD2DEG);
    euler[1] = (int16_t)(pitch * RAD2DEG);
    euler[2] = (int16_t)((yaw + hdg_offset) * RAD2DEG);
    
    return RESULT_SUCCESS;
}
