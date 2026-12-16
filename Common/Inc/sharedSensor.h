#pragma once

#include <stdint.h>
#include "sharedBattery.h"

/////////////////////////////////////////////////////////////////////////////
// Shared Constants

/**
 * Validity enumeration for sensor readings.
 */
typedef enum {
    VALIDITY_UNKNOWN                        = 0x00, /**< Sensor validity is unknown, this was set to 0 as newly initialized data blocks will be 0 */
    
    VALIDITY_VALID                          = 0x01, /**< Sensor validity is confirmed to be valid */
    VALIDITY_VALID_CALIBRATING              = 0x02, /**< Sensor is currently calibrating, such as an IMU performing self-calibration */
    VALIDITY_VALID_WARMING                  = 0x03, /**< Sensor is currently warming up, such as GPS waiting for a lock */
    VALIDITY_VALID_WINDOW_FILLING           = 0x04, /**< Sensor is currently filling its measurement window, such as the averaging window of the wind sensor */
    VALIDITY_VALID_DISABLED                 = 0x05, /**< Sensor is currently disabled */
    VALIDITY_VALID_PARTIAL_DATA             = 0x06, /**< This really only exists for the GPS sensor which provides all of its data in separate messages, it is possible for use to have valid data but not new data in every field */

    VALIDITY_UNTRUSTED                      = 0x10, /**< Sensor is untrusted */
    VALIDITY_UNTRUSTED_VALUE_OUT_OF_RANGE   = 0x11, /**< Sensor value is out of range */
    VALIDITY_UNTRUSTED_VALUE_DEGRADED       = 0x12, /**< Sensor value is degraded from the accuracy we expect */
    VALIDITY_UNTRUSTED_VALUE_IMPLAUSIBLE    = 0x13, /**< Sensor value is implausible for what it is measureing, such as the battery being at 0 volts */
    VALIDITY_UNTRUSTED_VALUE_STATIC         = 0x14, /**< Sensor value has remained static for to long */
    VALIDITY_UNTRUSTED_OVER_SATURATION      = 0x15, /**< Sensor is experiencing over saturation, such as a railed sensor reading */
    VALIDITY_UNTRUSTED_UNDER_SATURATION     = 0x16, /**< Sensor is experiencing under saturation, such as a sensor reading below its minimum detectable value */

    VALIDITY_ERROR                          = 0x20, /**< Sensor has encountered an error */
    VALIDITY_ERROR_UNREACHABLE              = 0x21, /**< Sensor is unreachable */
    VALIDITY_ERROR_PARSE_FAIL               = 0x22, /**< Sensor data could not be parsed */
    VALIDITY_ERROR_UNKNOWN                  = 0x23, /**< Sensor has encountered an unknown error */

    VALIDITY_INVALID_BATTERY                = 0x80, /**< Generic validity failure for the battery sensor */
    VALIDITY_INVALID_ENCODER                = 0x90, /**< Generic validity failure for the encoder sensor */
    VALIDITY_INVALID_GPS                    = 0xA0, /**< Generic validity failure for the GPS sensor */
    VALIDITY_INVALID_GPS_STALE              = 0xA1, /**< GPS data has not been updated recently (stale) */
    VALIDITY_INVALID_GPS_NO_FIX             = 0xA2, /**< GPS has no fix */
    VALIDITY_INVALID_GPS_CHECKSUM           = 0xA3, /**< GPS sentence checksum failed */
    VALIDITY_INVALID_IMU                    = 0xB0, /**< Generic validity failure for the IMU sensor */
    VALIDITY_INVALID_WIND                   = 0xC0, /**< Generic validity failure for the wind sensor */
} Validity_e;



/////////////////////////////////////////////////////////////////////////////
// Battery Monitor Sensor

/**
 * Represents metadata associated with the battery monitor readings.
 *
 * SENSOR: Battery Monitor
 */
typedef struct {
    uint16_t raw_cell[BATTERY_CELL_COUNT]; /**< Raw ADC readings for each battery cell */

    uint32_t timestamp; /**< Timestamp for when the measurement was taken, measured in ms */
    uint8_t valid; /**< Indicates if the measurement is valid */
    uint8_t sequence; /**< Sequence number of the measurement, used to ensure a measurment is actually new */
} MetadataBattery_t;

#define METADATA_BATTERY_STR_SIZE 73u
char *MetadataBattery_toString(const MetadataBattery_t *metadata, char buf[METADATA_BATTERY_STR_SIZE]);



/////////////////////////////////////////////////////////////////////////////
// Encoder Sensor

/**
 * Represents metadata associated with the encoder readings.
 *
 * SENSOR: Encoder
 */
typedef struct {
    uint16_t raw_angle;   /**< 0-4095, unscaled angle */
    uint16_t angle;       /**< 0-4095, scaled by ZPOS/MPOS/MANG (same as raw_angle until those are programmed) */
    uint16_t magnitude;   /**< internal CORDIC magnitude */
    uint8_t  status;      /**< MD/ML/MH bits */
    uint8_t  agc;         /**< gain: 0-255 at 5V, 0-128 at 3.3V (aim for the middle) */

    uint32_t timestamp;   /**< Timestamp for when the measurement was taken, measured in ms */
    uint8_t valid;        /**< Indicates if the measurement is valid */
    uint8_t sequence;     /**< Sequence number of the measurement, used to ensure a measurment is actually new */
} MetadataEncoder_t;

#define METADATA_ENCODER_STR_SIZE 75u
char *MetadataEncoder_toString(const MetadataEncoder_t *metadata, char buf[METADATA_ENCODER_STR_SIZE]);



/////////////////////////////////////////////////////////////////////////////
// GPS Sensor
#define METADATA_GPS_RAW_STR_SIZE 128u

typedef enum {
    GNSSFIX_NO_FIX                  = 0,
    GNSSFIX_DEAD_RECKONING          = 1,
    GNSSFIX_2D                      = 2,
    GNSSFIX_3D                      = 3,
    GNSSFIX_GNSS_AND_DEAD_RECKONING = 4,
    GNSSFIX_TIME_ONLY               = 5
} GNSSFixType_e;

/**
 * Represents metadata associated with the GPS readings.
 *
 * SENSOR: Global Positioning System (GPS)
 */
typedef struct {
    char raw[METADATA_GPS_RAW_STR_SIZE]; /**< Raw NMEA string from the GPS module */
    double latitude;  /**< Latitude in degrees */
    double longitude; /**< Longitude in degrees */
    float altitude;   /**< Altitude in meters */
    uint8_t satellites; /**< Number of satellites in view */
    uint8_t fix_valid; /**< Indicates if the GPS fix is valid */
    uint8_t hours;     /**< Hours part of the timestamp */
    uint8_t minutes;   /**< Minutes part of the timestamp */
    uint8_t seconds;   /**< Seconds part of the timestamp */

    /* Velocity, from RMC. Separate from valid and timestamp, which belong to GGA */
    float sog_mps;          /**< Speed over ground, m/s */
    uint16_t cog_deg;       /**< Course over ground, 0..359 deg true, METADATA_GPS_COG_NONE when the GPS gives none (stopped) */
    uint8_t vel_valid;      /**< 1 if the last RMC had status 'A' and a speed */
    uint32_t vel_timestamp; /**< When the last RMC was parsed, ms. Compare against it to know if velocity is fresh */

    uint32_t timestamp; /**< Timestamp for when the measurement was taken, measured in ms */
    uint8_t valid; /**< Indicates if the measurement is valid */
    uint8_t sequence; /**< Sequence number of the measurement, used to ensure a measurment is actually new */
} MetadataGPS_t;

typedef struct {
    uint32_t accuracy; /**< 0xC Time accuracy estimate (UTC) in ns */
    uint16_t year;  /**< 0x4 Year (UTC) */
    uint8_t  month; /**< 0x6 Month, range 1..12 (UTC) */
    uint8_t  day;   /**< 0x7 Day of month, range 1..31 (UTC) */
    uint8_t  hour;  /**< 0x8 Hour of day, range 0..23 (UTC) */
    uint8_t  min;   /**< 0x9 Minute of hour, range 0..59 (UTC) */
    uint8_t  sec;   /**< 0xA Seconds of minute, range 0..60 (UTC) */
    struct {
        uint8_t date : 1; /**< 0xB b0 valid UTC Date */
        uint8_t time : 1; /**< 0xB b1 valid UTC time of day */
        uint8_t full : 1; /**< 0xB b2 UTC time of day has been fully resolved */
        uint8_t mag  : 1; /**< 0xB b3 valid magnetic declination */
        uint8_t      : 4;
    } valid;
} MetadataGPS2Time_t;

typedef struct {
    uint32_t accuracy_horizontal; /**< 0x28 Horizontal accuracy estimate (mm) */
    uint32_t accuracy_vertical;   /**< 0x2C Vertical accuracy estimate (mm) */
    int32_t  lon;  /**< 0x18 Longitude (deg*1e-7) */
    int32_t  lat;  /**< 0x1C Latitude (deg*1e-7) */
    int32_t  alt;  /**< 0x20 Height above ellipsoid (mm) */
    uint16_t pDOP; /**< 0x4C Position DOP (1e-2) */
    struct {
        uint8_t fix          : 1; /**< 0x15 b0 valid fix */
        uint8_t differential : 1; /**< 0x15 b1 differential fix */
        uint8_t invalid      : 1; /**< 0x4E b0 invalid lon, lat, height, and hMSL */
        uint8_t              : 5;
    } valid;
} MetadataGPS2Pos_t;

typedef struct {
    uint32_t accuracy; /**< 0x44 Speed accuracy estimate (mm/s) */
    int32_t  north;  /**< 0x30 NED north velocity (mm/s) */
    int32_t  east;   /**< 0x34 NED east velocity (mm/s) */
    int32_t  down;   /**< 0x38 NED down velocity (mm/s) */
    int32_t  ground; /**< 0x3C Ground speed 2D (mm/s) */
} MetadataGPS2Vel_t;

typedef struct {
    uint32_t accuracy; /**< 0x48 Heading accuracy estimate (deg*1e-5) */
    int32_t  heading; /**< 0x40 Heading of motion 2D (deg*1e-5) */
} MetadataGPS2Heading_t;

typedef struct {
    MetadataGPS2Time_t time; /**< GPS time */
    MetadataGPS2Pos_t pos; /**< GPS position */
    MetadataGPS2Vel_t vel; /**< GPS velocity */
    MetadataGPS2Heading_t heading; /**< GPS heading */
    
    uint8_t  fixType; /**< 0x14 GNSS Fix Type */
    uint8_t  satellites; /**< 0x17 Number of stelites used in Nav Solution */

    uint32_t timestamp; /**< Timestamp for when the measurement was taken, measured in ms */
    uint8_t valid; /**< Indicates if the measurement is valid */
    uint8_t sequence; /**< Sequence number of the measurement, used to ensure a measurment is actually new */
} MetadataGPS2_t;

#define METADATA_GPS_COG_NONE 0xFFFFu // cog_deg when RMC has no course

#define METADATA_GPS_STR_SIZE 256u
char *MetadataGPS_toString(const MetadataGPS_t *metadata, char buf[METADATA_GPS_STR_SIZE]);

#define METADATA_GPS2_STR_SIZE 256u
char *MetadataGPS2_toString(const MetadataGPS2_t *metadata, char buf[METADATA_GPS2_STR_SIZE]);



/////////////////////////////////////////////////////////////////////////////
// IMU Sensor

/**
 * Represents metadata associated with the IMU readings.
 *
 * SENSOR: Inertial Measurement Unit (IMU)
 */
typedef struct {
    int16_t mag[3];    /**< Magnetometer readings */
    int16_t quat[4];   /**< Fused quaternion readings, measured at a scale of 16384 units to one quaternion, i.e it's a fixed point decimal with 14 decimal places of precision, there is no easy conversion here */
    int16_t lnAc[3];   /**< Fused linear acceleration readings */
    int8_t tmp[1];     /**< Temperature reading */
    uint8_t cal[1];    /**< Calibration state */
    
    uint32_t timestamp; /**< Timestamp for when the measurement was taken, measured in ms */
    uint8_t valid; /**< Indicates if the measurement is valid */
    uint8_t sequence; /**< Sequence number of the measurement, used to ensure a measurment is actually new */
} MetadataIMU_t;

#define METADATA_IMU_STR_SIZE 111u
char *MetadataIMU_toString(const MetadataIMU_t *metadata, char buf[METADATA_IMU_STR_SIZE]);



/////////////////////////////////////////////////////////////////////////////
// Wind Sensor

/**
 * Represents metadata associated with the wind sensor readings.
 *
 * SENSOR: Wind Sensor
 */
typedef struct {
    uint16_t angle;   /**< Wind angle reading, fixed point representation with 1/10th of a degree precision, ie 65 represents 6.5 degrees */

    uint32_t timestamp; /**< Timestamp for when the measurement was taken, measured in ms */
    uint8_t valid; /**< Indicates if the measurement is valid */
    uint8_t sequence; /**< Sequence number of the measurement, used to ensure a measurment is actually new */
} MetadataWind_t;

#define METADATA_WIND_STR_SIZE 46u
char *MetadataWind_toString(const MetadataWind_t *metadata, char buf[METADATA_WIND_STR_SIZE]);