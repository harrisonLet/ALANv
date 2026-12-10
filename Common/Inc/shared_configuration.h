#pragma once

/////////////////////////////////////////////////////////////////////////////////////////
// Shared Configuration
/////////////////////////////////////////////////////////////////////////////////////////
#define DUAL_CORE_BOOT_SYNC_SEQUENCE
#define IPC_ENABLE // Inter-Processor Communication (CM7 <-> CM4)

#ifdef IPC_ENABLE
// #define IPC_DEBUG
#endif

/////////////////////////////////////////////////////////////////////////////////////////
// CM4 Configuration
/////////////////////////////////////////////////////////////////////////////////////////
#define CM4_ENABLE
#define CM4_LORA_COMMANDS_ENABLE // Ground -> boat commands. Off: radio only transmits telemetry, never listens
// #define CM4_LORA_DUMMY_TELEMETRY // Test: send a fixed telemetry packet every tick instead of reading SRAM4
// #define CM4_FAKE_COMMANDS // Test: feed a scripted command list (fakeCommands.c) into the command parse path. Radio only sends telemetry. Turn CM4_LORA_COMMANDS_ENABLE off

#if defined(CM4_FAKE_COMMANDS) && defined(CM4_LORA_COMMANDS_ENABLE)
#error "Pick one command source: CM4_FAKE_COMMANDS or CM4_LORA_COMMANDS_ENABLE"
#endif



#ifdef CM4_ENABLE
// #define CM4_DEBUG
#endif


/////////////////////////////////////////////////////////////////////////////////////////
// CM7 Configuration
/////////////////////////////////////////////////////////////////////////////////////////
#define CM7_ENABLE
#define CM7_LIVE_ENABLE
#define CM7_COMMANDER_ENABLE
#define CM7_TELEMETRY_ENABLE

#define CM7_SENSOR_BATTERY_ENABLE
#define CM7_SENSOR_ENCODER_ENABLE
#define CM7_SENSOR_GPS_ENABLE
#define CM7_SENSOR_IMU_ENABLE
#define CM7_SENSOR_WIND_ENABLE
#define CM7_FUSION_ORIENTATION_ENABLE // This module requires data from the SENSOR_GPS and SENSOR_IMU tasks, it will not run if they are not also enabled

#define CM7_SERVO_RUDDER_ENABLE
#define CM7_ARBITER_RUDDER_ENABLE
#define CM7_PID_HEADING_ENABLE

#define CM7_SERVO_SAIL_ENABLE
#define CM7_ARBITER_TAIL_ENABLE
#define CM7_PID_SAIL_ENABLE
#define CM7_PROCESS_LSP_ENABLE
#define CM7_NAVIGATION_ENABLE // Live Tack Planning. Needs CM7_PID_HEADING_ENABLE, it will not run without it

#define CM7_CONSOLE_ENABLE



#ifdef CM7_ENABLE
#define CM7_DEBUG
#endif

#ifdef CM7_LIVE_ENABLE
#define CM7_LIVE_DEBUG
// #define CM7_LIVE_DEBUG_STACK // CM7_LIVE_DEBUG must be enabled
// #define CM7_LIVE_DEBUG_CPU // CM7_LIVE_DEBUG must be enabled. Prints idle % and each task's share of CPU every second
#endif

#ifdef CM7_COMMANDER_ENABLE
// #define CM7_COMMANDER_DEBUG
#ifndef RENODE_SIM
// Manual/semi modes drop to SAFE after COMMANDER_LINK_TIMEOUT_MS with no command (heartbeats count). Off: the boat keeps its
// last command forever if the link is lost. Off in the Renode sim, whose dashboard sends no heartbeats
#define COMMANDER_LINK_TIMEOUT_ENABLE
#endif
// #define COMMANDER_SELFTEST // Bench test: runs a scripted command list at boot. Needs CM7_COMMANDER_DEBUG to print. Leave CM7_CONSOLE_ENABLE off
#endif

#ifdef CM7_TELEMETRY_ENABLE
// #define CM7_TELEMETRY_DEBUG
#endif

#ifdef CM7_SENSOR_BATTERY_ENABLE
// #define CM7_SENSOR_BATTERY_DEBUG
#endif

#ifdef CM7_SENSOR_ENCODER_ENABLE
// #define CM7_SENSOR_ENCODER_DEBUG
#endif

#ifdef CM7_SENSOR_GPS_ENABLE
// #define CM7_SENSOR_GPS_DEBUG
#endif

#ifdef CM7_SENSOR_IMU_ENABLE
// #define CM7_SENSOR_IMU_DEBUG
#define CM7_SENSOR_IMU_PRE_CALIBRATED // If active the IMU will use the hard-coded calibration offsets
// #define CM7_SENSOR_IMU_FULL_DATA // If active the IMU will provide data for all individual sensors in additon to the fused data, if inactive it will provide only fused data
#endif

#ifdef CM7_SENSOR_WIND_ENABLE
// #define CM7_SENSOR_WIND_DEBUG
#endif

#ifdef CM7_FUSION_ORIENTATION_ENABLE
// #define CM7_FUSION_ORIENTATION_DEBUG
#define CM7_FUSION_ORIENTATION_ADV_HEADING
#define CM7_FUSION_ORIENTATION_ADV_POS
#endif



#ifdef CM7_SERVO_RUDDER_ENABLE
// #define CM7_SERVO_RUDDER_DEBUG
#endif

#ifdef CM7_ARBITER_RUDDER_ENABLE
// #define CM7_ARBITER_RUDDER_DEBUG
#endif

#ifdef CM7_PID_HEADING_ENABLE
// #define CM7_PID_HEADING_DEBUG
#endif



#ifdef CM7_SERVO_SAIL_ENABLE
// #define CM7_SERVO_SAIL_DEBUG
#endif

#ifdef CM7_ARBITER_TAIL_ENABLE
// #define CM7_ARBITER_TAIL_DEBUG
#endif

#ifdef CM7_PID_SAIL_ENABLE
// #define CM7_PID_SAIL_DEBUG
#endif

#ifdef CM7_PROCESS_LSP_ENABLE
// #define CM7_PROCESS_LSP_DEBUG
#endif

#ifdef CM7_NAVIGATION_ENABLE
// #define CM7_NAVIGATION_DEBUG
// #define NAV_TEST_ROUTE // Sim and parking lot only: loads an 80 m x 60 m box route around the first GPS fix. Keep off in lake builds
#endif

#ifdef CM7_CONSOLE_ENABLE
// #define CM7_CONSOLE_DEBUG
#endif
