# Aggregated per-robot telemetry, published by agt_fleet_telemetry at 2-5 Hz.
# One message carries everything the fleet platform needs for one robot.
builtin_interfaces/Time stamp
string robot_id
string robot_name

# Localization (enum mirrors LocalizationStatus)
uint8  localization_state
float32 global_position_std_m
float32 global_yaw_std_deg
string map_id
string map_version

# Pose in map frame and planar speeds
float64 x
float64 y
float64 yaw
float32 linear_speed_mps
float32 angular_speed_rps

# Chassis
float32 battery_percent   # 0-100; -1 unknown
float32 battery_voltage   # V; -1 unknown

# Control
string control_mode       # navigation | manual
bool   e_stop_latched

# Mission (enum mirrors MissionStatus; 255 = idle / no mission)
uint8  mission_state
string mission_id
uint32 point_index
uint32 point_count
uint16 error_code

# Category-specific telemetry as JSON, e.g.
# {"tank_percent":85.0,"cargo_loaded":true,"flow_lpm":1.2}
string extras_json
