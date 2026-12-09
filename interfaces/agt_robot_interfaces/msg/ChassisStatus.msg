# Unified chassis feedback for THIS chassis, published by its adapter.
# The navigation stack, telemetry and fleet layers never read vendor-specific
# chassis topics directly; a new chassis only replaces its adapter node.
builtin_interfaces/Time stamp
string chassis_profile      # e.g. bunker_tracked, wheel_ackermann
float32 battery_percent     # 0-100; -1 unknown
float32 battery_voltage     # V; -1 unknown
bool e_stop                 # software latch and/or chassis-side stop
string control_mode         # navigation | manual
