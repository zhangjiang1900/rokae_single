std_msgs/Header header

# Publisher identity: "arm" or "system".
string owner

# Exact period profile selected from period_config.json.
string profile

# Arm: RT servo is active. System: requested FSM plan is active.
bool active

# Owner-specific mode (Arm servo mode or System ctrl_mode).
int32 mode

# Owner-specific period in seconds. Arm and System periods may differ.
float64 period_s

# Identity of the period_config.json loaded by this owner.
string config_revision
string config_fingerprint
