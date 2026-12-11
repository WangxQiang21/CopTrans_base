# Short-lived transport phase. Task authorization still uses HybridExecutionPermit.
uint32 plan_id
string<=64 model_sha256
builtin_interfaces/Time start
builtin_interfaces/Time stamp
builtin_interfaces/Time valid_until
uint64 tick_seq
uint64 gate
uint32 segment
uint8 state
uint8 mode
int8 requested_mode
uint8 ready_mask
float64 phase
float64 phase_end
float64 alpha
float64 release_s
float64 release_phase
float64 request_s
# Task order matches FormationPlanRequest. Each ID owns two XY entries.
uint32[<=8] vehicle_ids
float64[<=16] correction_xy
