# Runtime state of the perception confidence monitor (brief section 6.4).

# state: NO_INPUT is 0, so a default-constructed message never reads as NOMINAL.
uint8 NO_INPUT=0
uint8 NOMINAL=1
uint8 DEGRADED=2
uint8 UNSAFE=3

# cause: which signal put the monitor in its current state.
uint8 CAUSE_NONE=0
uint8 CAUSE_MEAN_KEPT_CONFIDENCE=1
uint8 CAUSE_KEPT_DETECTIONS_PER_FRAME=2
uint8 CAUSE_LOW_CONFIDENCE_SHARE=3

# Stamp of the Detection2DArray that triggered this update.
std_msgs/Header header

uint8 state
uint8 cause

# Windowed signals (brief section 6.3).
float64 mean_kept_confidence        # S1
float64 kept_detections_per_frame   # S2
float64 low_confidence_share        # S3

uint32 window_size        # W, frames in the rolling window
uint32 frames_in_state    # consecutive frames spent in the current state
string reason             # short human-readable explanation, e.g. "warming up"
