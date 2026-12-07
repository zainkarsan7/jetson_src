# Current-view fit measurements. Scores are rule-based support, NOT probabilities.
string profile_name
bool evaluated
bool refined
bool retained_for_next_view
uint32 last_evaluated_view
# Ranks are one-based, zero when not evaluated in this view.
uint32 coarse_rank
uint32 full_rank
# NaN metrics for retired candidates: never carry old measurements as current.
float64 coarse_fit_cost_m
float64 coarse_rms_m
float64 coarse_inlier_fraction
float64 coarse_score
float64 coarse_elapsed_ms
# All active candidates are scored on the full section; only the shortlist
# (and any promoted leading challengers) receives full-section optimisation.
float64 full_fit_cost_m
float64 full_rms_m
float64 full_inlier_fraction
float64 full_score
float64 refine_elapsed_ms
geometry_msgs/Pose full_pose
string state
