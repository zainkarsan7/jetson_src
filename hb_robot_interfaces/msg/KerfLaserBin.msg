CutInterval interval
# Disjoint spatial cells within this bin, not additional robot stops.
uint32 sample_cells
uint32 covered_cells
uint32 accepted_readings
uint32 rejected_readings
float64 observed_fraction
# NaN where there is no accepted gap-width reading. Never zero-fill missing data.
float64 median_width_m
float64 min_width_m
float64 max_width_m
float64[] cell_s
float64[] cell_median_width_m
uint32[] cell_valid_readings
# This sensor cannot establish through-thickness separation.
bool through_thickness_observed
# NO_EDGE is an assessed negative, not a zero-width measurement.
uint32[] cell_no_edge_readings
uint32 assessed_cells
