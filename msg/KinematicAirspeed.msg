# True airspeed from the turn rate and the specific force (airspeed_selector)
#
# Least squares fit of f + g = omega x v_air in the body y and z axes, assuming steady wind and constant
# angle of attack and sideslip. Independent of the airspeed sensors. Needs turns: in straight and level flight
# the standard deviation is large.

uint64 timestamp # [us] Time since system start

float32 true_airspeed_m_s # [m/s] [@invalid NaN] True airspeed (TAS)
float32 true_airspeed_std_m_s # [m/s] [@invalid NaN] Standard deviation of true_airspeed_m_s
