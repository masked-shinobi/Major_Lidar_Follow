# Simulator transfer smoke

2 of 2 records. 2 safe completions. 0 execution errors. 2 episodes flagged in failures.json.

Interrupted attempts preserved separately (1) interrupted-occlusion-4-F_hybrid_v5_Gazebo-1797919891879232461

![Performance](performance.png)

## Episode means

```

sim                              Gazebo         IR
mode                          hybrid_v5  hybrid_v5
steps                         150.00000  150.00000
skipped                         0.00000    0.00000
elapsed                        36.03427    7.05184
safe                            1.00000    1.00000
following_pct                   0.00000    0.00000
failed                          0.00000    0.00000
mae_m                           1.07606    1.02798
collision                       0.00000    0.00000
follower_contact                0.00000    0.00000
target_contact                  0.00000    0.00000
clearance_m                     0.59115    0.49451
boundary                        0.00000    0.00000
losses                          2.00000    2.00000
unconfirmed                     1.00000    1.00000
unstable                        1.00000    1.00000
reacquire_s                     2.60000    2.60000
stable_s                            NaN        NaN
interventions                  88.00000   89.00000
unresolved                      0.00000    0.00000
delta_v                         0.01753    0.02619
delta_w                         0.09715    0.11425
inference_ms                    1.68563    1.90493
controller_ms                   4.84801    6.11712
rtf                             0.62033    5.91495
cpu_pct                       191.35217   84.38669
peak_rss_MiB                 1113.60938  400.97656
forward_error_m                 0.00083    0.00000
lateral_m                       0.00025    0.00000
yaw_error_rad                   0.00765    0.00000
echo_ms                         7.57664        NaN
wheel_samples                 150.00000        NaN
wheel_mae_m                     0.14783        NaN
max_delay_s                     0.00000        NaN
delayed                         0.00000        NaN
max_skew_s                      0.00000        NaN
max_dt_error_s                  0.00000        NaN
missing_odom                    0.00000        NaN
missing_scan                    0.00000        NaN
geometric_contact               0.00000    0.00000
geometric_follower_target       0.00000    0.00000
geometric_follower_object       0.00000    0.00000
geometric_target_object         0.00000    0.00000
geometric_follower_boundary     0.00000    0.00000
geometric_target_boundary       0.00000    0.00000
min_all_clearance               0.12504    0.19396
within_1cm                      0.00000    0.00000
positive_gap_under_1cm          0.00000    0.00000

```

## Paired differences

Intervals use 5,000 paired scenario resamples at 95% when at least two pairs exist. Positive means higher in the first condition. Interactions subtract the IR-SIM controller effect from the Gazebo effect. Lower error, collision, latency and resource use are preferable. Intervals are exploratory. Missing endpoints and unsuccessful recovery times have no imputed values.

```

               comparison                      metric  n      delta  lower  upper            finding
Gazebo minus IR hybrid_v5                       steps  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                     skipped  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                     elapsed  1  28.982427    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                        safe  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5               following_pct  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                      failed  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                       mae_m  1   0.048077    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                   collision  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5            follower_contact  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5              target_contact  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                 clearance_m  1   0.096640    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                    boundary  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                      losses  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                 unconfirmed  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                    unstable  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                 reacquire_s  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                    stable_s  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5               interventions  1  -1.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                  unresolved  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                     delta_v  1  -0.008663    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                     delta_w  1  -0.017098    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                inference_ms  1  -0.219296    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5               controller_ms  1  -1.269112    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                         rtf  1  -5.294622    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                     cpu_pct  1 106.965476    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                peak_rss_MiB  1 712.632812    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5             forward_error_m  1   0.000830    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                   lateral_m  1   0.000253    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5               yaw_error_rad  1   0.007645    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                     echo_ms  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5               wheel_samples  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                 wheel_mae_m  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                 max_delay_s  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                     delayed  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                  max_skew_s  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5              max_dt_error_s  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                missing_odom  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                missing_scan  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5           geometric_contact  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5   geometric_follower_target  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5   geometric_follower_object  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5     geometric_target_object  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5 geometric_follower_boundary  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5   geometric_target_boundary  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5           min_all_clearance  1  -0.068918    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5                  within_1cm  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5      positive_gap_under_1cm  1   0.000000    NaN    NaN insufficient pairs

```

## Trajectories

![occlusion-4-F](occlusion-4-F.png)