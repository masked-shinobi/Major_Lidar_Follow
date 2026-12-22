# Simulator transfer smoke

2 of 2 records. 2 safe completions. 0 execution errors. 0 episodes flagged in failures.json.

![Performance](performance.png)

## Episode means

```

sim                   Gazebo         IR
mode               hybrid_v5  hybrid_v5
steps              150.00000  150.00000
skipped              0.00000    0.00000
elapsed             29.00105    5.40445
safe                 1.00000    1.00000
following_pct       38.66667   38.66667
failed               0.00000    0.00000
mae_m                0.36876    0.35975
collision            0.00000    0.00000
follower_contact     0.00000    0.00000
target_contact       0.00000    0.00000
clearance_m          0.45600    0.45452
boundary             0.00000    0.00000
losses               1.00000    1.00000
unconfirmed          0.00000    0.00000
unstable             0.00000    0.00000
reacquire_s          2.20000    2.20000
stable_s             4.40000    4.40000
interventions       28.00000   27.00000
unresolved           0.00000    0.00000
delta_v              0.01745    0.01832
delta_w              0.08375    0.09071
inference_ms         1.15823    1.19347
controller_ms        3.88464    3.88843
rtf                  0.69723    5.88104
cpu_pct            146.97603   50.18491
peak_rss_MiB      1114.45312  401.30469
forward_error_m      0.00063    0.00000
lateral_m            0.00024    0.00000
yaw_error_rad        0.00445    0.00000
max_delay_s          0.00000        NaN
delayed              0.00000        NaN
max_skew_s           0.00000        NaN
max_dt_error_s       0.00000        NaN
missing_odom         0.00000        NaN
missing_scan         0.00000        NaN

```

## Paired differences

Positive means higher in the first condition. Interactions subtract the IR-SIM controller effect from the Gazebo effect. Lower error, collision, latency and resource use are preferable. Intervals are exploratory. Missing endpoints and unsuccessful recovery times have no imputed values.

```

               comparison           metric  n      delta  lower  upper            finding
Gazebo minus IR hybrid_v5            steps  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          skipped  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          elapsed  1  23.596598    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5             safe  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5    following_pct  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5           failed  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5            mae_m  1   0.009013    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5        collision  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5 follower_contact  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5   target_contact  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5      clearance_m  1   0.001476    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5         boundary  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5           losses  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5      unconfirmed  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5         unstable  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5      reacquire_s  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5         stable_s  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5    interventions  1   1.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5       unresolved  1   0.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          delta_v  1  -0.000872    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          delta_w  1  -0.006955    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5     inference_ms  1  -0.035235    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5    controller_ms  1  -0.003795    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5              rtf  1  -5.183815    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          cpu_pct  1  96.791118    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5     peak_rss_MiB  1 713.148438    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5  forward_error_m  1   0.000632    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5        lateral_m  1   0.000238    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5    yaw_error_rad  1   0.004454    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5      max_delay_s  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          delayed  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5       max_skew_s  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5   max_dt_error_s  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5     missing_odom  0        NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5     missing_scan  0        NaN    NaN    NaN insufficient pairs

```

## Trajectories

![occlusion-0](occlusion-0.png)