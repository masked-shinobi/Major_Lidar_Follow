# Simulator transfer smoke

2 of 2 records. 1 safe completions. 1 execution errors. 1 episodes flagged in failures.json.

![Performance](performance.png)

## Episode means

```

sim                  Gazebo         IR
mode              hybrid_v5  hybrid_v5
steps               0.00000  150.00000
skipped           150.00000    0.00000
elapsed             8.85185    4.62251
safe                0.00000    1.00000
following_pct       0.00000   38.66667
failed              1.00000    0.00000
mae_m                   NaN    0.35975
collision               NaN    0.00000
follower_contact        NaN    0.00000
target_contact          NaN    0.00000
clearance_m             NaN    0.45452
boundary                NaN    0.00000
losses                  NaN    1.00000
unconfirmed             NaN    0.00000
unstable                NaN    0.00000
reacquire_s             NaN    2.20000
stable_s                NaN    4.40000
interventions           NaN   27.00000
unresolved              NaN    0.00000
delta_v                 NaN    0.01832
delta_w                 NaN    0.09071
inference_ms            NaN    1.21756
controller_ms           NaN    3.86285
rtf                     NaN    8.99470
cpu_pct                 NaN   86.34916
peak_rss_MiB            NaN  401.80859
forward_error_m         NaN    0.00000
lateral_m               NaN    0.00000
yaw_error_rad           NaN    0.00000

```

## Paired differences

Positive means higher in the first condition. Interactions subtract the IR-SIM controller effect from the Gazebo effect. Lower error, collision, latency and resource use are preferable. Intervals are exploratory. Missing endpoints and unsuccessful recovery times have no imputed values.

```

               comparison           metric  n       delta  lower  upper            finding
Gazebo minus IR hybrid_v5            steps  1 -150.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          skipped  1  150.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          elapsed  1    4.229348    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5             safe  1   -1.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5    following_pct  1  -38.666667    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5           failed  1    1.000000    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5            mae_m  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5        collision  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5 follower_contact  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5   target_contact  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5      clearance_m  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5         boundary  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5           losses  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5      unconfirmed  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5         unstable  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5      reacquire_s  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5         stable_s  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5    interventions  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5       unresolved  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          delta_v  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          delta_w  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5     inference_ms  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5    controller_ms  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5              rtf  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5          cpu_pct  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5     peak_rss_MiB  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5  forward_error_m  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5        lateral_m  0         NaN    NaN    NaN insufficient pairs
Gazebo minus IR hybrid_v5    yaw_error_rad  0         NaN    NaN    NaN insufficient pairs

```

## Trajectories

![occlusion-0](occlusion-0.png)