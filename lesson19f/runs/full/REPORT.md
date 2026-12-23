# Simulator transfer full

240 of 240 records. 238 safe completions. 0 execution errors. 65 episodes flagged in failures.json.

Interrupted attempts preserved separately (0) 

![Performance](performance.png)

## Episode means

```

sim                               Gazebo                                                IR                                   
mode                        classical_v4 classical_v5   hybrid_v4   hybrid_v5 classical_v4 classical_v5  hybrid_v4  hybrid_v5
steps                          150.00000    150.00000   148.80000   148.80000    150.00000    150.00000  150.00000  150.00000
skipped                          0.00000      0.00000     1.20000     1.20000      0.00000      0.00000    0.00000    0.00000
elapsed                         24.70859     24.91372    24.77551    24.80732      0.70115      0.72308    0.94373    0.88278
safe                             1.00000      1.00000     0.96667     0.96667      1.00000      1.00000    1.00000    1.00000
following_pct                   15.97778     15.77778    49.75556    47.97778     14.28889     14.06667   50.44444   49.20000
failed                           0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
mae_m                            0.34695      0.37136     0.29153     0.31156      0.32832      0.35009    0.27503    0.31373
collision                        0.00000      0.00000     0.03333     0.03333      0.00000      0.00000    0.00000    0.00000
follower_contact                 0.00000      0.00000     0.03333     0.03333      0.00000      0.00000    0.00000    0.00000
target_contact                   0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
clearance_m                      0.45444      0.45367     0.44230     0.44340      0.48236      0.47882    0.45076    0.45509
boundary                         0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
losses                           0.26667      0.26667     0.26667     0.26667      0.23333      0.23333    0.26667    0.30000
unconfirmed                      0.03333      0.03333     0.03333     0.03333      0.00000      0.00000    0.03333    0.06667
unstable                         0.16667      0.20000     0.06667     0.06667      0.16667      0.20000    0.06667    0.06667
reacquire_s                      2.28571      2.28571     2.24286     2.20000      2.30000      2.30000    2.30000    2.30000
stable_s                         5.65000      6.80000     3.38000     5.36000      5.25000      6.50000    3.52000    4.66000
interventions                   13.80000     17.50000    18.30000    23.43333     14.56667     18.30000   20.30000   25.50000
unresolved                       1.50000      1.46667     1.53333     1.43333      1.76667      1.76667    1.33333    1.40000
delta_v                          0.02386      0.02363     0.02540     0.02398      0.01761      0.01651    0.02145    0.02074
delta_w                          0.10089      0.10248     0.12875     0.12975      0.06966      0.06844    0.12385    0.12600
inference_ms                         NaN          NaN     1.01859     1.02067          NaN          NaN    0.55663    0.55004
controller_ms                    2.10059      2.14186     3.15332     3.27280      1.03618      1.09627    1.74446    1.83092
rtf                              0.69525      0.69848     0.69547     0.69380     22.46166     21.91557   18.55370   18.20526
cpu_pct                        190.65227    189.77693   188.16833   189.89256     78.45986     79.68540   81.73104   82.82311
peak_rss_MiB                  1122.99870   1117.27682  1131.90508  1126.27187    433.22917    434.19974  436.96888  437.22865
forward_error_m                  0.00214      0.00202     0.00148     0.00128      0.00000      0.00000    0.00000    0.00000
lateral_m                        0.00066      0.00057     0.00032     0.00028      0.00000      0.00000    0.00000    0.00000
yaw_error_rad                    0.01022      0.01030     0.00799     0.00741      0.00000      0.00000    0.00000    0.00000
echo_ms                          4.91294      4.87879     4.82515     4.94139          NaN          NaN        NaN        NaN
wheel_samples                  150.00000    150.00000   148.80000   148.80000          NaN          NaN        NaN        NaN
wheel_mae_m                      0.24367      0.24068     0.22291     0.20339          NaN          NaN        NaN        NaN
max_delay_s                      0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
delayed                          0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
max_skew_s                       0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
max_dt_error_s                   0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
missing_odom                     0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
missing_scan                     0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
geometric_contact                0.00000      0.00000     0.03333     0.03333      0.00000      0.00000    0.00000    0.00000
geometric_follower_target        0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
geometric_follower_object        0.00000      0.00000     0.03333     0.03333      0.00000      0.00000    0.00000    0.00000
geometric_target_object          0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
geometric_follower_boundary      0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
geometric_target_boundary        0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
min_all_clearance                0.41454      0.41457     0.38522     0.38481      0.41255      0.41201    0.39096    0.39120
within_1cm                       0.00000      0.00000     0.03333     0.03333      0.03333      0.03333    0.00000    0.00000
positive_gap_under_1cm           0.00000      0.00000     0.03333     0.03333      0.03333      0.03333    0.00000    0.00000

```

## Paired differences

Intervals use 5,000 paired scenario resamples at 95% when at least two pairs exist. Positive means higher in the first condition. Interactions subtract the IR-SIM controller effect from the Gazebo effect. Lower error, collision, latency and resource use are preferable. Intervals are exploratory. Missing endpoints and unsuccessful recovery times have no imputed values.

```

                                 comparison                      metric  n      delta      lower      upper            finding
               Gazebo minus IR classical_v4                       steps 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4                     skipped 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4                     elapsed 30  24.007447  23.817557  24.199002             higher
               Gazebo minus IR classical_v4                        safe 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4               following_pct 30   1.688889  -0.555556   4.311667       inconclusive
               Gazebo minus IR classical_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4                       mae_m 30   0.018633  -0.002894   0.051912       inconclusive
               Gazebo minus IR classical_v4                   collision 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4                 clearance_m 30  -0.027913  -0.069713   0.010414       inconclusive
               Gazebo minus IR classical_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4                      losses 30   0.033333   0.000000   0.100000       inconclusive
               Gazebo minus IR classical_v4                 unconfirmed 30   0.033333   0.000000   0.100000       inconclusive
               Gazebo minus IR classical_v4                    unstable 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4                 reacquire_s  7  -0.014286  -0.128571   0.085714       inconclusive
               Gazebo minus IR classical_v4                    stable_s  2   0.400000   0.300000   0.500000             higher
               Gazebo minus IR classical_v4               interventions 30  -0.766667  -3.466667   1.700833       inconclusive
               Gazebo minus IR classical_v4                  unresolved 30  -0.266667  -1.566667   0.666667       inconclusive
               Gazebo minus IR classical_v4                     delta_v 30   0.006246   0.001740   0.011663             higher
               Gazebo minus IR classical_v4                     delta_w 30   0.031228   0.010755   0.054380             higher
               Gazebo minus IR classical_v4                inference_ms  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4               controller_ms 30   1.064403   0.935070   1.211035             higher
               Gazebo minus IR classical_v4                         rtf 30 -21.766415 -22.533148 -21.000889              lower
               Gazebo minus IR classical_v4                     cpu_pct 30 112.192406 109.953906 114.492108             higher
               Gazebo minus IR classical_v4                peak_rss_MiB 30 689.769531 677.286803 697.060042             higher
               Gazebo minus IR classical_v4             forward_error_m 30   0.002137   0.001130   0.003332             higher
               Gazebo minus IR classical_v4                   lateral_m 30   0.000656   0.000321   0.001092             higher
               Gazebo minus IR classical_v4               yaw_error_rad 30   0.010221   0.005799   0.015151             higher
               Gazebo minus IR classical_v4                     echo_ms  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4               wheel_samples  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4                     delayed  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4                missing_odom  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4                missing_scan  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4           min_all_clearance 30   0.001986  -0.031184   0.031450       inconclusive
               Gazebo minus IR classical_v4                  within_1cm 30  -0.033333  -0.100000   0.000000       inconclusive
               Gazebo minus IR classical_v4      positive_gap_under_1cm 30  -0.033333  -0.100000   0.000000       inconclusive
               Gazebo minus IR classical_v5                       steps 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5                     skipped 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5                     elapsed 30  24.190645  23.832925  24.660039             higher
               Gazebo minus IR classical_v5                        safe 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5               following_pct 30   1.711111  -0.488889   4.355556       inconclusive
               Gazebo minus IR classical_v5                      failed 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5                       mae_m 30   0.021262  -0.000859   0.052377       inconclusive
               Gazebo minus IR classical_v5                   collision 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5              target_contact 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5                 clearance_m 30  -0.025146  -0.065828   0.013243       inconclusive
               Gazebo minus IR classical_v5                    boundary 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5                      losses 30   0.033333   0.000000   0.100000       inconclusive
               Gazebo minus IR classical_v5                 unconfirmed 30   0.033333   0.000000   0.100000       inconclusive
               Gazebo minus IR classical_v5                    unstable 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5                 reacquire_s  7  -0.014286  -0.128571   0.085714       inconclusive
               Gazebo minus IR classical_v5                    stable_s  1   0.300000        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5               interventions 30  -0.800000  -3.533333   1.766667       inconclusive
               Gazebo minus IR classical_v5                  unresolved 30  -0.300000  -1.633333   0.600000       inconclusive
               Gazebo minus IR classical_v5                     delta_v 30   0.007115   0.002529   0.012500             higher
               Gazebo minus IR classical_v5                     delta_w 30   0.034045   0.013514   0.055964             higher
               Gazebo minus IR classical_v5                inference_ms  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5               controller_ms 30   1.045585   0.927475   1.179776             higher
               Gazebo minus IR classical_v5                         rtf 30 -21.217093 -22.116522 -20.336841              lower
               Gazebo minus IR classical_v5                     cpu_pct 30 110.091536 107.808819 112.383377             higher
               Gazebo minus IR classical_v5                peak_rss_MiB 30 683.077083 665.487884 694.836081             higher
               Gazebo minus IR classical_v5             forward_error_m 30   0.002018   0.001074   0.003204             higher
               Gazebo minus IR classical_v5                   lateral_m 30   0.000574   0.000271   0.000977             higher
               Gazebo minus IR classical_v5               yaw_error_rad 30   0.010304   0.005941   0.015258             higher
               Gazebo minus IR classical_v5                     echo_ms  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5               wheel_samples  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5                     delayed  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5                missing_odom  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5                missing_scan  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5           min_all_clearance 30   0.002562  -0.029081   0.032446       inconclusive
               Gazebo minus IR classical_v5                  within_1cm 30  -0.033333  -0.100000   0.000000       inconclusive
               Gazebo minus IR classical_v5      positive_gap_under_1cm 30  -0.033333  -0.100000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4                       steps 30  -1.200000  -3.600000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4                     skipped 30   1.200000   0.000000   3.600000       inconclusive
                  Gazebo minus IR hybrid_v4                     elapsed 30  23.831772  23.251244  24.427520             higher
                  Gazebo minus IR hybrid_v4                        safe 30  -0.033333  -0.100000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4               following_pct 30  -0.688889  -2.466667   1.089444       inconclusive
                  Gazebo minus IR hybrid_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4                       mae_m 30   0.016507  -0.010491   0.057528       inconclusive
                  Gazebo minus IR hybrid_v4                   collision 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v4            follower_contact 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4                 clearance_m 30  -0.008468  -0.038660   0.016479       inconclusive
                  Gazebo minus IR hybrid_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4                      losses 30   0.000000  -0.100000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v4                 unconfirmed 30   0.000000  -0.100000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v4                    unstable 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4                 reacquire_s  7  -0.057143  -0.142857   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4                    stable_s  5  -0.140000  -0.580000   0.320000       inconclusive
                  Gazebo minus IR hybrid_v4               interventions 30  -2.000000  -4.767500   0.600833       inconclusive
                  Gazebo minus IR hybrid_v4                  unresolved 30   0.200000  -0.333333   1.000000       inconclusive
                  Gazebo minus IR hybrid_v4                     delta_v 30   0.003948   0.000382   0.008028             higher
                  Gazebo minus IR hybrid_v4                     delta_w 30   0.004905  -0.017265   0.027188       inconclusive
                  Gazebo minus IR hybrid_v4                inference_ms 30   0.461968   0.400308   0.517812             higher
                  Gazebo minus IR hybrid_v4               controller_ms 30   1.408867   1.236855   1.576584             higher
                  Gazebo minus IR hybrid_v4                         rtf 30 -17.858231 -18.628161 -17.051593              lower
                  Gazebo minus IR hybrid_v4                     cpu_pct 30 106.437285 103.355780 109.377062             higher
                  Gazebo minus IR hybrid_v4                peak_rss_MiB 30 694.936198 694.796611 695.111081             higher
                  Gazebo minus IR hybrid_v4             forward_error_m 30   0.001478   0.000880   0.002174             higher
                  Gazebo minus IR hybrid_v4                   lateral_m 30   0.000323   0.000206   0.000464             higher
                  Gazebo minus IR hybrid_v4               yaw_error_rad 30   0.007993   0.005030   0.011386             higher
                  Gazebo minus IR hybrid_v4                     echo_ms  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4               wheel_samples  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4                     delayed  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4                missing_odom  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4                missing_scan  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4           geometric_contact 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4   geometric_follower_object 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4           min_all_clearance 30  -0.005741  -0.032178   0.015751       inconclusive
                  Gazebo minus IR hybrid_v4                  within_1cm 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v4      positive_gap_under_1cm 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v5                       steps 30  -1.200000  -3.600000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5                     skipped 30   1.200000   0.000000   3.600000       inconclusive
                  Gazebo minus IR hybrid_v5                     elapsed 30  23.924538  23.434476  24.440866             higher
                  Gazebo minus IR hybrid_v5                        safe 30  -0.033333  -0.100000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5               following_pct 30  -1.222222  -3.288889   0.822222       inconclusive
                  Gazebo minus IR hybrid_v5                      failed 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5                       mae_m 30  -0.002169  -0.016621   0.009232       inconclusive
                  Gazebo minus IR hybrid_v5                   collision 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v5            follower_contact 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v5              target_contact 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5                 clearance_m 30  -0.011682  -0.041263   0.012580       inconclusive
                  Gazebo minus IR hybrid_v5                    boundary 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5                      losses 30  -0.033333  -0.100000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5                 unconfirmed 30  -0.033333  -0.100000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5                    unstable 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5                 reacquire_s  7  -0.100000  -0.228571   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5                    stable_s  5   0.700000  -0.140000   1.860000       inconclusive
                  Gazebo minus IR hybrid_v5               interventions 30  -2.066667  -4.433333   0.166667       inconclusive
                  Gazebo minus IR hybrid_v5                  unresolved 30   0.033333  -0.633333   0.900000       inconclusive
                  Gazebo minus IR hybrid_v5                     delta_v 30   0.003242  -0.000033   0.007210       inconclusive
                  Gazebo minus IR hybrid_v5                     delta_w 30   0.003753  -0.017618   0.024408       inconclusive
                  Gazebo minus IR hybrid_v5                inference_ms 30   0.470628   0.431441   0.513348             higher
                  Gazebo minus IR hybrid_v5               controller_ms 30   1.441879   1.310905   1.575801             higher
                  Gazebo minus IR hybrid_v5                         rtf 30 -17.511463 -18.410198 -16.468175              lower
                  Gazebo minus IR hybrid_v5                     cpu_pct 30 107.069446 104.648881 109.751590             higher
                  Gazebo minus IR hybrid_v5                peak_rss_MiB 30 689.043229 677.272523 694.979557             higher
                  Gazebo minus IR hybrid_v5             forward_error_m 30   0.001280   0.000742   0.001930             higher
                  Gazebo minus IR hybrid_v5                   lateral_m 30   0.000283   0.000199   0.000384             higher
                  Gazebo minus IR hybrid_v5               yaw_error_rad 30   0.007407   0.004627   0.010635             higher
                  Gazebo minus IR hybrid_v5                     echo_ms  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5               wheel_samples  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5                     delayed  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5                missing_odom  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5                missing_scan  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5           geometric_contact 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v5   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5   geometric_follower_object 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v5     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5           min_all_clearance 30  -0.006391  -0.033571   0.015676       inconclusive
                  Gazebo minus IR hybrid_v5                  within_1cm 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v5      positive_gap_under_1cm 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                       steps 30  -1.200000  -3.600000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                     skipped 30   1.200000   0.000000   3.600000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                     elapsed 30   0.066913  -0.400195   0.549027       inconclusive
        Gazebo hybrid_v4 minus classical_v4                        safe 30  -0.033333  -0.100000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4               following_pct 30  33.777778  23.400000  44.356111             higher
        Gazebo hybrid_v4 minus classical_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                       mae_m 30  -0.055423  -0.100460  -0.002205              lower
        Gazebo hybrid_v4 minus classical_v4                   collision 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v4 minus classical_v4            follower_contact 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v4 minus classical_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                 clearance_m 30  -0.012149  -0.049443   0.030729       inconclusive
        Gazebo hybrid_v4 minus classical_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                      losses 30   0.000000  -0.100000   0.100000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                 unconfirmed 30   0.000000  -0.100000   0.100000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                    unstable 30  -0.100000  -0.233333   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                 reacquire_s  7  -0.042857  -0.128571   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                    stable_s  2  -2.400000  -3.200000  -1.600000              lower
        Gazebo hybrid_v4 minus classical_v4               interventions 30   4.500000   2.433333   6.633333             higher
        Gazebo hybrid_v4 minus classical_v4                  unresolved 30   0.033333  -0.700000   0.866667       inconclusive
        Gazebo hybrid_v4 minus classical_v4                     delta_v 30   0.001544  -0.003706   0.007072       inconclusive
        Gazebo hybrid_v4 minus classical_v4                     delta_w 30   0.027859  -0.000887   0.060084       inconclusive
        Gazebo hybrid_v4 minus classical_v4                inference_ms  0        NaN        NaN        NaN insufficient pairs
        Gazebo hybrid_v4 minus classical_v4               controller_ms 30   1.052737   0.936365   1.177631             higher
        Gazebo hybrid_v4 minus classical_v4                         rtf 30   0.000223  -0.004191   0.004576       inconclusive
        Gazebo hybrid_v4 minus classical_v4                     cpu_pct 30  -2.483941  -4.655551  -0.117985              lower
        Gazebo hybrid_v4 minus classical_v4                peak_rss_MiB 30   8.906380   0.340749  23.297982             higher
        Gazebo hybrid_v4 minus classical_v4             forward_error_m 30  -0.000660  -0.001653   0.000164       inconclusive
        Gazebo hybrid_v4 minus classical_v4                   lateral_m 30  -0.000332  -0.000702  -0.000030              lower
        Gazebo hybrid_v4 minus classical_v4               yaw_error_rad 30  -0.002228  -0.007170   0.002342       inconclusive
        Gazebo hybrid_v4 minus classical_v4                     echo_ms 30  -0.087793  -0.287995   0.130559       inconclusive
        Gazebo hybrid_v4 minus classical_v4               wheel_samples 30  -1.200000  -3.600000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                 wheel_mae_m 30  -0.020759  -0.120266   0.057847       inconclusive
        Gazebo hybrid_v4 minus classical_v4                 max_delay_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                     delayed 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                  max_skew_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4              max_dt_error_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                missing_odom 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4                missing_scan 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4           geometric_contact 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v4 minus classical_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4   geometric_follower_object 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v4 minus classical_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4           min_all_clearance 30  -0.029322  -0.057737   0.002854       inconclusive
        Gazebo hybrid_v4 minus classical_v4                  within_1cm 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v4 minus classical_v4      positive_gap_under_1cm 30   0.033333   0.000000   0.100000       inconclusive
            IR hybrid_v4 minus classical_v4                       steps 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4                     skipped 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4                     elapsed 30   0.242588   0.111765   0.467007             higher
            IR hybrid_v4 minus classical_v4                        safe 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4               following_pct 30  36.155556  25.888333  46.556111             higher
            IR hybrid_v4 minus classical_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4                       mae_m 30  -0.053296  -0.068852  -0.030574              lower
            IR hybrid_v4 minus classical_v4                   collision 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4                 clearance_m 30  -0.031593  -0.051749  -0.009604              lower
            IR hybrid_v4 minus classical_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4                      losses 30   0.033333   0.000000   0.100000       inconclusive
            IR hybrid_v4 minus classical_v4                 unconfirmed 30   0.033333   0.000000   0.100000       inconclusive
            IR hybrid_v4 minus classical_v4                    unstable 30  -0.100000  -0.233333   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4                 reacquire_s  7   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4                    stable_s  2  -1.300000  -2.400000  -0.200000              lower
            IR hybrid_v4 minus classical_v4               interventions 30   5.733333   3.765833   7.833333             higher
            IR hybrid_v4 minus classical_v4                  unresolved 30  -0.433333  -1.600000   0.233333       inconclusive
            IR hybrid_v4 minus classical_v4                     delta_v 30   0.003841   0.001467   0.006262             higher
            IR hybrid_v4 minus classical_v4                     delta_w 30   0.054182   0.026413   0.083548             higher
            IR hybrid_v4 minus classical_v4                inference_ms  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4               controller_ms 30   0.708274   0.598019   0.838980             higher
            IR hybrid_v4 minus classical_v4                         rtf 30  -3.907961  -4.874277  -2.982318              lower
            IR hybrid_v4 minus classical_v4                     cpu_pct 30   3.271180   1.838960   4.803925             higher
            IR hybrid_v4 minus classical_v4                peak_rss_MiB 30   3.739714   0.366012  10.434251             higher
            IR hybrid_v4 minus classical_v4             forward_error_m 30   0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4                   lateral_m 30  -0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4               yaw_error_rad 30   0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4                     echo_ms  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4               wheel_samples  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4                     delayed  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4                missing_odom  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4                missing_scan  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4           min_all_clearance 30  -0.021595  -0.038920  -0.003768              lower
            IR hybrid_v4 minus classical_v4                  within_1cm 30  -0.033333  -0.100000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4      positive_gap_under_1cm 30  -0.033333  -0.100000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4                       steps 30  -1.200000  -3.600000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4                     skipped 30   1.200000   0.000000   3.600000       inconclusive
   interaction hybrid_v4 minus classical_v4                     elapsed 30  -0.175675  -0.723683   0.370117       inconclusive
   interaction hybrid_v4 minus classical_v4                        safe 30  -0.033333  -0.100000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4               following_pct 30  -2.377778  -5.244444   0.422778       inconclusive
   interaction hybrid_v4 minus classical_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4                       mae_m 30  -0.002126  -0.045999   0.046455       inconclusive
   interaction hybrid_v4 minus classical_v4                   collision 30   0.033333   0.000000   0.100000       inconclusive
   interaction hybrid_v4 minus classical_v4            follower_contact 30   0.033333   0.000000   0.100000       inconclusive
   interaction hybrid_v4 minus classical_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4                 clearance_m 30   0.019445  -0.017280   0.058762       inconclusive
   interaction hybrid_v4 minus classical_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4                      losses 30  -0.033333  -0.166667   0.066667       inconclusive
   interaction hybrid_v4 minus classical_v4                 unconfirmed 30  -0.033333  -0.166667   0.066667       inconclusive
   interaction hybrid_v4 minus classical_v4                    unstable 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4                 reacquire_s  7  -0.042857  -0.128571   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4                    stable_s  2  -1.100000  -1.400000  -0.800000              lower
   interaction hybrid_v4 minus classical_v4               interventions 30  -1.233333  -4.133333   1.266667       inconclusive
   interaction hybrid_v4 minus classical_v4                  unresolved 30   0.466667  -0.666667   1.900000       inconclusive
   interaction hybrid_v4 minus classical_v4                     delta_v 30  -0.002297  -0.008184   0.003257       inconclusive
   interaction hybrid_v4 minus classical_v4                     delta_w 30  -0.026323  -0.057072   0.001169       inconclusive
   interaction hybrid_v4 minus classical_v4                inference_ms  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4               controller_ms 30   0.344463   0.188560   0.495083             higher
   interaction hybrid_v4 minus classical_v4                         rtf 30   3.908183   2.963238   4.865161             higher
   interaction hybrid_v4 minus classical_v4                     cpu_pct 30  -5.755121  -8.389613  -3.019641              lower
   interaction hybrid_v4 minus classical_v4                peak_rss_MiB 30   5.166667  -2.002507  17.587969       inconclusive
   interaction hybrid_v4 minus classical_v4             forward_error_m 30  -0.000660  -0.001627   0.000170       inconclusive
   interaction hybrid_v4 minus classical_v4                   lateral_m 30  -0.000332  -0.000695  -0.000038              lower
   interaction hybrid_v4 minus classical_v4               yaw_error_rad 30  -0.002228  -0.007271   0.002323       inconclusive
   interaction hybrid_v4 minus classical_v4                     echo_ms  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4               wheel_samples  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4                     delayed  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4                missing_odom  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4                missing_scan  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4           geometric_contact 30   0.033333   0.000000   0.100000       inconclusive
   interaction hybrid_v4 minus classical_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4   geometric_follower_object 30   0.033333   0.000000   0.100000       inconclusive
   interaction hybrid_v4 minus classical_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4           min_all_clearance 30  -0.007727  -0.036848   0.022723       inconclusive
   interaction hybrid_v4 minus classical_v4                  within_1cm 30   0.066667   0.000000   0.166667       inconclusive
   interaction hybrid_v4 minus classical_v4      positive_gap_under_1cm 30   0.066667   0.000000   0.166667       inconclusive
        Gazebo hybrid_v5 minus classical_v5                       steps 30  -1.200000  -3.600000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                     skipped 30   1.200000   0.000000   3.600000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                     elapsed 30  -0.106407  -0.699625   0.476261       inconclusive
        Gazebo hybrid_v5 minus classical_v5                        safe 30  -0.033333  -0.100000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5               following_pct 30  32.200000  22.333333  42.777778             higher
        Gazebo hybrid_v5 minus classical_v5                      failed 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                       mae_m 30  -0.059793  -0.106947  -0.011684              lower
        Gazebo hybrid_v5 minus classical_v5                   collision 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v5 minus classical_v5            follower_contact 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v5 minus classical_v5              target_contact 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                 clearance_m 30  -0.010267  -0.052784   0.037317       inconclusive
        Gazebo hybrid_v5 minus classical_v5                    boundary 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                      losses 30   0.000000  -0.100000   0.100000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                 unconfirmed 30   0.000000  -0.100000   0.100000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                    unstable 30  -0.133333  -0.266667  -0.033333              lower
        Gazebo hybrid_v5 minus classical_v5                 reacquire_s  7  -0.085714  -0.257143   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                    stable_s  1  -3.200000        NaN        NaN insufficient pairs
        Gazebo hybrid_v5 minus classical_v5               interventions 30   5.933333   3.066667   9.133333             higher
        Gazebo hybrid_v5 minus classical_v5                  unresolved 30  -0.033333  -1.000000   0.900000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                     delta_v 30   0.000355  -0.004778   0.006014       inconclusive
        Gazebo hybrid_v5 minus classical_v5                     delta_w 30   0.027268  -0.002119   0.058938       inconclusive
        Gazebo hybrid_v5 minus classical_v5                inference_ms  0        NaN        NaN        NaN insufficient pairs
        Gazebo hybrid_v5 minus classical_v5               controller_ms 30   1.130946   0.965100   1.312145             higher
        Gazebo hybrid_v5 minus classical_v5                         rtf 30  -0.004681  -0.010425   0.000272       inconclusive
        Gazebo hybrid_v5 minus classical_v5                     cpu_pct 30   0.115628  -2.132154   3.115521       inconclusive
        Gazebo hybrid_v5 minus classical_v5                peak_rss_MiB 30   8.995052 -11.234382  29.803337       inconclusive
        Gazebo hybrid_v5 minus classical_v5             forward_error_m 30  -0.000738  -0.001681   0.000057       inconclusive
        Gazebo hybrid_v5 minus classical_v5                   lateral_m 30  -0.000291  -0.000662  -0.000006              lower
        Gazebo hybrid_v5 minus classical_v5               yaw_error_rad 30  -0.002897  -0.007495   0.001578       inconclusive
        Gazebo hybrid_v5 minus classical_v5                     echo_ms 30   0.062595  -0.235833   0.434611       inconclusive
        Gazebo hybrid_v5 minus classical_v5               wheel_samples 30  -1.200000  -3.600000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                 wheel_mae_m 30  -0.037298  -0.130825   0.026261       inconclusive
        Gazebo hybrid_v5 minus classical_v5                 max_delay_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                     delayed 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                  max_skew_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5              max_dt_error_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                missing_odom 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5                missing_scan 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5           geometric_contact 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v5 minus classical_v5   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5   geometric_follower_object 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v5 minus classical_v5     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5           min_all_clearance 30  -0.029763  -0.058342   0.004369       inconclusive
        Gazebo hybrid_v5 minus classical_v5                  within_1cm 30   0.033333   0.000000   0.100000       inconclusive
        Gazebo hybrid_v5 minus classical_v5      positive_gap_under_1cm 30   0.033333   0.000000   0.100000       inconclusive
            IR hybrid_v5 minus classical_v5                       steps 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5                     skipped 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5                     elapsed 30   0.159700   0.099105   0.239580             higher
            IR hybrid_v5 minus classical_v5                        safe 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5               following_pct 30  35.133333  25.022222  45.622222             higher
            IR hybrid_v5 minus classical_v5                      failed 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5                       mae_m 30  -0.036362  -0.064774   0.003601       inconclusive
            IR hybrid_v5 minus classical_v5                   collision 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5              target_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5                 clearance_m 30  -0.023731  -0.051036   0.009933       inconclusive
            IR hybrid_v5 minus classical_v5                    boundary 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5                      losses 30   0.066667   0.000000   0.166667       inconclusive
            IR hybrid_v5 minus classical_v5                 unconfirmed 30   0.066667   0.000000   0.166667       inconclusive
            IR hybrid_v5 minus classical_v5                    unstable 30  -0.133333  -0.266667  -0.033333              lower
            IR hybrid_v5 minus classical_v5                 reacquire_s  7   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5                    stable_s  1  -2.400000        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5               interventions 30   7.200000   4.200000  11.266667             higher
            IR hybrid_v5 minus classical_v5                  unresolved 30  -0.366667  -1.600000   0.366667       inconclusive
            IR hybrid_v5 minus classical_v5                     delta_v 30   0.004227   0.001886   0.006543             higher
            IR hybrid_v5 minus classical_v5                     delta_w 30   0.057560   0.030874   0.086943             higher
            IR hybrid_v5 minus classical_v5                inference_ms  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5               controller_ms 30   0.734652   0.584049   0.939175             higher
            IR hybrid_v5 minus classical_v5                         rtf 30  -3.710311  -4.867099  -2.687112              lower
            IR hybrid_v5 minus classical_v5                     cpu_pct 30   3.137719   1.683847   4.659720             higher
            IR hybrid_v5 minus classical_v5                peak_rss_MiB 30   3.028906   0.346354   8.323441             higher
            IR hybrid_v5 minus classical_v5             forward_error_m 30   0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5                   lateral_m 30  -0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5               yaw_error_rad 30   0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5                     echo_ms  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5               wheel_samples  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5                     delayed  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5                missing_odom  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5                missing_scan  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5           min_all_clearance 30  -0.020810  -0.037909  -0.002957              lower
            IR hybrid_v5 minus classical_v5                  within_1cm 30  -0.033333  -0.100000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5      positive_gap_under_1cm 30  -0.033333  -0.100000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5                       steps 30  -1.200000  -3.600000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5                     skipped 30   1.200000   0.000000   3.600000       inconclusive
   interaction hybrid_v5 minus classical_v5                     elapsed 30  -0.266107  -0.884186   0.361026       inconclusive
   interaction hybrid_v5 minus classical_v5                        safe 30  -0.033333  -0.100000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5               following_pct 30  -2.933333  -5.911111  -0.043889              lower
   interaction hybrid_v5 minus classical_v5                      failed 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5                       mae_m 30  -0.023431  -0.061108   0.002440       inconclusive
   interaction hybrid_v5 minus classical_v5                   collision 30   0.033333   0.000000   0.100000       inconclusive
   interaction hybrid_v5 minus classical_v5            follower_contact 30   0.033333   0.000000   0.100000       inconclusive
   interaction hybrid_v5 minus classical_v5              target_contact 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5                 clearance_m 30   0.013464  -0.020932   0.051729       inconclusive
   interaction hybrid_v5 minus classical_v5                    boundary 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5                      losses 30  -0.066667  -0.166667   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5                 unconfirmed 30  -0.066667  -0.166667   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5                    unstable 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5                 reacquire_s  7  -0.085714  -0.257143   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5                    stable_s  1  -0.800000        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5               interventions 30  -1.266667  -3.533333   1.100000       inconclusive
   interaction hybrid_v5 minus classical_v5                  unresolved 30   0.333333  -0.900000   1.866667       inconclusive
   interaction hybrid_v5 minus classical_v5                     delta_v 30  -0.003872  -0.009622   0.001813       inconclusive
   interaction hybrid_v5 minus classical_v5                     delta_w 30  -0.030293  -0.058880  -0.005083              lower
   interaction hybrid_v5 minus classical_v5                inference_ms  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5               controller_ms 30   0.396294   0.212879   0.563562             higher
   interaction hybrid_v5 minus classical_v5                         rtf 30   3.705630   2.685832   4.824351             higher
   interaction hybrid_v5 minus classical_v5                     cpu_pct 30  -3.022091  -5.210819  -0.579154              lower
   interaction hybrid_v5 minus classical_v5                peak_rss_MiB 30   5.966146 -11.636390  29.250827       inconclusive
   interaction hybrid_v5 minus classical_v5             forward_error_m 30  -0.000738  -0.001651   0.000086       inconclusive
   interaction hybrid_v5 minus classical_v5                   lateral_m 30  -0.000291  -0.000659  -0.000006              lower
   interaction hybrid_v5 minus classical_v5               yaw_error_rad 30  -0.002897  -0.007349   0.001462       inconclusive
   interaction hybrid_v5 minus classical_v5                     echo_ms  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5               wheel_samples  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5                     delayed  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5                missing_odom  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5                missing_scan  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5           geometric_contact 30   0.033333   0.000000   0.100000       inconclusive
   interaction hybrid_v5 minus classical_v5   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5   geometric_follower_object 30   0.033333   0.000000   0.100000       inconclusive
   interaction hybrid_v5 minus classical_v5     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5           min_all_clearance 30  -0.008954  -0.038423   0.021902       inconclusive
   interaction hybrid_v5 minus classical_v5                  within_1cm 30   0.066667   0.000000   0.166667       inconclusive
   interaction hybrid_v5 minus classical_v5      positive_gap_under_1cm 30   0.066667   0.000000   0.166667       inconclusive
     Gazebo classical_v5 minus classical_v4                       steps 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                     skipped 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                     elapsed 30   0.205130  -0.107510   0.610510       inconclusive
     Gazebo classical_v5 minus classical_v4                        safe 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4               following_pct 30  -0.200000  -0.555556   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                       mae_m 30   0.024402   0.005979   0.047186             higher
     Gazebo classical_v5 minus classical_v4                   collision 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                 clearance_m 30  -0.000774  -0.006242   0.004657       inconclusive
     Gazebo classical_v5 minus classical_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                      losses 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                 unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                    unstable 30   0.033333   0.000000   0.100000       inconclusive
     Gazebo classical_v5 minus classical_v4                 reacquire_s  7   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                    stable_s  1   0.000000        NaN        NaN insufficient pairs
     Gazebo classical_v5 minus classical_v4               interventions 30   3.700000   0.966667   6.866667             higher
     Gazebo classical_v5 minus classical_v4                  unresolved 30  -0.033333  -0.100000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                     delta_v 30  -0.000230  -0.001337   0.000984       inconclusive
     Gazebo classical_v5 minus classical_v4                     delta_w 30   0.001590  -0.000881   0.004619       inconclusive
     Gazebo classical_v5 minus classical_v4                inference_ms  0        NaN        NaN        NaN insufficient pairs
     Gazebo classical_v5 minus classical_v4               controller_ms 30   0.041271  -0.036252   0.113672       inconclusive
     Gazebo classical_v5 minus classical_v4                         rtf 30   0.003235  -0.000860   0.007536       inconclusive
     Gazebo classical_v5 minus classical_v4                     cpu_pct 30  -0.875339  -2.793024   0.984953       inconclusive
     Gazebo classical_v5 minus classical_v4                peak_rss_MiB 30  -5.721875 -23.443330  11.911725       inconclusive
     Gazebo classical_v5 minus classical_v4             forward_error_m 30  -0.000119  -0.000377   0.000045       inconclusive
     Gazebo classical_v5 minus classical_v4                   lateral_m 30  -0.000081  -0.000266   0.000017       inconclusive
     Gazebo classical_v5 minus classical_v4               yaw_error_rad 30   0.000082  -0.000398   0.000542       inconclusive
     Gazebo classical_v5 minus classical_v4                     echo_ms 30  -0.034151  -0.200542   0.132556       inconclusive
     Gazebo classical_v5 minus classical_v4               wheel_samples 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                 wheel_mae_m 30  -0.002989  -0.006120  -0.000484              lower
     Gazebo classical_v5 minus classical_v4                 max_delay_s 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                     delayed 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                  max_skew_s 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4              max_dt_error_s 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                missing_odom 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4                missing_scan 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4           min_all_clearance 30   0.000036  -0.000028   0.000139       inconclusive
     Gazebo classical_v5 minus classical_v4                  within_1cm 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4      positive_gap_under_1cm 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                       steps 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                     skipped 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                     elapsed 30   0.021932  -0.009200   0.059251       inconclusive
         IR classical_v5 minus classical_v4                        safe 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4               following_pct 30  -0.222222  -0.666667   0.000000       inconclusive
         IR classical_v5 minus classical_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                       mae_m 30   0.021773   0.005260   0.041853             higher
         IR classical_v5 minus classical_v4                   collision 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                 clearance_m 30  -0.003542  -0.008768   0.000466       inconclusive
         IR classical_v5 minus classical_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                      losses 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                 unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                    unstable 30   0.033333   0.000000   0.100000       inconclusive
         IR classical_v5 minus classical_v4                 reacquire_s  7   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                    stable_s  1   0.000000        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4               interventions 30   3.733333   0.866667   7.233333             higher
         IR classical_v5 minus classical_v4                  unresolved 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                     delta_v 30  -0.001099  -0.002759  -0.000119              lower
         IR classical_v5 minus classical_v4                     delta_w 30  -0.001227  -0.004225   0.001153       inconclusive
         IR classical_v5 minus classical_v4                inference_ms  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4               controller_ms 30   0.060089   0.004092   0.128930             higher
         IR classical_v5 minus classical_v4                         rtf 30  -0.546086  -1.527273   0.307571       inconclusive
         IR classical_v5 minus classical_v4                     cpu_pct 30   1.225531  -0.191923   2.737484       inconclusive
         IR classical_v5 minus classical_v4                peak_rss_MiB 30   0.970573   0.171090   2.533604             higher
         IR classical_v5 minus classical_v4             forward_error_m 30  -0.000000  -0.000000  -0.000000              lower
         IR classical_v5 minus classical_v4                   lateral_m 30  -0.000000  -0.000000  -0.000000              lower
         IR classical_v5 minus classical_v4               yaw_error_rad 30  -0.000000  -0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4                     echo_ms  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4               wheel_samples  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4                     delayed  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4                missing_odom  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4                missing_scan  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4           min_all_clearance 30  -0.000541  -0.001622   0.000000       inconclusive
         IR classical_v5 minus classical_v4                  within_1cm 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4      positive_gap_under_1cm 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                       steps 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                     skipped 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                     elapsed 30   0.183198  -0.154158   0.586459       inconclusive
interaction classical_v5 minus classical_v4                        safe 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4               following_pct 30   0.022222  -0.133333   0.200000       inconclusive
interaction classical_v5 minus classical_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                       mae_m 30   0.002629   0.000671   0.005163             higher
interaction classical_v5 minus classical_v4                   collision 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                 clearance_m 30   0.002767  -0.000620   0.009035       inconclusive
interaction classical_v5 minus classical_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                      losses 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                 unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                    unstable 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                 reacquire_s  7   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                    stable_s  1   0.000000        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4               interventions 30  -0.033333  -0.466667   0.366667       inconclusive
interaction classical_v5 minus classical_v4                  unresolved 30  -0.033333  -0.100000   0.000000       inconclusive
interaction classical_v5 minus classical_v4                     delta_v 30   0.000869  -0.000005   0.002228       inconclusive
interaction classical_v5 minus classical_v4                     delta_w 30   0.002817  -0.000020   0.007706       inconclusive
interaction classical_v5 minus classical_v4                inference_ms  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4               controller_ms 30  -0.018818  -0.114870   0.070760       inconclusive
interaction classical_v5 minus classical_v4                         rtf 30   0.549322  -0.300109   1.527607       inconclusive
interaction classical_v5 minus classical_v4                     cpu_pct 30  -2.100870  -4.304998   0.110303       inconclusive
interaction classical_v5 minus classical_v4                peak_rss_MiB 30  -6.692448 -26.488757  11.595990       inconclusive
interaction classical_v5 minus classical_v4             forward_error_m 30  -0.000119  -0.000374   0.000043       inconclusive
interaction classical_v5 minus classical_v4                   lateral_m 30  -0.000081  -0.000265   0.000017       inconclusive
interaction classical_v5 minus classical_v4               yaw_error_rad 30   0.000082  -0.000406   0.000570       inconclusive
interaction classical_v5 minus classical_v4                     echo_ms  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4               wheel_samples  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4                     delayed  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4                missing_odom  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4                missing_scan  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4           min_all_clearance 30   0.000576  -0.000021   0.001708       inconclusive
interaction classical_v5 minus classical_v4                  within_1cm 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4      positive_gap_under_1cm 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                       steps 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                     skipped 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                     elapsed 30   0.031810  -0.551970   0.598801       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                        safe 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4               following_pct 30  -1.777778  -3.733333  -0.288889              lower
           Gazebo hybrid_v5 minus hybrid_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                       mae_m 30   0.020032   0.001606   0.040811             higher
           Gazebo hybrid_v5 minus hybrid_v4                   collision 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                 clearance_m 30   0.001107  -0.012294   0.018718       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                      losses 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                 unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                    unstable 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                 reacquire_s  7  -0.042857  -0.128571   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                    stable_s  5   1.980000   0.900000   2.920000             higher
           Gazebo hybrid_v5 minus hybrid_v4               interventions 30   5.133333   0.833333  10.600000             higher
           Gazebo hybrid_v5 minus hybrid_v4                  unresolved 30  -0.100000  -0.300000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                     delta_v 30  -0.001418  -0.003516   0.000141       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                     delta_w 30   0.000999  -0.005176   0.007421       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                inference_ms 30   0.002076  -0.047102   0.051337       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4               controller_ms 30   0.119480  -0.035130   0.297570       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                         rtf 30  -0.001668  -0.007701   0.003450       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                     cpu_pct 30   1.724230  -1.404026   6.357400       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                peak_rss_MiB 30  -5.633203 -17.442201   0.350146       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4             forward_error_m 30  -0.000197  -0.000523  -0.000002              lower
           Gazebo hybrid_v5 minus hybrid_v4                   lateral_m 30  -0.000040  -0.000150   0.000021       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4               yaw_error_rad 30  -0.000587  -0.001991   0.000226       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                     echo_ms 30   0.116237  -0.200772   0.519809       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4               wheel_samples 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                 wheel_mae_m 30  -0.019528  -0.057811   0.006720       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                 max_delay_s 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                     delayed 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                  max_skew_s 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4              max_dt_error_s 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                missing_odom 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                missing_scan 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4           min_all_clearance 30  -0.000405  -0.001269   0.000200       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4                  within_1cm 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4      positive_gap_under_1cm 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4                       steps 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4                     skipped 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4                     elapsed 30  -0.060956  -0.298768   0.090645       inconclusive
               IR hybrid_v5 minus hybrid_v4                        safe 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4               following_pct 30  -1.244444  -2.800000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4                       mae_m 30   0.038708   0.007568   0.087851             higher
               IR hybrid_v5 minus hybrid_v4                   collision 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4                 clearance_m 30   0.004321  -0.010765   0.025961       inconclusive
               IR hybrid_v5 minus hybrid_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4                      losses 30   0.033333   0.000000   0.100000       inconclusive
               IR hybrid_v5 minus hybrid_v4                 unconfirmed 30   0.033333   0.000000   0.100000       inconclusive
               IR hybrid_v5 minus hybrid_v4                    unstable 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4                 reacquire_s  7   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4                    stable_s  5   1.140000   0.300000   1.980000             higher
               IR hybrid_v5 minus hybrid_v4               interventions 30   5.200000   1.300000   9.800833             higher
               IR hybrid_v5 minus hybrid_v4                  unresolved 30   0.066667  -0.100000   0.300000       inconclusive
               IR hybrid_v5 minus hybrid_v4                     delta_v 30  -0.000712  -0.002839   0.000574       inconclusive
               IR hybrid_v5 minus hybrid_v4                     delta_w 30   0.002151  -0.001973   0.006272       inconclusive
               IR hybrid_v5 minus hybrid_v4                inference_ms 30  -0.006584  -0.078670   0.058590       inconclusive
               IR hybrid_v5 minus hybrid_v4               controller_ms 30   0.086467  -0.094462   0.275044       inconclusive
               IR hybrid_v5 minus hybrid_v4                         rtf 30  -0.348437  -1.311850   0.665658       inconclusive
               IR hybrid_v5 minus hybrid_v4                     cpu_pct 30   1.092070  -0.205242   2.469467       inconclusive
               IR hybrid_v5 minus hybrid_v4                peak_rss_MiB 30   0.259766   0.158851   0.430990             higher
               IR hybrid_v5 minus hybrid_v4             forward_error_m 30  -0.000000  -0.000000  -0.000000              lower
               IR hybrid_v5 minus hybrid_v4                   lateral_m 30  -0.000000  -0.000000  -0.000000              lower
               IR hybrid_v5 minus hybrid_v4               yaw_error_rad 30  -0.000000  -0.000000  -0.000000              lower
               IR hybrid_v5 minus hybrid_v4                     echo_ms  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4               wheel_samples  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4                     delayed  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4                missing_odom  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4                missing_scan  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4           min_all_clearance 30   0.000245   0.000000   0.000735       inconclusive
               IR hybrid_v5 minus hybrid_v4                  within_1cm 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4      positive_gap_under_1cm 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                       steps 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                     skipped 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                     elapsed 30   0.092766  -0.514854   0.675037       inconclusive
      interaction hybrid_v5 minus hybrid_v4                        safe 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4               following_pct 30  -0.533333  -1.977778   0.422222       inconclusive
      interaction hybrid_v5 minus hybrid_v4                      failed 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                       mae_m 30  -0.018676  -0.052943   0.000038       inconclusive
      interaction hybrid_v5 minus hybrid_v4                   collision 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4            follower_contact 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4              target_contact 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                 clearance_m 30  -0.003214  -0.008015   0.000386       inconclusive
      interaction hybrid_v5 minus hybrid_v4                    boundary 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                      losses 30  -0.033333  -0.100000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                 unconfirmed 30  -0.033333  -0.100000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                    unstable 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                 reacquire_s  7  -0.042857  -0.128571   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4                    stable_s  5   0.840000  -0.220000   2.140000       inconclusive
      interaction hybrid_v5 minus hybrid_v4               interventions 30  -0.066667  -1.433333   1.833333       inconclusive
      interaction hybrid_v5 minus hybrid_v4                  unresolved 30  -0.166667  -0.466667   0.066667       inconclusive
      interaction hybrid_v5 minus hybrid_v4                     delta_v 30  -0.000706  -0.002468   0.000572       inconclusive
      interaction hybrid_v5 minus hybrid_v4                     delta_w 30  -0.001152  -0.007966   0.005208       inconclusive
      interaction hybrid_v5 minus hybrid_v4                inference_ms 30   0.008659  -0.048497   0.069506       inconclusive
      interaction hybrid_v5 minus hybrid_v4               controller_ms 30   0.033013  -0.114323   0.188086       inconclusive
      interaction hybrid_v5 minus hybrid_v4                         rtf 30   0.346768  -0.658927   1.291919       inconclusive
      interaction hybrid_v5 minus hybrid_v4                     cpu_pct 30   0.632160  -2.036809   4.372988       inconclusive
      interaction hybrid_v5 minus hybrid_v4                peak_rss_MiB 30  -5.892969 -17.706833   0.104821       inconclusive
      interaction hybrid_v5 minus hybrid_v4             forward_error_m 30  -0.000197  -0.000521  -0.000003              lower
      interaction hybrid_v5 minus hybrid_v4                   lateral_m 30  -0.000040  -0.000150   0.000021       inconclusive
      interaction hybrid_v5 minus hybrid_v4               yaw_error_rad 30  -0.000587  -0.001912   0.000229       inconclusive
      interaction hybrid_v5 minus hybrid_v4                     echo_ms  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4               wheel_samples  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4                 wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4                 max_delay_s  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4                     delayed  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4                  max_skew_s  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4              max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4                missing_odom  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4                missing_scan  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4           geometric_contact 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4   geometric_follower_target 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4   geometric_follower_object 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4     geometric_target_object 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4 geometric_follower_boundary 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4   geometric_target_boundary 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4           min_all_clearance 30  -0.000651  -0.001543  -0.000008              lower
      interaction hybrid_v5 minus hybrid_v4                  within_1cm 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4      positive_gap_under_1cm 30   0.000000   0.000000   0.000000       inconclusive

```

## Trajectories

![dynamic-0-F](dynamic-0-F.png)

![dynamic-1-F](dynamic-1-F.png)

![dynamic-2-F](dynamic-2-F.png)

![dynamic-3-F](dynamic-3-F.png)

![dynamic-4-F](dynamic-4-F.png)

![empty-0-F](empty-0-F.png)

![empty-1-F](empty-1-F.png)

![empty-2-F](empty-2-F.png)

![empty-3-F](empty-3-F.png)

![empty-4-F](empty-4-F.png)

![multiple-0-F](multiple-0-F.png)

![multiple-1-F](multiple-1-F.png)

![multiple-2-F](multiple-2-F.png)

![multiple-3-F](multiple-3-F.png)

![multiple-4-F](multiple-4-F.png)

![occlusion-0-F](occlusion-0-F.png)

![occlusion-1-F](occlusion-1-F.png)

![occlusion-2-F](occlusion-2-F.png)

![occlusion-3-F](occlusion-3-F.png)

![occlusion-4-F](occlusion-4-F.png)

![single-0-F](single-0-F.png)

![single-1-F](single-1-F.png)

![single-2-F](single-2-F.png)

![single-3-F](single-3-F.png)

![single-4-F](single-4-F.png)

![varied-0-F](varied-0-F.png)

![varied-1-F](varied-1-F.png)

![varied-2-F](varied-2-F.png)

![varied-3-F](varied-3-F.png)

![varied-4-F](varied-4-F.png)