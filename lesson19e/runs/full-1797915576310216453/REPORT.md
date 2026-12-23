# Simulator transfer full

240 of 240 records. 168 safe completions. 0 execution errors. 108 episodes flagged in failures.json.

Interrupted attempts preserved separately (1) interrupted-empty-0_hybrid_v4_Gazebo-1797915830700299204

![Performance](performance.png)

## Episode means

```

sim                    Gazebo                                                IR                                   
mode             classical_v4 classical_v5   hybrid_v4   hybrid_v5 classical_v4 classical_v5  hybrid_v4  hybrid_v5
steps               150.00000    150.00000   150.00000   150.00000     92.66667     92.66667   92.66667   92.66667
skipped               0.00000      0.00000     0.00000     0.00000     57.33333     57.33333   57.33333   57.33333
elapsed              26.45406     26.10184    27.12284    25.93194      0.89371      0.92140    1.07299    1.08895
safe                  1.00000      1.00000     1.00000     1.00000      0.40000      0.40000    0.40000    0.40000
following_pct        23.97778     24.22222    46.88889    45.84444      9.33333      9.33333   28.97778   28.55556
failed                0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
mae_m                 0.33436      0.36391     0.30496     0.33090      0.38744      0.39506    0.33910    0.34716
collision             0.00000      0.00000     0.00000     0.00000      0.60000      0.60000    0.60000    0.60000
follower_contact      0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
target_contact        0.00000      0.00000     0.00000     0.00000      0.60000      0.60000    0.60000    0.60000
clearance_m           0.43908      0.44721     0.42795     0.42592      0.63904      0.64328    0.59372    0.60067
boundary              0.00000      0.00000     0.00000     0.00000      0.00000      0.00000    0.00000    0.00000
losses                0.30000      0.30000     0.36667     0.36667      0.13333      0.13333    0.13333    0.13333
unconfirmed           0.06667      0.06667     0.03333     0.03333      0.06667      0.06667    0.06667    0.06667
unstable              0.23333      0.20000     0.23333     0.20000      0.06667      0.06667    0.00000    0.00000
reacquire_s           2.71429      2.71429     2.91000     2.92000      2.25000      2.25000    2.25000    2.25000
stable_s                  NaN      7.60000     3.13333     5.65000          NaN          NaN    3.65000    4.60000
interventions        15.73333     20.23333    18.00000    25.20000      2.20000      4.23333    8.03333   10.13333
unresolved            1.83333      1.80000     0.03333     0.03333      0.00000      0.00000    0.00000    0.00000
delta_v               0.02244      0.02157     0.02279     0.02036      0.00929      0.00895    0.01268    0.01227
delta_w               0.15056      0.14796     0.16467     0.15790      0.05051      0.05342    0.08175    0.08528
inference_ms              NaN          NaN     1.15091     1.12966          NaN          NaN    0.98469    0.95627
controller_ms         2.33978      2.34007     3.45440     3.50125      1.75510      1.87578    2.92983    3.03244
rtf                   0.67337      0.67443     0.65889     0.67564     12.67987     12.50247   10.64865    9.80747
cpu_pct             163.37183    163.70019   163.19796   168.79749     77.77353     78.90994   81.88514   76.21840
peak_rss_MiB       1126.95703   1127.18607  1129.82943  1130.11536    431.37487    432.33346  435.09076  435.27812
forward_error_m       0.00146      0.00128     0.00116     0.00106      0.00000      0.00000    0.00000    0.00000
lateral_m             0.00029      0.00028     0.00027     0.00026      0.00000      0.00000    0.00000    0.00000
yaw_error_rad         0.00957      0.00958     0.00818     0.00674      0.00000      0.00000    0.00000    0.00000
echo_ms               5.12633      5.01291     5.05796     5.09487          NaN          NaN        NaN        NaN
wheel_samples       150.00000    150.00000   150.00000   150.00000          NaN          NaN        NaN        NaN
wheel_mae_m           0.17970      0.17322     0.19183     0.17044          NaN          NaN        NaN        NaN
max_delay_s           0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
delayed               0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
max_skew_s            0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
max_dt_error_s        0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
missing_odom          0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN
missing_scan          0.00000      0.00000     0.00000     0.00000          NaN          NaN        NaN        NaN

```

## Paired differences

Intervals use 5,000 paired scenario resamples at 95% when at least two pairs exist. Positive means higher in the first condition. Interactions subtract the IR-SIM controller effect from the Gazebo effect. Lower error, collision, latency and resource use are preferable. Intervals are exploratory. Missing endpoints and unsuccessful recovery times have no imputed values.

```

                                 comparison           metric  n      delta      lower      upper            finding
               Gazebo minus IR classical_v4            steps 30  57.333333  40.099167  74.601667             higher
               Gazebo minus IR classical_v4          skipped 30 -57.333333 -74.033333 -40.266667              lower
               Gazebo minus IR classical_v4          elapsed 30  25.560353  24.946290  26.224149             higher
               Gazebo minus IR classical_v4             safe 30   0.600000   0.400000   0.766667             higher
               Gazebo minus IR classical_v4    following_pct 30  14.644444   5.444444  24.511667             higher
               Gazebo minus IR classical_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4            mae_m 30  -0.053080  -0.108006   0.003947       inconclusive
               Gazebo minus IR classical_v4        collision 30  -0.600000  -0.766667  -0.433333              lower
               Gazebo minus IR classical_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4   target_contact 30  -0.600000  -0.766667  -0.400000              lower
               Gazebo minus IR classical_v4      clearance_m 30  -0.199954  -0.286100  -0.117734              lower
               Gazebo minus IR classical_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4           losses 30   0.166667   0.033333   0.333333             higher
               Gazebo minus IR classical_v4      unconfirmed 30   0.000000  -0.133333   0.133333       inconclusive
               Gazebo minus IR classical_v4         unstable 30   0.166667   0.033333   0.300000             higher
               Gazebo minus IR classical_v4      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v4         stable_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4    interventions 30  13.533333   7.266667  20.666667             higher
               Gazebo minus IR classical_v4       unresolved 30   1.833333   0.000000   5.333333       inconclusive
               Gazebo minus IR classical_v4          delta_v 30   0.013151   0.006886   0.019887             higher
               Gazebo minus IR classical_v4          delta_w 30   0.100046   0.049786   0.160287             higher
               Gazebo minus IR classical_v4     inference_ms  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4    controller_ms 30   0.584678   0.272251   0.933601             higher
               Gazebo minus IR classical_v4              rtf 30 -12.006491 -13.321486 -10.649427              lower
               Gazebo minus IR classical_v4          cpu_pct 30  85.598298  74.375938  97.566148             higher
               Gazebo minus IR classical_v4     peak_rss_MiB 30 695.582161 694.788919 697.076312             higher
               Gazebo minus IR classical_v4  forward_error_m 30   0.001456   0.000794   0.002255             higher
               Gazebo minus IR classical_v4        lateral_m 30   0.000290   0.000134   0.000539             higher
               Gazebo minus IR classical_v4    yaw_error_rad 30   0.009574   0.005723   0.014248             higher
               Gazebo minus IR classical_v4          echo_ms  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4    wheel_samples  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4      max_delay_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4          delayed  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4       max_skew_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4     missing_odom  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v4     missing_scan  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5            steps 30  57.333333  39.632500  74.200833             higher
               Gazebo minus IR classical_v5          skipped 30 -57.333333 -74.266667 -39.566667              lower
               Gazebo minus IR classical_v5          elapsed 30  25.180442  24.635876  25.818713             higher
               Gazebo minus IR classical_v5             safe 30   0.600000   0.433333   0.766667             higher
               Gazebo minus IR classical_v5    following_pct 30  14.888889   5.933333  24.978889             higher
               Gazebo minus IR classical_v5           failed 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5            mae_m 30  -0.031148  -0.092799   0.031596       inconclusive
               Gazebo minus IR classical_v5        collision 30  -0.600000  -0.766667  -0.433333              lower
               Gazebo minus IR classical_v5 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5   target_contact 30  -0.600000  -0.766667  -0.433333              lower
               Gazebo minus IR classical_v5      clearance_m 30  -0.196075  -0.282535  -0.119240              lower
               Gazebo minus IR classical_v5         boundary 30   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5           losses 30   0.166667   0.033333   0.333333             higher
               Gazebo minus IR classical_v5      unconfirmed 30   0.000000  -0.133333   0.133333       inconclusive
               Gazebo minus IR classical_v5         unstable 30   0.133333   0.033333   0.266667             higher
               Gazebo minus IR classical_v5      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
               Gazebo minus IR classical_v5         stable_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5    interventions 30  16.000000   8.833333  23.767500             higher
               Gazebo minus IR classical_v5       unresolved 30   1.800000   0.000000   5.266667       inconclusive
               Gazebo minus IR classical_v5          delta_v 30   0.012628   0.005768   0.020652             higher
               Gazebo minus IR classical_v5          delta_w 30   0.094541   0.045560   0.148748             higher
               Gazebo minus IR classical_v5     inference_ms  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5    controller_ms 30   0.464289   0.228380   0.762634             higher
               Gazebo minus IR classical_v5              rtf 30 -11.828040 -13.152209 -10.387810              lower
               Gazebo minus IR classical_v5          cpu_pct 30  84.790254  72.743678  98.008585             higher
               Gazebo minus IR classical_v5     peak_rss_MiB 30 694.852604 694.759105 694.955990             higher
               Gazebo minus IR classical_v5  forward_error_m 30   0.001282   0.000733   0.001937             higher
               Gazebo minus IR classical_v5        lateral_m 30   0.000282   0.000131   0.000518             higher
               Gazebo minus IR classical_v5    yaw_error_rad 30   0.009580   0.005873   0.014046             higher
               Gazebo minus IR classical_v5          echo_ms  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5    wheel_samples  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5      max_delay_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5          delayed  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5       max_skew_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5     missing_odom  0        NaN        NaN        NaN insufficient pairs
               Gazebo minus IR classical_v5     missing_scan  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4            steps 30  57.333333  40.399167  74.568333             higher
                  Gazebo minus IR hybrid_v4          skipped 30 -57.333333 -73.966667 -39.995833              lower
                  Gazebo minus IR hybrid_v4          elapsed 30  26.049843  25.166571  27.138162             higher
                  Gazebo minus IR hybrid_v4             safe 30   0.600000   0.433333   0.766667             higher
                  Gazebo minus IR hybrid_v4    following_pct 30  17.911111   7.688333  28.778333             higher
                  Gazebo minus IR hybrid_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4            mae_m 30  -0.034132  -0.094593   0.026418       inconclusive
                  Gazebo minus IR hybrid_v4        collision 30  -0.600000  -0.766667  -0.433333              lower
                  Gazebo minus IR hybrid_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4   target_contact 30  -0.600000  -0.766667  -0.433333              lower
                  Gazebo minus IR hybrid_v4      clearance_m 30  -0.165773  -0.229883  -0.107293              lower
                  Gazebo minus IR hybrid_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4           losses 30   0.233333   0.066667   0.433333             higher
                  Gazebo minus IR hybrid_v4      unconfirmed 30  -0.033333  -0.133333   0.066667       inconclusive
                  Gazebo minus IR hybrid_v4         unstable 30   0.233333   0.100000   0.400000             higher
                  Gazebo minus IR hybrid_v4      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v4         stable_s  2  -0.550000  -1.000000  -0.100000              lower
                  Gazebo minus IR hybrid_v4    interventions 30   9.966667   5.566667  14.600833             higher
                  Gazebo minus IR hybrid_v4       unresolved 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v4          delta_v 30   0.010105   0.005739   0.014890             higher
                  Gazebo minus IR hybrid_v4          delta_w 30   0.082928   0.056065   0.110465             higher
                  Gazebo minus IR hybrid_v4     inference_ms 30   0.166219   0.086439   0.256133             higher
                  Gazebo minus IR hybrid_v4    controller_ms 30   0.524570   0.253977   0.837244             higher
                  Gazebo minus IR hybrid_v4              rtf 30  -9.989760 -10.868082  -9.093000              lower
                  Gazebo minus IR hybrid_v4          cpu_pct 30  81.312813  71.831039  91.369074             higher
                  Gazebo minus IR hybrid_v4     peak_rss_MiB 30 694.738672 694.546217 694.879691             higher
                  Gazebo minus IR hybrid_v4  forward_error_m 30   0.001160   0.000767   0.001620             higher
                  Gazebo minus IR hybrid_v4        lateral_m 30   0.000268   0.000164   0.000430             higher
                  Gazebo minus IR hybrid_v4    yaw_error_rad 30   0.008183   0.005373   0.011708             higher
                  Gazebo minus IR hybrid_v4          echo_ms  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4    wheel_samples  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4      max_delay_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4          delayed  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4       max_skew_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4     missing_odom  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v4     missing_scan  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5            steps 30  57.333333  40.032500  74.600000             higher
                  Gazebo minus IR hybrid_v5          skipped 30 -57.333333 -73.867500 -39.665833              lower
                  Gazebo minus IR hybrid_v5          elapsed 30  24.842992  24.415534  25.332892             higher
                  Gazebo minus IR hybrid_v5             safe 30   0.600000   0.433333   0.766667             higher
                  Gazebo minus IR hybrid_v5    following_pct 30  17.288889   7.177222  28.111667             higher
                  Gazebo minus IR hybrid_v5           failed 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5            mae_m 30  -0.016264  -0.080906   0.052708       inconclusive
                  Gazebo minus IR hybrid_v5        collision 30  -0.600000  -0.766667  -0.433333              lower
                  Gazebo minus IR hybrid_v5 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5   target_contact 30  -0.600000  -0.766667  -0.433333              lower
                  Gazebo minus IR hybrid_v5      clearance_m 30  -0.174749  -0.241577  -0.111830              lower
                  Gazebo minus IR hybrid_v5         boundary 30   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5           losses 30   0.233333   0.066667   0.433333             higher
                  Gazebo minus IR hybrid_v5      unconfirmed 30  -0.033333  -0.133333   0.066667       inconclusive
                  Gazebo minus IR hybrid_v5         unstable 30   0.200000   0.066667   0.366667             higher
                  Gazebo minus IR hybrid_v5      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5         stable_s  2   0.000000   0.000000   0.000000       inconclusive
                  Gazebo minus IR hybrid_v5    interventions 30  15.066667   8.299167  22.334167             higher
                  Gazebo minus IR hybrid_v5       unresolved 30   0.033333   0.000000   0.100000       inconclusive
                  Gazebo minus IR hybrid_v5          delta_v 30   0.008086   0.004354   0.012088             higher
                  Gazebo minus IR hybrid_v5          delta_w 30   0.072626   0.045535   0.100497             higher
                  Gazebo minus IR hybrid_v5     inference_ms 30   0.173391   0.094121   0.240253             higher
                  Gazebo minus IR hybrid_v5    controller_ms 30   0.468810   0.183572   0.741675             higher
                  Gazebo minus IR hybrid_v5              rtf 30  -9.131824 -10.257206  -7.981937              lower
                  Gazebo minus IR hybrid_v5          cpu_pct 30  92.579085  81.157105 105.071738             higher
                  Gazebo minus IR hybrid_v5     peak_rss_MiB 30 694.837240 694.761585 694.918753             higher
                  Gazebo minus IR hybrid_v5  forward_error_m 30   0.001058   0.000688   0.001559             higher
                  Gazebo minus IR hybrid_v5        lateral_m 30   0.000264   0.000179   0.000390             higher
                  Gazebo minus IR hybrid_v5    yaw_error_rad 30   0.006736   0.005101   0.008776             higher
                  Gazebo minus IR hybrid_v5          echo_ms  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5    wheel_samples  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5      max_delay_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5          delayed  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5       max_skew_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5     missing_odom  0        NaN        NaN        NaN insufficient pairs
                  Gazebo minus IR hybrid_v5     missing_scan  0        NaN        NaN        NaN insufficient pairs
        Gazebo hybrid_v4 minus classical_v4            steps 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4          skipped 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4          elapsed 30   0.668777  -0.437472   1.874120       inconclusive
        Gazebo hybrid_v4 minus classical_v4             safe 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4    following_pct 30  22.911111  15.066667  31.867222             higher
        Gazebo hybrid_v4 minus classical_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4            mae_m 30  -0.029394  -0.050703  -0.005427              lower
        Gazebo hybrid_v4 minus classical_v4        collision 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4   target_contact 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4      clearance_m 30  -0.011129  -0.042836   0.027969       inconclusive
        Gazebo hybrid_v4 minus classical_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4           losses 30   0.066667   0.000000   0.166667       inconclusive
        Gazebo hybrid_v4 minus classical_v4      unconfirmed 30  -0.033333  -0.100000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4         unstable 30   0.000000  -0.166667   0.166667       inconclusive
        Gazebo hybrid_v4 minus classical_v4      reacquire_s  7  -0.014286  -0.042857   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4         stable_s  0        NaN        NaN        NaN insufficient pairs
        Gazebo hybrid_v4 minus classical_v4    interventions 30   2.266667  -2.300000   5.834167       inconclusive
        Gazebo hybrid_v4 minus classical_v4       unresolved 30  -1.800000  -5.300000   0.033333       inconclusive
        Gazebo hybrid_v4 minus classical_v4          delta_v 30   0.000344  -0.005016   0.004799       inconclusive
        Gazebo hybrid_v4 minus classical_v4          delta_w 30   0.014117  -0.033676   0.055011       inconclusive
        Gazebo hybrid_v4 minus classical_v4     inference_ms  0        NaN        NaN        NaN insufficient pairs
        Gazebo hybrid_v4 minus classical_v4    controller_ms 30   1.114620   0.743628   1.488264             higher
        Gazebo hybrid_v4 minus classical_v4              rtf 30  -0.014479  -0.034011   0.005257       inconclusive
        Gazebo hybrid_v4 minus classical_v4          cpu_pct 30  -0.173872 -15.008986  13.474137       inconclusive
        Gazebo hybrid_v4 minus classical_v4     peak_rss_MiB 30   2.872396   0.226823   8.009378             higher
        Gazebo hybrid_v4 minus classical_v4  forward_error_m 30  -0.000296  -0.000952   0.000181       inconclusive
        Gazebo hybrid_v4 minus classical_v4        lateral_m 30  -0.000022  -0.000272   0.000197       inconclusive
        Gazebo hybrid_v4 minus classical_v4    yaw_error_rad 30  -0.001391  -0.004946   0.001962       inconclusive
        Gazebo hybrid_v4 minus classical_v4          echo_ms 30  -0.068369  -0.734678   0.500212       inconclusive
        Gazebo hybrid_v4 minus classical_v4    wheel_samples 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4      wheel_mae_m 30   0.012135  -0.029299   0.074723       inconclusive
        Gazebo hybrid_v4 minus classical_v4      max_delay_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4          delayed 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4       max_skew_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4   max_dt_error_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4     missing_odom 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v4 minus classical_v4     missing_scan 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4            steps 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4          skipped 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4          elapsed 30   0.179287  -0.069529   0.462457       inconclusive
            IR hybrid_v4 minus classical_v4             safe 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4    following_pct 30  19.644444  11.643889  28.733889             higher
            IR hybrid_v4 minus classical_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4            mae_m 30  -0.048342  -0.054460  -0.042603              lower
            IR hybrid_v4 minus classical_v4        collision 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4   target_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4      clearance_m 30  -0.045311  -0.065393  -0.023153              lower
            IR hybrid_v4 minus classical_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4           losses 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4      unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4         unstable 30  -0.066667  -0.166667   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4         stable_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4    interventions 30   5.833333   5.200000   6.566667             higher
            IR hybrid_v4 minus classical_v4       unresolved 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4          delta_v 30   0.003389   0.001258   0.004954             higher
            IR hybrid_v4 minus classical_v4          delta_w 30   0.031235   0.009158   0.054866             higher
            IR hybrid_v4 minus classical_v4     inference_ms  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4    controller_ms 30   1.174727   0.945982   1.402624             higher
            IR hybrid_v4 minus classical_v4              rtf 30  -2.031211  -3.569777  -0.394083              lower
            IR hybrid_v4 minus classical_v4          cpu_pct 30   4.111613  -2.488395  10.351644       inconclusive
            IR hybrid_v4 minus classical_v4     peak_rss_MiB 30   3.715885   0.324082  10.411745             higher
            IR hybrid_v4 minus classical_v4  forward_error_m 30   0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4        lateral_m 30   0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4    yaw_error_rad 30  -0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v4 minus classical_v4          echo_ms  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4    wheel_samples  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4      max_delay_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4          delayed  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4       max_skew_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4     missing_odom  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v4 minus classical_v4     missing_scan  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4            steps 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4          skipped 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4          elapsed 30   0.489490  -0.617528   1.662912       inconclusive
   interaction hybrid_v4 minus classical_v4             safe 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4    following_pct 30   3.266667  -0.355556   7.733333       inconclusive
   interaction hybrid_v4 minus classical_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4            mae_m 30   0.018948  -0.001917   0.042802       inconclusive
   interaction hybrid_v4 minus classical_v4        collision 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4   target_contact 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4      clearance_m 30   0.034181  -0.000446   0.076527       inconclusive
   interaction hybrid_v4 minus classical_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4           losses 30   0.066667   0.000000   0.166667       inconclusive
   interaction hybrid_v4 minus classical_v4      unconfirmed 30  -0.033333  -0.100000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4         unstable 30   0.066667  -0.066667   0.200000       inconclusive
   interaction hybrid_v4 minus classical_v4      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v4 minus classical_v4         stable_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4    interventions 30  -3.566667  -8.266667   0.200000       inconclusive
   interaction hybrid_v4 minus classical_v4       unresolved 30  -1.800000  -5.266667   0.033333       inconclusive
   interaction hybrid_v4 minus classical_v4          delta_v 30  -0.003045  -0.008181   0.001248       inconclusive
   interaction hybrid_v4 minus classical_v4          delta_w 30  -0.017118  -0.063389   0.020989       inconclusive
   interaction hybrid_v4 minus classical_v4     inference_ms  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4    controller_ms 30  -0.060108  -0.539763   0.366109       inconclusive
   interaction hybrid_v4 minus classical_v4              rtf 30   2.016731   0.413215   3.635977             higher
   interaction hybrid_v4 minus classical_v4          cpu_pct 30  -4.285486 -19.763982  10.517431       inconclusive
   interaction hybrid_v4 minus classical_v4     peak_rss_MiB 30  -0.843490  -2.513073   0.056774       inconclusive
   interaction hybrid_v4 minus classical_v4  forward_error_m 30  -0.000296  -0.000903   0.000204       inconclusive
   interaction hybrid_v4 minus classical_v4        lateral_m 30  -0.000022  -0.000281   0.000191       inconclusive
   interaction hybrid_v4 minus classical_v4    yaw_error_rad 30  -0.001391  -0.004975   0.001945       inconclusive
   interaction hybrid_v4 minus classical_v4          echo_ms  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4    wheel_samples  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4      max_delay_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4          delayed  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4       max_skew_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4     missing_odom  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v4 minus classical_v4     missing_scan  0        NaN        NaN        NaN insufficient pairs
        Gazebo hybrid_v5 minus classical_v5            steps 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5          skipped 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5          elapsed 30  -0.169897  -1.031539   0.594714       inconclusive
        Gazebo hybrid_v5 minus classical_v5             safe 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5    following_pct 30  21.622222  14.110556  30.200000             higher
        Gazebo hybrid_v5 minus classical_v5           failed 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5            mae_m 30  -0.033013  -0.057034  -0.006289              lower
        Gazebo hybrid_v5 minus classical_v5        collision 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5   target_contact 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5      clearance_m 30  -0.021289  -0.053976   0.017894       inconclusive
        Gazebo hybrid_v5 minus classical_v5         boundary 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5           losses 30   0.066667   0.000000   0.166667       inconclusive
        Gazebo hybrid_v5 minus classical_v5      unconfirmed 30  -0.033333  -0.100000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5         unstable 30   0.000000  -0.166667   0.166667       inconclusive
        Gazebo hybrid_v5 minus classical_v5      reacquire_s  7  -0.028571  -0.071429   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5         stable_s  1  -1.900000        NaN        NaN insufficient pairs
        Gazebo hybrid_v5 minus classical_v5    interventions 30   4.966667   2.533333   7.400000             higher
        Gazebo hybrid_v5 minus classical_v5       unresolved 30  -1.766667  -5.234167   0.066667       inconclusive
        Gazebo hybrid_v5 minus classical_v5          delta_v 30  -0.001216  -0.008038   0.004060       inconclusive
        Gazebo hybrid_v5 minus classical_v5          delta_w 30   0.009941  -0.031750   0.045420       inconclusive
        Gazebo hybrid_v5 minus classical_v5     inference_ms  0        NaN        NaN        NaN insufficient pairs
        Gazebo hybrid_v5 minus classical_v5    controller_ms 30   1.161176   0.727868   1.557432             higher
        Gazebo hybrid_v5 minus classical_v5              rtf 30   0.001214  -0.016828   0.021238       inconclusive
        Gazebo hybrid_v5 minus classical_v5          cpu_pct 30   5.097298  -9.850374  18.527271       inconclusive
        Gazebo hybrid_v5 minus classical_v5     peak_rss_MiB 30   2.929297   0.203906   8.264844             higher
        Gazebo hybrid_v5 minus classical_v5  forward_error_m 30  -0.000224  -0.000620   0.000117       inconclusive
        Gazebo hybrid_v5 minus classical_v5        lateral_m 30  -0.000018  -0.000152   0.000070       inconclusive
        Gazebo hybrid_v5 minus classical_v5    yaw_error_rad 30  -0.002844  -0.005901  -0.000293              lower
        Gazebo hybrid_v5 minus classical_v5          echo_ms 30   0.081953  -0.550899   0.657633       inconclusive
        Gazebo hybrid_v5 minus classical_v5    wheel_samples 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5      wheel_mae_m 30  -0.002781  -0.016757   0.010218       inconclusive
        Gazebo hybrid_v5 minus classical_v5      max_delay_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5          delayed 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5       max_skew_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5   max_dt_error_s 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5     missing_odom 30   0.000000   0.000000   0.000000       inconclusive
        Gazebo hybrid_v5 minus classical_v5     missing_scan 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5            steps 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5          skipped 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5          elapsed 30   0.167553  -0.079013   0.388715       inconclusive
            IR hybrid_v5 minus classical_v5             safe 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5    following_pct 30  19.222222  11.643889  28.489444             higher
            IR hybrid_v5 minus classical_v5           failed 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5            mae_m 30  -0.047898  -0.054013  -0.042166              lower
            IR hybrid_v5 minus classical_v5        collision 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5   target_contact 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5      clearance_m 30  -0.042615  -0.065066  -0.017692              lower
            IR hybrid_v5 minus classical_v5         boundary 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5           losses 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5      unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5         unstable 30  -0.066667  -0.166667   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5         stable_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5    interventions 30   5.900000   5.266667   6.633333             higher
            IR hybrid_v5 minus classical_v5       unresolved 30   0.000000   0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5          delta_v 30   0.003326   0.001211   0.004911             higher
            IR hybrid_v5 minus classical_v5          delta_w 30   0.031856   0.010288   0.055569             higher
            IR hybrid_v5 minus classical_v5     inference_ms  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5    controller_ms 30   1.156654   0.965665   1.349274             higher
            IR hybrid_v5 minus classical_v5              rtf 30  -2.695002  -4.180074  -1.174466              lower
            IR hybrid_v5 minus classical_v5          cpu_pct 30  -2.691534  -9.773313   4.558060       inconclusive
            IR hybrid_v5 minus classical_v5     peak_rss_MiB 30   2.944661   0.285547   8.209118             higher
            IR hybrid_v5 minus classical_v5  forward_error_m 30   0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5        lateral_m 30   0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5    yaw_error_rad 30  -0.000000  -0.000000   0.000000       inconclusive
            IR hybrid_v5 minus classical_v5          echo_ms  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5    wheel_samples  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5      max_delay_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5          delayed  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5       max_skew_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5     missing_odom  0        NaN        NaN        NaN insufficient pairs
            IR hybrid_v5 minus classical_v5     missing_scan  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5            steps 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5          skipped 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5          elapsed 30  -0.337450  -1.095701   0.355155       inconclusive
   interaction hybrid_v5 minus classical_v5             safe 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5    following_pct 30   2.400000  -0.866667   6.177778       inconclusive
   interaction hybrid_v5 minus classical_v5           failed 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5            mae_m 30   0.014885  -0.010728   0.043265       inconclusive
   interaction hybrid_v5 minus classical_v5        collision 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5   target_contact 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5      clearance_m 30   0.021326  -0.009823   0.061325       inconclusive
   interaction hybrid_v5 minus classical_v5         boundary 30   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5           losses 30   0.066667   0.000000   0.166667       inconclusive
   interaction hybrid_v5 minus classical_v5      unconfirmed 30  -0.033333  -0.100000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5         unstable 30   0.066667  -0.066667   0.200000       inconclusive
   interaction hybrid_v5 minus classical_v5      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
   interaction hybrid_v5 minus classical_v5         stable_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5    interventions 30  -0.933333  -3.433333   1.566667       inconclusive
   interaction hybrid_v5 minus classical_v5       unresolved 30  -1.766667  -5.266667   0.066667       inconclusive
   interaction hybrid_v5 minus classical_v5          delta_v 30  -0.004542  -0.011019   0.000521       inconclusive
   interaction hybrid_v5 minus classical_v5          delta_w 30  -0.021916  -0.061190   0.012613       inconclusive
   interaction hybrid_v5 minus classical_v5     inference_ms  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5    controller_ms 30   0.004521  -0.459949   0.376007       inconclusive
   interaction hybrid_v5 minus classical_v5              rtf 30   2.696216   1.113487   4.220261             higher
   interaction hybrid_v5 minus classical_v5          cpu_pct 30   7.788831 -10.482779  25.483576       inconclusive
   interaction hybrid_v5 minus classical_v5     peak_rss_MiB 30  -0.015365  -0.149222   0.113411       inconclusive
   interaction hybrid_v5 minus classical_v5  forward_error_m 30  -0.000224  -0.000617   0.000115       inconclusive
   interaction hybrid_v5 minus classical_v5        lateral_m 30  -0.000018  -0.000154   0.000072       inconclusive
   interaction hybrid_v5 minus classical_v5    yaw_error_rad 30  -0.002844  -0.005952  -0.000320              lower
   interaction hybrid_v5 minus classical_v5          echo_ms  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5    wheel_samples  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5      max_delay_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5          delayed  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5       max_skew_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5     missing_odom  0        NaN        NaN        NaN insufficient pairs
   interaction hybrid_v5 minus classical_v5     missing_scan  0        NaN        NaN        NaN insufficient pairs
     Gazebo classical_v5 minus classical_v4            steps 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4          skipped 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4          elapsed 30  -0.352222  -0.980308   0.254750       inconclusive
     Gazebo classical_v5 minus classical_v4             safe 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4    following_pct 30   0.244444  -0.355556   0.911111       inconclusive
     Gazebo classical_v5 minus classical_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4            mae_m 30   0.029550   0.004484   0.062866             higher
     Gazebo classical_v5 minus classical_v4        collision 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4   target_contact 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4      clearance_m 30   0.008127   0.001567   0.015920             higher
     Gazebo classical_v5 minus classical_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4           losses 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4      unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4         unstable 30  -0.033333  -0.100000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4      reacquire_s  7   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4         stable_s  0        NaN        NaN        NaN insufficient pairs
     Gazebo classical_v5 minus classical_v4    interventions 30   4.500000   1.766667   7.600000             higher
     Gazebo classical_v5 minus classical_v4       unresolved 30  -0.033333  -0.100000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4          delta_v 30  -0.000867  -0.003434   0.001648       inconclusive
     Gazebo classical_v5 minus classical_v4          delta_w 30  -0.002594  -0.019644   0.014040       inconclusive
     Gazebo classical_v5 minus classical_v4     inference_ms  0        NaN        NaN        NaN insufficient pairs
     Gazebo classical_v5 minus classical_v4    controller_ms 30   0.000291  -0.180293   0.170000       inconclusive
     Gazebo classical_v5 minus classical_v4              rtf 30   0.001056  -0.009852   0.011779       inconclusive
     Gazebo classical_v5 minus classical_v4          cpu_pct 30   0.328359 -10.115564   8.946796       inconclusive
     Gazebo classical_v5 minus classical_v4     peak_rss_MiB 30   0.229036   0.071224   0.408988             higher
     Gazebo classical_v5 minus classical_v4  forward_error_m 30  -0.000175  -0.000620   0.000219       inconclusive
     Gazebo classical_v5 minus classical_v4        lateral_m 30  -0.000008  -0.000063   0.000046       inconclusive
     Gazebo classical_v5 minus classical_v4    yaw_error_rad 30   0.000005  -0.002786   0.002849       inconclusive
     Gazebo classical_v5 minus classical_v4          echo_ms 30  -0.113415  -0.501170   0.248966       inconclusive
     Gazebo classical_v5 minus classical_v4    wheel_samples 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4      wheel_mae_m 30  -0.006480  -0.015272   0.000036       inconclusive
     Gazebo classical_v5 minus classical_v4      max_delay_s 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4          delayed 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4       max_skew_s 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4   max_dt_error_s 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4     missing_odom 30   0.000000   0.000000   0.000000       inconclusive
     Gazebo classical_v5 minus classical_v4     missing_scan 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4            steps 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4          skipped 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4          elapsed 30   0.027689  -0.234366   0.280481       inconclusive
         IR classical_v5 minus classical_v4             safe 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4    following_pct 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4            mae_m 30   0.007619   0.000163   0.017630             higher
         IR classical_v5 minus classical_v4        collision 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4   target_contact 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4      clearance_m 30   0.004249   0.000000   0.010732       inconclusive
         IR classical_v5 minus classical_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4           losses 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4      unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4         unstable 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4         stable_s  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4    interventions 30   2.033333   0.200000   4.333333             higher
         IR classical_v5 minus classical_v4       unresolved 30   0.000000   0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4          delta_v 30  -0.000344  -0.000766  -0.000015              lower
         IR classical_v5 minus classical_v4          delta_w 30   0.002910   0.000422   0.006071             higher
         IR classical_v5 minus classical_v4     inference_ms  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4    controller_ms 30   0.120680  -0.057087   0.293185       inconclusive
         IR classical_v5 minus classical_v4              rtf 30  -0.177396  -2.046632   1.653524       inconclusive
         IR classical_v5 minus classical_v4          cpu_pct 30   1.136404  -6.235543   8.259133       inconclusive
         IR classical_v5 minus classical_v4     peak_rss_MiB 30   0.958594   0.152734   2.521768             higher
         IR classical_v5 minus classical_v4  forward_error_m 30  -0.000000  -0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4        lateral_m 30  -0.000000  -0.000000  -0.000000              lower
         IR classical_v5 minus classical_v4    yaw_error_rad 30  -0.000000  -0.000000   0.000000       inconclusive
         IR classical_v5 minus classical_v4          echo_ms  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4    wheel_samples  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4      max_delay_s  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4          delayed  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4       max_skew_s  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4     missing_odom  0        NaN        NaN        NaN insufficient pairs
         IR classical_v5 minus classical_v4     missing_scan  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4            steps 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4          skipped 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4          elapsed 30  -0.379911  -1.006678   0.216808       inconclusive
interaction classical_v5 minus classical_v4             safe 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4    following_pct 30   0.244444  -0.355556   0.955556       inconclusive
interaction classical_v5 minus classical_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4            mae_m 30   0.021931   0.000746   0.054496             higher
interaction classical_v5 minus classical_v4        collision 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4   target_contact 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4      clearance_m 30   0.003878  -0.003014   0.011957       inconclusive
interaction classical_v5 minus classical_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4           losses 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4      unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4         unstable 30  -0.033333  -0.100000   0.000000       inconclusive
interaction classical_v5 minus classical_v4      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
interaction classical_v5 minus classical_v4         stable_s  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4    interventions 30   2.466667   0.400000   5.033333             higher
interaction classical_v5 minus classical_v4       unresolved 30  -0.033333  -0.100000   0.000000       inconclusive
interaction classical_v5 minus classical_v4          delta_v 30  -0.000523  -0.002944   0.001857       inconclusive
interaction classical_v5 minus classical_v4          delta_w 30  -0.005504  -0.022220   0.012007       inconclusive
interaction classical_v5 minus classical_v4     inference_ms  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4    controller_ms 30  -0.120389  -0.384292   0.125580       inconclusive
interaction classical_v5 minus classical_v4              rtf 30   0.178451  -1.690504   2.037063       inconclusive
interaction classical_v5 minus classical_v4          cpu_pct 30  -0.808045 -14.457211  12.321828       inconclusive
interaction classical_v5 minus classical_v4     peak_rss_MiB 30  -0.729557  -2.247656   0.088809       inconclusive
interaction classical_v5 minus classical_v4  forward_error_m 30  -0.000175  -0.000619   0.000221       inconclusive
interaction classical_v5 minus classical_v4        lateral_m 30  -0.000008  -0.000066   0.000046       inconclusive
interaction classical_v5 minus classical_v4    yaw_error_rad 30   0.000005  -0.002799   0.002970       inconclusive
interaction classical_v5 minus classical_v4          echo_ms  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4    wheel_samples  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4      max_delay_s  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4          delayed  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4       max_skew_s  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4     missing_odom  0        NaN        NaN        NaN insufficient pairs
interaction classical_v5 minus classical_v4     missing_scan  0        NaN        NaN        NaN insufficient pairs
           Gazebo hybrid_v5 minus hybrid_v4            steps 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4          skipped 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4          elapsed 30  -1.190896  -2.175679  -0.358647              lower
           Gazebo hybrid_v5 minus hybrid_v4             safe 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4    following_pct 30  -1.044444  -2.866667   0.400000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4            mae_m 30   0.025932   0.008107   0.046309             higher
           Gazebo hybrid_v5 minus hybrid_v4        collision 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4   target_contact 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4      clearance_m 30  -0.002033  -0.015441   0.010883       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4           losses 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4      unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4         unstable 30  -0.033333  -0.100000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4      reacquire_s 10   0.010000  -0.020000   0.040000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4         stable_s  3   1.833333   1.200000   2.500000             higher
           Gazebo hybrid_v5 minus hybrid_v4    interventions 30   7.200000   3.766667  10.933333             higher
           Gazebo hybrid_v5 minus hybrid_v4       unresolved 30   0.000000  -0.100000   0.100000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4          delta_v 30  -0.002427  -0.004801  -0.000417              lower
           Gazebo hybrid_v5 minus hybrid_v4          delta_w 30  -0.006770  -0.016501   0.001666       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4     inference_ms 30  -0.021250  -0.085296   0.040296       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4    controller_ms 30   0.046847  -0.186369   0.299237       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4              rtf 30   0.016749   0.004412   0.029523             higher
           Gazebo hybrid_v5 minus hybrid_v4          cpu_pct 30   5.599529  -4.201739  16.154591       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4     peak_rss_MiB 30   0.285938   0.054294   0.630635             higher
           Gazebo hybrid_v5 minus hybrid_v4  forward_error_m 30  -0.000102  -0.000473   0.000237       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4        lateral_m 30  -0.000004  -0.000159   0.000134       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4    yaw_error_rad 30  -0.001447  -0.004060   0.000381       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4          echo_ms 30   0.036907  -0.324342   0.447936       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4    wheel_samples 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4      wheel_mae_m 30  -0.021395  -0.080638   0.012770       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4      max_delay_s 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4          delayed 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4       max_skew_s 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4   max_dt_error_s 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4     missing_odom 30   0.000000   0.000000   0.000000       inconclusive
           Gazebo hybrid_v5 minus hybrid_v4     missing_scan 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4            steps 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4          skipped 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4          elapsed 30   0.015955  -0.277469   0.280235       inconclusive
               IR hybrid_v5 minus hybrid_v4             safe 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4    following_pct 30  -0.422222  -1.088889   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4            mae_m 30   0.008064   0.000163   0.018860             higher
               IR hybrid_v5 minus hybrid_v4        collision 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4   target_contact 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4      clearance_m 30   0.006944   0.000000   0.017592       inconclusive
               IR hybrid_v5 minus hybrid_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4           losses 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4      unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4         unstable 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4         stable_s  2   0.950000   0.800000   1.100000             higher
               IR hybrid_v5 minus hybrid_v4    interventions 30   2.100000   0.200000   4.400000             higher
               IR hybrid_v5 minus hybrid_v4       unresolved 30   0.000000   0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4          delta_v 30  -0.000408  -0.000858  -0.000043              lower
               IR hybrid_v5 minus hybrid_v4          delta_w 30   0.003532   0.000717   0.007281             higher
               IR hybrid_v5 minus hybrid_v4     inference_ms 30  -0.028423  -0.105486   0.048542       inconclusive
               IR hybrid_v5 minus hybrid_v4    controller_ms 30   0.102607  -0.108314   0.313022       inconclusive
               IR hybrid_v5 minus hybrid_v4              rtf 30  -0.841187  -2.421691   0.753038       inconclusive
               IR hybrid_v5 minus hybrid_v4          cpu_pct 30  -5.666743 -13.124808   1.461671       inconclusive
               IR hybrid_v5 minus hybrid_v4     peak_rss_MiB 30   0.187370   0.109766   0.315111             higher
               IR hybrid_v5 minus hybrid_v4  forward_error_m 30  -0.000000  -0.000000  -0.000000              lower
               IR hybrid_v5 minus hybrid_v4        lateral_m 30  -0.000000  -0.000000  -0.000000              lower
               IR hybrid_v5 minus hybrid_v4    yaw_error_rad 30  -0.000000  -0.000000   0.000000       inconclusive
               IR hybrid_v5 minus hybrid_v4          echo_ms  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4    wheel_samples  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4      max_delay_s  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4          delayed  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4       max_skew_s  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4     missing_odom  0        NaN        NaN        NaN insufficient pairs
               IR hybrid_v5 minus hybrid_v4     missing_scan  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4            steps 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4          skipped 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4          elapsed 30  -1.206851  -2.252433  -0.356376              lower
      interaction hybrid_v5 minus hybrid_v4             safe 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4    following_pct 30  -0.622222  -2.177778   0.533333       inconclusive
      interaction hybrid_v5 minus hybrid_v4           failed 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4            mae_m 30   0.017868   0.002723   0.036190             higher
      interaction hybrid_v5 minus hybrid_v4        collision 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4 follower_contact 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4   target_contact 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4      clearance_m 30  -0.008977  -0.019964  -0.000499              lower
      interaction hybrid_v5 minus hybrid_v4         boundary 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4           losses 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4      unconfirmed 30   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4         unstable 30  -0.033333  -0.100000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4      reacquire_s  2   0.000000   0.000000   0.000000       inconclusive
      interaction hybrid_v5 minus hybrid_v4         stable_s  2   0.550000   0.100000   1.000000             higher
      interaction hybrid_v5 minus hybrid_v4    interventions 30   5.100000   2.100000   8.633333             higher
      interaction hybrid_v5 minus hybrid_v4       unresolved 30   0.000000  -0.100000   0.100000       inconclusive
      interaction hybrid_v5 minus hybrid_v4          delta_v 30  -0.002019  -0.004098  -0.000199              lower
      interaction hybrid_v5 minus hybrid_v4          delta_w 30  -0.010302  -0.020975  -0.000529              lower
      interaction hybrid_v5 minus hybrid_v4     inference_ms 30   0.007173  -0.066422   0.078788       inconclusive
      interaction hybrid_v5 minus hybrid_v4    controller_ms 30  -0.055760  -0.314633   0.193317       inconclusive
      interaction hybrid_v5 minus hybrid_v4              rtf 30   0.857936  -0.691264   2.442857       inconclusive
      interaction hybrid_v5 minus hybrid_v4          cpu_pct 30  11.266272  -2.557130  25.985142       inconclusive
      interaction hybrid_v5 minus hybrid_v4     peak_rss_MiB 30   0.098568  -0.076562   0.317451       inconclusive
      interaction hybrid_v5 minus hybrid_v4  forward_error_m 30  -0.000102  -0.000480   0.000242       inconclusive
      interaction hybrid_v5 minus hybrid_v4        lateral_m 30  -0.000004  -0.000164   0.000129       inconclusive
      interaction hybrid_v5 minus hybrid_v4    yaw_error_rad 30  -0.001447  -0.004051   0.000380       inconclusive
      interaction hybrid_v5 minus hybrid_v4          echo_ms  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4    wheel_samples  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4      wheel_mae_m  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4      max_delay_s  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4          delayed  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4       max_skew_s  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4   max_dt_error_s  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4     missing_odom  0        NaN        NaN        NaN insufficient pairs
      interaction hybrid_v5 minus hybrid_v4     missing_scan  0        NaN        NaN        NaN insufficient pairs

```

## Trajectories

![dynamic-0](dynamic-0.png)

![dynamic-1](dynamic-1.png)

![dynamic-2](dynamic-2.png)

![dynamic-3](dynamic-3.png)

![dynamic-4](dynamic-4.png)

![empty-0](empty-0.png)

![empty-1](empty-1.png)

![empty-2](empty-2.png)

![empty-3](empty-3.png)

![empty-4](empty-4.png)

![multiple-0](multiple-0.png)

![multiple-1](multiple-1.png)

![multiple-2](multiple-2.png)

![multiple-3](multiple-3.png)

![multiple-4](multiple-4.png)

![occlusion-0](occlusion-0.png)

![occlusion-1](occlusion-1.png)

![occlusion-2](occlusion-2.png)

![occlusion-3](occlusion-3.png)

![occlusion-4](occlusion-4.png)

![single-0](single-0.png)

![single-1](single-1.png)

![single-2](single-2.png)

![single-3](single-3.png)

![single-4](single-4.png)

![varied-0](varied-0.png)

![varied-1](varied-1.png)

![varied-2](varied-2.png)

![varied-3](varied-3.png)

![varied-4](varied-4.png)