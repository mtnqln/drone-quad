# Safety fault tests for issue 304

Each named test passed on a clean copy and failed with the single change shown.
Lines refer to the original files in each crate's `src/`. All inputs are synthetic.

| File | Line and fault | Test or reason |
|---|---|---|
| fixed/safety.rs | 187 keep spin | `spin_needs_a_fresh_100_ms_after_throttle_dips` |
| fixed/safety.rs | 207 pitch tolerance 48 mrad | `dead_corner_requires_level_sticks_for_70_ms` |
| fixed/safety.rs | 212 hold 84 ms | `dead_corner_requires_level_sticks_for_70_ms` |
| fixed/safety.rs | 219 require 4.8 m/s² | `flight_confirmation_requires_vertical_force_above_four` |
| fixed/safety.rs | 260 exclude equal power | `opposing_power_starts_a_spiral_at_one_quarter` |
| fixed/safety.rs | 276 require double yaw rate | `opposing_yaw_must_grow_by_half` |
| fixed/safety.rs | 288 require 42% | `a_wedged_takeoff_needs_more_than_35_percent_for_580_ms` |
| vol/safety.rs | 41 tilt 0.192 rad | `spiral_needs_tilt_and_fifty_percent_more_speed` |
| vol/safety.rs | 288 keep blocked time | `returning_to_idle_clears_the_blocked_timer` |
| vol/safety.rs | 338 spin minimum instead of cap | `flight_spin_needs_100_ms_of_high_effort_before_impact` |
| vol/safety.rs | 356 keep spin | `spin_needs_a_fresh_100_ms_after_throttle_dips` |
| vol/safety.rs | 405 require 4.8 m/s² | `flight_confirmation_requires_vertical_force_above_four` |
| vol/safety.rs | 420 ignore throttle | `yaw_runaway_is_inactive_through_twelve_percent` |
| vol/safety.rs | 461 reverse power sign | `spiral_needs_tilt_and_fifty_percent_more_speed` |
| vol/safety.rs | 471 exclude equal speed ratio | `spiral_needs_tilt_and_fifty_percent_more_speed` |
| vol/safety.rs | 541 exclude equal tilt | `pitch_flip_needs_both_tilt_and_rate_gain` |
| vol/safety.rs | 547 exclude equal pitch gain | `pitch_flip_needs_both_tilt_and_rate_gain` |
| fixed/power.rs | 61 retain bad time | `good_voltage_restarts_the_half_second_dropout_grace` |
| fixed/power.rs | 62 count idle as flight | `frozen_voltage_clock_only_runs_above_idle` |
| fixed/power.rs | 187 remove slew limits | `loss_of_radio_limits_thrust_changes_per_50_ms` |
| fixed/power.rs | 204 exclude 2.6 s | `support_unloads_the_motors_from_2600_ms` |
| vol/battery.rs | 78 floor above 24% | `throttle_floor_must_exceed_twenty_percent` |
| vol/battery.rs | 330 count equal voltage | `voltage_at_the_limit_keeps_pilot_authority` |
| fixed/control.rs | 98 unbounded rate | `large_tilt_commands_stop_at_four_rad_per_second` |
| fixed/control.rs | 109 keep inhibition | `only_below_eight_percent_releases_trim_after_a_loaded_start` |
| fixed/control.rs | 135 disable boost | `only_below_eight_percent_releases_trim_after_a_loaded_start` |
| fixed/control.rs | 184 raise cap to 18% | `low_throttle_correction_caps_mean_thrust_at_fifteen_percent` |
| vol/cascade.rs | 68 saturation at 1.2 | `no_integral_growth_when_tilt_uses_full_upper_headroom` |
| vol/cascade.rs | 155 retain trim | `reset_forgets_trim_before_the_next_start` |
| vol/guard.rs | 131 positive lower rail | `only_a_positive_vertical_impact_confirms_a_spin_crash` |
| fixed/lib.rs | 136 allow 50 ms clipping | `continuous_accelerometer_clipping_stops_at_50_ms` |
| fixed/lib.rs | 361 retain radio | Equivalent. After a gap, every rejected tick resets the restart time and returns before frame processing. The first accepted OFF frame is younger than one tick, so it always replaces the aged history. |
| fixed/lib.rs | 380 ignore high restart throttle | `high_throttle_after_a_gap_requires_another_switch_cycle` |
| fixed/lib.rs | 475 retain PID | `disarm_clears_all_effort_even_with_yaw_loaded` |
| vol/vol.rs | 95 allow equality (all three comparisons tested separately) | `rpm_band_must_be_open_inside_the_sampling_limits` |
| vol/vol.rs | 212 accept force squared to 121.2 | `excessive_force_cannot_clear_a_tilt_lockout` |
| vol/vol.rs | 293 catch up after three periods | `a_missed_tick_extends_the_old_gyro_before_filtering_the_new_one` |

## Estimation and descent

The following cases use `flight_faults.rs` in each crate.

| File | Line and fault | Test or reason |
|---|---|---|
| fixed/observer.rs | 133 cosine coefficient -27962 | `bank_projects_body_rotation_onto_pitch_with_the_correct_sign` |
| fixed/observer.rs | 136 remove minus (both signs tested separately) | `bank_projects_body_rotation_onto_pitch_with_the_correct_sign` |
| fixed/observer.rs | 278 pitch scale 6000 | `stationary_pitch_matches_gravity_in_both_directions` |
| fixed/observer.rs | 321 remove acceleration clamp | `lateral_shock_saturates_without_reversing_pitch` |
| fixed/observer.rs | 369 shorten drag memory | `remembered_drag_keeps_roll_within_half_a_stick_count` |
| vol/attitude.rs | 10 reduce at equality | Equivalent. Only the ratio `f32::consts::SQRT_2 - 1.` changes branch. Both paths give the same roll bits `0x3ec90fda` before identical quadrant and sign adjustments. |
| vol/descent.rs | 40 gravity 11.772 (both occurrences tested separately) | `faster_fall_calls_for_more_thrust_below_the_descent_target` |
| vol/descent.rs | 58 support margin 0.6 m/s² | `near_gravity_support_extends_unloading_after_impact` |
| vol/descent.rs | 59 include 20 m/s² impact | `only_an_impact_above_twenty_unloads_the_motors` |
| vol/observer.rs | 258 unbounded learned drag | `side_load_without_rotation_keeps_pitch_within_start_limit` |
| vol/gyro.rs | 53 shift infinity by two | `finite_gyro_rescaling_preserves_the_filtered_turn_rate` |

### Findings on unmodified kernels

- **Apparent blockage with no pitch rotation, both kernels.** At 400 Hz, start level with drag/mass 0.02/s, neutral axes, zero throttle on tick 0 then 30%. Use zero roll and pitch rates, alternating yaw ±0.00001 rad/s in vol or ±1 count in fixed, and acceleration [0, 0, 9.81] m/s² with X raised to 1 from 1 to 3 s. At 6.8475 s both estimate about 0.545 rad pitch and cut all four motors as `Blocked`. This open-loop trace shows a risk of an unintended cut if the IMU reports a sustained lateral disturbance. It does not establish how the airframe would respond.
- **Descent accuracy, vol.** At 400 Hz with 25% base throttle, lose the link after one raised tick and alternate vertical readings of 5.5 and 6.5 m/s². At loss age 297.5 ms the mean motor command is 29.1569% instead of 29.23% for the exact mean. The estimate of 6.0406 m/s² misses the mean by 0.0406 m/s², exceeding the 0.01 m/s² bound stated in `descent.rs`. This slightly reduces braking. No landing speed was measured.
