#pragma once
namespace nav6_cpp {
inline constexpr const char *parameter_schema=R"schema(
detection:
  max_scan_age_s: number
  future_tolerance_s: number
  stream_timeout_s: number
  max_scan_points: integer
  lidar:
    beam:
      upside_down: boolean
      roi:
      - number
      gap: number
      residual: number
      min_points: integer
      expected_length: number
      min_factor: number
      max_factor: number
      max_rmse: number
      roi_margin: number
      max_normal_angle_deg: number
      ambiguity_margin: number
      dual_box?:
        enabled: integer
        total_width_min_m: number
        total_width_max_m: number
        nominal_seam_m: number
        seam_min_m: number
        seam_max_m: number
        total_width_tolerance_m: number
      face_filter:
        enabled: boolean
        max_fork_normal_angle_deg: number
        split_residual_m: number
        merge_angle_deg: number
    extrinsics:
      yaw_B_from_Lu_deg: number
      roll_B_from_Lu_deg: number
      pitch_B_from_Lu_deg: number
      translation_B_from_Lu_m:
      - number
      calibration_id: string
      status: string
      physical_left_verified: boolean
    pickup:
      insertion_depth_m: number
      front_reference_offset_m: number
      max_abs_yaw_B_deg: number
  perception:
    max_scan_age_s: number
    max_pose_gap_s: number
    max_rpc_s: number
    history_size: integer
  target_lock:
    enabled: integer
    initial_max_fork_angle_deg?: number
    initial_selection?: string
    initial_longitudinal_margin_m?: number
    initial_centerline_margin_m?: number
    position_deadband_m: number
    heading_deadband_deg: number
    update_samples: integer
    update_spread_m: number
    update_spread_deg: number
  sensor_continuity:
    enabled: integer
    pair_wait_s: number
    max_cached_target_age_s: number
    pairing_buffer_size: integer
  target_age_s: number
  stable_samples: integer
  target_spread_m: number
  target_spread_deg: number
  target_jump_m: number
  target_jump_deg: number
motion_control:
  record_directory: string
  original_project: string
  mode: string
  default_cycles: integer
  default_pause_s: number  # 默认0；Action显式暂停仍有效
  default_speed_scale: number
  mission:
    runtime_guards:
      future_telemetry_tolerance_s: number
      max_fork_height_m: number
      pose_stall_motion_speed_mps: number
      pose_stall_min_translation_m: number
      pose_stall_min_yaw_rad: number
      forward_creep_min_remaining_m: number
    switch_distance_m: number
    target_height_m: number
    pickup_contact?:
      enabled: integer
      speed_mps: number
      max_extra_distance_m: number
      timeout_s: number
      stable_samples: integer
      stable_duration_s: number
      stop_speed_mps: number
    pickup_lift?:
      target_height_m: number
      tolerance_m: number
      timeout_s: number
    startup_lift?:
      enabled: integer
    detect_height_m: number
    detect_height_timeout_s: number
    control_hz: number
    max_duration_s: number
    initial_wait_s: number
    scan_prewarm:
      ready_timeout_s: number
    position_tolerance_m: number
    heading_tolerance_deg: number
    goal_tolerance:
      enabled: integer
      longitudinal_m: number
      lateral_m: number
      heading_deg: number
    settle_s: number
    height_tolerance_m: number
    height_stable_samples: integer
    lower_timeout_s: number
    entry_front_clearance_m: number
    entry_brake_margin_m: number
    entry_lateral_tolerance_m: number
    entry_heading_tolerance_deg: number
    max_initial_heading_deg: number
    max_initial_lateral_m: number
    max_pose_jump_m: number
    max_pose_jump_deg: number
    pose_jump_guard:
      enabled: integer
      min_update_interval_s: number
      max_update_interval_s: number
      speed_margin_mps: number
      hard_limit_m: number
    pose_prediction:
      enabled: integer
      max_extrapolation_s: number
      max_center_speed_mps: number
      max_correction_m: number
      max_correction_deg: number
    pose_stall_s: integer
    max_tracking_heading_deg: number
    max_travel_m: number
    prealignment:
      algorithm: string
      steering_rate_budget_ratio: number
      terminal_straight_front_clearance_m: number
      enabled: integer
      adaptive_enabled: integer
      progress_ratio: number
      gate_margin_m: number
      minimum_curve_length_m: number
      max_initial_tangent_deg: number
      planning_wheelbase_m: number
      planning_max_steering_rad: number
      curvature_utilization: number
      curvature_samples: integer
      candidate_step_m: number
      minimum_completion_remaining_m: number
      planned_entry_lateral_m: number
      planned_entry_heading_deg: number
      base_cross_track_gain: number
      cross_track_gain_reduction: number
      minimum_cross_track_gain: number
      base_correction_limit_deg: number
      max_correction_limit_deg: number
    speed_planning:
      enabled: integer
      braking_margin_m: number
      target_time_s: number
      early_lowering:
        enabled: integer
        radar_distance_m: number
        max_lateral_m: number
        max_heading_deg: number
        max_planned_steering_deg: number
      adaptive_speed:
        enabled: integer
        full_lateral_m: number
        slow_lateral_m: number
        full_heading_deg: number
        slow_heading_deg: number
        full_steering_deg: number
        slow_steering_deg: number
        max_lateral_accel_mps2: number
        quality_rise_time_s: number
        precision_longitudinal_kp: number
        height_gate_remaining_m: number
        height_gate_blend_m: number
        precision_distance_m: number
        precision_speed_mps: number
        entry_distance_m: number
        entry_speed_mps: number
        approach_distance_m: number
        approach_speed_mps: number
        cruise_distance_m: number
        cruise_speed_mps: number
      alignment_boost:
        enabled: integer
        engage_lateral_m: number
        engage_heading_deg: number
        release_lateral_margin_m: number
        release_heading_margin_deg: number
      stages:
      - min_distance_m: number
        speed_mps: number
        longitudinal_kp: number
        heading_kp: number
        heading_kd: number
        lookahead_m: number
        steering_rate_rps: number
        turn_speed_mps: number
        fallback_speed_mps?: number
    servo:
      longitudinal_kp: number
      longitudinal_ki: number
      longitudinal_kd: number
      heading_kp: number
      heading_ki: number
      heading_kd: number
      cross_track_gain: number
      cross_track_correction_limit_deg: number
      lookahead_m: number
      max_steering_rad: number
      steering_rate_rps: number
      steering_sign: integer
      derivative_filter_s: number
    motion_profile:
      '220': number
      '224': number
      '600': number
      '604': number
      '608': number
      60c: number
      '610': number
      '614': number
      '618': number
      61c: number
    hardware:
      table_url: string
      drive_url: string
      runtime_guards:
        lower_fork_rise_limit_m: number
        profile_prepare_min_timeout_s: number
        profile_prepare_read_multiplier: integer
        profile_prepare_extra_reads: integer
        profile_readback_tolerance: number
        lower_feedback_sample_max_age_s: number
        recovery_stable_samples: integer
        recovery_feedback_max_age_s: number
      poll_interval_s: number
      steering_center_tolerance_rad: number
      steering_center_timeout_s: number
      request_timeout_s: number
      feedback_request_timeout_s?: number
      drive_send_timeout_s?: number
      status_request_timeout_s: number
      status_poll_hz: number
      feedback_poll_hz: number
      feedback_max_age_s: number  # 真实模式默认0.30秒；降叉与配对仍独立0.15秒
      status_cache_max_age_s: number
      pose_table_address: string
      pose_table_len: integer
      pose_table_count: integer
      dispatch_margin_s: number
      height_feedback_timeout_s: number
      command_rate_hz: number
      command_ttl_s: number
      steering_rate_rps: number
      max_steering_rate_rps: number
      stop_timeout_s: number
      stable_samples: integer
      max_steering_rad: number
      stop_speed_mps: number
      stop_angular_speed_rps: number
      startup_height_lower_tolerance_m: number
      startup_height_upper_tolerance_m: number
      startup_height_stability_span_m: number
      lowered_height_tolerance_m: number
      feedback_recovery_timeout_s: number
      feedback_recovery_stop_timeout_s: number
      startup_height_max_overshoot_m: number
      startup_height_settle_s: number
      telemetry_timeout_s: number
  return_route:
    mode?: string
    table_release_162_enabled?: integer
    table_change_480_enabled?: integer
    table_release_distance_m?: number
    remote_tracking?:
      lookahead_m: number
      withdrawal_speed_mps: number
      withdrawal_margin_m: number
      stop_remaining_m: number
      cross_track_limit_m: number
      heading_limit_deg: number
    final_approach?:
      enabled: integer
      target_pose: [number]
      position_tolerance_m: number
      heading_tolerance_deg: number
      cross_track_limit_m: number
      lookahead_m: number
      speed_mps: number
    guards:
      feedback_retry_delay_s: number
      snapshot_max_duration_s: number
      max_fork_height_m: number
      fork_height_drift_m: number
      stationary_pose_drift_m: number
      stationary_pose_drift_deg: number
      submission_pose_drift_m: number
      submission_pose_drift_deg: number
      profile_readback_tolerance: number
      baseline_stop_speed_mps: number
      baseline_stop_angular_rps: number
      baseline_max_rpc_s: number
      baseline_pose_drift_m: number
      baseline_pose_drift_deg: number
    position_tolerance_m: number
    heading_tolerance_deg: number
    node_speed_mps: number
    poll_interval_s: number
    rpc_timeout_s: number
    feedback_outage_timeout_s: number
    route_timeout_s: number
    start_timeout_s: number
    motion_start_timeout_s?: number
    motion_start_min_displacement_m?: number
    stop_timeout_s: number
    stable_samples: integer
    max_route_distance_m: number
    profile_source: string
    motion_profile:
      '220': number
      '224': number
      '600': number
      '604': number
      '608': number
      60c: number
      '610': number
      '614': number
      '618': number
      61c: number
      '620': number
      '624': number
      '628': number
      62c: number
      '640': number
      '644': number
      '648': number
      64c: number
      '660': number
      '664': number
      '668': number
      66c: number
ros_communication:
  scan_topic: string
  action_name: string
  state_topic: string
  state_period_s: number
  use_sim_time: boolean
  trigger_topic: string
  roundtrip_done_topic?: string
webserver:
  enabled: boolean
  bind_address: string
  port: integer
  request_timeout_s: number
  static_root: string
)schema";
}
