# Per-run metrics schema

Write one `episode_metrics.csv` row per attempted goal and one
`frame_metrics.csv` row per accepted or rejected mapper input.  Values must
remain present for failures (`success=0`); use an empty value only where a
quantity was not observable.

## `episode_metrics.csv`

```text
run_id,scenario_id,method,git_commit,world_sha256,route_sha256,trial_id,goal_id,
goal_x_m,goal_y_m,attempted,success,timeout,collision,planner_failure,
completion_time_s,path_length_m,final_position_error_m,final_yaw_error_rad,
contact_samples,contact_event_samples,
bag_path,launch_log_path
```

`attempted` is always 1 for a row. Record the action's terminal outcome
separately from `collision`: a robot can complete a goal after a body contact.
Leave `collision` empty if the contact sensor did not produce usable evidence;
do not treat an unobserved contact stream as zero. A simulator fault
invalidates and reruns that matched trial for every method.

## `frame_metrics.csv`

```text
run_id,method,bag_id,frame_stamp_ns,cloud_received,mask_received,accepted,
rejection_reason,input_points,filtered_points,update_latency_ms,publish_latency_ms,
map_cells_known,map_cells_occupied,rss_mib,cpu_percent
```

`rejection_reason` is one of `none`, `missing_mask`, `mask_cloud_time_skew`,
`dimension_mismatch`, `invalid_cloud`, `frame_mismatch`, or `outside_grid`.
Sample RSS and CPU at a fixed, documented interval (for example 1 Hz) and
associate the most recent sample with each frame.  Keep the raw samples too.
