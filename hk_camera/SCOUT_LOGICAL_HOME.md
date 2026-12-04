# Scout PTZ logical home

This driver keeps Hikvision firmware coordinates unchanged. For Scout 1, the
robot launch supplies pan/tilt signs `+1/+1`, raw offsets `160°/15°`, and raw
capability limits pan `0..355°`, elevation `0..90°`, and direct zoom `1..64`.
Logical home remains `(pan=0 rad, tilt=0 rad, zoom=1x)`.

The same mapping converts commands and measured feedback. Targets outside camera
limits are rejected; elevation is never silently clamped. Extended `absoluteEx`
requests serialize direct zoom multipliers and never fall back to legacy
`absolute`. The atomic `~/joint_absolute` tuple is logical pan radians, logical
tilt radians, and direct zoom. The stamped `~/joint_position` tuple publishes
those same values as feedback; its `Vector3` is a PTZ tuple, not a Cartesian
translation.

A `~/return_home` `std_srvs/Trigger` request queues the saved home parameters
(`home_pan_rad`, `home_tilt_rad`, `home_zoom`) and replies once accepted. It does
not wait for movement. The caller must monitor fresh stamped `~/joint_position`
feedback until pan, tilt, and zoom settle. The service requires fresh camera feedback,
checks the configured capability range, and rejects the mechanical pan wrap gap.

`auto_home_on_start` (default `false`) sends the same home target once, as soon
as the first fresh position/zoom feedback arrives after the node starts. It needs
`joint_absolute_api: extended` and `status_rate > 0`. It is never retried and
never repeated on a camera reconnect. Scout 1 enables it: on 2026-12-03 the
logical home (raw 160°/15°/1x) was checked against the RealSense image and faces
the robot's front.

Pan/tilt joint commands (`pan_camera_cmd`, `tilt_camera_cmd`, `~/joint_absolute`)
are absolute logical angles measured from home, not increments from the current
pose: pan 0.5 rad always means 0.5 rad from the forward view.

Do not use the camera's “Back to origin” preset, rewrite firmware origin, or use
firmware raw `(0,0)` as the software home. The selected 160°/15° pose is a
forward resting view, checked visually; it is not a precise chassis-level
calibration.

`home_on_drive_topic` (default empty, off) names a `geometry_msgs/Twist` drive
command. Any joint target other than home (fleet `pan_camera_cmd`/`tilt_camera_cmd`,
`~/joint_absolute`) arms it. The first command above `home_on_drive_linear`
(m/s) or `home_on_drive_angular` (rad/s) then sends the PTZ home once. This
covers Frota `pan_tilt` inspections, which aim the camera but never return it.
Scout 1 uses its base `cmd_vel`.

`hk_camera_rtsp_pub` reads every RTSP frame and decodes/publishes only at
`publish_rate`. Reading one frame per period let the 30 fps stream back up
for seconds. With `photo_source: isapi`, `take_photo` saves a JPEG snapshot that
the camera takes at request time (`/ISAPI/Streaming/channels/<photo_channel>/picture`,
2560x1440 on 101). If that fails, it saves the newest stream frame unless
`photo_fallback_to_stream` is false.
