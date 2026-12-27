# ToF obstacle interpretation

This component interprets the latest `tof_sensor` snapshot; it never reads the
VL53L5CX directly. Call `obstacle_detection_process()` from application context
and `obstacle_detection_get_result()` to retrieve the most recent result.

The default obstacle threshold is 500 mm. A zone is valid only when its ULD
target status is 5 or 9 and its distance is within 1-4000 mm. Valid zones at
or below the threshold count as obstacles.

The ULD arrays use linear zone order and are mapped as row-major 8x8 data:
zone index is `row * 8 + column`. Columns 0-2 are LEFT, 3-4 CENTER, and 5-7
RIGHT. Physical sensor orientation has not been confirmed; the
`OBSTACLE_REVERSE_HORIZONTAL` compile definition can reverse left/right
classification after hardware orientation testing.
