# amr_perception

**Owner:** Perception and sensing. Lane detection and obstacle detection.

## Nodes
| Node | Subscribes | Publishes |
|---|---|---|
| `lane_detection_node` | `/camera/image_raw` (`sensor_msgs/Image`) | `/perception/lane` (`amr_interfaces/LaneDetection`), `/lane_debug_image` (`sensor_msgs/Image`) |
| `obstacle_detection_node` | `/range` (`sensor_msgs/Range`) | `/perception/obstacles` (`amr_interfaces/ObstacleArray`) |

## I/O definitions
- `LaneDetection`: `lateral_offset` (m, +right), `heading_error` (rad), `curvature` (1/m, `0.0` for straight-lane fit), `confidence` (0..1).
- `Obstacle`: `range` (m), `bearing` (rad, +left), `lane` (0/1/2), `distance_from_start`, `confidence`.

## Lane detection (ported logic)
- Algorithm: grayscale + Gaussian blur + binary inverse threshold, ROI crop, two-row scan (bottom row for lateral offset / px-to-m scale, top row for heading).
- Publishes a `LaneDetection` only when a valid lane is detected (`confidence=1.0`); publishes annotated ROI debug image on `/lane_debug_image`.
- Camera-based lane detection only — **IR line sensors are prohibited**.

## Tuning / SSOT
- Lane-detection parameters live in `config/lane_detection.yaml` (ROS 2 params format, SSOT). There are **no hardcoded defaults** in `lane_detection_node` — the node fails fast if any required parameter is missing.
- Key params: `real_lane_width_meters` (must match `track.lane_width` in `config/lane_geometry.yaml`), `black_thresh`, ROI fractions, `min_vertical_gap_px`, `row_step_px`, `min_line_gap_px`, `min_group_pixels`, `resize_width`/`resize_height`, topics, and `publish_debug_image`.
- Camera mount/topic settings live in `config/sensor_params.yaml`.

## Run
```bash
# lane detector (loads SSOT params)
ros2 run amr_perception lane_detection_node --ros-args --params-file <path-to-config>/lane_detection.yaml

# dev helper: publish a static test image
ros2 run amr_perception test_camera_pub --ros-args -p image_path:=/abs/path/to/image.png

# dev helper: print incoming LaneDetection messages
ros2 run amr_perception test_lane_sub
```

## Notes
- Node naming follows our architecture (`amr_perception`, `lane_detection_node`); detection logic is inlined in `LaneDetectionNode` and matches the original `perception_pkg` implementation.
- `obstacle_detection_node` is currently a wiring skeleton (no range-to-obstacle logic yet).
- Log detection reliability to `docs/logs/`.
