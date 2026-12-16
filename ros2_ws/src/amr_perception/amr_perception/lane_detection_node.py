"""Lane detection node: camera image -> lane offset/heading (LaneDetection)."""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from amr_interfaces.msg import LaneDetection


class LaneDetectionNode(Node):
    """Reads camera images, detects lane markings, publishes lane measurement."""

    def __init__(self):
        super().__init__('lane_detection_node')

        # All parameters are required from SSOT config (config/lane_detection.yaml);
        # no hardcoded defaults.
        self.real_lane_width_meters = float(
            self._require_param('real_lane_width_meters', Parameter.Type.DOUBLE)
        )
        self.black_thresh = int(
            self._require_param('black_thresh', Parameter.Type.INTEGER)
        )
        self.roi_y_start_frac = float(
            self._require_param('roi_y_start_frac', Parameter.Type.DOUBLE)
        )
        self.roi_y_end_frac = float(
            self._require_param('roi_y_end_frac', Parameter.Type.DOUBLE)
        )
        self.roi_x_start_frac = float(
            self._require_param('roi_x_start_frac', Parameter.Type.DOUBLE)
        )
        self.roi_x_end_frac = float(
            self._require_param('roi_x_end_frac', Parameter.Type.DOUBLE)
        )
        # Minimum vertical separation between bottom and top scan rows to prevent
        # pixel noise from amplifying heading angle errors.
        self.min_vertical_gap_px = int(
            self._require_param('min_vertical_gap_px', Parameter.Type.INTEGER)
        )
        self.row_step_px = int(
            self._require_param('row_step_px', Parameter.Type.INTEGER)
        )
        self.min_line_gap_px = int(
            self._require_param('min_line_gap_px', Parameter.Type.INTEGER)
        )
        self.min_group_pixels = int(
            self._require_param('min_group_pixels', Parameter.Type.INTEGER)
        )
        self.resize_width = int(
            self._require_param('resize_width', Parameter.Type.INTEGER)
        )
        self.resize_height = int(
            self._require_param('resize_height', Parameter.Type.INTEGER)
        )
        # Horizontal field of view: gives the depth of each scan row, so heading is in metres
        self.camera_hfov_rad = float(
            self._require_param('camera_hfov_rad', Parameter.Type.DOUBLE)
        )
        # A dark group wider than this x the gap to its neighbour is a box, not tape
        self.max_line_width_ratio = float(
            self._require_param('max_line_width_ratio', Parameter.Type.DOUBLE)
        )

        image_topic = str(
            self._require_param('image_topic', Parameter.Type.STRING)
        )
        lane_topic = str(
            self._require_param('lane_topic', Parameter.Type.STRING)
        )
        debug_image_topic = str(
            self._require_param('debug_image_topic', Parameter.Type.STRING)
        )
        self.publish_debug_image = bool(
            self._require_param('publish_debug_image', Parameter.Type.BOOL)
        )

        # Bridge to convert between ROS Image messages and OpenCV numpy arrays.
        self.bridge = CvBridge()

        # Subscribe to the camera feed (queue size 10 prevents dropping bursts of frames).
        self.subscription = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            10,
        )

        # Publish lane measurement for the controller/local planner.
        self.lane_pub = self.create_publisher(LaneDetection, lane_topic, 10)

        # Publish the annotated ROI so we can inspect detection live in rqt_image_view.
        self.debug_img_publisher = self.create_publisher(Image, debug_image_topic, 10)

        self.get_logger().info(
            f'lane_detection_node started (image={image_topic}, lane={lane_topic}, debug={debug_image_topic})'
        )

    def _require_param(self, name: str, param_type: Parameter.Type):
        """Declare a mandatory ROS parameter with no default; fail fast if unset."""
        param = self.declare_parameter(name, param_type)
        if param.type_ == Parameter.Type.NOT_SET:
            raise RuntimeError(
                f"Missing required parameter '{name}'. "
                "Load SSOT config via: --ros-args --params-file <repo>/config/lane_detection.yaml"
            )
        return param.value

    def _get_lane_center(self, binary_mask, y_row):
        """
        Finds the two lane boundary lines closest to the camera center on a
        given horizontal row, supporting multi-lane (e.g., 3-line) tracks and
        off-center robot poses.

        Returns:
            (lane_center_x, lane_width_px) or (None, None) if fewer than 2 lines are found.
        """
        row = binary_mask[y_row, :]
        white_pixels = np.where(row > 0)[0]
        if len(white_pixels) == 0:
            return None, None

        # Group contiguous white pixels into distinct lane markings;
        # gaps > min_line_gap_px separate different lines, and small groups are treated as noise.
        gaps = np.where(np.diff(white_pixels) > self.min_line_gap_px)[0] + 1
        groups = [g for g in np.split(white_pixels, gaps) if len(g) > self.min_group_pixels]
        if len(groups) < 2:
            return None, None

        # Select the two lines closest to the camera centerline regardless of side
        # so detection still works even if the robot drifts outside its lane.
        centers = [int(np.mean(g)) for g in groups]
        widths = [int(g[-1] - g[0] + 1) for g in groups]
        keep = []
        for i, (c, w) in enumerate(zip(centers, widths)):
            gaps_to_others = [abs(c - c2) for j, c2 in enumerate(centers) if j != i]
            if w <= self.max_line_width_ratio * min(gaps_to_others):
                keep.append(c)
        centers = keep
        if len(centers) < 2:
            return None, None
        mid_x = binary_mask.shape[1] // 2
        closest_two = sorted(centers, key=lambda c: abs(c - mid_x))[:2]

        # Enforce left-to-right ordering so lane width is always positive.
        left_x, right_x = sorted(closest_two)

        return (left_x + right_x) // 2, (right_x - left_x)

    def _process_frame(self, frame):
        """
        Processes a raw BGR camera frame and estimates lane-following errors.

        Returns:
            tuple: (lateral_offset_meters, heading_error_radians, output_image)
                   Returns (None, None, output_image) if a valid lane cannot be detected.
        """
        # Standardize resolution so pixel thresholds and scan steps remain consistent.
        img = cv2.resize(frame, (self.resize_width, self.resize_height))
        h_full, w_full, _ = img.shape

        # Crop to the floor Region of Interest (ROI).
        # Horizontal crop is kept symmetric by default so the ROI center stays
        # aligned with the physical camera centerline (prevents lateral bias).
        y_start = int(h_full * self.roi_y_start_frac)
        y_end = int(h_full * self.roi_y_end_frac)
        w_start = int(w_full * self.roi_x_start_frac)
        w_end = int(w_full * self.roi_x_end_frac)
        roi = img[y_start:y_end, w_start:w_end]

        # Isolate dark tape lines as white pixels (255) on a black background (0).
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        _, mask = cv2.threshold(blurred, self.black_thresh, 255, cv2.THRESH_BINARY_INV)

        roi_height, roi_width = mask.shape

        # Two-end dynamic scan: find the lowest valid row (closest to the robot)
        # for accurate lateral offset and pixel-to-meter scaling, then break early.
        bottom_row_y = None
        bottom_lane_center_x = None
        lane_width_px = None

        for current_row_y in range(roi_height - 1, 0, -self.row_step_px):
            center_x, width_px = self._get_lane_center(mask, current_row_y)
            if center_x is not None:
                bottom_row_y = current_row_y
                bottom_lane_center_x = center_x
                lane_width_px = width_px
                break

        # Find the highest valid row (furthest ahead) to maximize vertical baseline
        # for a smooth, low-noise heading error estimate.
        top_row_y = None
        top_lane_center_x = None

        if bottom_row_y is not None:
            for current_row_y in range(0, bottom_row_y - self.min_vertical_gap_px, self.row_step_px):
                center_x, width_px = self._get_lane_center(mask, current_row_y)
                if center_x is not None:
                    top_row_y = current_row_y
                    top_lane_center_x = center_x
                    top_lane_width_px = width_px
                    break

        output_image = roi.copy()

        # Compute control errors and overlay debug visuals when both points are valid.
        if bottom_row_y is not None and top_lane_center_x is not None:
            meters_per_pixel = self.real_lane_width_meters / lane_width_px
            robot_center_x = roi_width // 2

            # Positive offset: lane center is to the right of the robot.
            lateral_offset_meters = (bottom_lane_center_x - robot_center_x) * meters_per_pixel

            # Angle of the lane centerline relative to the robot's forward axis, in metres:
            # sideways position of each point from its own row scale, depth from the lane
            # width (depth = focal_px * lane_width / lane_width_px). Pixel slopes are not
            # used: perspective makes them non-zero for a robot that is only off-centre.
            focal_px = (roi_width / 2.0) / np.tan(self.camera_hfov_rad / 2.0)
            lane_m = self.real_lane_width_meters
            side_bottom = (bottom_lane_center_x - robot_center_x) * lane_m / lane_width_px
            side_top = (top_lane_center_x - robot_center_x) * lane_m / top_lane_width_px
            depth_bottom = focal_px * lane_m / lane_width_px
            depth_top = focal_px * lane_m / top_lane_width_px
            heading_error_radians = np.arctan2(side_top - side_bottom,
                                               max(depth_top - depth_bottom, 1e-3))

            # Debug overlay: blue = robot centerline, yellow = detected lane centerline,
            # red dots = bottom and top anchor points.
            cv2.line(output_image, (robot_center_x, roi_height), (robot_center_x, 0), (255, 0, 0), 2)
            cv2.line(output_image, (bottom_lane_center_x, bottom_row_y), (top_lane_center_x, top_row_y), (0, 255, 255), 3)
            cv2.circle(output_image, (bottom_lane_center_x, bottom_row_y), 6, (0, 0, 255), -1)
            cv2.circle(output_image, (top_lane_center_x, top_row_y), 6, (0, 0, 255), -1)

            return lateral_offset_meters, heading_error_radians, output_image

        return None, None, output_image

    def image_callback(self, msg):
        # 1. Convert incoming ROS Image message to OpenCV BGR format.
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 2. Run lane detection logic.
        lateral_offset, heading_error, debug_img = self._process_frame(frame)

        # 3. Publish lane measurement only when a valid lane is detected.
        if lateral_offset is not None and heading_error is not None:
            lane_msg = LaneDetection()
            lane_msg.header = msg.header
            lane_msg.lateral_offset = float(lateral_offset)
            lane_msg.heading_error = float(heading_error)
            lane_msg.confidence = 1.0
            self.lane_pub.publish(lane_msg)

        # 4. Convert debug image back to ROS Image and publish for visualization.
        if self.publish_debug_image:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_img, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_img_publisher.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()
    try:
        # Keep the node alive and listening for incoming camera frames.
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # Clean shutdown when pressing Ctrl+C.
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
