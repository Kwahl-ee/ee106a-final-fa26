"""bead_level: measures how full each cup is from the depth point cloud.

How it works with cup_vision (the two nodes are separate):
  * cup_vision finds each cup by the color of its beads and answers
    /get_cup_positions with the (x, y) of every cup it has seen in base_link.
    This node asks for those positions (on startup, then every few seconds, or
    when you call /bead_level/refresh) so it knows where to look. It does not
    need to find the cups itself, so the cups' color no longer matters here.
  * For each cup, using the RealSense point cloud in base_link:
      1. the lip height comes from the points on the rim (a ring around the cup
         center), or from the rim_z parameter if you set it
      2. the bead surface is the median height of the points near the cup center
      3. bead height = (inside depth of the cup) - (how far the surface is below the lip)
    Everything is measured relative to the lip, so errors in the table height or
    in the camera calibration mostly cancel out.
  * Results go out per color on /depth_bead_height/<color> (meters above the
    inside floor) and /depth_fill_fraction/<color> (0 to 1). cup_vision's own
    estimate from the size of the bead circle is on /bead_height/<color>, and
    the two are printed side by side in the log so you can compare them.

Run it while the camera is looking down at the cups, after the planner's sweep
(or after any run of cup_vision that has seen them).
"""
import collections
import math
import time

import numpy as np
import rclpy
import sensor_msgs_py.point_cloud2 as pc2
from cup_interfaces.msg import CupPositions
from cup_interfaces.srv import GetCupPositions
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

CUP_SERVICE = '/get_cup_positions'  # served by cup_vision
CLOUD_TOPIC = '/camera/camera/depth/color/points'
COLORS = list(CupPositions.get_fields_and_field_types())

# Rim measurement: the ring around the cup center is split into this many
# sectors. Each sector's top points are the lip, and the median over sectors
# throws away sectors with bad depth.
RIM_SECTORS = 12
RIM_PERCENTILE = 90
MIN_RIM_SECTORS = 4
MIN_POINTS_PER_SECTOR = 3

STOPPED_SPEED = 0.01  # rad/s, every joint slower than this means the arm is stopped

FLOAT_PARAMS = ('cup_radius', 'rim_band', 'bead_radius', 'cup_height', 'cup_floor_thickness',
                'cup_moved_reset', 'rim_z')
INT_PARAMS = ('min_points',)


def measure_cup(near, x, y, rim_radius, rim_band, bead_radius, depth, rim_z_override, min_points):
    """Measure one cup. `near` is an (N, 3) array of points in base_link near the cup.

    Returns (bead_height, rim_z, surface_z, bead_points), or (None, reason) if it cannot be
    measured. bead_height is in meters above the inside floor of the cup.
    """
    dx, dy = near[:, 0] - x, near[:, 1] - y
    dist = np.hypot(dx, dy)

    # ---- lip height ----
    if math.isfinite(rim_z_override):
        rim_z = rim_z_override
    else:
        in_ring = (dist >= rim_radius - rim_band) & (dist <= rim_radius + rim_band)
        ring, angle = near[in_ring], np.arctan2(dy[in_ring], dx[in_ring])
        sector = ((angle + math.pi) / (2 * math.pi) * RIM_SECTORS).astype(int) % RIM_SECTORS
        tops = [np.percentile(ring[sector == s, 2], RIM_PERCENTILE)
                for s in range(RIM_SECTORS) if np.sum(sector == s) >= MIN_POINTS_PER_SECTOR]
        if len(tops) < MIN_RIM_SECTORS:
            return None, f'only {len(tops)} of {RIM_SECTORS} rim sectors have points'
        rim_z = float(np.median(tops))

    # ---- bead surface ----
    # Points near the cup's axis, below the lip (the floor is `depth` below the lip)
    inside = near[(dist < bead_radius)
                  & (near[:, 2] <= rim_z - 0.005)
                  & (near[:, 2] >= rim_z - depth - 0.02)]
    if len(inside) < min_points:
        return None, f'only {len(inside)} points inside the cup'
    surface_z = float(np.median(inside[:, 2]))  # median ignores bumps and noise

    bead_height = float(np.clip(depth - (rim_z - surface_z), 0.0, depth))
    return bead_height, rim_z, surface_z, inside


class BeadLevel(Node):
    def __init__(self):
        super().__init__('bead_level')
        self.target_frame = self.declare_parameter('target_frame', 'base_link').value

        # Cup geometry. These should match cup_vision / planner.py. MEASURE THEM.
        self.cup_radius = float(self.declare_parameter('cup_radius', 0.046).value)  # lip radius
        self.cup_height = float(self.declare_parameter('cup_height', 0.10).value)   # table to lip
        self.cup_floor_thickness = float(
            self.declare_parameter('cup_floor_thickness', 0.01).value)  # table to inside floor
        # Half-width of the ring around the lip used to find the lip height. It is wide
        # because the cup center from cup_vision can be a centimeter off.
        self.rim_band = float(self.declare_parameter('rim_band', 0.015).value)
        # Only points this close to the cup center count as bead surface. Keep it
        # smaller than the cup's inside radius at the floor, with room for centering error.
        self.bead_radius = float(self.declare_parameter('bead_radius', 0.02).value)
        # If you know the lip height in base_link (say from RViz), set this to skip the
        # rim measurement. NaN means measure it.
        self.rim_z = float(self.declare_parameter('rim_z', float('nan')).value)
        self.min_points = int(self.declare_parameter('min_points', 20).value)

        self.max_rate_hz = float(self.declare_parameter('max_rate_hz', 2.0).value)
        self.history = int(self.declare_parameter('history', 15).value)
        self.refresh_period = float(self.declare_parameter('refresh_period_sec', 5.0).value)
        # A cup that moved more than this since the last refresh gets a fresh history
        self.cup_moved_reset = float(self.declare_parameter('cup_moved_reset', 0.02).value)
        # Skip clouds taken while the arm is moving (the camera is on the wrist)
        self.stationary_only = bool(self.declare_parameter('stationary_only', True).value)
        self.add_on_set_parameters_callback(self._on_parameter_update)

        self.cups = {}  # color -> (x, y) in base_link, from cup_vision
        self.histories = {c: collections.deque(maxlen=self.history) for c in COLORS}
        self.image_estimate = {}  # color -> cup_vision's own height estimate
        self.joint_state = None
        self.pending = None
        self.last_refresh = 0.0
        self.last_processed = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.height_pubs = {c: self.create_publisher(Float32, f'/depth_bead_height/{c}', 1)
                            for c in COLORS}
        self.fill_pubs = {c: self.create_publisher(Float32, f'/depth_fill_fraction/{c}', 1)
                          for c in COLORS}
        self.bead_points_pub = self.create_publisher(PointCloud2, '/bead_points', 1)

        self.create_subscription(PointCloud2, CLOUD_TOPIC, self.pointcloud_callback, 1)
        self.create_subscription(JointState, '/joint_states', self._joint_state_callback, 1)
        for color in COLORS:  # cup_vision's own estimate, only used for the log
            self.create_subscription(
                Float32, f'/bead_height/{color}',
                lambda msg, color=color: self.image_estimate.__setitem__(color, msg.data), 1)

        self.cup_cli = self.create_client(GetCupPositions, CUP_SERVICE)
        self.create_service(Trigger, '/bead_level/refresh', self._refresh_service)
        self.create_timer(1.0, self._refresh_timer)

        self.get_logger().info(f'Measuring bead depth for {COLORS}, waiting for {CUP_SERVICE}')

    # -----------------------------------------------------------------------
    # Getting cup positions from cup_vision
    # -----------------------------------------------------------------------
    def _refresh_timer(self):
        if not self.cups or time.monotonic() - self.last_refresh >= self.refresh_period:
            self.refresh_positions()

    def _refresh_service(self, request, response):
        response.success = self.refresh_positions()
        response.message = 'Asked cup_vision for the cup positions' if response.success \
            else 'Could not ask cup_vision (service not ready or a request is still pending)'
        return response

    def refresh_positions(self):
        if self.pending is not None and not self.pending.done():
            return False
        if not self.cup_cli.service_is_ready():
            self.get_logger().info(f'Waiting for {CUP_SERVICE}...', throttle_duration_sec=5.0)
            return False
        self.last_refresh = time.monotonic()
        self.pending = self.cup_cli.call_async(GetCupPositions.Request())
        self.pending.add_done_callback(self._on_positions)
        return True

    def _on_positions(self, future):
        response = future.result()
        if response is None:
            return
        cups = {}
        for color in COLORS:
            position = getattr(response.cups, color)
            if any(math.isnan(v) for v in (position.x, position.y)):
                continue
            cups[color] = (float(position.x), float(position.y))
            old = self.cups.get(color)
            if old is None:
                self.get_logger().info(
                    f'{color} cup at ({position.x:.3f}, {position.y:.3f})')
            elif math.dist(old, cups[color]) > self.cup_moved_reset:
                self.get_logger().info(f'{color} cup moved, starting its history over')
                self.histories[color].clear()
        self.cups = cups

    # -----------------------------------------------------------------------
    # Measuring
    # -----------------------------------------------------------------------
    def _joint_state_callback(self, msg):
        self.joint_state = msg

    def _arm_stopped(self):
        js = self.joint_state
        return js is None or all(abs(v) < STOPPED_SPEED for v in js.velocity)

    def pointcloud_callback(self, msg):
        if time.monotonic() - self.last_processed < 1.0 / self.max_rate_hz:
            return
        if not self.cups:
            self.get_logger().info('No cup positions from cup_vision yet (has the sweep run?)',
                                   throttle_duration_sec=5.0)
            return
        if self.stationary_only and not self._arm_stopped():
            return

        depth = self.cup_height - self.cup_floor_thickness
        if depth <= 0.0:
            self.get_logger().error('cup_height must be bigger than cup_floor_thickness')
            return

        # Use the transform from when the cloud was taken, not the latest one
        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.1))
        except TransformException as ex:
            self.get_logger().warn(f'Could not transform {msg.header.frame_id} to '
                                   f'{self.target_frame}: {ex}', throttle_duration_sec=2.0)
            return
        self.last_processed = time.monotonic()

        raw = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        points = np.column_stack((raw['x'], raw['y'], raw['z'])).astype(np.float64)
        t, q = tf.transform.translation, tf.transform.rotation
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        points = points @ rotation.T + np.array([t.x, t.y, t.z])

        # Only keep points near some cup, so the per-cup work below stays cheap
        reach = self.cup_radius + self.rim_band + 0.02
        centers = np.array(list(self.cups.values()))
        lo, hi = centers.min(axis=0) - reach, centers.max(axis=0) + reach
        near = points[(points[:, 0] >= lo[0]) & (points[:, 0] <= hi[0])
                      & (points[:, 1] >= lo[1]) & (points[:, 1] <= hi[1])]

        bead_clouds, summary = [], []
        for color, (x, y) in self.cups.items():
            result = measure_cup(near, x, y, self.cup_radius, self.rim_band, self.bead_radius,
                                 depth, self.rim_z, self.min_points)
            if result[0] is None:
                self.get_logger().warn(f'{color}: {result[1]}', throttle_duration_sec=2.0)
                continue
            bead_height, _, _, inside = result
            self.histories[color].append(bead_height)
            bead_clouds.append(inside)

            # Median over the last few frames so the reading doesn't jitter
            smooth = float(np.median(self.histories[color]))
            self.height_pubs[color].publish(Float32(data=smooth))
            self.fill_pubs[color].publish(Float32(data=smooth / depth))

            text = f'{color}: {smooth * 100:.1f} cm ({smooth / depth:.0%})'
            if color in self.image_estimate:
                text += f', image estimate {self.image_estimate[color] * 100:.1f} cm'
            summary.append(text)

        if bead_clouds:
            header = msg.header
            header.frame_id = self.target_frame
            self.bead_points_pub.publish(
                pc2.create_cloud_xyz32(header, np.vstack(bead_clouds).astype(np.float32).tolist()))
            self.get_logger().info('Bead height: ' + '; '.join(summary), throttle_duration_sec=2.0)

    def _on_parameter_update(self, params):
        for param in params:
            if param.name in FLOAT_PARAMS:
                setattr(self, param.name, float(param.value))
            elif param.name in INT_PARAMS:
                setattr(self, param.name, int(param.value))
        return SetParametersResult(successful=True)


def main(args=None):
    rclpy.init(args=args)
    node = BeadLevel()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
