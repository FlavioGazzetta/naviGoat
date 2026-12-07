import math
from array import array

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener


def filter_rear_sector(cloud, rotation, half_angle_deg=45.0):
    if not cloud.width or not cloud.height:
        return cloud

    shape = (cloud.height, cloud.width)
    strides = (cloud.row_step, cloud.point_step)
    fields = {field.name: field for field in cloud.fields}
    float_formats = {PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8'}
    byte_order = '>' if cloud.is_bigendian else '<'
    coordinates = []
    for axis in ('x', 'y', 'z'):
        field = fields[axis]
        coordinates.append(np.ndarray(shape, dtype=byte_order + float_formats[field.datatype], buffer=cloud.data, offset=field.offset, strides=strides))
    x, y, z = coordinates

    # rotate axes for bearing while keeping lidar origin
    qx, qy, qz, qw = rotation.x, rotation.y, rotation.z, rotation.w
    forward = (1 - 2 * (qy * qy + qz * qz)) * x + 2 * (qx * qy - qz * qw) * y + 2 * (qx * qz + qy * qw) * z
    left = 2 * (qx * qy + qz * qw) * x + (1 - 2 * (qx * qx + qz * qz)) * y + 2 * (qy * qz - qx * qw) * z
    # drop the wedge straight behind: half_angle_deg either side of directly back (45 = the rear 90 degrees)
    keep = ~((forward < 0) & (np.abs(left) <= -forward * math.tan(math.radians(half_angle_deg))))

    # compact whole point records to preserve intensity, timing and padding
    records = np.ndarray(shape, dtype=f'V{cloud.point_step}', buffer=cloud.data, strides=strides)
    retained = records[keep]
    filtered = PointCloud2(
        header=cloud.header,
        height=1,
        width=retained.size,
        fields=cloud.fields,
        is_bigendian=cloud.is_bigendian,
        point_step=cloud.point_step,
        row_step=retained.size * cloud.point_step,
        is_dense=cloud.is_dense,
    )
    filtered.data = array('B', retained.tobytes())
    return filtered


class RearCloudFilter(Node):
    def __init__(self):
        super().__init__('rear_cloud_filter')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(PointCloud2, '/unilidar/cloud_rear_filtered', 1)
        self.subscription = self.create_subscription(PointCloud2, '/unilidar/cloud', self.on_cloud, qos_profile_sensor_data)
        # how wide the dropped wedge is, either side of straight back. 45 = the rear 90 degrees. Must be under 90
        self.half_angle_deg = min(float(self.declare_parameter('rear_half_angle_deg', 45.0).value), 89.0)

    def on_cloud(self, cloud):
        try:
            mount = self.tf_buffer.lookup_transform('base_link', cloud.header.frame_id, Time())
        except TransformException as error:
            self.get_logger().warning(f'Waiting for LiDAR mount transform: {error}', throttle_duration_sec=5.0)
            return

        filtered = filter_rear_sector(cloud, mount.transform.rotation, self.half_angle_deg)
        if filtered.width and filtered.height:
            self.publisher.publish(filtered)


def main():
    rclpy.init()
    node = RearCloudFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
