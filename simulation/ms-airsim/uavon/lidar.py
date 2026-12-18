"""AirSim lidar for MIGHTY's local obstacle grid. Separate from RAVEN RGB-D."""

import numpy as np


def body_points(values):
    # AirSim SensorLocalFrame, zero sensor extrinsics. FRD -> ROS FLU.
    xyz = np.asarray(values, dtype=np.float32).reshape(-1, 3)
    valid = np.isfinite(xyz).all(axis=1) & (np.einsum("ij,ij->i", xyz, xyz) > 0.35**2)
    points = xyz[valid]
    points[:, 1:] *= -1
    return points


def main():
    import time

    import airsim
    import rclpy
    from msgpackrpc.error import RPCError, TransportError
    from msgpackrpc.error import TimeoutError as RpcTimeoutError
    from sensor_msgs.msg import PointCloud2, PointField

    rclpy.init()
    node = rclpy.create_node("uavon_mighty_lidar")
    pub = node.create_publisher(PointCloud2, "/robot_1/sensors/mighty_lidar/points", 1)
    client = airsim.MultirotorClient(timeout_value=3)
    fields = [
        PointField(name=k, offset=i * 4, datatype=PointField.FLOAT32, count=1)
        for i, k in enumerate("xyz")
    ]
    stamp = None
    last_log = 0
    last_publish = None
    while rclpy.ok():
        start = time.monotonic()
        if last_publish is not None and start - last_publish > 5:
            raise RuntimeError("No fresh MIGHTY lidar scan in five seconds")
        try:
            scan = client.getLidarData("mighty_lidar", "robot_1")
        except (OSError, RPCError, RpcTimeoutError, TransportError) as error:
            node.get_logger().warning(str(error), throttle_duration_sec=5.0)
            time.sleep(1)
            client = airsim.MultirotorClient(timeout_value=3)
            continue
        if scan.time_stamp != stamp and len(scan.point_cloud) >= 3:
            stamp = scan.time_stamp
            points = body_points(scan.point_cloud)
            if len(points):
                msg = PointCloud2(
                    height=1,
                    width=len(points),
                    fields=fields,
                    point_step=12,
                    row_step=12 * len(points),
                    is_dense=True,
                    data=points.tobytes(),
                )
                msg.header.frame_id = "base_link"
                msg.header.stamp = node.get_clock().now().to_msg()
                pub.publish(msg)
                last_publish = time.monotonic()
                if start - last_log > 10:
                    print(
                        "Lidar points",
                        len(points),
                        "subscribers",
                        pub.get_subscription_count(),
                        flush=True,
                    )
                    last_log = start
        time.sleep(max(0.0, 0.095 - (time.monotonic() - start)))


if __name__ == "__main__":
    main()
