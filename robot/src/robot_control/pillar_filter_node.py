
#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan


class PillarFilterNode(Node):

    def __init__(self):
        super().__init__("pillar_filter_node")

        # 방향 보정이 끝난 라이다 데이터 구독
        self.subscription = self.create_subscription(
            LaserScan,
            "/scan_fixed",
            self.scan_callback,
            qos_profile_sensor_data
        )

        # 기둥을 제거한 라이다 데이터 발행
        self.publisher = self.create_publisher(
            LaserScan,
            "/scan_filtered",
            qos_profile_sensor_data
        )

        # 라이다 기준 기둥의 위치 (x, y)
        self.pillars = [
            (-0.138,  0.132),  # 왼쪽 기둥
            (-0.138, -0.132),  # 오른쪽 기둥
        ]

        # 기둥 주변에서 제거할 범위 (m)
        self.pillar_radius = 0.04

        # 기둥 주변 데이터 확인을 위한 범위 (m)
        self.diag_radius = 0.10

        self.last_log_time = self.get_clock().now()

        self.get_logger().info(
            "Pillar filter started: /scan_fixed -> /scan_filtered "
            f"(radius={self.pillar_radius} m)"
        )

    def nearest_pillar_distance(self, x, y):
        # 측정 위치와 가장 가까운 기둥 중심 사이의 거리 계산
        return min(
            math.hypot(x - px, y - py)
            for px, py in self.pillars
        )

    def is_pillar(self, x, y):

        # 측정 위치가 기둥 제거 범위에 포함되는지 확인
        for pillar_x, pillar_y in self.pillars:

            distance = math.hypot(
                x - pillar_x,
                y - pillar_y
            )

            if distance <= self.pillar_radius:
                return True

        return False

    def scan_callback(self, msg):

        output = LaserScan()

        # 기존 라이다 스캔 설정값 복사
        output.header = msg.header
        output.angle_min = msg.angle_min
        output.angle_max = msg.angle_max
        output.angle_increment = msg.angle_increment
        output.time_increment = msg.time_increment
        output.scan_time = msg.scan_time
        output.range_min = msg.range_min
        output.range_max = msg.range_max

        # 기존 거리 및 세기 데이터 복사
        filtered_ranges = list(msg.ranges)
        filtered_intensities = list(msg.intensities)
        has_intensities = len(filtered_intensities) == len(filtered_ranges)

        removed_count = 0
        near_count = 0

        for i, distance in enumerate(msg.ranges):

            # 유효하지 않은 거리값은 제외하지 않고 그대로 유지
            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance > msg.range_max:
                continue

            # 측정 각도와 거리를 이용해 x, y 좌표 계산
            angle = msg.angle_min + i * msg.angle_increment
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            # 기둥 중심 주변에 들어오는 측정값 개수 확인
            if self.nearest_pillar_distance(x, y) <= self.diag_radius:
                near_count += 1

            # 기둥 위치에 해당하는 측정값 제거
            if self.is_pillar(x, y):
                filtered_ranges[i] = float("inf")
                if has_intensities:
                    filtered_intensities[i] = 0.0
                removed_count += 1

        # 필터링한 데이터를 LaserScan 메시지로 발행
        output.ranges = filtered_ranges
        output.intensities = filtered_intensities

        self.publisher.publish(output)

        # 5초마다 제거된 데이터 개수 출력
        now = self.get_clock().now()

        if (now - self.last_log_time).nanoseconds >= 5_000_000_000:

            self.get_logger().info(
                f"removed={removed_count}, "
                f"within{int(self.diag_radius * 100)}cm={near_count}"
            )

            self.last_log_time = now


def main(args=None):

    rclpy.init(args=args)

    node = PillarFilterNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
