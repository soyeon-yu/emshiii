import rclpy

from rclpy.node import Node

from rclpy.executors import (
    MultiThreadedExecutor
)

from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup
)

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

import motor

from odom_publisher import (
    OdomPublisher
)

from follower_safety_node import (
    FollowerSafetyNode
)


# 로봇 기본 설정
TRACK_WIDTH = 0.378

# 속도와 모터 명령값 변환 설정
CMD_PER_MPS = 1797.0
MOTOR_LIMIT = 500

# 곡선 주행 시 안쪽 바퀴 속도에 따른 제자리 회전 전환 기준
INNER_MIN = 0.10
INNER_EXIT = 0.125
W_MIN = 0.08

# 제자리 회전 시 바퀴에 전달하는 최소 명령값
ROT_MIN_CMD = 80


class CmdVelToMotor(Node):

    """
    /cmd_vel을 좌우 바퀴의 모터 명령으로 변환한다.
    긴급정지 요청이 들어오면 모터를 정지시킨다.
    """

    def __init__(self):

        super().__init__(
            "cmd_vel_to_motor"
        )

        # 속도 명령과 긴급정지 명령이 동시에 실행되지 않도록 설정
        self.cmd_group = (
            MutuallyExclusiveCallbackGroup()
        )

        self.emergency_stop = False
        self.pivot_lock = False

        self.cmd_sub = (
            self.create_subscription(
                Twist,
                "/cmd_vel",
                self.cmd_callback,
                10,
                callback_group=self.cmd_group
            )
        )

        self.estop_sub = (
            self.create_subscription(
                Bool,
                "/app/emergency_stop",
                self.emergency_stop_callback,
                10,
                callback_group=self.cmd_group
            )
        )

        self.get_logger().info(
            "cmd_vel_to_motor started"
        )

        self.get_logger().info(
            "Emergency Stop subscriber: "
            "/app/emergency_stop"
        )

    # 긴급정지 상태 처리
    def emergency_stop_callback(
        self,
        msg
    ):

        enabled = bool(
            msg.data
        )

        if enabled:

            if not self.emergency_stop:

                self.get_logger().error(
                    "EMERGENCY STOP ACTIVATED"
                )

            self.emergency_stop = True

            # 긴급정지 시 모터에 즉시 정지 명령 전달
            stop_ok = (
                motor.stop_robot()
            )

            if not stop_ok:

                self.get_logger().error(
                    "긴급정지 모터 명령 전송 실패"
                )

            return

        if self.emergency_stop:

            self.get_logger().warning(
                "EMERGENCY STOP RELEASED"
            )

        self.emergency_stop = False

        # 긴급정지 해제 후 새로운 속도 명령이 들어와야 다시 주행


    # 속도 명령을 모터 명령으로 변환
    def cmd_callback(
        self,
        msg
    ):

        # 긴급정지 상태에서는 주행 명령 차단
        if self.emergency_stop:

            motor.stop_robot()

            self.get_logger().warning(
                "[E-STOP] /cmd_vel blocked"
            )

            return

        linear = (
            msg.linear.x
        )

        angular = (
            msg.angular.z
        )

        # 안쪽 바퀴의 속도가 너무 느려지면 제자리 회전으로 전환
        a = abs(angular)
        if a > W_MIN and linear >= 0.0:
            inner = linear - a * TRACK_WIDTH / 2.0

            if self.pivot_lock:
                # 안쪽 바퀴 속도가 해제 기준을 넘을 때까지 제자리 회전 유지
                if inner > INNER_EXIT:
                    self.pivot_lock = False
                else:
                    linear = 0.0

            elif linear > 0.0 and inner < INNER_MIN:
                self.pivot_lock = True
                linear = 0.0

        else:
            self.pivot_lock = False

        # 차동구동 방식에 따른 좌우 바퀴 속도 계산
        left_speed = (
            linear
            - angular
            * TRACK_WIDTH
            / 2.0
        )

        right_speed = (
            linear
            + angular
            * TRACK_WIDTH
            / 2.0
        )

        # 바퀴 속도를 모터 명령값으로 변환
        left_cmd = int(
            left_speed
            * CMD_PER_MPS
        )

        right_cmd = int(
            right_speed
            * CMD_PER_MPS
        )

        # 제자리 회전 시 최소 모터 명령값 적용
        if linear == 0.0 and abs(angular) >= 0.05:
            sign = 1 if angular > 0 else -1
            mag = max(abs(left_cmd), ROT_MIN_CMD)
            left_cmd = -sign * mag
            right_cmd = sign * mag

        # 모터 명령값을 최대 범위 내로 제한
        left_cmd = max(
            -MOTOR_LIMIT,
            min(
                MOTOR_LIMIT,
                left_cmd
            )
        )

        right_cmd = max(
            -MOTOR_LIMIT,
            min(
                MOTOR_LIMIT,
                right_cmd
            )
        )

        # ESP32로 좌우 모터 명령 전송
        motor.send_motor(
            left_cmd,
            right_cmd
        )

        print(
            f"[CMD_VEL] "
            f"linear={linear:.3f} "
            f"angular={angular:.3f} "
            f"CMD=({left_cmd},{right_cmd})"
        )


def main(args=None):

    rclpy.init(
        args=args
    )

    # ROS2 노드 생성
    cmd_node = (
        CmdVelToMotor()
    )

    odom_node = (
        OdomPublisher()
    )

    safety_node = (
        FollowerSafetyNode()
    )

    # 여러 노드의 Callback을 처리하는 Executor
    executor = (
        MultiThreadedExecutor(
            num_threads=4
        )
    )

    executor.add_node(
        cmd_node
    )

    executor.add_node(
        odom_node
    )

    executor.add_node(
        safety_node
    )

    try:

        executor.spin()

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():

            executor.spin_once(
                timeout_sec=0.2
            )

        # 종료 시 모터 정지 및 연결 해제
        motor.stop_robot()

        motor.close_motor()

        # 노드 종료
        cmd_node.destroy_node()

        odom_node.destroy_node()

        safety_node.destroy_node()


        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()
