#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

import math as m
from math import pi as PI
import numpy as np
import matplotlib.pyplot as plt

from rover_msgs.msg import ArmMsg 

class ArmSimulation(Node):
    
    def __init__(self):
        super().__init__("arm_simulation")
        
        self.goal_velocity = self.create_subscription(
            ArmMsg, "/rover/arm/joints_cmd", self.goalVelocityCallback, 10)

        self.current_position_publisher = self.create_publisher(
            ArmMsg, "/rover/arm/joints_status", 10)

        self.JL_pos = 0.0
        self.J1_pos = 0.0
        self.J2_pos = PI / 2
        self.Gripper = 0.0

        self.linearJointVelocity = 0.0
        self.shoulderJointVelocity = 0.0
        self.elbowJointVelocity = 0.0
        self.gripperJointVelocity = 0.0

        self.dt = 0.1

    def goalVelocityCallback(self, msg):
        assert len(msg.target_speed) >= 5, f"Expected at least 5 elements in ArmMsg.data, got {len(msg.target_speed)}"

        self.get_logger().info(f"Received target speeds: {msg.target_speed}")

        self.linearJointVelocity = msg.target_speed[ArmMsg.JL]
        self.shoulderJointVelocity = msg.target_speed[ArmMsg.J1]
        self.elbowJointVelocity = msg.target_speed[ArmMsg.J2]
        self.gripperJointVelocity = msg.target_speed[ArmMsg.GRIPPER_TILT]

        self.JL_pos += self.linearJointVelocity * self.dt
        self.J1_pos += self.shoulderJointVelocity * self.dt
        self.J2_pos += self.elbowJointVelocity * self.dt
        self.Gripper += self.gripperJointVelocity * self.dt

        qPosition = np.array([
            self.JL_pos,
            self.J1_pos,
            self.J2_pos,
            self.Gripper
        ])

        pointPos = self.computeDirectKin(qPosition)
        self.publish_joint_positions()

    def publish_joint_positions(self):
        msg = ArmMsg()
        msg.current_position = [
            self.JL_pos,    # JL
            0.0,            # BASE (unused)
            self.J1_pos,    # J1
            self.J2_pos,    # J2
            self.Gripper,   # GRIPPER_TILT
            0.0,            # Extra (maybe wrist or finger)
            0.0             # Extra
        ]

        self.current_position_publisher.publish(msg)

        qPosition = np.array([
            msg.current_position[ArmMsg.JL],
            msg.current_position[ArmMsg.J1],
            msg.current_position[ArmMsg.J2],
            msg.current_position[ArmMsg.GRIPPER_TILT]
        ])
        pointPos = self.computeDirectKin(qPosition)

    def computeDirectKin(self, qPosition):
        pointPos = np.zeros((4, 3))
        
        J1 = 0.41
        J2 = 0.41
        J3 = 0.15
        
        q0 = qPosition[0]  # JL
        q1 = qPosition[1]  # J1
        q2 = qPosition[2]  # J2
        q3 = qPosition[3]  # Gripper tilt
        
        pointPos[0, 0] = q0
        pointPos[0, 1] = 0.0
        pointPos[0, 2] = 0.0        
        
        pointPos[1, 0] = q0
        pointPos[1, 1] = J1 * m.sin(q1)
        pointPos[1, 2] = J1 * m.cos(q1)
        
        pointPos[2, 0] = q0
        pointPos[2, 1] = J1 * m.sin(q1) + J2 * m.sin(q1 + q2)
        pointPos[2, 2] = J1 * m.cos(q1) + J2 * m.cos(q1 + q2)
        
        pointPos[3, 0] = q0
        pointPos[3, 1] = J1 * m.sin(q1) + J2 * m.sin(q1 + q2) + J3 * m.sin(q1 + q2 + q3)
        pointPos[3, 2] = J1 * m.cos(q1) + J2 * m.cos(q1 + q2) + J3 * m.cos(q1 + q2 + q3)

        return pointPos


def main(args=None):
    rclpy.init(args=args)
    node = ArmSimulation()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
