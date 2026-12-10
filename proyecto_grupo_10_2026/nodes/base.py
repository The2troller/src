#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from geometry_msgs.msg import Pose


class Base(Node):

    def __init__(self):
        super().__init__("Base_node")
        self.started = False
        self.waiting_displacement = False

        self.publisher = self.create_publisher(Empty, "/explore", 10)
        self.subscription_goal = self.create_subscription(Pose, "/displacement", self.callback, 10)

    def callback(self, msg: Pose):
        pass


def main(args=None):
    rclpy.init(args=args) #? Inicializa ROS
    node = Base() #? Instancia de un nodo de clase MyNode
    rclpy.spin(node) #? Permite ejecución continua de un nodo
    rclpy.shutdown() #? Cierra el nodo al terminar la ejecución
    


if __name__ == "__main__":
    main()
