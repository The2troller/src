#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from geometry_msgs.msg import Pose


class ClientNode(Node):

    def __init__(self):
        super().__init__("client_node")
        self.started = False
        self.waiting_displacement = False

        self.publisher = self.create_publisher(Empty, "/explore", 10)
        self.subscription_goal = self.create_subscription(Pose, "/displacement", self.receive_pos, 10)
        self.retry_timer = self.create_timer(0.5, self.kickstart)

    def kickstart(self):
        if not self.started:
            self.waiting_displacement = True
            self.publisher.publish(Empty())

    def receive_pos(self, msg: Pose):
        if not self.started:
            self.started = True
            self.retry_timer.cancel()

        self.waiting_displacement = True
        self.publisher.publish(Empty())


def main(args=None):
    rclpy.init(args=args) #? Inicializa ROS
    node = ClientNode() #? Instancia de un nodo de clase MyNode
    rclpy.spin(node) #? Permite ejecución continua de un nodo
    rclpy.shutdown() #? Cierra el nodo al terminar la ejecución
    


if __name__ == "__main__":
    main()
