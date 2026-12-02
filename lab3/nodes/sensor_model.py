#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Pose
import numpy as np
from scipy import ndimage
import matplotlib.pyplot as plt


class Sensor_node(Node): # basicamente creamos el nodo de nuestro sensor, el cual ira trabajando
# con los datos que vamos obteniendo

    def __init__(self):
        super().__init__("sensor_model")
        self.setup_parameters()
        self.init_communications()

    def setup_parameters(self):
        self.sigma = 0.05
        self.distancia_evaluar = 3
        self.mapa = None
        self.distancias = None
        self.angulos = None
        self.real_pose = None

    def init_communications(self): # nos suscribimos a los 3 topicos que nos dan info
        self.subscription_map = self.create_subscription(OccupancyGrid, "/world_map", self.map_rec, 1)
        self.subscription_scan = self.create_subscription(LaserScan, "/scan", self.scan_rec, 1)
        self.subscription_pose = self.create_subscription(Pose, "/real_pose", self.pose_rec, 1)

    def map_rec(self, msg): # literalmente la creacion del mapa, con la info que llega de  world map
        # y decidimos que puntos vamos a probar y posicionamos estos pixeles en metro
        self.res = msg.info.resolution
        self.ox = msg.info.origin.position.x
        self.oy = msg.info.origin.position.y
        self.h = msg.info.height
        self.w = msg.info.width
        self.mapa = np.array(msg.data).reshape(self.h, self.w)
        # distancia de cada celda a la pared mas cercana y junto con su prob de gaussiana
        dist = ndimage.distance_transform_edt(self.mapa != 100) * self.res
        self.campo = np.exp(-dist**2 / (2 * self.sigma**2))
        filas, cols = np.nonzero(self.mapa == 0)
        sel = (filas % self.distancia_evaluar == 0) & (cols % self.distancia_evaluar == 0)
        self.filas = filas[sel]
        self.cols = cols[sel]
        self.px = self.ox + self.cols * self.res
        self.py = self.oy + self.filas * self.res

    def scan_rec(self, msg): # de todos los rayos del lidar que trazamos guardamos los que ven una pared
    # menores a range_max con su distancia y su angulo
        distancias = []
        angulos = []
        for i in range(0, len(msg.ranges), 2):
            distancia = msg.ranges[i]
            if distancia < msg.range_max:
                distancias.append(distancia)
                angulos.append(msg.angle_min + i * msg.angle_increment)
        self.distancias = np.array(distancias)
        self.angulos = np.array(angulos)

    def pose_rec(self, msg):  # basicamente la posicion real del robot 
        orientacion = msg.orientation
        angulo_robot = np.arctan2(2.0 * (orientacion.w * orientacion.z + orientacion.x * orientacion.y),
                                  1.0 - 2.0 * (orientacion.y * orientacion.y + orientacion.z * orientacion.z))
        self.real_pose = [msg.position.x, msg.position.y, angulo_robot]


    def likelihood(self, x, y, theta): # basicamente el modelo para cada pose vemos donde caeria cada rayo
    # y que tan cerca de una pared queda x y theta son arreglos (una pose por posicion)
        x_final = x[:, None] + self.distancias * np.cos(theta[:, None] + self.angulos)
        y_final = y[:, None] + self.distancias * np.sin(theta[:, None] + self.angulos)
        # pasamos de metros a pixel si se sale del mapa lo dejamos en el borde
        columnas = np.clip(((x_final - self.ox) / self.res).astype(int), 0, self.w - 1)
        filas = np.clip(((y_final - self.oy) / self.res).astype(int), 0, self.h - 1)
        probs = self.campo[filas, columnas]
        # sumamos logs en vez de multiplicar porque si no da 0
        return np.sum(np.log(probs + 1e-6), axis=1)

    def graficar(self): # probamos todas las poses con theta 0 y pintamos el mapa segun su probabilidad
        if self.mapa is None or self.distancias is None:
            return
        log_probs = self.likelihood(self.px, self.py, np.zeros(len(self.px)))
        probs = np.exp(log_probs - np.max(log_probs)) # normalizamos para que el max sea 1
        imagen = np.full((self.h // self.distancia_evaluar + 1, self.w // self.distancia_evaluar + 1), np.nan)
        imagen[self.filas // self.distancia_evaluar, self.cols // self.distancia_evaluar] = probs
        limites = [self.ox, self.ox + self.w * self.res, self.oy, self.oy + self.h * self.res]
        plt.clf()
        plt.imshow(self.mapa, cmap="gray_r", origin="lower", extent=limites)
        plt.imshow(imagen, cmap="jet", origin="lower", extent=limites, alpha=0.8)
        plt.colorbar()
        if self.real_pose != None: # dibujamos el robot real para comparar
            x, y, angulo = self.real_pose
            plt.plot(x, y, "wo", markersize=10, markeredgecolor="k")
            plt.plot([x, x + 0.15 * np.cos(angulo)], [y, y + 0.15 * np.sin(angulo)], "w-")
        plt.title("Likelihood field testeo")


def main(args=None):
    rclpy.init(args=args)
    node = Sensor_node()
    plt.ion()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        node.graficar()
        plt.pause(0.1)
    rclpy.shutdown()


if __name__ == "__main__":
    main()