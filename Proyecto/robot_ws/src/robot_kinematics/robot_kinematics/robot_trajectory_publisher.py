#!/usr/bin/env python3

"""
Nodo de ROS2 que recibe metas cartesianas para el E.F del Robot Manipulador:
- Calcula una trayectoria suave mediante la clase Kinematics.py (ángulos que debe tener cada junta en cada instante)
- Publica posiciones deseadas en cada junta de forma periódica (cada dt segundos para que se mueva poco a poco)
"""

import rclpy
from rclpy.node import Node
from robot_kinematics.Kinematics import Robot
from geometry_msgs.msg import Twist, PointStamped
from sensor_msgs.msg import JointState

class PublicadorTrayectoria(Node):

  """
  Nodo que se encarga de:
  - Recibir las metas
  - Calcular la trayectoria para llegar a ellas
  - Publicar la trayectoria poco a poco usando como punto de partido el estado actual de las juntas
  """

  def __init__(self):

    """Inicializa el modelo cinemático, suscriptores, publicador y variables de estado"""

    super().__init__("nodo_publicador")
    
    # 1. Modelo Cinemático -> Instanciar robot
    self.robot = Robot()
    
    # 2. Suscriptores y Publicador
    # Metas recibidas como Twist (x, z, beta) o clic en Rviz (x, z)
    self.sub_twist = self.create_subscription(Twist, 
                                              "/goals_twist",
                                              self.twist_callback,
                                              1)  # Solo se guarda el mensaje más reciente de la cola
    # Suscriptor para posiciones deseadas (Point)
    self.sub_ps = self.create_subscription(PointStamped, 
                                            "/clicked_point",
                                            self.ps_callback,
                                            1)
    
    # Publicador estado de las juntas deseado
    self.js_pub = self.create_publisher(JointState, 
                                        "/joint_states_goals",
                                        1) 
    
    # Suscriptor a estado de las juntas actual (punto de partida de cada trayectoria)
    self.js_sub = self.create_subscription(
      JointState,"/joint_states",
      self.js_callback, 10)

    # 3. Estado de Ejecución
    self.is_moving = False  # is_moving evita que se encimen dos trayectorias
    # Mensaje de estado de las juntas para cada publicación
    self.joint_state_msg = JointState()
    self.joint_state_msg.name = ["shoulder_joint",
                                 "arm_joint",
                                 "forearm_joint"]
  

  # Callback de posición deseada como twist
  def twist_callback(self, msg:Twist):

    """
    - Procesa una meta recibida en /goals_twist (linear.x -> x, linear.z -> z, angular.y -> beta)
    - Calcula la trayectoria
    - Muestra gráficas
    - Inicia el envío de ángulos de las juntas
    """

    # Ignora nuevas metas mientras exista una trayectoria en ejecución
    if self.is_moving:
      return
    self.is_moving = True
    self.get_logger().info("Posición recibida: {}".format(str(msg.linear)))

    # Calcula la trayectoria desde los ángulos actuales hasta la meta
    self.robot.def_tray(
      th_i=(self.js_current.position[0],
            self.js_current.position[1],
            self.js_current.position[2]), 
      xi_f=(msg.linear.x, 
            msg.linear.z, 
            msg.angular.y))
    
    # Mensaje de aviso en la terminal sobre la posición final del E.F y de las juntas
    self.get_logger().info("Posición final EF: {}".format
    (self.robot.xi_m[:, self.robot.muestras - 1]))

    self.get_logger().info("Posición final juntas: {}".format
    (self.robot.th_m[:, self.robot.muestras - 1]))

    # Grafica trayectoria
    self.robot.imp_tray()
    self.robot.imp_junt()
    
    # Publicando trayectoria de las juntas (muestra por muestra cada dt segundos)
    self.current_pos = 0  # Se inicia en la muestra 0
    self.timer_pub = self.create_timer(self.robot.dt,self.timer_pub_callback)
  
  # Callback de posición deseada como PointStamped
  def ps_callback(self, msg:PointStamped):

    """
    - Procesa una meta recibida en /clicked_point desde RViz (point.x -> x, point.z -> z, beta fijo en 0)
    - Calcula la trayectoria
    - Inicia el envío de angulos de las juntas
    """

    # Ignora nuevas metas mientras exista una trayectoria en ejecución
    if self.is_moving:
      return
    self.is_moving = True
    self.get_logger().info("Posición recibida: {}".format(str(msg.point)))
    
    # Calcula la trayectoria desde los ángulos actuales hasta el punto seleccionado
    self.robot.def_tray(
      th_i=(self.js_current.position[0],
            self.js_current.position[1],
            self.js_current.position[2]), 
      xi_f=(msg.point.x, 
            msg.point.z, 
            0))
    self.get_logger().info("Posición final EF: {}".format
    (self.robot.xi_m[:, self.robot.muestras - 1]))

    self.get_logger().info("Posición final juntas: {}".format
    (self.robot.th_m[:, self.robot.muestras - 1]))
    #self.robot.imp_tray()
    #self.robot.imp_junt()
    
    # Publicando trayectoria de las juntas (muestra por muestra cada dt segundos)
    self.current_pos = 0
    self.timer_pub = self.create_timer(self.robot.dt,self.timer_pub_callback)


  def timer_pub_callback(self):

    """
    - Publica cada dt segundos una columna de ángulos de th_m (los 3 ángulos de ese instante) en /joint_states_goals
    - Al completar las muestras detiene el temporizador y libera el bloqueo is_moving para una nueva meta
    """
     
    # Agregar marca de tiempo
    self.joint_state_msg.header.stamp = self.get_clock().now().to_msg()
    # Agregar posición de las juntas: columna current_pos de th_m
    self.joint_state_msg.position = [
      float(self.robot.th_m[0, self.current_pos]),
      float(self.robot.th_m[1, self.current_pos]),
      float(self.robot.th_m[2, self.current_pos])]
    # Publicar
    self.js_pub.publish(self.joint_state_msg)
    # Incrementar posición actual
    self.current_pos += 1
    # Liberar el movimiento del robot cuando llegue a la última
    if self.current_pos == (self.robot.muestras - 1):  # El temporizador se detiene justamente antes de publicar la muestra final
      self.is_moving = False
      self.timer_pub.destroy()
  
  def js_callback(self, msg:JointState):
    """Almacena el último mensaje de /joint_states como estado actual de las juntas que será el punto de partida de la siguiente trayectoria"""
    # Guardar en una variable el estado actual de las juntas
    self.js_current = msg

def main():
  """Inicializa ROS 2, mantiene activo el nodo PublicadorTrayectoria y lo cierra con Ctrl+C."""
  try:
    rclpy.init()
    publicador = PublicadorTrayectoria()
    rclpy.spin(publicador)
    rclpy.shutdown()
  except KeyboardInterrupt as e:
    print(e) 
if __name__ == "__main__":
  main()
  