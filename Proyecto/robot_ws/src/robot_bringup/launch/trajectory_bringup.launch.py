#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python import get_package_share_directory
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
  """Genera la descripción de lanzamiento (LaunchDescription) de ROS 2.

  Localiza el modelo URDF y la configuración de RViz en el paquete
  'robot_description', procesa el archivo con Xacro y lanza los nodos
  de visualización, publicación de estado, cinemática y control de hardware.

  Returns:
    LaunchDescription: Objeto con los nodos configurados para su ejecución.
  """
  # --- 1. Localización de recursos del paquete ---
  description_path = get_package_share_directory("robot_description")
  urdf_path = description_path + "/urdf/robot_rrr.urdf"
  rviz_path = description_path + "/rviz/rviz.conf.rviz"

  # --- 2. Procesamiento del URDF con Xacro ---
  # Ejecuta xacro en tiempo de lanzamiento y guarda la salida como string
  # para evitar que ROS 2 intente interpretarlo como YAML.
  urdf_xacro = Command(["xacro ", urdf_path])
  urdf_param = {
    "robot_description": ParameterValue(urdf_xacro, value_type=str)
  }

  # --- 3. Definición de nodos ---
  # Abre RViz2 cargando la configuración visual preguardada (-d)
  rviz_node = Node(
    package="rviz2",
    executable="rviz2",
    arguments=["-d", rviz_path]
  )

  # Publica el modelo del robot y las transformaciones (TF) entre eslabones
  robot_description_node = Node(
    package="robot_state_publisher",
    executable="robot_state_publisher",
    parameters=[urdf_param]
  )

  # Ejecuta el nodo encargado de calcular y publicar trayectorias cinemáticas
  kinematics_node = Node(
    package="robot_kinematics",
    executable="trajectory_publisher"
  )

  # Ejecuta el nodo de interfaz que comunica ROS 2 con el hardware físico del robot
  hardware_node = Node(
    package="robot_hardware",
    executable="robot_hardware"
  )

  # --- 4. Ensamblaje del lanzamiento ---
  launch_description = LaunchDescription([
    rviz_node,
    robot_description_node,
    kinematics_node,
    hardware_node
  ])
  return launch_description