#!/usr/bin/env python3
from launch import LaunchDescription                              # Usado para devolver la lista launch description que devolverá el código
from launch_ros.actions import Node                               # Se importa el objeto Node de las acciones de ROS (para realizar acciones sobre el nodo)
from ament_index_python import get_package_share_directory        # Buscador inteligente de carpetas (para crear las rutas)
from launch.substitutions import Command                          # Se utiliza Command para ejecutar una acción antes de encender los nodos (xacro)
from launch_ros.parameter_descriptions import ParameterValue      # Se utiliza para enviar XML como str de forma específica

def generate_launch_description(): # Generación del launch description
  # Ruta del paquete robot_description
  description_path = get_package_share_directory("robot_description")   # Con ayuda de get_package_share_directory se busca la carpeta "robot_description"
  urdf_path = description_path + "/urdf/robot_rrr.urdf"     # Ruta de urdf completa (se pega a la anterior)
  rviz_path = description_path + "/rviz/rviz.conf.rviz"     # Ruta de rviz completa (se pega a la anterior) 
  urdf_xacro  = Command(["xacro ", urdf_path])              # Se ejecuta el xacro previamente a los nodos, para compatibilidad de "robot_description" con URDF
  urdf_param = {"robot_description": ParameterValue(urdf_xacro, value_type=str)}  # Modelo URDF como parámetro, se guarda como diccionario
  
  # Nodos
  rviz_node = Node(                    # Se activa el nodo de rviz
    package="rviz2",                   # Nombre de la carpeta en donde se encuentra el programa
    executable="rviz2",                # Nombre del programa a correr
    arguments=["-d", rviz_path])       # Argumentos: -d significa es un archivo de configuración de display y rviz path da la ruta de dicha configuración guardada
  
  # Robot description (publica urdf)
  robot_description_node = Node(          # Se activa el nodo estándar de robot_description_node
    package="robot_state_publisher",      # Nombre de Carpeta en donde se encuentra el programa
    executable="robot_state_publisher",   # Nombre del programa a correr
    parameters=[urdf_param])              # Se le envían como parámetros de inicialización al nodo el diccionario que contiene el URDF
  
  # Nodo de cinemática                    
  kinematics_node = Node(                 # Se activa el nodo kinematics_node
    package="robot_kinematics",           # Nombre de Carpeta en donde se encuentra el programa
    executable="trajectory_publisher")    # Nombre del programa a correr Nota: El cambio de nombre esta en setup, este es robot_trajectory_publisher
  
  # Nodo de hardware
  hardware_node = Node(                   # Se activa el nodo hardawre_node
    package="robot_hardware",             # Nombre de Carpeta en donde se encuentra el programa
    executable="robot_hardware")          # Nombre del programa a correr (robot actuators) que permite escuchar los comandos para movimiento deseados (goals)
                                          # y actualiza el estado de las juntas
  
  launch_description = LaunchDescription([    # Se definen los nodos que van a iniciar y como se van a configurar al ejecutar un archivo launch
    rviz_node, robot_description_node,        
    kinematics_node, hardware_node])           
  return launch_description                   # Retorna la lista de nodos a iniciar 
  