#!/usr/bin/env python3

"""
Se cargan las herramientas necesarias para crear un nodo en ROS2 que publique la trayectoria de las juntas del robot a partir de una posición final deseada, 
así como también la clase robot con el modelo matemático (desde Kinematics.py) y los formatos de mensajes para recibir coordenadas y publicar ángulos de las juntas.
"""
import rclpy
from rclpy.node import Node
from robot_kinematics.Kinematics import Robot
from geometry_msgs.msg import Twist, PointStamped
from sensor_msgs.msg import JointState


class PublicadorTrayectoria(Node):
  """
  Nodo de ROS2 encargado de recibir posiciones finales deseadas para el efector final 
  y publicar la trayectoria de las juntas del robot para alcanzar dicha posición.
  """

  def __init__(self):
    """
    Se inicializa el nodo publicador, sus suscriptores y publicadores, así como las variables de estado necesarias para el funcionamiento del nodo.
    """
    super().__init__("nodo_publicador")
    # Crea una instancia del modelo matemático del robot para trayectorias y cinemática
    self.robot = Robot()
    # Suscriptor que escucha metas de posición y orientación del efector final como Twist
    self.sub_twist = self.create_subscription(Twist, 
                                              "/goals_twist",
                                              self.twist_callback,
                                              1)
    # Suscriptor que escucha puntos seleccionados en RViz como PointStamped en el tópico /clicked_point
    self.sub_ps = self.create_subscription(PointStamped, 
                                            "/clicked_point",
                                            self.ps_callback,
                                            1)
    # Publicador que envía los ángulos deseados de cada articulación del robot al tópico /joint_states_goals para que el simulador o controlador los reciba y ejecute el movimiento
    self.js_pub = self.create_publisher(JointState, 
                                        "/joint_states_goals",
                                        1)
    # Suscriptor que monitorea continuamente la posición angular actual de las articulaciones del robot desde el tópico /joint_states para tener un estado actualizado de las juntas
    self.js_sub = self.create_subscription(
      JointState,"/joint_states",
      self.js_callback, 10)

    # Bandera de control que evita iniciar una nueva trayectoria mientras el robot aún se encuentra en movimiento hacia una posición final previamente establecida
    self.is_moving = False

    # Plantilla del mensaje JointState que se reutilizará cada envío, asignando los nombres exactos de las tres articulaciones definidas en el URDF del robot para garantizar que los ángulos se publiquen en el orden correcto y sean interpretados adecuadamente por el simulador o controlador.
    self.joint_state_msg = JointState()
    self.joint_state_msg.name = ["shoulder_joint",
                                 "arm_joint",
                                 "forearm_joint"]
    
  
  def twist_callback(self, msg:Twist):
    """
    Se activa al recibr un mensaje de tipo Twist que contiene la posición final deseada del efector final, y calcula la trayectoria de las juntas del robot para alcanzar esa posición.
    """
    # Si el robot ya está en movimiento, ignora la nueva orden para no interrumpir la trayectoria actual
    if self.is_moving:
      return
    self.is_moving = True
    self.get_logger().info("Posición recibida: {}".format(str(msg.linear)))

    #Calcula la trayectoria partiendo de los ángulos actuales (th_1) hacia la coordenada cartesiana (linear.x, linear.z, angular.y) del efector final deseada.
    self.robot.def_tray(
      th_i=(self.js_current.position[0],
            self.js_current.position[1],
            self.js_current.position[2]), 
      xi_f=(msg.linear.x, 
            msg.linear.z, 
            msg.angular.y))

    # Muestra en la terminal de ROS2 la postura final del efector final y de las juntas del robot para verificar que la trayectoria calculada es correcta antes de iniciar el movimiento.
    self.get_logger().info("Posición final EF: {}".format
    (self.robot.xi_m[:, self.robot.muestras - 1]))

    self.get_logger().info("Posición final juntas: {}".format
    (self.robot.th_m[:, self.robot.muestras - 1]))

    # Abre las ventanas gráficas de Matplotlib para visualizar la trayectoria del efector final y la evolución de los ángulos de las juntas a lo largo del tiempo
    self.robot.imp_tray()
    self.robot.imp_junt()
    # Reinicia el índice de muestras y crea un temporizador que publicará periódicamente los ángulos de las juntas calculados en la trayectoria hasta que se complete el movimiento.
    self.current_pos = 0
    self.timer_pub = self.create_timer(self.robot.dt,self.timer_pub_callback)

  
  def ps_callback(self, msg:PointStamped):
    """
    Funciona de manera similar al callback de Twist, pero este se activa cuando el usuario hace click en un punto dentro del entorno de RViz. 
    Como en un click no se puede especificar la orientación del efector final, se asume que el efector final debe estar orientado horizontalmente (ángulo de 0 radianes) al llegar a la posición deseada.
    """
    # Calcula y comienza a publicar una trayectoria a partir de un clic en RViz
    # Evita enviar una nueva trayectoria si el robot aún se encuentra en movimiento hacia una posición final previamente ordenada. 
    if self.is_moving:
      return
    self.is_moving = True
    self.get_logger().info("Posición recibida: {}".format(str(msg.point)))

    # Generna la trayectoria desde los ángulos actuales hasta el punto (x,z) seleccionado en RViz, asumiendo que el efector final debe estar orientado horizontalmente (ángulo de 0 radianes) al llegar a la posición deseada.
    self.robot.def_tray(
      th_i=(self.js_current.position[0],
            self.js_current.position[1],
            self.js_current.position[2]), 
      xi_f=(msg.point.x, 
            msg.point.z, 
            0))

    # Imprime en la terminal de ROS2 la postura final del efector final y de las juntas del robot
    self.get_logger().info("Posición final EF: {}".format
    (self.robot.xi_m[:, self.robot.muestras - 1]))

    self.get_logger().info("Posición final juntas: {}".format
    (self.robot.th_m[:, self.robot.muestras - 1]))
    #self.robot.imp_tray()
    #self.robot.imp_junt()

    # Inicia el envío periódico de los ángulos de las juntas calculados en la trayectoria hasta que se complete el movimiento.
    # Publicando trayectoria de las juntas
    self.current_pos = 0
    self.timer_pub = self.create_timer(self.robot.dt,self.timer_pub_callback)

  
  def timer_pub_callback(self): 
    """
    Publica periódicamente una muestra de ángulos articulares en /joint_states_goals 
    en cada ciclo del temporizador hasta completar la trayectoria.
    """
    # Actualiza la marca de tiempo del mensaje con el reloj actual de ROS2 para que el simulador o controlador pueda sincronizar correctamente la información de las juntas.
    self.joint_state_msg.header.stamp = self.get_clock().now().to_msg()

    # Extrae de la matriz th_m los tres ángulos correspondientes al índice actual de la trayectoria y los asigna al mensaje JointState para su publicación.
    self.joint_state_msg.position = [
      float(self.robot.th_m[0, self.current_pos]),
      float(self.robot.th_m[1, self.current_pos]),
      float(self.robot.th_m[2, self.current_pos])]
    # Publica el mensaje en el tópico /joint_states_goals para que el simulador o controlador reciba los ángulos de las juntas y ejecute el movimiento correspondiente.
    self.js_pub.publish(self.joint_state_msg)
    # Avanza el contador hacia la siguiente muestra de la trayectoria para la próxima iteración del temporizador.
    self.current_pos += 1
    # Al alcanzar la última muestra, libera la bandera de movimiento y detiene el temporizador para dejar el nodo listo para recibir nuevas órdenes de movimiento.
    if self.current_pos == (self.robot.muestras - 1):
      self.is_moving = False
      self.timer_pub.destroy()
  
  def js_callback(self, msg:JointState):
    """
    Almacena la lectura más reciente de las posiciones angulares de las juntas del robot para tener un estado actualizado y poder calcular trayectorias desde la posición actual.
    """
    self.js_current = msg


def main(): 
  """
  Inicializa el entonro de comunciaciones de ROS2, mantiene el nodo activo escuchando mensajes 
  y publicando trayectorias hasta que se interrumpe la ejecución con Ctrl+C, momento en el cual se cierra el nodo de manera ordenada.
  """
  # Inicializa ROS2 y mantiene en ejecución el nodo publicador hasta que se interrumpe con Ctrl+C
  try:
    rclpy.init()
    publicador = PublicadorTrayectoria()
    # Mantiene el programa activo procesando callbacks de suscriptores y publicadores hasta que se recibe una señal de interrupción (Ctrl+C)
    rclpy.spin(publicador)
    rclpy.shutdown()
  except KeyboardInterrupt as e:
    # Permite cerrar el nodo de manera ordenada al recibir una señal de interrupción (Ctrl+C) y muestra un mensaje indicando que se ha detenido la ejecución.
    print(e) 
if __name__ == "__main__":
  main()
