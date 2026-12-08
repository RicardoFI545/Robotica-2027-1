#!/usr/bin/env python3
from sympy import * # Se cargan dos librerías, sympy y matplotlib, para el manejo de álgebra simbólica y graficación respectivamente
import matplotlib.pyplot as plt

class Robot():
  """
  Clase Robot representa todo el modelo matemático del robot de 3 articulaciones, moviendose de lado. 
  """
  def __init__(self, l:tuple[float]=(0.3, 0.3, 0.3)): 
    """
    Inicialza el modelo simbólico del brazo robótico (cinemática directa, jacobiano inverso y polinomio), definiendo las longitudes de los eslabones y las variables 
    simbólicas para los ángulos de las articulaciones y las velocidades del efector final.
    """
    th1, th2, th3 = symbols("theta_1,theta_2,theta_3") # Se crean las 3 variables para los ángulos de cada articulación

    # Se "arma" el brazo pieza por pieza usando matrices de posición y giro:
    # De la base al primer eslabón (lo acomoda de lado a 90° y aplica el giro th1)
    T_0_1 = self.tr_h(gamma=pi/2,
                      act=th1)
    # De la primer articulación al segundo eslabón (avanza el largo de la primer pieza y aplica el giro th2)
    T_1_2 = self.tr_h(x = l[0],
                      act=th2)
    # De la segunda articulación al tercer eslabón (avanza el largo de la segunda pieza y aplica el giro th3)
    T_2_3 = self.tr_h(x = l[1],
                      act=th3)
    # De la tercera articulación al efector final (avanza el largo de la tercer pieza)
    T_3_p = self.tr_h(x=l[2])

    # Se junta todo multiplicando las matrices en orden para ir de la base al efector final
    T_0_p = T_0_1 * T_1_2 * T_2_3 * T_3_p
    T_0_p = simplify(T_0_p)
    # print(T_0_p[:3, 3])

    # Se resume la ubicación del efector final en qué tan lejos está en x, Z y la inclinación total de las tres articulaciones (beta)
    # Vector de postura
    xi_0_p = Matrix([T_0_p[0, 3],
                     T_0_p[2, 3],
                     th1 + th2 + th3])

    # Se obtienen las derivadas de la posición del efector final con respecto a los ángulos de las articulaciones para obtener el Jacobiano
    J = Matrix([[diff(xi_0_p, th1),
                 diff(xi_0_p, th2),
                 diff(xi_0_p, th3)]])
    
    # Se invierte la matriz jacobiana para poder ir del movimiento del efector final al movimiento de las articulaciones
    J_inv = J.inv()

    # Velocidades del E.F. como variables (en x, en z y en giro beta)
    x_dot, z_dot, beta_dot = symbols("x_dot, z_dot, beta_dot")

    # Se crea la fórmula del polinomio de grado 5 para la trayectoria del efector final, con sus derivadas primera y segunda, las cuales son velocidad y aceleración respectivamente
    t = symbols("t")
    a_0, a_1, a_2, a_3, a_4, a_5 = symbols("a_0, a_1, a_2, a_3, a_4, a_5")
    lam = a_0 + a_1 * t + a_2 * t**2 + a_3 * t**3 + a_4 * t**4 + a_5 * t**5    
    lam_dot = diff(lam, t)
    lam_dot_dot = diff(lam_dot, t)

    # Se guardan todas las variables y matrices en el objeto (self) para poder usarlas en otras funciones
    self.th1, self.th2, self.th3 = th1, th2, th3
    self.xi_0_p = xi_0_p
    self.J_inv = J_inv
    self.x_dot, self.z_dot, self.beta_dot = symbols("x_dot, z_dot, beta_dot")
    self.a_0, self.a_1, self.a_2, self.a_3, self.a_4, self.a_5 = a_0, a_1, a_2, a_3, a_4, a_5
    self.t = t
    self.lam, self.lam_dot, self.lam_dot_dot = lam, lam_dot, lam_dot_dot
    pass

  
  def def_tray(self, t_f:float=2, frec:float=15, 
               th_i:tuple[float]=(0.1, 0.1,0.1), 
               xi_f:tuple[float]=(0.6, 0.1, 0)):
    """
    Calcula toda la trayectoria del efector final y de las articulaciones, guardando los resultados en matrices para poder graficarlas después
    """ 
    
    # Posición actual del efector final substituyendo en la postura (m, rad)
    xi_i = self.xi_0_p.subs({self.th1: th_i[0], 
                             self.th2: th_i[1], 
                             self.th3: th_i[2]})
    # Cálculo de cuanto tiempo se tarda en recorrer la trayectoria y cuantas muestras se toman
    self.dt = 1.0/frec
    self.muestras = t_f * frec + 1

    """
    Se ajusta el polinomio de grado 5 para que cumpla con las condiciones de posición, velocidad y aceleración inicial y final.
    Se le pide al polinomio que en t=0, la posición sea 0, la velocidad sea 0 y la aceleración sea 0.
    Se le pide al polinomio que en t=t_f, la posición sea 1, la velocidad sea 0 y la aceleración sea 0.
    Se resuelve el sistema de ecuaciones para obtener los coeficientes del polinomio.
    """
    eq1 = self.lam.subs({self.t: 0})
    eq2 = self.lam.subs({self.t: t_f}) - 1
    eq3 = self.lam_dot.subs({self.t: 0})
    eq4 = self.lam_dot.subs({self.t: t_f})
    eq5 = self.lam_dot_dot.subs({self.t: 0})
    eq6 = self.lam_dot_dot.subs({self.t: t_f})
    solutions = solve((eq1, eq2, eq3, eq4, eq5, eq6),
                  (self.a_0, self.a_1, self.a_2, self.a_3, self.a_4, self.a_5))
    # Se sustituyen los valores encntrados dentro de las fórmulas del polinomio y sus derivadas para obtener las ecuaciones finales de posición, velocidad y aceleración del efector final
    lam_s         = self.lam.subs(solutions)
    lam_dot_s     = self.lam_dot.subs(solutions)
    lam_dot_dot_s = self.lam_dot_dot.subs(solutions)
    """
    print("Polinomios lambda con valores sustituidos")
    print(lam_s)
    print(lam_dot_s)
    print(lam_dot_dot_s)
    """    
    
    # Se crean las ecuaciones de posición, velocidad y aceleración del efector final en función del tiempo, para interpolar entre la posición inicial y final
    xi_f = Matrix([xi_f[0], xi_f[1], xi_f[2]])
    xi_eq         = xi_i + (xi_f - xi_i) * lam_s
    xi_dot_eq     = (xi_f - xi_i) * lam_dot_s
    xi_dot_dot_eq = (xi_f - xi_i) * lam_dot_dot_s
    # print("Ecuaciones de posición en el tiempo")
    # print(xi_eq)
    # Arreglos para almacenar muestreo
    # Tiempo

    # Se hace una lista con los tiempos de muestreo, desde 0 hasta t_f, avanzando en intervalos fijos de dt segundos
    t_m = Matrix.zeros(1, self.muestras)
    for i in range(self.muestras):
      t_m[i] = self.dt * i

    # Posición, velocidad y aceleración del E.F. Se evalúan las ecuaciones en cada tiempo de muestreo y se guardan en matrices
    # Crea matrices de 3 filas (x, z, beta) y tantas columnas como muestras, para almacenar la posición, velocidad y aceleración del efector final en cada instante de tiempo
    xi_m         = Matrix.zeros(3, self.muestras)
    xi_dot_m     = Matrix.zeros(3, self.muestras)
    xi_dot_dot_m = Matrix.zeros(3, self.muestras)
    # Evalúa las ecuaciones de posición, velocidad y aceleración del efector final en cada tiempo de muestreo y guarda los resultados en las matrices correspondientes
    for i in range(self.muestras):
      xi_m[:, i]         = xi_eq.        subs({self.t: t_m[i]})
      xi_dot_m[:, i]     = xi_dot_eq.    subs({self.t: t_m[i]})
      xi_dot_dot_m[:, i] = xi_dot_dot_eq.subs({self.t: t_m[i]})
    # Imprime en consola la posición inicial y final del efector final para verificar que se haya calculado correctamente
    print("Posición inicial del EF: ")
    print(xi_m[:, 0])
    print("Posición final del EF: ")
    print(xi_m[:, self.muestras - 1])

    # ---- Cinemática inversa
    # Velocidades de las juntas como ecuación. Usamos el jacobiano inverso para calcular la velocidad de las articulaciones a partir de la velocidad del efector final
    th_dot_eq = self.J_inv * Matrix([self.x_dot, 
                                     self.z_dot,
                                     self.beta_dot])
    # Posición, velocidad y aceleración de las juntas. Se preparan matrices de 3 filas (una por cada articulación) y tantas columnas como muestras, para almacenar la posición, velocidad y aceleración de las articulaciones en cada instante de tiempo
    th_m         = Matrix.zeros(3, self.muestras)
    th_dot_m     = Matrix.zeros(3, self.muestras)
    th_dot_dot_m = Matrix.zeros(3, self.muestras)

    # Se ponen los ángulos con los que se arranca las articulaciones en la primera columna de la matriz de posiciones de las articulaciones
    th_m[:, 0] = Matrix([th_i[0], 
                         th_i[1], 
                         th_i[2]])
    # Se recorre fotograma por fotograma para ir sumando la velocidad de las articulaciones
    for i in range(self.muestras):
      # Se calcula que tan rápido se mueven las articulaciones en cada instante de tiempo, evaluando la ecuación de velocidad de las articulaciones en función de la velocidad del efector final
      th_dot_m[:, i] = th_dot_eq.subs({
        self.th1: th_m[0, i],
        self.th2: th_m[1, i],
        self.th3: th_m[2, i],
        self.x_dot:    xi_dot_m[0, i],
        self.z_dot:    xi_dot_m[1, i],
        self.beta_dot: xi_dot_m[2, i]})
      th_dot_m[:, i] = th_dot_m[:, i].evalf()

      #Se calcula el ángulo del siguiente fotograma sumando la velocidad de las articulaciones multiplicada por el tiempo entre fotogramas a la posición actual de las articulaciones
      if i < self.muestras - 1:
        # Posiciones 
        th_m[:, i+1] = th_m[:, i] + th_dot_m[:, i] * self.dt
      # Se calcula la aceleración de las articulaciones como el cambio de velocidad entre fotogramas dividido por el tiempo entre fotogramas
      if not (i == 0):
        # Aceleración
        th_dot_dot_m[:, i-1] = (th_dot_m[:, i] - th_dot_m[:, i-1]) / self.dt
      
    # Guardamos todas las matrices de posición, velocidad y aceleración del efector final y de las articulaciones, así como el tiempo de muestreo, en el objeto (self) para poder usarlas en otras funciones
    # Efector final
    self.xi_m         = xi_m
    self.xi_dot_m     = xi_dot_m
    self.xi_dot_dot_m = xi_dot_dot_m
    # Juntas
    self.th_m         = th_m
    self.th_dot_m     = th_dot_m
    self.th_dot_dot_m = th_dot_dot_m
    # Tiempo
    self.t_m = t_m

  
  def imp_tray(self): 
    """
    Las funciones imp_tray e imp_junt sirven para abrir ventanas de graficación. Una muestra como se movió el efector final en x, z y el ángulo beta y la otra muestra
    cómo se movieron las articulaciones en sus ángulos th1, th2 y th3 a lo largo del tiempo de muestreo. Se usan las matrices de posición del efector final y de las articulaciones que se calcularon en la función def_tray.
    """
    # Abre una ventana con 3 gráficas mosttando la trayectoria del efector final en x, z y beta a lo largo del tiempo de muestreo
    fig, (x_g, z_g, be_g) = plt.subplots(nrows = 1, ncols = 3)
    # Pone el título principal de la ventana y los títulos de cada gráfica
    fig.suptitle("Posiciones del efector final")
    x_g.set_title("x")
    z_g.set_title("z")
    be_g.set_title("beta")
    #Grafica la posición del efector final en x, z y beta a lo largo del tiempo de muestreo, usando los datos de las matrices de posición del efector final que se calcularon en la función def_tray
    x_g.plot(self.t_m.T,  self.xi_m[0, :].T, color="RED")
    z_g.plot(self.t_m.T,  self.xi_m[1, :].T, color="green")
    be_g.plot(self.t_m.T, self.xi_m[2, :].T, color=(0,0,1))
    # Muestra la ventana con las gráficas
    plt.show()
    pass

  
  def imp_junt(self): 
    """
    Abre una ventana con 3 gráficas mostrando la trayectoria de las articulaciones en th1, th2 y th3 a lo largo del tiempo de muestreo
    """
    fig, (th1_g, th2_g, th3_g) = plt.subplots(nrows = 1, ncols = 3)
    # Pone el título principal de la ventana y los títulos de cada gráfica
    fig.suptitle("Posiciones de las juntas")
    th1_g.set_title("th1")
    th2_g.set_title("th2")
    th3_g.set_title("th3")
    # Grafica la posición de las articulaciones en th1, th2 y th3 a lo largo del tiempo de muestreo, usando los datos de las matrices de posición de las articulaciones que se calcularon en la función def_tray
    th1_g.plot(self.t_m.T,  self.th_m[0, :].T, color="RED")
    th2_g.plot(self.t_m.T,  self.th_m[1, :].T, color="green")
    th3_g.plot(self.t_m.T,  self.th_m[2, :].T, color=(0,0,1))
    plt.show()
    pass

  def _pos(self, x=0, y=0, z=0):
    """
    Funciones privadas para calcular matrices de posición y giro (vector de columna de traslación 3x1)
    """
    pos = Matrix([[x],
                  [y],
                  [z]])
    
    return pos

  def _rot(self, gamma:float=0, beta:float=0, alpha:float=0, act:Symbol=0):
        """
        Calcula la tabla de giro 3x3 combinando las rotaciones alrededor de los ejes x, y y z, y la rotación de la articulación
        """
        # Matrices de rotación fije alrededor de los ejes x, y y z para orientar el sistema de coordenadas del efector final, y la rotación de la articulación para mover el efector final
        R_x = Matrix([[1,          0,           0],
                      [0, cos(gamma), -sin(gamma)],
                      [0, sin(gamma),  cos(gamma)]])
        R_y = Matrix([[cos(beta),  0, sin(beta)],
                      [        0,  1,         0],
                      [-sin(beta), 0, cos(beta)]])
        R_z = Matrix([[cos(alpha), -sin(alpha), 0], 
                      [sin(alpha),  cos(alpha), 0],
                      [         0,           0, 1]])
        # Matriz de rotación variable alrededor del eje z para la articulación, que depende del ángulo de la articulación
        R_act = Matrix([[cos(act), -sin(act), 0], 
                        [sin(act),  cos(act), 0],
                        [         0,           0, 1]])
        # Multiplica las rotaciones en orden Z-Y-X y al final aplica la rotación de la articulación para obtener la matriz de rotación final  
        return R_z * R_y * R_x * R_act

  def tr_h(self, x=0, y=0, z=0, gamma:float=0, beta:float=0, alpha:float=0, act:Symbol=0):
    """
    Junta la posición y la rotación en una sola matriz de transformación homogénea 4x4, que representa la posición y orientación del efector final en el espacio
    """
    # Obtienen el vector de posición y la matriz de rotación usando las funciones privadas _pos y _rot, y luego los combinan en una matriz de transformación homogénea 4x4
    pos = self._pos(x, y, z)
    rot = self._rot(gamma, beta, alpha, act)
    # Pega la matriz de rotación y el vector de posición en una sola matriz de transformación homogénea 4x4, agregando una fila adicional [0, 0, 0, 1] para completar la matriz
    tr = Matrix.vstack(Matrix.hstack(rot, pos), Matrix([0, 0, 0, 1]).T)
    return tr


def main():
  """
  Este bloque funciona para ejecutar el código directamente en la terminal sin el uso de ROS2. Sirve para probar la cinemática del robot 
  y graficar la trayectoria del efector final y de las articulaciones. Se crea un objeto Robot, se define la trayectoria del efector final y se grafican los resultados.
  """
  robot = Robot()
  robot.def_tray()
  robot.imp_tray()
  robot.imp_junt()
  
if __name__ == "__main__":
  main()