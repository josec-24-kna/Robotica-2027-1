#!/usr/bin/env python3

"""
Modelo Cinemático de un Robot Manipulador:
- Tiene 3 GDL
- Se encuentra en el plano x - z
- Genera trayectorias suaves mediante: 
    Interpolación Polinomial de Quinto Grado (Cuanto avanza el E.F de A a B)
    Cinemática Inversa Diferencial (Traduce el movimiento del E.F al movimiento de las juntas)
"""

from sympy import *
import matplotlib.pyplot as plt


class Robot():

  """
  La Clase Robot representa el Modelo Cinemático del Robot:
  - Se calcula:
      La Cinemática Directa (donde queda el E.F según los ángulos de las juntas)
      El Jacobiano Inverso (como pasar de velocidades del E.F a velocidades de las juntas)
  - Se generan las trayectorias muestreadas en el tiempo
  - Se grafican las trayectorias
  """

  def __init__(self, 
               l:tuple[float]=(0.3, 0.3, 0.3)):
    
    """
    Se inicializan los parámetros del robot -> Tupla con longitudes (l) de los 3 eslabones (30 cm)
    """
    th1, th2, th3 = symbols("theta_1,theta_2,theta_3")

    # 1. Cinemática Directa: Matrices de Transformación Homogenea 4x4
    # Se hace una matriz por eslabón: nos dice cuanto avanza y cuanto gira
    T_0_1 = self.tr_h(gamma=pi/2,  # Rota el eje z de giro para que el brazo opere en el plano x - z
                      act=th1)
    T_1_2 = self.tr_h(x = l[0],
                      act=th2)
    T_2_3 = self.tr_h(x = l[1],
                      act=th3)
    T_3_p = self.tr_h(x=l[2])

    # Transformación total desde la base (0) hasta la punta del E.F (P)
    # Nos dice donde queda la punta vista desde la base
    T_0_p = T_0_1 * T_1_2 * T_2_3 * T_3_p
    T_0_p = simplify(T_0_p)
    # print(T_0_p[:3, 3])

    # 2. Vector de postura y Matriz Jacobiana
    # Postura del E.F (x, z, beta)
    # posición de la punta vista desde la base, más la orientación beta (suma de los 3 ángulos de las juntas)
    xi_0_p = Matrix([T_0_p[0, 3],
                     T_0_p[2, 3],
                     th1 + th2 + th3])
    # Jacobiano 3x3
    # dice cuanto cambia (x, z, beta) si movemos cada junta -> xi_dot = J * th_dot
    J = Matrix([[diff(xi_0_p, th1),
                 diff(xi_0_p, th2),
                 diff(xi_0_p, th3)]])
    # th_dot = J^-1 * xi_dot
    J_inv = J.inv()

    # Velocidades del E.F. como variables
    x_dot, z_dot, beta_dot = symbols("x_dot, z_dot, beta_dot")
   
    # 3. Polinomio de Interpolación Lambda(t)
    # Lambda es un porcentaje de avance: vale 0 al inicio y al llegar vale 1
    # Usamos un polinomio de 5to grado (6 coeficientes y 6 condiciones de frontera para def_tray) para arranque y frenado suaves
    t = symbols("t")
    a_0, a_1, a_2, a_3, a_4, a_5 = symbols("a_0, a_1, a_2, a_3, a_4, a_5")
    lam = a_0 + a_1 * t + a_2 * t**2 + a_3 * t**3 + a_4 * t**4 + a_5 * t**5    
    lam_dot = diff(lam, t)
    lam_dot_dot = diff(lam_dot, t)
    #print(lam)
    #print(lam_dot)
    #print(lam_dot_dot)
    
    # 4. Almacenar variables en el objeto
    # Se usarán en def_tray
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
    Calcula la trayectoria del E.F y obtiene los angulos de las juntas
    muestreados en el tiempo durante la Cinemática Diferencial.

    Parámetros:
    t_f: duración total del movimiento
    frec: frecuencia de muestreo (Hz)
    th_i: ángulos inciales de las juntas (rad)
    xi_f: postura final deseada del E.F (x, z, beta)

    Se guardan matrices de 3 filas x muestras
    - Cada columna es un instante -> xi_m y th_m posición, xi_dot_m y th_got_m velocidad, xi_dot_dot_m y th_dot_dot_m aceleración
    """
    
    # 1. Postura Inicial
    # Se evalua la cinemática directa con los ángulos iniciales para saber donde está el E.F al empezar
    xi_i = self.xi_0_p.subs({self.th1: th_i[0], 
                             self.th2: th_i[1], 
                             self.th3: th_i[2]})
    
    # Muestreo y dt: dt es el tiempo entre muestras y con 2s y 15Hz tenemos 30 muestras
    self.dt = 1.0/frec
    self.muestras = t_f * frec + 1

    # 2. Resolución de Coeficientes Lambda(t)
    # 6 condiciones de frontera: posición (0-1), velocidad (0-0), aceleración (0-0) -> Al inicio y al final el movimiento está en reposo (sin vel y acc)
    #Eq. de restricción para trayectoria
    eq1 = self.lam.subs({self.t: 0})
    eq2 = self.lam.subs({self.t: t_f}) - 1
    eq3 = self.lam_dot.subs({self.t: 0})
    eq4 = self.lam_dot.subs({self.t: t_f})
    eq5 = self.lam_dot_dot.subs({self.t: 0})
    eq6 = self.lam_dot_dot.subs({self.t: t_f})
    solutions = solve((eq1, eq2, eq3, eq4, eq5, eq6),
                  (self.a_0, self.a_1, self.a_2, self.a_3, self.a_4, self.a_5))
    
    # Sustituyendo solución en polinimio lambda
    lam_s         = self.lam.subs(solutions)
    lam_dot_s     = self.lam_dot.subs(solutions)
    lam_dot_dot_s = self.lam_dot_dot.subs(solutions)

    """
    print("Polinomios lambda con valores sustituidos")
    print(lam_s)
    print(lam_dot_s)
    print(lam_dot_dot_s)
    """

    # 3. Trayectoria Continua y Muestreo en el Espacio (E.F)
    # El E.F final va de la postura inicial a la postura final segun Lambda: posición = inicial + (final - inicial) * lambda
    # Ecuación de posiciones, velocidades y acc.
    xi_f = Matrix([xi_f[0], xi_f[1], xi_f[2]])
    xi_eq         = xi_i + (xi_f - xi_i) * lam_s
    xi_dot_eq     = (xi_f - xi_i) * lam_dot_s
    xi_dot_dot_eq = (xi_f - xi_i) * lam_dot_dot_s
    # print("Ecuaciones de posición en el tiempo")
    # print(xi_eq)
    
    # Vector de tiempo t_m (dt, 2dt, 3dt) y matrices (3 x muestras) para el E.F
    t_m = Matrix.zeros(1, self.muestras)
    for i in range(self.muestras):
      t_m[i] = self.dt * i
    # Posición, velocidad y aceleración del E.F.
    xi_m         = Matrix.zeros(3, self.muestras)
    xi_dot_m     = Matrix.zeros(3, self.muestras)
    xi_dot_dot_m = Matrix.zeros(3, self.muestras)
    # Muestreo E.F: se evaluan las ecuaciones en cada instante de t_m
    for i in range(self.muestras):
      xi_m[:, i]         = xi_eq.        subs({self.t: t_m[i]})
      xi_dot_m[:, i]     = xi_dot_eq.    subs({self.t: t_m[i]})
      xi_dot_dot_m[:, i] = xi_dot_dot_eq.subs({self.t: t_m[i]})
    print("Posición inicial del EF: ")
    print(xi_m[:, 0])
    print("Posición final del EF: ")
    print(xi_m[:, self.muestras - 1])
    
    # 4. Cinemática Inversa: Como movemos las juntas para obtener el movimiento de la mano que deseamos
    # Velocidades de las juntas como ecuación -> th_dot = J^-1 * xi_dot
    th_dot_eq = self.J_inv * Matrix([self.x_dot, 
                                     self.z_dot,
                                     self.beta_dot])
    
    # Posición, velocidad y aceleración de las juntas
    th_m         = Matrix.zeros(3, self.muestras)
    th_dot_m     = Matrix.zeros(3, self.muestras)
    th_dot_dot_m = Matrix.zeros(3, self.muestras)
   

    # Condicional inicial de las juntas: el manipulador parte de los ángulos que ya conocemos
    th_m[:, 0] = Matrix([th_i[0], 
                         th_i[1], 
                         th_i[2]])
    
    """
    Muestreo de las juntas en cada instante:
    - Se calcula la velocidad de cada junta con J^-1
    - Integramos con el método de Euler para obtener el ángulo del siguiente instante: angulo nuevo = angulo actual + velocidad * dt
    - Se estima la aceleración con la diferencia entre dos velocidades seguidas
    """

    for i in range(self.muestras):
      # Velocidades
      th_dot_m[:, i] = th_dot_eq.subs({
        self.th1: th_m[0, i],
        self.th2: th_m[1, i],
        self.th3: th_m[2, i],
        self.x_dot:    xi_dot_m[0, i],
        self.z_dot:    xi_dot_m[1, i],
        self.beta_dot: xi_dot_m[2, i]})
      th_dot_m[:, i] = th_dot_m[:, i].evalf()
      if i < self.muestras - 1:
        # Posiciones
        th_m[:, i+1] = th_m[:, i] + th_dot_m[:, i] * self.dt  # En la última muestra ya no hay siguiente que calcular
      if not (i == 0):
        # Aceleración
        th_dot_dot_m[:, i-1] = (th_dot_m[:, i] - th_dot_m[:, i-1]) / self.dt  # Necesita de dos velocidades, no se cálcula en i = 0
      
    # 5. Guardar trayectorias muestreadas en el objeto para que se puedan leer después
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
    """Grafica como cambia la postura del E.F (x, z, beta)"""
    fig, (x_g, z_g, be_g) = plt.subplots(nrows = 1, ncols = 3)
    fig.suptitle("Posiciones del efector final")
    x_g.set_title("x")
    z_g.set_title("z")
    be_g.set_title("beta")
    x_g.plot(self.t_m.T,  self.xi_m[0, :].T, color="RED")
    z_g.plot(self.t_m.T,  self.xi_m[1, :].T, color="green")
    be_g.plot(self.t_m.T, self.xi_m[2, :].T, color=(0,0,1))
    plt.show()
    pass
  
  def imp_junt(self):
    """Grafica como cambian los ángulos de las tres juntas en el tiempo (th1, th2, th3)"""
    fig, (th1_g, th2_g, th3_g) = plt.subplots(nrows = 1, ncols = 3)
    fig.suptitle("Posiciones de las juntas")
    th1_g.set_title("th1")
    th2_g.set_title("th2")
    th3_g.set_title("th3")
    th1_g.plot(self.t_m.T,  self.th_m[0, :].T, color="RED")
    th2_g.plot(self.t_m.T,  self.th_m[1, :].T, color="green")
    th3_g.plot(self.t_m.T,  self.th_m[2, :].T, color=(0,0,1))
    plt.show()
    pass
  
  def _pos(self, x=0, y=0, z=0):
    """Construye un vector columna de traslación 3x1 [x, y, z]."""
    pos = Matrix([[x],
                  [y],
                  [z]])
    
    return pos
  
  """
    Construye una matriz de rotación 3x3:
    - gamma, beta, alpha: rotaciones fijas del eslabón sobre x, y, z (el "rpy" del URDF).
    - act: ángulo de la junta (la parte que se mueve), girando sobre su eje Z.

    Combina las rotaciones fijas (orden Z-Y-X, como lo hace el URDF) y al final el giro de la junta.
  """
  def _rot(self, gamma:float=0, beta:float=0, alpha:float=0, act:Symbol=0):
        R_x = Matrix([[1,          0,           0],
                      [0, cos(gamma), -sin(gamma)],
                      [0, sin(gamma),  cos(gamma)]])
        R_y = Matrix([[cos(beta),  0, sin(beta)],
                      [        0,  1,         0],
                      [-sin(beta), 0, cos(beta)]])
        R_z = Matrix([[cos(alpha), -sin(alpha), 0], 
                      [sin(alpha),  cos(alpha), 0],
                      [         0,           0, 1]])
        R_act = Matrix([[cos(act), -sin(act), 0], 
                        [sin(act),  cos(act), 0],
                        [         0,           0, 1]])
        # URDF maneja las rotaciones como zyx, y al final rotación de la junta
        return R_z * R_y * R_x * R_act
  
  """
  Construye una matriz de transformación homogénea 4x4 a partir de traslación y rotación.
  -> Dice cuanto avanza y cuanto gira un marco respecto al anterior.
  """
  def tr_h(self, x=0, y=0, z=0, gamma:float=0, beta:float=0, alpha:float=0, act:Symbol=0):
    pos = self._pos(x, y, z)
    rot = self._rot(gamma, beta, alpha, act)
    tr = Matrix.vstack(Matrix.hstack(rot, pos), Matrix([0, 0, 0, 1]).T)
    return tr

def main():
  robot = Robot()
  robot.def_tray()
  robot.imp_tray()
  robot.imp_junt()
  
if __name__ == "__main__":
  main()