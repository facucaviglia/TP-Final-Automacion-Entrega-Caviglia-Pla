Final Automación Industrial 22.90 
Facundo Caviglia y Juan Ignacio Pla
Pick and place con el DOBOT Magician E6

QUÉ ES CADA ARCHIVO

Simulación (no hace falta el robot)
  Parte1_Modelo.m            Modelo DH del E6, verificación con poses conocidas, modelo
                             simbólico, errores de medida y espacio de trabajo.
  Parte2_Trayectorias.m      Trayectorias sin choques, plan de pick and place y pruebas
                             con muchas escenas al azar.
  Parte3_Vision.m            Visión con fotos simuladas: cada etapa de la detección y
                             prueba con muchas fotos.

Laboratorio (con el robot y la cámara, en este orden)
  Lab1_Calibracion.m         CALIBRAR. Una vez por turno de laboratorio, por secciones.
                             Ubica la cámara y la mesa respecto del robot.
  Lab2_PickAndPlace.m        PICK AND PLACE. El programa principal, se corre entero (F5).
                             Saca la foto, encuentra los objetos, arma el plan sin choques
                             y lo ejecuta. Con con_obstaculo = true apila dos objetos
                             esquivando el termo.
  Lab3_EsquivarObstaculo.m   ESQUIVAR UN OBSTÁCULO. Lleva la ventosa de un lado al otro
                             del termo sin tocarlo y vuelve al reposo.

Funciones
  funcionesPropias.m         Todas las funciones que escribimos: configuración de la
                             tarea, modelo, cinemática inversa, choques, planificación,
                             trayectoria, visión, calibración y exportar el plan. Cada
                             programa las carga con fp = funcionesPropias() y las usa
                             como fp.nombre(...).
  robot_e6.py                Python del robot y de la cámara: probar, medir, marcas,
                             foto y ejecutar. MATLAB lo llama solo cuando hace falta.
  requirements.txt           Librerías de Python.
  calibracion/               La última calibración que hicimos en el laboratorio.

Al correr se crean figuras/ (Partes 1 a 3) y corridas/ (una carpeta por corrida del
laboratorio con la foto, la detección y el plan).


QUÉ HACE FALTA

  MATLAB con Symbolic Math y los toolboxes de Peter Corke (Robotics y Machine Vision).
  Python 3 con las librerías de requirements.txt:
      python -m pip install -r requirements.txt


EN EL LABORATORIO

  1. Compu y robot en la misma red por cable. En DobotStudio Pro, modo TCP.
  2. Primera prueba (conexión, modelo contra el robot y ventosa):
      python robot_e6.py probar --real
  3. Lab1_Calibracion.m por secciones.
  4. Lab2_PickAndPlace.m entero. Muestra la detección y la holgura y pregunta antes de mover.
  5. Lab3_EsquivarObstaculo.m con la posición del termo cargada arriba.

  Sin --real, robot_e6.py no mueve nada y solo muestra los comandos.
  Para repetir el último plan paso a paso:
      python robot_e6.py ejecutar --real --paso
