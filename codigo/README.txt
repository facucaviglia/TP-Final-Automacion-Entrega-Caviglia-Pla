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
                             como fp.nombre(...). Los parámetros del laboratorio (IP,
                             cámara, ventosa, medidas) están en config_tarea, al principio.
  robot_e6.py                Python del robot y de la cámara: probar, medir, marcas,
                             foto y ejecutar. MATLAB lo llama solo cuando hace falta.
  requirements.txt           Librerías de Python.
  calibracion/               La última calibración que hicimos en el laboratorio.

Al correr se crean figuras/ (Partes 1 a 3) y corridas/ (una carpeta por corrida del
laboratorio con la foto, la detección, el plan y su figura).


QUÉ HACE FALTA

  MATLAB con Symbolic Math y los toolboxes de Peter Corke (Robotics y Machine Vision).
  Python 3 con las librerías de requirements.txt, en un entorno .venv al lado de la
  carpeta codigo (o adentro). MATLAB lo encuentra solo. Para crearlo, desde la carpeta
  que contiene a codigo:
      python -m venv .venv
      .venv\Scripts\python -m pip install -r codigo\requirements.txt
  Si no hay .venv, MATLAB usa el python del sistema, que también necesita esas librerías.

  Los comandos de Python de abajo se escriben desde la carpeta codigo, en una terminal:
      ..\.venv\Scripts\python robot_e6.py ...
  Sin --real, robot_e6.py no mueve nada y solo muestra los comandos.


ANTES DE IR (sin robot)

  1. Parte1_Modelo.m, Parte2_Trayectorias.m y Parte3_Vision.m: corren enteras y dejan
     las figuras en figuras/.
  2. Lab2_PickAndPlace.m con origen_foto = 'sintetica' y usar_robot = false: arma una
     escena simulada, la detecta, planifica y Python muestra los comandos en seco.
  3. Lab3_EsquivarObstaculo.m con usar_robot = false: lo mismo con el termo.


EN EL LABORATORIO

  1. Compu y robot en la misma red por cable. En DobotStudio Pro, modo TCP y robot
     habilitado. Si el cable va en LAN1 la IP es 192.168.5.1: cambiar cfg.ip.
  2. Primera prueba, desde la terminal (conecta, compara nuestro modelo con la cinemática
     del robot en cinco poses, va al reposo y prueba la ventosa):
         ..\.venv\Scripts\python robot_e6.py probar --real
     El error de las cinco poses tiene que dar cerca de 0 mm. Si la ventosa anda con otra
     salida, el programa dice qué poner en cfg.salida_ventosa.
  3. Lab1_Calibracion.m por secciones:
       sección 1  saca la foto y pide clic en las cuatro marcas de la mesa. Si la foto no
                  sale, probar otro cfg.camara.indice (0 o 1).
       sección 2  imprime el comando de Python para tocar las marcas con la ventosa en
                  modo arrastre. Se corre en la terminal (Enter en cada marca, s si no se
                  llega).
       sección 3  calcula dónde está la mesa. Los residuos tienen que dar menos de 3 mm.
  4. Lab2_PickAndPlace.m entero. Muestra los objetos encontrados, el plan y la holgura
     mínima, y pregunta antes de mover. Mientras se mueve, la salida de Python aparece en
     la ventana de comandos.
  5. Lab2_PickAndPlace.m con con_obstaculo = true, con dos objetos y el termo naranja
     en la alfombra.
  6. Lab3_EsquivarObstaculo.m con la posición y el alto del termo cargados arriba.

  Antes de cada plan el robot va solo al reposo. Si está a más de 45 grados del reposo,
  Python pregunta antes de moverlo, y desde MATLAB no se puede contestar: llevarlo a mano
  cerca del reposo (robot_e6.py medir --real) o correr el plan desde la terminal.
  Para repetir el último plan paso a paso (Enter antes de cada movimiento):
      ..\.venv\Scripts\python robot_e6.py ejecutar --real --paso
