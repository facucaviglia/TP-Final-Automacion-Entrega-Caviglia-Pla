"""Final Automación Industrial 22.90 - Python del DOBOT Magician E6 y la cámara.

Sin --real no mueve nada: solo muestra los comandos ("en seco").

  python robot_e6.py probar --real            primera prueba: conexión, modelo y ventosa
  python robot_e6.py medir --real             modo arrastre: muestra ángulos y dónde está la punta
  python robot_e6.py marcas salida.json --real   calibración: tocar las marcas de la mesa
  python robot_e6.py foto salida.png          saca una foto con la cámara cenital
  python robot_e6.py ejecutar plan.json --real   ejecuta el plan que arma MATLAB

foto, marcas y ejecutar los llaman solos Calibracion, Parte2 y Parte3 desde MATLAB.
"""
import argparse
import json
import re
import sys
import time
from pathlib import Path

import numpy as np

IP = "192.168.200.1"
Q_REPOSO = [-65, 20, -80, -30, 90, 0]


# %% Modelo del robot (misma tabla DH que crear_e6 en funcionesPropias.m)
D1, A2, A3, D4, D5, DB = 165.2, 189.0, 160.0, 81.3, 101.0, 69.5


def fk(q, Lv=0.0):
    q = np.radians(np.asarray(q, dtype=float))
    th = [q[0] - np.pi / 2, q[1] + np.pi / 2, q[2], q[3] + np.pi / 2, q[4], q[5], 0.0]
    al = [0, np.pi / 2, 0, 0, np.pi / 2, -np.pi / 2, 0]
    a = [0, 0, A2, A3, 0, 0, 0]
    d = [D1, 0, 0, D4, D5, 0, DB + Lv]
    T = np.eye(4)
    for i in range(7):
        ca, sa, ct, st = np.cos(al[i]), np.sin(al[i]), np.cos(th[i]), np.sin(th[i])
        A = np.array([[ct, -st, 0, a[i]],
                      [st * ca, ct * ca, -sa, -sa * d[i]],
                      [st * sa, ct * sa, ca, ca * d[i]],
                      [0, 0, 0, 1]])
        T = T @ A
    return T


def punta(q, Lv=0.0):
    return fk(q, Lv)[:3, 3]


def a_nuestra_terna(p_robot):
    x, y, z = p_robot[:3]
    return np.array([y, -x, z])


def a_terna_robot(p):
    x, y, z = p[:3]
    return np.array([-y, x, z])


# %% Robot real con la librería DobotTCP (la del ejemplo de la cátedra)
def numeros(texto):
    return [float(x) for x in re.findall(r"-?\d+(?:\.\d+)?(?:[eE]-?\d+)?", str(texto))]


def fmt(q):
    return "{" + ",".join(f"{x:.3f}" for x in q) + "}"


class RobotE6:
    def __init__(self, ip=IP, seco=True, rango=None, ventosa=("ToolDO", 1), q_inicial=None):
        self.ip = ip
        self.seco = seco
        self.rango = rango or [170, 120, 145, 155, 160, 300]
        self.tipo_ventosa, self.salida_ventosa = ventosa
        self.q = list(q_inicial) if q_inicial is not None else [0.0] * 6
        self.robot = None

    def conectar(self, velocidad=15):
        if self.seco:
            print(f"[seco] conectar a {self.ip}, velocidad {velocidad} %")
            return
        from DobotTCP import Dobot
        self.robot = Dobot(ip=self.ip, port=29999)
        self.robot.Connect()
        self.robot.SetWaitForMotion(True, timeout=60)
        self.robot.ClearError()
        self.robot.EnableRobot()
        time.sleep(2)
        self.robot.SpeedFactor(int(velocidad))
        self.q = self.angulos()

    def cerrar(self):
        if self.seco:
            print("[seco] apagar ventosa y desconectar (queda habilitado)")
            return
        for paso, f in [("apagar la ventosa", lambda: self.ventosa(0, instantanea=True)),
                        ("desconectar", self.robot.Disconnect)]:
            try:
                f()
            except Exception as e:
                print(f"  no se pudo {paso}: {e}")

    def angulos(self):
        if self.seco:
            return list(self.q)
        return numeros(self.robot.GetAngle()[1])[:6]

    def pose(self):
        if self.seco:
            return list(a_terna_robot(punta(self.q))) + [float("nan")] * 3
        return numeros(self.robot.GetPose(user=0, tool=0)[1])[:6]

    def punta(self, Lv):
        return list(punta(self.angulos(), Lv))

    def inclinacion(self):
        z = fk(self.angulos())[:3, 2]
        return float(np.degrees(np.arccos(np.clip(-z[2], -1, 1))))

    def cinematica_directa(self, q):
        if self.seco:
            return list(a_terna_robot(punta(q))) + [float("nan")] * 3
        return numeros(self.robot.PositiveKin(*q, user=0, tool=0)[1])[:6]

    def revisar(self, q):
        malos = [i + 1 for i in range(6) if abs(q[i]) > self.rango[i] + 1e-6]
        if malos:
            raise ValueError(f"Articulaciones fuera del rango seguro: {malos} en {q}")

    def mover_j(self, q, texto=""):
        self.revisar(q)
        if self.seco:
            print(f"[seco] MovJ {fmt(q)}  {texto}")
        else:
            self.robot.MoveJJ(*q)
        self.q = list(q)

    def mover_l(self, q, texto=""):
        self.revisar(q)
        if self.seco:
            print(f"[seco] MovL {fmt(q)}  {texto}")
        else:
            self.robot.MoveLJ(*q)
        self.q = list(q)

    def servo(self, q, t=0.03):
        self.revisar(q)
        if not self.seco:
            self.robot.ServoJ(*q, t=t, aheadtime=50, gain=500)
        self.q = list(q)

    def ventosa(self, valor, texto="", instantanea=False):
        if self.seco:
            print(f"[seco] {self.tipo_ventosa}({self.salida_ventosa}, {int(valor)})  {texto}")
            return
        if self.tipo_ventosa == "ToolDO":
            f = self.robot.ToolDOInstant if instantanea else self.robot.ToolDO
        else:
            f = self.robot.DOInstant if instantanea else self.robot.DO
        f(self.salida_ventosa, int(valor))


# %% foto: saca una foto con la cámara cenital (OpenCV)
def foto(args):
    import cv2
    cam = cv2.VideoCapture(args.indice, cv2.CAP_DSHOW)
    if not cam.isOpened():
        print(f"ERROR no se pudo abrir la cámara {args.indice}")
        sys.exit(1)
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, args.ancho)
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, args.alto)
    cuadro_final = None
    if args.vista:
        while True:
            ok, cuadro = cam.read()
            if not ok:
                continue
            cv2.imshow("Espacio: sacar foto   Esc: salir", cuadro)
            tecla = cv2.waitKey(30) & 0xFF
            if tecla == 32:
                cuadro_final = cuadro
                break
            if tecla == 27:
                break
        cv2.destroyAllWindows()
    else:
        for _ in range(15):
            cam.read()
        ok, cuadro_final = cam.read()
        if not ok:
            cuadro_final = None
    cam.release()
    if cuadro_final is None:
        print("ERROR no hay foto")
        sys.exit(1)
    cv2.imwrite(args.salida, cuadro_final)
    print("OK", args.salida, cuadro_final.shape[1], "x", cuadro_final.shape[0])


# %% ejecutar: manda al robot el plan que exporta MATLAB (exportar_plan)
GIRAN = (0, 3, 5)
LIMITE = 355


def ejecutar(args):
    if args.plan == "ultimo":
        args.plan = ultimo_plan()
        print(f"Último plan: {args.plan}")
    with open(args.plan, encoding="utf-8") as f:
        plan = json.load(f)
    rob = plan["robot"]
    ventosa = (rob["salida_ventosa"]["tipo"], int(rob["salida_ventosa"]["indice"]))
    r = RobotE6(ip=rob["ip"], seco=not args.real, rango=rob["rango_seguro"],
                ventosa=ventosa, q_inicial=plan["q_inicial"])

    for c in plan["comandos"]:
        if "q" in c:
            r.revisar(c["q"])
    print(f"Plan de {plan['creado']}: {len(plan['comandos'])} comandos, "
          f"{len(plan['trayectoria']['q'])} muestras cada {plan['trayectoria']['dt']} s")
    if plan.get("bloques"):
        print("Bloques [x y yaw]:", plan["bloques"])

    r.conectar(velocidad=args.velocidad)
    try:
        actual = r.angulos()
        desenrollar(r, plan, actual)
        q0 = plan["q_inicial"]
        dif = max(abs(a - b) for a, b in zip(actual, q0))
        if dif > 45 and r.robot:
            print(f"El robot está a {dif:.0f} grados del reposo {fmt(q0)} (ahora {fmt(actual)}).")
            print("Ir directo en MovJ puede barrer la mesa. Llevalo a mano cerca del reposo "
                  "(robot_e6.py medir) o confirmá que el camino está libre.")
            if preguntar("¿Ir igual al reposo? (s/n) ") != "s":
                return
        if dif > 1:
            print(f"El robot está a {dif:.1f} grados del inicio del plan: primero va al reposo {fmt(q0)}")
            esperar(args.paso, "ir al reposo")
            r.mover_j(q0, "ir al reposo")
        if args.modo == "mov":
            ejecutar_mov(r, plan, args.paso)
        else:
            ejecutar_servo(r, plan, args.paso)
        print("Plan terminado")
    finally:
        r.cerrar()


def ejecutar_mov(r, plan, paso):
    espera = plan["robot"]["espera_ventosa"]
    for i, c in enumerate(plan["comandos"], 1):
        esperar(paso, f"{i}: {c['tipo']} {c['texto']}")
        if c["tipo"] == "MovJ":
            r.mover_j(c["q"], c["texto"])
        elif c["tipo"] == "MovL":
            r.mover_l(c["q"], c["texto"])
        else:
            r.ventosa(c["valor"], c["texto"])
            time.sleep(espera if r.robot else 0)


def ejecutar_servo(r, plan, paso):
    tr = plan["trayectoria"]
    dt = tr["dt"]
    esperar(paso, f"mandar {len(tr['q'])} puntos con ServoJ")
    ven = tr["ventosa"]
    t0 = time.perf_counter()
    for k, q in enumerate(tr["q"]):
        if k > 0 and ven[k] != ven[k - 1]:
            r.ventosa(ven[k])
        r.servo(q, t=dt)
        resto = t0 + (k + 1) * dt - time.perf_counter()
        if resto > 0 and r.robot:
            time.sleep(resto)
    if r.seco:
        print(f"[seco] {len(tr['q'])} puntos ServoJ, último {fmt(tr['q'][-1])}")


def desenrollar(r, plan, actual):
    q0 = plan["q_inicial"]
    todos = [c["q"] for c in plan["comandos"] if "q" in c] + plan["trayectoria"]["q"] + [q0]
    for i in GIRAN:
        k = round((actual[i] - q0[i]) / 360)
        if k == 0:
            continue
        if all(abs(q[i] + 360 * k) <= LIMITE for q in todos):
            for q in todos:
                q[i] += 360 * k
            r.rango[i] = LIMITE
            print(f"J{i + 1} está {360 * k:+d} grados corrido: el plan se corre igual "
                  f"(misma pose, sin dar la vuelta)")


def ultimo_plan():
    corridas = Path(__file__).resolve().parent / "corridas"
    planes = sorted(corridas.glob("*/plan.json"), key=lambda p: p.stat().st_mtime)
    if not planes:
        raise SystemExit(f"No hay ningún plan.json en {corridas}")
    return str(planes[-1])


def esperar(paso, texto):
    if paso and preguntar(f"  Enter para: {texto} (Ctrl+C corta) ") is None:
        raise SystemExit("--paso necesita una terminal para esperar cada Enter")


def preguntar(texto):
    """input() que no se cuelga cuando lo llama MATLAB: sin terminal devuelve None."""
    if not sys.stdin or not sys.stdin.isatty():
        print(texto + "\n  Sin terminal no se puede contestar: correr este comando en una terminal.")
        return None
    return input(texto).strip().lower()


# %% probar: lista de pruebas para la primera vez con el robot
POSES = [
    [0, 0, 0, 0, 0, 0],
    [0, 0, 90, 0, 90, 0],
    [-65, 20, -80, -30, 90, 0],
    [110.12, -14.21, -132.71, 56.92, 90, 0],
    [30, -20, 60, -40, 45, 30],
]


def probar(args):
    r = RobotE6(ip=args.ip, seco=not args.real, q_inicial=Q_REPOSO)

    pausa("1) conectar con velocidad 10 %")
    r.conectar(velocidad=10)
    try:
        print("  ángulos:", fmt(r.angulos()))
        print("  pose de la brida (terna del robot):", fmt(r.pose()))
        print("  en nuestra terna:", fmt(a_nuestra_terna(r.pose())),
              " (alfombra en x positivo, ventosa en reposo en x negativo)")

        pausa("2) cinemática directa del robot contra nuestro modelo (no mueve)")
        print(f"  {'pose':>42}  {'robot [mm]':>26}  {'modelo [mm]':>26}  error")
        for q in POSES:
            rob = a_nuestra_terna(r.cinematica_directa(q))
            mod = punta(q)
            print(f"  {fmt(q):>42}  {fmt(rob):>26}  {fmt(mod):>26}  {np.linalg.norm(rob - mod):6.2f}")

        pausa(f"3) ir despacio al reposo {fmt(Q_REPOSO)}")
        r.mover_j(Q_REPOSO, "reposo")
        rob = a_nuestra_terna(r.pose())
        mod = punta(r.angulos())
        print(f"  GetPose {fmt(rob)}  modelo {fmt(mod)}  error {np.linalg.norm(rob - mod):.2f} mm")

        pausa("4) prender la ventosa 2 s y apagarla (poner la mano debajo para sentir si chupa)")
        anduvo = None
        for tipo, indice in [("ToolDO", 1), ("DO", 1), ("ToolDO", 2)]:
            r.tipo_ventosa, r.salida_ventosa = tipo, indice
            print(f"  probando {tipo}({indice}, 1)")
            r.ventosa(1, "prender")
            if r.robot:
                time.sleep(2)
            r.ventosa(0, "apagar")
            if not r.robot:
                continue
            if input("  ¿chupó o se escuchó la bomba? (s/n) ").strip().lower().startswith("s"):
                anduvo = (tipo, indice)
                break
        if anduvo:
            print(f"\n  La ventosa anda con {anduvo[0]} {anduvo[1]}. En config_tarea (funcionesPropias.m):")
            print(f"  cfg.salida_ventosa = struct('tipo', '{anduvo[0]}', 'indice', {anduvo[1]});")
            print(f"  y en robot_e6.py medir usar --ventosa {anduvo[0]}:{anduvo[1]}")
        elif r.robot:
            print("\n  Ninguna salida hizo andar la ventosa. Preguntar al docente cómo se conecta.")
    finally:
        r.cerrar()


def pausa(texto):
    input(f"\n{texto}. Enter para seguir, Ctrl+C para cortar ")


# %% medir: robot en modo arrastre, muestra ángulos y dónde está la punta
def medir(args):
    tipo, indice = args.ventosa.split(":")
    r = RobotE6(ip=args.ip, seco=not args.real, ventosa=(tipo, int(indice)),
                q_inicial=[110, -14, -133, 57, 90, 0])
    r.conectar(velocidad=10)
    prendida = False
    try:
        if r.robot:
            r.robot.StartDrag()
        print("\nModo arrastre. Enter = medir, v = ventosa, q = salir")
        while True:
            c = input("> ").strip().lower()
            if c == "q":
                break
            if c == "v":
                try:
                    r.ventosa(int(not prendida), instantanea=True)
                    prendida = not prendida
                    print("  ventosa", "PRENDIDA" if prendida else "apagada")
                except Exception as e:
                    print(f"  no anduvo la ventosa: {e}")
                continue
            q = r.angulos()
            brida = punta(q)
            print(f"  ángulos {fmt(q)}")
            print(f"  en planta: x = {brida[0]:.0f}, y = {brida[1]:.0f} mm, "
                  f"a {(brida[0] ** 2 + brida[1] ** 2) ** 0.5:.0f} mm del eje de J1")
            print(f"  brida a {brida[2]:.1f} mm de altura, ventosa inclinada {r.inclinacion():.1f} grados")
            if r.inclinacion() > 3:
                print("  OJO: la ventosa no está vertical, enderezarla antes de medir")
            if not args.Lv:
                print(f"  si la punta toca la mesa del robot: Lv = {brida[2]:.1f} mm")
            else:
                p = punta(q, args.Lv)
                print(f"  punta en ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) mm "
                      f"(si toca la alfombra, z_mesa = {p[2]:.1f})")
    finally:
        if r.robot:
            r.robot.StopDrag()
        r.cerrar()


# %% marcas: toca las marcas de la mesa con la ventosa (calibración de la mesa)
def marcas(args):
    r = RobotE6(ip=args.ip, seco=not args.real, q_inicial=[110, -14, -133, 57, 90, 0])
    r.conectar(velocidad=10)
    P = []
    try:
        if r.robot:
            r.robot.StartDrag()
        for k in range(args.n):
            c = input(f"Llevar la punta sobre la marca {k + 1} y apretar Enter "
                      f"(s + Enter si no se llega) ").strip().lower()
            if c == "s":
                P.append([None, None])
                print(f"  marca {k + 1}: salteada")
                continue
            p = r.punta(args.Lv)
            P.append([p[0], p[1]])
            print(f"  marca {k + 1}: punta ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) mm, "
                  f"ventosa inclinada {r.inclinacion():.1f} grados")
    finally:
        if r.robot:
            r.robot.StopDrag()
        r.cerrar()
    with open(args.salida, "w", encoding="utf-8") as f:
        json.dump({"P_0": P}, f, indent=1)
    print("Guardado en", args.salida)


# %% Programa
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="que", required=True)

    p = sub.add_parser("probar", help="primera prueba: conexión, modelo y ventosa")
    p.add_argument("--real", action="store_true")
    p.add_argument("--ip", default=IP)
    p.set_defaults(f=probar)

    p = sub.add_parser("medir", help="modo arrastre: ángulos y punta")
    p.add_argument("--real", action="store_true")
    p.add_argument("--ip", default=IP)
    p.add_argument("--Lv", type=float, default=72.0,
                   help="largo de la ventosa [mm] (72, medido el 07/12). --Lv 0 para volver a medirlo")
    p.add_argument("--ventosa", default="ToolDO:1", help="salida de la ventosa, por ejemplo ToolDO:1 o DO:1")
    p.set_defaults(f=medir)

    p = sub.add_parser("marcas", help="calibración: tocar las marcas de la mesa")
    p.add_argument("salida")
    p.add_argument("--real", action="store_true")
    p.add_argument("--Lv", type=float, default=72.0, help="largo de la ventosa [mm]")
    p.add_argument("--n", type=int, default=4, help="cantidad de marcas")
    p.add_argument("--ip", default=IP, help="192.168.5.1 si el cable va en LAN1")
    p.set_defaults(f=marcas)

    p = sub.add_parser("foto", help="saca una foto con la cámara cenital")
    p.add_argument("salida")
    p.add_argument("--indice", type=int, default=0)
    p.add_argument("--ancho", type=int, default=640)
    p.add_argument("--alto", type=int, default=480)
    p.add_argument("--vista", action="store_true")
    p.set_defaults(f=foto)

    p = sub.add_parser("ejecutar", help="ejecuta el plan que arma MATLAB")
    p.add_argument("plan", nargs="?", default="ultimo",
                   help="plan.json (sin nada: el de la última corrida con plan)")
    p.add_argument("--real", action="store_true", help="mover el robot de verdad")
    p.add_argument("--modo", choices=["mov", "servo"], default="mov")
    p.add_argument("--velocidad", type=int, default=20, help="SpeedFactor [%%]")
    p.add_argument("--paso", action="store_true", help="esperar Enter antes de cada comando")
    p.set_defaults(f=ejecutar)

    args = ap.parse_args()
    args.f(args)


if __name__ == "__main__":
    main()
