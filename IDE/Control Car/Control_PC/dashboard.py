"""
Dashboard del carro autonomo: datos en vivo, mapa con odometria, path planner
por puntos y controles de manejo, en una sola ventana.

Uso:  doble clic en "Iniciar dashboard.bat"   (o: python dashboard.py)
      python dashboard.py --puerto wifi        (sin preguntar la conexion)

Solo usa Python (tkinter) y los modulos de esta carpeta; no hay que instalar
nada. Cada sesion se guarda en Control_PC/registros/dashboard_<fecha>.csv.

Mapa: el carro arranca en (0, 0) mirando hacia ARRIBA. x = hacia adelante,
y = hacia la izquierda (el marco de la odometria del firmware).
  clic izquierdo  agregar un punto a la ruta
  clic derecho    quitar el ultimo punto
  rueda           acercar / alejar
"""

import argparse
import collections
import csv
import json
import math
import os
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import control_carro as cc                     # noqa: E402  (puertos, Xbox, mezcla)
import tema_oscuro as T                        # noqa: E402  (colores y componentes)
import mapa_gps                                # noqa: E402  (pestana del mapa GPS)
import calibrar_mag                            # noqa: E402  (magnetometro de canto)
import curvas                                  # noqa: E402  (esquinas en curva)
import gps_odo                                 # noqa: E402  (GPS en el marco de la odometria)
import archivos                                # noqa: E402  (guardado seguro de rutas)
import prueba_encoders                         # noqa: E402  (prueba con las ruedas en el aire)

PERIODO_MS = 50                 # manejo y refresco de la ventana
PRUEBA_ENC_S = 20.0             # duracion de la prueba de encoders
PRUEBA_ENC_PWM = 60             # % para las dos ruedas en la prueba
RASTRO_MAX = 3000
PATRON_CAMPOS = re.compile(r"(\w+)=([^\s|]+)")
COLOR_MAPA = "#081120"
COLOR_CARRO = T.CIAN
COLOR_RASTRO = "#5eead4"
COLOR_RUTA = T.ROSA
COLOR_HECHO = T.VERDE
COLOR_REJILLA = "#0f1d33"
COLOR_REJILLA_1M = "#16304f"
COLOR_EJES = "#2b5a8a"

# Mensajes del carro que si van a la caja de mensajes
PREFIJOS_MENSAJE = ("RUTA", "ODO", "ANG:", "CONTROL", "ASISTENCIA", "EVASION", "YAW_TURN",
                    "GIRO_", "BOTON", "COMANDO", "WASD", "RESET", "GYRO", "IMU_VERTICAL",
                    "GIRO_FUENTE", "META", "ERROR", "INICIO", "Carro listo")


def piso_de(c):
    """Sensores de piso del brazo en la linea P: bi = interior (junto al carro),
    be = exterior (punta), pb = piso normal de cada uno, bb = borde visto (1 int, 2 ext)."""
    if "bi" not in c or "be" not in c:
        return None
    try:
        base = [int(v) / 10.0 for v in c.get("pb", "0,0").split(",")[:2]]
        return {"int": int(c["bi"]) / 10.0, "ext": int(c["be"]) / 10.0,
                "base": base if len(base) == 2 else [0.0, 0.0], "borde": int(c.get("bb", "0"))}
    except ValueError:
        return None


RECONECTAR_CADA_S = 2.0          # entre intentos de reconexion
SIN_DATOS_RECONECTAR_S = 5.0     # sin datos del carro este tiempo: reconectar solo


class Dashboard:
    def __init__(self, puerto, nombre_conexion, cerrar_en_ms=None, abrir=None):
        self.puerto = puerto
        self.abrir = abrir                     # funcion que abre la conexion de nuevo (reconectar)
        self.conectado = True
        self.pedir_reconexion = False
        self.t_reconexion = time.monotonic()
        self.lock = threading.Lock()           # escrituras al puerto
        self.datos_lock = threading.Lock()     # rastro y serie (los llena el hilo lector)
        self.vivo = True
        self.nombre_conexion = nombre_conexion
        self.t0 = time.monotonic()

        # Estado recibido del carro
        self.pose = None                       # dict con x, y, th, v, ...
        self.rastro = collections.deque(maxlen=RASTRO_MAX)
        self.serie = collections.deque(maxlen=2000)   # (t, th, v, us, rpm promedio)
        self.gps = {"estado": "sin datos"}
        self.gps_rastro = collections.deque(maxlen=3000)   # (lat, lon) con FIX
        self.ajuste_gps = gps_odo.AjusteGPS()              # GPS <-> odometria en vivo
        self.mag = collections.deque(maxlen=200)           # (t, rumbo magnetico, valido)
        self.rumbo_linea = ""
        self.ang_linea = ""
        self.mensajes = collections.deque(maxlen=300)
        self.ultimo_dato = 0.0

        # Ruta planeada (metros, marco de la odometria)
        self.puntos = []

        # Manejo
        self.teclas = set()
        self.xbox = None
        self.asistencia = True
        self.evasion = True                     # rodear obstaculos en la ruta (#E1/#E0)
        self.borde = True                       # alejarse del borde de la banqueta (#B1/#B0)

        self.csv_ruta, self.csv = self.abrir_csv()
        # Registro crudo: TODAS las lineas del carro, incluidas las L: (entradas
        # a 50 Hz para replay/simulacion: ver replay_odometria.py)
        self.crudo = None
        try:
            self.crudo = open(self.csv_ruta.replace("dashboard_", "crudo_").replace(".csv", ".log"),
                              "w", encoding="utf-8", newline="\n")
        except (OSError, ValueError):
            pass
        self.cal_mag = None                     # muestras durante la calibracion
        self.cargar_puntos()                   # ruta de la sesion anterior (grabada o con clic)
        self.aviso_gyro = False
        self.ef_avisado = None                 # huecos del encoder ya reportados
        self.ef_aviso_t = 0.0
        self.log_seq = None
        self.log_tramas = 0
        self.log_perdidas = 0

        self.root = tk.Tk()
        self.root.title(f"Dashboard - Carro autonomo ({nombre_conexion})")
        self.root.geometry("1360x860")
        self.root.minsize(1000, 680)
        try:
            self.root.state("zoomed")          # maximizada (cabe en cualquier pantalla)
        except tk.TclError:
            pass
        self.root.protocol("WM_DELETE_WINDOW", self.cerrar)
        self.manejo = tk.StringVar(master=self.root, value="apagado")
        self.seguir = tk.BooleanVar(master=self.root, value=True)
        self.modo_ang = tk.StringVar(master=self.root, value="PID")
        self.vel_ruta = tk.StringVar(master=self.root, value="80")   # % en recta
        # Waypoints (numeros del mapa) que valen al cruzarlos aunque pase a un lado
        self.cruce_txt = tk.StringVar(master=self.root, value=getattr(self, "cruce_guardado", ""))
        self.curvas = tk.BooleanVar(master=self.root, value=True)    # esquinas en curva
        self.ruta_enviada = []                 # [(x, y, paso)] lo que se mando al carro
        self.ruta_origen = None                # "odo" o "gps": que pestana mando la ruta
        self.puntos_gps = []                   # ruta del mapa GPS (NO se guarda encima de la grabada)
        self.puntos_mtime = None               # mtime de ruta_odometria.json al cargar/guardar
        self.envio_cancelar = threading.Event()   # PARAR cancela el envio de la ruta
        self.envio_hilo = None
        self.prueba_enc = None                 # prueba de encoders en curso: {"fin": t, "tramas": [...]}
        self.ruta_esperada = None              # puntos que se mandaron (se compara con el carro)
        self.idx_parada = []                   # indice en ruta_enviada de cada punto del usuario
        self.escala = 120.0                    # pixeles por metro
        self.centro = [0.0, 0.0]               # punto del mundo al centro del mapa

        self.construir()
        self.root.bind("<KeyPress>", self.tecla_baja)
        self.root.bind("<KeyRelease>", self.tecla_sube)

        threading.Thread(target=self.lector, daemon=True).start()
        self.enviar_configuracion()            # #H1, #L1 y la calibracion del magnetometro
        self.root.after(PERIODO_MS, self.ciclo)
        if cerrar_en_ms:
            self.root.after(cerrar_en_ms, self.cerrar)

    # ================================================================ interfaz
    def construir(self):
        r = self.root
        T.aplicar_estilo(r)

        # ---------------- Barra de titulo
        titulo = tk.Frame(r, bg=T.FONDO)
        titulo.pack(fill="x", padx=12, pady=(8, 2))
        tk.Label(titulo, text="◢ TELEMETRÍA DEL CARRO", bg=T.FONDO, fg=T.CIAN,
                 font=("Consolas", 16, "bold")).pack(side="left")
        tk.Label(titulo, text=f"  //  {self.nombre_conexion}", bg=T.FONDO, fg=T.TEXTO_TENUE,
                 font=("Consolas", 11)).pack(side="left")
        self.lbl_reloj = tk.Label(titulo, text="", bg=T.FONDO, fg=T.TEXTO,
                                  font=("Consolas", 14, "bold"))
        self.lbl_reloj.pack(side="right")
        self.lbl_conexion = tk.Label(titulo, text="● ESPERANDO DATOS", bg=T.FONDO,
                                     fg=T.TEXTO_TENUE, font=("Consolas", 10, "bold"))
        self.lbl_conexion.pack(side="right", padx=16)

        # ---------------- Barra de manejo
        barra = tk.Frame(r, bg=T.FONDO)
        barra.pack(fill="x", padx=12, pady=(2, 6))
        ttk.Button(barra, text="■ PARAR TODO", style="Peligro.TButton",
                   command=self.parar_todo).pack(side="left", padx=(0, 12))
        ttk.Label(barra, text="MANEJO", style="Fondo.TLabel",
                  font=T.FUENTE_TITULO).pack(side="left", padx=(0, 4))
        for texto, valor in (("Apagado", "apagado"), ("Teclado (W/A/S/D)", "teclado"),
                             ("Control de Xbox", "xbox")):
            ttk.Radiobutton(barra, text=texto, value=valor, variable=self.manejo,
                            command=self.cambio_manejo).pack(side="left", padx=3)
        self.btn_asist = ttk.Button(barra, text="Asistencia de rumbo: ON",
                                    command=self.alternar_asistencia)
        self.btn_asist.pack(side="left", padx=12)
        self.btn_evasion = ttk.Button(barra, text="Evasión: ON", command=self.alternar_evasion)
        self.btn_evasion.pack(side="left", padx=(0, 12))
        self.btn_borde = ttk.Button(barra, text="Borde: ON", command=self.alternar_borde)
        self.btn_borde.pack(side="left", padx=(0, 12))
        ttk.Button(barra, text="Probar encoders", command=self.probar_encoders).pack(side="left")
        ttk.Button(barra, text="⟳ Reconectar", command=self.reconectar).pack(side="left", padx=(12, 0))
        ttk.Label(barra, text="Esc = parar   ·   Q = parar   ·   H = asistencia",
                  style="Fondo.TLabel").pack(side="right")

        # ---------------- Aviso grande: giroscopio sin calibrar (se muestra solo si hace falta)
        self.banner_gyro = tk.Frame(r, bg=T.ROJO)
        tk.Label(self.banner_gyro, text="⚠  GIROSCOPIO SIN CALIBRAR: la ruta no arranca y los puntos "
                                       "grabados salen mal. Deja el carro QUIETO y recalibra.",
                 bg=T.ROJO, fg="#ffffff", font=("Segoe UI", 11, "bold")).pack(side="left", padx=10, pady=4)
        ttk.Button(self.banner_gyro, text="Recalibrar giroscopio",
                   command=self.recalibrar_giroscopio).pack(side="right", padx=10, pady=3)
        self.banner_visible = False

        # ---------------- Indicadores grandes con mini grafica
        kpis = tk.Frame(r, bg=T.FONDO)
        kpis.pack(fill="x", padx=12)
        self.kpis_frame = kpis
        self.kpi = {}
        for clave, titulo_k, unidad, color in (
                ("v", "Velocidad", "m/s", T.CIAN),
                ("th", "Rumbo", "grados (izq +)", T.MORADO),
                ("us", "Obstáculo", "cm al frente", T.NARANJA),
                ("rpm", "RPM promedio", "der / izq", T.VERDE),
                ("gps", "GPS", "satélites", T.AMARILLO)):
            ind = T.Indicador(kpis, titulo_k, unidad, color)
            ind.pack(side="left", fill="x", expand=True, padx=(0, 8))
            self.kpi[clave] = ind

        cuerpo = tk.Frame(r, bg=T.FONDO)
        cuerpo.pack(fill="both", expand=True, padx=12, pady=8)

        # ---------------- Izquierda: mapa y ruta
        panel_mapa = T.Panel(cuerpo, "Mapas  //  odometría y GPS")
        panel_mapa.pack(side="left", fill="both", expand=True)
        self.pestanas = ttk.Notebook(panel_mapa)
        self.pestanas.pack(fill="both", expand=True, padx=4, pady=(2, 4))
        izq = tk.Frame(self.pestanas, bg=T.PANEL)
        self.pestanas.add(izq, text="ODOMETRÍA")
        self.mapa_gps = mapa_gps.MapaGPS(self.pestanas, self)
        self.pestanas.add(self.mapa_gps, text="MAPA GPS")
        # Dos filas de botones: en una sola el panel crecia y empujaba fuera de la
        # pantalla el tablero de Sistemas (no se veia GYRO en rojo).
        botones = tk.Frame(izq, bg=T.PANEL)
        botones.pack(fill="x", padx=8, pady=(4, 2))
        ttk.Button(botones, text="▶ Ejecutar ruta", style="Accion.TButton",
                   command=self.ejecutar_ruta).pack(side="left")
        ttk.Button(botones, text="Detener ruta", command=lambda: self.escribir("#WS")).pack(side="left", padx=3)
        ttk.Button(botones, text="Reiniciar origen", command=self.reiniciar_origen).pack(side="left", padx=3)
        ttk.Button(botones, text="Quitar último", command=self.quitar_punto).pack(side="left", padx=3)
        ttk.Button(botones, text="Borrar puntos", command=self.borrar_puntos).pack(side="left", padx=3)
        self.lbl_ruta = tk.Label(botones, text="0 PUNTOS", bg=T.PANEL, fg=T.ROSA,
                                 font=("Consolas", 10, "bold"))
        self.lbl_ruta.pack(side="right")
        botones2 = tk.Frame(izq, bg=T.PANEL)
        botones2.pack(fill="x", padx=8, pady=(0, 4))
        ttk.Button(botones2, text="● Grabar punto (P / LB)", style="Accion.TButton",
                   command=self.grabar_punto).pack(side="left")
        ttk.Button(botones2, text="✓ Terminé en la X", command=self.termine_en_x).pack(side="left", padx=3)
        ttk.Button(botones2, text="+ X", width=4, command=self.cerrar_en_x).pack(side="left", padx=3)
        ttk.Checkbutton(botones2, text="Esquinas en curva", variable=self.curvas,
                        style="Panel.TCheckbutton").pack(side="left", padx=(8, 0))
        ttk.Label(botones2, text="Vel (%)").pack(side="left", padx=(6, 2))
        ttk.Entry(botones2, width=4, textvariable=self.vel_ruta).pack(side="left")
        ttk.Label(botones2, text="Por cruce").pack(side="left", padx=(8, 2))
        ttk.Entry(botones2, width=6, textvariable=self.cruce_txt).pack(side="left")
        ttk.Button(botones2, text="−", width=3, command=lambda: self.zoom_mapa(0.8)).pack(side="right")
        ttk.Button(botones2, text="+", width=3, command=lambda: self.zoom_mapa(1.25)).pack(side="right", padx=(3, 0))
        ttk.Checkbutton(botones2, text="Seguir al carro", variable=self.seguir,
                        style="Panel.TCheckbutton").pack(side="right", padx=8)
        self.mapa = tk.Canvas(izq, bg=COLOR_MAPA, highlightthickness=0)
        self.mapa.pack(fill="both", expand=True, padx=8, pady=(0, 4))
        self.mapa.bind("<Button-1>", self.clic_mapa)
        self.mapa.bind("<Button-3>", lambda e: self.quitar_punto())
        self.mapa.bind("<MouseWheel>", self.rueda_mapa)
        self.mapa.bind("<Shift-MouseWheel>", self.rueda_mapa_h)
        self.mapa.bind("<ButtonPress-2>", self.presion_medio_mapa)
        self.mapa.bind("<B2-Motion>", self.mover_medio_mapa)
        tk.Label(izq, text="Clic izquierdo: agregar punto · clic derecho: quitar el último · "
                           "dos dedos / rueda: mover · pellizco, Ctrl+rueda o + −: zoom.  "
                           "El carro arranca en (0, 0) mirando hacia arriba.",
                 bg=T.PANEL, fg=T.TEXTO_TENUE, font=T.FUENTE_UI).pack(anchor="w", padx=8, pady=(0, 6))

        # ---------------- Derecha: sistemas, graficas, control de angulo, mensajes
        der = tk.Frame(cuerpo, bg=T.FONDO, width=560)
        der.pack(side="right", fill="both", padx=(10, 0))
        der.pack_propagate(False)

        sist = T.Panel(der, "Sistemas")
        sist.pack(fill="x")
        fila = tk.Frame(sist, bg=T.PANEL)
        fila.pack(fill="x", padx=6, pady=4)
        self.anillos = {}
        for clave, titulo_a, color in (("pd", "PWM der", T.CIAN), ("pi", "PWM izq", T.MORADO),
                                       ("ruta", "Ruta", T.ROSA)):
            a = T.Anillo(fila, titulo_a, color, tam=92)
            a.pack(side="left", padx=2)
            self.anillos[clave] = a
        self.tablero = T.TableroEstados(fila, ["ENLACE", "GYRO", "GPS", "RUTA", "ÁNGULO",
                                               "ASIST", "MANEJO", "OBST", "LOG"], columnas=3, alto=104)
        self.tablero.pack(side="left", fill="both", expand=True, padx=(6, 0))

        datos = tk.Frame(sist, bg=T.PANEL)
        datos.pack(fill="x", padx=8, pady=(0, 6))
        self.valores = {}
        campos = [("MODO", "modo"), ("POSICIÓN", "pos"), ("PWM D/I", "pwm"), ("RUTA", "wp"),
                  ("ASIST", "rumbo"), ("GPS", "gps"), ("GPS POS", "gpspos"), ("PISO", "piso")]
        for i, (titulo_c, clave) in enumerate(campos):
            fila_c, col = (i // 2, (i % 2) * 2)
            if clave == "gpspos":
                fila_c, col = 3, 2
            elif clave == "piso":
                fila_c, col = 4, 0
            tk.Label(datos, text=titulo_c, bg=T.PANEL, fg=T.TEXTO_TENUE,
                     font=T.FUENTE_TITULO).grid(row=fila_c, column=col, sticky="w", padx=(0, 6))
            v = tk.Label(datos, text="-", bg=T.PANEL, fg=T.TEXTO, font=T.FUENTE_MONO, anchor="w")
            v.grid(row=fila_c, column=col + 1, sticky="w", padx=(0, 14),
                   columnspan=3 if clave == "piso" else 1)
            self.valores[clave] = v
        self.valores["modo"].config(fg=T.CIAN, font=("Consolas", 10, "bold"))

        self.g_th = T.GraficaOscura(der, "Rumbo", "°", T.MORADO, alto=104)
        self.g_th.pack(fill="x", pady=(8, 0))
        self.g_v = T.GraficaOscura(der, "Velocidad", "m/s", T.CIAN, alto=92)
        self.g_v.pack(fill="x", pady=(6, 0))
        self.g_us = T.GraficaOscura(der, "Obstáculo al frente", "cm", T.NARANJA, alto=92, y_fijo=(0, 200))
        self.g_us.pack(fill="x", pady=(6, 0))

        ang = T.Panel(der, "Control de ángulo  (+ = derecha)")
        ang.pack(fill="x", pady=(8, 0))
        f1 = tk.Frame(ang, bg=T.PANEL)
        f1.pack(fill="x", padx=8, pady=(4, 2))
        ttk.Label(f1, text="Referencia").pack(side="left")
        self.ref = ttk.Entry(f1, width=6)
        self.ref.pack(side="left", padx=4)
        self.ref.bind("<Return>", lambda e: self.enviar_angulo())
        ttk.Button(f1, text="Ir", width=4, style="Accion.TButton",
                   command=self.enviar_angulo).pack(side="left")
        ttk.Radiobutton(f1, text="PID", value="PID", variable=self.modo_ang, style="Panel.TRadiobutton",
                        command=lambda: self.escribir("#CP")).pack(side="left", padx=(10, 0))
        ttk.Radiobutton(f1, text="ON/OFF", value="ONOFF", variable=self.modo_ang, style="Panel.TRadiobutton",
                        command=lambda: self.escribir("#CO")).pack(side="left")
        ttk.Button(f1, text="Apagar", command=lambda: self.escribir("#CX")).pack(side="left", padx=6)
        ttk.Button(f1, text="Recalibrar giroscopio", command=self.recalibrar_giroscopio).pack(side="left")
        f2 = tk.Frame(ang, bg=T.PANEL)
        f2.pack(fill="x", padx=8, pady=(2, 6))
        self.k = {}
        for nombre, valor in (("Kp", "3"), ("Ki", "0.5"), ("Kd", "0.15")):
            ttk.Label(f2, text=nombre).pack(side="left", padx=(0, 2))
            e = ttk.Entry(f2, width=5)
            e.insert(0, valor)
            e.pack(side="left", padx=(0, 8))
            self.k[nombre] = e
        ttk.Button(f2, text="Aplicar ganancias", command=self.enviar_ganancias).pack(side="left")
        ttk.Button(f2, text="Calibrar magnetómetro", command=self.calibrar_magnetometro).pack(side="left", padx=6)

        msj = T.Panel(der, "Mensajes del carro")
        msj.pack(fill="both", expand=True, pady=(8, 0))
        self.txt = tk.Text(msj, height=5, font=T.FUENTE_MONO_P, state="disabled", bg=T.PANEL_2,
                           fg=T.TEXTO, insertbackground=T.CIAN, relief="flat",
                           highlightthickness=0, padx=6, pady=4)
        self.txt.pack(fill="both", expand=True, padx=8, pady=(4, 8))

        # ---------------- Barra inferior
        pie = tk.Frame(r, bg=T.PANEL, highlightthickness=1, highlightbackground=T.BORDE)
        pie.pack(fill="x", side="bottom")
        self.lbl_ticker = tk.Label(pie, text="▸ Listo", bg=T.PANEL, fg=T.CIAN,
                                   font=T.FUENTE_MONO_P, anchor="w")
        self.lbl_ticker.pack(side="left", fill="x", expand=True, padx=10, pady=3)
        self.lbl_registro = tk.Label(pie, text=f"REGISTRO: {os.path.basename(self.csv_ruta)}",
                                     bg=T.PANEL, fg=T.TEXTO_TENUE, font=T.FUENTE_MONO_P)
        self.lbl_registro.pack(side="right", padx=10)

    # ================================================================ envio
    def reconectar(self):
        """Boton: cerrar la conexion y abrirla de nuevo (lo hace el hilo lector)."""
        if self.abrir is None:
            self.mensajes.append("CONEXION: no se puede reconectar desde aqui")
            return
        self.mensajes.append("CONEXION: reconectando...")
        self.pedir_reconexion = True

    def reabrir(self):
        """Cierra el puerto y lo vuelve a abrir hasta lograrlo (desde el hilo lector)."""
        self.conectado = False
        with self.lock:
            try:
                self.puerto.cerrar()
            except Exception:
                pass
        intento = 0
        while self.vivo and not self.pedir_reconexion:
            intento += 1
            try:
                nuevo = self.abrir()
            except Exception as e:
                if intento == 1 or intento % 5 == 0:
                    self.mensajes.append(f"CONEXION: intento {intento} sin exito ({e}); sigo intentando")
                time.sleep(RECONECTAR_CADA_S)
                continue
            if not self.vivo:
                nuevo.cerrar()
                return
            with self.lock:
                self.puerto = nuevo
            self.conectado = True
            self.t_reconexion = time.monotonic()
            self.mensajes.append("CONEXION: reconectado")
            self.enviar_configuracion()
            return

    def escribir(self, linea):
        if not self.conectado:
            return                             # reconectando: no llenar de errores
        try:
            with self.lock:
                self.puerto.escribir((linea + "\n").encode())
        except Exception as e:
            self.mensajes.append(f"ERROR al enviar: {e}")

    def enviar_letra(self, letra):
        """Las letras sueltas necesitan un hueco antes y despues."""
        def tarea():
            if not self.conectado:
                return
            try:
                with self.lock:
                    time.sleep(0.02)
                    self.puerto.escribir(letra.encode())
                    time.sleep(0.03)
            except Exception as e:
                self.mensajes.append(f"ERROR al enviar: {e}")
        threading.Thread(target=tarea, daemon=True).start()

    def parar_todo(self):
        self.envio_cancelar.set()              # que no termine de mandar la ruta ni el #WG
        self.manejo.set("apagado")
        self.escribir("#M0,0")
        self.escribir("#WS")
        self.escribir("#CX")
        self.enviar_letra("S")

    def alternar_asistencia(self):
        self.asistencia = not self.asistencia
        self.escribir("#H1" if self.asistencia else "#H0")
        self.btn_asist.config(text=f"Asistencia de rumbo: {'ON' if self.asistencia else 'OFF'}")

    def alternar_evasion(self):
        self.evasion = not self.evasion
        self.escribir("#E1" if self.evasion else "#E0")
        self.btn_evasion.config(text=f"Evasión: {'ON' if self.evasion else 'OFF'}")

    def alternar_borde(self):
        self.borde = not self.borde
        self.escribir("#B1" if self.borde else "#B0")
        self.btn_borde.config(text=f"Borde: {'ON' if self.borde else 'OFF'}")

    def cambio_manejo(self):
        if self.manejo.get() == "xbox" and self.xbox is None:
            try:
                self.xbox = cc.ControlXbox()
            except OSError as e:
                self.mensajes.append(f"ERROR: {e}")
                self.manejo.set("apagado")
        if self.manejo.get() == "apagado":
            self.escribir("#M0,0")
        self.root.focus_set()                  # que W/A/S/D no se escriban en un campo

    def enviar_angulo(self):
        try:
            v = float(self.ref.get().replace(",", "."))
        except ValueError:
            self.mensajes.append("Referencia de angulo no valida")
            return
        if -720 <= v <= 720:
            self.escribir(f"#A{int(round(v))}")

    def enviar_configuracion(self):
        """Lo que el carro debe tener activo. Se repite cuando el carro termina de
        arrancar ("Carro listo"), porque si arranco despues de conectar se pierde."""
        self.escribir("#H1" if self.asistencia else "#H0")
        self.escribir("#E1" if self.evasion else "#E0")
        self.escribir("#B1" if self.borde else "#B0")
        self.escribir("#L1")                   # registro de entradas a 50 Hz
        cal = calibrar_mag.cargar()            # correccion de canto guardada
        if cal:
            for c in calibrar_mag.comando(*cal):
                self.escribir(c)

    def recalibrar_giroscopio(self):
        """#G: el carro vuelve a medir el sesgo del giroscopio (debe estar QUIETO)."""
        self.manejo.set("apagado")
        self.escribir("#M0,0")
        self.escribir("#G")
        self.mensajes.append("GYRO: recalibrando... no muevas el carro unos segundos")

    def avisar_encoder(self):
        """Avisa (cada 5 s como mucho) si el firmware corrigio huecos del encoder."""
        p = self.pose
        if not p or p.get("ef") is None:
            return
        if self.ef_avisado is None or p["ef"] < self.ef_avisado:
            self.ef_avisado = p["ef"]          # primera lectura o el carro se reinicio
            return
        nuevos = p["ef"] - self.ef_avisado
        if nuevos > 0 and time.monotonic() - self.ef_aviso_t > 5.0:
            self.mensajes.append(f"AVISO ENCODER: {nuevos} huecos corregidos ({p['ef']} en total); "
                                 "un encoder se salta cuentas: revisa cable, conector y alimentacion")
            self.ef_avisado = p["ef"]
            self.ef_aviso_t = time.monotonic()

    def avisar_giroscopio(self):
        """Aviso una vez si el carro reporta el giroscopio sin calibrar."""
        p = self.pose
        mal = bool(p and p.get("gy") is False)
        if mal and not self.aviso_gyro:
            self.mensajes.append("ERROR GYRO: sin calibrar (se movio al encender). Deja el carro quieto "
                                 "y presiona 'Recalibrar giroscopio'; la ruta no arranca sin el.")
        self.aviso_gyro = mal
        # Franja roja arriba, imposible de no ver
        if mal and not self.banner_visible:
            self.banner_gyro.pack(fill="x", padx=12, pady=(0, 6), before=self.kpis_frame)
            self.banner_visible = True
        elif not mal and self.banner_visible:
            self.banner_gyro.pack_forget()
            self.banner_visible = False

    def calibrar_magnetometro(self):
        """Una vuelta completa con el control de angulo, ajuste de la elipse y #Q."""
        if self.cal_mag is not None:
            return
        self.manejo.set("apagado")
        self.mensajes.append("MAG: calibrando... el carro va a dar dos vueltas sobre su eje")
        self.cal_mag = []
        self.cal_inicio = time.monotonic()
        self.escribir("#M0,0")
        self.escribir("#CP")
        self.escribir("#Z")
        self.escribir("#A720")                 # + = derecha; dos vueltas (mas muestras)
        self.root.after(500, self.revisar_calibracion)

    def revisar_calibracion(self):
        datos = list(self.cal_mag or [])
        giro = (max(t for _, t in datos) - min(t for _, t in datos)) if datos else 0.0
        quieto = bool(self.pose and abs(self.pose["v"]) < 0.01 and self.pose["rd"] == 0 and self.pose["ri"] == 0)
        tiempo = time.monotonic() - self.cal_inicio
        if not ((giro >= 700 and quieto) or tiempo > 60):
            self.root.after(300, self.revisar_calibracion)
            return
        self.escribir("#CX")
        self.cal_mag = None
        if giro < 340 or len(datos) < 50:
            self.mensajes.append(f"ERROR MAG: solo giro {giro:.0f} grados; repite la calibracion")
            return
        muestras = [m for m, _ in datos]
        off, esc, ejes = calibrar_mag.ajustar(muestras)
        _, rms, radio = calibrar_mag.calidad(muestras, [th for _, th in datos], off, esc, ejes)
        self.mensajes.append(f"MAG: campo horizontal {radio:.1f} uT, error contra el giroscopio {rms:.1f} grados")
        if rms > 15 or not (10 <= radio <= 70):
            self.mensajes.append("ERROR MAG: la calibracion salio mala (¿metal cerca?); no se aplico")
            return
        calibrar_mag.guardar(off, esc, rms)
        for c in calibrar_mag.comando(off, esc):
            self.escribir(c)
        self.mensajes.append("MAG: calibracion aplicada y guardada (se manda sola al conectar)")

    def enviar_ganancias(self):
        try:
            vals = [float(self.k[n].get().replace(",", ".")) for n in ("Kp", "Ki", "Kd")]
        except ValueError:
            self.mensajes.append("Ganancia no valida")
            return
        if all(0 <= v <= 99.99 for v in vals):
            self.escribir("#K{},{},{}".format(*(int(round(v * 100)) for v in vals)))

    def aplicar_rodeo(self, texto):
        """El carro metio 2 puntos de paso para rodear un obstaculo (y quito los de un
        rodeo anterior): hacer lo mismo en la copia de la ruta para dibujarla bien."""
        m = re.search(r"quito (\d+), pongo (-?\d+),(-?\d+) (-?\d+),(-?\d+) cm en (\d+)", texto)
        if not m:
            return
        quito, x1, y1, x2, y2, en = (int(v) for v in m.groups())
        ruta = list(self.ruta_enviada)
        if en > len(ruta):
            return
        del ruta[en:en + quito]
        ruta[en:en] = [(x1 / 100.0, y1 / 100.0, True), (x2 / 100.0, y2 / 100.0, True)]
        self.ruta_enviada = ruta
        self.idx_parada = [k - quito + 2 if k >= en else k for k in self.idx_parada]

    def gps_posicion(self):
        if self.gps.get("FIX") != "1":
            return None
        try:
            return float(self.gps["LAT"]), float(self.gps["LON"])
        except (KeyError, ValueError):
            return None

    def ejecutar_ruta_odometria(self, puntos, espera_ms, reiniciar):
        """Ruta ya en metros del marco de la odometria (desde el mapa GPS)."""
        if len(puntos) > 20:
            self.mensajes.append(f"ERROR RUTA: {len(puntos)} puntos; el maximo es 20 (quita algunos)")
            return
        self.puntos_gps = list(puntos)         # aparte: no se guarda encima de la ruta grabada
        if reiniciar:
            with self.datos_lock:
                self.rastro.clear()
            self.centro = [0.0, 0.0]
        self.enviar_ruta(self.puntos_gps, espera_ms, reiniciar, origen="gps")

    def puntos_mostrados(self):
        """Paradas que se dibujan en el mapa de odometria."""
        if self.ruta_origen == "gps" and self.puntos_gps:
            return self.puntos_gps
        return self.puntos

    def ruta_a_enviar(self, puntos, inicio=None):
        """Paradas del usuario -> lista para el carro (con arcos si esta activado)."""
        if inicio is None:
            inicio = (self.pose["x"], self.pose["y"]) if self.pose else (0.0, 0.0)
        return curvas.ruta_con_curvas(inicio, puntos, curvas=self.curvas.get())

    def enviar_ruta(self, puntos, espera_ms=None, reiniciar=False, origen="odo"):
        enviados, idx = self.ruta_a_enviar(puntos, (0.0, 0.0) if reiniciar else None)
        self.ruta_enviada, self.idx_parada = enviados, idx
        self.ruta_origen = origen
        if len(puntos) and self.curvas.get():
            pasos = sum(1 for p in enviados if p[2])
            self.mensajes.append(f"RUTA: {len(puntos)} paradas + {pasos} puntos de curva")

        # Un solo envio a la vez: si habia otro en curso, se cancela y se espera
        if self.envio_hilo is not None and self.envio_hilo.is_alive():
            self.envio_cancelar.set()
            self.envio_hilo.join(timeout=1.5)
        cancelar = threading.Event()
        self.envio_cancelar = cancelar
        self.ruta_esperada = len(enviados)
        vel = self.velocidad_ruta()            # leer Tk aqui, no desde el hilo de envio
        # Paradas "por cruce" (solo la ruta de odometria, que es la que tiene los numeros)
        cruce = set()
        if origen == "odo":
            self.guardar_puntos()
            cruce = {idx[k - 1] for k in self.cruce_lista() if k - 1 < len(idx)}
        for (x, y, _) in enviados:
            if abs(x) >= 999.99 or abs(y) >= 999.99:
                self.mensajes.append("ERROR RUTA: un punto esta a mas de 999 m del origen; no se mando")
                return

        def linea(texto, pausa):
            if cancelar.is_set():
                raise InterruptedError
            self.escribir(texto)
            time.sleep(pausa)

        def tarea():
            try:
                if reiniciar:
                    linea("#O", 0.1)
                if espera_ms is not None:
                    linea(f"#WE{espera_ms}", 0.05)
                linea(f"#WV{vel}", 0.05)
                linea("#WC", 0.05)
                for i, (x, y, paso) in enumerate(enviados):
                    marca = ",1" if paso else (",2" if i in cruce else "")
                    linea(f"#W{int(round(x * 100))},{int(round(y * 100))}" + marca, 0.04)
                time.sleep(0.05)
                linea("#WG", 0.0)
            except InterruptedError:
                self.mensajes.append("RUTA: envio cancelado (no se arranco)")
        self.manejo.set("apagado")             # que el manejo no le quite el control
        self.envio_hilo = threading.Thread(target=tarea, daemon=True)
        self.envio_hilo.start()

    def velocidad_ruta(self):
        try:
            v = int(float(self.vel_ruta.get().replace(",", ".")))
        except ValueError:
            v = 80
        return max(30, min(100, v))

    # ---------------- ruta
    def ejecutar_ruta(self):
        if not self.puntos:
            self.mensajes.append("Agrega puntos en el mapa primero")
            return
        if len(self.puntos) > 20:
            self.mensajes.append(f"ERROR RUTA: {len(self.puntos)} puntos; el maximo es 20. Quita algunos "
                                 "(la meta debe quedar como ultimo punto)")
            return
        self.enviar_ruta(list(self.puntos))

    def grabar_punto(self):
        """Teach and repeat: agrega a la ruta el punto donde esta el carro ahora
        (odometria). Antes de empezar: carro en la X y 'Reiniciar origen'."""
        if not self.pose:
            self.mensajes.append("RUTA: no hay posicion del carro todavia")
            return
        if self.pose["md"] == "RUTA":
            return                             # no grabar mientras recorre la ruta
        if self.pose.get("gy") is False:
            self.mensajes.append("ERROR RUTA: no se grabo el punto: el giroscopio no esta calibrado "
                                 "(sin el, el rumbo sale de los encoders y los puntos salen mal)")
            return
        x, y = round(self.pose["x"], 2), round(self.pose["y"], 2)
        if self.puntos and math.hypot(x - self.puntos[-1][0], y - self.puntos[-1][1]) < 0.15:
            self.mensajes.append("RUTA: muy cerca del punto anterior; no se grabo")
            return
        if len(self.puntos) >= 20:
            self.mensajes.append("RUTA: maximo 20 puntos")
            return
        self.puntos.append((x, y))
        self.seguir.set(True)
        self.mensajes.append(f"RUTA: punto {len(self.puntos)} grabado en ({x:+.2f}, {y:+.2f})")
        self.guardar_puntos()

    def cerrar_en_x(self):
        """Ultimo punto = la X (el origen)."""
        if self.puntos and math.hypot(*self.puntos[-1]) < 0.05:
            return
        if len(self.puntos) >= 20:
            self.mensajes.append("ERROR RUTA: ya hay 20 puntos; quita uno para poner la X como meta")
            return
        self.puntos.append((0.0, 0.0))
        self.mensajes.append(f"RUTA: punto {len(self.puntos)} = la X (0, 0)")
        self.guardar_puntos()

    def termine_en_x(self):
        """Al grabar: el carro ya regreso FISICAMENTE a la X (manejado, sin cargarlo).
        La meta se pone donde la odometria cree que esta ahora, no en (0, 0): asi los
        errores que se repiten igual al grabar y al repetir (escala del giroscopio y de
        los encoders) se cancelan (principio de teach and repeat)."""
        if not self.pose:
            self.mensajes.append("RUTA: no hay posicion del carro todavia")
            return
        if self.pose.get("gy") is False:
            self.mensajes.append("ERROR RUTA: el giroscopio no esta calibrado; la meta saldria mal")
            return
        x, y = round(self.pose["x"], 3), round(self.pose["y"], 3)
        if self.puntos and math.hypot(x - self.puntos[-1][0], y - self.puntos[-1][1]) < 0.05:
            self.puntos[-1] = (x, y)           # reemplazar un "+ X" o un punto casi igual
        elif len(self.puntos) >= 20:
            self.mensajes.append("ERROR RUTA: ya hay 20 puntos; quita uno para poner la meta")
            return
        else:
            self.puntos.append((x, y))
        self.mensajes.append(f"RUTA: meta = donde la odometria marco la X al grabar ({x:+.3f}, {y:+.3f}); "
                             f"a {math.hypot(x, y) * 100:.0f} cm de (0, 0)")
        self.guardar_puntos()

    def archivo_puntos(self):
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "mapas", "ruta_odometria.json")

    def cruce_lista(self):
        """Waypoints (1 = el primero) que valen al cruzar su perpendicular."""
        nums = []
        for t in self.cruce_txt.get().replace(";", ",").replace(" ", ",").split(","):
            if t.strip().isdigit():
                k = int(t)
                if 1 <= k <= len(self.puntos) and k not in nums:
                    nums.append(k)
        return sorted(nums)

    def guardar_puntos(self):
        try:
            self.puntos_mtime, aviso = archivos.guardar(self.archivo_puntos(),
                                                        {"puntos": self.puntos, "cruce": self.cruce_lista()},
                                                        self.puntos_mtime)
            if aviso:
                self.mensajes.append(aviso)
        except OSError as e:
            self.mensajes.append(f"ERROR: no se pudo guardar la ruta ({e})")

    def cargar_puntos(self):
        datos, self.puntos_mtime = archivos.cargar(self.archivo_puntos())
        try:
            self.puntos = [tuple(p) for p in datos["puntos"]]
        except (TypeError, KeyError, ValueError):
            return
        try:
            self.cruce_guardado = ", ".join(str(int(k)) for k in datos.get("cruce", []))
        except (TypeError, ValueError):
            self.cruce_guardado = ""
        if getattr(self, "cruce_txt", None) is not None:
            self.cruce_txt.set(self.cruce_guardado)
        if len(self.puntos) > 20:
            self.mensajes.append(f"AVISO RUTA: el archivo tiene {len(self.puntos)} puntos (maximo 20 al ejecutar)")
        if self.puntos:
            self.mensajes.append(f"RUTA: {len(self.puntos)} puntos de la sesion anterior "
                                 "(Borrar puntos para empezar otra)")

    def quitar_punto(self):
        if self.puntos:
            self.puntos.pop()
            self.guardar_puntos()

    def borrar_puntos(self, confirmar=True):
        if self.puntos and confirmar:
            if not messagebox.askyesno(
                    "Borrar puntos", f"¿Borrar los {len(self.puntos)} puntos de la ruta?\n\n"
                    "Se guarda una copia en mapas/ruta_odometria_borrada.json.", parent=self.root):
                return
            try:                               # copia por si fue un error
                with open(self.archivo_puntos().replace(".json", "_borrada.json"), "w",
                          encoding="utf-8") as f:
                    json.dump({"puntos": self.puntos}, f)
            except OSError:
                pass
        self.puntos.clear()
        self.guardar_puntos()
        self.escribir("#WC")

    def reiniciar_origen(self):
        self.escribir("#O")
        with self.datos_lock:
            self.rastro.clear()
        self.centro = [0.0, 0.0]

    # ================================================================ teclado
    def foco_en_campo(self):
        w = self.root.focus_get()
        return isinstance(w, (ttk.Entry, tk.Entry, tk.Text))

    def tecla_baja(self, ev):
        if self.foco_en_campo():
            return
        k = ev.keysym.lower()
        if self.manejo.get() == "teclado":
            if k in ("w", "a", "s", "d", "shift_l", "shift_r"):
                self.teclas.add(k)
            elif k == "q":
                self.parar_todo()
            elif k == "h":
                self.alternar_asistencia()
        if k == "p":
            self.grabar_punto()
        if k == "escape":
            self.parar_todo()

    def tecla_sube(self, ev):
        self.teclas.discard(ev.keysym.lower())

    # ================================================================ ciclo
    def probar_encoders(self):
        """Ruedas en el aire: las dos giran igual 20 s y se buscan huecos en cada encoder."""
        if self.prueba_enc is not None:
            return
        if not messagebox.askyesno(
                "Probar encoders",
                "Levanta el carro para que las ruedas queden EN EL AIRE (sin tocar nada).\n\n"
                "Las dos ruedas van a girar 20 segundos. Mientras gira puedes mover un poco el\n"
                "cable del encoder sospechoso: si se pierden cuentas, la prueba lo detecta.\n\n"
                "¿Empezar?", parent=self.root):
            return
        self.envio_cancelar.set()
        self.manejo.set("apagado")
        self.escribir("#WS")
        self.escribir("#CX")
        self.escribir("#L1")
        self.prueba_enc = {"fin": time.monotonic() + PRUEBA_ENC_S, "tramas": []}
        self.mensajes.append(f"PRUEBA ENCODERS: girando {PRUEBA_ENC_S:.0f} s con las ruedas en el aire...")

    def paso_prueba_encoders(self):
        p = self.prueba_enc
        if time.monotonic() < p["fin"]:
            self.escribir(f"#M{PRUEBA_ENC_PWM},{PRUEBA_ENC_PWM}")
            return
        self.escribir("#M0,0")
        self.prueba_enc = None
        try:
            texto, _ = prueba_encoders.analizar(p["tramas"])
        except Exception as e:             # nunca dejar el ciclo sin reprogramar
            texto = f"ERROR PRUEBA ENCODERS: {e}"
        self.mensajes.append(texto)

    @staticmethod
    def escalar_mando(izq, der, escala):
        """Las dos ruedas por el mismo factor (la curva no cambia), sin pasar de 100."""
        mayor = max(abs(izq), abs(der), 1)
        k = min(escala, 100.0 / mayor)
        return int(round(izq * k)), int(round(der * k))

    def ciclo(self):
        if not self.vivo:
            return
        if self.prueba_enc is not None:
            self.paso_prueba_encoders()
            self.refrescar()
            self.root.after(PERIODO_MS, self.ciclo)
            return
        modo = self.manejo.get()
        # El mismo "Vel (%)" de la ruta escala el manejo manual: con 80 % (el de
        # siempre) se maneja igual que antes; 40 % = la mitad. Shift = 100 %.
        escala = self.velocidad_ruta() / 80.0
        if modo == "teclado":
            rapido = bool({"shift_l", "shift_r"} & self.teclas)
            vel = 1.0 if rapido else cc.VEL_TECLADO
            acel = (vel if "w" in self.teclas else 0.0) - (vel if "s" in self.teclas else 0.0)
            giro = (1.0 if "d" in self.teclas else 0.0) - (1.0 if "a" in self.teclas else 0.0)
            izq, der = cc.mezclar(acel, giro)
            if not rapido:
                izq, der = self.escalar_mando(izq, der, escala)
            self.escribir(f"#M{izq},{der}")
        elif modo == "xbox" and self.xbox is not None:
            acel, giro, letras, _ = self.xbox.leer()
            for letra in letras:
                if letra == "PUNTO":
                    self.grabar_punto()
                elif letra == "ASIST":
                    self.alternar_asistencia()
                elif letra == "S":
                    self.parar_todo()
                else:
                    self.enviar_letra(letra)
            izq, der = cc.mezclar(acel, giro)
            izq, der = self.escalar_mando(izq, der, escala)
            self.escribir(f"#M{izq},{der}")
        self.refrescar()
        self.root.after(PERIODO_MS, self.ciclo)

    # ================================================================ recepcion
    def lector(self):
        resto = b""
        while self.vivo:
            if self.pedir_reconexion and self.abrir is not None:
                self.pedir_reconexion = False
                self.reabrir()
                resto = b""
                continue
            try:
                datos = self.puerto.leer()
            except Exception as e:
                if self.abrir is None:
                    self.mensajes.append(f"ERROR: {e}")
                    return
                self.mensajes.append(f"CONEXION: se perdio ({e}); reconectando...")
                self.reabrir()
                resto = b""
                continue
            if not datos:
                ahora = time.monotonic()
                # Enlace "mudo" (WiFi que se cayo sin cerrar el socket): reconectar
                if (self.abrir is not None and self.ultimo_dato and
                        ahora - self.ultimo_dato > SIN_DATOS_RECONECTAR_S and
                        ahora - self.t_reconexion > SIN_DATOS_RECONECTAR_S):
                    self.mensajes.append(f"CONEXION: {SIN_DATOS_RECONECTAR_S:.0f} s sin datos; reconectando...")
                    self.reabrir()
                    resto = b""
                    continue
                time.sleep(0.02)
                continue
            resto += datos
            *lineas, resto = resto.split(b"\n")
            for linea in lineas:
                try:
                    self.procesar(linea.decode(errors="replace").strip())
                except Exception as e:     # una linea rara no debe matar la recepcion
                    self.mensajes.append(f"ERROR al procesar una linea del carro: {e}")
            if len(resto) > 8192:
                resto = b""

    def contar_trama(self, texto):
        """Revisa el XOR y si se perdieron tramas (saltos en seq)."""
        try:
            cuerpo, ck = texto[2:].rsplit("*", 1)
            x = 0
            for ch in cuerpo:
                x ^= ord(ch)
            if x != int(ck, 16):
                self.log_perdidas += 1
                return
            seq = int(cuerpo.split(",", 1)[0])
        except ValueError:
            self.log_perdidas += 1
            return
        if self.log_seq is not None:
            salto = (seq - self.log_seq) % 65536
            if 1 < salto < 1000:
                self.log_perdidas += salto - 1
        self.log_seq = seq
        self.log_tramas += 1
        p = self.prueba_enc
        if p is not None:
            v = cuerpo.split(",")
            try:
                p["tramas"].append((int(v[1]), int(v[2]), int(v[3])))
            except (IndexError, ValueError):
                pass

    def procesar(self, texto):
        if not texto:
            return
        self.ultimo_dato = time.monotonic()
        if self.crudo:
            try:
                self.crudo.write(texto + "\n")
            except ValueError:                 # ya se cerro
                pass
        if texto.startswith("L:"):
            self.contar_trama(texto)
            return
        if texto.startswith("P: "):
            c = dict(PATRON_CAMPOS.findall(texto))
            try:
                p = {"x": int(c["x"]) / 1000.0, "y": int(c["y"]) / 1000.0, "th": int(c["th"]) / 10.0,
                     "v": int(c["v"]) / 1000.0, "rd": int(c["rd"]) / 10.0, "ri": int(c["ri"]) / 10.0,
                     "pd": int(c["pd"]) / 10.0, "pi": int(c["pi"]) / 10.0, "us": int(c["us"]) / 10.0,
                     "md": c.get("md", "?"), "wp": c.get("wp", "0/0"),
                     "gy": (c["gy"] == "1") if "gy" in c else None,
                     "ef": int(c["ef"]) if c.get("ef", "").isdigit() else None,
                     "piso": piso_de(c)}
            except (KeyError, ValueError):
                return
            t = time.monotonic() - self.t0
            if "mg" in c:
                try:
                    self.mag.append((t, int(c["mg"]) / 10.0, c.get("mv") == "1"))
                    cal = self.cal_mag            # copia local: la calibracion lo pone en None
                    if cal is not None and "mx" in c:
                        cal.append(((int(c["mx"]) / 10, int(c["my"]) / 10, int(c["mz"]) / 10),
                                             int(c["th"]) / 10.0))
                except ValueError:
                    pass
            self.pose = p
            with self.datos_lock:
                if not self.rastro or math.hypot(p["x"] - self.rastro[-1][0],
                                                 p["y"] - self.rastro[-1][1]) > 0.005:
                    self.rastro.append((p["x"], p["y"]))
                self.serie.append((t, p["th"], p["v"], p["us"], (p["rd"] + p["ri"]) / 2))
            if self.csv:
                self.csv.writerow([f"{t:.2f}", p["x"], p["y"], p["th"], p["v"], p["rd"], p["ri"],
                                   p["pd"], p["pi"], p["us"], p["md"], p["wp"]])
        elif texto.startswith("GPS:"):
            resto = texto[4:].strip()
            c = dict(PATRON_CAMPOS.findall(resto))
            estado = "con posicion" if c.get("FIX") == "1" else resto.split(" ")[0].lower()
            self.gps = {"estado": estado, **c}
            pos = self.gps_posicion()
            if pos and (not self.gps_rastro or pos != self.gps_rastro[-1]):
                self.gps_rastro.append(pos)
                if self.pose:
                    with self.datos_lock:
                        self.ajuste_gps.agregar(pos[0], pos[1], self.pose["x"], self.pose["y"])
        elif texto.startswith("RUMBO:"):
            self.rumbo_linea = texto[6:].strip()
        elif texto.startswith("ANG: modo="):
            self.ang_linea = texto[5:]
        elif texto.startswith(("DER:", "DIAG:", "DISTANCIA OBJETO")):
            pass
        elif texto.startswith("RUTA: iniciada con "):
            self.mensajes.append(texto)
            try:
                n = int(texto.split("con ")[1].split()[0])
            except (IndexError, ValueError):
                n = None
            if self.ruta_esperada is not None and n is not None and n != self.ruta_esperada:
                self.mensajes.append(f"ERROR RUTA: el carro recibio {n} puntos de {self.ruta_esperada}; "
                                     "se detuvo. Vuelve a ejecutar la ruta.")
                self.escribir("#WS")
            self.ruta_esperada = None
        elif texto.startswith("RUTA: rodeo por la "):
            self.mensajes.append(texto)
            self.aplicar_rodeo(texto)
        elif texto.startswith("ODO: posicion reiniciada"):
            self.mensajes.append(texto)
            with self.datos_lock:
                self.ajuste_gps.reiniciar()        # otro marco: el ajuste viejo ya no sirve
        elif texto.startswith("Carro listo"):
            self.mensajes.append(texto)
            self.enviar_configuracion()
        elif texto.startswith(PREFIJOS_MENSAJE):
            self.mensajes.append(texto)

    # ================================================================ dibujo
    def a_pantalla(self, x, y):
        w = max(self.mapa.winfo_width(), 100)
        h = max(self.mapa.winfo_height(), 100)
        sx = w / 2 - (y - self.centro[1]) * self.escala
        sy = h / 2 - (x - self.centro[0]) * self.escala
        return sx, sy

    def a_mundo(self, sx, sy):
        w = max(self.mapa.winfo_width(), 100)
        h = max(self.mapa.winfo_height(), 100)
        x = self.centro[0] + (h / 2 - sy) / self.escala
        y = self.centro[1] + (w / 2 - sx) / self.escala
        return x, y

    def clic_mapa(self, ev):
        if len(self.puntos) >= 20:
            self.mensajes.append("Maximo 20 puntos por ruta")
            return
        x, y = self.a_mundo(ev.x, ev.y)
        self.puntos.append((round(x, 2), round(y, 2)))
        self.guardar_puntos()
        self.seguir.set(False)                 # para que el mapa no se mueva mientras planeas

    def desplazar_mapa(self, dx, dy):
        """Mueve el contenido del mapa dx, dy pixeles (arriba en pantalla = +x, izquierda = +y)."""
        self.seguir.set(False)
        self.centro = [self.centro[0] + dy / self.escala, self.centro[1] + dx / self.escala]

    def rueda_mapa(self, ev):
        if not mapa_gps.es_zoom(ev):
            self.desplazar_mapa(0, ev.delta * mapa_gps.PASO_RUEDA)   # rueda / dos dedos: mover
            return
        factor = 1.15 ** (ev.delta / 120.0)    # Ctrl + rueda: un paso; pellizco: poquito
        self.escala = min(800.0, max(20.0, self.escala * factor))

    def zoom_mapa(self, factor):
        self.escala = min(800.0, max(20.0, self.escala * factor))

    def rueda_mapa_h(self, ev):
        self.desplazar_mapa(ev.delta * mapa_gps.PASO_RUEDA, 0)

    def presion_medio_mapa(self, ev):
        self.arrastre_medio = (ev.x, ev.y)

    def mover_medio_mapa(self, ev):
        """Arrastrar con la rueda presionada: mover el mapa."""
        if getattr(self, "arrastre_medio", None):
            x0, y0 = self.arrastre_medio
            self.desplazar_mapa(ev.x - x0, ev.y - y0)
            self.arrastre_medio = (ev.x, ev.y)

    def dibujar_gps_en_odometria(self, c, w, h):
        x0, psi0 = self.mapa_gps.x0, self.mapa_gps.psi0
        with self.datos_lock:
            pts = self.ajuste_gps.puntos_odo(x0, psi0)
            texto = self.ajuste_gps.texto(x0, psi0)
            gps = self.gps_posicion()
            actual = self.ajuste_gps.gps_a_odo(*gps, x0, psi0) if gps else None
        apagado = T.mezclar(T.AMARILLO, COLOR_MAPA, 0.45)
        for (x, y) in pts:
            sx, sy = self.a_pantalla(x, y)
            c.create_oval(sx - 2, sy - 2, sx + 2, sy + 2, fill=apagado, outline="")
        if actual:
            sx, sy = self.a_pantalla(*actual)
            try:
                error_m = max(2.0, 2.5 * float(self.gps.get("HDOP", "2")))
            except ValueError:
                error_m = 5.0
            r = error_m * self.escala
            c.create_oval(sx - r, sy - r, sx + r, sy + r, outline=T.AMARILLO, dash=(3, 3))
            c.create_oval(sx - 5, sy - 5, sx + 5, sy + 5, fill=T.AMARILLO, outline="#000000")
        c.create_text(72, h - 8, text=texto, anchor="sw", fill=T.AMARILLO, font=("Consolas", 9))

    def dibujar_mapa(self):
        c = self.mapa
        c.delete("all")
        w = max(c.winfo_width(), 100)
        h = max(c.winfo_height(), 100)
        if self.seguir.get() and self.pose:
            self.centro = [self.pose["x"], self.pose["y"]]

        # Rejilla cada 0.5 m (cada 1 m mas marcada)
        paso = 0.5 if self.escala >= 60 else 1.0
        x0, y_izq = self.a_mundo(0, 0)
        x1, y_der = self.a_mundo(w, h)
        i = math.floor(min(x0, x1) / paso)
        while i * paso <= max(x0, x1):
            _, sy = self.a_pantalla(i * paso, 0)
            entero = abs((i * paso) % 1.0) < 1e-6
            c.create_line(0, sy, w, sy, fill=COLOR_EJES if i == 0 else
                          (COLOR_REJILLA_1M if entero else COLOR_REJILLA))
            if entero:
                c.create_text(6, sy - 8, text=f"x={i * paso:g} m", anchor="w", fill=T.TEXTO_TENUE,
                              font=("Consolas", 8))
            i += 1
        j = math.floor(min(y_izq, y_der) / paso)
        while j * paso <= max(y_izq, y_der):
            sx, _ = self.a_pantalla(0, j * paso)
            entero = abs((j * paso) % 1.0) < 1e-6
            c.create_line(sx, 0, sx, h, fill=COLOR_EJES if j == 0 else
                          (COLOR_REJILLA_1M if entero else COLOR_REJILLA))
            j += 1

        # Origen
        ox, oy = self.a_pantalla(0, 0)
        c.create_oval(ox - 4, oy - 4, ox + 4, oy + 4, outline=T.TEXTO_TENUE)

        # Rastro (con un halo para que brille)
        with self.datos_lock:
            rastro = list(self.rastro)
        if len(rastro) >= 2:
            pts = []
            for (x, y) in rastro:
                pts.extend(self.a_pantalla(x, y))
            c.create_line(*pts, fill=T.mezclar(T.CIAN, COLOR_MAPA, 0.25), width=6)
            c.create_line(*pts, fill=COLOR_RASTRO, width=2)

        # GPS en vivo, puesto en el marco de la odometria
        self.dibujar_gps_en_odometria(c, w, h)

        # Ruta: desde el carro (o el origen) por todos los puntos
        idx_actual = 0
        if self.pose:
            try:
                idx_actual = int(self.pose["wp"].split("/")[0])
            except ValueError:
                idx_actual = 0
        en_ruta = bool(self.pose and self.pose["md"] == "RUTA")
        pts_usuario = self.puntos_mostrados()
        if pts_usuario:
            # Desde donde esta el carro por el camino que sigue (con las curvas)
            inicio = (self.pose["x"], self.pose["y"]) if self.pose else (0.0, 0.0)
            if en_ruta and self.ruta_enviada:
                camino = [(x, y) for (x, y, _) in self.ruta_enviada[idx_actual:]]
            else:
                camino = [(x, y) for (x, y, _) in self.ruta_a_enviar(pts_usuario, inicio)[0]]
            pts = list(self.a_pantalla(*inicio))
            for (x, y) in camino:
                pts.extend(self.a_pantalla(x, y))
            if len(pts) >= 4:
                c.create_line(*pts, fill=COLOR_RUTA, width=2, dash=(6, 4))
            mapa_idx = self.idx_parada if (en_ruta and len(self.idx_parada) == len(pts_usuario)) else None
            for n, (x, y) in enumerate(pts_usuario):
                sx, sy = self.a_pantalla(x, y)
                k = mapa_idx[n] if mapa_idx else n
                hecho = en_ruta and k < idx_actual
                siguiente = en_ruta and not hecho and (n == 0 or (mapa_idx[n - 1] if mapa_idx else n - 1) < idx_actual)
                color = COLOR_HECHO if hecho else COLOR_RUTA
                r = 10 if siguiente else 8
                if siguiente:
                    c.create_oval(sx - r - 5, sy - r - 5, sx + r + 5, sy + r + 5,
                                  outline=T.mezclar(color, COLOR_MAPA, 0.4), width=2)
                c.create_oval(sx - r, sy - r, sx + r, sy + r, outline=color, width=2,
                              fill=T.mezclar(color, COLOR_MAPA, 0.25))
                c.create_text(sx, sy, text=str(n + 1), font=("Consolas", 8, "bold"), fill=T.TEXTO)

        # Carro: triangulo en su posicion y rumbo (th: + = izquierda)
        if self.pose:
            x, y, th = self.pose["x"], self.pose["y"], math.radians(self.pose["th"])
            sx, sy = self.a_pantalla(x, y)
            c.create_oval(sx - 18, sy - 18, sx + 18, sy + 18, fill=T.mezclar(T.CIAN, COLOR_MAPA, 0.12),
                          outline=T.mezclar(T.CIAN, COLOR_MAPA, 0.35))
            largo = 0.18
            ancho = 0.10
            frente = (x + largo * 0.6 * math.cos(th), y + largo * 0.6 * math.sin(th))
            atras = (x - largo * 0.4 * math.cos(th), y - largo * 0.4 * math.sin(th))
            izq = (atras[0] - ancho * math.sin(th), atras[1] + ancho * math.cos(th))
            der = (atras[0] + ancho * math.sin(th), atras[1] - ancho * math.cos(th))
            pts = []
            for p in (frente, izq, der):
                pts.extend(self.a_pantalla(*p))
            c.create_polygon(*pts, fill=COLOR_CARRO, outline="#ffffff", width=1)
            c.create_text(sx + 22, sy - 14, anchor="w", fill=T.CIAN, font=("Consolas", 8),
                          text=f"({x:+.2f}, {y:+.2f}) {self.pose['th']:+.0f}°")
        c.create_text(w - 8, h - 10, text=f"{self.escala:.0f} px/m", anchor="e", fill=T.TEXTO_TENUE,
                      font=("Consolas", 8))

    @staticmethod
    def texto_piso(p):
        """Fila PISO del panel: lectura de cada lado contra el piso normal aprendido."""
        piso = p.get("piso") if p else None
        if not piso:
            return {"text": "-", "fg": T.TEXTO}
        partes = []
        for k, (nombre, bit) in enumerate((("int", 1), ("ext", 2))):
            cm = piso[nombre]
            lectura = "sin eco" if cm < 0 else f"{cm:.1f}"
            base = piso["base"][k]
            normal = f" ({base:.1f})" if base > 0 else " (aprendiendo)"
            borde = " BORDE" if piso["borde"] & bit else ""
            partes.append(f"{nombre} {lectura}{normal}{borde}")
        # Solo el exterior sin piso = el borde esta entre los dos sensores: bien (amarillo)
        color = T.ROJO if piso["borde"] & 1 else (T.AMARILLO if piso["borde"] else T.TEXTO)
        return {"text": "  ·  ".join(partes) + " cm", "fg": color}

    def refrescar(self):
        p = self.pose
        with self.datos_lock:
            s = list(self.serie)
        recientes = s[-80:]
        if p:
            v = self.valores
            v["modo"].config(text=p["md"])
            v["pos"].config(text=f"x {p['x']:+.2f}  y {p['y']:+.2f} m")
            v["pwm"].config(text=f"{p['pd']:.0f} / {p['pi']:.0f} %")
            v["wp"].config(text=f"punto {p['wp']}")
            self.kpi["v"].actualizar(f"{p['v']:+.2f}", [q[2] for q in recientes])
            self.kpi["th"].actualizar(f"{p['th']:+.1f}°", [q[1] for q in recientes])
            self.kpi["us"].actualizar("sin eco" if p["us"] < 0 else f"{p['us']:.0f}",
                                      [q[3] for q in recientes if q[3] >= 0])
            self.kpi["rpm"].actualizar(f"{(p['rd'] + p['ri']) / 2:.0f}", [q[4] for q in recientes])
            self.kpi["rpm"].unidad = f"der {p['rd']:.0f} / izq {p['ri']:.0f}"
            self.anillos["pd"].actualizar(abs(p["pd"]) / 100.0, f"{p['pd']:.0f}%")
            self.anillos["pi"].actualizar(abs(p["pi"]) / 100.0, f"{p['pi']:.0f}%")
            try:
                hechos, total = (int(n) for n in p["wp"].split("/"))
            except ValueError:
                hechos, total = 0, 0
        else:
            for clave in ("v", "th", "us", "rpm"):
                self.kpi[clave].actualizar("-", [])
            self.anillos["pd"].actualizar(0, "-")
            self.anillos["pi"].actualizar(0, "-")
            hechos, total = 0, 0
        total = total or len(self.puntos)
        self.anillos["ruta"].actualizar(hechos / total if total else 0, f"{hechos}/{total}")
        self.valores["rumbo"].config(text=(self.rumbo_linea[:30] or
                                           ("ON" if self.asistencia else "OFF")))
        g = self.gps
        fix = g.get("FIX") == "1"
        if fix:
            self.valores["gps"].config(text=f"FIX {g.get('SAT', '?')} sat HDOP {g.get('HDOP', '?')}")
            self.valores["gpspos"].config(text=f"{g.get('LAT', '?')}, {g.get('LON', '?')}")
        else:
            self.valores["gps"].config(text=f"{g.get('estado', '-')} {g.get('SAT', '')}")
            self.valores["gpspos"].config(text="-")
        self.valores["piso"].config(**self.texto_piso(p))
        sat = g.get("SAT", "-")
        self.kpi["gps"].unidad = f"HDOP {g.get('HDOP', '-')}" if fix else "sin posición"
        self.kpi["gps"].actualizar(sat, [])
        self.lbl_ruta.config(text=f"{len(self.puntos)} PUNTOS")
        self.lbl_reloj.config(text=time.strftime("%H:%M:%S"))

        edad = time.monotonic() - self.ultimo_dato if self.ultimo_dato else None
        if not self.conectado:
            self.lbl_conexion.config(text="● RECONECTANDO...", fg=T.AMARILLO)
            enlace = "aviso"
        elif edad is None:
            self.lbl_conexion.config(text="● ESPERANDO DATOS", fg=T.TEXTO_TENUE)
            enlace = "off"
        elif edad > 2.0:
            self.lbl_conexion.config(text=f"● SIN DATOS HACE {edad:.0f} s", fg=T.ROJO)
            enlace = "mal"
        else:
            self.lbl_conexion.config(text="● EN LÍNEA", fg=T.VERDE)
            enlace = "ok"

        md = p["md"] if p else ""
        us = p["us"] if p else -1
        self.tablero.actualizar({
            "ENLACE": enlace,
            "GYRO": "off" if not p or p.get("gy") is None else ("ok" if p["gy"] else "mal"),
            "GPS": "ok" if fix else ("aviso" if g.get("estado") not in (None, "sin datos") else "off"),
            "RUTA": "activo" if md == "RUTA" else ("aviso" if self.puntos else "off"),
            "ÁNGULO": "activo" if md == "ANGULO" else "off",
            "ASIST": "activo" if self.asistencia else "off",
            "MANEJO": "activo" if self.manejo.get() != "apagado" else "off",
            "OBST": "off" if us < 0 or not p else ("mal" if us <= 20 else ("aviso" if us <= 50 else "ok")),
            "LOG": "ok" if self.csv else "mal",
        })

        self.avisar_giroscopio()
        self.avisar_encoder()
        t_fin = time.monotonic() - self.t0
        self.g_th.dibujar(t_fin, [(q[0], q[1]) for q in s])
        self.g_v.dibujar(t_fin, [(q[0], q[2]) for q in s])
        self.g_us.dibujar(t_fin, [(q[0], q[3]) for q in s if q[3] >= 0])
        if self.pestanas.index("current") == 1:
            self.mapa_gps.dibujar()
        else:
            self.dibujar_mapa()

        if self.mensajes:
            self.txt.config(state="normal")
            while self.mensajes:
                m = self.mensajes.popleft()
                if m == getattr(self, "ultimo_msg", None):
                    continue                   # no repetir el mismo mensaje seguido
                self.ultimo_msg = m
                self.txt.insert("end", m + "\n")
                self.lbl_ticker.config(text="▸ " + m, fg=T.ROJO if m.startswith("ERROR") else T.CIAN)
            self.txt.see("end")
            self.txt.config(state="disabled")
        if self._f:
            self._f.flush()
        if self.crudo:
            self.crudo.flush()
        if self.log_tramas:
            self.lbl_registro.config(
                text=f"REGISTRO: {os.path.basename(self.csv_ruta)} · entradas {self.log_tramas}"
                     f" · perdidas {self.log_perdidas}",
                fg=T.AMARILLO if self.log_perdidas else T.TEXTO_TENUE)

    # ================================================================ archivo
    def abrir_csv(self):
        carpeta = os.path.join(os.path.dirname(os.path.abspath(__file__)), "registros")
        try:
            os.makedirs(carpeta, exist_ok=True)
            ruta = os.path.join(carpeta, time.strftime("dashboard_%Y%m%d_%H%M%S.csv"))
            self._f = open(ruta, "w", newline="", encoding="utf-8")
            w = csv.writer(self._f)
            w.writerow(["t_s", "x_m", "y_m", "rumbo_deg", "v_ms", "rpm_der", "rpm_izq",
                        "pwm_der", "pwm_izq", "obstaculo_cm", "modo", "punto"])
            return ruta, w
        except OSError:
            self._f = None
            return "(no se pudo crear)", None

    def cerrar(self):
        if not self.vivo:
            return
        self.vivo = False
        try:
            self.escribir("#M0,0")
            self.escribir("#WS")
            self.escribir("#L0")
        finally:
            if self._f:
                self._f.close()
            if self.crudo:
                self.crudo.close()
            self.root.destroy()

    def ejecutar(self):
        self.root.mainloop()


def main():
    ap = argparse.ArgumentParser(description="Dashboard del carro autonomo")
    ap.add_argument("--puerto", help="WIFI, COM5 = Bluetooth (ESP32), COM11 = cable USB (NUCLEO)")
    ap.add_argument("--ip", default=cc.WIFI_DIRECCION)
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    puerto_nombre = (args.puerto or cc.elegir_puerto()).upper()

    def abrir():
        if puerto_nombre == "WIFI":
            return cc.PuertoWifi(args.ip, cc.WIFI_PUERTO)
        return cc.PuertoSerie(puerto_nombre, args.baud)

    try:
        if puerto_nombre == "WIFI":
            print(f"Conectando por WiFi a {args.ip}:{cc.WIFI_PUERTO}...")
        else:
            print(f"Conectando a {puerto_nombre}... (por Bluetooth tarda unos segundos)")
        puerto = abrir()
    except OSError as e:
        print(f"ERROR: no se pudo conectar ({e}).")
        if puerto_nombre == "WIFI":
            print("Revisa que la compu este en la red 'ElCarritoNosOdia'.")
        return 1
    print("Conectado. Abriendo el dashboard...")
    try:
        d = Dashboard(puerto, puerto_nombre, abrir=abrir)
        d.ejecutar()
    finally:
        try:
            d.puerto.cerrar()                  # el que este abierto al final (pudo reconectar)
        except (NameError, Exception):
            puerto.cerrar()
    print("Dashboard cerrado; el carro se detiene.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
