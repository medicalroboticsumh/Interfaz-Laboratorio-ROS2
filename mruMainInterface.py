#librerias estandar
import subprocess
import time
import threading
import os
import signal
import re
import psutil
import atexit #para ejecutar una función antes del cierre de la interfaz
import sys
import rclpy
import xmlrpc.client
from rclpy.node import Node
from std_msgs.msg import Int32
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import WrenchStamped
 
from tkinter import *
from tkinter import ttk, font
from tkinter import messagebox as mb
import PIL.Image #para importar imagenes. Es el paquete pillow
import PIL.ImageTk
 
import cv2 #las openCV
#import tf
import numpy as np
import math
import serial
 
 
#import tf.transformations as tf  # para convertir quaternion a RPY
 
# librerias propias
import mruLab_rt as mruLab
 
from settings import Settings
variables = Settings()
 
class guiMain():
 
    #Función encargada de enviar señales a los procesos generados por launch service para que se cierren (No usada de momento)
    def limpiar_arbol_procesos(self):
        """
        Busca el proceso principal de ROS 2 y aniquila tanto a él 
        como a todos los nodos hijos que haya generado el LaunchService.
        """
        #Proceso que se encarga de lanzar todos los procesos de launch del robot
        proceso = variables.ur3e_ls 
 
        if proceso is not None and proceso.is_alive():
            try:
                # 1. Obtenemos el proceso padre a través de su PID (Process ID)
                parent = psutil.Process(proceso.pid)
                
                # 2. Obtenemos todos sus "hijos" (los nodos de ROS 2)
                children = parent.children(recursive=True)
                
                print(f"[LIMPIEZA] Encontrados {len(children)} nodos hijos. Enviando señal de apagado...")
 
                # 3. Enviamos la señal educada de apagado (SIGINT / Ctrl+C) a los hijos primero
                for child in children:
                    try:
                        child.send_signal(signal.SIGINT)
                    except psutil.NoSuchProcess:
                        pass
                
                # 4. Enviamos la señal al proceso padre (el worker de LaunchService)
                parent.send_signal(signal.SIGINT)
 
                # 5. Esperamos hasta 3 segundos para que se cierren elegantemente
                gone, alive = psutil.wait_procs(children + [parent], timeout=3.0)
 
                # 6. Si algún nodo rebelde sigue vivo tras 3 segundos, lo ejecutamos a la fuerza (SIGKILL)
                for p in alive:
                    print(f"[LIMPIEZA FORZADA] Matando proceso rebelde PID: {p.pid}")
                    p.kill()
 
                print("[LIMPIEZA] Todos los procesos de ROS 2 han sido terminados correctamente.")
 
            except psutil.NoSuchProcess:
                print("[LIMPIEZA] El proceso ya no existía.")
            except Exception as e:
                print(f"[ERROR LIMPIEZA] Fallo al limpiar procesos: {e}")
 
 
    #Función de seguridad que se llama en caso de que la ventana de la interfaz se cierre de forma inesperada para que que cierre los procesos
    def cerrar_aplicacion_segura(self):
        """
        Se ejecuta automáticamente cuando el usuario pulsa la 'X' de la ventana.
        Obliga a limpiar todos los procesos antes de permitir que Python muera.
        """
        print("\n[⚠] INICIANDO PROTOCOLO DE APAGADO MAESTRO...")
        
        # 1. APAGAR ROBOTS (Reutilizamos la lógica de tu botón 'Parar')
        # Llama directamente a la función que creamos para tu botón de "Parar UR3e".
        # (Si tienes una variable para saber si está encendido, úsala, si no, pon un try-except)
        try:
            print(" -> Apagando UR3e...")
            self.pararRobotUr3e() 
        except Exception as e:
            print(f" -> (UR3e ya estaba apagado o error menor: {e})")
        
        try:
            print(" -> Apagando UR5e...")
            self.pararRobotUr5e() 
        except Exception as e:
            print(f" -> (UR5e ya estaba apagado o error menor: {e})")
        
        #Detener Fresadora
        try:
            print(" -> Apagando Fresadora...")
            self.detener_fresadora() 
        except Exception as e:
            print(f" -> (Fresadora ya estaba apagado o error menor: {e})")
        #Detener Cinta
        try:
            print(" -> Apagando Cinta...")
            self.apagar_cinta()
        except Exception as e:
            print(f" -> (Cinta ya detenida o error menor: {e})")
        # ¡OJO! Si tienes un UR5e, pon aquí también su función:
        # try:
        #     self.pararRobotUr5e()
        # except Exception: pass
 
        # 2. LIMPIEZA DE FANTASMAS
        print(" -> Limpiando daemons residuales de ROS 2...")
        import os
        os.system("ros2 daemon stop")
        
        print("[✔] TODOS LOS SISTEMAS APAGADOS. Cerrando interfaz.")
        
        # 3. DESTRUIR LA VENTANA GRÁFICA
        self.raiz.destroy()
        
        # 4. LA GUILLOTINA (Cierre ineludible)
        # Esto asegura que si algún hilo rebelde intenta mantener a Python vivo,
        # el sistema operativo lo termine por la fuerza.
        os._exit(0)
    
    #Cierra todos los procesos de forma bruta en caso de que la interfaz crashee
    def limpieza_emergencia_atexit(self):
        """
        EL PARACAÍDAS. Solo se ejecuta si Python explota de forma imprevista.
        Aquí NO podemos usar nada de Tkinter ni pedir las cosas por favor. 
        Solo usamos fuerza bruta directa al sistema operativo.
        """
        print("\n[💥] CRASH DETECTADO. Ejecutando paracaídas de emergencia...")
        import os
        # Usamos > /dev/null 2>&1 para que no ensucie la terminal si no encuentra los procesos
        os.system("pkill -9 -f ur_robot_driver > /dev/null 2>&1")
        os.system("pkill -9 -f robot_state_publisher > /dev/null 2>&1")
        os.system("pkill -9 -f 'ros2 topic echo' > /dev/null 2>&1")
        os.system("pkill -9 -f controller_stopper_node > /dev/null 2>&1")
        os.system("pkill -9 -f micro_ros_agent > /dev/null 2>&1")
        os.system("ros2 daemon stop > /dev/null 2>&1")
        print("[✔] Sistema limpiado por fuerza bruta.")
 
   
    def __init__(self): #Constructor de la clase
        self.ur3e_process = None
        self.servidor_track_proc = None
        self.raiz = Tk()
        self.raiz.title("Interfaz Sala Cirugía, ROS")
        self.raiz.resizable(width=True, height=True)
        self.raiz.geometry('1300x850')
        self.raiz.minsize(1100, 700)
        self.raiz.maxsize(1400, 1100)
        self.raiz.configure(bg='beige')
        self.raiz.protocol("WM_DELETE_WINDOW", self.cerrar_aplicacion_segura) #En caso de cerrar la ventana se llama a la función que mata a los procesos
        atexit.register(self.limpieza_emergencia_atexit) #En caso de que se cierre la interfaz también se llama a la función para matar a todos los procesos
        fuente = font.Font(family="gothic", size=12, weight='bold')
        fuente1 = font.Font(family="gothic", size=16, weight='bold')
 
        #Para la fresadora
        rclpy.init(args=None)
        self.nodo_fresadora = rclpy.create_node('nodo_interfaz_fresadora')
        self.publisher_pwm = self.nodo_fresadora.create_publisher(Int32, '/pwm_cmd', 10)
 
        # Labels
        #img1 = PIL.Image.open("./images/logo_umh2.png")
        #logoUmh = PIL.ImageTk.PhotoImage(img1)
        img2 = PIL.Image.open("./images/logo_mru.png")
        logoMru = PIL.ImageTk.PhotoImage(img2)
        img3 = PIL.Image.open("./images/image_ur3e.png")
        image_ur3e = PIL.ImageTk.PhotoImage(img3)
        img4 = PIL.Image.open("./images/image_ur5e.png")
        image_ur5e = PIL.ImageTk.PhotoImage(img4)
        img5= PIL.Image.open("./images/image_onrobot1.png")
        image_onrobot1 = PIL.ImageTk.PhotoImage(img5)
        img6 = PIL.Image.open("./images/image_ur5e_ur3e.png")
        image_ur5e_ur3e = PIL.ImageTk.PhotoImage(img6)
 
        '''LAYOUT'''
        '''-------------------------------
        # Status frame. hecho con grid
        --------------------------------'''
        status_frame = Frame(self.raiz, width=100, height=960, bg="lightblue", relief="solid", bd=1)
        status_frame.pack(side="left", anchor = "ne", fill = "both", padx=5, pady=5)
        Label(status_frame, text="System Status", bg="lightblue", font=fuente1).grid(row=0, column=0,columnspan=2, padx=5, pady=5)
        Label(status_frame, image=logoMru).grid(row=1, column=0,columnspan=2, padx=5, pady=5)
        separ1 = ttk.Separator(status_frame, orient='horizontal')
        separ1.grid(row=2, column=0,columnspan=2, padx=5, pady=5)
        #self.botonIniciar = ttk.Button(status_frame, text="Iniciar Sistema", padding=(5, 5), command=self.iniciar)
        #self.botonIniciar.grid(row=3, column=0,columnspan=2, padx=5, pady=5, sticky="ew")
        
        '''
        #ros_frame (Crea todo lo relacionado con Roscore y RosMasteruri)
        ros_frame = Frame(status_frame, width=100, height=200, bg="lightgrey", relief="solid", bd=2)
        ros_frame.grid(row=4, column=0,columnspan=2, padx=5, pady=5, sticky="ew")
        label_rosccore = Label(ros_frame, text="Roscore:", font=("Helvetica", 12))
        label_rosccore.grid(row=0, column=0 )
        self.label_info_roscore = Label(ros_frame, text="Roscore no iniciado", bg="white", font=("Helvetica", 14), width=20)
        self.label_info_roscore.grid(row=0, column=1 )
        label_rosmasteruri = Label(ros_frame, text="RosmasterUri:", font=("Helvetica", 12))
        label_rosmasteruri.grid(row=1, column=0, sticky="ew")
        self.label_info_rosmasteruri = Label(ros_frame, text="---------", bg="white", font=("Helvetica", 14), width=20)
        self.label_info_rosmasteruri.grid(row=1, column=1 )
        '''
        
        # Construcción de los botones de chek de cada dispositivo que hay en el lateral
        connected_frame = Frame(status_frame, width=100, height=200, bg="lightgrey", relief="solid", bd=2)
        connected_frame.grid(row=5, column=0, columnspan=2, padx=5, pady=5, sticky="ew")
        label_connected_frame = Label(connected_frame, text="Connected equipment ", font=fuente)
        label_connected_frame.grid(row=0, column=0)
        self.checkbutton_ur3e = Checkbutton(connected_frame,text = "Ur3e:", state='disabled')
        self.checkbutton_ur3e.grid(row=1, column=0, sticky="w")
        #self.label_connection_ur3e = Label(connected_frame, text=" -----", font=fuente)
        #self.label_connection_ur3e.grid(row=1, column=1, sticky="w")
        self.checkbutton_ur5e = Checkbutton(connected_frame, text="Ur5e", state='disabled')
        self.checkbutton_ur5e.grid(row=2, column=0,sticky="w")
        checkbutton_ur5cb = Checkbutton(connected_frame, text="Ur5cb", state='disabled')
        checkbutton_ur5cb.grid(row=3, column=0,sticky="w")
        self.checkbutton_optitrack = Checkbutton(connected_frame, text="Optitrack",state='disabled')
        self.checkbutton_optitrack.grid(row=4, column=0,sticky="w")
        self.checkbutton_forcesensor1 = Checkbutton(connected_frame, text="F/T 1",state='disabled')
        self.checkbutton_forcesensor1.grid(row=5, column=0,sticky="w")
        checkbutton_forcesensor2 = Checkbutton(connected_frame, text="F/T 2",state='disabled')
        checkbutton_forcesensor2.grid(row=6, column=0,sticky="w")
        checkbutton_forcesensor3 = Checkbutton(connected_frame, text="F/T 3",state='disabled')
        checkbutton_forcesensor3.grid(row=7, column=0,sticky="w")
        checkbutton_ultrasound = Checkbutton(connected_frame, text="Ultrasound",state='disabled')
        checkbutton_ultrasound.grid(row=8, column=0, sticky="w")
        checkbutton_laparoscope = Checkbutton(connected_frame, text="Laparoscopic camera",state='disabled')
        checkbutton_laparoscope.grid(row=9, column=0, sticky="w")
        checkbutton_camera1 = Checkbutton(connected_frame, text="Camera 1",state='disabled')
        checkbutton_camera1.grid(row=10, column=0, sticky="w")
        checkbutton_camera2 = Checkbutton(connected_frame, text="Camera 2",state='disabled')
        checkbutton_camera2.grid(row=11, column=0, sticky="w")
        checkbutton_phantomR = Checkbutton(connected_frame, text="PhantomOmni Right",state='disabled')
        checkbutton_phantomR.grid(row=12, column=0, sticky="w")
        checkbutton_phantomL = Checkbutton(connected_frame, text="PhantomOmni Left",state='disabled')
        checkbutton_phantomL.grid(row=13, column=0, sticky="w")
 
        # Comunicaciones
        communication_frame = Frame(status_frame, width=100, height=200, bg="lightgrey", relief="solid", bd=2)
        communication_frame.grid(row=6, column=0, columnspan=2, padx=5, pady=5, sticky="ew")
        label_communication_frame = Label(communication_frame, text="Communications ", font=fuente)
        label_communication_frame.grid(row=0, column=0)
 
        #salir
        botonSalir = ttk.Button(status_frame, text="Salir", padding=(5, 5), command=self.salir)
        botonSalir.grid(row=7, column=0, columnspan=2, padx=5, pady=5, sticky="ew")
        '''
        # Botón Lanzar publicador de prueba
        botonLanzar = ttk.Button(status_frame, text="Lanzar Nodo", padding=(5, 5), command=self.lanzar_publicador)
        botonLanzar.grid(row=8, column=0, columnspan=2, padx=5, pady=5, sticky="ew")
        
        # Botón para leer la posicion del topic joint_states
        botonLeerPosicion = ttk.Button(status_frame, text="Leer Posicion", padding=(5, 5), command=self.lectura_datos_ur3e)
        botonLeerPosicion.grid(row=9, column=0, columnspan=2, padx=5, pady=5, sticky="ew")
        
        # Botón para simular una explosión del código
        self.boton_crash = ttk.Button(
            status_frame, 
            text="💥 SIMULAR EXPLOSIÓN", 
            padding=(5, 5),
            command=self.provocar_crash_fatal
        )
        self.boton_crash.grid(row=9, column=0, columnspan=2, padx=5, pady=5, sticky="ew")
        '''
        '''-------------------------------
        # Configuration frame
        --------------------------------'''
        configuration_frame = Frame(self.raiz, width=1280, height=960, bg="grey", relief="solid", bd=1)
        configuration_frame.pack(side="right", expand = 1, anchor = "nw", fill = "both", padx=5, pady=5)
        Label(configuration_frame, text="System Configuration", bg="grey", font = fuente1).pack(padx=5, pady=5)
 
        # Configuration tabs
        notebook = ttk.Notebook(configuration_frame)
        notebook.pack(expand=True, fill="both")
 
        #robot tab
        robots_tab = Frame(notebook, bg="lightgrey")
        # Ur3e_frame
        ur3e_frame = Frame(robots_tab, width=1180, height=100, bg="lightgrey", relief="solid", bd=2)
        ur3e_frame.grid(row=0, column=0, padx=5, pady=5, sticky="wens")
        imagen_ur3e = ttk.Label(ur3e_frame, image=image_ur3e, width=2, anchor="center")
        imagen_ur3e.grid(row=0, column=0, rowspan=3)
        label_ur3e = Label(ur3e_frame, text="UR3e: ", font=fuente1, fg="blue")
        label_ur3e.grid(row=0, column=1)
        self.label_ur3e_ip = Label(ur3e_frame, text=f"configurado como: {variables.ur3e_ip}", width=40, font=fuente, fg="blue")
        self.label_ur3e_ip.grid(row=0, column=2, sticky="e")
        self.botonCalibrarUr3e = ttk.Button(ur3e_frame, text="✓ Calibrar", padding=(5, 5), command=self.calibrarRobotUr3e)
        self.botonCalibrarUr3e.grid(row=1, column=1, padx=5, pady=5, sticky="ew")
        #self.botonLanzarUr3e = ttk.Button(ur3e_frame, text="▶  UR3e", padding=(5, 5), command=self.lanzarRobotUr3e)
        self.botonLanzarUr3e = ttk.Button(ur3e_frame, text="▶  UR3e", padding=(5, 5), command=self.lanzarRobotUr3e_api)
        self.botonLanzarUr3e.grid(row=1, column=2, padx=5, pady=5, sticky="ew")
        self.botonHomeUr3e = ttk.Button(ur3e_frame, text="☗ Home", padding=(5, 5), command=self.homeRobotUr3e, state="disabled")
        self.botonHomeUr3e.grid(row=1, column=4, padx=5, pady=5, sticky="ew")
        self.botonPose1Ur3e = ttk.Button(ur3e_frame, text=" Pose 1", padding=(5, 5), command=self.pose1RobotUr3e, state="disabled")
        self.botonPose1Ur3e.grid(row=1, column=5, padx=5, pady=5, sticky="ew")
        # Programa External Control en PolyScope (via Dashboard Server del driver)
        self.botonCargarExtCtrlUr3e = ttk.Button(ur3e_frame, text="⤓ Cargar External Control", padding=(5, 5),
                                                 command=self.cargarExternalControlUr3e, state="disabled")
        self.botonCargarExtCtrlUr3e.grid(row=1, column=6, padx=5, pady=5, sticky="ew")
        self.botonPlayUr3e = ttk.Button(ur3e_frame, text="▶ Play programa", padding=(5, 5),
                                        command=self.playProgramaUr3e, state="disabled")
        self.botonPlayUr3e.grid(row=1, column=7, padx=5, pady=5, sticky="ew")
        self.label_ur3e_info = Label(ur3e_frame, text="info of the roslaunch process",width=110, font=("Helvetica", 12))
        self.label_ur3e_info.grid(row=2, column=1, columnspan=9, sticky="ew")
        self.botonRegistrarposor = ttk.Button(ur3e_frame, text="Guardar info end-effector", padding=(5, 5), command=self.guardarinfotf, state="disabled")
        self.botonRegistrarposor.grid(row=2, column=2, padx=5, pady=5, sticky="w")
        
 
        separ2 = ttk.Separator(ur3e_frame, orient='horizontal')
        separ2.grid(row=3, column=0, columnspan=9, padx=5, pady=5)
        self.label_ur3e_jointstate = Label(ur3e_frame, text="Joint State ", font=("Helvetica", 14))
        self.label_ur3e_jointstate.grid(row=4, column=0)
        self.label_ur3e_jointstate_info = Label(ur3e_frame, text=" topic /joint_states", width=110, font=("Helvetica", 12))
        self.label_ur3e_jointstate_info.grid(row=4, column=1, columnspan=9, sticky="ew")
        separ3 = ttk.Separator(ur3e_frame, orient='horizontal')
        separ3.grid(row=5, column=0, columnspan=9, padx=5, pady=5)
        label_ur3e_wrench = Label(ur3e_frame, text="Wrench State ", font=("Helvetica", 14))
        label_ur3e_wrench.grid(row=6, column=0)
        self.label_ur3e_wrench_info = Label(ur3e_frame, text=" topic /wrench", width=110, font=("Helvetica", 12))
        self.label_ur3e_wrench_info.grid(row=6, column=1, columnspan=9, sticky="ew")
 
        # Ur5e_frame
        ur5e_frame = Frame(robots_tab, width=1180, height=100, bg="lightgrey", relief="solid", bd=2)
        ur5e_frame.grid(row=1, column=0, padx=5, pady=5, sticky="wens")
        imagen_ur5e = ttk.Label(ur5e_frame, image=image_ur5e, width=2, anchor="center")
        imagen_ur5e.grid(row=0, column=0, rowspan=3)
        label_ur5e = Label(ur5e_frame, text="UR5e: ", font=fuente1, fg="blue")
        label_ur5e.grid(row=0, column=1)
        self.label_ur5e_ip = Label(ur5e_frame, text=f"configurado como: {variables.ur5e_ip}", width=40, font=fuente, fg="blue")
        self.label_ur5e_ip.grid(row=0, column=2, sticky="e")
        self.botonCalibrarUr5e = ttk.Button(ur5e_frame, text="✓ Calibrar", padding=(5, 5), command=self.calibrarRobotUr5e)
        self.botonCalibrarUr5e.grid(row=1, column=1, padx=5, pady=5, sticky="ew")
        self.botonLanzarUr5e = ttk.Button(ur5e_frame, text="▶  UR5e", padding=(5, 5), command=self.lanzarRobotUr5e_api)
        self.botonLanzarUr5e.grid(row=1, column=2, columnspan=2, padx=5, pady=5, sticky="ew")
        self.botonHomeUr5e = ttk.Button(ur5e_frame, text="☗ Home", padding=(5, 5), command=self.homeRobotUr5e, state="disabled")
        self.botonHomeUr5e.grid(row=1, column=4, padx=5, pady=5, sticky="ew")
        self.botonPose1Ur5e = ttk.Button(ur5e_frame, text=" Pose 1", padding=(5, 5), command=self.pose1RobotUr5e, state="disabled")
        self.botonPose1Ur5e.grid(row=1, column=5, padx=5, pady=5, sticky="ew")
        self.label_ur5e_info = Label(ur5e_frame, text=" info of the roslaunch process", width=110, font=("Helvetica", 12))
        self.label_ur5e_info.grid(row=2, column=1, columnspan=9, sticky="ew")
        separ4 = ttk.Separator(ur5e_frame, orient='horizontal')
        separ4.grid(row=3, column=0, columnspan=9, padx=5, pady=5)
        label_ur5e_jointstate = Label(ur5e_frame, text="Joint State ", font=("Helvetica", 14))
        label_ur5e_jointstate.grid(row=4, column=0)
        self.label_ur5e_jointstate_info = Label(ur5e_frame, text=" topic /joint_states", width=110, font=("Helvetica", 12))
        self.label_ur5e_jointstate_info.grid(row=4, column=1, columnspan=9, sticky="ew")
        separ5 = ttk.Separator(ur5e_frame, orient='horizontal')
        separ5.grid(row=5, column=0, columnspan=9, padx=5, pady=5)
        label_ur5e_wrench = Label(ur5e_frame, text="Wrench State ", font=("Helvetica", 14))
        label_ur5e_wrench.grid(row=6, column=0)
        self.label_ur5e_wrench_info = Label(ur5e_frame, text=" topic /wrench", width=110, font=("Helvetica", 12))
        self.label_ur5e_wrench_info.grid(row=6, column=1, columnspan=9, sticky="ew")
 
        # Dual_frame
        dual_frame = Frame(robots_tab, width=1180, height=100, bg="lightgrey", relief="solid", bd=2)
        dual_frame.grid(row=2, column=0, padx=5, pady=5, sticky="wens")
        imagen_dual = ttk.Label(dual_frame, image=image_ur5e_ur3e, width=4, anchor="center")
        imagen_dual.grid(row=0, column=0, rowspan=3)
        label_dual = Label(dual_frame, text="Dual Configuration: ", font=fuente1, fg="blue")
        label_dual.grid(row=0, column=1)
        self.label_dual_ip = Label(dual_frame, text=" Ur3e & Ur5e", width=40, font=fuente, fg="blue")
        self.label_dual_ip.grid(row=0, column=2, sticky="e", padx=15,)
        self.botonLanzardual = ttk.Button(dual_frame, text="▶  UR5e and Ur3e", padding=(5, 5), command=self.lanzaDualRobots_api)
        self.botonLanzardual.grid(row=1, column=2, columnspan=2, padx=5, pady=5, sticky="ew")
        self.botonDualHomeUR5e = ttk.Button(dual_frame, text="☗ Home UR5e", padding=(5, 5), command=self.homeDualRobotUr5e,
                                        state="disabled")
        self.label_dual_info = Label(dual_frame, text=" info of the roslaunch process", width=110, font=("Helvetica", 12))
        self.label_dual_info.grid(row=2, column=1, columnspan=9, sticky="ew")
        self.botonDualHomeUR5e.grid(row=3, column=3, padx=5, pady=5, sticky="ew")
        self.botonDualHomeUR3e = ttk.Button(dual_frame, text="☗ Home UR3e", padding=(5, 5), command=self.homeDualRobotUr3e,
                                            state="disabled")
        self.botonDualHomeUR3e.grid(row=3, column=2, padx=5, pady=5, sticky="ew")
        self.botonDualPose1UR5e = ttk.Button(dual_frame, text="Pose 1 UR5e", padding=(5, 5), command=self.pose1DualRobotUr5e,
                                        state="ditime.sleep(3)sabled")
        self.botonDualPose1UR5e.grid(row=4, column=3, padx=5, pady=5, sticky="ew")
        self.botonDualPose1UR3e = ttk.Button(dual_frame, text="Pose 1 UR3e", padding=(5, 5), command=self.pose1DualRobotUr3e,
                                            state="disabled")
        self.botonDualPose1UR3e.grid(row=4, column=2, padx=5, pady=5, sticky="ew")
 
 
        # forcesensor tab
        forcesensor_tab = Frame(notebook, bg="lightgrey")
        # onrobot1_frame
        onrobot1_frame = Frame(forcesensor_tab, width=1180, height=100, bg="lightgrey", relief="solid", bd=2)
        onrobot1_frame.grid(row=0, column=0, padx=5, pady=5, sticky="wens")
        imagen_onrobot1 = ttk.Label(onrobot1_frame, image=image_onrobot1, width=2, anchor="center")
        imagen_onrobot1.grid(row=0, column=0, rowspan=2)
        label_onrobot1 = Label(onrobot1_frame, text="OnRobot: ", font=("Helvetica", 14))
        label_onrobot1.grid(row=0, column=1)
        self.botonBrowserOnrobot1 = ttk.Button(onrobot1_frame, text="ℹ︎ Zero OnRobot1", padding=(5, 5),
                                              command=self.browserOnRobot1)
        self.botonBrowserOnrobot1.grid(row=0, column=2, padx=5, pady=5, sticky="ew")
        self.botonLanzaronrobot1 = ttk.Button(onrobot1_frame, text="▶  OnRobot1 node", padding=(5, 5), command = self.lanzarOnRobot1)
        self.botonLanzaronrobot1.grid(row=0, column=3, padx=5, pady=5, sticky="ew")
        self.label_onrobot1_ip = Label(onrobot1_frame, text=" IP of the OnRobot ", width=40, font=("Helvetica", 12))
        self.label_onrobot1_ip.grid(row=0, column=4, sticky="e")
 
        self.botonPublicarFuerzasonrobot1 = ttk.Button(onrobot1_frame, text="▶  Publicar Fuerzas", padding=(5, 5), command = self.PublicarFuerzasOnRobot1)
        self.botonPublicarFuerzasonrobot1.grid(row=1, column=3, padx=5, pady=5, sticky="ew")
        self.label_onrobot1_info = Label(onrobot1_frame, text=" -----------------------------------------", width=110,font=("Helvetica", 12))
        self.label_onrobot1_info.grid(row=1, column=4, columnspan=9, sticky="ew") #LABEL QUE ME INDICA SI SE ESTAN PUBLICNDO O NO LAS FUERZAS
 
 
        ################################### Fresadora tab ####################################
        fresadora_tab = Frame(notebook, bg="lightgrey")
        # 1. Título de la sección
        lbl_titulo = Label(fresadora_tab, text="Control de Potencia - Fresadora", bg="lightgrey", font=("Arial", 12, "bold"))
        lbl_titulo.pack(pady=15)
 
        # 2. Botón para encender el Agente
        # NOTA: 'command=self.lanzar_agente' llama a la función que crearemos abajo
        btn_agente = Button(fresadora_tab, text="1. Conectar Fresadora", bg="lightblue", font=("Arial", 10), command=self.lanzar_agente)
        btn_agente.pack(pady=10)
 
        # 3. Etiqueta y Slider de Velocidad
        lbl_velocidad = Label(fresadora_tab, text="2.Ajustar Velocidad (PWM):", bg="lightgrey")
        lbl_velocidad.pack(pady=5)
 
        # NOTA: 'command=self.mover_slider' envía el valor automáticamente al soltar o mover
        self.slider_fresadora = Scale(fresadora_tab, from_=0, to=255, orient=HORIZONTAL, length=300, bg="lightgrey", command=self.mover_slider)
        self.slider_fresadora.pack(pady=10)
 
        # 4. Botón de Parada de Emergencia / Desconectar
        btn_detener = Button(fresadora_tab, text="Detener Fresadora", bg="red", fg="white", font=("Arial", 10, "bold"), command=self.detener_fresadora)
        btn_detener.pack(pady=15)
 
        notebook.add(robots_tab, text="Robots")
        notebook.add(forcesensor_tab, text="Forcesensors")
        notebook.add(fresadora_tab, text="Fresadora")
 
        ################################### Soft Robotics tab ####################################
        soft_robotics_tab = Frame(notebook, bg="lightgrey")
        
        # 1. Título de la sección
        lbl_titulo_sr = Label(soft_robotics_tab, text="Control SRCU-Mini - Soft Robotics", bg="lightgrey", font=("Arial", 12, "bold"))
        lbl_titulo_sr.pack(pady=15)
 
        # 2. Botones de Acción Digital (Grasp y Release en DO0)
        frame_botones_sr = Frame(soft_robotics_tab, bg="lightgrey")
        frame_botones_sr.pack(pady=10)
 
        btn_grasp = Button(frame_botones_sr, text="Grasp (Cerrar)", bg="lightblue", font=("Arial", 10, "bold"), command=self.enviar_grasp)
        btn_grasp.pack(side=LEFT, padx=10)
 
        btn_release = Button(frame_botones_sr, text="Release (Abrir)", bg="lightcoral", font=("Arial", 10, "bold"), command=self.enviar_release)
        btn_release.pack(side=LEFT, padx=10)
 
        # 3. Slider de Grip Strength [2 - 14]
        lbl_strength = Label(soft_robotics_tab, text="Ajustar Grip Strength [2-14]:", bg="lightgrey")
        lbl_strength.pack(pady=5)
 
        # Eliminamos 'command=self.aplicar_strength'
        self.slider_strength = Scale(soft_robotics_tab, from_=2.0, to=14.0, resolution=0.1, 
                                     orient=HORIZONTAL, length=300, bg="lightgrey")
        self.slider_strength.set(8.0) # Valor por defecto
        self.slider_strength.pack(pady=5)
 
        # Enlazamos el evento de soltar el clic izquierdo al slider
        self.slider_strength.bind("<ButtonRelease-1>", self.aplicar_strength)
 
        # Botón extra para mandar la fuerza a 0 (Reposo)
        btn_zero_strength = Button(soft_robotics_tab, text="Fuerza a 0 (Reposo)", bg="orange", font=("Arial", 9), command=self.aplicar_strength_cero)
        btn_zero_strength.pack(pady=5)
 
        ''' version sin slider
        # 3. Contador Numérico de Grip Strength [2 - 14]
        lbl_strength = Label(soft_robotics_tab, text="Ajustar Grip Strength [2-14]:", bg="lightgrey")
        lbl_strength.pack(pady=5)
 
        # Usamos Spinbox en lugar de Scale
        self.spinbox_strength = Spinbox(soft_robotics_tab, from_=2.0, to=14.0, increment=0.1, font=("Arial", 11), width=10)
        self.spinbox_strength.delete(0, "end")
        self.spinbox_strength.insert(0, "8.0") # Valor por defecto
        self.spinbox_strength.pack(pady=5)
 
        btn_apply_strength = Button(soft_robotics_tab, text="Enviar Strength", bg="lightgreen", font=("Arial", 10), command=self.aplicar_strength)
        btn_apply_strength.pack(pady=5)
        
        # Botón extra para mandar la fuerza a 0 (ya que el 1 no se puede usar)
        btn_zero_strength = Button(soft_robotics_tab, text="Fuerza a 0 (Reposo)", bg="orange", font=("Arial", 9), command=self.aplicar_strength_cero)
        btn_zero_strength.pack(pady=5)
        '''
 
        # 4. Contador Numérico de Opening Amount [0 - 480]
        lbl_opening = Label(soft_robotics_tab, text="Ajustar Opening Amount [0-480]:", bg="lightgrey")
        lbl_opening.pack(pady=5)
 
        self.spinbox_opening = Spinbox(soft_robotics_tab, from_=0, to=480, increment=1, font=("Arial", 11), width=10)
        self.spinbox_opening.delete(0, "end")
        self.spinbox_opening.insert(0, "240") # Valor por defecto
        self.spinbox_opening.pack(pady=5)
 
        btn_apply_opening = Button(soft_robotics_tab, text="Enviar Opening", bg="lightgreen", font=("Arial", 10), command=self.aplicar_opening)
        btn_apply_opening.pack(pady=10)
 
        # Añadimos las pestañas al notebook
        notebook.add(robots_tab, text="Robots")
        notebook.add(forcesensor_tab, text="Forcesensors")
        notebook.add(fresadora_tab, text="Fresadora")
        notebook.add(soft_robotics_tab, text="Soft Robotics")
 
        ################################### OnRobot 2FG7 tab ####################################
        onrobot_2fg7_tab = Frame(notebook, bg="lightgrey")
        
        lbl_titulo_onrobot = Label(onrobot_2fg7_tab, text="Control OnRobot 2FG7", bg="lightgrey", font=("Arial", 12, "bold"))
        lbl_titulo_onrobot.pack(pady=15)
 
        # Botón para lanzar el nodo OnRobot 2FG7
        self.btn_lanzar_onrobot = Button(onrobot_2fg7_tab, text="Conectar pinza", bg="grey", font=("Arial", 10, "bold"), command=self.lanzar_onrobot_2fg7)
        self.btn_lanzar_onrobot.pack(pady=10)
 
        # Botones Grasp y Release
        frame_botones_onrobot = Frame(onrobot_2fg7_tab, bg="lightgrey")
        frame_botones_onrobot.pack(pady=10)
 
        btn_grasp_onrobot = Button(frame_botones_onrobot, text="Grasp (Cerrar a 35mm)", bg="lightblue", font=("Arial", 10, "bold"), command=self.enviar_grasp_onrobot)
        btn_grasp_onrobot.pack(side=LEFT, padx=10)
 
        btn_release_onrobot = Button(frame_botones_onrobot, text="Release (Abrir a 70mm)", bg="lightcoral", font=("Arial", 10, "bold"), command=self.enviar_release_onrobot)
        btn_release_onrobot.pack(side=LEFT, padx=10)
 
        # Slider para Gap [35 - 70]
        lbl_gap = Label(onrobot_2fg7_tab, text="Ajustar Gap (mm) [35-70]:", bg="lightgrey")
        lbl_gap.pack(pady=5)
        self.slider_gap = Scale(onrobot_2fg7_tab, from_=35.0, to=70.0, resolution=1.0, orient=HORIZONTAL, length=300, bg="lightgrey")
        self.slider_gap.set(50.0)
        self.slider_gap.pack(pady=5)
        self.slider_gap.bind("<ButtonRelease-1>", self.aplicar_ajustes_onrobot)
 
        # Slider para Force [20 - 140]
        lbl_force = Label(onrobot_2fg7_tab, text="Ajustar Grip Strength [20-140]:", bg="lightgrey")
        lbl_force.pack(pady=5)
        self.slider_force = Scale(onrobot_2fg7_tab, from_=20, to=140, resolution=1, orient=HORIZONTAL, length=300, bg="lightgrey")
        self.slider_force.set(30)
        self.slider_force.pack(pady=5)
        self.slider_force.bind("<ButtonRelease-1>", self.aplicar_ajustes_onrobot)
 
        # Slider para Speed [0 - 100] 
        lbl_speed = Label(onrobot_2fg7_tab, text="Ajustar Velocidad [0-100]:", bg="lightgrey")
        lbl_speed.pack(pady=5)
        self.slider_speed = Scale(onrobot_2fg7_tab, from_=0, to=100, resolution=1, orient=HORIZONTAL, length=300, bg="lightgrey")
        self.slider_speed.set(50)
        self.slider_speed.pack(pady=5)
        self.slider_speed.bind("<ButtonRelease-1>", self.aplicar_ajustes_onrobot)
 
        # estado
        frame_estado_onrobot = Frame(onrobot_2fg7_tab, bg="white", relief="solid", bd=2)
        frame_estado_onrobot.pack(pady=20, padx=20, fill="x")
 
        Label(frame_estado_onrobot, text="Estado en tiempo real", bg="white", font=("Arial", 11, "bold")).pack(pady=5)
        
        self.lbl_grip_detected = Label(frame_estado_onrobot, text="Objeto agarrado: --", bg="white", font=("Arial", 12))
        self.lbl_grip_detected.pack(pady=5)
 
        self.lbl_force_actual = Label(frame_estado_onrobot, text="Fuerza ejercida: --", bg="white", font=("Arial", 12))
        self.lbl_force_actual.pack(pady=5)
 
        notebook.add(onrobot_2fg7_tab, text="OnRobot 2FG7")
        
        ################################### T1/T2 tab ####################################
        intercambiador_tab = Frame(notebook, bg="lightgrey")
 
        Label(intercambiador_tab, text="Intercambiador de Herramientas", bg="lightgrey",
              font=("Arial", 12, "bold")).pack(pady=15)
 
        # --- Botones principales: cambio completo de herramienta ---
        frame_principal = Frame(intercambiador_tab, bg="lightgrey")
        frame_principal.pack(pady=15)
 
        btn_change_2fg7 = Button(frame_principal, text="Cambiar de Soft a 2FG7", bg="lightgreen",
                                 font=("Arial", 12, "bold"), width=25, height=2,
                                 command=self.accion_change_to_2fg7)
        btn_change_2fg7.grid(row=0, column=0, padx=15, pady=10)
 
        btn_change_soft = Button(frame_principal, text="Cambiar de 2FG7 a Soft", bg="lightgreen",
                                 font=("Arial", 12, "bold"), width=25, height=2,
                                 command=self.accion_change_to_soft)
        btn_change_soft.grid(row=0, column=1, padx=15, pady=10)
 
        ttk.Separator(intercambiador_tab, orient='horizontal').pack(fill="x", padx=20, pady=10)
 
        # --- Botones secundarios: coger / dejar cada herramienta por separado ---
        Label(intercambiador_tab, text="Acciones individuales", bg="lightgrey",
              font=("Arial", 10, "bold")).pack(pady=5)
 
        frame_secundario = Frame(intercambiador_tab, bg="lightgrey")
        frame_secundario.pack(pady=10)
 
        # Fila 1: 2FG7
        btn_get_2fg7 = Button(frame_secundario, text="Coger 2FG7", bg="lightblue",
                              font=("Arial", 10, "bold"), width=15, command=self.accion_get_2fg7)
        btn_get_2fg7.grid(row=0, column=0, padx=10, pady=10)
 
        btn_put_2fg7 = Button(frame_secundario, text="Dejar 2FG7", bg="lightcoral",
                              font=("Arial", 10, "bold"), width=15, command=self.accion_put_2fg7)
        btn_put_2fg7.grid(row=0, column=1, padx=10, pady=10)
 
        # Fila 2: Soft
        btn_get_soft = Button(frame_secundario, text="Coger Soft", bg="lightblue",
                              font=("Arial", 10, "bold"), width=15, command=self.accion_get_soft)
        btn_get_soft.grid(row=1, column=0, padx=10, pady=10)
 
        btn_put_soft = Button(frame_secundario, text="Dejar Soft", bg="lightcoral",
                              font=("Arial", 10, "bold"), width=15, command=self.accion_put_soft)
        btn_put_soft.grid(row=1, column=1, padx=10, pady=10)
 
        # Añadir la pestaña al notebook
        notebook.add(intercambiador_tab, text="Intercambiador")
 
 
        ################################### Cinta tab ####################################
        cinta_tab = Frame(notebook, bg="lightgrey")
 
        Label(
            cinta_tab,
            text="Control Cinta Transportadora",
            bg="lightgrey",
            font=("Arial", 12, "bold")
        ).pack(pady=15)
 
        # Botón Iniciar: lanza servidor_track.py y ejecuta track.urp en PolyScope
        self.btn_iniciar_cinta = Button(
            cinta_tab,
            text="▶ Iniciar Cinta",
            bg="lightgreen",
            font=("Arial", 11, "bold"),
            command=self.iniciar_cinta
        )
        self.btn_iniciar_cinta.pack(pady=10)
 
        self.btn_apagar_cinta = Button(
            cinta_tab,
            text="■ Apagar Cinta",
            bg="lightcoral",
            font=("Arial", 11, "bold"),
            command=self.apagar_cinta
        )
        self.btn_apagar_cinta.pack(pady=5)
 
        # Casilla para introducir la posición objetivo (en mm)
        frame_pos_cinta = Frame(cinta_tab, bg="lightgrey")
        frame_pos_cinta.pack(pady=15)
 
        Label(
            frame_pos_cinta,
            text="Posición objetivo (mm):",
            bg="lightgrey",
            font=("Arial", 11, "bold")
        ).pack(side=LEFT, padx=5)
 
        self.entry_pos_cinta = Entry(frame_pos_cinta, font=("Arial", 11), width=12)
        self.entry_pos_cinta.insert(0, "552.5")  # Valor inicial en mm
        self.entry_pos_cinta.pack(side=LEFT, padx=5)
 
        btn_enviar_pos = Button(
            frame_pos_cinta,
            text="Enviar Posición",
            bg="lightblue",
            font=("Arial", 10, "bold"),
            command=self.enviar_posicion_cinta
        )
        btn_enviar_pos.pack(side=LEFT, padx=10)
 
        self.lbl_estado_cinta = Label(
            cinta_tab,
            text="Estado: Detenida",
            bg="lightgrey",
            font=("Arial", 10)
        )
        self.lbl_estado_cinta.pack(pady=10)
 
        notebook.add(cinta_tab, text="Cinta")
 
        # establece el foco y control loop
        self.raiz.mainloop()
 
    ###################################### PINZA NEUMÁTICA #####################################
    # --- FUNCIONES DE ACCIÓN DIGITAL (DO0) ---
    def enviar_grasp(self):
        cmd = "ros2 service call /io_and_status_controller/set_io ur_msgs/srv/SetIO '{fun: 1, pin: 0, state: 1.0}'"
        mruLab.ejecutar_ros2_topic_cli(cmd)
        print("Pinza accionada: GRASP")
 
    def enviar_release(self):
        cmd = "ros2 service call /io_and_status_controller/set_io ur_msgs/srv/SetIO '{fun: 1, pin: 0, state: 0.0}'"
        mruLab.ejecutar_ros2_topic_cli(cmd)
        print("Pinza soltada: RELEASE")
 
    # La función ahora recibe el evento del ratón
    def aplicar_strength(self, event):
        try:
            # Obtenemos el valor actual directamente del slider
            fuerza = float(self.slider_strength.get())
            
            # 1. Interpolación matemática para tu hardware: y = x + 4
            corriente_ma = fuerza + 4.0
            
            # 2. Llamada a la función que convierte a Ratio y envía por ROS 2
            self._enviar_analogo(pin_analogo=1, corriente_ma=corriente_ma)
            
        except ValueError:
            print("Error procesando el valor del slider.") 
 
    def aplicar_strength_cero(self):
        # Valor de reposo (4.0 mA) enviado a AO0
        self._enviar_analogo(pin_analogo=1, corriente_ma=4.0)
        # Sincronizamos el slider visualmente al mínimo permitido aunque enviemos 0
        self.slider_strength.set(2.0)
        print("Fuerza establecida en 0 (Reposo)")
 
    ''' Sin Slider
    # --- FUNCIONES DE SEÑAL ANALÓGICA ---
    def aplicar_strength(self):
        try:
            # Leemos el valor del Spinbox
            fuerza = float(self.spinbox_strength.get())
            
            # Verificación de seguridad básica
            if not (2.0 <= fuerza <= 14.0):
                print(f"Error: El valor {fuerza} está fuera del rango permitido [2.0 - 14.0]")
                return
 
            # Interpolación: y = x + 4 (resultado en mA)
            corriente_ma = fuerza + 4.0
            self._enviar_analogo(pin_analogo=1, corriente_ma=corriente_ma)
        except ValueError:
            print("Error: Por favor, introduce un número válido para el Strength.")
 
    def aplicar_strength_cero(self):
        # Valor de reposo (4.0 mA) enviado a AO0
        self._enviar_analogo(pin_analogo=1, corriente_ma=4.0)
        print("Fuerza establecida en 0 (Reposo)")
    '''
    def aplicar_opening(self):
        try:
            # Leemos el valor del Spinbox
            apertura = float(self.spinbox_opening.get())
 
            # Verificación de seguridad básica
            if not (0.0 <= apertura <= 480.0):
                print(f"Error: El valor {apertura} está fuera del rango permitido [0 - 480]")
                return
 
            # Interpolación: y = (x / 30) + 4 (resultado en mA)
            corriente_ma = (apertura / 30.0) + 4.0
            self._enviar_analogo(pin_analogo=0, corriente_ma=corriente_ma)
        except ValueError:
            print("Error: Por favor, introduce un número válido para el Opening Amount.")
 
    def _enviar_analogo(self, pin_analogo, corriente_ma):
        # 1. Aseguramos que la corriente no exceda el rango seguro [4.0, 20.0] mA
        corriente_ma = max(4.0, min(20.0, float(corriente_ma)))
        
        # 2. Convertimos a proporción (0.0 = 4mA, 1.0 = 20mA)
        # El rango útil es de 16 mA (20 - 4)
        ratio = (corriente_ma - 4.0) / 16.0
        
        # 3. Formateamos el comando para el servicio set_io
        cmd = f"ros2 service call /io_and_status_controller/set_io ur_msgs/srv/SetIO '{{fun: 3, pin: {pin_analogo}, state: {ratio:.4f}}}'"
        
        # 4. Ejecutamos el comando
        mruLab.ejecutar_ros2_topic_cli(cmd)
        
        print(f"Señal enviada: {corriente_ma:.2f} mA -> Ratio UR: {ratio:.4f} en Pin AO{pin_analogo}")
 
    def inicializar_pines_hardware(self):
        # Fuerza a AO0 y AO1 a usar el dominio 1 (Corriente)
        cmd_ao0 = "ros2 topic pub /urscript_interface/script_command std_msgs/msg/String '{data: \"set_analog_outputdomain(0, 1)\"}' --once"
        cmd_ao1 = "ros2 topic pub /urscript_interface/script_command std_msgs/msg/String '{data: \"set_analog_outputdomain(1, 1)\"}' --once"
        
        mruLab.ejecutar_ros2_topic_cli(cmd_ao0)
        mruLab.ejecutar_ros2_topic_cli(cmd_ao1)
        print("Hardware inicializado: Pines analógicos configurados en dominio de Corriente (4-20mA)")
        
    ##################################### Intercambiador Herramientas #######################
    
    '''
    #FUNCION PARA ESPERAR A QUE EL ROBOT LLEGUE A LA POSE OBJETIVO
    def esperar_llegada(self, objetivo, tol=0.5, timeout=10.0):
        """
        objetivo: lista de floats con la pose enviada en el movej
        Devuelve True si el robot llega a 'objetivo', False si salta el timeout.
        """
        objetivo = [float(x) for x in objetivo.split(',')]
 
        t0 = time.time()
 
        while time.time() - t0 < timeout:
            self.raiz.update()   # necesario para que se actualice joint_last_list
 
            q = variables.ur5e_joint_last_list
            print(q)
            print(objetivo)
            if q is not None and len(q) == len(objetivo):
                print("Hola1")
                if all(abs(a - b) < tol for a, b in zip(q, objetivo)):
                    print("Hola2")
                    return True
 
            time.sleep(0.1)
 
        return False
    '''
 
    def cargar_programa(self, nombre_programa):
        # Cargar programa
        cmd_load = f"ros2 service call /dashboard_client/load_program ur_dashboard_msgs/srv/Load '{{filename: \"{nombre_programa}\"}}'"
        mruLab.ejecutar_ros2_topic_cli(cmd_load)
        print(f"Programa {nombre_programa} cargado.")
 
        # Esperar 2 segundos y enviar Play
        self.raiz.after(2000, self.ejecutar_play)
 
    def ejecutar_play(self):
        # Iniciar programa
        cmd_play = "ros2 service call /dashboard_client/play std_srvs/srv/Trigger \"{}\""
        mruLab.ejecutar_ros2_topic_cli(cmd_play)
        print("Play enviado al robot.")
 
    '''
    #FUNCION ANTIGUA DE COGER HERRAMIENTA 1 CON TRAYECTORIA A POSE SEGURA
    # Secuencias de acciones del intercambiador
    def accion_get_t1(self):
        pose_1 = variables.ur5e_pose_safe
        lanzar = mruLab.lanzar_movej(
            f"ros2 topic pub --once /urscript_interface/script_command "
            f"std_msgs/msg/String "
            f"\"{{data: 'movej([{pose_1}], a=1.0, v=1.05)'}}\""
        )
        
        if self.esperar_llegada(pose_1):
            self.cargar_programa("coger_herramienta_1.urp")
        else:
            print("TIMEOUT: el robot no llegó")
        
    '''    
 
    # --- Botones principales ---
    def accion_change_to_2fg7(self):
        self.cargar_programa("change_to_2fg7.urp")
 
    def accion_change_to_soft(self):
        self.detener_onrobot_2fg7()
        self.cargar_programa("change_to_soft.urp")
 
    # --- Botones secundarios ---
    def accion_get_2fg7(self):
        self.cargar_programa("get_2fg7.urp")
 
    def accion_put_2fg7(self):
        self.detener_onrobot_2fg7()
        self.cargar_programa("put_2fg7.urp")
 
    def accion_get_soft(self):
        self.cargar_programa("get_soft.urp")
 
    def accion_put_soft(self):
        self.cargar_programa("put_soft.urp")
    
    
 
    ###################################### FRESADORA ########################################
    def lanzar_agente(self):
        # 1. LA MANO VIRTUAL: Simulamos que sacamos y metemos el cable USB
        try:
            print("Reiniciando la placa de la fresadora por software...")
            # Nos conectamos un milisegundo al USB
            puerto_usb = serial.Serial('/dev/fresadora', 115200)
            
            # setDTR(False) le quita la señal de control (equivale a sacar el cable)
            puerto_usb.setDTR(False) 
            time.sleep(0.5) # Esperamos medio segundo
            
            # setDTR(True) le devuelve la señal (equivale a meter el cable)
            puerto_usb.setDTR(True) 
            puerto_usb.close() # Soltamos el puerto para que el Agente pueda usarlo
            
            print("¡Cable reconectado virtualmente! Esperando a que la placa despierte...")
            time.sleep(2) # Le damos 2 segundos a la placa para hacer su setup()
            
        except Exception as e:
            print(f"No se pudo simular la desconexión del USB: {e}")
 
        # 2. LANZAR EL AGENTE (Tu código de siempre)
        # 2. LANZAR EL AGENTE (Fondo real, sin usar gnome-terminal)
        comando = "source /opt/ros/jazzy/setup.bash && source ~/microros_ws/install/setup.bash && ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/fresadora"
        
        # executable='/bin/bash' asegura que el comando 'source' funcione correctamente
        subprocess.Popen(comando, shell=True, executable='/bin/bash')
        print("Agente micro-ROS lanzado y corriendo de fondo.")
        print("Agente micro-ROS lanzado.")
        print("Agente ejecutándose de fondo (invisible).")
            
    
    def mover_slider(self, valor_recibido):
        """Se ejecuta automáticamente cada vez que arrastras el slider"""
        # Tkinter a veces envía el valor del slider como un texto (string), 
        # así que lo forzamos a ser un número entero para ROS 2.
        valor_pwm = int(float(valor_recibido))
        
        msg = Int32()
        msg.data = valor_pwm
        
        # Publicamos el mensaje por el tópico de la fresadora
        self.publisher_pwm.publish(msg)
 
    def detener_fresadora(self):
        """Se ejecuta al pulsar el botón rojo de Detener Todo"""
        
        # 1. SEGURIDAD FÍSICA: Apagar la fresadora antes de cortar la comunicación
        try:
            msg = Int32()
            msg.data = 0
            self.publisher_pwm.publish(msg)
            # Actualizamos el slider visualmente para que vuelva a cero
            self.slider_fresadora.set(0) 
            print("Señal enviada: Fresadora apagada (PWM a 0).")
        except Exception as e:
            print(f"Error al enviar señal de apagado: {e}")
 
        # 2. LIMPIEZA DEL SISTEMA: Matar el proceso del agente en Linux
        # El comando 'pkill -f' busca cualquier programa corriendo que contenga ese nombre y lo fulmina.
        try:
            import os
            os.system("pkill -f micro_ros_agent")
            print("Proceso del agente micro-ROS fulminado con éxito.")
        except Exception as e:
            print(f"Error al intentar matar el agente: {e}")
    
    ################################### FUNCIONES PRUEBAS ###################################
    def provocar_crash_fatal(self):
        print("\n[!!!] ERROR FATAL SIMULADO. El programa va a explotar AHORA.")
        # sys.exit() aborta Python inmediatamente. Es el equivalente a un crash total.
        sys.exit(1)
 
    def lanzar_publicador(self): #Función para simular el topic /joint_states
        cli_args = [ 
        "ur_topic_publisher", "lanza_publicador.launch.py"
        ]
        mruLab.lanzar_roslaunch_api(cli_args,bloquear=False)
 
        
    def salir(self):
        #Mata todos los launch que estén activos
        mb.showinfo("SALIR", "Esta accion elimina todos los procesos ROS")
 
        # Mata roslaunch y todos sus procesos hijos (nodos) 
        try:
            # Buscamos los PIDs de los procesos que contienen 'ros2 launch'
            p = subprocess.Popen(['pgrep', '-f', 'ros2 launch'], stdout=subprocess.PIPE)
            out, err = p.communicate()
 
            for line in out.splitlines():
                pid = int(line)
                # Enviamos SIGINT (Ctrl+C) para que ROS 2 cierre los nodos limpiamente
                os.kill(pid, signal.SIGINT)
                print(f"Cerrando proceso ROS 2 con PID: {pid}")
                
        except Exception as e:
            print("Error al intentar cerrar ROS 2:", e)
        
        #Cierra la ventana
        try:
            self.raiz.quit()
            self.raiz.destroy()
        except Exception as e:
            print("error al cerrar la ventana:", e)
 
#################################################UR3e###################################### 
  
    def calibrarRobotUr3e(self):
        robot_ip = variables.ur3e_ip
        # 1. Encuentra automáticamente el directorio 'share' del paquete compilado
        paquete_share = get_package_share_directory('ur_calibration')
    
        # 2. Une esa ruta con la subcarpeta y el archivo exacto
        yaml_path = os.path.join(paquete_share, 'archivos_calibracion', 'ur3e_calibration.yaml')
        # 2. Verificar si el archivo ya existe
        if os.path.isfile(yaml_path):
            print(f"Archivo de calibración encontrado en: {yaml_path}")
            return True
 
        print(f"Archivo NO encontrado. Iniciando extracción desde el robot ({robot_ip})...")
        
        # Asegurar que la carpeta existe
        os.makedirs(os.path.dirname(yaml_path), exist_ok=True)
 
        # 3.Construyo el comando para llamar al launch file que genera la calibración
        cli_args = [ 
            "ur_calibration", "calibration_correction.launch.py",
            f"robot_ip:={robot_ip}",
            f"target_filename:={yaml_path}"
        ]
 
        try:
            # Lanzamos de forma bloqueante porque necesitamos el archivo antes de seguir
            # Si prefieres no bloquear, usa Popen
            self.ur3e_calibration_ls = mruLab.lanzar_roslaunch_api(cli_args) #(Bloqueante = True)(Sin tiempo real)
            print(f"Calibración completada: {yaml_path}")
            return True
        except Exception as e:#Captura cualquier error de la API
            print(f"Error al calibrar: {e}")
            return False
 
    #Para ello se usa la función de MruLab que lanza launch con API
    def lanzarRobotUr3e_api(self):
        robot_ip = variables.ur3e_ip
        # 1. Encuentra automáticamente el directorio 'share' del paquete compilado
        paquete_share = get_package_share_directory('ur_calibration')
    
        # 2. Une esa ruta con la subcarpeta y el archivo exacto
        yaml_path = os.path.join(paquete_share, 'archivos_calibracion', 'ur3e_calibration.yaml')
        cli_args = [ 
        "ur_robot_driver", "ur3e.launch.py",
        f"ur_type:=ur3e",
        f"robot_ip:={robot_ip}",
        f"launch_rviz:=false",
        f"kinematics_params_file:={yaml_path}"
        ]
        variables.ur3e_ls = mruLab.lanzar_roslaunch_api(cli_args,bloquear=False)
        if variables.ur3e_ls is None:
            raise RuntimeError("ejecutar_ros2launch_api no devolvión un Launch Service")
 
        # Si llegamos aquí, ROS2Launch está lanzado
        print("ROS2 Launch lanzado correctamente")
 
        # Actualizar GUI inmediatamente
        self.botonLanzarUr3e.config(text="◼︎ Ur3e", command=self.pararRobotUr3e)
        self.label_ur3e_ip.config(text=variables.ur3e_ip, width=40, fg="green")
        self.botonHomeUr3e.config(text="Home el UR3e", state="normal")
        self.botonHomeUr3e.update()
        self.botonPose1Ur3e.config(text="Pose 1 UR3e", state="normal")
        self.botonPose1Ur3e.update()
        self.botonCargarExtCtrlUr3e.config(state="normal")
        self.botonPlayUr3e.config(state="normal")
        self.botonRegistrarposor.config(text="Guardar info end-effector", state="normal")
        self.botonRegistrarposor.update()
        self.label_ur3e_info.config(text="roslaunch arrancado correctamente", width=120, fg="black")
        variables.robot_ur3e_on = True
        self.checkbutton_ur3e.select()
        self.checkbutton_ur3e.config(state="normal")
 
        #Damos tiempo en segundos para que el controller_manager cargue los sensores
        self.raiz.after(15000, self.iniciar_lecturas_sensor_posicion_ur3e) 
        self.raiz.after(14000, self.iniciar_lecturas_sensor_fuerza_ur3e) 
        
        
            
 
    def guardarinfotf(self):
        # En ROS 2 usamos: ros2 run <paquete> <ejecutable>
        # Cambiamos el comando a una lista para mayor seguridad
        cmd = ["ros2", "run", "end_effector_pos_or_new", "read_tf"]
        
        self.tf_ur3e_info = mruLab.ejecutar_ros2_run(cmd)
 
        if self.tf_ur3e_info is None:
            raise RuntimeError("mruLab no devolvió ningún proceso")
 
        # Verificación del estado del proceso
        if self.tf_ur3e_info.poll() is not None:
            exit_code = self.tf_ur3e_info.poll()
            raise RuntimeError(f"El nodo read_tf terminó prematuramente (exit code {exit_code})")
 
        print(f"Nodo de ROS 2 arrancado correctamente (PID={self.tf_ur3e_info.pid})")
        
        self.botonRegistrarposor.config(text="◼︎ Detener publicación",
                                        command=self.pararguardarinfotf)
        self.botonRegistrarposor.update()
 
    def pararguardarinfotf(self):
        mruLab.parar_ros2_run(self.tf_ur3e_info)
        self.tf_ur3e_info = None
        print("rosrun parado")
        self.botonRegistrarposor.config(text="Guardar info end-effector", command=self.guardarinfotf)
        self.botonRegistrarposor.update()
 
    def iniciar_lecturas_sensor_fuerza_ur3e(self):
        # Lanzar Fuerzas (Wrench)
        comando_force = "ros2 topic echo --field wrench /force_torque_sensor_broadcaster/wrench"
        (self.ur3e_wrench_proc, self.ur3e_wrench_queue, self.ur3e_wrench_stop) = mruLab.lanzar_ros2_topic_stream(comando_force)
        self.actualizar_wrench_UR3E()
 
    
    def iniciar_lecturas_sensor_posicion_ur3e(self):
        # Lanzar Posiciones
        comando_pos = "ros2 topic echo --field position /joint_states"
        (self.ur3e_joint_proc, self.ur3e_joint_queue, self.ur3e_joint_stop) = mruLab.lanzar_ros2_topic_stream(comando_pos)
        self.actualizar_jointstates_UR3E()
 
    def pararRobotUr3e(self):
        """
        Detiene por completo el robot UR3e y actualiza la interfaz
        """
        print("Deteniendo UR3e...")
        
        # 1. Llamamos a tu función asesina pasándole el objeto Process guardado
        exito = mruLab.parar_ros2launch_api(variables.ur3e_ls)
        
        if exito:
            variables.ur3e_ls = None
            self.label_ur3e_ip.config(text=variables.ur3e_ip, width=40, fg="black")
            self.botonLanzarUr3e.config(text="▶  UR3e", command=self.lanzarRobotUr3e_api)
            self.botonLanzarUr3e.update()
            self.botonHomeUr3e.config(state="disabled")
            self.botonHomeUr3e.update()
            self.botonPose1Ur3e.config(state="disabled")
            self.botonPose1Ur3e.update()
            self.botonCargarExtCtrlUr3e.config(state="disabled")
            self.botonPlayUr3e.config(state="disabled")
            self.label_ur3e_info.config(text="roslaunch detenido", width=120, fg="black")
            self.label_ur3e_jointstate_info.config(text="topic /joint_states", width=120, fg="black")
            self.label_ur3e_jointstate_info.update()
            self.label_ur3e_wrench_info.config(text="topic /wrench", width=120, fg="black")
            self.label_ur3e_wrench_info.update()
            self.checkbutton_ur3e.deselect() #desacivar
            self.checkbutton_ur3e.config(state="normal")
            
            #Comprueba si existe el atributo ur3e_joint_stop
            if hasattr(self, 'ur3e_joint_stop'):
                self.ur3e_joint_stop.set() # Activamos la bandera que creamos al lanzar el trabajador que lee el topic para que lo detenga saliendo del bucle
 
            if hasattr(self, 'ur3e_joint_proc'):
                mruLab.matar_proceso_terminal(self.ur3e_joint_proc)#Cierra el proceso de lectura del topic
                del self.ur3e_joint_stop
                del self.ur3e_joint_proc
                del self.ur3e_joint_queue
 
            #Comprueba si existe el atributo ur3e_wrench_stop
            if hasattr(self, 'ur3e_wrench_stop'):
                self.ur3e_wrench_stop.set() # Activamos la bandera que creamos al lanzar el trabajador que lee el topic para que lo detenga saliendo del bucle
            
            if hasattr(self, 'ur3e_wrench_proc'):
                mruLab.matar_proceso_terminal(self.ur3e_wrench_proc)#Cierra el proceso de lectura del topic
                del self.ur3e_wrench_stop
                del self.ur3e_wrench_proc
                del self.ur3e_wrench_queue
 
            # Parar refresco de Posiciones
            if hasattr(self, "ur3e_after_id"):
                self.raiz.after_cancel(self.ur3e_after_id)
                del self.ur3e_after_id
                
            # Parar refresco de Fuerzas (Wrench)
            if hasattr(self, "ur3e_wrench_after_id"):
                self.raiz.after_cancel(self.ur3e_wrench_after_id)
                del self.ur3e_wrench_after_id
                variables.robot_ur3e_on = False
                self.checkbutton_ur3e.deselect()
        
        
    # ---------------- External Control (Dashboard Server) ----------------
    def cargarExternalControlUr3e(self):
        """Carga external_control.urp en PolyScope (no lo arranca)."""
        cmd = ("ros2 service call /dashboard_client/load_program ur_dashboard_msgs/srv/Load "
               "'{filename: \"external_control.urp\"}'")
        self._llamar_dashboard_ur3e(cmd, "Cargar external_control.urp")
 
    def playProgramaUr3e(self):
        """Da a Play al programa cargado en PolyScope."""
        cmd = "ros2 service call /dashboard_client/play std_srvs/srv/Trigger \"{}\""
        self._llamar_dashboard_ur3e(cmd, "Play")
 
    def _llamar_dashboard_ur3e(self, cmd, descripcion, timeout=10.0):
        """Lanza la llamada al servicio sin bloquear la GUI y muestra la respuesta del robot."""
        proc = mruLab.ejecutar_ros2_topic_cli(cmd)
        self.label_ur3e_info.config(text=f"{descripcion}: enviando...", fg="black")
        print(f"[Dashboard] {descripcion}: enviando...")
        self.raiz.after(200, lambda: self._comprobar_dashboard_ur3e(proc, descripcion, time.time(), timeout))
 
    def _comprobar_dashboard_ur3e(self, proc, descripcion, t0, timeout):
        if proc.poll() is None:
            if time.time() - t0 > timeout:
                proc.kill()
                msg = f"{descripcion}: sin respuesta (¿driver lanzado y robot en modo Remote Control?)"
                self.label_ur3e_info.config(text=msg, fg="red")
                print(f"[Dashboard] {msg}")
                return
            self.raiz.after(200, lambda: self._comprobar_dashboard_ur3e(proc, descripcion, t0, timeout))
            return
        salida = proc.stdout.read() if proc.stdout else ""
        ok = "success=True" in salida
        m = re.search(r"answer='([^']*)'", salida)
        respuesta = m.group(1) if m else (salida.strip().splitlines()[-1] if salida.strip() else "sin salida")
        if not m and "message='" in salida:
            m2 = re.search(r"message='([^']*)'", salida)
            respuesta = m2.group(1) if m2 else respuesta
        msg = f"{descripcion}: {'OK' if ok else 'ERROR'} - {respuesta}"
        self.label_ur3e_info.config(text=msg, fg="green" if ok else "red")
        print(f"[Dashboard] {msg}")
 
    def homeRobotUr3e(self):
        pose_home = variables.ur3e_pose_home
        
        lanzar = mruLab.lanzar_movej(
            f"ros2 topic pub --once /urscript_interface/script_command "
            f"std_msgs/msg/String "
            f"\"{{data: 'movej([{pose_home}], a=1.4, v=1.05)'}}\""
        )
 
        print("MoveJ lanzado a posición vertical:", lanzar)
 
    def pose1RobotUr3e(self):
        pose_1 = variables.ur3e_pose_1
        print("HOLA")
        lanzar = mruLab.lanzar_movej(
            f"ros2 topic pub --once /urscript_interface/script_command "
            f"std_msgs/msg/String "
            f"\"{{data: 'movej([{pose_1}], a=1.4, v=1.05)'}}\""
        )
        print("HOLA")
        print("MoveJ lanzado:", lanzar)
    
    def actualizar_jointstates_UR3E(self):
        """
        Esta función se ejecuta con cierta frecuencia marcada en la última línea. Cada vez que se ejecuta accede a la cola en la que la función mruLab.lector_ros2_topic 
        está almacenado los valores de posición leídos del terminal y procesados. Muestra cada valor que hay en la cola y los va eliminando conforme los muestra. Cuando
        los ha mostrado y la cola queda vacía termina la función hasta que se vuelva a ejecutar después del tiempo especificado en la frecuencia.
        """
        # 1. Comprobamos que el buzón (Queue) ya exista
        if not hasattr(self, "ur3e_joint_queue"):
            return
 
        # 2. Vaciamos el buzón entero y nos quedamos SOLO con la línea que tenga los datos
        output_raw = ""
        while not self.ur3e_joint_queue.empty():
            mensaje_temporal = self.ur3e_joint_queue.get()
            #print(mensaje_temporal)
            
            # ¡EL FILTRO ESTRELLA! Ignoramos los "---" y solo guardamos las líneas con corchetes
            if "[" in mensaje_temporal:
                output_raw = mensaje_temporal
 
        # Si en esta ronda de 100ms no había datos útiles, nos vamos a dormir hasta la siguiente
        if not output_raw:
            self.ur3e_after_id = self.raiz.after(500, self.actualizar_jointstates_UR3E)
            return
 
        #Procesamiento con regex
 
        datos_a_mostrar = "Sin datos"
 
        match = re.search(r'\[(.*?)\]', output_raw)
        if match:
            # Extraemos el contenido dentro de los corchetes
            contenido_numerico = match.group(1)
            
            # Formateo (para que se vea bonito en la GUI)
            try:
                # Convertimos a floats y redondeamos a 3 decimales
                vals = [float(x) for x in contenido_numerico.split(',')]
                datos_a_mostrar = ", ".join([f"{v:.3f}" for v in vals])
            except ValueError:
                # Si falla la conversión, mostramos el texto bruto encontrado
                datos_a_mostrar = contenido_numerico
        else:
            # Si a pesar del filtro llega algo raro, lo imprimimos para depurar
            print(f"DEBUG GUI: El Regex falló en: {output_raw}")
 
        #Actualización de los datos de la interfaz
        if datos_a_mostrar != "Sin datos":
            # Le añadimos unos corchetes extra por fuera para que quede más visual
            texto_final = f"[{datos_a_mostrar}]"
            self.label_ur3e_jointstate_info.config(text=texto_final, width=120, fg="black")
            self.label_ur3e_jointstate_info.update()
 
        # 5. Programar la siguiente lectura (bucle infinito rápido y suave)
        self.ur3e_after_id = self.raiz.after(500, self.actualizar_jointstates_UR3E)
 
    def actualizar_wrench_UR3E(self): #Aquí no esta el fallo
        """
        Lee el tópico de Wrench, acumula las líneas de forma segura, 
        se queda con el último mensaje completo y actualiza la GUI.
        """
        # 1. Comprobar si existe el buzón
        if not hasattr(self, "ur3e_wrench_queue"):
            return
 
        # 2. Inicializar el "búfer persistente" si no existe (soluciona la amnesia)
        if not hasattr(self, "ur3e_wrench_buffer"):
            self.ur3e_wrench_buffer = []
 
        # 3. Vaciar todo lo que haya en el buzón dentro de nuestro búfer
        linea_cruda = ""
        while not self.ur3e_wrench_queue.empty():
            linea_cruda = self.ur3e_wrench_queue.get()
            #print(linea_cruda)
            # --- CHIVATO AÑADIDO AQUÍ ---
            #print(f"[DEBUG WRENCH OUT] He sacado esto del buzón: {repr(linea_cruda)}")
            # ---
            self.ur3e_wrench_buffer.append(linea_cruda)
        # Si en esta ronda de 100ms no había datos útiles, nos vamos a dormir hasta la siguiente
        if not linea_cruda:
            self.ur3e_wrench_after_id = self.raiz.after(100, self.actualizar_wrench_UR3E)
            return
            
        # 4. Unir todo el texto y buscar los separadores de ROS ("---")
        texto_completo = "\n".join(self.ur3e_wrench_buffer)
        bloques = texto_completo.split("---")
 
        # Si hay más de 1 bloque, significa que tenemos al menos un mensaje COMPLETO
        if len(bloques) > 1:
            # El último mensaje completo es el que está justo antes del último "---"
            ultimo_mensaje_completo = bloques[-2].strip().split("\n")
            
            # Lo que haya después del último "---" (quizás medio mensaje nuevo) 
            # se guarda de forma segura en el búfer para los siguientes 100ms
            resto = bloques[-1].strip("\n")
            self.ur3e_wrench_buffer = resto.split("\n") if resto else []
 
            # =========================================================
            # 5. PARSEO DEL ÚLTIMO MENSAJE (Tu lógica adaptada y mejorada)
            # =========================================================
            force_vals, torque_vals = [], []
            current = None
            
            for l in ultimo_mensaje_completo:
                l = l.strip()
                if l.startswith("force:"):
                    current = force_vals
                elif l.startswith("torque:"):
                    current = torque_vals
                elif (l.startswith("x:") or l.startswith("y:") or l.startswith("z:")) and current is not None:
                    # Extraer solo el número
                    val = l.split(":", 1)[1].strip()
                    try:
                        # Redondeamos a 3 decimales para evitar temblores visuales
                        val_float = float(val)
                        current.append(f"{val_float:.3f}")
                    except ValueError:
                        current.append(val)
 
            # =========================================================
            # 6. ACTUALIZACIÓN DE LA GUI
            # =========================================================
            if force_vals and torque_vals:
                variables.ur3e_wrench_last_value = f"Force:  [{', '.join(force_vals)}]\nTorque: [{', '.join(torque_vals)}]"
                
                self.label_ur3e_wrench_info.config(
                    text=variables.ur3e_wrench_last_value,
                    width=120,
                    fg="black"
                )
                self.label_ur3e_wrench_info.update()
 
        # 7. Reprogramar súper rápido (cada 100ms) para una lectura fluida en tiempo real
        self.ur3e_wrench_after_id = self.raiz.after(100, self.actualizar_wrench_UR3E)
 
    def lectura_datos_ur3e(self):
        variables.robot_ur3e_on = True #Luego lo quito
        if variables.robot_ur3e_on:
            try:
                # 1. Ejecutamos el comando
                comando = "ros2 topic echo --once --field position /joint_states"
                proc = mruLab.ejecutar_ros2_topic_cli(comando)
                if proc is None:
                    print("ERROR FATAL: mruLab devolvió None. El comando falló al iniciarse.")
                    # Aquí no puedes hacer nada más, retorna para evitar el crash
                    self.raiz.after(500, self.lectura_datos_ur3e)
                    return
                
                # 2. Leemos TODO el bloque de salida (read en vez de readline)
                if proc and hasattr(proc, 'stdout'):
                    # read() captura todo el bloque, incluyendo los avisos de "lost message"
                    output_raw = proc.stdout.read().strip()
                else:
                    output_raw = ""
 
                datos_a_mostrar = "Sin datos"
 
                # 3. Usamos Regex para buscar solo lo que hay entre corchetes [ ... ]
                # Esto ignora "A message was lost" y "array('d', ...)"
                if output_raw:
                    match = re.search(r'\[(.*?)\]', output_raw)
                    if match:
                        # Extraemos el contenido dentro de los corchetes
                        contenido_numerico = match.group(1)
                        
                        # 4. Formateo opcional (para que se vea bonito en la GUI)
                        try:
                            # Convertimos a floats y redondeamos a 3 decimales
                            vals = [float(x) for x in contenido_numerico.split(',')]
                            datos_a_mostrar = ", ".join([f"{v:.3f}" for v in vals])
                        except ValueError:
                            # Si falla la conversión, mostramos el texto bruto encontrado
                            datos_a_mostrar = contenido_numerico
                    else:
                        # Si no hay corchetes, quizas es un mensaje de error puro
                        print(f"DEBUG: No se encontraron datos válidos en: {output_raw}")
 
                # Actualizar la etiqueta de la interfaz
                self.label_ur3e_jointstate_info.config(text=datos_a_mostrar, width=120, fg="black")
                self.label_ur3e_jointstate_info.update()
 
            except Exception as e:
                print(f"Error procesando joints: {e}")
        # Programar la siguiente ejecución
        self.raiz.after(500, self.lectura_datos_ur3e)
 
#################################################UR5e###################################### 
    def calibrarRobotUr5e(self):
        robot_ip = variables.ur5e_ip
        # 1. Encuentra automáticamente el directorio 'share' del paquete compilado
        paquete_share = get_package_share_directory('ur_calibration')
    
        # 2. Une esa ruta con la subcarpeta y el archivo exacto
        yaml_path = os.path.join(paquete_share, 'archivos_calibracion', 'ur5e_calibration.yaml')
        
        # 2. Verificar si el archivo ya existe
        if os.path.isfile(yaml_path):
            print(f"Archivo de calibración encontrado en: {yaml_path}")
            return True
 
        print(f"Archivo NO encontrado. Iniciando extracción desde el robot ({robot_ip})...")
        
        # Asegurar que la carpeta existe
        os.makedirs(os.path.dirname(yaml_path), exist_ok=True)
 
        # 3.Construyo el comando para llamar al launch file que genera la calibración
        cli_args = [ 
            "ur_calibration", "calibration_correction.launch.py",
            f"robot_ip:={robot_ip}",
            f"target_filename:={yaml_path}"
        ]
 
        try:
            # Lanzamos de forma bloqueante porque necesitamos el archivo antes de seguir
            # Si prefieres no bloquear, usa Popen
            self.ur5e_calibration_ls = mruLab.lanzar_roslaunch_api(cli_args) #(Bloqueante = True)(Sin tiempo real)
            print(f"Calibración completada: {yaml_path}")
            return True
        except Exception as e:#Captura cualquier error de la API
            print(f"Error al calibrar: {e}")
            return False
 
    #Para ello se usa la función de MruLab que lanza launch con API
    def lanzarRobotUr5e_api(self):
        robot_ip = variables.ur5e_ip
        # 1. Encuentra automáticamente el directorio 'share' del paquete compilado
        paquete_share = get_package_share_directory('ur_calibration')
    
        # 2. Une esa ruta con la subcarpeta y el archivo exacto
        yaml_path = os.path.join(paquete_share, 'archivos_calibracion', 'ur5e_calibration.yaml')
        cli_args = [ 
        "ur_robot_driver", "ur5e.launch.py",
        f"ur_type:=ur5e",
        f"robot_ip:={robot_ip}",
        f"launch_rviz:=false",
        f"kinematics_params_file:={yaml_path}"
        ]
        variables.ur5e_ls = mruLab.lanzar_roslaunch_api(cli_args,bloquear=False)
        if variables.ur5e_ls is None:
            raise RuntimeError("ejecutar_ros2launch_api no devolvión un Launch Service")
 
        # Si llegamos aquí, ROS2Launch está lanzado
        print("ROS2 Launch lanzado correctamente")
 
        # Actualizar GUI inmediatamente
        self.botonLanzarUr5e.config(text="◼︎ Ur5e", command=self.pararRobotUr5e)
        self.label_ur5e_ip.config(text=variables.ur5e_ip, width=40, fg="green")
        self.botonHomeUr5e.config(text="Home el UR5e", state="normal")
        self.botonHomeUr5e.update()
        self.botonPose1Ur5e.config(text="Pose 1 UR5e", state="normal")
        self.botonPose1Ur5e.update()
        self.label_ur5e_info.config(text="roslaunch arrancado correctamente", width=120, fg="black")
        variables.robot_ur5e_on = True
        self.checkbutton_ur5e.select()
        self.checkbutton_ur5e.config(state="normal")
 
        #Damos tiempo en segundos para que el controller_manager cargue los sensores
        self.raiz.after(15000, self.iniciar_lecturas_sensor_posicion_ur5e) 
        self.raiz.after(14000, self.iniciar_lecturas_sensor_fuerza_ur5e) 
 
        
 
        
 
    def iniciar_lecturas_sensor_fuerza_ur5e(self):
        # Lanzar Fuerzas (Wrench)
        comando_force = "ros2 topic echo --field wrench /force_torque_sensor_broadcaster/wrench"
        (self.ur5e_wrench_proc, self.ur5e_wrench_queue, self.ur5e_wrench_stop) = mruLab.lanzar_ros2_topic_stream(comando_force)
        self.actualizar_wrench_UR5E()
        
        
 
    def iniciar_lecturas_sensor_posicion_ur5e(self):
        # Lanzar Posiciones
        comando_pos = "ros2 topic echo --field position /joint_states"
        (self.ur5e_joint_proc, self.ur5e_joint_queue, self.ur5e_joint_stop) = mruLab.lanzar_ros2_topic_stream(comando_pos)
        self.actualizar_jointstates_UR5E()
 
    def pararRobotUr5e(self):
        """
        Detiene por completo el robot UR5e y actualiza la interfaz
        """
        print("Deteniendo UR5e...")
        
        # 1. Llamamos a tu función asesina pasándole el objeto Process guardado
        exito = mruLab.parar_ros2launch_api(variables.ur5e_ls)
        
        if exito:
            variables.ur5e_ls = None
            self.label_ur5e_ip.config(text=variables.ur5e_ip, width=40, fg="black")
            self.botonLanzarUr5e.config(text="▶  UR5e", command=self.lanzarRobotUr5e_api)
            self.botonLanzarUr5e.update()
            self.botonHomeUr5e.config(state="disabled")
            self.botonHomeUr5e.update()
            self.botonPose1Ur5e.config(state="disabled")
            self.botonPose1Ur5e.update()
            self.label_ur5e_info.config(text="roslaunch detenido", width=120, fg="black")
            self.label_ur5e_jointstate_info.config(text="topic /joint_states", width=120, fg="black")
            self.label_ur5e_jointstate_info.update()
            self.label_ur5e_wrench_info.config(text="topic /wrench", width=120, fg="black")
            self.label_ur5e_wrench_info.update()
            self.checkbutton_ur5e.deselect() #desacivar
            self.checkbutton_ur5e.config(state="normal")
            
            #Comprueba si existe el atributo ur3e_joint_stop
            if hasattr(self, 'ur5e_joint_stop'):
                self.ur5e_joint_stop.set() # Activamos la bandera que creamos al lanzar el trabajador que lee el topic para que lo detenga saliendo del bucle
 
            if hasattr(self, 'ur5e_joint_proc'):
                mruLab.matar_proceso_terminal(self.ur5e_joint_proc)#Cierra el proceso de lectura del topic
                del self.ur5e_joint_stop
                del self.ur5e_joint_proc
                del self.ur5e_joint_queue
 
            #Comprueba si existe el atributo ur5e_wrench_stop
            if hasattr(self, 'ur5e_wrench_stop'):
                self.ur5e_wrench_stop.set() # Activamos la bandera que creamos al lanzar el trabajador que lee el topic para que lo detenga saliendo del bucle
            
            if hasattr(self, 'ur5e_wrench_proc'):
                mruLab.matar_proceso_terminal(self.ur5e_wrench_proc)#Cierra el proceso de lectura del topic
                del self.ur5e_wrench_stop
                del self.ur5e_wrench_proc
                del self.ur5e_wrench_queue
 
            # Parar refresco de Posiciones
            if hasattr(self, "ur5e_after_id"):
                self.raiz.after_cancel(self.ur5e_after_id)
                del self.ur5e_after_id
                
            # Parar refresco de Fuerzas (Wrench)
            if hasattr(self, "ur5e_wrench_after_id"):
                self.raiz.after_cancel(self.ur5e_wrench_after_id)
                del self.ur5e_wrench_after_id
                variables.robot_ur5e_on = False
                self.checkbutton_ur5e.deselect()
        
        
    def homeRobotUr5e(self):
        pose_home = variables.ur5e_pose_home
        
        lanzar = mruLab.lanzar_movej(
            f"ros2 topic pub --once /urscript_interface/script_command "
            f"std_msgs/msg/String "
            f"\"{{data: 'movej([{pose_home}], a=1.4, v=1.05)'}}\""
        )
 
        print("MoveJ lanzado a posición vertical:", lanzar)
 
    def pose1RobotUr5e(self):
        pose_1 = variables.ur5e_pose_1
        print("HOLA")
        lanzar = mruLab.lanzar_movej(
            f"ros2 topic pub --once /urscript_interface/script_command "
            f"std_msgs/msg/String "
            f"\"{{data: 'movej([{pose_1}], a=1.4, v=1.05)'}}\""
        )
        print("HOLA")
        print("MoveJ lanzado:", lanzar)
    
    def actualizar_jointstates_UR5E(self):
        """
        Esta función se ejecuta con cierta frecuencia marcada en la última línea. Cada vez que se ejecuta accede a la cola en la que la función mruLab.lector_ros2_topic 
        está almacenado los valores de posición leídos del terminal y procesados. Muestra cada valor que hay en la cola y los va eliminando conforme los muestra. Cuando
        los ha mostrado y la cola queda vacía termina la función hasta que se vuelva a ejecutar después del tiempo especificado en la frecuencia.
        """
        # 1. Comprobamos que el buzón (Queue) ya exista
        if not hasattr(self, "ur5e_joint_queue"):
            return
 
        # 2. Vaciamos el buzón entero y nos quedamos SOLO con la línea que tenga los datos
        output_raw = ""
        while not self.ur5e_joint_queue.empty():
            mensaje_temporal = self.ur5e_joint_queue.get()
            
            # ¡EL FILTRO ESTRELLA! Ignoramos los "---" y solo guardamos las líneas con corchetes
            if "[" in mensaje_temporal:
                output_raw = mensaje_temporal
 
        # Si en esta ronda de 100ms no había datos útiles, nos vamos a dormir hasta la siguiente
        if not output_raw:
            self.ur5e_after_id = self.raiz.after(500, self.actualizar_jointstates_UR5E)
            return
 
        #Procesamiento con regex
 
        datos_a_mostrar = "Sin datos"
 
        match = re.search(r'\[(.*?)\]', output_raw)
        if match:
            # Extraemos el contenido dentro de los corchetes
            contenido_numerico = match.group(1)
            
            # Formateo (para que se vea bonito en la GUI)
            try:
                # Convertimos a floats y redondeamos a 3 decimales
                vals = [float(x) for x in contenido_numerico.split(',')]
                vals_2 = [vals[2], vals[1], vals[0], vals[3], vals[4], vals[5]]
                datos_a_mostrar = ", ".join([f"{v:.3f}" for v in vals_2])
                
                # Guardamos el último valor leído
                variables.ur5e_joint_last_list = vals_2
            except ValueError:
                # Si falla la conversión, mostramos el texto bruto encontrado
                datos_a_mostrar = contenido_numerico
        else:
            # Si a pesar del filtro llega algo raro, lo imprimimos para depurar
            print(f"DEBUG GUI: El Regex falló en: {output_raw}")
 
        #Actualización de los datos de la interfaz
        if datos_a_mostrar != "Sin datos":
            # Le añadimos unos corchetes extra por fuera para que quede más visual
            texto_final = f"[{datos_a_mostrar}]"
            self.label_ur5e_jointstate_info.config(text=texto_final, width=120, fg="black")
            self.label_ur5e_jointstate_info.update()
 
        # 5. Programar la siguiente lectura (bucle infinito rápido y suave)
        self.ur5e_after_id = self.raiz.after(500, self.actualizar_jointstates_UR5E)
 
    def actualizar_wrench_UR5E(self): #Aquí no esta el fallo
        """
        Lee el tópico de Wrench, acumula las líneas de forma segura, 
        se queda con el último mensaje completo y actualiza la GUI.
        """
        # 1. Coaccion_put_2fg7mprobar si existe el buzón
        if not hasattr(self, "ur5e_wrench_queue"):
            return
 
        # 2. Inicializar el "búfer persistente" si no existe (soluciona la amnesia)
        if not hasattr(self, "ur5e_wrench_buffer"):
            self.ur5e_wrench_buffer = []
 
        # 3. Vaciar todo lo que haya en el buzón dentro de nuestro búfer
        linea_cruda = ""
        while not self.ur5e_wrench_queue.empty():
            linea_cruda = self.ur5e_wrench_queue.get()
            # --- CHIVATO AÑADIDO AQUÍ ---
            #print(f"[DEBUG WRENCH OUaccion_put_2fg7T] He sacado esto del buzón: {repr(linea_cruda)}")
            # ---
            self.ur5e_wrench_buffer.append(linea_cruda)
        # Si en esta ronda de 100ms no había datos útiles, nos vamos a dormir hasta la siguiente
        if not linea_cruda:
            self.ur5e_wrench_after_id = self.raiz.after(100, self.actualizar_wrench_UR5E)
            return
            
        # 4. Unir todo el texto y buscar los separadores de ROS ("---")
        texto_completo = "\n".join(self.ur5e_wrench_buffer)
        bloques = texto_completo.split("---")
 
        # Si hay más de 1 bloque, significa que tenemos al menos un mensaje COMPLETO
        if len(bloques) > 1:
            # El último mensaje completo es el que está justo antes del último "---"
            ultimo_mensaje_completo = bloques[-2].strip().split("\n")
            
            # Lo que haya después del último "---" (quizás medio mensaje nuevo) 
            # se guarda de forma segura en el búfer para los siguientes 100ms
            resto = bloques[-1].strip("\n")
            self.ur5e_wrench_buffer = resto.split("\n") if resto else []
 
            # =========================================================
            # 5. PARSEO DEL ÚLTIMO MENSAJE (Tu lógica adaptada y mejorada)
            # =========================================================
            force_vals, torque_vals = [], []
            current = None
            
            for l in ultimo_mensaje_completo:
                l = l.strip()
                if l.startswith("force:"):
                    current = force_vals
                elif l.startswith("torque:"):
                    current = torque_vals
                elif (l.startswith("x:") or l.startswith("y:") or l.startswith("z:")) and current is not None:
                    # Extraer solo el número
                    val = l.split(":", 1)[1].strip()
                    try:
                        # Redondeamos a 3 decimales para evitar temblores visuales
                        val_float = float(val)
                        current.append(f"{val_float:.3f}")
                    except ValueError:
                        current.append(val)
 
            # =========================================================
            # 6. ACTUALIZACIÓN DE LA GUI
            # =========================================================
            if force_vals and torque_vals:
                variables.ur5e_wrench_last_value = f"Force:  [{', '.join(force_vals)}]\nTorque: [{', '.join(torque_vals)}]"
                
                self.label_ur5e_wrench_info.config(
                    text=variables.ur5e_wrench_last_value,
                    width=120,
                    fg="black"
                )
                self.label_ur5e_wrench_info.update()
 
        # 7. Reprogramar súper rápido (cada 100ms) para una lectura fluida en tiempo real
        self.ur5e_wrench_after_id = self.raiz.after(100, self.actualizar_wrench_UR5E)
 
 
###############################################################################Dual########################################################################################
    def lanzaDualRobots_api(self):
        cli_args = [ 
            "ur_workcell", 
            "dual_robot_bringup.launch.xml",
            f"ur3e_ip:={variables.ur3e_ip}",
            f"ur5e_ip:={variables.ur5e_ip}"
        ]
        
        variables.dual_ls = mruLab.lanzar_roslaunch_api(cli_args,bloquear=False)
        if variables.dual_ls is None:
            raise RuntimeError("ejecutar_ros2launch_api no devolvión un Launch Service")
 
        # Si llegamos aquí, ROS2Launch está lanzado
        print("ROS2 Launch lanzado correctamente")
 
        # Actualizar GUI inmediatamente
        self.botonLanzardual.config(text="◼︎ UR5e and Ur3e", command=self.pararDualRobot)
        self.label_dual_ip.config(text=variables.ur5e_ip + " & " + variables.ur3e_ip, width=40, fg="green")
        self.botonDualHomeUR3e.config(text="Home el UR3e", state="normal")
        self.botonDualHomeUR3e.update()
        self.botonDualHomeUR5e.config(text="Home el UR5e", state="normal")
        self.botonDualHomeUR5e.update()
        self.botonDualPose1UR3e.config(state="normal")
        self.botonDualPose1UR3e.update()
        self.botonDualPose1UR5e.config(state="normal")
        self.botonDualPose1UR5e.update()
        self.label_dual_info.config(text="roslaunch arrancado correctamente", width=120, fg="black")
        variables.robot_ur5e_on = True
        variables.robot_ur3e_on = True
        self.checkbutton_ur3e.select()
        self.checkbutton_ur3e.config(state="normal")
        self.checkbutton_ur5e.select()
        self.checkbutton_ur5e.config(state="normal")
 
    def pararDualRobot(self):
        mruLab.parar_ros2launch_api(variables.dual_ls)
        variables.dual_ls = None
        self.label_dual_ip.config(text=variables.ur5e_ip + " & " + variables.ur3e_ip, width=40, fg="black")
        self.botonLanzardual.config(text="▶  UR5e and Ur3e", command=self.lanzaDualRobots_api)
        self.botonLanzardual.update()
        self.botonDualHomeUR3e.config(state="disabled")
        self.botonDualHomeUR3e.update()
        self.botonDualHomeUR5e.config(state="disabled")
        self.botonDualHomeUR5e.update()
        self.botonDualPose1UR3e.config(state="disabled")
        self.botonDualPose1UR5e.config(state="disabled")
        self.botonDualPose1UR3e.update()
        self.botonDualPose1UR5e.update()
        self.label_dual_info.config(text="roslaunch detenido", width=120, fg="black")
        variables.robot_ur5e_on = True
        variables.robot_ur3e_on = True
        self.label_ur3e_jointstate_info.config(text="topic /joint_states", width=120, fg="black")
        self.label_ur3e_jointstate_info.update()
        self.label_ur5e_jointstate_info.config(text="topic /joint_states", width=120, fg="black")
        self.label_ur5e_jointstate_info.update()
        self.checkbutton_ur3e.deselect()  # desacivar
        self.checkbutton_ur3e.config(state="normal")
        self.checkbutton_ur5e.deselect()  # desacivar
        self.checkbutton_ur5e.config(state="normal")
 
 
    def homeDualRobotUr5e(self):
        pose_home = variables.ur5e_pose_home
        
        lanzar = mruLab.lanzar_movej(
            f"ros2 topic pub --once ur5e/urscript_interface/script_command "
            f"std_msgs/msg/String "
            f"\"{{data: 'movej([{pose_home}], a=1.2, v=0.25)'}}\""
        )
 
        print("MoveJ lanzado a posición vertical:", lanzar)
    
    def homeDualRobotUr3e(self):
        pose_home = variables.ur3e_pose_home
        
        lanzar = mruLab.lanzar_movej(
            f"ros2 topic pub --once ur3e/urscript_interface/script_command "
            f"std_msgs/msg/String "
            f"\"{{data: 'movej([{pose_home}], a=1.2, v=0.25)'}}\""
        )
 
        print("MoveJ lanzado a posición vertical:", lanzar)
 
    def pose1DualRobotUr5e(self):
        pose_1 = variables.ur5e_pose_1
        
        lanzar = mruLab.lanzar_movej(
            f"ros2 topic pub --once ur5e/urscript_interface/script_command "
            f"std_msgs/msg/String "
            f"\"{{data: 'movej([{pose_1}], a=1.2, v=0.25)'}}\""
        )
 
        print("MoveJ lanzado:", lanzar)
    
    def pose1DualRobotUr3e(self):
        pose_1 = variables.ur3e_pose_1
        
        lanzar = mruLab.lanzar_movej(
            f"ros2 topic pub --once ur3e/urscript_interface/script_command "
            f"std_msgs/msg/String "
            f"\"{{data: 'movej([{pose_1}], a=1.2, v=0.25)'}}\""
        )
 
        print("MoveJ lanzado:", lanzar)
 
 
 
#####################################################Sensor de Fuerzas#######################
    def browserOnRobot1(self):
        sensor_ip = variables.onrobot1_ip
        mruLab.abrir_ip_en_browser({sensor_ip})
 
    #Creo que se lanza automáticamente al encender todo lo del lab
    def lanzarOnRobot1(self):
        #TODO: lanzar el rosrun del ejecutable para iniciar el nodo del sensor de fuerzas
        self.label_onrobot1_ip.config(text=variables.onrobot1_ip, width=40, fg="green")
        self.label_onrobot1_ip.update()
    
    def PublicarFuerzasOnRobot1(self):
        print("[INFO] Intentando lanzar el nodo de fuerzas en ROS 2...")
 
        try:
            # 1. El comando adaptado a ROS 2
            # (Asumimos que el paquete y el ejecutable se llaman igual que en ROS 1)
            cmd = f"ros2 run force_sensor_node force_sensor_node {variables.onrobot1_ip}"
            
            # 2. Llamamos a tu nueva función de mruLab
            self.force_process = mruLab.ejecutar_ros2_run(cmd)
 
            if self.force_process is None:
                raise RuntimeError("ejecutar_ros2_run no devolvió ningún proceso válido.")
 
            # 3. ¿El proceso sigue vivo o se estrelló al nacer?
            if self.force_process.poll() is not None:
                exit_code = self.force_process.poll()
                raise RuntimeError(f"El nodo de ROS 2 terminó prematuramente (exit code {exit_code}). ¿Está el entorno 'sourced'?")
 
            # 4. Éxito: El nodo está corriendo en segundo plano
            print(f"[ÉXITO] Nodo arrancado correctamente (PID={self.force_process.pid})")
            self.guardar_fuerzas_csv()
            
            # Actualizamos la Interfaz Gráfica
            self.botonPublicarFuerzasonrobot1.config(
                text="◼︎ Detener publicación",
                command=self.pararPublicarFuerzasOnRobot1
            )
            self.botonPublicarFuerzasonrobot1.update()
            
            self.label_onrobot1_info.config(text="OnRobot1 publicando fuerzas (ROS 2)")
            self.label_onrobot1_info.update()
            
            self.checkbutton_forcesensor1.select()
            self.checkbutton_forcesensor1.config(state="normal")
 
        except Exception as e:
            # Capturamos cualquier error para que la interfaz no se cuelgue
            print(f"[ERROR FATAL] Fallo al intentar publicar fuerzas: {e}")
    
    def pararPublicarFuerzasOnRobot1(self):
        self.guardando_fuerzas = False
        mruLab.parar_ros2_run(self.force_process)
        self.force_process = None
        print("rosrun parado")
        self.botonPublicarFuerzasonrobot1.config(text="▶  Publicar Fuerzas", command=self.PublicarFuerzasOnRobot1)
        self.botonPublicarFuerzasonrobot1.update()
        self.label_onrobot1_info.config(text="Publicación detenida")
        self.label_onrobot1_info.update()
        self.checkbutton_forcesensor1.deselect()
        self.checkbutton_forcesensor1.config(state="normal")
    
    #Función que guarda las fuerzas del onrobot en un csv
    def guardar_fuerzas_csv(self):
        """Lee /force_torque_sensor y guarda t, fx, fy, fz en un CSV hasta que self.guardando_fuerzas = False."""
        os.makedirs("registros_fuerza", exist_ok=True)
        ruta = time.strftime("registros_fuerza/fuerzas_%Y%m%d_%H%M%S.csv")
        self.guardando_fuerzas = True

        def bucle():
            nodo = rclpy.create_node("registro_fuerzas")
            t0 = []
            with open(ruta, "w") as archivo:
                archivo.write("t,fx,fy,fz\n")

                def guardar(msg):
                    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                    if not t0:
                        t0.append(t)
                    f = msg.wrench.force
                    archivo.write(f"{t - t0[0]:.4f},{f.x:.4f},{f.y:.4f},{f.z:.4f}\n")

                nodo.create_subscription(WrenchStamped, "/force_torque_sensor", guardar, 100)
                while self.guardando_fuerzas and rclpy.ok():
                    rclpy.spin_once(nodo, timeout_sec=0.1)
            nodo.destroy_node()
            print(f"[INFO] Fuerzas guardadas en {ruta}")

        threading.Thread(target=bucle, daemon=True).start()
 
###################################### ONROBOT 2FG7 #####################################
    def lanzar_onrobot_2fg7(self):
        print("Lanzando nodo OnRobot 2FG7...")
        cli_args = [ 
            "onrobot_2fg7", "onrobot_2fg7_launch.xml"
        ]
        self.onrobot_2fg7_ls = mruLab.lanzar_roslaunch_api(cli_args, bloquear=False)
        print("Nodo OnRobot 2FG7 lanzado.")
 
        # Cambiar el color del botón a verde para indicar que se ha conectado
        self.btn_lanzar_onrobot.config(bg="lightgreen", text="Pinza conectada")
 
        # 2 segundos al nodo para que arranque antes de empezar a leer el topic
        self.raiz.after(2000, self.iniciar_lectura_status_onrobot)
 
    def detener_onrobot_2fg7(self):
        # Detener los nodos de ROS 2 (status y grip)
        if hasattr(self, 'onrobot_2fg7_ls') and self.onrobot_2fg7_ls:
            mruLab.parar_ros2launch_api(self.onrobot_2fg7_ls)
            self.onrobot_2fg7_ls = None
 
        # Detener la lectura del topic y el bucle after() de Tkinter
        if hasattr(self, 'onrobot_stop'):
            self.onrobot_stop.set()
        if hasattr(self, 'onrobot_proc') and self.onrobot_proc:
            mruLab.matar_proceso_terminal(self.onrobot_proc)
            self.onrobot_proc = None
        if hasattr(self, "onrobot_after_id"):
            self.raiz.after_cancel(self.onrobot_after_id)
 
        # Restaurar la apariencia del botón
        self.btn_lanzar_onrobot.config(bg="grey", text="Conectar pinza")
        self.btn_lanzar_onrobot.update()
        print("Comunicacion con pinza 2FG7 detenida")
 
    def iniciar_lectura_status_onrobot(self):
        print("[INFO] Lanzando lectura del estado de la pinza OnRobot...")
        comando_status = "ros2 topic echo /onrobot_2fg7_status"
        
        (self.onrobot_proc, self.onrobot_queue, self.onrobot_stop) = mruLab.lanzar_ros2_topic_stream(comando_status)
        self.actualizar_status_onrobot()
 
    def actualizar_status_onrobot(self):
        # existe la cola de lectura
        if not hasattr(self, "onrobot_queue"):
            return
        
        # Procesar las líneas de la cola
        while not self.onrobot_queue.empty():
            linea = self.onrobot_queue.get().strip()
            
            # Buscar si el objeto está agarrado
            if linea.startswith("grip_detected:"):
                valor = linea.split(":")[1].strip().lower()
                if valor == "true":
                    self.lbl_grip_detected.config(text="Objeto agarrado: SÍ", fg="green", font=("Arial", 12, "bold"))
                else:
                    self.lbl_grip_detected.config(text="Objeto agarrado: NO", fg="red", font=("Arial", 12, "bold"))
            
            # Buscar la fuerza ejercida
            elif linea.startswith("force:"):
                fuerza = linea.split(":")[1].strip()
                self.lbl_force_actual.config(text=f"Fuerza ejercida: {fuerza} N", fg="blue", font=("Arial", 12, "bold"))
 
        # Volver a ejecutar esta función cada 100ms para mantener el tiempo real
        self.onrobot_after_id = self.raiz.after(100, self.actualizar_status_onrobot)
 
    def enviar_grasp_onrobot(self):
        # Mueve el gap al mínimo (35mm) y actualiza el slider
        self.slider_gap.set(35.0)
        self._llamar_servicio_onrobot(35.0, self.slider_force.get(), self.slider_speed.get())
        print("Pinza OnRobot: GRASP (Cerrada a 35mm)")
 
    def enviar_release_onrobot(self):
        # Mueve el gap al máximo (70mm) y actualiza el slider
        self.slider_gap.set(70.0)
        self._llamar_servicio_onrobot(70.0, self.slider_force.get(), self.slider_speed.get())
        print("Pinza OnRobot: RELEASE (Abierta a 70mm)")
 
    def aplicar_ajustes_onrobot(self, event):
        # Esta función se llama automáticamente al soltar cualquier slider
        gap = float(self.slider_gap.get())
        force = int(self.slider_force.get())
        speed = int(self.slider_speed.get())
        self._llamar_servicio_onrobot(gap, force, speed)
        
    def _llamar_servicio_onrobot(self, gap, force, speed):
        # Función interna para enviar el comando a ROS 2
        try:
            cmd = f'ros2 service call /grip onrobot_2fg7_interfaces/srv/Grip "{{gap: {gap}, force: {force}, speed: {speed}}}"'
            mruLab.ejecutar_ros2_topic_cli(cmd)
            print(f"Servicio /grip llamado -> Gap: {gap}, Force: {force}, Speed: {speed}")
        except Exception as e:
            print(f"Error al llamar al servicio de la pinza OnRobot: {e}")
 
###################################### CINTA ########################################
    def iniciar_cinta(self):
        try:
            if self.servidor_track_proc is None or self.servidor_track_proc.poll() is not None:
                ruta = os.path.join(os.path.dirname(os.path.abspath(__file__)), "servidor_track.py")
                self.servidor_track_proc = subprocess.Popen(
                    [sys.executable, ruta],
                    cwd=os.path.dirname(ruta)
                )
                print(f"servidor_track.py lanzado (PID={self.servidor_track_proc.pid})")
 
            self.raiz.after(500, lambda: self.cargar_programa("track.urp"))
            self.lbl_estado_cinta.config(
                text="Estado: Lista (manteniendo posición actual hasta enviar nueva)",
                fg="green"
            )
        except Exception as e:
            print(f"Error al iniciar la cinta: {e}")
            mb.showerror("Error Cinta", f"No se pudo iniciar la cinta:\n{e}")
 
    def enviar_posicion_cinta(self):
        try:
            import xmlrpc.client
            pos_mm = float(self.entry_pos_cinta.get().strip().replace(",", "."))
            cliente = xmlrpc.client.ServerProxy("http://localhost:8000/RPC2")
            ok = cliente.set_target_pos(pos_mm)
            print(f"Posición enviada a servidor_track.py: {pos_mm} mm (ok={ok})")
            self.lbl_estado_cinta.config(text=f"Estado: Última posición enviada = {pos_mm} mm", fg="blue")
        except ValueError:
            mb.showwarning("Valor no válido", "Introduce una posición numérica válida en mm.")
        except Exception as e:
            print(f"Error enviando posición por XML-RPC: {e}")
            mb.showerror("Error XML-RPC", f"No se pudo enviar la posición:\n{e}")
    
    def apagar_cinta(self):
        try:
            # 1. Pedir a track.urp que desactive el servo y esperar confirmación
            confirmado = False
            try:
                proxy = xmlrpc.client.ServerProxy("http://localhost:8000/RPC2", allow_none=True)
                proxy.request_shutdown()
                t0 = time.time()
                while time.time() - t0 < 10.0:
                    if proxy.is_shutdown_done():
                        confirmado = True
                        break
                    time.sleep(0.2)
            except Exception as e:
                print(f"No se pudo contactar con servidor_track.py: {e}")
 
            # 2. Detener el programa en PolyScope (por si no se hubiera detenido solo)
            cmd_stop = "ros2 service call /dashboard_client/stop std_srvs/srv/Trigger \"{}\""
            mruLab.ejecutar_ros2_topic_cli(cmd_stop)
 
            # 3. Cerrar servidor_track.py (después de la confirmación)
            if getattr(self, "servidor_track_proc", None) is not None:
                if self.servidor_track_proc.poll() is None:
                    self.servidor_track_proc.terminate()
                    try:
                        self.servidor_track_proc.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        self.servidor_track_proc.kill()
                self.servidor_track_proc = None
 
            if confirmado:
                self.lbl_estado_cinta.config(text="Estado: Cinta apagada (servo OFF)", fg="red")
            else:
                self.lbl_estado_cinta.config(text="Estado: Detenida, servo OFF NO confirmado", fg="orange")
                mb.showwarning("Cinta", "El robot no confirmó el servo OFF.\nComprueba que la cinta esté sin par.")
        except Exception as e:
            print(f"Error al apagar la cinta: {e}")
            mb.showerror("Error al apagar", f"No se pudo apagar la cinta:\n{e}")
if __name__ == "__main__":
    app = guiMain()
 
 
