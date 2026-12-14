import subprocess
import shlex
import time
import signal
import sys
from typing import List, Union
import threading
from typing import List, Union
import os #Función calibración
import threading
import queue
import webbrowser # para abrir el navegador
import psutil #Para enviar señal de cierre de procesos

# Imports de la API de ROS 2
from launch import LaunchService, LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory
from launch_yaml.launch_description_sources import YAMLLaunchDescriptionSource


from multiprocessing import Process

#Impota la clase creada y la instancio
#from settings import Settings
#variables = Settings()

class ROS2LaunchParent:
    def __init__(self, process: Process):
        self._process = process

    def shutdown(self):
        if self._process and self._process.is_alive():
            print("[INFO] Apagando ROS 2 launch")
            self._process.terminate()
            self._process.join()
            self._process = None

    def is_alive(self):
        return self._process is not None and self._process.is_alive()
''' 
#MODIFICACIÓN REAL TIME
def _configurar_rt_launch(cpus=None):
    """
    Fija la afinidad de CPU del proceso del launch. Todos los hijos
    (ros2_control_node, robot_state_publisher, spawners...) la heredan.
    Se configura con la variable de entorno UR_RT_CPUS (ej. "6" o "6,14").
    """
    try:
        if cpus is None:
            txt = os.environ.get("UR_RT_CPUS", "6")
            cpus = {int(c) for c in txt.split(",") if c.strip() != ""}
        os.sched_setaffinity(0, cpus)
        print(f"[mruLab] Launch del robot fijado a CPUs {sorted(cpus)}")
    except Exception as e:
        print(f"[mruLab] No se pudo fijar afinidad RT ({e}); se sigue sin ella")
''' 
#END OF MODIFICACIÓN REAL TIME
def ros2_launch_worker(package_name, launch_file_name, launch_args):
    
    """
    Worker que se ejecuta en un proceso separado.
    Detecta si es XML o Python y lanza el servicio.
    """
    #MODIFICACIÓN REAL TIME
    #_configurar_rt_launch()
    #END OF MODIFICACIÓN REAL TIME
    try:
        # 1. Buscar la ruta del archivo
        pkg_share = get_package_share_directory(package_name)
        
        # Asumimos que el archivo puede estar en la raíz de share o en /launch
        # Buscamos primero en /launch que es lo estándar
        launch_file_path = os.path.join(pkg_share, 'launch', launch_file_name)
        if not os.path.exists(launch_file_path):
            # Si no está, probamos en la raíz del share
            launch_file_path = os.path.join(pkg_share, launch_file_name)
        
        print(f"[mruLab] Cargando launch file: {launch_file_path}")

        # 2. SELECCIONAR EL SOURCE SEGÚN LA EXTENSIÓN
        if launch_file_name.endswith('.xml'):
            launch_source = XMLLaunchDescriptionSource(launch_file_path)
        elif launch_file_name.endswith('.yaml'):
             # Por si acaso usaras YAML en el futuro
            launch_source = YAMLLaunchDescriptionSource(launch_file_path)
        else:
            # Por defecto asumimos Python (.launch.py)
            launch_source = PythonLaunchDescriptionSource(launch_file_path)

        # 3. Crear la descripción de lanzamiento
        ld = LaunchDescription([
            IncludeLaunchDescription(
                launch_source,
                launch_arguments=launch_args
            )
        ])

        # 4. Arrancar el Launch Service
        ls = LaunchService()
        ls.include_launch_description(ld)
        ls.run()

    except Exception as e:
        print(f"[ERROR mruLab] Fallo en el worker de ROS 2: {e}")

def lanzar_roslaunch_api(cli_args, bloquear=False):
    """
    Lanza un launch file de ROS 2 (Python o XML). Lo quie hace es crear un nuevo proceso independiente al proceso principal donde se lanza la función
    ros2_launch_worker que es la encargada de crear el launch Service para el launch del robot
    """
    if not isinstance(cli_args, (list, tuple)) or len(cli_args) < 2:
        raise ValueError("cli_args debe ser [paquete, launch_file, argumentos...]")

    package = cli_args[0]
    launch_file = cli_args[1]

    # Procesar argumentos k:=v
    launch_args = []
    for arg in cli_args[2:]:
        if ":=" in arg:
            k, v = arg.split(":=", 1)
            launch_args.append((k, v))

    # Crear el proceso apuntando al worker actualizado
    process = Process(
        target=ros2_launch_worker,
        args=(package, launch_file, launch_args),
        daemon=True
    )

    process.start()

    # Retornamos un objeto simple para controlar el proceso si hace falta
    # (puedes usar tu clase ROS2LaunchParent si la tienes definida)
    return process 



#Función para lanzar un roslaunch con API (Admite string o lista como argumento)
'''
def ejecutar_ros2launch_api(cli_args: Union[str, List[str], tuple], bloquear: bool = True) -> LaunchService:
    """
    Lanza un launch file de ROS 2. Acepta lista o STRING completo.
    
    Args:
        cli_args: 
            Opción A (String): "ros2 launch ur_description view_ur.launch.py ur_type:=ur5e"
            Opción B (Lista): ['ur_description', 'view_ur.launch.py', 'ur_type:=ur5e']
        bloquear: Si True, bloquea el hilo actual.

    Returns:
        LaunchService activo.
    """
    
    # 1. TRATAMIENTO DE STRING CON SHLEX (LO NUEVO)
    if isinstance(cli_args, str):
        # Convierte "ros2 launch pkg..." en ['ros2', 'launch', 'pkg'...]
        cli_args = shlex.split(cli_args)
    
    # Aseguramos que sea una lista mutable (por si venía tupla)
    cli_args = list(cli_args)

    # 2. LIMPIEZA DE PREFIJOS "ros2" y "launch"
    # Si el usuario pasó el comando completo, quitamos las dos primeras palabras
    # para que cli_args[0] sea siempre el PAQUETE.
    if len(cli_args) > 0 and cli_args[0] == "ros2":
        cli_args.pop(0) # Quitamos 'ros2'
    if len(cli_args) > 0 and cli_args[0] == "launch":
        cli_args.pop(0) # Quitamos 'launch'

    # 3. VALIDACIÓN BÁSICA
    if len(cli_args) < 2:
        raise ValueError("cli_args debe contener al menos [paquete, archivo_launch]")

    package_name = cli_args[0]
    launch_file_name = cli_args[1]
    raw_args = cli_args[2:] # El resto son argumentos

    # Filtrado de los argumentos que se pasan junto con el roslaunch para escoger los válidos
    parsed_args = []
    for arg in raw_args:
        if ":=" in arg:
            key, val = arg.split(":=", 1)
            parsed_args.append((key, val))
        else:
            print(f"[WARN] Ignorando argumento: {arg}")

    # 5. PREPARAR LA INCLUSIÓN (Igual que tenías)
    launch_file_path = PathJoinSubstitution([
        FindPackageShare(package_name),
        'launch',
        launch_file_name
    ])

    include_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file_path),
        launch_arguments=parsed_args
    )

    # 6. CREAR SERVICIO Y EJECUTAR
    ls = LaunchService()
    ls.include_launch_description(LaunchDescription([include_launch]))

    if bloquear:
        print(f"[INFO] Lanzando (Bloqueante): {package_name} -> {launch_file_name}")
        ls.run()
        print("run_lanzado")
    else:
        print(f"[INFO] Lanzando (Hilos): {package_name}")

    # Usamos un hilo, pero le decimos a ROS que no se preocupe por las señales
    # Esto se hace envolviendo el run en un try/except dentro del hilo
        def run_wrapper():
        
            try:
                ls.run()
            except Exception as e:
                print(f"Error en el hilo de Launch: {e}")

            launch_thread = threading.Thread(target=run_wrapper, daemon=True)
            launch_thread.start()
        
        print(f"[INFO] Lanzando (Hilos): {package_name} -> {launch_file_name}")
        # RECUERDA: Si usas ROS 2 Jazzy/Humble, esto puede fallar con RuntimeError 
        # si no estás en el Main Thread. Si te falla, usa multiprocessing.
        launch_thread = threading.Thread(target=ls.run, daemon=True)
        launch_thread.start()
        
    return ls
'''

#####################################################Funciones Genéricas#################################################
#Función para lanzar un roslaunch con subprocess 
def ejecutar_ros2_launch(cli_args: Union[str, List[str]]) -> subprocess.Popen:
    """
    Ejecuta un comando 'ros2 launch' a partir del CLI usando subprocess.
    """
    if isinstance(cli_args, str):
        cmd = shlex.split(cli_args)
    elif isinstance(cli_args, list):
        if len(cli_args) == 1 and isinstance(cli_args[0], str):
            cmd = shlex.split(cli_args[0]) 
        else:
            cmd = cli_args
    else:
        raise ValueError("cli_args debe ser str o List[str]")

    # Validación básica para ROS 2
    if not cmd or cmd[0] != "ros2":
        raise ValueError("El comando debe comenzar por 'ros2'")

    print(f"[INFO] Lanzando comando: {cmd}")

    process = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,  # La salida se verá en tu terminal directamente
        stderr=subprocess.PIPE,
        text=True,
        bufsize=1,
        universal_newlines=True,
    )
    
    return process



#mrulab
def lanzar_movej(cli_args: Union[str, List[str]]) -> bool:
    """
    Ejecuta un rostopic pub --once y devuelve True si se lanzó correctamente.
    """

    # Parseo del comando
    if isinstance(cli_args, str):
        cmd = shlex.split(cli_args)
    elif isinstance(cli_args, list):
        if len(cli_args) == 1 and isinstance(cli_args[0], str):
            cmd = shlex.split(cli_args[0])
        else:
            cmd = cli_args
    else:
        raise ValueError("cli_args debe ser str o List[str]")

    # NUEVA VALIDACIÓN PARA ROS 2
    if len(cmd) < 4 or cmd[0] != "ros2" or cmd[1] != "topic" or cmd[2] != "pub":
        raise ValueError("El comando debe ser del tipo: ros2 topic pub ...")

    try:
        process = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True
        )

        _, stderr = process.communicate()

        return process.returncode == 0 

    except Exception:
        return False

#Ejecuta 
def ejecutar_ros2_topic_cli(cli_args: Union[str, List[str]]) -> subprocess.Popen:
    """
    Ejecuta cualquier comando ros2 topic desde CLI y devuelve el proceso.
    """
    use_shell = False

    # 1. TRATAMIENTO DE ENTRADA
    if isinstance(cli_args, str):
        cmd_str = cli_args.strip()
        # Ahora validamos el inicio con "ros2"
        if not cmd_str.startswith("ros2"):
            raise ValueError("El comando debe comenzar con 'ros2'")
        
        use_shell = "|" in cmd_str
        cmd = cmd_str if use_shell else shlex.split(cmd_str)

    elif isinstance(cli_args, list):
        # Validamos que el primer elemento sea ros2 y el segundo topic
        if cli_args[0] != "ros2":
            raise ValueError("El comando debe comenzar con 'ros2'")
        cmd = cli_args
    else:
        raise ValueError("cli_args debe ser str o List[str]")

    # 2. EJECUCIÓN
    process = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        bufsize=1,
        shell=use_shell,
        universal_newlines=True,
    )

    return process

def lector_ros2_topic(proc, data_queue, stop_event):
    '''
    Esta función se ejecuta de forma infinita una vez que se lanza el ros topic en la función lanzar_ros2_topic_stream.
    A partir de ese momento, cada vez que aparece un nuevo mensaje por la terminal, esta función lo coge y lo procesa 
    limpiando aquellas partes que no interesan y añadiendo el mensaje limpio para mostrar en la interfaz a una cola.
    Además introducimos un contador de intentos de lectura ya que en ocadsiones daba fallo la lectura en la primera vez
   '''
    print("[DEBUG HILO] El trabajador ha empezado a escuchar...")
    
    max_reintentos = 100  # Número de veces que intentará leer antes de rendirse
    intentos_fallidos = 0
    
    while not stop_event.is_set():
        linea = proc.stdout.readline()
        
        # --- SISTEMA DE REINTENTOS ---
        if not linea:
            if proc.poll() is not None:
                intentos_fallidos += 1
                if intentos_fallidos >= max_reintentos:
                    print(f"[DEBUG HILO] El proceso de ROS 2 ha muerto definitivamente tras {max_reintentos} intentos.")
                    break
                else:
                    #print(f"[DEBUG HILO] Lectura vacía. Reintentando... ({intentos_fallidos}/{max_reintentos})")
                    time.sleep(0.2)  # Le damos 200 ms de margen para ver si escupe algo más
                    continue
            else:
                # El proceso está vivo pero dio una línea vacía. 
                # Evitamos que el bucle consuma el 100% de la CPU dando un micro-respiro.
                time.sleep(0.01)
                continue
                
        # Si llegamos aquí es porque hemos leído una línea con éxito.
        # Reseteamos el contador de fallos para la próxima vez.
        intentos_fallidos = 0
        # -----------------------------
        
        linea = linea.strip()
        
        # CHIVATO 1: Imprime ABSOLUTAMENTE TODO lo que escupe ROS 2
        #if linea:
            #print(f"[DEBUG ROS2 RAW] -> {linea}")
            
        if linea and "A message was lost" not in linea:
            data_queue.put(linea)
            # CHIVATO 2: Confirma que lo ha metido en el buzón
            # print("[DEBUG HILO] Mensaje metido en el buzón")


def lanzar_ros2_topic_stream(cli_cmd):
    """
    Lanza un ros2 topic echo por el terminal y crea un hilo (unidad de procesado dependiente del proceso principal) que lanza la función
    lector_ros2_topic. La función termina pero el hilo se mantiene trabajando en segundo plano. En ese hilo se ejucta la función lector que es la que va modificando
    data_queue.
    """
    proc = ejecutar_ros2_topic_cli(cli_cmd)

    print(cli_cmd,"Hola")

    data_queue = queue.Queue()
    stop_event = threading.Event()

    thread = threading.Thread(
        target=lector_ros2_topic,
        args=(proc, data_queue, stop_event),
        daemon=True #¡Demón de fondo! Si cerramos la GUI, este hilo muere.
    )

    thread.start()

    return proc, data_queue, stop_event

def procesar_wrench_raw(texto_sucio):
        """Limpia la salida del echo para mostrar solo valores clave"""
        import yaml
        try:
            # Convertimos el string de la terminal en un diccionario de Python
            data = yaml.safe_load(texto_sucio)
            f = data['wrench']['force']
            t = data['wrench']['torque']
            
            res = (f"Fuerzas -> X: {f['x']:.2f}, Y: {f['y']:.2f}, Z: {f['z']:.2f}\n"
                   f"Torques -> X: {t['x']:.3f}, Y: {t['y']:.3f}, Z: {t['z']:.3f}")
            return res
        except:
            return "Error al procesar datos del sensor"


#####################################################Funciones para sensor de Fuerzas#################################
def ejecutar_ros2_run(cli_args: Union[str, List[str]]) -> subprocess.Popen:
    """
    Ejecuta un comando 'ros2 run' a partir del CLI.
    """

    if isinstance(cli_args, str):
        cmd = shlex.split(cli_args)
    elif isinstance(cli_args, list):
        # Caso típico: lista con un único string
        if len(cli_args) == 1 and isinstance(cli_args[0], str):
            cmd = shlex.split(cli_args[0])
        else:
            cmd = cli_args
    else:
        raise ValueError("cli_args debe ser str o List[str]")

    # Validación adaptada a ROS 2: debe empezar por "ros2" y "run"
    if not cmd or len(cmd) < 2 or cmd[0] != "ros2" or cmd[1] != "run":
        raise ValueError("El comando debe comenzar por 'ros2 run'")

    # Truco de seguridad que aplicamos antes: forzar la salida sin búfer
    entorno = os.environ.copy()
    entorno["PYTHONUNBUFFERED"] = "1"

    process = subprocess.Popen(
        cmd,
        stdout=None,
        stderr=None,
        text=True,
        bufsize=1,
        env=entorno,
        preexec_fn=os.setsid  # <--- MAGIA: Crea un grupo de procesos independiente
    )
    return process

def parar_ros2_run(process: subprocess.Popen):
    """
    Para un proceso 'ros2 run' aniquilando a todo su árbol de procesos
    para evitar huérfanos y bloqueos de Tkinter.
    """
    if process is None:
        return

    if process.poll() is None:
        try:
            # 1. Obtenemos el ID de la "bolsa" (Process Group ID)
            pgid = os.getpgid(process.pid)
            print(f"[INFO] Apagando grupo de procesos ROS 2 (PGID={pgid})...")
            
            # 2. Enviamos el Ctrl+C (SIGINT) a TODA LA BOLSA a la vez
            os.killpg(pgid, signal.SIGINT)
            
            # 3. Esperamos solo 0.5 segundos para no congelar Tkinter
            process.wait(timeout=0.5)
            print("[ÉXITO] El nodo de ROS 2 se cerró limpiamente.")
            
        except subprocess.TimeoutExpired:
            # 4. Si se resiste, lo aniquilamos (SIGKILL) a todo el grupo
            print("[ADVERTENCIA] Forzando cierre del grupo de procesos...")
            os.killpg(os.getpgid(process.pid), signal.SIGKILL)
        except Exception as e:
            print(f"[ERROR] Excepción al intentar parar el nodo: {e}")

#PARA LANZAR CUALQUIER COMANDO POR TERMINAL
def ejecutar_comando_terminal(cli_args: Union[str, List[str]]) -> bool:
    """
    Ejecuta un comando genérico en la terminal y devuelve True si se ejecutó sin errores.

    Args:
        cli_args: comando como string o lista de tokens.
                  Ejemplo string: "source ~/catkin_ws/devel/setup.bash"
                  Ejemplo lista: ["ls", "-l", "/home"]

    Returns:
        True si el comando terminó correctamente (exit code 0), False en caso contrario.
    """
    # Convertir a lista de tokens si es string
    if isinstance(cli_args, str):
        cmd = shlex.split(cli_args)
    elif isinstance(cli_args, list):
        cmd = cli_args
    else:
        raise ValueError("cli_args debe ser str o List[str]")

    try:
        # Ejecutar el comando y esperar a que termine
        result = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,  # no imprimimos salida
            stderr=subprocess.PIPE,
            text=True,
            shell=False
        )
        # Retorna True si exit code = 0
        return result.returncode == 0

    except Exception as e:
        print(f"Error al ejecutar comando: {e}")
        return False

def abrir_ventana_browser(url: str) -> bool:
    """Abre una URL en el navegador por defecto.
        Args:
        url: URL completa (por ejemplo, "http://192.168.0.10/" o "https://..." )
        Returns:
        True si se lanzó la apertura, False si la URL no es válida.
        ejemplos:
        abrir_ventana_browser("https://www.umh.es")
    """
    if not isinstance(url, str):
        return False

    url = url.strip()
    if not url:
        return False

    # Si no incluye esquema, asumimos http
    if "://" not in url:
        url = "http://" + url

    try:
        return webbrowser.open(url, new=2)  # new=2 => nueva pestaña si es posible
    except Exception as e:
        print("Error al abrir el navegador:", e)
        return False

def abrir_ip_en_browser(ip: str) -> bool:
    """ abre http://<ip>/
    ejemplo:
        abrir_ip_en_browser("192.168.0.10")     # genera http://<ip>/"""

    ip = (ip or "").strip()
    if not ip:
        return False
    return abrir_ventana_browser(f"http://{ip}/")

#####################################################Funciones de los Robots##########################################
'''
#mruInterface
def homeRobotUr3e():
    pose_1 = variables.ur3e_pose_home
    
    lanzar = lanzar_movej(
        f"ros2 topic pub --once /urscript_interface/script_command "
        f"std_msgs/msg/String "
        f"\"{{data: 'movej([{pose_1}], a=1.2, v=0.25)'}}\""
    )

    print("MoveJ lanzado a posición vertical:", lanzar)
    #self.botonHomeUr3e.config(text="Robot en home", state="disabled")
    #self.botonHomeUr3e.update()
'''
'''
def pose1RobotUr3e():
    pose_1 = variables.ur3e_pose_1
    lanzar= lanzar_movej(
        f"ros2 topic pub --once /urscript_interface/script_command "
        f"std_msgs/String "
        f"\"data: 'movej([{pose_1}], a=1.2, v=0.25)'\""
    )
    print("MoveJ lanzado:", lanzar)
'''
#Arranca el UR3e
'''
def arranca_ur3e(timeout=10):#subprocess
    """
    Arranca el UR3e de forma bloqueante.
    Devuelve:
       ack (bool)
       process (Popen o None)
    """
    cli_args = [
        "ros2", "launch", 
        "ur_robot_driver", "ur3e.launch.py",
        f"ur_type:=ur3e",
        f"robot_ip:=192.168.0.80",
        f"kinematics_params_file:=/home/richard/Colcon_ws/src/Universal_Robots_ROS2_Driver/ur_calibration/archivos_calibracion/ur3e_calibration.yaml"
    ]
    process = subprocess.Popen(
        cli_args,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        bufsize=1,
        universal_newlines=True
    )

    # Leer salida en tiempo real hasta detectar algo importante
    while True:
        # Comprobar si el proceso ha muerto repentinamente
        if process.poll() is not None:
            print("El proceso terminó inesperadamente.")
            return False, process

        # Leer salida estándar
        line = process.stdout.readline()
        if line:
            line_strip = line.strip()
            print(line_strip) 
            
            #En ROS 2, este mensaje indica que los controladores están listos
            if "All controller managers are up and running" in line_strip or \
               "Joint state broadcaster started" in line_strip:
                print("Driver de UR3e listo y conectado.")
                return True, process
'''
'''
def arranca_ur3e_API(bloqueante=True):
    launch_path = "/home/richard/Colcon_ws/src/Universal_Robots_ROS2_Driver/ur_robot_driver/launch/ur3e.launch.py"
    #Configurar la descripción del lanzamiento con los argumentos
    ld = LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_path),
            launch_arguments={
                'robot_ip': variables.ur3e_ip,
                'ur_type': 'ur3e',
                'kinematics_params_file' : '/home/richard/Colcon_ws/src/Universal_Robots_ROS2_Driver/ur_calibration/archivos_calibracion/ur3e_calibration.yaml',
                'launch_rviz': 'true'
            }.items()
        )
    ])

    #Crear el servicio de lanzamiento y añadir la descripción
    ls = LaunchService()
    ls.include_launch_description(ld)

    if bloqueante:
        print("Modo Bloqueante: El programa esperará a que el robot se cierre.")
        ls.run() # Aquí el código se detiene
    else:
        print("Modo No Bloqueante: Arrancando robot en hilo secundario...")
        # Creamos un hilo para que ls.run() no congele nuestro script principal
        hilo_lanzamiento = threading.Thread(target=ls.run, daemon=True)
        hilo_lanzamiento.start()
        
    return ls # Retornamos el servicio para poder hacer ls.shutdown() después
'''


#MRUMainInterface
#Calibra el UR3e
'''
def calibrarRobotUr3e(robot_ip):#subprocess
    # 1. Definir la ruta donde se van a ubicar los archivos con la calibración
    yaml_path = "/home/richard/Colcon_ws/src/Universal_Robots_ROS2_Driver/ur_calibration/archivos_calibracion/ur3e_calibration.yaml"
    
    # 2. Verificar si el archivo ya existe
    if os.path.isfile(yaml_path):
        print(f"Archivo de calibración encontrado en: {yaml_path}")
        return True

    print(f"Archivo NO encontrado. Iniciando extracción desde el robot ({robot_ip})...")
    
    # Asegurar que la carpeta existe
    os.makedirs(os.path.dirname(yaml_path), exist_ok=True)

    # 3.Construyo el comando para llamar al launch file que genera la calibración
    cli_args = [
        "ros2", "launch", 
        "ur_calibration", "calibration_correction.launch.py",
        f"robot_ip:={robot_ip}",
        f"target_filename:={yaml_path}"
    ]

    try:
        # Lanzamos de forma bloqueante porque necesitamos el archivo antes de seguir
        # Si prefieres no bloquear, usa Popen
        subprocess.run(cli_args, check=True)
        print(f"Calibración completada: {yaml_path}")
        return True
    except subprocess.CalledProcessError as e:
        print(f"Error al calibrar: {e}")
        return False
'''
'''
def calibrarRobotUr3e_API(bloqueante = True):
    yaml_path = "/home/richard/Colcon_ws/src/Universal_Robots_ROS2_Driver/ur_calibration/archivos_calibracion/ur3e_calibration.yaml"
    robot_ip = variables.ur3e_ip

    #Verificación previa para ver si ya existe archivo de calibración
    if os.path.isfile(yaml_path):
        print(f"Calibración detectada en: {yaml_path}")
        return True

    print(f"🔍 Iniciando extracción nativa desde {robot_ip}...")
    os.makedirs(os.path.dirname(yaml_path), exist_ok=True) #Se asegura de que la carpeta existe

    try:
        #Localizar el archivo de extracción del paquete oficial
        calibration_launch_path = "/home/richard/Colcon_ws/src/Universal_Robots_ROS2_Driver/ur_calibration/launch/calibration_correction.launch.py"

        #Configurar la acción de inclusión
        action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(calibration_launch_path),
            launch_arguments={
                'robot_ip': robot_ip,
                'target_filename': yaml_path
            }.items()
        )

        ls = LaunchService()
        ls.include_launch_description(LaunchDescription([action]))

        if bloqueante:
            print(f"⏳ Iniciando calibración bloqueante desde {robot_ip}...")
            ls.run() # El código se detiene aquí hasta que el archivo se genera
            print(f"Calibración finalizada.")
            return True
        else:
            print(f"Iniciando calibración en segundo plano...")
            # Ejecutamos en un hilo para no congelar el resto del programa (ej. la GUI)
            hilo_calibracion = threading.Thread(target=ls.run, daemon=True)
            hilo_calibracion.start()
            return ls # Devolvemos el servicio para monitorearlo si es necesario
    
    except Exception as e:
        print(f"Error en la API de calibración: {e}")
        return False
'''

#Detener el UR3
def parar_ros2launch_api(proceso_lanzamiento) -> bool:
    if proceso_lanzamiento is None or not proceso_lanzamiento.is_alive():
        print("No hay ningún servicio de lanzamiento activo para detener.")
        return False
    
    try:
        # 2. Obtenemos el PID (ID del proceso) en el sistema operativo
        pid = proceso_lanzamiento.pid
        parent = psutil.Process(pid)

        # 3. Buscamos a TODOS los hijos (los nodos de ROS 2 que colgaban de este launch)
        children = parent.children(recursive=True)

        # 4. Enviamos Ctrl+C (SIGINT) a todos los hijos primero
        for child in children:
            child.send_signal(signal.SIGINT)

        # 5. Enviamos Ctrl+C al proceso padre
        parent.send_signal(signal.SIGINT)

        # 6. Esperamos educadamente hasta 5 segundos para que se cierren bien
        print("[INFO] Esperando a que los nodos de ROS 2 se apaguen limpiamente...")
        psutil.wait_procs(children + [parent], timeout=5.0)

        print("[INFO] Todos los procesos de ROS 2 se han detenido correctamente.")
        return True

    except psutil.NoSuchProcess:
        print("[INFO] El proceso ya se había cerrado.")
        return True
    #Se mata a los procesos con guerza bruta Kill() en caso de que no se hayan cerrado de forma educada con SIGINT
    except psutil.TimeoutExpired:
        # Si después de 5 segundos algún nodo se niega a morir (se ha colgado), lo matamos a la fuerza
        print("[WARN] Algunos nodos no respondieron. Forzando el cierre (SIGKILL)...")
        for child in children:
            try:
                child.kill() # Mata sin piedad
            except psutil.NoSuchProcess:
                pass
        try:
            parent.kill()
        except psutil.NoSuchProcess:
            pass
        return True

    except Exception as e:
        print(f"[ERROR] Error inesperado al detener el servicio de lanzamiento: {e}")
        return False

#Función encargada de matar procesos creados con thread como los de lectura de topics
def matar_proceso_terminal(proc):
    """
    Busca un proceso Popen (como el topic echo) y aniquila todo su árbol 
    para evitar procesos zombies en Ubuntu.
    """
    if proc is None:
        return
        
    try:
        parent = psutil.Process(proc.pid)
        # 1. Buscamos a todos los hijos (el /bin/sh y el comando de ros2)
        children = parent.children(recursive=True)
        
        # 2. Los aniquilamos sin piedad (aquí no hace falta ser educados con SIGINT)
        for child in children:
            child.kill()
            
        # 3. Matamos al padre
        parent.kill()
    except psutil.NoSuchProcess:
        pass # Si ya estaba muerto, no pasa nada
    except Exception as e:
        print(f"[WARN] Error al limpiar la terminal: {e}")



if __name__ == "__main__":
    
    #ejecutar_ros2_topic_cli("ros2 topic echo /rosout")
    #calibrarRobotUr3e_API()
    #homeRobotUr3e()
    #calibrarRobotUr3e(variables.ur3e_ip)
    #arranca_ur3e()
    #arranca_ur3e_API()
    #time.sleep(10)
    #pose1RobotUr3e()
    #time.sleep(5)

    '''
    #####################################API#################################################
    # DEFINICIÓN AL ESTILO CLI (Todo en una lista)
    comando_prueba = "ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e"

    try:
        # Llamada limpia con un solo argumento de datos
        servicio = lanzar_ros2_api(comando_prueba, bloquear=True)
        
        print("--> Robot lanzado. Esperando 5 segundos...")
        time.sleep(5)
        
    except KeyboardInterrupt:
        pass
        
    finally:
        print("--> Apagando...")
        servicio.shutdown()
    
    ##################################SUBPROCESS#############################################
    
    # 1. Definimos el comando de prueba (Uso ejemplo del UR5e)
    comando_prueba = "ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e"

    process_handle = None

    try:
        
        #Llamamos a tu función
        process_handle = ejecutar_ros2_launch(comando_prueba)
        
        print(f"[INFO] Proceso lanzado con PID: {process_handle.pid}")

        # 3. Bucle infinito para mantener el script vivo
        # Si no ponemos esto, el script de python termina inmediatamente 
        # y a veces eso cierra también el subprocess (dependiendo del OS).
        while True:
            # Comprobamos si el proceso de ROS murió por su cuenta (ej: error de sintaxis)
            if process_handle.poll() is not None:
                print("[ERROR] El proceso de ROS ha terminado inesperadamente.")
                break
            
            time.sleep(1) # Dormimos 1 segundo para no quemar la CPU

    except KeyboardInterrupt:
        # 4. Manejo de cierre manual (Ctrl+C)
        print("\n\n[INFO] Señal de interrupción recibida (Ctrl+C).")
        print("[INFO] Cerrando procesos de ROS 2...")

        if process_handle:
            process_handle.terminate() # Enviamos señal de terminación suave (SIGTERM)
            try:
                process_handle.wait(timeout=5) # Esperamos hasta 5 seg a que cierre
                print("[INFO] Proceso cerrado correctamente.")
            except subprocess.TimeoutExpired:
                print("[WARN] El proceso no responde, forzando cierre (KILL)...")
                process_handle.kill() # Cierre forzoso si se queda colgado
    '''
