# settings.py

# A singleton ensures that only one instance of a configuration object exists.
# The singleton pattern ensures all modules share the same global state.

class Settings:
    _instance = None
    def __new__(cls):
        if cls._instance is None:
            cls._instance = super(Settings, cls).__new__(cls)
            #parametros de configuracion
            cls._instance.ur3e_ip = "192.168.0.125"
            cls._instance.ur5e_ip = "192.168.0.90"
            cls._instance.onrobot1_ip = "192.168.0.103"
            cls._instance.ur5e_pose_safe = "1.39626, -1.74533, 2.0944, -1.91986, -1.5708, 3.14159" #radianes
            cls._instance.ur3e_pose_home = "0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0" #radianes
            cls._instance.ur3e_pose_1 = "3.1416, -1.5708, 1.5708, -1.5708, -1.5708, 1.5708"  #180  -90   90  -90  -90  90
            
            # Pose 1 para teleoperación UR3e
            #cls._instance.ur3e_pose_1 = "3.3324, -0.9411, 1.6576, -2.3658, -1.5058, 2.4696"

            #cls._instance.ur3e_pose_1 = "3.605, -0.7314, 1.228, -1.93, -1.562, -2.557"
            cls._instance.ur5e_pose_home = "0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0"  #  0 -90 0 -90 0 0 en radianes
            cls._instance.ur5e_pose_1 = "0.0, -3.37, 0.0, 0.0, 0.0, 8.9"  # -20 -90   90  -90  -90  0
            cls.ur5e_joint_last_list = None    # lista de floats: [0.1, -1.5, ...]

            #variables de control
            cls._instance.ros_domain_id = 30 #Variable que determina el canal de DDS en el que se produce la comunicación
            cls._instance.robot_ur3e_on = False 
            cls._instance.robot_ur5e_on = False
            cls._instance.dual_on = False

            #Variables para guardar el launch service que se obtiene al lanzar cada robot
            cls._instance.ur3e_ls = None
            cls._instance.ur5e_ls = None
            cls._instance.dual_ls = None

        return cls._instance
