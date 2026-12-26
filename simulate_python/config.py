ROBOT = "h1_2" # Robot name, "go2", "b2", "b2w", "h1", "go2w", "g1" 
ROBOT_SCENE = "../unitree_robots/" + ROBOT + "/scene.xml" # Robot scene
DOMAIN_ID = 1 # Domain id
INTERFACE = "lo" # Interface 

USE_JOYSTICK = 0 # Simulate Unitree WirelessController using a gamepad
JOYSTICK_TYPE = "xbox" # support "xbox" and "switch" gamepad layout
JOYSTICK_DEVICE = 0 # Joystick number

PRINT_SCENE_INFORMATION = True # Print link, joint and sensors information of robot
ENABLE_ELASTIC_BAND = False # Virtual spring band, used for lifting h1

ENABLE_TORSO_DISTURBANCE = False # Oscillating torque to rock a suspended robot, for balance testing
DISTURBANCE_AXIS = "pitch" # "roll", "pitch" or "yaw" -- match whichever axis your balance script reads
DISTURBANCE_TORQUE = 30.0 # Nm, peak torque of the oscillation (~10 deg swing on h1_2/pitch with the joints held; the
                           # response is resonant, not linear (and roll vs. pitch differ!), so retune by hand if you
                           # change robot/pose/frequency/axis
DISTURBANCE_FREQUENCY = 0.2 # Hz

SIMULATE_DT = 0.005  # Need to be larger than the runtime of viewer.sync()
VIEWER_DT = 0.02  # 50 fps for viewer
