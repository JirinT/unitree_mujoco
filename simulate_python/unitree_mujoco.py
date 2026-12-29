import os
import time
import mujoco
import mujoco.viewer
from threading import Thread
import threading

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py_bridge import UnitreeSdk2Bridge, ElasticBand, TorsoDisturbance

import config


locker = threading.Lock()

startup = os.environ.get("CWI_START")
rehearse = startup == "ramp"
if rehearse:
    if config.ENABLE_ELASTIC_BAND or config.ENABLE_TORSO_DISTURBANCE:
        raise ValueError("Disable the elastic band and disturbance for supported startup")
    spec = mujoco.MjSpec.from_file(config.ROBOT_SCENE)
    spec.add_equality(name="cwi_support", type=mujoco.mjtEq.mjEQ_WELD,
                      objtype=mujoco.mjtObj.mjOBJ_BODY, name1="world", name2="pelvis",
                      data=[0, 0, 0, 0, 0, 1.15, 1, 0, 0, 0, 1], solref=[.01, 1.])
    mj_model = spec.compile()
    support_id = mj_model.equality("cwi_support").id
else:
    mj_model = mujoco.MjModel.from_xml_path(config.ROBOT_SCENE)
mj_data = mujoco.MjData(mj_model)


# Publish the nominal H1-2 state before advancing physics on CWI startup.
cwi_start = startup in ("1", "ramp")
if cwi_start:
    if (config.ROBOT, config.DOMAIN_ID, config.INTERFACE) != ("h1_2", 1, "lo"):
        raise ValueError("CWI requires h1_2 on domain 1, lo")
if rehearse:
    mj_data.qpos[2] = 1.15
    feet = {mj_model.body(side + "_ankle_roll_link").id for side in ("left", "right")}
    floor = mj_model.geom("floor").id
if startup == "1":
    mj_data.qpos[2] = 1.02
    mj_data.qpos[7:] = ([0, -.2, 0, .5, -.3, 0] * 2 + [0]
                        + [.28, 0, 0, .52, 0, 0, 0] * 2)
if cwi_start:
    mujoco.mj_forward(mj_model, mj_data)

if config.ENABLE_ELASTIC_BAND:
    elastic_band = ElasticBand(mj_data.qpos[:3])
    if config.ROBOT == "h1" or config.ROBOT == "g1" or config.ROBOT == "h1_2":
        band_attached_link = mj_model.body("torso_link").id
    else:
        band_attached_link = mj_model.body("base_link").id
    viewer = mujoco.viewer.launch_passive(
        mj_model, mj_data, key_callback=elastic_band.MujuocoKeyCallback
    )
else:
    viewer = mujoco.viewer.launch_passive(mj_model, mj_data)

if config.ENABLE_TORSO_DISTURBANCE:
    disturbance_axis = {
        "roll": TorsoDisturbance.ROLL,
        "pitch": TorsoDisturbance.PITCH,
        "yaw": TorsoDisturbance.YAW,
    }[config.DISTURBANCE_AXIS]
    torso_disturbance = TorsoDisturbance(
        config.DISTURBANCE_TORQUE, config.DISTURBANCE_FREQUENCY, disturbance_axis
    )
    if config.ROBOT == "h1" or config.ROBOT == "g1" or config.ROBOT == "h1_2":
        disturbance_link = mj_model.body("torso_link").id
    else:
        disturbance_link = mj_model.body("base_link").id

mj_model.opt.timestep = config.SIMULATE_DT
num_motor_ = mj_model.nu
dim_motor_sensor_ = 3 * num_motor_

time.sleep(0.2)


def SimulationThread():
    global mj_data, mj_model

    ChannelFactoryInitialize(config.DOMAIN_ID, config.INTERFACE)
    unitree = UnitreeSdk2Bridge(mj_model, mj_data, rehearse=rehearse)

    if config.USE_JOYSTICK:
        unitree.SetupJoystick(device_id=0, js_type=config.JOYSTICK_TYPE)
    if config.PRINT_SCENE_INFORMATION:
        unitree.PrintSceneInformation()

    if rehearse:
        print("Virtual support engaged. Waiting for simulation --rehearse...", flush=True)
        while viewer.is_running() and not unitree.ramp_started:
            time.sleep(.001)
    elif cwi_start:
        print("Waiting for CWI motor torques...", flush=True)
        while viewer.is_running() and not mj_data.ctrl.any():
            time.sleep(.001)

    while viewer.is_running():
        step_start = time.perf_counter()

        locker.acquire()

        if config.ENABLE_ELASTIC_BAND:
            if elastic_band.enable:
                mj_data.xfrc_applied[band_attached_link, :3] = elastic_band.Advance(
                    mj_data.qpos[:3], mj_data.qvel[:3]
                )
        if config.ENABLE_TORSO_DISTURBANCE:
            mj_data.xfrc_applied[disturbance_link, 3 + torso_disturbance.axis] = (
                torso_disturbance.Advance(mj_data.time)
            )
        if rehearse and unitree.lower_requested and not unitree.policy_active:
            contact_feet = {mj_model.geom_bodyid[g] for c in mj_data.contact
                            if c.dist <= 0 and floor in c.geom for g in c.geom if g != floor}
            unitree.grounded = feet <= contact_feet
            if not unitree.grounded:
                # The world-to-pelvis weld stores its vertical offset at index 5.
                weld = mj_model.eq_data[support_id]
                weld[5] = max(1.0, weld[5] - .05 * mj_model.opt.timestep)
        if rehearse and unitree.policy_active and mj_data.eq_active[support_id]:
            mj_data.eq_active[support_id] = 0
            print(f"Virtual support released at simulation time {mj_data.time:.3f} s", flush=True)
        mujoco.mj_step(mj_model, mj_data)

        locker.release()

        time_until_next_step = mj_model.opt.timestep - (
            time.perf_counter() - step_start
        )
        if time_until_next_step > 0:
            time.sleep(time_until_next_step)


def PhysicsViewerThread():
    while viewer.is_running():
        locker.acquire()
        viewer.sync()
        locker.release()
        time.sleep(config.VIEWER_DT)


if __name__ == "__main__":
    viewer_thread = Thread(target=PhysicsViewerThread)
    sim_thread = Thread(target=SimulationThread)

    viewer_thread.start()
    sim_thread.start()
