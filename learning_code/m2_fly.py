from gym_pybullet_drones.envs.VelocityAviary import VelocityAviary
import pybullet as p
import numpy as np
import math
import time

from m3_pillars import PillarAviary

RAY_LENGTH = 4.0
FLOOR_FORCE = 1.0
c = 1 / math.sqrt(3)

DIRS = [
    ( 1, 0, 0), (-1, 0, 0),
    ( 0, 1, 0), ( 0,-1, 0),
    ( 0, 0, 1), ( 0, 0,-1),
    ( c, c, c), ( c, c,-c), ( c,-c, c), ( c,-c,-c),
    (-c, c, c), (-c, c,-c), (-c,-c, c), (-c,-c,-c),
]


def lidar():
    drone = env.DRONE_IDS[0]
    pos, orn = p.getBasePositionAndOrientation(drone, physicsClientId=env.CLIENT)

    crashed = False
    contacts = p.getContactPoints(bodyA=drone, physicsClientId=env.CLIENT)

    for con in contacts:
        if con[2] == env.PLANE_ID:
            if con[9] > FLOOR_FORCE:
                print("HARD LANDING force " + str(con[9]))
        else:
            print("CRASH into " + str(con[2]))
            crashed = True

    starts = []
    ends = []
    for d in DIRS:
        dx, dy, dz = p.rotateVector(orn, d)
        starts.append(pos)
        ends.append([pos[0] + RAY_LENGTH * dx, pos[1] + RAY_LENGTH * dy, pos[2] + RAY_LENGTH * dz])

    hits = p.rayTestBatch(starts, ends, physicsClientId=env.CLIENT)

    distances = []
    for i in range(len(hits)):
        hit_id = hits[i][0]
        if hit_id == -1 or hit_id == drone:
            dist = RAY_LENGTH
            end = ends[i]
        else:
            dist = hits[i][2] * RAY_LENGTH
            end = hits[i][3]
            if hit_id != env.PLANE_ID:
                print("beam " + str(i) + " sees " + str(hit_id) + " at " + str(dist))
        distances.append(dist)

        if len(ray_ids) < len(DIRS):
            ray_ids.append(p.addUserDebugLine(pos, end, [1, 0, 0], physicsClientId=env.CLIENT))
        else:
            p.addUserDebugLine(pos, end, [1, 0, 0], replaceItemUniqueId=ray_ids[i], physicsClientId=env.CLIENT)

    return distances, crashed


# env = VelocityAviary(gui=True, initial_xyzs=np.array([[0, 0, 1.0]]), user_debug_gui=False)
env = PillarAviary()
p.configureDebugVisualizer(p.COV_ENABLE_KEYBOARD_SHORTCUTS, 0, physicsClientId=env.CLIENT)
env.SPEED_LIMIT = 1.0

KEYMAP = {
    ord('w'): ( 1,  0,  0),
    ord('s'): (-1,  0,  0),
    ord('a'): ( 0,  1,  0),
    ord('d'): ( 0, -1,  0),
    ord('k'): ( 0, 0, 1),
    ord('l'): (0, 0, -1),
}

obs, info = env.reset()
ray_ids = []
throttle = 1

while True:
    keys = p.getKeyboardEvents(physicsClientId=env.CLIENT)

    if keys.get(ord('q'), 0) & p.KEY_WAS_TRIGGERED:
        break

    direction = np.zeros(3)
    for key, vec in KEYMAP.items():
        if keys.get(key, 0) & p.KEY_IS_DOWN:
            direction += vec

    action = np.array([[direction[0], direction[1], direction[2], throttle]])
    #add multiple arrays if there is multiple drones ordered in the same way that teh droneids are ordered

    if keys.get(p.B3G_UP_ARROW, 0) & p.KEY_IS_DOWN:
        throttle = throttle + 1

    if keys.get(p.B3G_DOWN_ARROW, 0) & p.KEY_IS_DOWN:
        throttle = throttle - 1

    obs, reward, terminated, truncated, info = env.step(action)

    pos = obs[0][0:3]
    cam = p.getDebugVisualizerCamera(physicsClientId=env.CLIENT)
    yaw, pitch, dist = cam[8], cam[9], cam[10]
    p.resetDebugVisualizerCamera(dist, yaw, pitch, pos, physicsClientId=env.CLIENT)

    print("the x, y, z is " + str(obs[0][0]) + ", " + str(obs[0][1]) + ", " + str(obs[0][2]) + " the throttle is " + str(throttle))
    distances, crashed = lidar()

    if crashed or terminated or truncated:
        print("the session is done")
        break

    time.sleep(1 / env.CTRL_FREQ)

env.close()
print("session ended")