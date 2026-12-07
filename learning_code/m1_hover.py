from gym_pybullet_drones.envs.HoverAviary import HoverAviary
from gym_pybullet_drones.utils.enums import ActionType
import numpy as np
import time


initial_xyzs = np.array([[0, 0, 0.1]])
env = HoverAviary(gui = True, ctrl_freq = 30, pyb_freq = 240, act = ActionType.RPM, initial_xyzs = initial_xyzs)

obs, info = env.reset()
print("the height is " + str(obs[0][2]))

for i in range(240):
    if obs[0][2] > 5:
        action = np.array([[0.0, 0.0, 0.0, 0.0]])
    else:
        action = np.array([[0.5, 0.5, 0.5, 0.5]])


    obs, reward, terminated, truncated, info = env.step(action)

    print(f"step {i}  height {obs[0][2]:.2f}")

    if terminated or truncated:
        print("the session is done")
        break

    time.sleep(1 / env.CTRL_FREQ)
    


obs, info = env.reset()
print("the height is " + str(obs[0][2]) + " and it's done")
env.close()