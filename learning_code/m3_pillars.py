from gym_pybullet_drones.envs import VelocityAviary
import numpy as np
import pybullet as p
import time


class PillarAviary(VelocityAviary):
    def __init__(self):
        super().__init__(gui=True, initial_xyzs=np.array([[0, 0, 1.0]]), user_debug_gui=False, obstacles=True)
        self.SPEED_LIMIT = 1.0

        #super().__init__(num_drones=2, initial_xyzs=np.array([[0, 0, 1.0], [1, 0, 1.0]]), ...)
        # for multiple drones
        #initial_xyzs	shape (1,3)	shape (2,3)
        #env.DRONE_IDS	[1]	[1, 2]
        #action	shape (1,4)	shape (2,4), row 0 = drone 0
        #obs	shape (1,20)	shape (2,20)



    def _addObstacles(self):
        col = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.1, height=2.0, physicsClientId=self.CLIENT)
        vis = p.createVisualShape(p.GEOM_CYLINDER, radius=0.1, length=2.0, rgbaColor=[0.6, 0.3, 0.1, 1], physicsClientId=self.CLIENT)

        self.pillar_ids = []
        for _ in range(20):
            x = np.random.uniform(-3, 3)
            y = np.random.uniform(-3, 3)
            if abs(x) < 0.6 and abs(y) < 0.6:
                continue
            body_id = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=col, baseVisualShapeIndex=vis, basePosition=[x, y, 1.0], physicsClientId=self.CLIENT)
            self.pillar_ids.append(body_id)

        body_id2 = p.loadURDF("duck_vhacd.urdf", [2.0, 2.0, 0.1], physicsClientId=self.CLIENT)