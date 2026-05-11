#!/usr/bin/python3
import numpy as np

from typing import List

def offset_euler_angle_matrix(roll, pitch, yaw) -> np.ndarray:
#     A = np.array([
#         [np.cos(yaw)*np.cos(pitch), -np.sin(yaw)*np.cos(roll) + np.cos(yaw)*np.sin(pitch)*np.sin(roll),  np.sin(yaw)*np.sin(roll) + np.cos(yaw)*np.sin(pitch)*np.cos(roll), 0.0],
#         [np.sin(yaw)*np.cos(pitch),  np.cos(yaw)*np.cos(roll) + np.sin(yaw)*np.sin(pitch)*np.sin(roll), -np.cos(yaw)*np.sin(roll) + np.sin(yaw)*np.sin(pitch)*np.cos(roll), -0.23412],
#         [-np.sin(pitch),             np.cos(pitch)*np.sin(roll),                                         np.cos(pitch)*np.cos(roll),                                      0.50271],
#         [0.0, 0.0, 0.0, 1.0]
#     ])

    A = np.array([
        [np.cos(yaw)*np.cos(pitch), -np.sin(yaw)*np.cos(roll) + np.cos(yaw)*np.sin(pitch)*np.sin(roll),  np.sin(yaw)*np.sin(roll) + np.cos(yaw)*np.sin(pitch)*np.cos(roll)],
        [np.sin(yaw)*np.cos(pitch),  np.cos(yaw)*np.cos(roll) + np.sin(yaw)*np.sin(pitch)*np.sin(roll), -np.cos(yaw)*np.sin(roll) + np.sin(yaw)*np.sin(pitch)*np.cos(roll)],
        [-np.sin(pitch),             np.cos(pitch)*np.sin(roll),                                         np.cos(pitch)*np.cos(roll)                                       ],
    ])

    return A


offset_euler_T = np.linalg.inv(offset_euler_angle_matrix(roll=-3.1416, pitch=-0.610865, yaw=-1.5708))

def offset_control_cmd(desired_vel:np.ndarray):
#     print( np.matmul(offset_euler_angle_matrix(roll=-3.1416, pitch=0.610865, yaw=1.5708), np.array([ [0.131], [-0.305], [0.481], [1] ])) ) 
    desired_vel = desired_vel.reshape((3, 1))
    return np.matmul(offset_euler_T, desired_vel)

class UR3E_IK:
    def __init__(self):
        pass
    
    def compute(self, current_pos: np.array):
        th1 = current_pos[0]
        th2 = current_pos[1]
        th3 = current_pos[2]
        th4 = current_pos[3]
        th5 = current_pos[4]
        th6 = current_pos[5]

        J00 = 0.0921*np.sin(th1)*np.sin(th5)*np.cos(th2 + th3 + th4) - 0.08535*np.sin(th1)*np.sin(th2 + th3 + th4) + 0.24355*np.sin(th1)*np.cos(th2) + 0.2132*np.sin(th1)*np.cos(th2 + th3) + 0.0921*np.cos(th1)*np.cos(th5) + 0.13105*np.cos(th1)
        
        J01 = (0.24355*np.sin(th2) + 0.0921*np.sin(th5)*np.sin(th2 + th3 + th4) + 0.2132*np.sin(th2 + th3) + 0.08535*np.cos(th2 + th3 + th4))*np.cos(th1)
        
        J02 = (0.0921*np.sin(th5)*np.sin(th2 + th3 + th4) + 0.2132*np.sin(th2 + th3) + 0.08535*np.cos(th2 + th3 + th4))*np.cos(th1)
        
        J03 = (0.0921*np.sin(th5)*np.sin(th2 + th3 + th4) + 0.08535*np.cos(th2 + th3 + th4))*np.cos(th1)
        
        J04 = -0.0921*(np.sin(th1)*np.sin(th5) + np.cos(th1)*np.cos(th5)*np.cos(th2 + th3 + th4))

        J05 = 0.0

        J10 = 0.0921*np.sin(th1)*np.cos(th5) + 0.13105*np.sin(th1) - 0.0921*np.sin(th5)*np.cos(th1)*np.cos(th2 + th3 + th4) + 0.08535*np.sin(th2 + th3 + th4)*np.cos(th1) - 0.24355*np.cos(th1)*np.cos(th2) - 0.2132*np.cos(th1)*np.cos(th2 + th3)
        
        J11 = (0.24355*np.sin(th2) + 0.0921*np.sin(th5)*np.sin(th2 + th3 + th4) + 0.2132*np.sin(th2 + th3) + 0.08535*np.cos(th2 + th3 + th4))*np.sin(th1)
        
        J12 = (0.0921*np.sin(th5)*np.sin(th2 + th3 + th4) + 0.2132*np.sin(th2 + th3) + 0.08535*np.cos(th2 + th3 + th4))*np.sin(th1)
        
        J13 = (0.0921*np.sin(th5)*np.sin(th2 + th3 + th4) + 0.08535*np.cos(th2 + th3 + th4))*np.sin(th1)

        J14 = 0.0921*(-np.sin(th1)*np.cos(th5)*np.cos(th2 + th3 + th4) + np.sin(th5)*np.cos(th1))

        J15 = 0.0

        J20 = 0.0
        
        J21 = -0.0921*np.sin(th5)*np.cos(th2 + th3 + th4) + 0.08535*np.sin(th2 + th3 + th4) - 0.24355*np.cos(th2) - 0.2132*np.cos(th2 + th3)
        
        J22 = -0.0921*np.sin(th5)*np.cos(th2 + th3 + th4) + 0.08535*np.sin(th2 + th3 + th4) - 0.2132*np.cos(th2 + th3)
        
        J23 = -0.0921*np.sin(th5)*np.cos(th2 + th3 + th4) + 0.08535*np.sin(th2 + th3 + th4)

        J24 = -0.0921*np.sin(th2 + th3 + th4)*np.cos(th5)

        J25 = 0.0

        # J00 =  0.0920999999954679 * np.sin(th1) * np.cos(th5) + 0.131049999993551 * np.sin(th1) \
        #         - 0.0920999999954679 * np.sin(th5) * np.cos(th1) * np.cos(th2 + th3 + th4) \
        #         + 0.0853499999958 * np.sin(th2 + th3 + th4) * np.cos(th1) \
        #         - 0.243549999988015 * np.cos(th1) * np.cos(th2) \
        #         - 0.213199999989509 * np.cos(th1) * np.cos(th2 + th3)
        
        # J01 = 0.243549999988015 * np.sin(th1) * np.sin(th2) \
        #         + 0.0920999999954679 * np.sin(th1) * np.sin(th5) * np.sin(th2 + th3 + th4) \
        #         + 0.213199999989509 * np.sin(th1) * np.sin(th2 + th3) \
        #         + 0.0853499999958 * np.sin(th1) * np.cos(th2 + th3 + th4) \
        #         - 2.30234473242573e-6 * np.cos(th2) \
        #         - 2.01543788525217e-6 * np.cos(th2 + th3) 
        
        # J02 = 0.0920999999954679 * np.sin(th1) * np.sin(th5) * np.sin(th2 + th3 + th4) \
        #         + 0.213199999989509 * np.sin(th1) * np.sin(th2 + th3) \
        #         + 0.0853499999958 * np.sin(th1) * np.cos(th2 + th3 + th4) \
        #         - 2.01543788525217e-6 * np.cos(th2 + th3)
        
        # J03 = 0.0920999999954679 * np.sin(th1) * np.sin(th5) * np.sin(th2 + th3 + th4) \
        #         + 0.0853499999958 * np.sin(th1) * np.cos(th2 + th3 + th4)
        
        # J04 = -0.0920999999954679 * np.sin(th1) * np.cos(th5) * np.cos(th2 + th3 + th4) \
        #         + 0.0920999999954679 * np.sin(th5) * np.cos(th1)

        # J05 = 0.0

        # J10 = 0.0754439158616462 * np.sin(th1) * np.sin(th5) * np.cos(th2 + th3 + th4) \
        #         - 0.0699146386405158 * np.sin(th1) * np.sin(th2 + th3 + th4) \
        #         + 0.199504513660195 * np.sin(th1) * np.cos(th2) \
        #         + 0.174643244969631 * np.sin(th1) * np.cos(th2 + th3) \
        #         + 0.0754439158616462 * np.cos(th1) * np.cos(th5) \
        #         + 0.107349893308021 * np.cos(th1)
        
        # J11 = 0.199504513660195 * np.sin(th2) * np.cos(th1) \
        #         + 0.0754439158616462 * np.sin(th5) * np.sin(th2 + th3 + th4) * np.cos(th1) \
        #         + 0.0528263718130746 * np.sin(th5) * np.cos(th2 + th3 + th4) \
        #         + 0.174643244969631 * np.sin(th2 + th3) * np.cos(th1) \
        #         - 0.0489547321850805 * np.sin(th2 + th3 + th4) \
        #         + 0.0699146386405158 * np.cos(th1) * np.cos(th2 + th3 + th4) \
        #         + 0.139694493540438 * np.cos(th2) \
        #         + 0.122286454620494 * np.cos(th2 + th3)
        
        # J12 = 0.0754439158616463 * np.sin(th5) * np.sin(th2 + th3 + th4) * np.cos(th1) \
        #         + 0.0528263718130746 * np.sin(th5) * np.cos(th2 + th3 + th4) \
        #         + 0.174643244969631 * np.sin(th2 + th3) * np.cos(th1) \
        #         - 0.0489547321850805 * np.sin(th2 + th3 + th4) \
        #         + 0.0699146386405158 * np.cos(th1) * np.cos(th2 + th3 + th4) \
        #         + 0.122286454620494 * np.cos(th2 + th3)
        
        # J13 = 0.0754439158616463 * np.sin(th5) * np.sin(th2 + th3 + th4) * np.cos(th1) \
        #         + 0.0528263718130746 * np.sin(th5) * np.cos(th2 + th3 + th4) \
        #         - 0.0489547321850805 * np.sin(th2 + th3 + th4) \
        #         + 0.0699146386405158 * np.cos(th1) * np.cos(th2 + th3 + th4)

        # J14 = -0.0754439158616463 * np.sin(th1) * np.sin(th5) \
        #         + 0.0528263718130746 * np.sin(th2 + th3 + th4) * np.cos(th5) \
        #         - 0.0754439158616463 * np.cos(th1) * np.cos(th5) * np.cos(th2 + th3 + th4)

        # J15 = 0.0

        # J20 = -0.0528263718173418 * np.sin(th1) * np.sin(th5) * np.cos(th2 + th3 + th4) \
        #         + 0.048954732189035 * np.sin(th1) * np.sin(th2 + th3 + th4) \
        #         - 0.139694493551722 * np.sin(th1) * np.cos(th2) \
        #         - 0.122286454630372 * np.sin(th1) * np.cos(th2 + th3) \
        #         - 0.0528263718173418 * np.cos(th1) * np.cos(th5) \
        #         - 0.0751671664132752 * np.cos(th1)
    
        # J21 = -0.13969449355172 * np.sin(th2) * np.cos(th1) \
        #         - 0.0528263718173418 * np.sin(th5) * np.sin(th2 + th3 + th4) * np.cos(th1) \
        #         + 0.0754439158601194 * np.sin(th5) * np.cos(th2 + th3 + th4) \
        #         - 0.122286454630372 * np.sin(th2 + th3) * np.cos(th1) \
        #         - 0.0699146386391009 * np.sin(th2 + th3 + th4) \
        #         - 0.048954732189035 * np.cos(th1) * np.cos(th2 + th3 + th4) \
        #         + 0.199504513656157 * np.cos(th2) \
        #         + 0.174643244966096 * np.cos(th2 + th3)
        
        # J22 = -0.0528263718173418 * np.sin(th5) * np.sin(th2 + th3 + th4) * np.cos(th1) \
        #         + 0.0754439158601194 * np.sin(th5) * np.cos(th2 + th3 + th4) \
        #         - 0.122286454630372 * np.sin(th2 + th3) * np.cos(th1) \
        #         - 0.0699146386391008 * np.sin(th2 + th3 + th4) \
        #         - 0.048954732189035 * np.cos(th1) * np.cos(th2 + th3 + th4) \
        #         + 0.174643244966096 * np.cos(th2 + th3)
        
        # J23 = -0.0528263718173418 * np.sin(th5) * np.sin(th2 + th3 + th4) * np.cos(th1) \
        #         + 0.0754439158601194 * np.sin(th5) * np.cos(th2 + th3 + th4) \
        #         - 0.0699146386391008 * np.sin(th2 + th3 + th4) \
        #         - 0.048954732189035 * np.cos(th1) * np.cos(th2 + th3 + th4)

        # J24 = 0.0528263718173418 * np.sin(th1) * np.sin(th5) \
        #         + 0.0754439158601194 * np.sin(th2 + th3 + th4) * np.cos(th5) \
        #         + 0.0528263718173418 * np.cos(th1) * np.cos(th5) * np.cos(th2 + th3 + th4)

        # J25 = 0.0

        return np.array( [
            [J00, J01, J02, J03, J04, J05],
            [J10, J11, J12, J13, J14, J15],
            [J20, J21, J22, J23, J24, J25]
        ] 
        )

    def compute_joint_velocities(self, target_vel: np.array, current_pos: np.array):
        target_vel = np.reshape(target_vel, (3,1))
        J = self.compute(current_pos)
        J_inv = np.linalg.pinv(J)
        joint_vels = np.dot(J_inv, target_vel)
        return joint_vels[0][0], joint_vels[1][0], joint_vels[2][0], joint_vels[3][0], joint_vels[4][0], joint_vels[5][0]

# test = G1_IK()

# while True:
#     reesult = test.compute_joint_velocities(
#         target_vel  = np.array([1.0, 0.0, 0.0]),
#         current_pos = np.array(
#             [
#                 [0.0],
#                 [0.0],
#                 [0.0],
#                 [0.0],
#                 [0.0]
#             ]
#         )
#     )

#     print(reesult)