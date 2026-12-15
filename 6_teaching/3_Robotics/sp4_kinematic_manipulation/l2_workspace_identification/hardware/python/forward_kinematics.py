#-----------------------------------------------------------------------------#
#------------------Skills Progression 4 - Kinematic Manipulation--------------#
#-----------------------------------------------------------------------------#
#-------------Lab 2 - Workspace Identification - Forward Kinematics-----------#
#-----------------------------------------------------------------------------#

# Forward kinematics of the QArm: given the four joint angles (phi), find the
# position (p4) and orientation (R04) of the end-effector in the base frame.
# Run this file on its own to check your answer for one set of joint angles.
# workspace_identification.py imports qarm_forward_kinematics from this file.

# region: Python level imports
import numpy as np
# endregion


# region: Experiment constants
# Joint angles to test, in radians: [base, shoulder, elbow, wrist]
# At [0, 0, 0, 0] you should get p4 = [0.45, 0, 0.49]
phiTest = np.array([0, 0, 0, 0], dtype=np.float64)
# endregion


# region: Forward kinematics functions

def qarm_forward_kinematics(phi):
    '''
    INPUTS:
    phi     : Alternate joint angles, 4 x 1

    OUTPUTS:
    p4      : End-effector frame {4} position vector expressed in base frame {0}
    R04     : Rotation matrix from end-effector frame {4} to base frame {0}
    '''

    ## Section A - Manipulator parameters (m)
    L1 = 0.1400
    L2 = 0.3500
    L3 = 0.0500
    L4 = 0.2500
    L5 = 0.1500

    ## Section B - Alternate parameters
    l1 = L1
    l2 = np.sqrt(L2**2 + L3**2)
    l3 = L4 + L5
    beta = np.arctan(L3/L2)

    ## Section C - From phi space to theta space
    theta = phi.copy()
    theta[0] = phi[0]
    theta[1] = phi[1] + beta - np.pi/2
    theta[2] = phi[2] - beta
    theta[3] = phi[3]

    ## Section D - Transformation matrices for all frames
    # T{i-1}{i} = quanser_arm_DH(  a,     alpha,   d,    theta )
    T01 = quanser_arm_DH(          0,  -np.pi/2,  l1, theta[0] )
    T12 = quanser_arm_DH(         l2,         0,   0, theta[1] )
    T23 = quanser_arm_DH(          0,  -np.pi/2,   0, theta[2] )
    T34 = quanser_arm_DH(          0,         0,  l3, theta[3] )

    # Chain them together. In Python, @ multiplies two matrices.
    T02 = T01 @ T12
    T03 = T02 @ T23
    T04 = T03 @ T34

    ## Section E - Position and orientation of the end-effector
    # Extract the position vector (top 3 rows of the last column)
    p4 = T04[0:3, 3]

    # Extract the rotation matrix (top-left 3 x 3 block)
    R04 = T04[0:3, 0:3]

    return p4, R04


def quanser_arm_DH(a, alpha, d, theta):
    '''
    INPUTS (standard DH parameters):
    a       :   translation  : along : x_{i}   : from : z_{i-1} : to : z_{i}
    alpha   :      rotation  : about : x_{i}   : from : z_{i-1} : to : z_{i}
    d       :   translation  : along : z_{i-1} : from : x_{i-1} : to : x_{i}
    theta   :      rotation  : about : z_{i-1} : from : x_{i-1} : to : x_{i}

    OUTPUTS:
    T       : transformation                   : from :     {i} : to : {i-1}
    '''

    ## Section F - The four basic transformations
    # Rotation about the z axis by theta
    T_R_z = np.array([[np.cos(theta), -np.sin(theta), 0, 0],
                      [np.sin(theta),  np.cos(theta), 0, 0],
                      [            0,              0, 1, 0],
                      [            0,              0, 0, 1]], dtype=np.float64)

    # Translation along the z axis by d
    T_T_z = np.array([[1, 0, 0, 0],
                      [0, 1, 0, 0],
                      [0, 0, 1, d],
                      [0, 0, 0, 1]], dtype=np.float64)

    # Translation along the x axis by a
    T_T_x = np.array([[1, 0, 0, a],
                      [0, 1, 0, 0],
                      [0, 0, 1, 0],
                      [0, 0, 0, 1]], dtype=np.float64)

    # Rotation about the x axis by alpha
    T_R_x = np.array([[1,             0,              0, 0],
                      [0, np.cos(alpha), -np.sin(alpha), 0],
                      [0, np.sin(alpha),  np.cos(alpha), 0],
                      [0,             0,              0, 1]], dtype=np.float64)

    # For a transformation FROM frame {i} TO frame {i-1}:
    # rotate about z, then translate along z,
    # then translate along x, then rotate about x
    T = T_R_z @ T_T_z @ T_T_x @ T_R_x

    return T

# endregion


# region: Main
# This part only runs when you run this file directly,
# not when another script imports the functions above.
if __name__ == '__main__':

    p4, R04 = qarm_forward_kinematics(phiTest)

    # Round to 4 decimals so tiny values like 1e-17 show as 0
    # (adding 0.0 turns any -0.0 into 0.0)
    print('Joint angles (rad):')
    print(phiTest)
    print('End-effector position p4 (m):')
    print(np.round(p4, 4) + 0.0)
    print('End-effector rotation matrix R04:')
    print(np.round(R04, 4) + 0.0)
# endregion
