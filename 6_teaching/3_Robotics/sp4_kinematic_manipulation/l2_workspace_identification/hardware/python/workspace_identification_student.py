#-----------------------------------------------------------------------------#
#------------------Skills Progression 4 - Kinematic Manipulation--------------#
#-----------------------------------------------------------------------------#
#-----------Lab 2 - Workspace Identification - QArm Hardware------------------#
#-----------------------------------------------------------------------------#

# Move the QArm by hand and record where the end-effector goes. The recorded
# points show the arm's workspace.
#
# The joints run in PWM mode with a command of 0, so the motors don't push
# back. You will feel some resistance from the motors (back-emf), which damps
# the motion and makes the arm safe to move by hand.
#
# Everything is recorded from start to stop, so both hands stay on the arm.
# Press Ctrl+C in the terminal to stop, then plot and save the data.

# region: Python level imports
import numpy as np
from pal.products.qarm import QArm
from hal.content.qarm import DataIO, PlotData
from pal.utilities.timing import QTimer
from forward_kinematics_student import qarm_forward_kinematics
# endregion


# region: Experiment constants
sampleRate = 30.0       # loop rate (Hz)
runTime    = 300.0      # the script stops by itself after this many seconds

# The script stops if any joint moves faster than this (rad/s),
# the same check as Quanser's Simulink model
maxJointSpeed = np.pi
# endregion


# region: Main Loop

## Section A - Setup
poseData, timeData = [], []

# jointMode=1 puts all four joints in PWM mode
myArm   = QArm(hardware=1, jointMode=1)
timer   = QTimer(sampleRate=sampleRate, totalTime=runTime)
zeroPWM = np.zeros(4, dtype=np.float64)

try:
    while timer.check():

        ## Section B - Send 0 PWM and read the joint angles
        myArm.read_write_pwm(pwmCMD=zeroPWM, baseLED=[0, 1, 0])

        # (np.array makes a copy, so later reads don't change recorded points)
        phi    = np.array(myArm.measJointPosition[0:4])
        phiDot = np.array(myArm.measJointSpeed[0:4])

        ## Section C - Stop if a joint is moving too fast
        if np.max(np.abs(phiDot)) > maxJointSpeed:
            print('A joint moved faster than', maxJointSpeed, 'rad/s. Stopping.')
            break

        ## Section D - Find the end-effector position and record it
        p4, R04 = qarm_forward_kinematics(phi)

        poseData.append(p4)
        timeData.append(timer.get_current_time())

        timer.sleep()

except KeyboardInterrupt:
    print('Received user terminate command.')

finally:
    # Stop the arm first, so the plots can stay open as long as you like
    myArm.terminate()

    ## Section E - Plot the data
    plotter = PlotData()
    plotter.plot3D1Curve(poseData)
    plotter.plot2DPositionCurves(poseData, timeData)

    ## Section F - Save the data
    dataHandler = DataIO(filename='end_effector_data.csv')
    dataHandler.write(poseData, mode='end-effector-pose')
# endregion
