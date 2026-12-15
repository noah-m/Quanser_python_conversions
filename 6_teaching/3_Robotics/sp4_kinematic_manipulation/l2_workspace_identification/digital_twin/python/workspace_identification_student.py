#-----------------------------------------------------------------------------#
#------------------Skills Progression 4 - Kinematic Manipulation--------------#
#-----------------------------------------------------------------------------#
#-----------Lab 2 - Workspace Identification - Virtual QArm-------------------#
#-----------------------------------------------------------------------------#

# Drive the virtual QArm one joint at a time with the keyboard and record
# where the end-effector goes. The recorded points show the arm's workspace.
#
# Keys:
#   1, 2, 3, 4     select the base, shoulder, elbow or wrist
#   UP / DOWN      move the selected joint
#   SPACE (hold)   record the end-effector position
#   Ctrl+C         stop, then plot and save the recorded data

# region: Python level imports
import numpy as np
from pal.products.qarm import QArm
from hal.content.qarm import QArmKeyboardNavigator, DataIO, PlotData
from pal.utilities.keyboard import QKeyboard
from pal.utilities.timing import QTimer
from forward_kinematics_student import qarm_forward_kinematics
# endregion


# region: Experiment constants
sampleRate = 30.0       # loop rate (Hz)
runTime    = 300.0      # the script stops by itself after this many seconds

# How fast the selected joint moves while an arrow key is held (rad/s)
# Complete this line: set the speed to 30 degrees per second, in rad/s
jointSpeed = 0
# endregion


# region: Main Loop

## Section A - Setup
poseData, timeData = [], []
kbd     = QKeyboard()
myArm   = QArm(hardware=0)
kbdNav  = QArmKeyboardNavigator(keyboard=kbd, initialPose=QArm.HOME_POSE)
timer   = QTimer(sampleRate=sampleRate, totalTime=runTime)

try:
    while timer.check():
        kbd.update()

        ## Section B - Turn key presses into joint commands
        phiCmd = kbdNav.move_joints_with_keyboard(timer.get_sample_time(),
                                                  speed=jointSpeed)

        ## Section C - Send the commands and read the joint angles
        myArm.read_write_std(phiCMD=phiCmd, baseLED=[0, 1, 0])
        # (np.array makes a copy, so later reads don't change recorded points)
        phi = np.array(myArm.measJointPosition[0:4])

        ## Section D - Find the end-effector position and record it
        p4, R04 = qarm_forward_kinematics(phi)

        if kbd.states[kbd.K_SPACE]:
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
