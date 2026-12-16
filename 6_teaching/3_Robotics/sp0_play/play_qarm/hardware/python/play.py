#-----------------------------------------------------------------------------#
#------------------Skills Progression 0 - Play--------------------------------#
#-----------------------------------------------------------------------------#
#---------------------------Lab 0 - QArm--------------------------------------#
#-----------------------------------------------------------------------------#

# QArm version of Quanser's QArm Mini sp0 play.py.
#
# Keys:
#   1, 2, 3, 4     select the base, shoulder, elbow or wrist
#   UP / DOWN      move the selected joint (hold the key)
#   SPACE (hold)   record the end-effector position
#   Ctrl+C         stop, then plot and save the recorded data
#
# Set hardware below: 1 for the real arm, 0 for the digital twin.

# imports
import numpy as np
from pal.products.qarm import QArm
from hal.products.qarm import QArmUtilities
from hal.content.qarm import QArmKeyboardNavigator, DataIO, PlotData
from pal.utilities.keyboard import QKeyboard
from pal.utilities.timing import QTimer

## Section A - Setup
hardware   = 1                  # 1 for the real arm, 0 for the digital twin
jointSpeed = 30 * np.pi/180     # how fast a joint moves while a key is held (rad/s)

poseData, jointData, timeData = [], [], []
kbd       = QKeyboard()
myArm     = QArm(hardware=hardware)
myArmMath = QArmUtilities()
timer     = QTimer(sampleRate=30.0, totalTime=300.0)

# Start from wherever the arm is now, so it doesn't jump to home
myArm.read_std()
startPose = np.array(myArm.measJointPosition[0:4])
kbdNav    = QArmKeyboardNavigator(keyboard=kbd, initialPose=startPose)

try:
    # main loop
    while timer.check():
        kbd.update()

        ## Section B - Turn key presses into joint commands
        phiCmd = kbdNav.move_joints_with_keyboard(timer.get_sample_time(), speed=jointSpeed)

        ## Section C - QArm hardware I/O
        myArm.read_write_std(phiCMD=phiCmd, baseLED=[0, 1, 0])

        ## Section D - Record data for plotting
        # (np.array makes a copy, so later reads don't change recorded points)
        phi = np.array(myArm.measJointPosition[0:4])
        pose, rotationMatrix = myArmMath.forward_kinematics(phi)

        if kbd.states[kbd.K_SPACE]:
            poseData.append(pose)
            jointData.append(phi)
            timeData.append(timer.get_current_time())

        timer.sleep()

except KeyboardInterrupt:
    print('Received user terminate command.')

finally:
    # Stop the arm first, so the plots can stay open as long as you like.
    # In position mode the arm holds its last position.
    myArm.terminate()

    # Section E - Plot data
    plotter = PlotData()
    plotter.plot3D1Curve(poseData)
    plotter.plot2DJointCurves(jointData, timeData)

    # Section F - Save data
    dataHandler = DataIO(filename='end_effector_data.csv')
    dataHandler.write(poseData, mode='end-effector-pose')
