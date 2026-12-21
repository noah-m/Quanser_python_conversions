# SP4 L1 QArm Low-Level Control - Part 4: Non-Linear Effects (Hardware)

# See how gravity and the other joints change the shoulder's response, depending on the arm's pose.

# region: Python level imports
import time
import signal
import numpy as np

from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QCheckBox, QPushButton, QRadioButton, QButtonGroup
)
from PyQt6.QtCore import Qt, QTimer

from pal.utilities.scope import MultiScope
from pal.products.qarm import QArm
# endregion


# region: Scope constants
sampleRate = 30             # control steps per second
scopeRate = 30              # scope redraws per second
scopeBufferSize = 500
scopeTimeWindow = 20.0

phiLim = [-180, 180]        # joint angles (deg)
# endregion


# region: Scope setup
multiScope = MultiScope(
    rows=2,
    cols=2,
    title='Joint Control Performance',
    fps=scopeRate,
    bufferSize=scopeBufferSize
)

# One plot per joint, with the commanded angle in grey and the measured angle in colour
jointNames = ['Base', 'Shoulder', 'Elbow', 'Wrist']
jointColours = [[230, 40, 40], [240, 190, 0], [30, 170, 60], [30, 100, 230]]
for i in range(4):
    multiScope.addAxis(row=i // 2, col=i % 2, timeWindow=scopeTimeWindow,
                       yLabel=jointNames[i] + ' (deg)', yLim=phiLim)
    multiScope.axes[i].attachSignal(name='Cmd', color=[150, 150, 150])
    multiScope.axes[i].attachSignal(name='Measured', color=jointColours[i])
# endregion


# region: Experiment constants
hardware = 1                            # 1 for the real QArm

# Square wave for the shoulder
shoulderAmplitude = np.pi/6             # 30 degrees each way
shoulderFrequency = 0.1                 # one full cycle every 10 seconds

# Each case as the shoulder's middle angle and the elbow's angle
cases = {
    'Shoulder ±30°, arm stretched':      [0.0,     -np.pi/2],
    'Shoulder 15° to 75°, arm stretched': [np.pi/4, -np.pi/2],
    'Shoulder ±30°, arm bent':           [0.0,      0.0],
}

# Navigation moves the arm between two poses close to the table, spending 5 seconds at each
pointA = np.array([np.pi/4, np.pi/6, np.pi/6, 0.0])
pointB = np.array([-np.pi/4, np.pi/6, np.pi/6, 0.0])
navigationPeriod = 10.0

# Soft grip. The gripper closes until it is blocked, then holds with a small current so it never squeezes too hard.
stallCurrent = 0.35                     # gripper current that means the fingers are blocked (A)
stallSteps = 15                         # steps the current must stay that high, about half a second
holdCurrentMax = 0.3                    # when holding, ease off above this current (A)
holdCurrentMin = 0.1                    # when holding, squeeze a little more below this current (A)

ledColour = [0, 1, 0]                   # green
# endregion


# region: Main Loop

## Section A - Connect to the arm in position mode
myArm = QArm(hardware=hardware)

phiCmd = np.zeros(4, dtype=np.float64)          # commanded joint angles
gripper = {'cmd': 0.1, 'held': False, 'count': 0}  # command (0.1 open, 0.9 closed), holding or not, steps blocked
startTime = time.time()

## Section B - Control panel
app = QApplication.instance()
if app is None:
    app = QApplication([])


class ControlPanel(QWidget):
    '''The control panel window. Closing it ends the program.'''

    def __init__(self):
        super().__init__()
        self.stopped = False                # True after Stop, until a command is picked again
        self.holdPosition = np.zeros(4)
        self.cmdTime = time.time()          # when the current command was picked

    def closeEvent(self, event):
        app.quit()


panel = ControlPanel()
panel.setWindowTitle('QArm Control Panel (Position Mode)')
layout = QVBoxLayout()
panel.setLayout(layout)

titleLabel = QLabel('SP4 L1 QArm Low-Level Control - Part 4: Non-Linear Effects')
titleLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
titleLabel.setStyleSheet('font-size: 18px; font-weight: bold;')
layout.addWidget(titleLabel)

layout.addWidget(QLabel('Select a command. Stop holds the arm where it is.'))

# Command buttons, one at a time, starting at home
cmdGroup = QButtonGroup()
cmdNames = ['Home'] + list(cases) + ['Point A to Point B']
for n in range(len(cmdNames)):
    button = QRadioButton(cmdNames[n])
    cmdGroup.addButton(button, n)
    layout.addWidget(button)
cmdGroup.button(0).setChecked(True)

def cmd_picked(buttonId):
    panel.stopped = False
    stopButton.setText('Stop')
    stopButton.setStyleSheet('')
    panel.cmdTime = time.time()

cmdGroup.idClicked.connect(cmd_picked)

gripperBox = QCheckBox('Close gripper')
layout.addWidget(gripperBox)

# Stop holds the arm where it is until a command is picked again
def stop():
    panel.stopped = True
    stopButton.setText('Stopped, select a command to start again')
    stopButton.setStyleSheet('background-color: #d93030; color: white; font-weight: bold;')
    panel.holdPosition = np.array(myArm.measJointPosition[0:4])

stopButton = QPushButton('Stop')
stopButton.clicked.connect(stop)
layout.addWidget(stopButton)

panel.show()

## Section C - Control step, run 30 times a second
sampleTime = 1 / sampleRate
caseNames = list(cases)

def control_step():
    try:
        t = time.time() - startTime
        cmdT = time.time() - panel.cmdTime

        # Work out the commanded joint angles from the command buttons
        cmd = cmdGroup.checkedId()
        if cmd == 0:
            phiCmd[:] = 0.0

        elif cmd <= len(caseNames):
            # The shoulder follows a square wave around its middle angle, with the elbow held still
            middle, elbow = cases[caseNames[cmd - 1]]
            if np.sin(2*np.pi*shoulderFrequency*cmdT) >= 0:
                shoulder = middle + shoulderAmplitude
            else:
                shoulder = middle - shoulderAmplitude
            phiCmd[:] = [0.0, shoulder, elbow, 0.0]

        else:
            # Point A for the first half of each period, then Point B
            if cmdT % navigationPeriod < navigationPeriod/2:
                phiCmd[:] = pointA
            else:
                phiCmd[:] = pointB

        if panel.stopped:
            phiCmd[:] = panel.holdPosition

        # Close the gripper until it is blocked, then hold it where it stopped
        gripperCurrent = myArm.measJointCurrent[4]
        if not gripperBox.isChecked():
            gripper['cmd'] = 0.1
            gripper['held'] = False
            gripper['count'] = 0

        elif not gripper['held']:
            gripper['cmd'] = 0.9
            if gripperCurrent > stallCurrent:
                gripper['count'] = gripper['count'] + 1
            else:
                gripper['count'] = 0
            if gripper['count'] >= stallSteps:
                gripper['held'] = True
                gripper['cmd'] = myArm.measJointPosition[4]     # stop pushing past where the fingers are

        else:
            # Keep the holding current in a gentle range
            if gripperCurrent > holdCurrentMax:
                gripper['cmd'] = gripper['cmd'] - 0.01
            elif gripperCurrent < holdCurrentMin:
                gripper['cmd'] = gripper['cmd'] + 0.01
            gripper['cmd'] = np.clip(gripper['cmd'], 0.1, 0.9)

        # Send the commands and read the arm
        myArm.read_write_std(phiCMD=phiCmd, gprCMD=gripper['cmd'], baseLED=ledColour)

        # Update the scope, in degrees
        phi = np.array(myArm.measJointPosition[0:4])
        for i in range(4):
            multiScope.axes[i].sample(t, [np.degrees(phiCmd[i]), np.degrees(phi[i])])
        MultiScope.refreshAll()

    except Exception as error:
        print('Error in control step,', error)
        app.quit()

timer = QTimer()
timer.setTimerType(Qt.TimerType.PreciseTimer)     # without this, Windows slows the timer to about 21 steps a second
timer.timeout.connect(control_step)
timer.start(int(1000 * sampleTime))

# Pressing Ctrl+C in the terminal closes the program
def stop_program(signalNumber, frame):
    app.quit()

signal.signal(signal.SIGINT, stop_program)

## Section D - Run until the panel is closed, then shut down
try:
    app.exec()
finally:
    timer.stop()
    myArm.terminate()       # in position mode the arm holds its last position
    print('Received user terminate command.')
# endregion
