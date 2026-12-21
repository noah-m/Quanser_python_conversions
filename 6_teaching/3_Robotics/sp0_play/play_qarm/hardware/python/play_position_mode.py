# QArm Play - Position Mode (Hardware)

# Move the QArm's joints with the keyboard and watch them on a live scope.

# region: Python level imports
import time
import signal
import numpy as np

from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QCheckBox, QPushButton
)
from PyQt6.QtCore import Qt, QTimer

from pal.utilities.scope import MultiScope
from pal.products.qarm import QArm
from hal.products.qarm import QArmUtilities
from hal.content.qarm import PlotData
# endregion


# region: Scope constants
sampleRate = 30             # control steps per second
scopeBufferSize = 500
scopeTimeWindow = 5.0

# Fixed y-axis limits stop the plots zooming in on tiny values near zero
phiLim = [-3.2, 3.2]        # joint angles (rad)
gripperLim = [0.0, 1.0]     # gripper position, 0 is open and 1 is closed
tempLim = [15.0, 40.0]      # motor temperatures (°C)
# endregion


# region: Scope setup
multiScope = MultiScope(
    rows=3,
    cols=2,
    title='QArm Measurements',
    fps=sampleRate,
    bufferSize=scopeBufferSize
)

# Joint angles
multiScope.addAxis(row=0, col=0, timeWindow=scopeTimeWindow, yLabel='Phi (rad)', yLim=phiLim)
multiScope.axes[0].attachSignal(name='basePhi')
multiScope.axes[0].attachSignal(name='shoulderPhi')
multiScope.axes[0].attachSignal(name='elbowPhi')
multiScope.axes[0].attachSignal(name='wristPhi')

# Joint speeds
multiScope.addAxis(row=0, col=1, timeWindow=scopeTimeWindow, yLabel='Phi dot (rad/s)')
multiScope.axes[1].attachSignal(name='basePhiDot')
multiScope.axes[1].attachSignal(name='shoulderPhiDot')
multiScope.axes[1].attachSignal(name='elbowPhiDot')
multiScope.axes[1].attachSignal(name='wristPhiDot')

# Motor currents
multiScope.addAxis(row=1, col=0, timeWindow=scopeTimeWindow, yLabel='Current (A)')
multiScope.axes[2].attachSignal(name='baseCurrent')
multiScope.axes[2].attachSignal(name='shoulderCurrent')
multiScope.axes[2].attachSignal(name='elbowCurrent')
multiScope.axes[2].attachSignal(name='wristCurrent')

# Measured gripper position
multiScope.addAxis(row=1, col=1, timeWindow=scopeTimeWindow, yLabel='Gripper Position', yLim=gripperLim)
multiScope.axes[3].attachSignal(name='gripperPosition')

# PWM applied by the built-in position controllers
multiScope.addAxis(row=2, col=0, timeWindow=scopeTimeWindow, yLabel='PWM')
multiScope.axes[4].attachSignal(name='basePWM')
multiScope.axes[4].attachSignal(name='shoulderPWM')
multiScope.axes[4].attachSignal(name='elbowPWM')
multiScope.axes[4].attachSignal(name='wristPWM')

# Motor temperatures
multiScope.addAxis(row=2, col=1, timeWindow=scopeTimeWindow, yLabel='Temperature (°C)', yLim=tempLim)
multiScope.axes[5].attachSignal(name='baseTemp')
multiScope.axes[5].attachSignal(name='shoulderTemp')
multiScope.axes[5].attachSignal(name='elbowTemp')
multiScope.axes[5].attachSignal(name='wristTemp')
# endregion


# region: Experiment constants
hardware = 1                    # 1 for the real QArm, 0 for the digital twin

jointSpeed = 30 * np.pi/180     # how fast a joint moves while UP or DOWN is held (rad/s)

# Square wave for the joints that oscillate
oscAmplitude = np.pi/8          # 22.5 degrees each way
oscFrequency = 0.125            # one full cycle every 8 seconds

# Base LED colours as [red, green, blue], each from 0 to 1
# Soft grip. The gripper closes until its motor draws this much current, so it never squeezes too hard.
gripCurrent = 0.25                      # A
gripGain = 10                           # how fast the gripper closes in on that current

ledColours = {
    'Red':    [1, 0, 0],
    'Green':  [0, 1, 0],
    'Blue':   [0, 0, 1],
    'Yellow': [1, 1, 0],
    'White':  [1, 1, 1],
    'Off':    [0, 0, 0],
}
# endregion


# region: Main Loop

## Section A - Connect to the arm
myArm = QArm(hardware=hardware)
myArmMath = QArmUtilities()

jogPosition = np.zeros(4, dtype=np.float64)     # start at the home pose
phiCmd = np.zeros(4, dtype=np.float64)          # joint angles sent each step
poseData = []                                   # end-effector positions for the 3D plot
gripper = {'cmd': 0.1}                          # gripper command, 0.1 is open and 0.9 is closed
startTime = time.time()

## Section B - Control panel
app = QApplication.instance()
if app is None:
    app = QApplication([])

jointNames = ['Base', 'Shoulder', 'Elbow', 'Wrist']
jointKeys = [Qt.Key.Key_1, Qt.Key.Key_2, Qt.Key.Key_3, Qt.Key.Key_4]


class ControlPanel(QWidget):
    '''A window that remembers which keys are being held down.'''

    def __init__(self):
        super().__init__()
        self.heldKeys = set()
        self.selectedJoint = 0

    def keyPressEvent(self, event):
        # Holding a key also sends repeated presses, so ignore those
        if event.isAutoRepeat():
            return
        if event.key() in jointKeys:
            self.selectedJoint = jointKeys.index(event.key())
        self.heldKeys.add(event.key())

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        self.heldKeys.discard(event.key())

    def focusOutEvent(self, event):
        # Once another window is selected we can't see keys being released
        self.heldKeys.clear()

    def closeEvent(self, event):
        app.quit()


panel = ControlPanel()
panel.setWindowTitle('QArm Control Panel (Position Mode)')
panel.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
layout = QVBoxLayout()
panel.setLayout(layout)

titleLabel = QLabel('SP0 QArm Play - Position Mode')
titleLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
titleLabel.setStyleSheet('font-size: 18px; font-weight: bold;')
layout.addWidget(titleLabel)

layout.addWidget(QLabel('Keys 1 to 4 select a joint, hold UP or DOWN to move it.'))

# A row for each joint, with its angle and an oscillate box
jointLabels = []
oscBoxes = []
for i in range(4):
    row = QHBoxLayout()

    label = QLabel()
    label.setTextFormat(Qt.TextFormat.RichText)     # lets the selected joint's marker be bold
    label.setMinimumWidth(260)
    row.addWidget(label)
    jointLabels.append(label)

    box = QCheckBox('Oscillate')
    box.setFocusPolicy(Qt.FocusPolicy.NoFocus)      # so key presses stay with the panel
    row.addWidget(box)
    oscBoxes.append(box)

    layout.addLayout(row)

# Button to send every joint back to 0
def zero_all():
    jogPosition[:] = 0.0

zeroAllButton = QPushButton('All joints to 0')
zeroAllButton.setFocusPolicy(Qt.FocusPolicy.NoFocus)
zeroAllButton.clicked.connect(zero_all)
layout.addWidget(zeroAllButton)

gripperBox = QCheckBox('Close gripper')
gripperBox.setFocusPolicy(Qt.FocusPolicy.NoFocus)  # so key presses stay with the panel
layout.addWidget(gripperBox)

# Base LED buttons in two rows of three. Only one can be on at a time.
ledRow = QHBoxLayout()
ledRow.addWidget(QLabel('Base LED'))
ledGrid = QGridLayout()
ledButtons = []
n = 0
for name in ledColours:
    button = QPushButton(name)
    button.setCheckable(True)
    button.setAutoExclusive(True)
    button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
    ledGrid.addWidget(button, n // 3, n % 3)        # row, column
    ledButtons.append(button)
    n = n + 1
ledButtons[1].setChecked(True)                      # start green
ledRow.addLayout(ledGrid)
layout.addLayout(ledRow)

panel.show()
panel.activateWindow()

## Section C - Control step, run 30 times a second
sampleTime = 1 / sampleRate

def control_step():
    try:
        t = time.time() - startTime

        # Move the selected joint while UP or DOWN is held, within its limits
        joint = panel.selectedJoint
        if Qt.Key.Key_Up in panel.heldKeys:
            jogPosition[joint] = jogPosition[joint] + jointSpeed * sampleTime
        elif Qt.Key.Key_Down in panel.heldKeys:
            jogPosition[joint] = jogPosition[joint] - jointSpeed * sampleTime
        jogPosition[:] = np.clip(jogPosition, QArm.LIMITS_MIN, QArm.LIMITS_MAX)

        # One square wave, shared by every joint that oscillates
        if np.sin(2*np.pi*oscFrequency*t) >= 0:
            squareWave = oscAmplitude
        else:
            squareWave = -oscAmplitude

        for i in range(4):
            if oscBoxes[i].isChecked():
                phiCmd[i] = jogPosition[i] + squareWave
            else:
                phiCmd[i] = jogPosition[i]

        # Close the gripper a little more each step until its current reaches gripCurrent
        if gripperBox.isChecked():
            gripperCurrent = myArm.measJointCurrent[4]
            gripper['cmd'] = gripper['cmd'] + gripGain*(gripCurrent - gripperCurrent)*sampleTime
            gripper['cmd'] = np.clip(gripper['cmd'], 0.1, 0.9)
        else:
            gripper['cmd'] = 0.1

        for button in ledButtons:
            if button.isChecked():
                ledColour = ledColours[button.text()]

        # Send the commands and read the arm
        myArm.read_write_std(phiCMD=phiCmd, gprCMD=gripper['cmd'], baseLED=ledColour)

        # Update the scope (np.array takes a copy of the latest readings)
        multiScope.axes[0].sample(t, np.array(myArm.measJointPosition[0:4]))
        multiScope.axes[1].sample(t, np.array(myArm.measJointSpeed[0:4]))
        multiScope.axes[2].sample(t, np.array(myArm.measJointCurrent[0:4]))
        multiScope.axes[3].sample(t, myArm.measJointPosition[4])
        multiScope.axes[4].sample(t, np.array(myArm.measJointPWM[0:4]))
        multiScope.axes[5].sample(t, np.array(myArm.measJointTemperature[0:4]))
        MultiScope.refreshAll()

        # Record where the end-effector is
        p4, R04 = myArmMath.forward_kinematics(np.array(myArm.measJointPosition[0:4]))
        poseData.append(p4)

        # Show each joint's angle, with a bold > next to the selected one
        for i in range(4):
            if i == panel.selectedJoint:
                marker = '<b>&gt;</b>'
            else:
                marker = '&nbsp;&nbsp;'
            jointLabels[i].setText(
                f'{marker} {i+1} {jointNames[i]} {phiCmd[i]:+.3f} rad '
                f'({np.degrees(phiCmd[i]):+.1f}°)'
            )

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

    plotter = PlotData()
    plotter.plot3D1Curve(poseData)
# endregion
