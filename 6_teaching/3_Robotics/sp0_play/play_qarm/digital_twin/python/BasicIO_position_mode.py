# QArm Basic I/O (Position Mode) - Digital Twin
#
# Drive the QArm in position mode from the keyboard and watch the joints on a
# live scope. Used to find each joint's positive direction and its limits,
# operate the gripper and the base LED, and check that the joints follow a
# square-wave command.
#
# Click the control panel first so it receives your key presses, then:
#   1, 2, 3, 4     select the base, shoulder, elbow or wrist
#   UP / DOWN      move the selected joint (hold the key)
#   Ctrl+C or closing the control panel stops the program.
# When it stops, a 3D plot shows where the end-effector went.

# region: Python level imports
import time
import signal
from threading import Thread
import numpy as np

from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QCheckBox, QSlider, QPushButton
)
from PyQt6.QtCore import Qt, QTimer

from pal.utilities.scope import MultiScope
from pal.products.qarm import QArm
from hal.products.qarm import QArmUtilities
from hal.content.qarm import PlotData
# endregion


# region: Scope constants
scopeFps = 30
scopeBufferSize = 500
scopeTimeWindow = 5.0

# Fixed Y-axis limits stop the plots zooming in on tiny values near zero
phiLim = [-3.2, 3.2]          # Joint angle limits (rad)
gripperLim = [0.0, 1.0]       # Gripper position (0 open, 1 closed)
tempLim = [15.0, 40.0]        # Motor temperature limits (°C)
# endregion


# region: Scope setup
multiScope = MultiScope(
    rows=2,
    cols=3,
    title='QArm Measurements',
    fps=scopeFps,
    bufferSize=scopeBufferSize
)

# Axis 0: Joint angles
multiScope.addAxis(row=0, col=0, timeWindow=scopeTimeWindow, yLabel='Phi (rad)', yLim=phiLim)
multiScope.axes[0].attachSignal(name='basePhi')
multiScope.axes[0].attachSignal(name='shoulderPhi')
multiScope.axes[0].attachSignal(name='elbowPhi')
multiScope.axes[0].attachSignal(name='wristPhi')

# Axis 1: Joint speeds
multiScope.addAxis(row=0, col=1, timeWindow=scopeTimeWindow, yLabel='Phi dot (rad/s)')
multiScope.axes[1].attachSignal(name='basePhiDot')
multiScope.axes[1].attachSignal(name='shoulderPhiDot')
multiScope.axes[1].attachSignal(name='elbowPhiDot')
multiScope.axes[1].attachSignal(name='wristPhiDot')

# Axis 2: Motor currents
multiScope.addAxis(row=0, col=2, timeWindow=scopeTimeWindow, yLabel='Current (A)')
multiScope.axes[2].attachSignal(name='baseCurrent')
multiScope.axes[2].attachSignal(name='shoulderCurrent')
multiScope.axes[2].attachSignal(name='elbowCurrent')
multiScope.axes[2].attachSignal(name='wristCurrent')

# Axis 3: Gripper position (measured)
multiScope.addAxis(row=1, col=0, timeWindow=scopeTimeWindow, yLabel='Gripper Position', yLim=gripperLim)
multiScope.axes[3].attachSignal(name='gripperPosition')

# Axis 4: PWM the built-in controllers are applying
multiScope.addAxis(row=1, col=1, timeWindow=scopeTimeWindow, yLabel='PWM')
multiScope.axes[4].attachSignal(name='basePWM')
multiScope.axes[4].attachSignal(name='shoulderPWM')
multiScope.axes[4].attachSignal(name='elbowPWM')
multiScope.axes[4].attachSignal(name='wristPWM')

# Axis 5: Motor temperatures
multiScope.addAxis(row=1, col=2, timeWindow=scopeTimeWindow, yLabel='Temperature (°C)', yLim=tempLim)
multiScope.axes[5].attachSignal(name='baseTemp')
multiScope.axes[5].attachSignal(name='shoulderTemp')
multiScope.axes[5].attachSignal(name='elbowTemp')
multiScope.axes[5].attachSignal(name='wristTemp')
# endregion


# region: Experiment constants
hardwareMode = 0            # 0 for the digital twin, 1 for the real QArm
readMode = 0                # 0 for immediate I/O, 1 for task-based I/O

jointSpeed = 30 * np.pi/180 # how fast a joint moves while UP or DOWN is held (rad/s)

# Oscillation, as in Quanser's Simulink model: a square wave that steps
# between +22.5 and -22.5 degrees around the joint's jog position
oscAmplitude = np.pi/8      # 22.5 degrees
oscFrequency = 0.25         # Hz (one full cycle every 4 s)

scopeSampleInterval = 0.02  # how often the scope is sampled (50 Hz)

# Base LED colours, as [red, green, blue] from 0 to 1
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
myArm = QArm(hardware=hardwareMode, readMode=readMode)
armMath = QArmUtilities()

# Start the commands from where the arm is now, so it doesn't jump
myArm.read_std()
jogPosition = np.array(myArm.measJointPosition[0:4])
jogPosition = np.clip(jogPosition, QArm.LIMITS_MIN, QArm.LIMITS_MAX)

phiCmd = np.copy(jogPosition)   # what is sent to the arm each step
selectedJoint = 0               # 0 base, 1 shoulder, 2 elbow, 3 wrist
heldKeys = set()                # keys currently held down
ledColour = list(ledColours['Green'])
oscStartTime = [None, None, None, None]   # when each joint started oscillating
poseData = []                   # end-effector positions, for the 3D plot

## Section B - Sample the arm for the scope in the background
KILL_THREAD = False

def scope_loop():
    t0 = time.time()
    while not KILL_THREAD:
        t = time.time() - t0
        multiScope.axes[0].sample(t, np.array(myArm.measJointPosition[0:4]))
        multiScope.axes[1].sample(t, np.array(myArm.measJointSpeed[0:4]))
        multiScope.axes[2].sample(t, np.array(myArm.measJointCurrent[0:4]))
        multiScope.axes[3].sample(t, myArm.measJointPosition[4])
        multiScope.axes[4].sample(t, np.array(myArm.measJointPWM[0:4]))
        multiScope.axes[5].sample(t, np.array(myArm.measJointTemperature[0:4]))
        time.sleep(scopeSampleInterval)

thread = Thread(target=scope_loop, daemon=True)
thread.start()

## Section C - Control panel
app = QApplication.instance()
if app is None:
    app = QApplication([])

jointNames = ['Base', 'Shoulder', 'Elbow', 'Wrist']
jointKeys = [Qt.Key.Key_1, Qt.Key.Key_2, Qt.Key.Key_3, Qt.Key.Key_4]


class ControlPanel(QWidget):
    '''Keeps track of which keys are held down while this window is selected.'''

    def keyPressEvent(self, event):
        global selectedJoint
        if event.isAutoRepeat():
            return
        if event.key() in jointKeys:
            selectedJoint = jointKeys.index(event.key())
        heldKeys.add(event.key())

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        heldKeys.discard(event.key())

    def focusOutEvent(self, event):
        # If the window loses focus, a held key would never be released
        heldKeys.clear()

    def closeEvent(self, event):
        app.quit()


panel = ControlPanel()
panel.setWindowTitle('QArm Control Panel (Position Mode)')
panel.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
layout = QVBoxLayout()
panel.setLayout(layout)

helpLabel = QLabel(
    'Click here first. Keys 1-4 select a joint, '
    'hold UP / DOWN to move it.'
)
helpLabel.setWordWrap(True)
layout.addWidget(helpLabel)

# One row per joint: its command, and a box to make it oscillate
jointLabels = []
oscBoxes = []
for i in range(4):
    row = QHBoxLayout()
    label = QLabel()
    label.setTextFormat(Qt.TextFormat.RichText)   # so the selection marker can be bold
    label.setMinimumWidth(260)
    row.addWidget(label)
    box = QCheckBox('Oscillate')
    box.setFocusPolicy(Qt.FocusPolicy.NoFocus)   # keep key presses on the panel
    row.addWidget(box)
    layout.addLayout(row)
    jointLabels.append(label)
    oscBoxes.append(box)

# Gripper slider, 0 (open) to 100 (closed)
gripRow = QHBoxLayout()
gripRow.addWidget(QLabel('Gripper:'))
gripperSlider = QSlider(Qt.Orientation.Horizontal)
gripperSlider.setRange(0, 100)
gripperSlider.setFocusPolicy(Qt.FocusPolicy.NoFocus)
gripRow.addWidget(gripperSlider)
layout.addLayout(gripRow)

# Base LED colour buttons
def set_led(colour):
    ledColour[0:3] = colour

# Six buttons in two rows of three
ledRow = QHBoxLayout()
ledRow.addWidget(QLabel('Base LED:'))
ledGrid = QGridLayout()
position = 0
for name in ledColours:
    button = QPushButton(name)
    button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
    # (c=... makes each button remember its own colour)
    button.clicked.connect(lambda checked, c=ledColours[name]: set_led(c))
    ledGrid.addWidget(button, position // 3, position % 3)   # row, column
    position = position + 1
ledRow.addLayout(ledGrid)
layout.addLayout(ledRow)

panel.show()
panel.activateWindow()

## Section D - Control step, run 30 times a second
lastTime = time.time()

def control_step():
    global lastTime
    try:
        now = time.time()
        dt = now - lastTime
        lastTime = now

        # Move the selected joint while UP or DOWN is held, within its limits
        if Qt.Key.Key_Up in heldKeys:
            jogPosition[selectedJoint] += jointSpeed * dt
        elif Qt.Key.Key_Down in heldKeys:
            jogPosition[selectedJoint] -= jointSpeed * dt
        jogPosition[:] = np.clip(jogPosition, QArm.LIMITS_MIN, QArm.LIMITS_MAX)

        # Each joint either holds its jog position or oscillates around it.
        # The square wave is +amplitude for the first half of each cycle and
        # -amplitude for the second half, counted from when the box is ticked.
        for i in range(4):
            if oscBoxes[i].isChecked():
                if oscStartTime[i] is None:
                    oscStartTime[i] = now
                tOsc = now - oscStartTime[i]
                if np.sin(2*np.pi*oscFrequency*tOsc) >= 0:
                    phiCmd[i] = jogPosition[i] + oscAmplitude
                else:
                    phiCmd[i] = jogPosition[i] - oscAmplitude
            else:
                oscStartTime[i] = None
                phiCmd[i] = jogPosition[i]

        gripperCmd = gripperSlider.value() / 100.0

        # Send the commands and read the arm
        myArm.read_write_std(phiCMD=phiCmd, gprCMD=gripperCmd, baseLED=ledColour)

        # Record where the end-effector is, for the plot at the end
        p4, R04 = armMath.forward_kinematics(np.array(myArm.measJointPosition[0:4]))
        poseData.append(p4)

        # Update the labels
        for i in range(4):
            if i == selectedJoint:
                marker = '<b>&gt;</b>'          # a bold > marks the selected joint
            else:
                marker = '&nbsp;&nbsp;'         # two spaces keep the rows lined up
            jointLabels[i].setText(
                f'{marker} {i+1} {jointNames[i]}: {phiCmd[i]:+.3f} rad '
                f'({np.degrees(phiCmd[i]):+.1f}°)'
            )

        MultiScope.refreshAll()

    except Exception as error:
        # Stop cleanly instead of carrying on with a half-run step
        print('Error in control step:', error)
        app.quit()

timer = QTimer()
timer.timeout.connect(control_step)
timer.start(int(1000 / scopeFps))

# Ctrl+C in the terminal stops the program
signal.signal(signal.SIGINT, lambda *args: app.quit())

try:
    app.exec()
finally:
    ## Section E - Shut down, then plot
    KILL_THREAD = True
    timer.stop()
    myArm.terminate()   # in position mode the arm holds its last position
    print('Shut down.')

    plotter = PlotData()
    plotter.plot3D1Curve(poseData)
# endregion
