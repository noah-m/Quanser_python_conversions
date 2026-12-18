# QArm Basic I/O - PWM Mode (Virtual QArm)

# Send PWM commands to each joint of the virtual QArm and watch the result on a live scope.

# region: Python level imports
import time
import signal
import numpy as np

from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QDoubleSpinBox, QSlider, QPushButton
)
from PyQt6.QtCore import Qt, QTimer

from pal.utilities.scope import MultiScope
from pal.products.qarm import QArm
# endregion


# region: Scope constants
sampleRate = 30             # control steps per second
scopeBufferSize = 500
scopeTimeWindow = 5.0

# Fixed y-axis limits stop the plots zooming in on tiny values near zero
phiLim = [-3.2, 3.2]        # joint angles (rad)
gripperLim = [0.0, 1.0]     # gripper position, 0 is open and 1 is closed
pwmLim = [-1.0, 1.0]        # PWM duty cycle
tempLim = [15.0, 40.0]      # motor temperatures (°C)
# endregion


# region: Scope setup
multiScope = MultiScope(
    rows=3,
    cols=2,
    title='QArm Measurements (PWM Mode)',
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

# PWM
multiScope.addAxis(row=2, col=0, timeWindow=scopeTimeWindow, yLabel='PWM', yLim=pwmLim)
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
hardware = 0                # 1 for the real QArm, 0 for the digital twin
pwmStep = 0.1               # each click of a PWM box's arrows changes it by 10%

# Base LED colours as [red, green, blue], each from 0 to 1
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

## Section A - Connect to the arm with all four joints in PWM mode
myArm = QArm(hardware=hardware, jointMode=1)
pwmCmd = np.zeros(4, dtype=np.float64)
startTime = time.time()

## Section B - Control panel
app = QApplication.instance()
if app is None:
    app = QApplication([])

jointNames = ['Base', 'Shoulder', 'Elbow', 'Wrist']
jointKeys = [Qt.Key.Key_1, Qt.Key.Key_2, Qt.Key.Key_3, Qt.Key.Key_4]


class ControlPanel(QWidget):
    '''A window where keys 1 to 4 select a joint and UP or DOWN change its PWM.'''

    def __init__(self):
        super().__init__()
        self.selectedJoint = 0

    def keyPressEvent(self, event):
        if event.key() in jointKeys:
            self.selectedJoint = jointKeys.index(event.key())
        elif event.key() == Qt.Key.Key_Up:
            pwmBoxes[self.selectedJoint].stepUp()
        elif event.key() == Qt.Key.Key_Down:
            pwmBoxes[self.selectedJoint].stepDown()

    def closeEvent(self, event):
        app.quit()


panel = ControlPanel()
panel.setWindowTitle('QArm Control Panel (PWM Mode)')
panel.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
layout = QVBoxLayout()
panel.setLayout(layout)

titleLabel = QLabel('SP0 QArm Play - PWM Mode (Virtual)')
titleLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
titleLabel.setStyleSheet('font-size: 18px; font-weight: bold;')
layout.addWidget(titleLabel)

layout.addWidget(QLabel('Keys 1 to 4 select a joint, UP or DOWN change its PWM by 0.1.\n'
                        'You can also type a value in a box, then click back on the panel.'))

# A row for each joint, with its name and its PWM box
jointLabels = []
pwmBoxes = []
for i in range(4):
    row = QHBoxLayout()

    label = QLabel()
    label.setTextFormat(Qt.TextFormat.RichText)     # lets the selected joint's marker be bold
    label.setMinimumWidth(120)
    row.addWidget(label)
    jointLabels.append(label)

    box = QDoubleSpinBox()
    box.setFocusPolicy(Qt.FocusPolicy.ClickFocus)   # arrow keys stay with the panel unless a box is clicked
    box.setRange(-1.0, 1.0)
    box.setSingleStep(pwmStep)
    box.setDecimals(2)
    row.addWidget(box)
    pwmBoxes.append(box)

    layout.addLayout(row)

# Button to set every joint back to 0 PWM
def zero_all():
    for box in pwmBoxes:
        box.setValue(0.0)

zeroAllButton = QPushButton('All joints to 0 PWM')
zeroAllButton.setFocusPolicy(Qt.FocusPolicy.NoFocus)
zeroAllButton.clicked.connect(zero_all)
layout.addWidget(zeroAllButton)

# Gripper slider from 0 (open) to 100 (closed)
gripperRow = QHBoxLayout()
gripperRow.addWidget(QLabel('Gripper'))
gripperSlider = QSlider(Qt.Orientation.Horizontal)
gripperSlider.setRange(0, 100)
gripperSlider.setFocusPolicy(Qt.FocusPolicy.NoFocus)
gripperRow.addWidget(gripperSlider)
layout.addLayout(gripperRow)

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

        for i in range(4):
            pwmCmd[i] = pwmBoxes[i].value()

        gripperCmd = gripperSlider.value() / 100

        for button in ledButtons:
            if button.isChecked():
                ledColour = ledColours[button.text()]

        # Send the commands and read the arm
        myArm.read_write_pwm(pwmCMD=pwmCmd, gprCMD=gripperCmd, baseLED=ledColour)

        # Update the scope (np.array takes a copy of the latest readings)
        multiScope.axes[0].sample(t, np.array(myArm.measJointPosition[0:4]))
        multiScope.axes[1].sample(t, np.array(myArm.measJointSpeed[0:4]))
        multiScope.axes[2].sample(t, np.array(myArm.measJointCurrent[0:4]))
        multiScope.axes[3].sample(t, myArm.measJointPosition[4])
        multiScope.axes[4].sample(t, np.array(myArm.measJointPWM[0:4]))
        multiScope.axes[5].sample(t, np.array(myArm.measJointTemperature[0:4]))
        MultiScope.refreshAll()

        # Show each joint's name, with a bold > next to the selected one
        for i in range(4):
            if i == panel.selectedJoint:
                marker = '<b>&gt;</b>'
            else:
                marker = '&nbsp;&nbsp;'
            jointLabels[i].setText(f'{marker} {i+1} {jointNames[i]}')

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

## Section D - Run until the panel is closed, then shut down with 0 PWM
try:
    app.exec()
finally:
    timer.stop()
    myArm.read_write_pwm(pwmCMD=np.zeros(4), baseLED=[1, 0, 0])
    myArm.terminate()
    print('Received user terminate command.')
# endregion
