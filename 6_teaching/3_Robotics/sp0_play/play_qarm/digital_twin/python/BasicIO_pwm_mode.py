# QArm Basic I/O (PWM Mode) - Digital Twin
#
# Send PWM (voltage) commands straight to each joint of the virtual QArm and
# watch the result on a live scope. With 0 PWM nothing holds the arm up, so it
# slowly falls. Used to check each joint's positive direction in PWM mode and
# to see how hard it is to hold a pose without a controller.
#
# PWM runs from -1 to +1 (-12 V to +12 V). The -/+ buttons apply 10% (0.1),
# as in Quanser's Simulink model; the boxes take any value for the
# "hold the home pose" step.
# Ctrl+C or closing the control panel stops the program.

# region: Python level imports
import time
import signal
from threading import Thread
import numpy as np

from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QLineEdit, QSlider, QPushButton
)
from PyQt6.QtCore import Qt, QTimer

from pal.utilities.scope import MultiScope
from pal.products.qarm import QArm
# endregion


# region: Scope constants
scopeFps = 30
scopeBufferSize = 500
scopeTimeWindow = 5.0

# Fixed Y-axis limits stop the plots zooming in on tiny values near zero
phiLim = [-3.2, 3.2]          # Joint angle limits (rad)
gripperLim = [0.0, 1.0]       # Gripper position (0 open, 1 closed)
pwmLim = [-1.0, 1.0]          # PWM duty cycle
tempLim = [15.0, 40.0]        # Motor temperature limits (°C)
# endregion


# region: Scope setup
multiScope = MultiScope(
    rows=2,
    cols=3,
    title='QArm Measurements (PWM Mode)',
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

# Axis 4: PWM
multiScope.addAxis(row=1, col=1, timeWindow=scopeTimeWindow, yLabel='PWM', yLim=pwmLim)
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
jointMode = 1               # 1 puts all four joints in PWM mode

testPWM = 0.1               # what the -/+ buttons apply (10%)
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

## Section A - Connect to the arm in PWM mode, with 0 PWM
myArm = QArm(hardware=hardwareMode, readMode=readMode, jointMode=jointMode)
zeroPWM = np.zeros(4, dtype=np.float64)
pwmCmd = np.zeros(4, dtype=np.float64)
ledColour = list(ledColours['Green'])
myArm.read_write_pwm(pwmCMD=zeroPWM, baseLED=ledColour)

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


class ControlPanel(QWidget):
    def closeEvent(self, event):
        app.quit()


panel = ControlPanel()
panel.setWindowTitle('QArm Control Panel (PWM Mode)')
layout = QVBoxLayout()
panel.setLayout(layout)

helpLabel = QLabel('PWM for each joint, from -1 to +1. The buttons apply -10%, 0 or +10%.')
helpLabel.setWordWrap(True)
layout.addWidget(helpLabel)

jointNames = ['Base', 'Shoulder', 'Elbow', 'Wrist']
pwmBoxes = []

for i in range(4):
    row = QHBoxLayout()
    row.addWidget(QLabel(f'{i+1} {jointNames[i]}:'))

    box = QLineEdit('0.0')
    box.setFixedWidth(70)
    pwmBoxes.append(box)

    minusButton = QPushButton(f'-{testPWM:.1f}')
    zeroButton = QPushButton('0')
    plusButton = QPushButton(f'+{testPWM:.1f}')

    # (b=box makes each button fill in its own row's box)
    minusButton.clicked.connect(lambda checked, b=box: b.setText(str(-testPWM)))
    zeroButton.clicked.connect(lambda checked, b=box: b.setText('0.0'))
    plusButton.clicked.connect(lambda checked, b=box: b.setText(str(testPWM)))

    row.addWidget(minusButton)
    row.addWidget(zeroButton)
    row.addWidget(plusButton)
    row.addWidget(QLabel('PWM:'))
    row.addWidget(box)
    layout.addLayout(row)

# Gripper slider, 0 (open) to 100 (closed)
gripRow = QHBoxLayout()
gripRow.addWidget(QLabel('Gripper:'))
gripperSlider = QSlider(Qt.Orientation.Horizontal)
gripperSlider.setRange(0, 100)
gripRow.addWidget(gripperSlider)
layout.addLayout(gripRow)

# Base LED colour buttons
def set_led(colour):
    ledColour[0:3] = colour

ledRow = QHBoxLayout()
ledRow.addWidget(QLabel('Base LED:'))
for name in ledColours:
    button = QPushButton(name)
    # (c=... makes each button remember its own colour)
    button.clicked.connect(lambda checked, c=ledColours[name]: set_led(c))
    ledRow.addWidget(button)
layout.addLayout(ledRow)

# Set every joint back to 0 PWM
def zero_all():
    for box in pwmBoxes:
        box.setText('0.0')

zeroAllButton = QPushButton('All joints to 0 PWM')
zeroAllButton.clicked.connect(zero_all)
layout.addWidget(zeroAllButton)

panel.show()

## Section D - Control step, run 30 times a second
def control_step():
    try:
        # Read the PWM boxes (anything that isn't a number counts as 0)
        for i in range(4):
            try:
                pwmCmd[i] = float(pwmBoxes[i].text())
            except ValueError:
                pwmCmd[i] = 0.0

        gripperCmd = gripperSlider.value() / 100.0

        myArm.read_write_pwm(pwmCMD=pwmCmd, gprCMD=gripperCmd, baseLED=ledColour)
        MultiScope.refreshAll()

    except Exception as error:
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
    ## Section E - Always finish with 0 PWM, then disconnect
    KILL_THREAD = True
    timer.stop()
    myArm.read_write_pwm(pwmCMD=zeroPWM, baseLED=[1, 0, 0])
    myArm.terminate()
    print('Shut down with 0 PWM.')
# endregion
