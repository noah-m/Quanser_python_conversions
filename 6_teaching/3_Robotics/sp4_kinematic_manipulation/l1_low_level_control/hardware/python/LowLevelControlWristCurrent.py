# SP4 L1 QArm Low-Level Control - Part 3: Wrist Current (Hardware)

# Control the wrist in current mode with a PID controller, and see how it copes as the wrist swings further.

# region: Python level imports
import time
import signal
import numpy as np

from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QPushButton, QRadioButton, QButtonGroup, QDoubleSpinBox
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

# Quanser's safety limits for the joints, drawn as grey lines on the scope
speedLimit = 90             # deg/s
accelLimit = 60             # deg/s^2
# endregion


# region: Scope setup
multiScope = MultiScope(
    rows=3,
    cols=2,
    title='Wrist Performance',
    fps=scopeRate,
    bufferSize=scopeBufferSize
)

# Wrist angle, commanded in grey and measured in blue
multiScope.addAxis(row=0, col=0, timeWindow=scopeTimeWindow, yLabel='Wrist (deg)', yLim=[-60, 60])
multiScope.axes[0].attachSignal(name='Cmd', color=[150, 150, 150])
multiScope.axes[0].attachSignal(name='Measured', color=[30, 100, 230])

# Wrist speed, with the speed limit
multiScope.addAxis(row=1, col=0, timeWindow=scopeTimeWindow, yLabel='Speed (deg/s)')
multiScope.axes[1].attachSignal(name='Speed', color=[30, 100, 230])
multiScope.axes[1].attachSignal(name='Limit', color=[150, 150, 150])
multiScope.axes[1].attachSignal(name='-Limit', color=[150, 150, 150])

# Wrist acceleration, with the acceleration limit
multiScope.addAxis(row=2, col=0, timeWindow=scopeTimeWindow, yLabel='Acceleration (deg/s^2)')
multiScope.axes[2].attachSignal(name='Acceleration', color=[30, 100, 230])
multiScope.axes[2].attachSignal(name='Limit', color=[150, 150, 150])
multiScope.axes[2].attachSignal(name='-Limit', color=[150, 150, 150])

# Measured wrist PWM, and the wrist current commanded in grey and measured in blue
multiScope.addAxis(row=0, col=1, timeWindow=scopeTimeWindow, yLabel='Wrist PWM')
multiScope.axes[3].attachSignal(name='PWM', color=[30, 100, 230])
multiScope.addAxis(row=1, col=1, timeWindow=scopeTimeWindow, yLabel='Wrist Current (A)')
multiScope.axes[4].attachSignal(name='Cmd', color=[150, 150, 150])
multiScope.axes[4].attachSignal(name='Measured', color=[30, 100, 230])

# Wrist motor temperature, to spot it heating up
multiScope.addAxis(row=2, col=1, timeWindow=scopeTimeWindow, yLabel='Wrist Temperature (°C)', yLim=[15, 80])
multiScope.axes[5].attachSignal(name='Temperature', color=[30, 100, 230])
# endregion


# region: Experiment constants
hardware = 1                            # 1 for the real QArm

# The prone pose lifts the wrist up above the base, clear of the table
pronePose = np.array([0.0, -1.5, 1.2, 0.0])

# Square wave for the wrist pulse. Its amplitude is picked on the panel.
wristAmplitudes = [10, 20, 30, 40]      # degrees each way
wristFrequency = 0.1                    # one full cycle every 10 seconds

# Starting gains as [Kp, Ki, Kd]. The wrist uses one set when it is
# commanded to a positive angle and the other set otherwise.
startGainsPositive = [0.01, 0.03, 0.007]
startGainsNegative = [0.007, 0.09, 0.012]

cmdRateLimit = np.pi/4                  # fastest the wrist command can change (rad/s)
errorDeadband = 0.005                   # errors smaller than this (rad) don't add to the integral
integralLimit = 0.5                     # largest the integral can grow, either way (rad s)
currentRateLimit = 1.0                  # fastest the current command can change (A/s)
currentMax = 0.015                      # largest current command (A)
currentMin = -0.05                      # most negative current command (A)

controllerDelay = 5.0                   # seconds after starting before the controller switches on

ledColour = [0, 1, 0]                   # green
# endregion


# region: Main Loop

## Section A - Connect to the arm, with the wrist in current mode and the other joints in position mode
myArm = QArm(hardware=hardware, jointMode=[0, 0, 0, 254])

phiCmd = np.zeros(4, dtype=np.float64)          # commanded joint angles
wrist = {'speed': 0.0, 'accel': 0.0,            # smoothed wrist speed and acceleration
         'cmd': 0.0, 'lastError': 0.0,          # rate-limited wrist command, and the last error
         'integral': 0.0, 'current': 0.0}       # error integral, and the current command
startTime = time.time()

## Section B - Control panel
app = QApplication.instance()
if app is None:
    app = QApplication([])


class ControlPanel(QWidget):
    '''The control panel window. Closing it ends the program.'''

    def __init__(self):
        super().__init__()
        self.stopped = False                # True after Stop, until a pose is picked again
        self.holdPosition = np.zeros(4)
        self.poseTime = time.time()         # when the current pose was picked

    def closeEvent(self, event):
        app.quit()


panel = ControlPanel()
panel.setWindowTitle('QArm Control Panel (Wrist Current Mode)')
layout = QVBoxLayout()
panel.setLayout(layout)

titleLabel = QLabel('SP4 L1 QArm Low-Level Control - Part 3: Wrist Current')
titleLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
titleLabel.setStyleSheet('font-size: 18px; font-weight: bold;')
layout.addWidget(titleLabel)

layout.addWidget(QLabel('Select a pose and an amplitude. Stop holds the arm and sends 0 current to the wrist.'))

# Pose buttons. Only one can be picked at a time, and the arm starts in the prone pose.
poseRow = QHBoxLayout()
poseGroup = QButtonGroup()
poseNames = ['Home', 'Prone', 'Prone + wrist pulse']
for n in range(3):
    button = QRadioButton(poseNames[n])
    poseGroup.addButton(button, n)
    poseRow.addWidget(button)
poseGroup.button(1).setChecked(True)
layout.addLayout(poseRow)

def pose_picked(buttonId):
    panel.stopped = False
    stopButton.setText('Stop')
    stopButton.setStyleSheet('')
    panel.poseTime = time.time()

poseGroup.idClicked.connect(pose_picked)

# Amplitude of the wrist pulse
amplitudeRow = QHBoxLayout()
amplitudeRow.addWidget(QLabel('Amplitude'))
amplitudeGroup = QButtonGroup()
for n in range(len(wristAmplitudes)):
    button = QRadioButton(f'±{wristAmplitudes[n]}°')
    amplitudeGroup.addButton(button, n)
    amplitudeRow.addWidget(button)
amplitudeGroup.button(0).setChecked(True)
layout.addLayout(amplitudeRow)

# Controller gains, one row for each set
gainGrid = QGridLayout()
gainGrid.addWidget(QLabel('Kp (A/rad)'), 0, 1)
gainGrid.addWidget(QLabel('Ki (A/rad s)'), 0, 2)
gainGrid.addWidget(QLabel('Kd (A s/rad)'), 0, 3)
gainBoxes = []
rowNames = ['Positive command', 'Negative command']
startGains = [startGainsPositive, startGainsNegative]
for row in range(2):
    gainGrid.addWidget(QLabel(rowNames[row]), row + 1, 0)
    boxes = []
    for col in range(3):
        box = QDoubleSpinBox()
        box.setRange(0.0, 1.0)
        box.setDecimals(3)
        box.setSingleStep(0.001)
        box.setValue(startGains[row][col])
        gainGrid.addWidget(box, row + 1, col + 1)
        boxes.append(box)
    gainBoxes.append(boxes)
layout.addLayout(gainGrid)

# Stop holds the arm where it is, with 0 current on the wrist, until a pose is picked again
def stop():
    panel.stopped = True
    stopButton.setText('Stopped, select a pose to start again')
    stopButton.setStyleSheet('background-color: #d93030; color: white; font-weight: bold;')
    panel.holdPosition = np.array(myArm.measJointPosition[0:4])

stopButton = QPushButton('Stop')
stopButton.clicked.connect(stop)
layout.addWidget(stopButton)

panel.show()

## Section C - Control step, run 30 times a second
sampleTime = 1 / sampleRate

# Weight for smoothing the wrist speed, which works like a 5 Hz low-pass filter
filterWeight = sampleTime / (sampleTime + 1/(2*np.pi*5))

def control_step():
    try:
        t = time.time() - startTime
        poseT = time.time() - panel.poseTime

        # Work out the commanded joint angles from the pose buttons
        pose = poseGroup.checkedId()
        if pose == 0:
            phiCmd[:] = 0.0
        else:
            phiCmd[:] = pronePose

        if pose == 2:
            amplitude = np.radians(wristAmplitudes[amplitudeGroup.checkedId()])
            if np.sin(2*np.pi*wristFrequency*poseT) >= 0:
                phiCmd[3] = amplitude
            else:
                phiCmd[3] = -amplitude

        if panel.stopped:
            phiCmd[:] = panel.holdPosition

        # Smooth the wrist speed, then use the change in smoothed speed for the acceleration
        wristSpeed = myArm.measJointSpeed[3]
        lastSpeed = wrist['speed']
        wrist['speed'] = lastSpeed + filterWeight*(wristSpeed - lastSpeed)
        wristAccel = (wrist['speed'] - lastSpeed) / sampleTime
        wrist['accel'] = wrist['accel'] + filterWeight*(wristAccel - wrist['accel'])

        # PID controller for the wrist. First, slow the command down to cmdRateLimit.
        maxStep = cmdRateLimit * sampleTime
        wrist['cmd'] = np.clip(phiCmd[3], wrist['cmd'] - maxStep, wrist['cmd'] + maxStep)
        wristError = wrist['cmd'] - myArm.measJointPosition[3]

        # Add up the error over time, but start again whenever the error changes sign
        if np.sign(wristError) != np.sign(wrist['lastError']):
            wrist['integral'] = 0.0
        if abs(wristError) >= errorDeadband:
            wrist['integral'] = wrist['integral'] + wristError*sampleTime
        wrist['integral'] = np.clip(wrist['integral'], -integralLimit, integralLimit)
        wrist['lastError'] = wristError

        # Pick the gain set from the direction of the command
        if phiCmd[3] > 0:
            gains = gainBoxes[0]
        else:
            gains = gainBoxes[1]
        kp = gains[0].value()
        ki = gains[1].value()
        kd = gains[2].value()

        current = kp*wristError + ki*wrist['integral'] - kd*wrist['speed']

        # Let the current change by at most currentRateLimit each second, then keep it inside its limits
        maxChange = currentRateLimit * sampleTime
        current = np.clip(current, wrist['current'] - maxChange, wrist['current'] + maxChange)
        current = np.clip(current, currentMin, currentMax)

        if panel.stopped or t < controllerDelay:
            current = 0.0
            wrist['integral'] = 0.0
        wrist['current'] = current

        # Send the commands and read the arm
        myArm.read_write_current(currentCMD=current, phiCMD=phiCmd, gprCMD=0.0, baseLED=ledColour)

        # Update the scope, in degrees
        multiScope.axes[0].sample(t, [np.degrees(wrist['cmd']), np.degrees(myArm.measJointPosition[3])])
        multiScope.axes[1].sample(t, [np.degrees(wrist['speed']), speedLimit, -speedLimit])
        multiScope.axes[2].sample(t, [np.degrees(wrist['accel']), accelLimit, -accelLimit])
        multiScope.axes[3].sample(t, myArm.measJointPWM[3])
        multiScope.axes[4].sample(t, [wrist['current'], myArm.measJointCurrent[3]])
        multiScope.axes[5].sample(t, myArm.measJointTemperature[3])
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

## Section D - Run until the panel is closed, then shut down with 0 current on the wrist
try:
    app.exec()
finally:
    timer.stop()
    myArm.read_write_current(currentCMD=0.0, phiCMD=np.array(myArm.measJointPosition[0:4]),
                             gprCMD=0.0, baseLED=[1, 0, 0])
    myArm.terminate()
    print('Received user terminate command.')
# endregion
