# SP4 L1 QArm Low-Level Control - Part 2: Wrist PWM (Hardware)

# Control the wrist in PWM mode with a PD controller, then tune it to stay inside the safety limits.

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

# PWM from your controller, and the wrist motor's current
multiScope.addAxis(row=0, col=1, timeWindow=scopeTimeWindow, yLabel='Wrist PWM', yLim=[-0.5, 0.5])
multiScope.axes[3].attachSignal(name='PWM', color=[30, 100, 230])
multiScope.addAxis(row=1, col=1, timeWindow=scopeTimeWindow, yLabel='Wrist Current (A)')
multiScope.axes[4].attachSignal(name='Current', color=[30, 100, 230])

# Wrist motor temperature, to spot it heating up
multiScope.addAxis(row=2, col=1, timeWindow=scopeTimeWindow, yLabel='Wrist Temperature (°C)', yLim=[15, 80])
multiScope.axes[5].attachSignal(name='Temperature', color=[30, 100, 230])
# endregion


# region: Experiment constants
hardware = 1                            # 1 for the real QArm

# The prone pose lifts the wrist up above the base, clear of the table
pronePose = np.array([0.0, -1.5, 1.2, 0.0])

# Square wave for the wrist pulse
wristAmplitude = np.pi/4                # 45 degrees each way
wristFrequency = 0.1                    # one full cycle every 10 seconds

# Starting values for the controller
startKp = 1.0
startKd = 0.0
startSaturation = 0.325                 # largest PWM the controller can send, either way
startRateLimit = 0.2                    # fastest the PWM can change (per second)

controllerDelay = 5.0                   # seconds after starting before the controller switches on

ledColour = [0, 1, 0]                   # green
# endregion


# region: Main Loop

## Section A - Connect to the arm, with the wrist in PWM mode and the other joints in position mode
myArm = QArm(hardware=hardware, jointMode=[0, 0, 0, 1])

phiCmd = np.zeros(4, dtype=np.float64)          # commanded joint angles
pwmCmd = np.zeros(4, dtype=np.float64)          # PWM sent to the joints, only the wrist's is used
wrist = {'speed': 0.0, 'accel': 0.0}           # smoothed wrist speed and acceleration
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
panel.setWindowTitle('QArm Control Panel (Wrist PWM Mode)')
layout = QVBoxLayout()
panel.setLayout(layout)

titleLabel = QLabel('SP4 L1 QArm Low-Level Control - Part 2: Wrist PWM')
titleLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
titleLabel.setStyleSheet('font-size: 18px; font-weight: bold;')
layout.addWidget(titleLabel)

layout.addWidget(QLabel('Select a pose, then tune the controller. Stop holds the arm and sends 0 PWM to the wrist.'))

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

# Controller settings
settingsGrid = QGridLayout()
settingNames = ['Kp', 'Kd', 'PWM saturation', 'PWM rate limit (per s)']
startValues = [startKp, startKd, startSaturation, startRateLimit]
steps = [0.1, 0.05, 0.025, 0.05]
settingBoxes = []
for n in range(4):
    settingsGrid.addWidget(QLabel(settingNames[n]), n, 0)
    box = QDoubleSpinBox()
    box.setRange(0.0, 10.0)
    box.setDecimals(3)
    box.setSingleStep(steps[n])
    box.setValue(startValues[n])
    settingsGrid.addWidget(box, n, 1)
    settingBoxes.append(box)
layout.addLayout(settingsGrid)

errorLabel = QLabel()
layout.addWidget(errorLabel)

# Stop holds the arm where it is, with 0 PWM on the wrist, until a pose is picked again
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
            if np.sin(2*np.pi*wristFrequency*poseT) >= 0:
                phiCmd[3] = wristAmplitude
            else:
                phiCmd[3] = -wristAmplitude

        if panel.stopped:
            phiCmd[:] = panel.holdPosition

        # Smooth the wrist speed, then use the change in smoothed speed for the acceleration
        wristSpeed = myArm.measJointSpeed[3]
        lastSpeed = wrist['speed']
        wrist['speed'] = lastSpeed + filterWeight*(wristSpeed - lastSpeed)
        wristAccel = (wrist['speed'] - lastSpeed) / sampleTime
        wrist['accel'] = wrist['accel'] + filterWeight*(wristAccel - wrist['accel'])

        # PD controller for the wrist
        kp = settingBoxes[0].value()
        kd = settingBoxes[1].value()
        saturation = settingBoxes[2].value()
        rateLimit = settingBoxes[3].value()

        wristError = phiCmd[3] - myArm.measJointPosition[3]
        pwm = kp*wristError - kd*wrist['speed']

        # Keep the PWM inside the saturation limits
        pwm = np.clip(pwm, -saturation, saturation)

        # Let the PWM change by at most rateLimit each second
        maxChange = rateLimit * sampleTime
        pwm = np.clip(pwm, pwmCmd[3] - maxChange, pwmCmd[3] + maxChange)

        if panel.stopped or t < controllerDelay:
            pwm = 0.0
        pwmCmd[3] = pwm

        errorLabel.setText(f'Wrist error {np.degrees(wristError):+.2f}°')

        # Send the commands and read the arm
        myArm.read_write_pwm(pwmCMD=pwmCmd, phiCMD=phiCmd, gprCMD=0.0, baseLED=ledColour)

        # Update the scope, in degrees
        multiScope.axes[0].sample(t, [np.degrees(phiCmd[3]), np.degrees(myArm.measJointPosition[3])])
        multiScope.axes[1].sample(t, [np.degrees(wrist['speed']), speedLimit, -speedLimit])
        multiScope.axes[2].sample(t, [np.degrees(wrist['accel']), accelLimit, -accelLimit])
        multiScope.axes[3].sample(t, pwmCmd[3])
        multiScope.axes[4].sample(t, myArm.measJointCurrent[3])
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

## Section D - Run until the panel is closed, then shut down with 0 PWM on the wrist
try:
    app.exec()
finally:
    timer.stop()
    myArm.read_write_pwm(pwmCMD=np.zeros(4), phiCMD=np.array(myArm.measJointPosition[0:4]),
                         gprCMD=0.0, baseLED=[1, 0, 0])
    myArm.terminate()
    print('Received user terminate command.')
# endregion
