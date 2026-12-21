# SP4 L1 QArm Low-Level Control - PWM Mode (Virtual QArm)

# Close the loop yourself. A PID controller turns each joint's angle error into a PWM command.

# region: Python level imports
import time
import signal
import numpy as np

from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QCheckBox, QDoubleSpinBox, QPushButton, QRadioButton, QButtonGroup
)
from PyQt6.QtCore import Qt, QTimer

from pal.utilities.scope import MultiScope
from pal.products.qarm import QArm
# endregion


# region: Scope constants
sampleRate = 30             # control steps per second
scopeRate = 30              # scope redraws per second
scopeBufferSize = 500
scopeTimeWindow = 10.0

# Fixed y-axis limits stop the plots zooming in on tiny values near zero
phiLim = [-3.2, 3.2]        # joint angles (rad)
pwmLim = [-1.1, 1.1]        # PWM commands, from -1 to 1
# endregion


# region: Scope setup
multiScope = MultiScope(
    rows=3,
    cols=2,
    title='Controller Performance',
    fps=scopeRate,
    bufferSize=scopeBufferSize
)

# One plot per joint, with the commanded angle in grey and the measured angle in colour
jointNames = ['Base', 'Shoulder', 'Elbow', 'Wrist']
jointColours = [[230, 40, 40], [240, 190, 0], [30, 170, 60], [30, 100, 230]]
for i in range(4):
    multiScope.addAxis(row=i // 2, col=i % 2, timeWindow=scopeTimeWindow,
                       yLabel=jointNames[i] + ' Phi (rad)', yLim=phiLim)
    multiScope.axes[i].attachSignal(name='Phi Cmd', color=[150, 150, 150])
    multiScope.axes[i].attachSignal(name='Phi', color=jointColours[i])

# PWM commands sent to the joints
multiScope.addAxis(row=2, col=0, timeWindow=scopeTimeWindow, yLabel='PWM Cmd', yLim=pwmLim)
multiScope.axes[4].attachSignal(name='basePWM')
multiScope.axes[4].attachSignal(name='shoulderPWM')
multiScope.axes[4].attachSignal(name='elbowPWM')
multiScope.axes[4].attachSignal(name='wristPWM')
# endregion


# region: Experiment constants
hardware = 0                    # this lab runs on the digital twin only

# Starting gains for the base, shoulder, elbow and wrist
startKp = [0.1, 0.1, 0.1, 0.1]
startKi = [0.0, 0.0, 0.0, 0.0]
startKd = [0.0, 0.0, 0.0, 0.0]

# Exploration square wave, the same for every joint. The elbow's runs opposite to the others.
pulseAmplitude = np.pi/4        # 45 degrees each way
pulseFrequency = 0.1            # one full cycle every 10 seconds

# Table 1 scenarios as [gain, bias] for the base, shoulder, elbow and wrist
scenarios = {
    'Scenario 1': [[0, 0], [1.0, 0.0],       [0, -np.pi/2], [0, 0]],
    'Scenario 2': [[0, 0], [0.5, np.pi/6],   [0, -np.pi/2], [0, 0]],
    'Scenario 3': [[0, 0], [0.75, 0.0],      [0, 0.0],      [0, 0]],
}

# Navigation moves the arm between two poses, spending 5 seconds at each
pointA = np.array([0.7854, 0.8002, 0.2059, 0.0])
pointB = np.array([2.356, 0.8002, 0.2059, 0.0])
navigationPeriod = 10.0

ledColour = [0.72, 0.27, 1.0]   # purple
# endregion


# region: Main Loop

## Section A - Connect to the arm with all four joints in PWM mode
myArm = QArm(hardware=hardware, jointMode=1)

phiCmd = np.zeros(4, dtype=np.float64)          # commanded joint angles
pwmCmd = np.zeros(4, dtype=np.float64)          # PWM sent to the joints
errorIntegral = np.zeros(4, dtype=np.float64)   # running total of the error over time
startTime = time.time()

## Section B - The controller

def controller(error, errorIntegral, errorDerivative, kp, ki, kd):
    '''
    PID controller for the four joints.

    Parameters
    ----------
    error : numpy.ndarray
        Commanded angle minus measured angle for each joint (rad).
    errorIntegral : numpy.ndarray
        The error added up over time (rad s).
    errorDerivative : numpy.ndarray
        How fast the error is changing (rad/s).
    kp, ki, kd : numpy.ndarray
        Proportional, integral and derivative gains for each joint.

    Returns
    -------
    pwm : numpy.ndarray
        PWM command for each joint, before it is limited to -1 to 1.
    '''

    #------------Replace the following lines with your code---------------#
    pwm = np.zeros(4)
    #---------------------------------------------------------------------#

    return pwm

## Section C - Control panel
app = QApplication.instance()
if app is None:
    app = QApplication([])


class ControlPanel(QWidget):
    '''The control panel window. Closing it ends the program.'''

    def __init__(self):
        super().__init__()
        self.stopped = False        # True after Stop, until a command is picked again

    def closeEvent(self, event):
        app.quit()


panel = ControlPanel()
panel.setWindowTitle('QArm Control Panel (PWM Mode)')
layout = QVBoxLayout()
panel.setLayout(layout)

titleLabel = QLabel('SP4 L1 QArm Low-Level Control - PWM Mode (Virtual)')
titleLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
titleLabel.setStyleSheet('font-size: 18px; font-weight: bold;')
layout.addWidget(titleLabel)

layout.addWidget(QLabel('Select a command, then tune the gains. Stop sends 0 PWM, so the arm falls.'))

# Cmd Select, which picks where the joint commands come from
cmdRow = QHBoxLayout()
cmdRow.addWidget(QLabel('<b>Cmd Select</b>'))
cmdGroup = QButtonGroup()
cmdNames = ['Exploration', 'Navigation', 'Home']
for n in range(3):
    button = QRadioButton(cmdNames[n])
    cmdGroup.addButton(button, n)
    cmdRow.addWidget(button)
cmdGroup.button(0).setChecked(True)
layout.addLayout(cmdRow)

# Exploration box, a switch, gain and bias for each joint's square wave
layout.addWidget(QLabel('<b>Exploration (square wave commands)</b>'))
exploreGrid = QGridLayout()
exploreGrid.addWidget(QLabel('Wave gain'), 0, 2)
exploreGrid.addWidget(QLabel('Wave bias (rad)'), 0, 3)
onBoxes = []
gainBoxes = []
biasBoxes = []
for i in range(4):
    exploreGrid.addWidget(QLabel(jointNames[i]), i + 1, 0)

    onBox = QCheckBox('On')
    exploreGrid.addWidget(onBox, i + 1, 1)
    onBoxes.append(onBox)

    gainBox = QDoubleSpinBox()
    gainBox.setRange(0.0, 1.0)
    gainBox.setSingleStep(0.25)
    exploreGrid.addWidget(gainBox, i + 1, 2)
    gainBoxes.append(gainBox)

    biasBox = QDoubleSpinBox()
    biasBox.setRange(-3.0, 3.0)
    biasBox.setSingleStep(0.1)
    biasBox.setDecimals(3)
    exploreGrid.addWidget(biasBox, i + 1, 3)
    biasBoxes.append(biasBox)
layout.addLayout(exploreGrid)

# Buttons that fill in the Exploration box for each Table 1 scenario
scenarioNames = list(scenarios)

def load_scenario(buttonId):
    values = scenarios[scenarioNames[buttonId]]
    for i in range(4):
        onBoxes[i].setChecked(True)
        gainBoxes[i].setValue(values[i][0])
        biasBoxes[i].setValue(values[i][1])
    cmdGroup.button(0).setChecked(True)
    resume(0)

scenarioRow = QHBoxLayout()
scenarioGroup = QButtonGroup()
for n in range(len(scenarioNames)):
    button = QPushButton(scenarioNames[n])
    scenarioGroup.addButton(button, n)
    scenarioRow.addWidget(button)
scenarioGroup.idClicked.connect(load_scenario)
layout.addLayout(scenarioRow)

# Controller gains, one row per joint
layout.addWidget(QLabel('<b>Controller gains (PID)</b>'))
gainGrid = QGridLayout()
gainGrid.addWidget(QLabel('Kp'), 0, 1)
gainGrid.addWidget(QLabel('Ki'), 0, 2)
gainGrid.addWidget(QLabel('Kd'), 0, 3)
kpBoxes = []
kiBoxes = []
kdBoxes = []
for i in range(4):
    gainGrid.addWidget(QLabel(jointNames[i]), i + 1, 0)

    kpBox = QDoubleSpinBox()
    kpBox.setRange(0.0, 20.0)
    kpBox.setSingleStep(0.1)
    kpBox.setValue(startKp[i])
    gainGrid.addWidget(kpBox, i + 1, 1)
    kpBoxes.append(kpBox)

    kiBox = QDoubleSpinBox()
    kiBox.setRange(0.0, 5.0)
    kiBox.setSingleStep(0.05)
    kiBox.setValue(startKi[i])
    gainGrid.addWidget(kiBox, i + 1, 2)
    kiBoxes.append(kiBox)

    kdBox = QDoubleSpinBox()
    kdBox.setRange(0.0, 2.0)
    kdBox.setSingleStep(0.05)
    kdBox.setValue(startKd[i])
    gainGrid.addWidget(kdBox, i + 1, 3)
    kdBoxes.append(kdBox)
layout.addLayout(gainGrid)

# Stop sends 0 PWM until a command is picked again
def stop():
    panel.stopped = True
    stopButton.setText('Stopped, select a command to start again')
    stopButton.setStyleSheet('background-color: #d93030; color: white; font-weight: bold;')

def resume(buttonId):
    panel.stopped = False
    stopButton.setText('Stop')
    stopButton.setStyleSheet('')
    errorIntegral[:] = 0.0

cmdGroup.idClicked.connect(resume)

stopButton = QPushButton('Stop')
stopButton.clicked.connect(stop)
layout.addWidget(stopButton)

panel.show()

## Section D - Control step, run 30 times a second
sampleTime = 1 / sampleRate

def control_step():
    try:
        t = time.time() - startTime

        # Work out the commanded joint angles from Cmd Select
        cmdSelect = cmdGroup.checkedId()
        if cmdSelect == 0:
            # Square wave with a gain and bias for each joint that is switched on
            if np.sin(2*np.pi*pulseFrequency*t) >= 0:
                squareWave = pulseAmplitude
            else:
                squareWave = -pulseAmplitude

            for i in range(4):
                if i == 2:
                    wave = -squareWave      # the elbow's wave runs opposite
                else:
                    wave = squareWave

                if onBoxes[i].isChecked():
                    phiCmd[i] = gainBoxes[i].value()*wave + biasBoxes[i].value()
                else:
                    phiCmd[i] = 0.0

        elif cmdSelect == 1:
            # Point A for the first half of each period, then Point B
            if t % navigationPeriod < navigationPeriod/2:
                phiCmd[:] = pointA
            else:
                phiCmd[:] = pointB

        else:
            phiCmd[:] = 0.0

        # Read the gains from the panel
        kp = np.zeros(4)
        ki = np.zeros(4)
        kd = np.zeros(4)
        for i in range(4):
            kp[i] = kpBoxes[i].value()
            ki[i] = kiBoxes[i].value()
            kd[i] = kdBoxes[i].value()

        # Error, its integral and its derivative for each joint.
        # The command only ever jumps, so between jumps the error changes
        # only because the joint moves, at minus the joint's speed.
        phi = np.array(myArm.measJointPosition[0:4])
        error = phiCmd - phi
        errorIntegral[:] = errorIntegral + error*sampleTime
        errorDerivative = -np.array(myArm.measJointSpeed[0:4])

        if panel.stopped:
            pwmCmd[:] = 0.0
        else:
            pwm = controller(error, errorIntegral, errorDerivative, kp, ki, kd)
            pwmCmd[:] = np.clip(pwm, -1.0, 1.0)     # PWM can only go from -1 to 1

        # Send the commands and read the arm
        myArm.read_write_pwm(pwmCMD=pwmCmd, gprCMD=0.0, baseLED=ledColour)

        # Update the scope
        phi = np.array(myArm.measJointPosition[0:4])
        for i in range(4):
            multiScope.axes[i].sample(t, [phiCmd[i], phi[i]])
        multiScope.axes[4].sample(t, np.array(pwmCmd))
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

## Section E - Run until the panel is closed, then shut down with 0 PWM
try:
    app.exec()
finally:
    timer.stop()
    myArm.read_write_pwm(pwmCMD=np.zeros(4), gprCMD=0.0, baseLED=[1, 0, 0])
    myArm.terminate()
    print('Received user terminate command.')
# endregion
