# SP4 L1 QArm Low-Level Control - Position Mode (Virtual QArm)

# The same commands as the PWM Mode lab, followed by the QArm's built-in position controllers.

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
pwmLim = [-1.1, 1.1]        # PWM, from -1 to 1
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

# PWM applied by the built-in position controllers
multiScope.addAxis(row=2, col=0, timeWindow=scopeTimeWindow, yLabel='PWM', yLim=pwmLim)
multiScope.axes[4].attachSignal(name='basePWM')
multiScope.axes[4].attachSignal(name='shoulderPWM')
multiScope.axes[4].attachSignal(name='elbowPWM')
multiScope.axes[4].attachSignal(name='wristPWM')
# endregion


# region: Experiment constants
hardware = 0                    # this lab runs on the digital twin only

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

## Section A - Connect to the arm in position mode
myArm = QArm(hardware=hardware)

phiCmd = np.zeros(4, dtype=np.float64)          # commanded joint angles
startTime = time.time()

## Section B - Control panel
app = QApplication.instance()
if app is None:
    app = QApplication([])


class ControlPanel(QWidget):
    '''The control panel window. Closing it ends the program.'''

    def __init__(self):
        super().__init__()
        self.stopped = False        # True after Stop, until a command is picked again
        self.holdPosition = np.zeros(4)

    def closeEvent(self, event):
        app.quit()


panel = ControlPanel()
panel.setWindowTitle('QArm Control Panel (Position Mode)')
layout = QVBoxLayout()
panel.setLayout(layout)

titleLabel = QLabel('SP4 L1 QArm Low-Level Control - Position Mode (Virtual)')
titleLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
titleLabel.setStyleSheet('font-size: 18px; font-weight: bold;')
layout.addWidget(titleLabel)

layout.addWidget(QLabel('Select a command to compare with your PWM controller. Stop holds the arm where it is.'))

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

# Stop holds the arm where it is until a command is picked again
def stop():
    panel.stopped = True
    stopButton.setText('Stopped, select a command to start again')
    stopButton.setStyleSheet('background-color: #d93030; color: white; font-weight: bold;')
    panel.holdPosition = np.array(myArm.measJointPosition[0:4])

def resume(buttonId):
    panel.stopped = False
    stopButton.setText('Stop')
    stopButton.setStyleSheet('')

cmdGroup.idClicked.connect(resume)

stopButton = QPushButton('Stop')
stopButton.clicked.connect(stop)
layout.addWidget(stopButton)

panel.show()

## Section C - Control step, run 30 times a second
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

        if panel.stopped:
            phiCmd[:] = panel.holdPosition

        # Send the commands and read the arm
        myArm.read_write_std(phiCMD=phiCmd, gprCMD=0.0, baseLED=ledColour)

        # Update the scope
        phi = np.array(myArm.measJointPosition[0:4])
        for i in range(4):
            multiScope.axes[i].sample(t, [phiCmd[i], phi[i]])
        multiScope.axes[4].sample(t, np.array(myArm.measJointPWM[0:4]))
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
