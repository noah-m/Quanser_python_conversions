#-----------------------------------------------------------------------------#
#------------------Skills Progression 0 - Play--------------------------------#
#-----------------------------------------------------------------------------#
#-------------------PWM Mode - QArm Hardware----------------------------------#
#-----------------------------------------------------------------------------#

# region: Python level imports
import time
import signal
import numpy as np

from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QProgressBar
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
pwmLim = [-0.5, 0.5]        # PWM duty cycle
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

# PWM
multiScope.addAxis(row=1, col=1, timeWindow=scopeTimeWindow, yLabel='PWM', yLim=pwmLim)
multiScope.axes[3].attachSignal(name='basePWM')
multiScope.axes[3].attachSignal(name='shoulderPWM')
multiScope.axes[3].attachSignal(name='elbowPWM')
multiScope.axes[3].attachSignal(name='wristPWM')

# Motor temperatures
multiScope.addAxis(row=2, col=0, timeWindow=scopeTimeWindow, yLabel='Temperature (°C)', yLim=tempLim)
multiScope.axes[4].attachSignal(name='baseTemp')
multiScope.axes[4].attachSignal(name='shoulderTemp')
multiScope.axes[4].attachSignal(name='elbowTemp')
multiScope.axes[4].attachSignal(name='wristTemp')
# endregion


# region: Experiment constants
hardware = 1                # 1 for the real QArm, 0 for the digital twin

pwmAmplitude = 0.1          # 10% PWM, about 1.2 V, a gentle push the holder can feel
stepDuration = 2.0          # seconds each joint is pushed for

# The order the joints are pushed in, as (joint, direction)
sequence = [
    (0, +1), (0, -1),       # base
    (1, +1), (1, -1),       # shoulder
    (2, +1), (2, -1),       # elbow
    (3, +1), (3, -1),       # wrist
]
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


class ControlPanel(QWidget):
    '''A window that runs the sequence while SPACE is held down.'''

    def __init__(self):
        super().__init__()
        self.spaceHeldSince = None      # when SPACE was pressed, or None if it isn't held

    def keyPressEvent(self, event):
        # Holding a key also sends repeated presses, so ignore those
        if event.isAutoRepeat():
            return
        if event.key() == Qt.Key.Key_Space:
            self.spaceHeldSince = time.time()

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        if event.key() == Qt.Key.Key_Space:
            self.spaceHeldSince = None

    def focusOutEvent(self, event):
        # Once another window is selected we can't see SPACE being released
        self.spaceHeldSince = None

    def closeEvent(self, event):
        app.quit()


panel = ControlPanel()
panel.setWindowTitle('QArm Control Panel (PWM Mode)')
panel.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
layout = QVBoxLayout()
panel.setLayout(layout)

titleLabel = QLabel('QArm PWM Direction Verification')
titleLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
titleLabel.setStyleSheet('font-size: 18px; font-weight: bold;')
layout.addWidget(titleLabel)

safetyLabel = QLabel(
    '<b>Two people.</b> Student A holds the arm at the gripper motor, because in '
    'PWM mode nothing holds it up. Student B clicks this window and holds SPACE '
    'to run the sequence. Letting go of SPACE stops every joint at once.'
)
safetyLabel.setWordWrap(True)
safetyLabel.setStyleSheet(
    'background-color: #fff4d6; color: #3a2a00; border: 2px solid #e6a100; '
    'border-radius: 6px; padding: 8px;'
)
layout.addWidget(safetyLabel)

statusLabel = QLabel()
statusLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
statusLabel.setStyleSheet('font-size: 15px; font-weight: bold; padding: 8px;')
layout.addWidget(statusLabel)

# A card for each joint that lights up while that joint is being pushed
layout.addWidget(QLabel('<b>What is about to move?</b>'))
cardRow = QHBoxLayout()
jointCards = []
for i in range(4):
    card = QLabel()
    card.setAlignment(Qt.AlignmentFlag.AlignCenter)
    card.setMinimumWidth(110)
    cardRow.addWidget(card)
    jointCards.append(card)
layout.addLayout(cardRow)

# How each card looks when idle, pushed positive or pushed negative
cardStyleIdle = 'background-color: #ffffff; color: #999999; border: 1px solid #cccccc;'
cardStylePlus = 'background-color: #dcefff; color: #0055aa; border: 2px solid #0077cc;'
cardStyleMinus = 'background-color: #ffe0e0; color: #b00000; border: 2px solid #cc2222;'
cardStyleShared = ' border-radius: 6px; padding: 8px; font-size: 14px; font-weight: bold;'

# Progress through the sequence, and time spent on the current step
progressBar = QProgressBar()
progressBar.setRange(0, len(sequence))
progressBar.setTextVisible(True)
layout.addWidget(progressBar)

stepTimeLabel = QLabel()
stepTimeLabel.setAlignment(Qt.AlignmentFlag.AlignCenter)
stepTimeLabel.setStyleSheet('color: #666666;')
layout.addWidget(stepTimeLabel)

panel.show()
panel.activateWindow()

## Section C - Control step, run 30 times a second
sampleTime = 1 / sampleRate

def control_step():
    try:
        t = time.time() - startTime

        # Work out which joint to push, if any
        pwmCmd[:] = 0.0
        activeJoint = None
        direction = 0

        if panel.spaceHeldSince is None:
            statusLabel.setText('Ready. Hold SPACE to run the sequence.')
            progressBar.setValue(0)
            progressBar.setFormat('Idle')
            stepTimeLabel.setText('')
        else:
            heldTime = time.time() - panel.spaceHeldSince
            step = int(heldTime / stepDuration)
            if step < len(sequence):
                activeJoint, direction = sequence[step]
                pwmCmd[activeJoint] = direction * pwmAmplitude
                statusLabel.setText(f'{jointNames[activeJoint]} {direction:+d}')
                progressBar.setValue(step + 1)
                progressBar.setFormat(f'Step {step+1} of {len(sequence)}')
                stepTime = heldTime - step * stepDuration
                stepTimeLabel.setText(f'Step time {stepTime:.1f} s of {stepDuration:.1f} s')
            else:
                statusLabel.setText('Sequence complete. Let go of SPACE.')
                progressBar.setValue(len(sequence))
                progressBar.setFormat('Done')
                stepTimeLabel.setText('')

        # Send the commands and read the arm. The gripper stays open.
        myArm.read_write_pwm(pwmCMD=pwmCmd, gprCMD=0.1, baseLED=[0, 1, 0])

        # Light up the card for the joint being pushed
        for i in range(4):
            if i == activeJoint and direction > 0:
                jointCards[i].setText(f'{jointNames[i]}\n+1')
                jointCards[i].setStyleSheet(cardStylePlus + cardStyleShared)
            elif i == activeJoint and direction < 0:
                jointCards[i].setText(f'{jointNames[i]}\n-1')
                jointCards[i].setStyleSheet(cardStyleMinus + cardStyleShared)
            else:
                jointCards[i].setText(f'{jointNames[i]}\n0')
                jointCards[i].setStyleSheet(cardStyleIdle + cardStyleShared)

        # Update the scope (np.array takes a copy of the latest readings)
        multiScope.axes[0].sample(t, np.array(myArm.measJointPosition[0:4]))
        multiScope.axes[1].sample(t, np.array(myArm.measJointSpeed[0:4]))
        multiScope.axes[2].sample(t, np.array(myArm.measJointCurrent[0:4]))
        multiScope.axes[3].sample(t, np.array(myArm.measJointPWM[0:4]))
        multiScope.axes[4].sample(t, np.array(myArm.measJointTemperature[0:4]))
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

## Section D - Run until the panel is closed, then shut down with 0 PWM
try:
    app.exec()
finally:
    timer.stop()
    myArm.read_write_pwm(pwmCMD=np.zeros(4), gprCMD=0.1, baseLED=[1, 0, 0])
    myArm.terminate()
    print('Received user terminate command.')
# endregion
