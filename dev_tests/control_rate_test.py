# Control rate test (not a lab, not delivered to Quanser)
#
# Runs the sp4 L1 twin experiment in its simplest form: all four joints in
# PWM mode with a P (or PD) controller, while the base follows a +-45 degree
# square wave. Quanser's Simulink model does this 500 times a second; this
# test checks how the response changes when Python does it 30, 100, 200 or
# 500 times a second, and how fast Python can actually go.
#
# Digital twin only. Open Quanser Interactive Labs first.
# Change controlRate below and compare the base's response on the scope with
# the Simulink screenshot for the same gains. Close the window or press
# Ctrl+C to stop.

import time
import signal
import numpy as np

from PyQt6.QtWidgets import QApplication
from PyQt6.QtCore import Qt, QTimer

from pal.utilities.scope import MultiScope
from pal.products.qarm import QArm

# region: Settings to compare
controlRate = 30            # controller steps per second, try 30, 100, 200, 500
scopeRate = 30              # scope refreshes per second

Kp = np.array([0.1, 0.1, 0.1, 0.1])     # Quanser's starting gains for each joint
Kd = np.array([0.0, 0.0, 0.0, 0.0])

stepAmplitude = np.pi/4     # base square wave, +-45 degrees
stepPeriod = 8.0            # seconds for one full cycle
# endregion


app = QApplication.instance()
if app is None:
    app = QApplication([])

scope = MultiScope(rows=2, cols=1, title=f'Base joint at {controlRate} steps per second',
                   fps=scopeRate, bufferSize=2000)
scope.addAxis(row=0, col=0, timeWindow=10.0, yLabel='Base angle (rad)')
scope.axes[0].attachSignal(name='command')
scope.axes[0].attachSignal(name='measured')
scope.addAxis(row=1, col=0, timeWindow=10.0, yLabel='Base PWM')
scope.axes[1].attachSignal(name='PWM')

myArm = QArm(hardware=0, jointMode=1)
pwmCmd = np.zeros(4, dtype=np.float64)
startTime = time.time()

stepCount = 0
lastReport = time.time()


def control_step():
    global stepCount, lastReport
    t = time.time() - startTime

    # Command: base follows the square wave, the other joints hold 0
    phiCmd = np.zeros(4)
    if np.sin(2*np.pi*t/stepPeriod) >= 0:
        phiCmd[0] = stepAmplitude
    else:
        phiCmd[0] = -stepAmplitude

    # PD controller on every joint, using the measured speed for the D part
    phi = np.array(myArm.measJointPosition[0:4])
    phiDot = np.array(myArm.measJointSpeed[0:4])
    error = phiCmd - phi
    pwmCmd[:] = np.clip(Kp * error - Kd * phiDot, -1.0, 1.0)

    myArm.read_write_pwm(pwmCMD=pwmCmd, baseLED=[0, 1, 0])

    scope.axes[0].sample(t, [phiCmd[0], myArm.measJointPosition[0]])
    scope.axes[1].sample(t, pwmCmd[0])

    # Report how fast the controller really runs
    stepCount = stepCount + 1
    if time.time() - lastReport >= 2.0:
        rate = stepCount / (time.time() - lastReport)
        print(f'control rate {rate:6.1f} per s (target {controlRate})')
        stepCount = 0
        lastReport = time.time()


def refresh_scope():
    MultiScope.refreshAll()


controlTimer = QTimer()
controlTimer.setTimerType(Qt.TimerType.PreciseTimer)    # needed for fast rates on Windows
controlTimer.timeout.connect(control_step)
controlTimer.start(max(1, int(1000 / controlRate)))

scopeTimer = QTimer()
scopeTimer.timeout.connect(refresh_scope)
scopeTimer.start(int(1000 / scopeRate))

def stop_program(signalNumber, frame):
    app.quit()

signal.signal(signal.SIGINT, stop_program)

try:
    app.exec()
finally:
    controlTimer.stop()
    scopeTimer.stop()
    myArm.read_write_pwm(pwmCMD=np.zeros(4), baseLED=[1, 0, 0])
    myArm.terminate()
    print('Stopped with 0 PWM.')
