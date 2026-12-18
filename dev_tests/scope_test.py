# Scope test (not a lab, not delivered to Quanser)
#
# Compares ways of running the live scope, without needing the arm.
# Several scope windows are opened at once, all fed made-up signals, so any
# lag or glitchiness is easier to see. Change the settings below, run it,
# and compare. Every 2 seconds the terminal prints how fast the loop
# actually ran.
#
# Close the control panel or press Ctrl+C to stop.

import time
import signal
from threading import Thread
import numpy as np
import pyqtgraph as pg

from PyQt6.QtWidgets import QApplication, QWidget, QVBoxLayout, QLabel, QCheckBox
from PyQt6.QtCore import Qt, QTimer

from pal.utilities.scope import MultiScope, Signal

# region: Settings to compare
numberOfWindows = 3         # more windows makes lag easier to see
antialias = True            # smooth lines (False is how the labs run now)
solidLines = True           # all lines solid (False keeps the dashed and dotted ones)
useThread = False           # True samples the scope from a background thread, like Evan's sp4 L1
rows, cols = 3, 2           # 3 rows by 2 columns, or try 2, 3
useOpenGL = False           # let the graphics card draw the plots
preciseTimers = True        # False uses Qt's default timers, which Windows rounds to about 15.6 ms steps

sampleRate = 30             # control steps per second
scopeRate = 30              # scope redraws per second, run separately from the control steps
threadSampleRate = 200      # samples per second when useThread is True (try 50, 200, 500)
# endregion


## Apply the look settings before any scope is made
pg.setConfigOptions(antialias=antialias, useOpenGL=useOpenGL)
if solidLines:
    for style in Signal.defaultStyles:
        style.lineStyle = '-'

app = QApplication.instance()
if app is None:
    app = QApplication([])

## Make the scope windows, each with 6 plots of 4 lines
scopes = []
for w in range(numberOfWindows):
    scope = MultiScope(rows=rows, cols=cols, title=f'Scope test {w+1}',
                       fps=scopeRate, bufferSize=500)
    for p in range(rows * cols):
        scope.addAxis(row=p // cols, col=p % cols, timeWindow=5.0, yLabel=f'Plot {p+1}')
        for name in ['base', 'shoulder', 'elbow', 'wrist']:
            scope.axes[p].attachSignal(name=name)
    scopes.append(scope)

startTime = time.time()


def made_up_signals(t):
    '''Four signals with smooth parts and sharp steps, to show jagged edges.'''
    sine = np.sin(2*np.pi*0.25*t)
    square = 0.8 if np.sin(2*np.pi*0.125*t) >= 0 else -0.8
    # A first-order response to the square wave, like a joint following a step
    response = square * (1 - np.exp(-((t % 4.0) / 0.4)))
    noisy = 0.3*np.sin(2*np.pi*1.5*t) + 0.05*np.random.randn()
    return np.array([sine, square, response, noisy])


def sample_all(t):
    data = made_up_signals(t)
    for scope in scopes:
        for axis in scope.axes:
            axis.sample(t, data)


## Optional background thread, the way Evan's sp4 L1 scripts sample
running = True
threadCount = 0

def thread_loop():
    global threadCount
    while running:
        sample_all(time.time() - startTime)
        threadCount = threadCount + 1
        time.sleep(1 / threadSampleRate)

if useThread:
    Thread(target=thread_loop, daemon=True).start()

## Panel with boxes to hide lines and plots in the first window
class ControlPanel(QWidget):
    def closeEvent(self, event):
        app.quit()

panel = ControlPanel()
panel.setWindowTitle('Scope test controls')
layout = QVBoxLayout()
panel.setLayout(layout)
layout.addWidget(QLabel('Hide things in "Scope test 1". You can also try clicking a name in a plot\'s legend.'))

lineBoxes = []
for name in ['base', 'shoulder', 'elbow', 'wrist']:
    box = QCheckBox(f'Hide the {name} line in every plot')
    layout.addWidget(box)
    lineBoxes.append(box)

plotBoxes = []
for p in range(rows * cols):
    box = QCheckBox(f'Hide plot {p+1}')
    layout.addWidget(box)
    plotBoxes.append(box)

panel.show()

## Control step, which only samples, and a separate scope redraw
stepCount = 0
drawCount = 0
lastReport = time.time()
slowestDraw = 0.0

def control_step():
    global stepCount
    if not useThread:
        sample_all(time.time() - startTime)
    stepCount = stepCount + 1

def redraw_scopes():
    global stepCount, drawCount, lastReport, slowestDraw, threadCount
    drawStart = time.time()

    # Apply the hide boxes to the first window
    firstScope = scopes[0]
    for axis in firstScope.axes:
        for i in range(4):
            axis.signals[i].curve.setVisible(not lineBoxes[i].isChecked())
    for p in range(rows * cols):
        firstScope.axes[p].plot.setVisible(not plotBoxes[p].isChecked())

    MultiScope.refreshAll()

    # Keep track of how fast both really run
    drawCount = drawCount + 1
    slowestDraw = max(slowestDraw, time.time() - drawStart)
    if time.time() - lastReport >= 2.0:
        elapsed = time.time() - lastReport
        if useThread:
            print(f'thread steps {threadCount/elapsed:5.1f} per s (target {threadSampleRate}), ', end='')
        else:
            print(f'control steps {stepCount/elapsed:5.1f} per s (target {sampleRate}), ', end='')
        print(f'redraws {drawCount/elapsed:5.1f} per s (target {scopeRate}), '
              f'slowest redraw call {slowestDraw*1000:5.1f} ms')
        stepCount = 0
        threadCount = 0
        drawCount = 0
        slowestDraw = 0.0
        lastReport = time.time()

controlTimer = QTimer()
if preciseTimers:
    controlTimer.setTimerType(Qt.TimerType.PreciseTimer)
controlTimer.timeout.connect(control_step)
controlTimer.start(int(1000 / sampleRate))

drawTimer = QTimer()
if preciseTimers:
    drawTimer.setTimerType(Qt.TimerType.PreciseTimer)
drawTimer.timeout.connect(redraw_scopes)
drawTimer.start(int(1000 / scopeRate))

def stop_program(signalNumber, frame):
    app.quit()

signal.signal(signal.SIGINT, stop_program)

print(f'{numberOfWindows} windows, antialias {antialias}, solid lines {solidLines}, '
      f'thread {useThread}, layout {rows}x{cols}, OpenGL {useOpenGL}, precise timers {preciseTimers}')
app.exec()
running = False
