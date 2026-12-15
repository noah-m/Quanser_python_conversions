import numpy as np
import csv
import matplotlib.pyplot as plt
from pal.products.qarm import QArm
from hal.products.qarm import QArmUtilities
from pal.utilities.math import Integrator


class QArmKeyboardNavigator():

    '''This class provides a range of methods that let you drive the QArm
    manipulator using a QKeyboard from pal.utilities.keyboard.

    Use the move_joints_with_keyboard method to control the manipulator one
    joint at a time (selected with keys 1 through 4) using the UP and DOWN
    arrow keys.

    Use the move_ee_with_keyboard method to control the manipulator's
    end-effector one cartesian axis or gamma at a time (selected with keys x,
    y, z, or g) using the UP and DOWN arrow keys.

    This is the QArm version of QArmMiniKeyboardNavigator in
    hal.content.qarm_mini. On the QArm, gamma is the wrist joint angle. '''

    def __init__(self, keyboard, initialPose=QArm.HOME_POSE):

        self.kbd = keyboard # instance of QKeyboard from pal.utilities.keyboard
        self.armMath = QArmUtilities()

        # Starting end-effector position, and gamma (the wrist angle)
        ee_position, ee_rotation = self.armMath.forward_kinematics(initialPose)
        gamma = initialPose[3]

        # One integrator per joint, limited to the QArm's joint limits
        self.joint_0_integrator = Integrator(integrand=initialPose[0],
                                        minSaturation=QArm.LIMITS_MIN[0],
                                        maxSaturation=QArm.LIMITS_MAX[0])
        self.joint_1_integrator = Integrator(integrand=initialPose[1],
                                        minSaturation=QArm.LIMITS_MIN[1],
                                        maxSaturation=QArm.LIMITS_MAX[1])
        self.joint_2_integrator = Integrator(integrand=initialPose[2],
                                        minSaturation=QArm.LIMITS_MIN[2],
                                        maxSaturation=QArm.LIMITS_MAX[2])
        self.joint_3_integrator = Integrator(integrand=initialPose[3],
                                        minSaturation=QArm.LIMITS_MIN[3],
                                        maxSaturation=QArm.LIMITS_MAX[3])

        # One integrator per end-effector axis, plus gamma
        self.x_integrator = Integrator(integrand=ee_position[0])
        self.y_integrator = Integrator(integrand=ee_position[1])
        self.z_integrator = Integrator(integrand=ee_position[2])
        self.g_integrator = Integrator(integrand=gamma,
                                       minSaturation=QArm.LIMITS_MIN[3],
                                       maxSaturation=QArm.LIMITS_MAX[3])

        self.j0Delta = self.joint_0_integrator.integrand
        self.j1Delta = self.joint_1_integrator.integrand
        self.j2Delta = self.joint_2_integrator.integrand
        self.j3Delta = self.joint_3_integrator.integrand

        self.xDelta = self.x_integrator.integrand
        self.yDelta = self.y_integrator.integrand
        self.zDelta = self.z_integrator.integrand
        self.gDelta = self.g_integrator.integrand

        self.current_joint_pose = np.array(initialPose, dtype=np.float64)
        self.current_ee_pose = ee_position
        self.current_gamma = gamma

        self.active_joint = None

    def activate_joint(self, mode='joint'):

        if mode=='joint':
            if self.kbd.states[self.kbd.K_1]:
                self.active_joint = 0 # joint 1 base yaw
            elif self.kbd.states[self.kbd.K_2]:
                self.active_joint = 1 # joint 2 shoulder pitch
            elif self.kbd.states[self.kbd.K_3]:
                self.active_joint = 2 # joint 3 elbow pitch
            elif self.kbd.states[self.kbd.K_4]:
                self.active_joint = 3 # joint 4 wrist yaw
        elif mode=='task':
            if self.kbd.states[self.kbd.K_X]:
                self.active_joint = 4 # base frame x
            elif self.kbd.states[self.kbd.K_Y]:
                self.active_joint = 5 # base frame y
            elif self.kbd.states[self.kbd.K_Z]:
                self.active_joint = 6 # base frame z
            elif self.kbd.states[self.kbd.K_G]:
                self.active_joint = 7 # gamma (wrist angle)
        else:
            self.active_joint = None

    def move_joints_with_keyboard(self, timestep, speed=np.pi/12):
        '''Tap the keyboard 1 through 4 keys to select a joint. Then use the
        UP and DOWN arrows to increase or decrease the joint's cmd
        respectively.'''

        if self.kbd.states[self.kbd.K_UP]:
            cmd = speed
        elif self.kbd.states[self.kbd.K_DOWN]:
            cmd = -1*speed
        else:
            cmd = 0
        self.activate_joint(mode='joint')

        if self.active_joint==0:
            self.j0Delta = self.joint_0_integrator.integrate(cmd, timestep)
        elif self.active_joint==1:
            self.j1Delta = self.joint_1_integrator.integrate(cmd, timestep)
        elif self.active_joint==2:
            self.j2Delta = self.joint_2_integrator.integrate(cmd, timestep)
        elif self.active_joint==3:
            self.j3Delta = self.joint_3_integrator.integrate(cmd, timestep)

        self.current_joint_pose = np.array([self.j0Delta, self.j1Delta, self.j2Delta, self.j3Delta], dtype=np.float64)

        return self.current_joint_pose

    def move_ee_with_keyboard(self, timestep, speed=0.02):
        '''Tap the keyboard x, y, z or g keys to select a cartesian x, y, z axis
        or the end-effector orientation angle gamma. Then use the
        UP and DOWN arrows to increase or decrease the corresponding cmd value.
        Note, the speed is multiplied by a factor of 10 for the end-effector
        angle Gamma. If the new position can't be reached, the arm stays where
        it is.'''

        if self.kbd.states[self.kbd.K_UP]:
            cmd = speed
        elif self.kbd.states[self.kbd.K_DOWN]:
            cmd = -1*speed
        else:
            cmd = 0
        self.activate_joint(mode='task')

        xDelta = self.xDelta
        yDelta = self.yDelta
        zDelta = self.zDelta
        gDelta = self.gDelta

        if self.active_joint==4:
            xDelta = self.x_integrator.integrate(cmd, timestep)
        elif self.active_joint==5:
            yDelta = self.y_integrator.integrate(cmd, timestep)
        elif self.active_joint==6:
            zDelta = self.z_integrator.integrate(cmd, timestep)
        elif self.active_joint==7:
            gDelta = self.g_integrator.integrate(10*cmd, timestep)

        # Find joint angles for the new end-effector position
        target = np.array([xDelta, yDelta, zDelta], dtype=np.float64)
        # (errstate hides the warnings numpy prints for unreachable targets)
        with np.errstate(invalid='ignore'):
            allSolutions, phiOptimal = self.armMath.inverse_kinematics(target, gDelta, self.current_joint_pose)
        phiOptimal = np.array(phiOptimal, dtype=np.float64)

        # inverse_kinematics returns [0, 0, 0, 0] when no solution is within
        # the joint limits, so check that the answer really reaches the target
        if self._reaches(phiOptimal, target):
            self.current_joint_pose = phiOptimal
            self.xDelta = xDelta
            self.yDelta = yDelta
            self.zDelta = zDelta
            self.gDelta = gDelta
        else:
            self.x_integrator.reset(self.xDelta)
            self.y_integrator.reset(self.yDelta)
            self.z_integrator.reset(self.zDelta)
            self.g_integrator.reset(self.gDelta)

        return self.current_joint_pose

    def _reaches(self, phi, target, tolerance=0.001):
        '''Returns True if the joint angles phi put the end-effector within
        tolerance (m) of target, and are inside the joint limits.'''

        if np.isnan(phi).any():
            return False
        if self.armMath._check_joint_limits(phi):
            return False

        position, rotation = self.armMath.forward_kinematics(phi)
        return np.linalg.norm(position - target) < tolerance

class DataIO():
    '''
    Writes/reads manipulator data to/from a csv file.

    Parameters
    ----------
    filename : string
        Filename used for read/write operations.
    newLine : string
        newline parameter to be used, '' or '\\n'
    '''
    def __init__(self, filename='data.csv', newLine=''):
        self.filename = filename
        self.newLine = newLine
        pass

    def write(self, data, mode='joints'):
        '''
        Writes manipulator data to a csv file.

        Parameters
        ----------
        data : list of lists
            Input data to be recorded. Provide a list of n datapoints, with
            each data points being a list of 3 end-effector-pose XYZ parameters
            or a list of 4 joint parameters.
        mode : string
            set to either 'end-effector-pose' or 'joints' as per data values
        '''
        with open(self.filename, 'w', newline=self.newLine) as csvFile:
            writer = csv.writer(csvFile)
            if mode == 'joints':
                writer.writerow(['Theta0', 'Theta1', 'Theta2', 'Theta3'])
            elif mode == 'end-effector-pose':
                writer.writerow(['X', 'Y', 'Z'])
            writer.writerows(data)

    def read(self):
        '''
        Reads manipulator data from a csv file.

        Returns
        -------
        data : list of lists
            Provides a list of n datapoints, with each data points being a list
            of 3 end-effector-pose XYZ parameters or a list of 4 joint
            parameters based on the data read.
        numRows : int
            The number of data points read (not including a titles)
        '''

        data = []
        f = open(self.filename, newline=self.newLine)
        reader = csv.reader(f)
        counter = 0
        firstRowFlag = False
        for row in reader:
            if counter == 0:
                try:
                    for idx, val in enumerate(row):
                        row[idx] = float(val)
                    data.append(row)
                    firstRowFlag = True
                except:
                    pass
            if counter > 0:
                for idx, val in enumerate(row):
                    row[idx] = float(val)
                data.append(row)
            counter = counter + 1

        if firstRowFlag: numRows = counter - 1 # first row wasn't text but data
        else: numRows = counter - 2 # don't count first row as it was text

        counter = 0           # reset counter

        return data, numRows

class PlotData():
    '''
    Plotter based on Matplotlib's pyplot specifically for QArm Labs.
    '''
    @staticmethod
    def plot3D1Curve(data):
        '''
        Plots a single 3D X/Y/Z curve. No time data required.
        '''
        if not data:
            print('Plot 1x 3D curve: no data recorded.')
            return
        fig = plt.figure()
        ax = plt.axes(projection = '3d')
        plotData = np.asarray(data)
        plotData = plotData.transpose()
        ax.plot3D(plotData[0], plotData[1], plotData[2], 'blue')
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.set_zlabel('Z')
        plt.show()

    @staticmethod
    def plot3D2Curves(dataCmd, dataMeas):
        '''
        Plots a pair of 3D X/Y/Z curves. No time data required. Use to compare
        commands vs measured end-effector data.
        '''
        if not dataCmd or not dataMeas:
            print('Plot 2x 3D curves: no data recorded.')
            return
        fig = plt.figure()
        ax = plt.axes(projection = '3d')
        plotDataA = np.asarray(dataCmd)
        plotDataA = plotDataA.transpose()
        ax.plot3D(plotDataA[0], plotDataA[1], plotDataA[2], 'blue', label='Command')
        plotDataB = np.asarray(dataMeas)
        plotDataB = plotDataB.transpose()
        ax.plot3D(plotDataB[0], plotDataB[1], plotDataB[2], 'red', label='Measured')
        ax.legend(), ax.set_xlabel('X'), ax.set_ylabel('Y'), ax.set_zlabel('Z')
        plt.show()

    @staticmethod
    def plot2DJointCurves(data, timeData):
        '''
        Plots joint data on a time axis.
        '''
        if not data or not timeData:
            print('Plot 2D curves: no data recorded.')
            return
        fig, axs = plt.subplots(4, 1, layout='constrained')
        plotData = np.asarray(data)
        plotData = plotData.transpose()
        axs[0].plot(timeData, plotData[0], 'blue', label='J1')
        axs[1].plot(timeData, plotData[1], 'blue', label='J2')
        axs[2].plot(timeData, plotData[2], 'blue', label='J3')
        axs[3].plot(timeData, plotData[3], 'blue', label='J4')
        axs[0].set_xlabel('time (s)'), axs[0].set_ylabel('J1 (rad)')
        axs[1].set_xlabel('time (s)'), axs[1].set_ylabel('J2 (rad)')
        axs[2].set_xlabel('time (s)'), axs[2].set_ylabel('J3 (rad)')
        axs[3].set_xlabel('time (s)'), axs[3].set_ylabel('J4 (rad)')
        axs[0].legend(), axs[1].legend(), axs[2].legend(), axs[3].legend()
        axs[0].grid(True), axs[1].grid(True), axs[2].grid(True), axs[3].grid(True)
        plt.show()

    @staticmethod
    def plot2DPositionCurves(data, timeData):
        '''
        Plots end-effector X, Y and Z on one time axis. Use to find the
        largest and smallest X, Y and Z the end-effector reached.
        '''
        if not data or not timeData:
            print('Plot 2D position curves: no data recorded.')
            return
        fig, ax = plt.subplots(layout='constrained')
        plotData = np.asarray(data)
        plotData = plotData.transpose()
        ax.plot(timeData, plotData[0], 'blue', label='X')
        ax.plot(timeData, plotData[1], 'red', label='Y')
        ax.plot(timeData, plotData[2], 'green', label='Z')
        ax.set_title('End-Effector Position')
        ax.set_xlabel('time (s)')
        ax.set_ylabel('position (m)')
        ax.legend()
        ax.grid(True)
        plt.show()

    @staticmethod
    def plot2D2JointCurves(dataCmd, dataMeas, timeData):
        '''
        Plots a pair of joint data curves on a time axis. Use to compare
        commands vs measured joint data.
        '''
        if not dataCmd or not dataMeas or not timeData:
            print('Plot 2x 2D curves: no data recorded.')
            return
        fig, axs = plt.subplots(4, 1, layout='constrained')
        plotDataA = np.asarray(dataCmd)
        plotDataA = plotDataA.transpose()
        plotDataB = np.asarray(dataMeas)
        plotDataB = plotDataB.transpose()

        axs[0].plot(timeData, plotDataA[0], label='J1 Cmd')
        axs[1].plot(timeData, plotDataA[1], label='J2 Cmd')
        axs[2].plot(timeData, plotDataA[2], label='J3 Cmd')
        axs[3].plot(timeData, plotDataA[3], label='J4 Cmd')
        axs[0].plot(timeData, plotDataB[0], label='J1 Meas')
        axs[1].plot(timeData, plotDataB[1], label='J2 Meas')
        axs[2].plot(timeData, plotDataB[2], label='J3 Meas')
        axs[3].plot(timeData, plotDataB[3], label='J4 Meas')
        axs[0].set_xlabel('time (s)'), axs[0].set_ylabel('J1 (rad)')
        axs[1].set_xlabel('time (s)'), axs[1].set_ylabel('J2 (rad)')
        axs[2].set_xlabel('time (s)'), axs[2].set_ylabel('J3 (rad)')
        axs[3].set_xlabel('time (s)'), axs[3].set_ylabel('J4 (rad)')
        axs[0].legend(), axs[1].legend(), axs[2].legend(), axs[3].legend()
        axs[0].grid(True), axs[1].grid(True), axs[2].grid(True), axs[3].grid(True)
        plt.show()
