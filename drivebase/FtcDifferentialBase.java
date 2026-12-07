/*
 * Copyright (c) 2024 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package ftclib.drivebase;

import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.drivebase.TrcSimpleDrive;

/**
 * This class creates the FtcDifferential drive base subsystem that consists of wheel motors and related objects for
 * driving a differential robot.
 */
public class FtcDifferentialBase extends FtcRobotBase
{
    /**
     * Constructor: Create an instance of the object.
     *
     * @param robotInfo specifies the Differential Robot Info.
     */
    public FtcDifferentialBase(RobotInfo robotInfo)
    {
        super(robotInfo);
        TrcSimpleDrive driveBase;
        int numMotors = robotInfo.driveMotorNames.length;

        switch (numMotors)
        {
            case 2:
                driveBase = new TrcSimpleDrive(
                    ftcImu, driveMotors[MotorIndex.FrontLeft.value], driveMotors[MotorIndex.FrontRight.value]);
                break;

            case 4:
                driveBase = new TrcSimpleDrive(
                    ftcImu,
                    driveMotors[MotorIndex.FrontLeft.value], driveMotors[MotorIndex.FrontRight.value],
                    driveMotors[MotorIndex.BackLeft.value], driveMotors[MotorIndex.BackRight.value]);
                break;

            case 6:
                driveBase = new TrcSimpleDrive(
                    ftcImu,
                    driveMotors[MotorIndex.FrontLeft.value], driveMotors[MotorIndex.FrontRight.value],
                    driveMotors[MotorIndex.BackLeft.value], driveMotors[MotorIndex.BackRight.value],
                    driveMotors[MotorIndex.CenterLeft.value], driveMotors[MotorIndex.CenterRight.value]);
                break;

            default:
                throw new IllegalArgumentException("Differential Drive only supports 2, 4 or 6 motors.");
        }

        configDriveBase(driveBase);
    }   //FtcDifferentialBase

}   //class FtcDifferentDrive
