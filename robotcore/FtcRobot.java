/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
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

package ftclib.robotcore;

import ftclib.drivebase.FtcRobotBase;
import ftclib.driverio.FtcDashboard;
import ftclib.driverio.FtcMatchInfo;
import ftclib.sensor.FtcRobotBattery;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServo;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcAutoTask;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.sensor.TrcDigitalInput;
import trclib.subsystem.TrcSubsystem;

/**
 * This class is the base of the season's robot class. It does the housekeeping that is the same every season: the
 * global objects, the robot mode start/stop (IMU, odometry, performance timers), keeping the robot pose from
 * Autonomous for TeleOp, canceling and zero calibrating all subsystems, and converting blue alliance poses to the
 * robot's alliance.
 * <p>
 * Alliance conversion uses the TRC field frame (WPILib/SystemCore: origin at the field center, X toward the blue
 * alliance wall, Y left of a red driver facing blue, heading counter-clockwise positive). Season code describes
 * positions once, in inches, for the blue alliance. A mirrored field is mirrored across the line between the
 * alliances (X flipped, same Y, left and right headings swapped); a symmetrical field is rotated 180 degrees about the
 * field center (X and Y flipped, heading turned 180 degrees). A relative pose is a robot-relative displacement (e.g.
 * a waypoint of an incremental path): it is the same on a symmetrical field, and mirrored sideways (Y and the heading
 * change flipped) on a mirrored field.
 * <p>
 * The season's robot class extends this class. Its constructor creates the drive base and calls setRobotBase, creates
 * the indicators, vision and subsystems, then calls finishInit. It overrides initSubsystems, onStartMode and
 * onStopMode for its own init, start and stop work.
 */
public abstract class FtcRobot
{
    private static final String moduleName = FtcRobot.class.getSimpleName();

    /**
     * This enum specifies the alliances.
     */
    public enum Alliance
    {
        Red,
        Blue
    }   //enum Alliance

    // Global objects.
    public final TrcDbgTrace globalTracer = TrcDbgTrace.getGlobalTracer();
    public final FtcOpMode opMode;
    public final FtcDashboard dashboard;
    private final boolean mirroredField;
    public static FtcMatchInfo matchInfo = null;    // Initialized by the Autonomous OpMode.
    // Robot Drive.
    public FtcRobotBase.RobotInfo robotInfo = null;
    public FtcRobotBase robotBase = null;
    // Sensors.
    public final FtcRobotBattery battery;
    // Robot pose at the end of Autonomous, restored by the following TeleOp.
    private static TrcPose2D endOfAutoRobotPose = null;
    // Set by startMode. An OpMode stopped during init never starts, so stopMode must not save its pose.
    private boolean modeStarted = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param mirroredField specifies true if the field is mirrored between the alliances, false if it is symmetrical
     *        (rotated 180 degrees about the field center).
     * @param useBatteryMonitor specifies true to create the battery monitor, false otherwise.
     */
    protected FtcRobot(boolean mirroredField, boolean useBatteryMonitor)
    {
        opMode = FtcOpMode.getInstance();
        dashboard = FtcDashboard.getInstance();
        this.mirroredField = mirroredField;
        battery = useBatteryMonitor? new FtcRobotBattery(): null;
        speak("Init starting");
    }   //FtcRobot

    /**
     * This method sets the robot info and robot base created by the season's drive base. Call it first in the
     * season's robot constructor, because the other components may need them.
     *
     * @param robotInfo specifies the robot info.
     * @param robotBase specifies the robot base, null if there is no drive base.
     */
    protected void setRobotBase(FtcRobotBase.RobotInfo robotInfo, FtcRobotBase robotBase)
    {
        this.robotInfo = robotInfo;
        this.robotBase = robotBase;
    }   //setRobotBase

    /**
     * This method finishes the robot init. Call it last in the season's robot constructor, after creating all
     * subsystems. For TeleOp and Test, it initializes the subsystems: if Autonomous ran before, it restores the robot
     * pose at the end of Autonomous, otherwise it asks for localization. Autonomous initializes the subsystems itself
     * (subsystemsInit) after the auto choices are made.
     *
     * @param runMode specifies the robot run mode (Auto, TeleOp, Test).
     */
    protected void finishInit(TrcRobot.RunMode runMode)
    {
        if (runMode != TrcRobot.RunMode.AUTO_MODE)
        {
            if (endOfAutoRobotPose != null)
            {
                // Auto already localized the robot at start and odometry has been updating the robot pose since.
                // No need to localize again, just restore the robot pose saved at the end of Auto.
                subsystemsInit(runMode, false, false);
                if (robotBase != null)
                {
                    robotBase.driveBase.setFieldPosition(endOfAutoRobotPose);
                }
                globalTracer.traceInfo(moduleName, "Restore saved RobotPose=" + endOfAutoRobotPose);
            }
            else
            {
                // TeleOp is run standalone (without prior Auto), so the robot pose is unknown: localize.
                subsystemsInit(runMode, true, false);
            }
        }
        // Consume it so it's no longer valid for the next run.
        endOfAutoRobotPose = null;
        speak("Init complete");
    }   //finishInit

    /**
     * This method initializes all subsystems before the match starts. It enables odometry, calls initSubsystems for
     * the season's init, then zero calibrates all subsystems in Autonomous or if TeleOp is run without prior
     * Autonomous (no reason to zero calibrate again right after Autonomous).
     *
     * @param runMode specifies the robot run mode (Auto, TeleOp, Test).
     * @param doLocalization specifies true to localize the robot by vision, false to skip it.
     * @param localizePositionOnly specifies true to localize the robot position only (not heading), false otherwise.
     */
    public void subsystemsInit(TrcRobot.RunMode runMode, boolean doLocalization, boolean localizePositionOnly)
    {
        // Enable odometry for all OpModes. We may need odometry in TeleOp for auto-assist drive. This resets the
        // pose, so it must be done before the robot start position is set.
        if (robotBase != null)
        {
            robotBase.driveBase.setOdometryEnabled(true);
        }
        initSubsystems(runMode, doLocalization, localizePositionOnly);
        // endOfAutoRobotPose is only saved by an Auto that started, so TeleOp after an Auto stopped during init
        // (possibly mid-zero calibration) still zero calibrates.
        if (runMode == TrcRobot.RunMode.AUTO_MODE || endOfAutoRobotPose == null)
        {
            zeroCalibrate(null, null);
        }
    }   //subsystemsInit

    /**
     * This method is called by subsystemsInit to do the season's subsystem init (e.g. enable vision, localize the
     * robot, sync absolute encoders). The default does nothing.
     *
     * @param runMode specifies the robot run mode (Auto, TeleOp, Test).
     * @param doLocalization specifies true to localize the robot by vision, false to skip it.
     * @param localizePositionOnly specifies true to localize the robot position only (not heading), false otherwise.
     */
    protected void initSubsystems(TrcRobot.RunMode runMode, boolean doLocalization, boolean localizePositionOnly)
    {
    }   //initSubsystems

    /**
     * This method is called when the robot mode is about to start. It enables the IMU, the battery monitor and the
     * performance timers, and calls onStartMode for the season's start work.
     *
     * @param runMode specifies the robot mode it is about to start.
     */
    public void startMode(TrcRobot.RunMode runMode)
    {
        modeStarted = true;
        onStartMode(runMode);
        if (robotBase != null && robotBase.ftcImu != null)
        {
            robotBase.ftcImu.setEnabled(true);
            // Performance counters, could be disabled for competition. They give insight if Autonomous didn't
            // perform as expected.
            robotBase.ftcImu.setElapsedTimerEnabled(true);
        }
        TrcDigitalInput.setElapsedTimerEnabled(true);
        TrcMotor.setElapsedTimerEnabled(true);
        TrcServo.setElapsedTimerEnabled(true);
        if (battery != null)
        {
            battery.setEnabled(true);
        }
    }   //startMode

    /**
     * This method is called by startMode for the season's start work (e.g. end pre-match localization, start target
     * tracking). The default does nothing.
     *
     * @param runMode specifies the robot mode it is about to start.
     */
    protected void onStartMode(TrcRobot.RunMode runMode)
    {
    }   //onStartMode

    /**
     * This method is called when the robot mode is about to end. It cancels all operations, saves the robot pose at
     * the end of Autonomous, disables odometry, the IMU and the battery monitor, calls onStopMode for the season's
     * stop work and prints the performance timers.
     *
     * @param runMode specifies the robot mode it is about to stop.
     */
    public void stopMode(TrcRobot.RunMode runMode)
    {
        cancelAll();
        if (robotBase != null)
        {
            if (runMode == TrcRobot.RunMode.AUTO_MODE)
            {
                if (modeStarted)
                {
                    // Save the robot pose at the end of Autonomous so the following TeleOp can restore it.
                    endOfAutoRobotPose = robotBase.driveBase.getFieldPosition();
                    globalTracer.traceInfo(moduleName, "Saved robot pose=" + endOfAutoRobotPose);
                }
                else
                {
                    globalTracer.traceInfo(moduleName, "Auto stopped during init, robot pose not saved.");
                }
            }
            robotBase.driveBase.setOdometryEnabled(false);
            if (robotBase.ftcImu != null)
            {
                robotBase.ftcImu.setEnabled(false);
            }
        }
        if (battery != null)
        {
            battery.setEnabled(false);
        }
        onStopMode(runMode);
        // Print all performance counters.
        if (robotBase != null && robotBase.ftcImu != null)
        {
            robotBase.ftcImu.printElapsedTime(globalTracer);
            robotBase.ftcImu.setElapsedTimerEnabled(false);
        }
        TrcDigitalInput.printElapsedTime(globalTracer);
        TrcDigitalInput.setElapsedTimerEnabled(false);
        TrcMotor.printElapsedTime(globalTracer);
        TrcMotor.setElapsedTimerEnabled(false);
        TrcServo.printElapsedTime(globalTracer);
        TrcServo.setElapsedTimerEnabled(false);
    }   //stopMode

    /**
     * This method is called by stopMode for the season's stop work (e.g. disable vision, turn LEDs off). The default
     * does nothing.
     *
     * @param runMode specifies the robot mode it is about to stop.
     */
    protected void onStopMode(TrcRobot.RunMode runMode)
    {
    }   //onStopMode

    /**
     * This method is called periodically on the main robot thread. Override it for code that must run regardless of
     * the robot mode (Autonomous or TeleOp). The default does nothing.
     *
     * @param elapsedTime specifies the elapsed time since the mode started.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    public void periodic(double elapsedTime, boolean slowPeriodicLoop)
    {
    }   //periodic

    /**
     * This method cancels all pending operations and releases the ownership of all subsystems.
     */
    public void cancelAll()
    {
        globalTracer.traceInfo(moduleName, "Cancel all operations.");
        TrcCommand.cancelAll();
        TrcAutoTask.cancelAllTasks();
        if (robotBase != null) robotBase.cancel();
        TrcSubsystem.cancelAll();
    }   //cancelAll

    /**
     * This method zero calibrates all subsystems.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done, can be null if not
     *        provided.
     */
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        globalTracer.traceInfo(moduleName, "Zero calibrate all subsystems.");
        TrcSubsystem.zeroCalibrateAll(owner, completionEvent);
    }   //zeroCalibrate

    /**
     * This method retracts all appendages for robot high speed traveling.
     */
    public void turtle()
    {
        globalTracer.traceInfo(moduleName, "Turtle mode.");
        TrcSubsystem.resetStateAll();
    }   //turtle

    /**
     * This method relocalizes the robot by resetting its field pose to a known field position (e.g. an alliance-wall
     * corner). The robot must already be physically at that position.
     *
     * @param alliance specifies the alliance to convert the pose to.
     * @param bluePose specifies the known robot pose in the blue alliance.
     */
    public void relocalizeToPose(Alliance alliance, TrcPose2D bluePose)
    {
        if (robotBase != null)
        {
            TrcPose2D pose = adjustPoseByAlliance(alliance, bluePose);
            robotBase.driveBase.setFieldPosition(pose);
            globalTracer.traceInfo(moduleName, "Relocalize: alliance=" + alliance + ", pose=" + pose);
        }
    }   //relocalizeToPose

    /**
     * This method converts the given blue alliance pose to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param relativePose specifies true if the pose is relative (a robot-relative displacement from another pose),
     *        false if it is an absolute field pose.
     * @param pose specifies the pose in the blue alliance in inches and degrees.
     * @return pose converted to the specified alliance in inches and degrees.
     */
    public TrcPose2D adjustPoseByAlliance(Alliance alliance, boolean relativePose, TrcPose2D pose)
    {
        TrcPose2D newPose = pose.clone();

        if (alliance == Alliance.Red)
        {
            if (relativePose)
            {
                if (mirroredField)
                {
                    // Robot-relative displacement on a mirrored field: left becomes right.
                    newPose.y = -newPose.y;
                    newPose.angle = -newPose.angle;
                }
            }
            else if (mirroredField)
            {
                // Field is mirrored between the alliances.
                // Flip X, same Y. Heading left becomes right and right becomes left.
                newPose.x = -newPose.x;
                newPose.angle = 180.0 - newPose.angle;
            }
            else
            {
                // Field is symmetrical.
                // Flip X, Flip Y. Heading flips 180-degree.
                newPose.x = -newPose.x;
                newPose.y = -newPose.y;
                newPose.angle = (newPose.angle + 180.0) % 360.0;
            }
        }

        return newPose;
    }   //adjustPoseByAlliance

    /**
     * This method converts the given blue alliance absolute field pose to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param pose specifies the pose in the blue alliance in inches and degrees.
     * @return pose converted to the specified alliance in inches and degrees.
     */
    public TrcPose2D adjustPoseByAlliance(Alliance alliance, TrcPose2D pose)
    {
        return adjustPoseByAlliance(alliance, false, pose);
    }   //adjustPoseByAlliance

    /**
     * This method converts the given blue alliance absolute field pose to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param x specifies x position in the blue alliance in inches.
     * @param y specifies y position in the blue alliance in inches.
     * @param heading specifies heading in the blue alliance in degrees.
     * @return pose converted to the specified alliance in inches and degrees.
     */
    public TrcPose2D adjustPoseByAlliance(Alliance alliance, double x, double y, double heading)
    {
        return adjustPoseByAlliance(alliance, false, new TrcPose2D(x, y, heading));
    }   //adjustPoseByAlliance

    /**
     * This method converts the given blue alliance poses (e.g. a path) to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param relativePose specifies true if the poses are relative (displacements), false if they are absolute
     *        field poses.
     * @param poses specifies the poses in the blue alliance in inches and degrees.
     * @return poses converted to the specified alliance in inches and degrees.
     */
    public TrcPose2D[] adjustPathByAlliance(Alliance alliance, boolean relativePose, TrcPose2D... poses)
    {
        TrcPose2D[] newPoses = new TrcPose2D[poses.length];

        for (int i = 0; i < poses.length; i++)
        {
            newPoses[i] = adjustPoseByAlliance(alliance, relativePose, poses[i]);
        }

        return newPoses;
    }   //adjustPathByAlliance

    /**
     * This method converts the given blue alliance absolute field poses (e.g. a path) to the specified alliance.
     *
     * @param alliance specifies the alliance to convert to.
     * @param poses specifies the poses in the blue alliance in inches and degrees.
     * @return poses converted to the specified alliance in inches and degrees.
     */
    public TrcPose2D[] adjustPathByAlliance(Alliance alliance, TrcPose2D... poses)
    {
        return adjustPathByAlliance(alliance, false, poses);
    }   //adjustPathByAlliance

    /**
     * This method adjusts the given pose by the given x and y offsets in the pose's own frame (e.g. to approach a
     * target from a distance).
     *
     * @param pose specifies the pose that needs adjustment.
     * @param xOffset specifies the x offset in inches.
     * @param yOffset specifies the y offset in inches.
     * @return adjusted pose.
     */
    public TrcPose2D adjustPoseByOffset(TrcPose2D pose, double xOffset, double yOffset)
    {
        return pose.addRelativePose(new TrcPose2D(xOffset, yOffset, 0.0));
    }   //adjustPoseByOffset

    /**
     * This method sends the text string to the Driver Station to be spoken using text to speech.
     *
     * @param sentence specifies the sentence to be spoken by the Driver Station.
     */
    public void speak(String sentence)
    {
        opMode.telemetry.speak(sentence);
    }   //speak

}   //class FtcRobot
