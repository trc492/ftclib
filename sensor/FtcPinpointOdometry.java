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

package ftclib.sensor;

import androidx.annotation.NonNull;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import ftclib.robotcore.FtcOpMode;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDbgTrace;
import trclib.sensor.TrcDriveBaseOdometry;
import trclib.timer.TrcTimer;

/**
 * This class implements a wrapper to the GoBilda Pinpoint Odometry Computer that supports two Odometry wheels and
 * a built-in IMU.
 * <p>
 * The Pinpoint frame, as marked on the device, is X forward, Y left, counter-clockwise positive: the same axes as
 * TRC, so poses and velocities pass through and only the units are converted.
 */
public class FtcPinpointOdometry implements TrcDriveBaseOdometry
{
    public static class Config
    {
        private double xPodYOffset = 0.0, yPodXOffset = 0.0;
        private GoBildaPinpointDriver.GoBildaOdometryPods gobildaPodType = null;
        private double encoderCountsPerMm = 1.0;
        private boolean xPodEncoderInverted = false, yPodEncoderInverted = false;

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @NonNull
        @Override
        public String toString()
        {
            return "{xPodYOffset=" + xPodYOffset +
                   ",yPodXOffset=" + yPodXOffset +
                   ",gobildaPodType=" + gobildaPodType +
                   ",encRes=" + encoderCountsPerMm +
                   ",xPodEncoderInverted=" + xPodEncoderInverted +
                   ",yPodEncoderInverted=" + yPodEncoderInverted + "}";
        }   //toString

        /**
         * This method sets the Odometry pod offsets from the robot center.
         *
         * @param xPodYOffset specifies the sideways offset of the X (forward) pod from robot center in mm, left
         *        positive.
         * @param yPodXOffset specifies the forward offset of the Y (strafe) pod from robot center in mm, forward
         *        positive.
         * @return this object for chaining.
         */
        public Config setPodOffsets(double xPodYOffset, double yPodXOffset)
        {
            this.xPodYOffset = xPodYOffset;
            this.yPodXOffset = yPodXOffset;
            return this;
        }   //setPodOffsets

        /**
         * This method sets the Odometry pod encoder resolution.
         *
         * @param podType specifies the Gobilda pod type.
         * @return this object for chaining.
         */
        public Config setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods podType)
        {
            this.gobildaPodType = podType;
            return this;
        }   //setEncoderResolution

        /**
         * This method sets the Odometry pod encoder resolution.
         *
         * @param encCountsPerMm specifies encoder resolution in counts per mm.
         * @return this object for chaining.
         */
        public Config setEncoderResolution(double encCountsPerMm)
        {
            this.encoderCountsPerMm = encCountsPerMm;
            return this;
        }   //setEncoderResolution

        /**
         * This method sets the Odometry pod encoder directions.
         *
         * @param xPodInverted specifies true to invert the X (forward) pod encoder direction, false otherwise.
         * @param yPodInverted specifies true to invert the Y (strafe) pod encoder direction, false otherwise.
         * @return this object for chaining.
         */
        public Config setEncodersInverted(boolean xPodInverted, boolean yPodInverted)
        {
            this.xPodEncoderInverted = xPodInverted;
            this.yPodEncoderInverted = yPodInverted;
            return this;
        }   //setEncodersInverted

    }   //class Config

    // A bad read (NaN or infinite value) is traced at most once per interval, with the number of bad reads so far.
    private static final double BAD_READ_TRACE_INTERVAL = 1.0;  // in seconds
    // Heading check against a reference IMU, off unless enableHeadingCheck is called.
    private static final double HEADING_CHECK_INTERVAL = 0.1;   // in seconds
    private static final double HEADING_DRIFT_THRESHOLD = 3.0;  // in degrees
    // Reset detection: a Pinpoint reboot (e.g. a brownout) resets its pose to 0,0,0 (field center, heading 0). A read
    // near 0,0,0 that is also an impossible jump from the last good pose in one update is treated as a reset.
    private static final double RESET_POSE_TOLERANCE = 6.0;     // in inches, distance from 0,0
    private static final double RESET_HEADING_TOLERANCE = 10.0; // in degrees, from heading 0
    private static final double RESET_JUMP_DISTANCE = 12.0;     // in inches
    private static final double RESET_JUMP_ANGLE = 30.0;        // in degrees

    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final GoBildaPinpointDriver ppOdo;
    private int badReadCount = 0;
    private double nextBadReadTraceTime = 0.0;
    private IMU refImu = null;
    private boolean correctHeading = false;
    private double nextHeadingCheckTime = 0.0;
    private Double headingOffsetBaseline = null;
    private volatile boolean rebaselineHeading = false;
    private int headingDriftCount = 0;
    private TrcPose2D lastGoodPose = null;
    private volatile boolean positionWritten = false;
    private volatile TrcPose2D restoredPose = null;
    private int resetCount = 0;
    private boolean inReset = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param hardwareMap specifies the global hardware map.
     * @param instanceName specifies the instance name.
     * @param config specifies the sensor configuration.
     */
    public FtcPinpointOdometry(HardwareMap hardwareMap, String instanceName, Config config)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.ppOdo = hardwareMap.get(GoBildaPinpointDriver.class, instanceName);
        ppOdo.setOffsets(config.xPodYOffset, config.yPodXOffset, DistanceUnit.MM);
        if (config.gobildaPodType != null)
        {
            ppOdo.setEncoderResolution(config.gobildaPodType);
        }
        else
        {
            ppOdo.setEncoderResolution(config.encoderCountsPerMm, DistanceUnit.MM);
        }
        ppOdo.setEncoderDirections(
            config.xPodEncoderInverted?
                GoBildaPinpointDriver.EncoderDirection.REVERSED: GoBildaPinpointDriver.EncoderDirection.FORWARD,
            config.yPodEncoderInverted?
                GoBildaPinpointDriver.EncoderDirection.REVERSED: GoBildaPinpointDriver.EncoderDirection.FORWARD);
        ppOdo.resetPosAndIMU();
    }   //FtcPinpointOdometry

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param config specifies the sensor configuration.
     */
    public FtcPinpointOdometry(String instanceName, Config config)
    {
        this(FtcOpMode.getInstance().hardwareMap, instanceName, config);
    }   //FtcPinpointOdometry

    /**
     * This method returns the instance name.
     *
     * @return instance name.
     */
    @NonNull
    @Override
    public String toString()
    {
        return instanceName;
    }   //toString

    /**
     * This method enables checking the Pinpoint heading against a reference IMU, such as the built-in IMU of the
     * Control Hub. Every HEADING_CHECK_INTERVAL seconds, it compares how much each heading has changed since the
     * baseline, which is taken when the check starts and again after every setPosition or reset. If they differ by
     * more than HEADING_DRIFT_THRESHOLD degrees, it logs an error and, if correctHeading is true, writes the heading
     * derived from the reference IMU into the Pinpoint, so the Pinpoint integrates x/y with the corrected heading from
     * then on. The reference IMU is read here only; it is not used by the drive base.
     *
     * @param imuName specifies the reference IMU name in the robot configuration.
     * @param logoDirection specifies the direction of the printed logo on the hub.
     * @param usbDirection specifies the direction of the USB port on the hub.
     * @param correctHeading specifies true to correct the Pinpoint heading on drift, false to only log it.
     */
    public void enableHeadingCheck(
        String imuName, RevHubOrientationOnRobot.LogoFacingDirection logoDirection,
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection, boolean correctHeading)
    {
        IMU imu = FtcOpMode.getInstance().hardwareMap.get(IMU.class, imuName);

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logoDirection, usbDirection)));
        this.correctHeading = correctHeading;
        headingOffsetBaseline = null;
        refImu = imu;
        tracer.traceInfo(
            instanceName, "Heading check enabled: refImu=%s, correctHeading=%s", imuName, correctHeading);
    }   //enableHeadingCheck

    /**
     * This method returns the number of times the heading check found the Pinpoint heading drifting from the
     * reference IMU.
     *
     * @return number of heading drifts detected.
     */
    public int getHeadingDriftCount()
    {
        return headingDriftCount;
    }   //getHeadingDriftCount

    /**
     * This method returns the number of times the Pinpoint was detected to have reset (e.g. rebooted after a
     * brownout) and its pose was restored.
     *
     * @return number of resets detected.
     */
    public int getResetCount()
    {
        return resetCount;
    }   //getResetCount

    /**
     * This method checks if the Pinpoint has reset: the pose is near 0,0,0 and is an impossible jump from the last
     * good pose in one update. If so, it writes the last good pose back. x/y lose the travel during the outage and
     * the IMU may have a new bias from calibrating while moving, which the heading check (if enabled) catches.
     *
     * @param pose specifies the pose just read.
     * @return true if a reset was detected and the last good pose restored, false otherwise.
     */
    private boolean checkReset(TrcPose2D pose)
    {
        boolean reset = false;

        if (positionWritten)
        {
            // The position was just set (setPosition or reset), a jump is expected.
            positionWritten = false;
            inReset = false;
            lastGoodPose = pose;
        }
        else if (lastGoodPose != null &&
                 Math.hypot(pose.x, pose.y) < RESET_POSE_TOLERANCE &&
                 Math.abs(wrapAngle(pose.angle)) < RESET_HEADING_TOLERANCE &&
                 (Math.hypot(pose.x - lastGoodPose.x, pose.y - lastGoodPose.y) > RESET_JUMP_DISTANCE ||
                  Math.abs(wrapAngle(pose.angle - lastGoodPose.angle)) > RESET_JUMP_ANGLE))
        {
            if (!inReset)
            {
                // Count and log once per reset. While the Pinpoint is still calibrating after a reboot, the write may
                // not stick and later reads are near 0,0,0 again: keep restoring without logging each one.
                inReset = true;
                resetCount++;
                tracer.traceErr(
                    instanceName,
                    "Pinpoint reset suspected (count=%d): status=%s, pose=%s, restoring lastGoodPose=%s.",
                    resetCount, ppOdo.getDeviceStatus(), pose, lastGoodPose);
            }
            writePosition(lastGoodPose);
            // The cache still has the reset pose until the next update, return the restored pose until then.
            restoredPose = lastGoodPose.clone();
            reset = true;
        }
        else
        {
            inReset = false;
            lastGoodPose = pose;
        }

        return reset;
    }   //checkReset

    /**
     * This method checks the Pinpoint heading against the reference IMU and corrects it if enabled. It is called
     * after every good read but runs only every HEADING_CHECK_INTERVAL seconds.
     */
    private void checkHeading()
    {
        double currTime = TrcTimer.getCurrentTime();

        if (currTime >= nextHeadingCheckTime)
        {
            nextHeadingCheckTime = currTime + HEADING_CHECK_INTERVAL;
            TrcPose2D ppPose = getPosition();
            // Both headings in degrees, counter-clockwise positive (Pinpoint and SDK IMU yaw are the same as TRC).
            double imuHeading = refImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            double headingOffset = wrapAngle(ppPose.angle - imuHeading);

            if (rebaselineHeading || headingOffsetBaseline == null)
            {
                rebaselineHeading = false;
                headingOffsetBaseline = headingOffset;
            }
            else
            {
                double drift = wrapAngle(headingOffset - headingOffsetBaseline);

                if (Math.abs(drift) > HEADING_DRIFT_THRESHOLD)
                {
                    headingDriftCount++;
                    tracer.traceErr(
                        instanceName,
                        "Pinpoint heading drift (count=%d): ppHeading=%.1f, imuHeading=%.1f, drift=%.1f deg, %s.",
                        headingDriftCount, ppPose.angle, imuHeading, drift,
                        correctHeading? "corrected": "not corrected");
                    if (correctHeading)
                    {
                        // Keep x/y, correct the heading back to the baseline offset from the reference IMU.
                        ppPose.angle -= drift;
                        writePosition(ppPose);
                    }
                    else
                    {
                        // Log only: re-baseline so the next error is logged after another threshold of drift.
                        headingOffsetBaseline = headingOffset;
                    }
                }
            }
        }
    }   //checkHeading

    /**
     * This method wraps an angle to the range of -180 to 180 degrees.
     *
     * @param angle specifies the angle in degrees.
     * @return wrapped angle in degrees.
     */
    private static double wrapAngle(double angle)
    {
        angle %= 360.0;
        if (angle > 180.0)
        {
            angle -= 360.0;
        }
        else if (angle < -180.0)
        {
            angle += 360.0;
        }

        return angle;
    }   //wrapAngle

    //
    // Implements TrcDriveBaseOdometry interface.
    //

    /**
     * This method is called once at the beginning of the INPUT_TASK loop. Odometry device can update their cache
     * at this time.
     */
    @Override
    public void updateCache()
    {
        restoredPose = null;
        ppOdo.update();
        if (ppOdo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ)
        {
            // Trace the raw device data of the bad read to help find the cause (device fault, bad I2C read, etc).
            double currTime = TrcTimer.getCurrentTime();

            badReadCount++;
            if (currTime >= nextBadReadTraceTime)
            {
                nextBadReadTraceTime = currTime + BAD_READ_TRACE_INTERVAL;
                tracer.traceErr(
                    instanceName,
                    "Bad Pinpoint read (count=%d): status=%s, loopTime=%d usec, encX=%d, encY=%d; the driver kept " +
                    "the previous posX=%f mm, posY=%f mm, heading=%f rad, velX=%f mm/s, velY=%f mm/s, " +
                    "headingVel=%f rad/s",
                    badReadCount, ppOdo.getDeviceStatus(), ppOdo.getLoopTime(), ppOdo.getEncoderX(),
                    ppOdo.getEncoderY(), ppOdo.getPosX(DistanceUnit.MM), ppOdo.getPosY(DistanceUnit.MM),
                    ppOdo.getHeading(UnnormalizedAngleUnit.RADIANS), ppOdo.getVelX(DistanceUnit.MM),
                    ppOdo.getVelY(DistanceUnit.MM), ppOdo.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
            }
        }
        else if (!checkReset(getPosition()) && refImu != null)
        {
            checkHeading();
        }
    }   //updateCache

    /**
     * This method resets the DriveBase position.
     */
    @Override
    public void reset()
    {
        ppOdo.setPosition(new Pose2D(DistanceUnit.INCH, 0.0, 0.0, AngleUnit.DEGREES, 0.0));
        positionWritten = true;
        rebaselineHeading = true;
    }   //reset

    /**
     * This method returns the DriveBase position.
     *
     * @return DriveBase position.
     */
    @Override
    public TrcPose2D getPosition()
    {
        TrcPose2D restored = restoredPose;
        if (restored != null)
        {
            return restored.clone();
        }

        Pose2D ppPose = ppOdo.getPosition();
        return new TrcPose2D(
            ppPose.getX(DistanceUnit.INCH), ppPose.getY(DistanceUnit.INCH), ppPose.getHeading(AngleUnit.DEGREES));
    }   //getPosition

    /**
     * This method sets the DriveBase position.
     *
     * @param pose specifies the DriveBase position.
     */
    @Override
    public void setPosition(TrcPose2D pose)
    {
        writePosition(pose);
        // The position was set from outside (e.g. relocalization): don't treat the jump as a reset, and take a new
        // heading check baseline.
        positionWritten = true;
        rebaselineHeading = true;
    }   //setPosition

    /**
     * This method writes the DriveBase position to the Pinpoint.
     *
     * @param pose specifies the DriveBase position.
     */
    private void writePosition(TrcPose2D pose)
    {
        ppOdo.setPosition(new Pose2D(DistanceUnit.INCH, pose.x, pose.y, AngleUnit.DEGREES, pose.angle));
    }   //writePosition

    /**
     * This method returns the DriveBase velocity.
     *
     * @return DriveBase velocity.
     */
    @Override
    public TrcPose2D getVelocity()
    {
        return new TrcPose2D(
            ppOdo.getVelX(DistanceUnit.INCH), ppOdo.getVelY(DistanceUnit.INCH),
            ppOdo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
    }   //getVelocity

}   //class FtcPinpointOdometry
