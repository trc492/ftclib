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

import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.PrintStream;
import java.util.Arrays;
import java.util.Scanner;

import ftclib.driverio.FtcDashboard;
import ftclib.motor.FtcMotorActuator;
import ftclib.sensor.FtcAnalogEncoder;
import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.drivebase.TrcSwerveDrive;
import trclib.drivebase.TrcSwerveModule;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.sensor.TrcEncoder;
import trclib.timer.TrcTimer;

/**
 * This class creates the FtcSwerve drive base subsystem that consists of wheel motors and related objects for
 * driving a swerve robot.
 */
public class FtcSwerveBase extends FtcRobotBase
{
    /**
     * This class contains Swerve Robot Info.
     */
    public static class SwerveInfo extends RobotInfo
    {
        // Steer Encoder parameters.
        public String[] steerEncoderNames = null;
        public boolean[] steerEncoderInverted = null;
        public double[] steerEncoderZeros = null;
        public String steerZerosFilePath = null;
        // Steer Motor parameters.
        public FtcMotorActuator.MotorType steerMotorType = null;
        public String[] steerMotorNames = null;
        public boolean[] steerMotorInverted = null;
        // Swerve Parameters.
        public TrcSwerveDrive.SwerveParams swerveParams = null;
        // Swerve Module parameters.
        public String[] swerveModuleNames = null;

        /**
         * This method sets steer encoder info.
         *
         * @param names specifies the encoder names.
         * @param inverted specifies whether the steer encoders are inverted.
         * @param zeroOffsets specifies the zero offset of each encoder.
         * @param zeroOffsetFilePath specifies the zero offseet file path to read/write zero offset data.
         * @return this object for chaining.
         */
        public SwerveInfo setSteerEncoderInfo(
            String[] names, boolean[] inverted, double[] zeroOffsets, String zeroOffsetFilePath)
        {
            this.steerEncoderNames = names;
            this.steerEncoderInverted = inverted;
            this.steerEncoderZeros = zeroOffsets;
            this.steerZerosFilePath = zeroOffsetFilePath;
            return this;
        }   //setSteerEncoderInfo

        /**
         * This method sets the steer motor info.
         *
         * @param motorType specifies the steer motor type.
         * @param motorNames specifies the steer motor names.
         * @param motorInverted specifies whether the steer motors are inverted.
         * @return this object for chaining.
         */
        public SwerveInfo setSteerMotorInfo(
            FtcMotorActuator.MotorType motorType, String[] motorNames, boolean[] motorInverted)
        {
            this.steerMotorType = motorType;
            this.steerMotorNames = motorNames;
            this.steerMotorInverted = motorInverted;
            return this;
        }   //setSteerMotorInfo

        /**
         * This method sets the Swerve specific parameters.
         *
         * @param swerveParams specifies the swerve tune parameters.
         * @return this object for chaining.
         */
        public SwerveInfo setSwerveParams(TrcSwerveDrive.SwerveParams swerveParams)
        {
            this.swerveParams = swerveParams;
            return this;
        }   //setSwerveParams

        /**
         * This method sets the swerve module names.
         *
         * @param moduleNames specifies swerve module names.
         * @return this object for chaining.
         */
        public SwerveInfo setSwerveModuleNames(String... moduleNames)
        {
            this.swerveModuleNames = moduleNames;
            return this;
        }   //setSwerveModuleNames

    }   //class SwerveInfo

    private static final String moduleName = FtcSwerveBase.class.getSimpleName();

    public final TrcDbgTrace tracer;
    public final SwerveInfo swerveInfo;
    public final TrcEncoder[] steerEncoders;
    public final TrcMotor[] steerMotors;
    public final TrcSwerveModule[] swerveModules;
    private final FtcDashboard dashboard;

    // Steer zero calibration: sums of the sine and cosine of each steer encoder's raw reading (as an angle), so the
    // average is a circular mean that works across the encoder's wrap point.
    private final double[] calSteerSin;
    private final double[] calSteerCos;
    private int steerZeroCalibrationCount = 0;
    // Timed steer zero calibration: the task sampling the steer encoders, and when the sampling ends (null if not
    // running).
    private TrcTaskMgr.TaskObject steerZeroCalTaskObj = null;
    private Double steerZeroCalEndTime = null;
    private String xModeOwner = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param swerveInfo specifies the Swerve Robot Info.
     */
    public FtcSwerveBase(SwerveInfo swerveInfo)
    {
        super(swerveInfo);
        this.tracer = new TrcDbgTrace();
        this.swerveInfo = swerveInfo;
        // The parent class FtcRobotBase is creating all the drive motors with generic parameters (e.g. Brake mode
        // on with VoltageComp).
        steerEncoders = createSteerEncoders();
        calSteerSin = new double[steerEncoders.length];
        calSteerCos = new double[steerEncoders.length];
        steerMotors = createSteerMotors();
        swerveModules = createSwerveModules();
        TrcSwerveDrive driveBase = new TrcSwerveDrive(
            ftcImu, swerveInfo.wheelBaseWidth, swerveInfo.wheelBaseLength,
            swerveModules[MotorIndex.FrontLeft.value], swerveModules[MotorIndex.FrontRight.value],
            swerveModules[MotorIndex.BackLeft.value], swerveModules[MotorIndex.BackRight.value]);
        super.configDriveBase(driveBase);
        this.dashboard = FtcDashboard.getInstance();
    }   //FtcSwerveBase

    /**
     * This method creates and configures all steer encoders.
     *
     * @return an array of created steer encoders.
     */
    private TrcEncoder[] createSteerEncoders()
    {
        FtcAnalogEncoder[] encoders = new FtcAnalogEncoder[swerveInfo.steerEncoderNames.length];

        for (int i = 0; i < encoders.length; i++)
        {
            // This assumes the encoder is mounted 1:1 gear ratio to the steering axle.
            encoders[i] = new FtcAnalogEncoder(swerveInfo.steerEncoderNames[i], true);
            encoders[i].setInverted(swerveInfo.steerEncoderInverted[i]);
            // Enable Wrap Value converter.
            encoders[i].setEnabled(true);
        }

        return encoders;
    }   //createSteerEncoders

    /**
     * This method creates and configures all steer motors.
     *
     * @return an array of created steer motors.
     */
    private TrcMotor[] createSteerMotors()
    {
        TrcMotor[] motors = new TrcMotor[swerveInfo.steerMotorNames.length];
        double[] steerEncZeros = readSteeringCalibrationData();

        for (int i = 0; i < motors.length; i++)
        {
            FtcMotorActuator.Params motorParams= new FtcMotorActuator.Params()
                .setMotor(
                    swerveInfo.steerMotorNames[i], swerveInfo.steerMotorType, swerveInfo.steerMotorInverted[i], true,
                    false)
                .setExternalEncoder(steerEncoders[i], swerveInfo.steerEncoderInverted[i]);
            motors[i] = new FtcMotorActuator(motorParams).getMotor();
            motors[i].setPositionSensorScaleAndOffset(360.0, 0.0, steerEncZeros[i]);
            motors[i].setPositionPidParameters(swerveInfo.swerveParams.steerMotorPidParams, null);
        }

        return motors;
    }   //createSteerMotors

    /**
     * This method creates and configures all swerve modules.
     *
     * @return an array of created swerve modules.
     */
    private TrcSwerveModule[] createSwerveModules()
    {
        TrcSwerveModule[] modules = new TrcSwerveModule[swerveInfo.swerveModuleNames.length];

        for (int i = 0; i < modules.length; i++)
        {
            modules[i] = new TrcSwerveModule(swerveInfo.swerveModuleNames[i], driveMotors[i], steerMotors[i]);
        }

        return modules;
    }   //createSwerveModules

    /**
     * This method sets the steering angle of all swerve modules.
     *
     * @param angle specifies the steer angle.
     * @param optimize specifies true to optimize (only turns within +/- 90 degrees), false otherwse.
     * @param hold specifies true to hold the angle, false otherwise.
     */
    public void setSteerAngle(double angle, boolean optimize, boolean hold)
    {
        for (TrcSwerveModule module: swerveModules)
        {
            module.setSteerAngle(angle, optimize, hold);
        }
    }   //setSteerAngle

    /**
     * This method set all the wheels into an X configuration so that nobody can bump us out of position. If owner
     * is specifies, it will acquire execlusive ownership of the drivebase on behalf of the specified owner. On
     * disable, it will release the ownership.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param enabled   specifies true to enable anti-defense mode, false to disable.
     */
    public void setXModeEnabled(String owner, boolean enabled)
    {
        if (enabled)
        {
            if (owner != null && !driveBase.hasOwnership(owner) && driveBase.acquireExclusiveAccess(owner))
            {
                xModeOwner = owner;
            }

            ((TrcSwerveDrive) driveBase).setXMode(owner);
        }
        else if (xModeOwner != null)
        {
            driveBase.releaseExclusiveAccess(xModeOwner);
            xModeOwner = null;
        }
    }   //setXModeEnabled

    /**
     * This method displays the steer zero calibration progress to the dashboard: the sample count, and for each steer
     * encoder its raw reading and the zero averaged so far.
     *
     * @param lineNum specifies the starting line number to display the info on the dashboard.
     * @return updated line number to the next available line on the dashboard.
     */
    public int displaySteerZeroCalibration(int lineNum)
    {
        if (steerZeroCalibrationCount > 0)
        {
            double[] zeros = getSteerZeroCalibration();

            dashboard.displayPrintf(lineNum++, "Count = %d", steerZeroCalibrationCount);
            for (int i = 0; i < steerEncoders.length; i++)
            {
                dashboard.displayPrintf(
                    lineNum++, "Encoder: %s=%.3f/%f",
                    swerveInfo.steerEncoderNames[i], steerEncoders[i].getRawPosition(), zeros[i]);
            }
        }

        return lineNum;
    }   //displaySteerZeroCalibration

    /**
     * This method starts the steer zero calibration: all wheels must be pointing straight forward. While it runs,
     * call runSteeringCalibration periodically to sample the steer encoders.
     */
    public void startSteeringCalibration()
    {
        steerZeroCalibrationCount = 0;
        Arrays.fill(calSteerSin, 0.0);
        Arrays.fill(calSteerCos, 0.0);
    }   //startSteeringCalibration

    /**
     * This method starts a timed steer zero calibration: all wheels must be pointing straight forward. A task on the
     * main robot thread samples the steer encoders for the given time, then saves and applies the zeros (see
     * stopSteeringCalibration).
     *
     * @param sampleTime specifies how long to sample the steer encoders in seconds.
     */
    public void startSteeringCalibration(double sampleTime)
    {
        startSteeringCalibration();
        steerZeroCalEndTime = TrcTimer.getCurrentTime() + sampleTime;
        if (steerZeroCalTaskObj == null)
        {
            steerZeroCalTaskObj = TrcTaskMgr.createTask(moduleName + ".steerZeroCalTask", this::steerZeroCalTask);
        }
        steerZeroCalTaskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
    }   //startSteeringCalibration

    /**
     * This method checks if a timed steer zero calibration is running.
     *
     * @return true if a timed steer zero calibration is running, false otherwise.
     */
    public boolean isSteeringCalibrationActive()
    {
        return steerZeroCalEndTime != null;
    }   //isSteeringCalibrationActive

    /**
     * This method samples the steer encoders periodically on the main robot thread until the sample time of a timed
     * steer zero calibration is over, then saves and applies the zeros.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void steerZeroCalTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        runSteeringCalibration();
        if (TrcTimer.getCurrentTime() >= steerZeroCalEndTime)
        {
            stopSteeringCalibration();
        }
    }   //steerZeroCalTask

    /**
     * This method stops the task of a timed steer zero calibration if it is running.
     */
    private void stopSteerZeroCalTask()
    {
        if (steerZeroCalEndTime != null)
        {
            steerZeroCalTaskObj.unregisterTask();
            steerZeroCalEndTime = null;
        }
    }   //stopSteerZeroCalTask

    /**
     * This method is called periodically to sample the steer encoders for averaging the zero positions.
     */
    public void runSteeringCalibration()
    {
        for (int i = 0; i < steerEncoders.length; i++)
        {
            double angle = steerEncoders[i].getRawPosition()*2.0*Math.PI;

            calSteerSin[i] += Math.sin(angle);
            calSteerCos[i] += Math.cos(angle);
        }
        steerZeroCalibrationCount++;
    }   //runSteeringCalibration

    /**
     * This method returns the steer zeros averaged so far: the circular mean of each steer encoder's raw readings,
     * in raw units (0.0 to 1.0).
     * <p>
     * A plain average fails when a wheel's forward position is at the encoder's wrap point: readings jittering
     * between 0.99 and 0.01 average to 0.50, half a turn off. The circular mean treats each reading as a point on a
     * circle (the tip of a clock hand: cos and sin of the reading as an angle), averages the points, and takes the
     * angle of the average point (atan2). Points at 0.99 and 0.01 sit on either side of 12 o'clock, so their average
     * is at 12 o'clock, i.e. 0.00.
     * </p>
     *
     * @return steer zeros averaged so far, null if no sample has been taken.
     */
    public double[] getSteerZeroCalibration()
    {
        double[] zeros = null;

        if (steerZeroCalibrationCount > 0)
        {
            zeros = new double[steerEncoders.length];
            for (int i = 0; i < zeros.length; i++)
            {
                double zero = Math.atan2(calSteerSin[i], calSteerCos[i])/(2.0*Math.PI);
                zeros[i] = zero < 0.0? zero + 1.0: zero;
            }
        }

        return zeros;
    }   //getSteerZeroCalibration

    /**
     * This method stops the steer zero calibration. It saves the averaged zeros to the calibration data file, which
     * the next OpMode reads, and applies them to the steer motors right away.
     *
     * @return true if the zeros were saved and applied, false if no sample was taken (nothing is saved).
     */
    public boolean stopSteeringCalibration()
    {
        double[] zeros = getSteerZeroCalibration();
        boolean success = zeros != null;

        stopSteerZeroCalTask();
        steerZeroCalibrationCount = 0;
        if (success)
        {
            saveSteeringCalibrationData(zeros);
            for (int i = 0; i < steerMotors.length; i++)
            {
                steerMotors[i].setPositionSensorScaleAndOffset(360.0, 0.0, zeros[i]);
            }
            tracer.traceInfo(moduleName, "Steer zeros saved and applied: %s", Arrays.toString(zeros));
        }
        else
        {
            tracer.traceWarn(moduleName, "Steer zero calibration stopped without samples, nothing saved.");
        }

        return success;
    }   //stopSteeringCalibration

    /**
     * This method cancels the steer zero calibration without saving or applying anything.
     */
    public void cancelSteeringCalibration()
    {
        stopSteerZeroCalTask();
        steerZeroCalibrationCount = 0;
    }   //cancelSteeringCalibration

    /**
     * This method saves the calibration data to a file on the Robot Controller.
     *
     * @param zeros specifies the steering zero calibration data to be saved.
     */
    public void saveSteeringCalibrationData(double[] zeros)
    {
        try (PrintStream out = new PrintStream(new FileOutputStream(swerveInfo.steerZerosFilePath)))
        {
            for (int i = 0; i < zeros.length; i++)
            {
                out.println(swerveInfo.steerEncoderNames[i] + ": " + zeros[i]);
            }
            out.close();
            tracer.traceInfo(
                moduleName,
                "SteeringCalibrationData" + Arrays.toString(swerveInfo.steerEncoderNames) +
                "=" + Arrays.toString(zeros));
        }
        catch (FileNotFoundException e)
        {
            TrcDbgTrace.printThreadStack();
        }
    }   //saveSteeringCalibrationData

    /**
     * This method reads the steering zero calibration data from the calibration data file.
     *
     * @return calibration data of all four swerve modules.
     */
    public double[] readSteeringCalibrationData()
    {
        double[] steerZeros = null;

        if (swerveInfo.steerZerosFilePath != null)
        {
            String line = null;

            try (Scanner in = new Scanner(new FileReader(swerveInfo.steerZerosFilePath)))
            {
                steerZeros = new double[swerveInfo.steerEncoderNames.length];

                for (int i = 0; i < steerZeros.length; i++)
                {
                    line = in.nextLine();
                    int colonPos = line.indexOf(':');
                    String name = colonPos == -1 ? null : line.substring(0, colonPos);

                    if (name == null || !name.equals(swerveInfo.steerEncoderNames[i]))
                    {
                        throw new RuntimeException("Invalid steer encoder name: " + line);
                    }

                    steerZeros[i] = Double.parseDouble(line.substring(colonPos + 1));
                }
                tracer.traceInfo(
                    moduleName,
                    "SteeringCalibrationData" + Arrays.toString(swerveInfo.steerEncoderNames) +
                    "=" + Arrays.toString(steerZeros));
            }
            catch (FileNotFoundException e)
            {
                tracer.traceWarn(moduleName, "Steering calibration data file not found, using built-in defaults.");
                steerZeros = swerveInfo.steerEncoderZeros.clone();
            }
            catch (NumberFormatException e)
            {
                throw new RuntimeException("Invalid zero position value: " + line);
            }
        }

        return steerZeros != null? steerZeros: swerveInfo.steerEncoderZeros.clone();
    }   //readSteeringCalibrationData

}   //class FtcSwerveBase
