/*
 * Copyright (c) 2023 Titan Robotics Club (http://www.titanrobotics.com)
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

package ftclib.motor;

import androidx.annotation.NonNull;

import java.util.ArrayList;
import java.util.Arrays;

import ftclib.sensor.FtcAnalogEncoder;
import ftclib.sensor.FtcDigitalInput;
import trclib.dataprocessor.TrcUtil;
import trclib.motor.TrcMotor;
import trclib.sensor.TrcDigitalInput;
import trclib.sensor.TrcEncoder;

/**
 * This class creates an FTC platform specific motor with the specified parameters.
 */
public class FtcMotorActuator
{
    public enum MotorType
    {
        DcMotor,
        CRServo,
        ServoMotor
    }   //enum MotorType

    public static class MotorInfo
    {
        public String name = null;
        public MotorType motorType = null;
        public boolean inverted = false;
        public boolean voltageCompEnabled = false;
        public boolean brakeModeEnabled = false;

        public MotorInfo(
            String name, MotorType motorType, boolean inverted, boolean voltageCompEnabled, boolean brakeModeEnabled)
        {
            this.name = name;
            this.motorType = motorType;
            this.inverted = inverted;
            this.voltageCompEnabled = voltageCompEnabled;
            this.brakeModeEnabled = brakeModeEnabled;
        }   //MotorInfo

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @Override
        public String toString()
        {
            return "name=" + name +
                   ", type=" + motorType +
                   ", inverted=" + inverted +
                   ", voltageComp=" + voltageCompEnabled +
                   ", brakeMode=" + brakeModeEnabled;
        }   //toString
    }   //class MotorInfo

    /**
     * This class contains all the parameters for creating the motor.
     */
    public static class Params
    {
        public MotorInfo motor = null;
        public ArrayList<MotorInfo> followerMotors = null;

        public String lowerLimitSwitchName = null;
        public boolean lowerLimitSwitchInverted = false;

        public String upperLimitSwitchName = null;
        public boolean upperLimitSwitchInverted = false;

        public TrcEncoder externalEncoder = null;
        public String externalEncoderName = null;
        public boolean externalEncoderInverted = false;
        public boolean externalEncoderWrapped = true;

        public double positionScale = 1.0;
        public double positionOffset = 0.0;
        public double positionZeroOffset = 0.0;

        public double[] positionPresets = null;
        public double positionPresetTolerance = 0.0;

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @NonNull
        @Override
        public String toString()
        {
            return "motor=(" + motor +
                   ")\nfollowerMotors=" + followerMotors +
                   "\nlowerLimitName=" + lowerLimitSwitchName +
                   ",lowerLimitInverted=" + lowerLimitSwitchInverted +
                   "\nupperLimitName=" + upperLimitSwitchName +
                   ",upperLimitInverted=" + upperLimitSwitchInverted +
                   "\nencoderName=" + externalEncoderName +
                   ",encoder=" + externalEncoder +
                   ",encoderInverted=" + externalEncoderInverted +
                   ",encoderWrapped=" + externalEncoderWrapped +
                   "\nposScale=" + positionScale +
                   ",posOffset=" + positionOffset +
                   ",posZeroOffset=" + positionZeroOffset +
                   "\nposPresets=" + Arrays.toString(positionPresets) +
                   ",posPresetTolerance=" + positionPresetTolerance;
        }   //toString

        /**
         * This method sets the parameters of the motor.
         *
         * @param name specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param inverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode. Can be null if motor
         *        does not support brake mode.
         * @return this object for chaining.
         */
        public Params setMotor(
            String name, MotorType motorType, boolean inverted, boolean voltageCompEnabled, boolean brakeModeEnabled)
        {
            if (name == null)
            {
                throw new IllegalArgumentException("Must provide a valid primary motor name.");
            }

            if (motor != null)
            {
                throw new IllegalStateException("Motor is already set.");
            }

            motor = new MotorInfo(name, motorType, inverted, voltageCompEnabled, brakeModeEnabled);
            return this;
        }   //setMotor

        /**
         * This method sets the parameters of an additional follower motor.
         *
         * @param name specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param inverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode. Can be null if motor
         *        does not support brake mode.
         * @return this object for chaining.
         */
        public Params addFollowerMotor(
            String name, MotorType motorType, boolean inverted, boolean voltageCompEnabled, boolean brakeModeEnabled)
        {
            if (motor == null)
            {
                throw new IllegalStateException("Must set the primary motor first.");
            }

            if (followerMotors == null)
            {
                followerMotors = new ArrayList<>();
            }

            followerMotors.add(
                new MotorInfo(name, motorType, inverted, voltageCompEnabled, brakeModeEnabled));
            return this;
        }   //addFollowerMotor

        /**
         * This method sets the lower limit switch parameters.
         *
         * @param name specifies the name of the limit switch.
         * @param inverted specifies true if the limit switch is normally open, false if normally close.
         * @return this object for chaining.
         */
        public Params setLowerLimitSwitch(String name, boolean inverted)
        {
            this.lowerLimitSwitchName = name;
            this.lowerLimitSwitchInverted = inverted;
            return this;
        }   //setLowerLimitSwitch

        /**
         * This method sets the upper limit switch parameters.
         *
         * @param name specifies the name of the limit switch.
         * @param inverted specifies true if the limit switch is normally open, false if normally close.
         * @return this object for chaining.
         */
        public Params setUpperLimitSwitch(String name, boolean inverted)
        {
            this.upperLimitSwitchName = name;
            this.upperLimitSwitchInverted = inverted;
            return this;
        }   //setUpperLimitSwitch

        /**
         * This method sets the external encoder parameters.
         *
         * @param encoder specifies the external analog encoder.
         * @param inverted specifies true if the encoder is inverted, false otherwise.
         * @return this object for chaining.
         */
        public Params setExternalEncoder(TrcEncoder encoder, boolean inverted)
        {
            if (this.externalEncoderName != null)
            {
                throw new IllegalStateException("Can only specify encoder or encode name but not both.");
            }
            this.externalEncoder = encoder;
            this.externalEncoderInverted = inverted;
            return this;
        }   //setExternalEncoder

        /**
         * This method sets the external encoder parameters.
         *
         * @param name specifies the name of the analog encoder.
         * @param inverted specifies true if the encoder is inverted, false otherwise.
         * @param wrapped specifies true if the encoder value is wrapped, false otherwise.
         * @return this object for chaining.
         */
        public Params setExternalEncoder(String name, boolean inverted, boolean wrapped)
        {
            if (this.externalEncoder != null)
            {
                throw new IllegalStateException("Can only specify encoder or encode name but not both.");
            }
            externalEncoderName = name;
            externalEncoderInverted = inverted;
            externalEncoderWrapped = wrapped;
            return this;
        }   //setExternalEncoder

        /**
         * This method sets the external encoder parameters.
         *
         * @param name specifies the name of the analog encoder.
         * @param inverted specifies true if the encoder is inverted, false otherwise.
         * @return this object for chaining.
         */
        public Params setExternalEncoder(String name, boolean inverted)
        {
            return setExternalEncoder(name, inverted, true);
        }   //setExternalEncoder

        /**
         * This method sets the position sensor scale factor and offset.
         *
         * @param scale specifies scale factor to multiply the position sensor reading.
         * @param offset specifies offset added to the scaled sensor reading.
         * @param zeroOffset specifies the zero offset for absolute encoder.
         * @return this object for chaining.
         */
        public Params setPositionScaleAndOffset(double scale, double offset, double zeroOffset)
        {
            positionScale = scale;
            positionOffset = offset;
            positionZeroOffset = zeroOffset;
            return this;
        }   //setPositionScaleAndOffset

        /**
         * This method sets the position sensor scale factor and offset.
         *
         * @param scale specifies scale factor to multiply the position sensor reading.
         * @param offset specifies offset added to the scaled sensor reading.
         * @return this object for chaining.
         */
        public Params setPositionScaleAndOffset(double scale, double offset)
        {
            return setPositionScaleAndOffset(scale, offset, 0.0);
        }   //setPositionScaleAndOffset

        /**
         * This method sets an array of preset positions.
         *
         * @param tolerance specifies the preset tolerance.
         * @param posPresets specifies an array of preset positions in scaled unit.
         * @return this object for chaining.
         */
        public Params setPositionPresets(double tolerance, double... posPresets)
        {
            positionPresets = posPresets;
            positionPresetTolerance = tolerance;
            return this;
        }   //setPositionPresets

    }   //class Params

    private final TrcMotor motor;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param params specifies the motor parameters.
     */
    public FtcMotorActuator(Params params)
    {
        TrcDigitalInput lowerLimitSwitch =
            params.lowerLimitSwitchName != null? new FtcDigitalInput(params.lowerLimitSwitchName): null;
        TrcDigitalInput upperLimitSwitch =
            params.upperLimitSwitchName != null? new FtcDigitalInput(params.upperLimitSwitchName): null;
        TrcEncoder encoder =
            params.externalEncoderName != null?
                new FtcAnalogEncoder(params.externalEncoderName, params.externalEncoderWrapped): params.externalEncoder;

        TrcMotor.ExternalSensors sensors = null;
        if (lowerLimitSwitch != null || upperLimitSwitch != null || encoder != null)
        {
            sensors = new TrcMotor.ExternalSensors();

            if (lowerLimitSwitch != null)
            {
                sensors.setLowerLimitSwitch(lowerLimitSwitch, params.lowerLimitSwitchInverted);
            }

            if (upperLimitSwitch != null)
            {
                sensors.setUpperLimitSwitch(upperLimitSwitch, params.upperLimitSwitchInverted);
            }

            if (encoder != null)
            {
                sensors.setEncoder(encoder, params.externalEncoderInverted);
                if (encoder instanceof FtcAnalogEncoder)
                {
                    // Enable wrap value converter for absolute encoder.
                    ((FtcAnalogEncoder) encoder).setEnabled(true);
                }
            }
        }

        motor = createMotor(params.motor, sensors);

        if (params.followerMotors != null)
        {
            for (MotorInfo motorInfo: params.followerMotors)
            {
                TrcMotor followerMotor = createMotor(motorInfo, null);
                followerMotor.follow(motor, params.motor.inverted != motorInfo.inverted);
            }
        }

        motor.setPositionSensorScaleAndOffset(params.positionScale, params.positionOffset, params.positionZeroOffset);

        if (params.positionPresets != null)
        {
            motor.setPresets(false, params.positionPresetTolerance, params.positionPresets);
        }
    }   //FtcMotorActuator

    /**
     * This method returns the created primary motor.
     *
     * @return primary motor.
     */
    public TrcMotor getMotor()
    {
        return motor;
    }   //getMotor

    /**
     * This method creates a motor with the specified parameters and initializes it.
     *
     * @param motorInfo specifies the motor info.
     * @param sensors specifies external sensors, can be null if none.
     * @return created motor.
     */
    public TrcMotor createMotor(MotorInfo motorInfo, TrcMotor.ExternalSensors sensors)
    {
        TrcMotor motor;

        switch (motorInfo.motorType)
        {
            case DcMotor:
                motor = new FtcDcMotor(motorInfo.name, sensors);
                break;

            case CRServo:
                motor = new FtcCRServo(motorInfo.name, sensors);
                break;

            case ServoMotor:
                motor = new FtcServoMotor(motorInfo.name, sensors);
                break;

            default:
                motor = null;
                break;
        }

        if (motor != null)
        {
            // Perform motor configurations here.
            // Most of the configurations are supported by all motors, but some may not and may throw
            // UnsupportedOperationException. For those configurations, we will put them in a try-catch
            // block and ignore the exception.
            motor.setMotorInverted(motorInfo.inverted);

            if (motorInfo.voltageCompEnabled)
            {
                motor.setVoltageCompensationEnabled(TrcUtil.BATTERY_NOMINAL_VOLTAGE);
            }

            try
            {
                motor.setBrakeModeEnabled(motorInfo.brakeModeEnabled);
            }
            catch (UnsupportedOperationException ignored)
            {
                // Ignore the exception if the motor does not support Brake Mode.
            }
        }

        return motor;
    }   //createMotor

}   //class FtcMotorActuator
