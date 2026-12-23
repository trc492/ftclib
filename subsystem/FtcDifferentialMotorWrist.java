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

package ftclib.subsystem;

import androidx.annotation.NonNull;

import ftclib.motor.FtcMotorActuator;
import ftclib.sensor.FtcAnalogEncoder;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;
import trclib.subsystem.TrcDifferentialMotorWrist;

/**
 * This class implements a platform dependent Differential Motor Wrist Subsystem (see TrcDifferentialMotorWrist): it
 * creates the two motors (e.g. CR servos with Axon analog absolute encoders, or DC motors with encoders) from
 * FtcMotorActuator parameters and the TrcDifferentialMotorWrist.
 * <p>
 * With analog absolute encoders and the WrapValueConverter (multi-turn tracking, needed when a motor turns more than
 * one encoder revolution over the wrist's travel), the wrist must power up in a known pose and its positions must be
 * synced before position control: set WristParams.setPositionSyncRequired(true) and call syncPosition with that pose
 * once during init. An Axon encoder reads 0 V until its servo is powered, so syncPosition wakes the motors first.
 * </p>
 */
public class FtcDifferentialMotorWrist
{
    /**
     * This class contains all the parameters of the Differential Motor Wrist.
     */
    public static class Params
    {
        private FtcMotorActuator.Params motor1Params = null;
        private FtcMotorActuator.Params motor2Params = null;
        private Double encoderMaxSpeed = null;
        private TrcDifferentialMotorWrist.WristParams wristParams = null;

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @NonNull
        @Override
        public String toString()
        {
            return "motor1Params=" + motor1Params +
                   ",motor2Params=" + motor2Params +
                   ",encoderMaxSpeed=" + encoderMaxSpeed +
                   ",wristParams=" + wristParams;
        }   //toString

        /**
         * This method sets the parameters of the two motors: motor, encoder, and position scale and offset (each
         * motor's position in wrist degrees, zero at tilt 0 and rotate 0, with the inversion set so that positive
         * power on both tilts up; see TrcDifferentialMotorWrist).
         *
         * @param motor1Params specifies the motor 1 parameters (m1 = tilt + rotate/rotateScale).
         * @param motor2Params specifies the motor 2 parameters (m2 = tilt - rotate/rotateScale).
         * @return this object for chaining.
         */
        public Params setMotors(FtcMotorActuator.Params motor1Params, FtcMotorActuator.Params motor2Params)
        {
            this.motor1Params = motor1Params;
            this.motor2Params = motor2Params;
            return this;
        }   //setMotors

        /**
         * This method enables the glitch guard of the motors' analog absolute encoders with WrapValueConverter (see
         * FtcAnalogEncoder.setMaxSpeed): an Axon reading 0 V for a moment then doesn't change the turn count.
         *
         * @param maxSpeed specifies the fastest an encoder can turn, in encoder revolutions per second, with margin
         *        (e.g. twice the top speed).
         * @return this object for chaining.
         */
        public Params setEncoderMaxSpeed(double maxSpeed)
        {
            this.encoderMaxSpeed = maxSpeed;
            return this;
        }   //setEncoderMaxSpeed

        /**
         * This method sets the wrist parameters.
         *
         * @param wristParams specifies the wrist parameters.
         * @return this object for chaining.
         */
        public Params setWristParams(TrcDifferentialMotorWrist.WristParams wristParams)
        {
            this.wristParams = wristParams;
            return this;
        }   //setWristParams

    }   //class Params

    private final String instanceName;
    private final TrcDifferentialMotorWrist wrist;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param params specifies the wrist parameters.
     * @throws IllegalArgumentException if the motors or the wrist parameters are not set.
     */
    public FtcDifferentialMotorWrist(String instanceName, Params params)
    {
        if (params.motor1Params == null || params.motor2Params == null || params.wristParams == null)
        {
            throw new IllegalArgumentException(instanceName + ": motors and wrist parameters must be set.");
        }

        this.instanceName = instanceName;
        TrcMotor motor1 = new FtcMotorActuator(params.motor1Params).getMotor();
        TrcMotor motor2 = new FtcMotorActuator(params.motor2Params).getMotor();

        wrist = new TrcDifferentialMotorWrist(instanceName, motor1, motor2, params.wristParams);
        if (params.encoderMaxSpeed != null)
        {
            setEncoderMaxSpeed(motor1, params.encoderMaxSpeed);
            setEncoderMaxSpeed(motor2, params.encoderMaxSpeed);
        }
    }   //FtcDifferentialMotorWrist

    /**
     * This method enables the glitch guard of a motor's encoder if it is an analog encoder with WrapValueConverter.
     *
     * @param motor specifies the motor.
     * @param maxSpeed specifies the encoder's maximum speed in revolutions per second.
     */
    private void setEncoderMaxSpeed(TrcMotor motor, double maxSpeed)
    {
        FtcAnalogEncoder encoder = getWrappedAnalogEncoder(motor);

        if (encoder != null)
        {
            encoder.setMaxSpeed(maxSpeed);
        }
        else
        {
            wrist.tracer.traceWarn(
                instanceName, motor + ": no analog encoder with WrapValueConverter (no glitch guard).");
        }
    }   //setEncoderMaxSpeed

    /**
     * This method returns a motor's encoder if it is an analog encoder with WrapValueConverter.
     *
     * @param motor specifies the motor.
     * @return the motor's analog encoder, null if it has none or it has no WrapValueConverter.
     */
    private static FtcAnalogEncoder getWrappedAnalogEncoder(TrcMotor motor)
    {
        // isEnabled: the WrapValueConverter exists and runs (FtcMotorActuator enables it).
        return motor.getEncoder() instanceof FtcAnalogEncoder && ((FtcAnalogEncoder) motor.getEncoder()).isEnabled()?
                   (FtcAnalogEncoder) motor.getEncoder(): null;
    }   //getWrappedAnalogEncoder

    /**
     * This method returns the created differential motor wrist.
     *
     * @return differential motor wrist.
     */
    public TrcDifferentialMotorWrist getWrist()
    {
        return wrist;
    }   //getWrist

    /**
     * This method syncs the wrist positions with the wrist at a known pose (its start pose, or e.g. stowed): it wakes
     * the motors (zero power), waits for each motor's position to be valid and settled, sets each analog encoder's
     * turn count (WrapValueConverter) so that the motor position matches the pose, and marks the wrist position valid
     * if all of it succeeded. Call it once during init, with the wrist at the pose. It blocks for up to the sync
     * timeout per motor.
     *
     * @param syncParams specifies the settling parameters and the minimum valid raw reading.
     * @param tiltPos specifies the tilt position of the pose in degrees.
     * @param rotatePos specifies the rotate position of the pose in degrees.
     * @return true if the positions are valid, false otherwise (the wrist refuses position control).
     */
    public boolean syncPosition(TrcMotor.SyncParams syncParams, double tiltPos, double rotatePos)
    {
        TrcMotor motor1 = wrist.getMotor1();
        TrcMotor motor2 = wrist.getMotor2();
        TrcDbgTrace tracer = wrist.tracer;
        boolean valid;

        // Wake the servos without moving them (an Axon encoder reads 0 V while its servo is unpowered): cancel sets
        // both motors to zero power.
        wrist.cancel();
        valid = motor1.waitForValidPosition(syncParams) && motor2.waitForValidPosition(syncParams);
        if (valid)
        {
            syncEncoder(motor1, wrist.getMotor1Position(tiltPos, rotatePos));
            syncEncoder(motor2, wrist.getMotor2Position(tiltPos, rotatePos));
            tracer.traceInfo(
                instanceName, "Synced to tilt=%.2f, rotate=%.2f: m1=%.2f, m2=%.2f, tilt=%.2f, rotate=%.2f",
                tiltPos, rotatePos, motor1.getPosition(), motor2.getPosition(), wrist.getTiltPosition(),
                wrist.getRotatePosition());
        }
        else
        {
            tracer.traceErr(
                instanceName, "Wrist encoders not settled (servos unpowered or unplugged?): position control off.");
        }
        wrist.setPositionValid(valid);

        return valid;
    }   //syncPosition

    /**
     * This method sets a motor's analog encoder turn count (WrapValueConverter) so that its position matches the
     * expected one. A motor without one keeps its position.
     *
     * @param motor specifies the motor.
     * @param expectedPos specifies the expected motor position.
     */
    private static void syncEncoder(TrcMotor motor, double expectedPos)
    {
        FtcAnalogEncoder encoder = getWrappedAnalogEncoder(motor);

        if (encoder != null)
        {
            encoder.syncPosition(expectedPos);
        }
    }   //syncEncoder

}   //class FtcDifferentialMotorWrist
