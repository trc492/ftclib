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

package ftclib.sensor;

import androidx.annotation.NonNull;

import ftclib.motor.FtcDcMotor;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;
import trclib.sensor.TrcEncoder;

/**
 * This class implements a Quadrature Encoder connected to a motor port. It takes over the borrowed motor's position
 * scale. It implements the TrcEncoder interface to allow compatibility to other types of encoders.
 */
public class FtcMotorEncoder implements TrcEncoder
{
    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final TrcMotor motor;
    private double encoderSign = 1.0;
    private double scale = 1.0;
    private double offset = 0.0;
    private double zeroOffset = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param motor specifies the motor controller associated with the encoder.
     */
    public FtcMotorEncoder(String instanceName, TrcMotor motor)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.motor = motor;
    }   //FtcMotorEncoder

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param motorPortName specifies the hardware name for the encoder motor port.
     */
    public FtcMotorEncoder(String instanceName, String motorPortName)
    {
        this(instanceName, new FtcDcMotor(motorPortName));
    }   //FtcMotorEncoder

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

    //
    // Implements the TrcEncoder interface.
    //

    /**
     * This method resets the encoder position to the given position.
     *
     * @param position specifies the encoder position in encoder unit to be reset to.
     */
    @Override
    public void reset(double position)
    {
        motor.resetPosition(position*encoderSign);
    }   //reset

    /**
     * This method resets the encoder so that its scaled position equals the given position.
     *
     * @param position specifies the position to reset to in scaled units.
     */
    @Override
    public void resetScaledPosition(double position)
    {
        motor.resetScaledPosition(position);
    }   //resetScaledPosition

    /**
     * This method reads the raw encoder position in encoder units (generally encoder counts).
     *
     * @return raw position of the encoder in encoder units.
     */
    @Override
    public double getRawPosition()
    {
        return motor.getMotorPosition()*encoderSign;
    }   //getRawPosition

    /**
     * This method returns the encoder position adjusted by scale and offset.
     *
     * @return encoder position adjusted by scale and offset.
     */
    @Override
    public double getScaledPosition()
    {
        return motor.getPosition();
    }   //getScaledPosition

    /**
     * This method reads the raw encoder velocity in encoder units per second.
     *
     * @return raw encoder velocity in encoder units per second.
     */
    @Override
    public double getRawVelocity()
    {
        return motor.getMotorVelocity()*encoderSign;
    }   //getRawVelocity

    /**
     * This method returns the encoder velocity adjusted by scale.
     *
     * @return encoder velocity adjusted by scale.
     */
    @Override
    public double getScaledVelocity()
    {
        return motor.getVelocity();
    }   //getScaledVelocity

    /**
     * This method reverses the direction of the encoder.
     *
     * @param inverted specifies true to reverse the encoder direction, false otherwise.
     */
    @Override
    public void setInverted(boolean inverted)
    {
        encoderSign = inverted? -1.0: 1.0;
        applyScaleAndOffset();
    }   //setInverted

    /**
     * This method checks if the encoder direction is inverted.
     *
     * @return true if encoder direction is reversed, false otherwise.
     */
    @Override
    public boolean isInverted()
    {
        return encoderSign == -1.0;
    }   //isInverted

    /**
     * This method sets the encoder scale and offset.
     *
     * @param scale specifies the scale value.
     * @param offset specifies the offset value.
     * @param zeroOffset specifies the zero offset for absolute encoder.
     */
    @Override
    public void setScaleAndOffset(double scale, double offset, double zeroOffset)
    {
        this.scale = scale;
        this.offset = offset;
        this.zeroOffset = zeroOffset;
        applyScaleAndOffset();
    }   //setScaleAndOffset

    /**
     * This method applies the scale and offset to the motor with the encoder direction folded into the scale, so
     * the motor direction is never changed. This matters when the encoder borrows the port of a driven motor.
     */
    private void applyScaleAndOffset()
    {
        motor.setPositionSensorScaleAndOffset(scale*encoderSign, offset, zeroOffset*encoderSign);
    }   //applyScaleAndOffset

}   //class FtcMotorEncoder
