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

package ftclib.motor;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import ftclib.robotcore.FtcOpMode;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServoMotor;

/**
 * This class implements an FTC positional (standard) servo extending TrcServoMotor so it can be used as a TrcMotor
 * with native position control. It supports an external position sensor (e.g. encoder) for position feedback.
 */
public class FtcServoMotor extends TrcServoMotor
{
    public final Servo servo;
    private final VoltageSensor voltageSensor;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param hardwareMap specifies the global hardware map.
     * @param instanceName specifies the instance name of the servo.
     * @param sensors specifies external sensors, can be null if none.
     */
    public FtcServoMotor(HardwareMap hardwareMap, String instanceName, TrcMotor.ExternalSensors sensors)
    {
        super(instanceName, sensors);
        servo = hardwareMap.get(Servo.class, instanceName);
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }   //FtcServoMotor

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name of the servo.
     * @param sensors specifies external sensors, can be null if none.
     */
    public FtcServoMotor(String instanceName, TrcMotor.ExternalSensors sensors)
    {
        this(FtcOpMode.getInstance().hardwareMap, instanceName, sensors);
    }   //FtcServoMotor

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name of the servo.
     */
    public FtcServoMotor(String instanceName)
    {
        this(FtcOpMode.getInstance().hardwareMap, instanceName, null);
    }   //FtcServoMotor

    /**
     * This method sets the PWM pulse range of the servo. Logical position 0.0 maps to lowerPulseWidth and 1.0 maps to
     * upperPulseWidth. The FTC SDK default is 600 to 2400 microseconds, which may not cover the full travel of the
     * servo (e.g. Axon servos are 500 to 2500 microseconds). Changing the range changes the scale of the logical
     * position, so set it before calibrating setMotorSensorScaleAndOffset.
     *
     * @param lowerPulseWidth specifies the pulse width in microseconds for logical position 0.0.
     * @param upperPulseWidth specifies the pulse width in microseconds for logical position 1.0.
     * @throws UnsupportedOperationException if the servo does not support PWM control.
     */
    public void setPwmRange(double lowerPulseWidth, double upperPulseWidth)
    {
        if (!(servo instanceof PwmControl))
        {
            throw new UnsupportedOperationException(instanceName + " does not support PWM range.");
        }

        ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(lowerPulseWidth, upperPulseWidth));
    }   //setPwmRange

    //
    // Implements TrcServoMotor abstract methods.
    //

    /**
     * This method sets the logical position of the servo hardware.
     *
     * @param position specifies the logical position in the range of 0.0 to 1.0.
     */
    @Override
    public void setLogicalPosition(double position)
    {
        servo.setPosition(position);
    }   //setLogicalPosition

    /**
     * This method returns the logical position last set on the servo hardware.
     *
     * @return logical position in the range of 0.0 to 1.0.
     */
    @Override
    public double getLogicalPosition()
    {
        return servo.getPosition();
    }   //getLogicalPosition

    //
    // Implements TrcMotorController interface.
    //

    /**
     * This method returns the bus voltage of the motor controller.
     *
     * @return bus voltage of the motor controller.
     */
    @Override
    public double getBusVoltage()
    {
        return voltageSensor.getVoltage();
    }   //getBusVoltage

    /**
     * This method inverts the servo direction.
     *
     * @param inverted specifies true to invert servo direction, false otherwise.
     */
    @Override
    public void setMotorInverted(boolean inverted)
    {
        servo.setDirection(inverted? Servo.Direction.REVERSE: Servo.Direction.FORWARD);
    }   //setMotorInverted

    /**
     * This method returns the servo direction.
     *
     * @return true if the servo direction is inverted, false otherwise.
     */
    @Override
    public boolean isMotorInverted()
    {
        return servo.getDirection() == Servo.Direction.REVERSE;
    }   //isMotorInverted
}   //class FtcServoMotor
