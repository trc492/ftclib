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

package ftclib.sensor;

import trclib.robotcore.TrcDbgTrace;
import trclib.dataprocessor.TrcWrapValueConverter;
import trclib.sensor.TrcAnalogInput.DataType;
import trclib.sensor.TrcEncoder;
import trclib.dataprocessor.TrcFilter;

/**
 * This class implements an Analog Absolute Encoders that implements the TrcEncoder interface to allow compatibility
 * to other types of encoders.
 */
public class FtcAnalogEncoder implements TrcEncoder
{
    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final FtcAnalogInput analogInput;
    private final TrcWrapValueConverter wrapValueConverter;
    private double sign = 1.0;
    private double scale = 1.0;
    private double offset = 0.0;
    private double zeroOffset = 0.0;
    private boolean unwrapWindowEnabled = false;
    private double unwrapWindowMin = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param useWrapConverter specifies true to use WrapValueConverter, false otherwise.
     * @param filters specifies an array of filter objects, one for each axis, to filter sensor data. If no filter
     *        is used, this can be set to null.
     */
    public FtcAnalogEncoder(String instanceName, boolean useWrapConverter, TrcFilter[]filters)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        analogInput = new FtcAnalogInput(instanceName, filters);
        wrapValueConverter = useWrapConverter?
            new TrcWrapValueConverter(instanceName, this::getRawPosition, 0.0, 1.0): null;
    }   //FtcAnalogEncoder

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param useWrapConverter specifies true to use WrapValueConverter, false otherwise.
     */
    public FtcAnalogEncoder(String instanceName, boolean useWrapConverter)
    {
        this(instanceName, useWrapConverter, null);
    }   //FtcAnalogEncoder

    /**
     * This method enables/disables the Wrap Value Converter task.
     *
     * @param enabled specifies true to enable wrap value converter, false to disable.
     */
    public void setEnabled(boolean enabled)
    {
        if (wrapValueConverter != null)
        {
            wrapValueConverter.setTaskEnabled(enabled);
        }
    }   //setEnabled

    /**
     * This method checks if the Wrap Value Converter task is enabled.
     *
     * @return true if wrap value converter is enabled, false if disabled.
     */
    public boolean isEnabled()
    {
        return wrapValueConverter != null && wrapValueConverter.isTaskEnabled();
    }   //isEnabled

    /**
     * This method sets a fixed unwrap window for a mechanism that travels less than one encoder revolution. The
     * scaled position is mapped into [minPos, minPos + one encoder revolution), so the encoder's wrap point is placed
     * at minPos, which must be outside the mechanism's travel. No crossover counting is needed, so the position has
     * no state to reset and recovers on its own from power glitches. This cannot be used with WrapValueConverter.
     *
     * @param minPos specifies the minimum position of the window in scaled units.
     * @throws IllegalStateException if the encoder was created with WrapValueConverter.
     */
    public void setUnwrapWindow(double minPos)
    {
        if (wrapValueConverter != null)
        {
            throw new IllegalStateException(instanceName + ": unwrap window cannot be used with WrapValueConverter.");
        }
        unwrapWindowMin = minPos;
        unwrapWindowEnabled = true;
    }   //setUnwrapWindow

    /**
     * This method enables the WrapValueConverter's glitch guard (see TrcWrapValueConverter): a jump of the reading
     * across the wrap point counts as a turn only if the encoder could have turned that far in the time since the
     * previous sample.
     *
     * @param maxSpeed specifies the fastest the encoder can turn, in revolutions per second, with margin (e.g. twice
     *        the mechanism's top speed), null to disable the glitch guard.
     * @throws IllegalStateException if the encoder was created without WrapValueConverter.
     */
    public void setMaxSpeed(Double maxSpeed)
    {
        if (wrapValueConverter == null)
        {
            throw new IllegalStateException(instanceName + ": glitch guard needs WrapValueConverter.");
        }
        wrapValueConverter.setMaxSpeed(maxSpeed);
    }   //setMaxSpeed

    /**
     * This method sets the WrapValueConverter's turn count so that the scaled position is the one closest to the
     * given position, e.g. with the mechanism at a known position (stowed). It corrects a turn count that a glitch
     * or a move while the encoder was unpowered made wrong.
     *
     * @param scaledPosition specifies the known scaled position (within half an encoder revolution of the true
     *        position).
     * @throws IllegalStateException if the encoder was created without WrapValueConverter.
     */
    public void syncPosition(double scaledPosition)
    {
        if (wrapValueConverter == null)
        {
            throw new IllegalStateException(instanceName + ": syncPosition needs WrapValueConverter.");
        }
        // Inverse of getScaledPosition: scaled position back to encoder revolutions.
        wrapValueConverter.syncContinuousValue((scaledPosition - offset)/(scale*sign) + zeroOffset);
    }   //syncPosition

    /**
     * This method reads the raw voltage from the analog input of the encoder.
     *
     * @return raw voltage of the analog encoder.
     */
    public double getRawVoltage()
    {
        return analogInput.getRawData(0, DataType.INPUT_DATA).value;
    }   //getRawVoltage

    //
    // Implements the TrcEncoder interface.
    //

    /**
     * This method resets the encoder revolution counter (Cardinal Converter).
     *
     * @param position not applicable.
     */
    @Override
    public void reset(double position)
    {
        tracer.traceDebug(instanceName, "Reset encoder.");
        if (wrapValueConverter != null)
        {
            wrapValueConverter.resetConverter();
        }
    }   //reset

    /**
     * This method reads the normalized analog input of the encoder.
     *
     * @return normalized zero adjusted input of the encoder in the unit of percent rotation (0 to 1).
     */
    @Override
    public double getRawPosition()
    {
        return analogInput.getRawData(0, DataType.NORMALIZED_DATA).value;
    }   //getRawPosition

    /**
     * This method returns the encoder position adjusted by scale and offset. If an unwrap window is set, the position
     * is mapped into the window.
     *
     * @return encoder position adjusted by scale and offset.
     */
    @Override
    public double getScaledPosition()
    {
        double pos = wrapValueConverter != null? wrapValueConverter.getContinuousValue(): getRawPosition();
        double scaledPos = (pos - zeroOffset) * scale * sign + offset;

        // If the unwrap window is enabled, map the position into the one-revolution window
        // [unwrapWindowMin, unwrapWindowMin + posRange). This puts the encoder's wrap point at unwrapWindowMin,
        // which must be outside the mechanism's travel.
        if (unwrapWindowEnabled)
        {
            // posRange is one encoder revolution in scaled units. Java's % keeps the sign of the dividend, so add
            // posRange and take % again to get a non-negative offset into the window.
            double posRange = Math.abs(scale);
            scaledPos = unwrapWindowMin + ((scaledPos - unwrapWindowMin)%posRange + posRange)%posRange;
        }

        tracer.traceDebug(
            instanceName, "RawPos=%f, ScaledPos=%f (zeroOffset=%f, scale=%f, offset=%f, sign=%.0f)",
            pos, scaledPos, zeroOffset, scale, offset, sign);
        return scaledPos;
    }   //getScaledPosition

    /**
     * This method reads the raw encoder velocity in encoder units per second.
     *
     * @return raw encoder velocity in encoder units per second.
     */
    @Override
    public double getRawVelocity()
    {
        throw new UnsupportedOperationException("Absolute analog encoder does not support velocity.");
    }   //getRawVelocity

    /**
     * This method returns the encoder velocity adjusted by scale.
     *
     * @return encoder velocity adjusted by scale.
     */
    @Override
    public double getScaledVelocity()
    {
        throw new UnsupportedOperationException("Absolute analog encoder does not support velocity.");
    }   //getScaledVelocity

    /**
     * This method reverses the direction of the encoder.
     *
     * @param inverted specifies true to reverse the encoder direction, false otherwise.
     */
    @Override
    public void setInverted(boolean inverted)
    {
        this.sign = inverted? -1.0: 1.0;
    }   //setInverted

    /**
     * This method checks if the encoder direction is inverted.
     *
     * @return true if encoder direction is reversed, false otherwise.
     */
    @Override
    public boolean isInverted()
    {
        return sign < 0.0;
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
    }   //setScaleAndOffset

}   //class FtcAnalogEncoder
