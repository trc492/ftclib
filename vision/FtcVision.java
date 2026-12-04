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

package ftclib.vision;

import android.util.Size;

import org.firstinspires.ftc.robotcore.external.ClassFactory;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionPortalImpl;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.openftc.easyopencv.OpenCvCamera;

import java.lang.reflect.Field;
import java.util.concurrent.TimeUnit;

import ftclib.robotcore.FtcOpMode;
import trclib.robotcore.TrcDbgTrace;
import trclib.timer.TrcTimer;

/**
 * This class creates an FTC Vision Portal to support multiple vision processors. It also provides methods to
 * configure camera settings.
 */
public class FtcVision
{
    private final String moduleName = getClass().getSimpleName();
    private static final long LOOP_INTERVAL_MS = 10;
    private static final long MAX_LOOP_TIME_MS = 5000;

    public final TrcDbgTrace tracer;
    private final VisionPortal visionPortal;
    private OpenCvCamera openCvCamera;
    private WebcamName activeWebcam;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param webcam1Name specifies USB webcam1 name, null if using phone built-in camera.
     * @param webcam2Name specifies USB webcam2 name, null if has only one webcam or using phone built-in camera.
     * @param cameraDirection specifies the phone camera direction, null if using USB webcam.
     * @param imageWidth specifies the camera image width in pixels.
     * @param imageHeight specifies the camera image height in pixels.
     * @param enableLiveView specifies true to enable camera live view, false to disable.
     * @param enableStatOverlay specifies true to enable stat overlay, false to disable.
     * @param visionProcessors specifies an array of vision processors to be added.
     */
    private FtcVision(
        WebcamName webcam1Name, WebcamName webcam2Name, BuiltinCameraDirection cameraDirection, int imageWidth,
        int imageHeight, boolean enableLiveView, boolean enableStatOverlay, VisionProcessor... visionProcessors)
    {
        this.tracer = new TrcDbgTrace();
        VisionPortal.Builder builder = new VisionPortal.Builder();
        CameraName camera = null;

        if (webcam1Name != null && webcam2Name != null)
        {
            camera = ClassFactory.getInstance().getCameraManager().nameForSwitchableCamera(webcam1Name, webcam2Name);
        }
        else if (webcam1Name != null)
        {
            camera = webcam1Name;
        }
        else if (webcam2Name != null)
        {
            camera = webcam2Name;
        }

        double startTime = TrcTimer.getCurrentTime();
        if (camera != null)
        {
            builder.setCamera(camera);
        }
        else
        {
            builder.setCamera(cameraDirection);
        }
        //Set the stream format; MJPEG uses less bandwidth than default YUY2.
        builder.setCameraResolution(new Size(imageWidth, imageHeight))
               .setStreamFormat(VisionPortal.StreamFormat.MJPEG);

        if (enableLiveView)
        {
            builder.enableLiveView(true);
            builder.setAutoStopLiveView(true);
            builder.setShowStatsOverlay(enableStatOverlay);
        }
        else
        {
            builder.enableLiveView(false);
        }

        builder.addProcessors(visionProcessors);
        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();
        // Wait for camera to open successfully.
        FtcOpMode opMode = FtcOpMode.getInstance();
        long loopTimeMs = 0;
        while (!opMode.isStopRequested() && (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING))
        {
            TrcTimer.sleep(LOOP_INTERVAL_MS);
            loopTimeMs += LOOP_INTERVAL_MS;
            if (loopTimeMs > MAX_LOOP_TIME_MS)
            {
                tracer.traceWarn(
                    moduleName,
                    "Timeout waiting for the camera to start (LoopCount=" + (loopTimeMs/LOOP_INTERVAL_MS) + ").");
                break;
            }
        }

        tracer.traceDebug(
            moduleName,
            "Camera open elapsed time=" + (TrcTimer.getCurrentTime() - startTime) +
            " (loop=" + (loopTimeMs/LOOP_INTERVAL_MS) + ").");

        try
        {
            Field cameraField = VisionPortalImpl.class.getDeclaredField("camera");
            cameraField.setAccessible(true);
            openCvCamera = (OpenCvCamera) cameraField.get(visionPortal);
        }
        catch (NoSuchFieldException | IllegalAccessException e)
        {
            tracer.traceWarn(moduleName, "Failed to access OpenCvCamera.");
            openCvCamera = null;
        }

        activeWebcam = camera == null? null:
                       camera.isSwitchable()? visionPortal.getActiveCamera():
                       webcam1Name != null? webcam1Name: webcam2Name;
    }   //FtcVision

    /**
     * Constructor: Create an instance of the object.
     *
     * @param webcam1 specifies USB webcam1.
     * @param webcam2 specifies USB webcam2, null if has only one webcam.
     * @param imageWidth specifies the camera image width in pixels.
     * @param imageHeight specifies the camera image height in pixels.
     * @param enableLiveView specifies true to enable camera live view, false to disable.
     * @param enableStatOverlay specifies true to enable stat overlay, false to disable.
     * @param visionProcessors specifies an array of vision processors to be added.
     */
    public FtcVision(
        WebcamName webcam1, WebcamName webcam2, int imageWidth, int imageHeight, boolean enableLiveView,
        boolean enableStatOverlay, VisionProcessor... visionProcessors)
    {
        this(webcam1, webcam2, null, imageWidth, imageHeight, enableLiveView, enableStatOverlay, visionProcessors);
    }   //FtcVision

    /**
     * Constructor: Create an instance of the object.
     *
     * @param webcam specifies USB webcam.
     * @param imageWidth specifies the camera image width in pixels.
     * @param imageHeight specifies the camera image height in pixels.
     * @param enableLiveView specifies true to enable camera live view, false to disable.
     * @param enableStatOverlay specifies true to enable stat overlay, false to disable.
     * @param visionProcessors specifies an array of vision processors to be added.
     */
    public FtcVision(
        WebcamName webcam, int imageWidth, int imageHeight, boolean enableLiveView, boolean enableStatOverlay,
        VisionProcessor... visionProcessors)
    {
        this(webcam, null, null, imageWidth, imageHeight, enableLiveView, enableStatOverlay, visionProcessors);
    }   //FtcVision

    /**
     * Constructor: Create an instance of the object.
     *
     * @param cameraDirection specifies the phone camera direction, null if using USB webcam.
     * @param imageWidth specifies the camera image width in pixels.
     * @param imageHeight specifies the camera image height in pixels.
     * @param enableLiveView specifies true to enable camera live view, false to disable.
     * @param enableStatOverlay specifies true to enable stat overlay, false to disable.
     * @param visionProcessors specifies an array of vision processors to be added.
     */
    public FtcVision(
        BuiltinCameraDirection cameraDirection, int imageWidth, int imageHeight, boolean enableLiveView,
        boolean enableStatOverlay, VisionProcessor... visionProcessors)
    {
        this(null, null, cameraDirection, imageWidth, imageHeight, enableLiveView, enableStatOverlay, visionProcessors);
    }   //FtcVision

    /**
     * This method returns the created vision portal.
     *
     * @return created vision portal.
     */
    public VisionPortal getVisionPortal()
    {
        return visionPortal;
    }   //getVisionPortal

    /**
     * This method shuts down VisionPortal.
     */
    public void close()
    {
        visionPortal.close();
    }   //close

    /**
     * This method returns the OpenCvCamera object.
     *
     * @return OpenCvCamera object.
     */
    public OpenCvCamera getOpenCvCamera()
    {
        return openCvCamera;
    }   //getOpenCvCamera

    /**
     * This method enables/disables FPS meter on the viewport.
     *
     * @param enabled specifies true to enable FPS meter, false to disable.
     */
    public void setFpsMeterEnabled(boolean enabled)
    {
        if (openCvCamera != null)
        {
            openCvCamera.showFpsMeterOnViewport(enabled);
        }
    }   //setFpsMeterEnabled

    /**
     * This method returns the active webcam.
     *
     * @return active webcam.
     */
    public WebcamName getActiveWebcam()
    {
        return activeWebcam;
    }   //getActiveWebcam

    /**
     * This method sets the active webcam if we have two webcams.
     *
     * @param webcamName specifies the webcam to be the active webcam.
     * @throws UnsupportedOperationException – if you are not using a switchable webcam.
     */
    public void setActiveWebcam(WebcamName webcamName)
    {
        if (visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING)
        {
            visionPortal.setActiveCamera(webcamName);
            activeWebcam = webcamName;
        }
    }   //setActiveWebcam

    /**
     * This method enables/disables the vision processor.
     *
     * @param visionProcessor specifies the vision processor to enable/disable.
     * @param enabled specifies true to enable the vision processor, false to disable.
     */
    public void setProcessorEnabled(VisionProcessor visionProcessor, boolean enabled)
    {
        visionPortal.setProcessorEnabled(visionProcessor, enabled);
    }   //setProcessorEnabled

    /**
     * This method checks if the vision processor is enabled.
     *
     * @param visionProcessor specifies the vision processor.
     * @return true if the vision processor is enabled, false if disabled.
     */
    public boolean isVisionProcessorEnabled(VisionProcessor visionProcessor)
    {
        return visionPortal.getProcessorEnabled(visionProcessor);
    }   //isVisionProcessorEnabled

    /**
     * This method returns the camera state.
     *
     * @return camera state.
     */
    public VisionPortal.CameraState getCameraState()
    {
        return visionPortal.getCameraState();
    }   //getCameraState

    /**
     * This method returns the camera exposure control if the camera is streaming.
     *
     * @return exposure control, null if the camera is not streaming or has no exposure control.
     */
    private ExposureControl getExposureControl()
    {
        return visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING?
            visionPortal.getCameraControl(ExposureControl.class): null;
    }   //getExposureControl

    /**
     * This method returns the camera gain control if the camera is streaming.
     *
     * @return gain control, null if the camera is not streaming or has no gain control (e.g. switchable cameras).
     */
    private GainControl getGainControl()
    {
        return visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING?
            visionPortal.getCameraControl(GainControl.class): null;
    }   //getGainControl

    /**
     * This method returns the camera focus control if the camera is streaming.
     *
     * @return focus control, null if the camera is not streaming or has no focus control.
     */
    private FocusControl getFocusControl()
    {
        return visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING?
            visionPortal.getCameraControl(FocusControl.class): null;
    }   //getFocusControl

    /**
     * This method return the camera exposure mode.
     *
     * @return exposure mode, null if unsuccessful.
     */
    public ExposureControl.Mode getExposureMode()
    {
        ExposureControl exposureControl = getExposureControl();

        return exposureControl != null? exposureControl.getMode(): null;
    }   //getExposureMode

    /**
     * This method sets the exposure mode.
     *
     * @param exposureMode specifies the exposure mode.
     * @return true if successful, false otherwise.
     */
    public boolean setExposureMode(ExposureControl.Mode exposureMode)
    {
        ExposureControl exposureControl = getExposureControl();

        return exposureControl != null && exposureControl.setMode(exposureMode);
    }   //setExposureMode

    /**
     * This method returns the camera min and max exposure setting.
     *
     * @return array containing min and max exposure times in usec, null if unsuccessful.
     */
    public long[] getExposureSetting()
    {
        long[] exposureTimes = null;
        ExposureControl exposureControl = getExposureControl();

        if (exposureControl != null)
        {
            exposureTimes = new long[2];
            exposureTimes[0] = exposureControl.getMinExposure(TimeUnit.MICROSECONDS);
            exposureTimes[1] = exposureControl.getMaxExposure(TimeUnit.MICROSECONDS);
        }

        return exposureTimes;
    }   //getExposureSetting

    /**
     * This method returns the current camera exposure time in usec.
     *
     * @return current exposure time in usec, 0 if unsuccessful.
     */
    public long getCurrentExposure()
    {
        ExposureControl exposureControl = getExposureControl();

        return exposureControl != null? exposureControl.getExposure(TimeUnit.MICROSECONDS): 0;
    }   //getCurrentExposure

    /**
     * This method returns the camera min and max gain setting.
     *
     * @return array containing min and max gain values, null if unsuccessful.
     */
    public int[] getGainSetting()
    {
        int[] gains = null;

        if (visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING)
        {
            GainControl gainControl = getGainControl();
            // Switchable cameras do not support gain control and will return null. So, check before we use it.
            if (gainControl != null)
            {
                gains = new int[2];
                gains[0] = gainControl.getMinGain();
                gains[1] = gainControl.getMaxGain();
            }
            else
            {
                tracer.traceWarn(moduleName, "Gain Control is not supported.");
            }
        }

        return gains;
    }   //getGainSetting

    /**
     * This method returns the current camera gain.
     *
     * @return current gain, 0 if unsuccessful.
     */
    public int getCurrentGain()
    {
        int currGain = 0;

        if (visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING)
        {
            GainControl gainControl = getGainControl();

            if (gainControl != null)
            {
                currGain = gainControl.getGain();
            }
            else
            {
                tracer.traceWarn(moduleName, "Gain Control is not supported.");
            }
        }

        return currGain;
    }   //getCurrentGain

    /**
     * This method sets the camera exposure and gain. This can only be done if the camera is in manual exposure mode.
     * If the camera is not already in manual exposure mode, this method will switch the camera to manual exposure mode.
     * It changes nothing if the camera is already in manual exposure mode with the same exposure and gain.
     * Note: This is a synchronous call and may take some time, so it should only be called at robotInit time.
     *
     * @param exposureUsec specifies the exposure time in usec.
     * @param gain specifies the camera gain, null if setting exposure only.
     * @return true if successful, false otherwise.
     */
    public boolean setManualExposure(long exposureUsec, Integer gain)
    {
        boolean success;
        ExposureControl exposureControl = getExposureControl();

        if (exposureControl == null)
        {
            success = false;
        }
        else
        {
            GainControl gainControl = gain != null? getGainControl(): null;

            if (exposureControl.getMode() == ExposureControl.Mode.Manual &&
                exposureControl.getExposure(TimeUnit.MICROSECONDS) == exposureUsec &&
                (gainControl == null || gainControl.getGain() == gain))
            {
                // Already set.
                success = true;
            }
            else
            {
                if (exposureControl.getMode() == ExposureControl.Mode.Manual)
                {
                    success = true;
                }
                else
                {
                    success = exposureControl.setMode(ExposureControl.Mode.Manual);
                    TrcTimer.sleep(50);
                }

                if (success)
                {
                    success = exposureControl.setExposure(exposureUsec, TimeUnit.MICROSECONDS);
                    TrcTimer.sleep(20);
                }

                if (success && gain != null)
                {
                    if (gainControl != null)
                    {
                        success = gainControl.setGain(gain);
                        TrcTimer.sleep(20);
                    }
                    else
                    {
                        tracer.traceWarn(moduleName, "Gain Control is not supported.");
                    }
                }
            }
        }

        return success;
    }   //setManualExposure

    /**
     * This method sets the camera to auto exposure if it is in manual exposure mode. The camera may keep manual
     * exposure from a previous OpMode until it is power cycled. It uses the first supported mode of AperturePriority,
     * Auto and ContinuousAuto (UVC webcams such as the Logitech C920 default to AperturePriority). A camera already in
     * a mode other than Manual is left alone.
     * Note: This is a synchronous call and may take some time, so it should only be called at robotInit time.
     *
     * @return true if the camera is in an auto exposure mode, false otherwise.
     */
    public boolean setAutoExposure()
    {
        boolean success = false;
        ExposureControl exposureControl = getExposureControl();

        if (exposureControl != null)
        {
            if (exposureControl.getMode() != ExposureControl.Mode.Manual)
            {
                success = true;
            }
            else
            {
                ExposureControl.Mode autoMode =
                    exposureControl.isModeSupported(ExposureControl.Mode.AperturePriority)?
                        ExposureControl.Mode.AperturePriority:
                    exposureControl.isModeSupported(ExposureControl.Mode.Auto)?
                        ExposureControl.Mode.Auto:
                    exposureControl.isModeSupported(ExposureControl.Mode.ContinuousAuto)?
                        ExposureControl.Mode.ContinuousAuto: null;

                if (autoMode != null)
                {
                    success = exposureControl.setMode(autoMode);
                    TrcTimer.sleep(50);
                }
                else
                {
                    tracer.traceWarn(moduleName, "Camera supports no auto exposure mode.");
                }
            }
        }

        return success;
    }   //setAutoExposure

    /**
     * This method returns the camera focus mode.
     *
     * @return focus mode, null if unsuccessful.
     */
    public FocusControl.Mode getFocusMode()
    {
        FocusControl focusControl = getFocusControl();

        return focusControl != null? focusControl.getMode(): null;
    }   //getFocusMode

    /**
     * This method returns the camera min and max focus length setting.
     *
     * @return array containing min and max focus lengths in camera specific units, null if unsuccessful.
     */
    public double[] getFocusSetting()
    {
        FocusControl focusControl = getFocusControl();

        return focusControl != null?
            new double[] {focusControl.getMinFocusLength(), focusControl.getMaxFocusLength()}: null;
    }   //getFocusSetting

    /**
     * This method returns the current camera focus length.
     *
     * @return current focus length in camera specific units, null if unsuccessful.
     */
    public Double getCurrentFocusLength()
    {
        FocusControl focusControl = getFocusControl();

        return focusControl != null? focusControl.getFocusLength(): null;
    }   //getCurrentFocusLength

    /**
     * This method sets the camera to fixed focus at the given focus length, disabling autofocus. The camera may keep
     * its focus mode from a previous OpMode until it is power cycled, so the mode and focus length are changed only if
     * they differ.
     *
     * @param focusLength specifies the focus length in camera specific units (see getFocusSetting for the range).
     * @return true if successful, false otherwise.
     */
    public boolean setFixedFocus(double focusLength)
    {
        boolean success = false;
        FocusControl focusControl = getFocusControl();

        if (focusControl != null && focusControl.isModeSupported(FocusControl.Mode.Fixed))
        {
            success = focusControl.getMode() == FocusControl.Mode.Fixed ||
                      focusControl.setMode(FocusControl.Mode.Fixed);
            if (success && focusControl.getFocusLength() != focusLength)
            {
                success = focusControl.setFocusLength(focusLength);
            }
        }

        return success;
    }   //setFixedFocus

    /**
     * This method sets the camera to autofocus if it is not already. The camera may keep fixed focus from a previous
     * OpMode until it is power cycled. It uses the first supported mode of ContinuousAuto and Auto.
     *
     * @return true if the camera is in an autofocus mode, false otherwise.
     */
    public boolean setAutoFocus()
    {
        boolean success = false;
        FocusControl focusControl = getFocusControl();

        if (focusControl != null)
        {
            FocusControl.Mode mode = focusControl.getMode();

            if (mode == FocusControl.Mode.ContinuousAuto || mode == FocusControl.Mode.Auto)
            {
                success = true;
            }
            else if (focusControl.isModeSupported(FocusControl.Mode.ContinuousAuto))
            {
                success = focusControl.setMode(FocusControl.Mode.ContinuousAuto);
            }
            else if (focusControl.isModeSupported(FocusControl.Mode.Auto))
            {
                success = focusControl.setMode(FocusControl.Mode.Auto);
            }
            else
            {
                tracer.traceWarn(moduleName, "Camera supports no autofocus mode.");
            }
        }

        return success;
    }   //setAutoFocus

}   //class FtcVision
