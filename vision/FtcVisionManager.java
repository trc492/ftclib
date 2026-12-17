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

package ftclib.vision;

import androidx.annotation.NonNull;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.EnumSet;

import ftclib.driverio.FtcDashboard;
import ftclib.robotcore.FtcOpMode;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDbgTrace;
import trclib.vision.TrcOpenCvColorBlobPipeline;
import trclib.vision.TrcVision;

/**
 * This class manages the robot's cameras (one Limelight and up to two webcams) and their vision jobs. Each camera is
 * given a list of jobs (AprilTag, GameElement) it can do. A camera can have several jobs and several cameras can
 * share a job. Jobs are enabled per camera (or on every camera that has them), so a camera only runs the jobs it is
 * doing now and can change roles at run time. The detect methods merge the results of every camera with the job
 * enabled (or of one given camera) and sort them, so callers don't need to know which camera does what.
 * <p>
 * Webcams share one vision portal. With two webcams, only the active one sends frames, and only its processors of its
 * enabled jobs are enabled, so each result uses its own webcam's camera pose. Webcams detect game elements by color
 * blob (EOCV). The Limelight runs one pipeline at a time: AprilTag for the AprilTag job, and the pipeline of its game
 * element method (ColorBlob, Python or NeuralNet) for the GameElement job. Switching pipelines costs a few frames.
 * <p>
 * The season specific parts (camera info, color thresholds, game elements, AprilTag field poses, target sizes) are
 * supplied through Params. A season class may extend this class and override onTargetDetected (e.g. for LED
 * indicators).
 */
public class FtcVisionManager
{
    /**
     * This enum specifies the vision jobs. Each camera gets a list of these jobs.
     */
    public enum VisionJob
    {
        AprilTag,
        GameElement
    }   //enum VisionJob

    /**
     * This enum specifies the methods to detect game elements. Webcams always use ColorBlob (EOCV color blob
     * processor). The Limelight uses the method given in Params.setLimelight: ColorBlob (built-in color pipeline),
     * Python (Python script pipeline) or NeuralNet.
     */
    public enum GameElementMethod
    {
        ColorBlob,
        Python,
        NeuralNet
    }   //enum GameElementMethod

    /**
     * This enum specifies the Limelight pipelines. The default pipeline index is the ordinal; it can be changed with
     * Params.setLimelightPipelineIndex to match the pipelines set up on the Limelight.
     */
    public enum LimelightPipeline
    {
        AprilTag,
        ColorBlob,
        Python,
        NeuralNet
    }   //enum LimelightPipeline

    /**
     * This interface is implemented by the season's game element types. It tells each game element method how to
     * recognize the game element.
     */
    public interface GameElement
    {
        /**
         * This method returns the label of the color threshold set of the game element (webcam EOCV color blob).
         *
         * @return color blob label.
         */
        String getColorBlobLabel();

        /**
         * This method returns the input ID of the game element for the Limelight Python script.
         *
         * @return Python input ID.
         */
        double getPythonInputId();

        /**
         * This method returns the class name of the game element for the Limelight NeuralNet.
         *
         * @return NeuralNet class name.
         */
        String getNeuralNetClassName();
    }   //interface GameElement

    /**
     * This class contains the vision manager parameters.
     */
    public static class Params
    {
        private TrcVision.CameraInfo limelightInfo = null;
        private GameElementMethod limelightGameElementMethod = null;
        private final EnumSet<VisionJob> limelightJobs = EnumSet.noneOf(VisionJob.class);
        private final int[] limelightPipelineIndices = {0, 1, 2, 3};
        private final ArrayList<TrcVision.CameraInfo> webcamInfos = new ArrayList<>();
        private final ArrayList<EnumSet<VisionJob>> webcamJobs = new ArrayList<>();
        private TrcVision.AprilTagFieldPose aprilTagFieldPose = null;
        private AprilTagProcessor.TagFamily aprilTagFamily = AprilTagProcessor.TagFamily.TAG_36h11;
        private TrcOpenCvColorBlobPipeline.PipelineParams colorBlobPipelineParams = null;
        private Double solvePnpObjectWidth = null;
        private Double solvePnpObjectHeight = null;
        private TrcVision.TargetKnownWidth targetKnownWidth = null;
        private TrcVision.TargetGroundOffset targetGroundOffset = null;
        private boolean showVisionView = false;
        private boolean showVisionStat = false;
        private boolean useCameraStreamProcessor = false;
        private boolean streamColorBlobToDashboard = false;
        private Double webcamFocusLength = null;
        private Long webcamExposure = null;
        private Integer webcamGain = null;

        /**
         * This method returns the string form of the params.
         *
         * @return string form of the params.
         */
        @NonNull
        @Override
        public String toString()
        {
            StringBuilder sb = new StringBuilder("{limelight=");

            sb.append(limelightInfo != null? limelightInfo.camName + limelightJobs + "/" + limelightGameElementMethod:
                                             "none");
            for (int i = 0; i < webcamInfos.size(); i++)
            {
                sb.append(",webcam").append(i + 1).append("=")
                  .append(webcamInfos.get(i).camName).append(webcamJobs.get(i));
            }
            sb.append(",focusLength=").append(webcamFocusLength)
              .append(",exposure=").append(webcamExposure)
              .append(",gain=").append(webcamGain).append("}");

            return sb.toString();
        }   //toString

        /**
         * This method sets the Limelight and its jobs.
         *
         * @param camInfo specifies the Limelight camera info.
         * @param gameElementMethod specifies the game element method of the Limelight, can be null if it doesn't
         *        have the GameElement job.
         * @param jobs specifies the jobs of the Limelight.
         * @return this object for chaining.
         */
        public Params setLimelight(
            TrcVision.CameraInfo camInfo, GameElementMethod gameElementMethod, VisionJob... jobs)
        {
            this.limelightInfo = camInfo;
            this.limelightGameElementMethod = gameElementMethod;
            this.limelightJobs.clear();
            this.limelightJobs.addAll(Arrays.asList(jobs));
            return this;
        }   //setLimelight

        /**
         * This method sets the pipeline index of a Limelight pipeline, to match the pipelines set up on the
         * Limelight. The default is the pipeline's ordinal.
         *
         * @param pipeline specifies the Limelight pipeline.
         * @param pipelineIndex specifies the pipeline index on the Limelight.
         * @return this object for chaining.
         */
        public Params setLimelightPipelineIndex(LimelightPipeline pipeline, int pipelineIndex)
        {
            this.limelightPipelineIndices[pipeline.ordinal()] = pipelineIndex;
            return this;
        }   //setLimelightPipelineIndex

        /**
         * This method adds a webcam and its jobs. Up to two webcams are supported.
         *
         * @param camInfo specifies the webcam camera info.
         * @param jobs specifies the jobs of the webcam.
         * @return this object for chaining.
         * @throws IllegalStateException if two webcams have already been added.
         */
        public Params addWebcam(TrcVision.CameraInfo camInfo, VisionJob... jobs)
        {
            if (webcamInfos.size() >= 2)
            {
                throw new IllegalStateException("Only up to two webcams are supported.");
            }

            EnumSet<VisionJob> jobSet = EnumSet.noneOf(VisionJob.class);
            jobSet.addAll(Arrays.asList(jobs));
            this.webcamInfos.add(camInfo);
            this.webcamJobs.add(jobSet);
            return this;
        }   //addWebcam

        /**
         * This method sets the method to get the field pose of a detected AprilTag (single or cluster) for
         * calculating the robot field pose.
         *
         * @param aprilTagFieldPose specifies the method to get the AprilTag field pose.
         * @return this object for chaining.
         */
        public Params setAprilTagFieldPose(TrcVision.AprilTagFieldPose aprilTagFieldPose)
        {
            this.aprilTagFieldPose = aprilTagFieldPose;
            return this;
        }   //setAprilTagFieldPose

        /**
         * This method sets the AprilTag family of the webcams. The default is TAG_36h11.
         *
         * @param aprilTagFamily specifies the AprilTag family.
         * @return this object for chaining.
         */
        public Params setAprilTagFamily(AprilTagProcessor.TagFamily aprilTagFamily)
        {
            this.aprilTagFamily = aprilTagFamily;
            return this;
        }   //setAprilTagFamily

        /**
         * This method sets the color blob pipeline parameters of the webcams. It is required if a webcam has the
         * GameElement job.
         *
         * @param pipelineParams specifies the color blob pipeline parameters.
         * @return this object for chaining.
         */
        public Params setColorBlobParams(TrcOpenCvColorBlobPipeline.PipelineParams pipelineParams)
        {
            this.colorBlobPipelineParams = pipelineParams;
            return this;
        }   //setColorBlobParams

        /**
         * This method enables SolvePnp for the webcam color blob detection, with the given game element size. Each
         * webcam uses its own lens properties and camera pose (if set in its camera info).
         *
         * @param objectWidth specifies the game element width in inches.
         * @param objectHeight specifies the game element height in inches.
         * @return this object for chaining.
         */
        public Params setSolvePnp(double objectWidth, double objectHeight)
        {
            this.solvePnpObjectWidth = objectWidth;
            this.solvePnpObjectHeight = objectHeight;
            return this;
        }   //setSolvePnp

        /**
         * This method sets the methods to get the real world width and the ground offset of a detected target, so
         * vision can calculate the target position from the camera.
         *
         * @param targetKnownWidth specifies the method to get the target real world width, null if not provided.
         * @param targetGroundOffset specifies the method to get the target ground offset, null if not provided.
         * @return this object for chaining.
         */
        public Params setTargetCallbacks(
            TrcVision.TargetKnownWidth targetKnownWidth, TrcVision.TargetGroundOffset targetGroundOffset)
        {
            this.targetKnownWidth = targetKnownWidth;
            this.targetGroundOffset = targetGroundOffset;
            return this;
        }   //setTargetCallbacks

        /**
         * This method sets the webcam view options.
         *
         * @param showVisionView specifies true to show the camera view (HDMI and Dashboard), false otherwise.
         * @param showVisionStat specifies true to show the stat overlay (HDMI), false otherwise.
         * @return this object for chaining.
         */
        public Params setViewOptions(boolean showVisionView, boolean showVisionStat)
        {
            this.showVisionView = showVisionView;
            this.showVisionStat = showVisionStat;
            return this;
        }   //setViewOptions

        /**
         * This method sets the webcam stream options.
         *
         * @param useCameraStreamProcessor specifies true to add a camera stream processor that streams the active
         *        webcam to Dashboard, false otherwise.
         * @param streamColorBlobToDashboard specifies true to stream the color blob processor output to Dashboard
         *        while the GameElement job is enabled, false otherwise.
         * @return this object for chaining.
         */
        public Params setStreamOptions(boolean useCameraStreamProcessor, boolean streamColorBlobToDashboard)
        {
            this.useCameraStreamProcessor = useCameraStreamProcessor;
            this.streamColorBlobToDashboard = streamColorBlobToDashboard;
            return this;
        }   //setStreamOptions

        /**
         * This method sets the webcam focus. A lens calibration assumes a fixed focus; autofocus changes the
         * effective focal length and scales AprilTag distances.
         *
         * @param focusLength specifies the fixed focus length (camera specific units, see the focus trace for the
         *        range), null for autofocus.
         * @return this object for chaining.
         */
        public Params setWebcamFocus(Double focusLength)
        {
            this.webcamFocusLength = focusLength;
            return this;
        }   //setWebcamFocus

        /**
         * This method sets the webcam exposure. Auto exposure darkens the frame when a bright light is in view, so
         * AprilTags may be too dark to detect. A short exposure also reduces motion blur.
         *
         * @param exposureUsec specifies the manual exposure time in usec, null for auto exposure.
         * @param gain specifies the manual gain, null to leave it as is.
         * @return this object for chaining.
         */
        public Params setWebcamExposure(Long exposureUsec, Integer gain)
        {
            this.webcamExposure = exposureUsec;
            this.webcamGain = gain;
            return this;
        }   //setWebcamExposure

    }   //class Params

    /**
     * This class contains a webcam and the vision of each of its jobs.
     */
    private static class WebcamVision
    {
        final TrcVision.CameraInfo camInfo;
        final WebcamName webcam;
        final FtcVisionAprilTag aprilTagVision;
        final FtcVisionEocvColorBlob colorBlobVision;
        final EnumSet<VisionJob> enabledJobs = EnumSet.noneOf(VisionJob.class);

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param camInfo specifies the webcam info.
         * @param webcam specifies the webcam.
         * @param aprilTagVision specifies the AprilTag vision, null if the webcam doesn't have the AprilTag job.
         * @param colorBlobVision specifies the color blob vision, null if the webcam doesn't have the GameElement job.
         */
        WebcamVision(
            TrcVision.CameraInfo camInfo, WebcamName webcam, FtcVisionAprilTag aprilTagVision,
            FtcVisionEocvColorBlob colorBlobVision)
        {
            this.camInfo = camInfo;
            this.webcam = webcam;
            this.aprilTagVision = aprilTagVision;
            this.colorBlobVision = colorBlobVision;
        }   //WebcamVision

        /**
         * This method checks if the webcam has the given vision job.
         *
         * @param job specifies the vision job.
         * @return true if the webcam has the job, false otherwise.
         */
        boolean hasJob(VisionJob job)
        {
            return job == VisionJob.AprilTag? aprilTagVision != null: colorBlobVision != null;
        }   //hasJob
    }   //class WebcamVision

    public final TrcDbgTrace tracer;
    protected final String instanceName;
    private final Params params;
    private final FtcCameraStreamProcessor cameraStreamProcessor;
    private final ArrayList<WebcamVision> webcamVisions = new ArrayList<>();
    private final EnumSet<VisionJob> limelightEnabledJobs = EnumSet.noneOf(VisionJob.class);
    private final FtcLimelightVision limelightVision;
    private final FtcVision ftcVision;
    private WebcamName activeWebcam = null;
    private int statusUpdateLine = -1;
    private boolean limelightClusterWarned = false;

    /**
     * Constructor: Creates an instance of the object. All vision jobs start disabled.
     *
     * @param instanceName specifies the instance name.
     * @param params specifies the vision manager parameters.
     * @throws IllegalArgumentException if a camera's jobs need parameters that are not set.
     */
    public FtcVisionManager(String instanceName, Params params)
    {
        ArrayList<VisionProcessor> visionProcessorsList = new ArrayList<>();

        this.tracer = new TrcDbgTrace();
        this.instanceName = instanceName;
        this.params = params;
        tracer.traceInfo(instanceName, "Creating vision: params=%s", params);
        // Limelight.
        if (params.limelightInfo != null && !params.limelightJobs.isEmpty())
        {
            if (params.limelightJobs.contains(VisionJob.GameElement) && params.limelightGameElementMethod == null)
            {
                throw new IllegalArgumentException(
                    instanceName + ": Limelight has the GameElement job but no game element method.");
            }
            limelightVision = new FtcLimelightVision(
                params.limelightInfo, params.aprilTagFieldPose, params.targetKnownWidth, params.targetGroundOffset);
        }
        else
        {
            limelightVision = null;
        }
        // Webcams.
        if (params.useCameraStreamProcessor && !params.webcamInfos.isEmpty())
        {
            cameraStreamProcessor = new FtcCameraStreamProcessor();
            visionProcessorsList.add(cameraStreamProcessor);
            com.acmerobotics.dashboard.FtcDashboard.getInstance().startCameraStream(cameraStreamProcessor, 0);
        }
        else
        {
            cameraStreamProcessor = null;
        }

        for (int i = 0; i < params.webcamInfos.size(); i++)
        {
            WebcamVision webcamVision = createWebcamVision(params.webcamInfos.get(i), params.webcamJobs.get(i));

            webcamVisions.add(webcamVision);
            if (webcamVision.aprilTagVision != null)
            {
                visionProcessorsList.add(webcamVision.aprilTagVision.getVisionProcessor());
            }

            if (webcamVision.colorBlobVision != null)
            {
                visionProcessorsList.add(webcamVision.colorBlobVision.getVisionProcessor());
            }
        }

        if (!webcamVisions.isEmpty() && !visionProcessorsList.isEmpty())
        {
            VisionProcessor[] visionProcessors = visionProcessorsList.toArray(new VisionProcessor[0]);
            // One vision portal for up to two webcams. With two webcams, only the active one sends frames.
            ftcVision = new FtcVision(
                webcamVisions.get(0).webcam, webcamVisions.size() > 1? webcamVisions.get(1).webcam: null,
                webcamVisions.get(0).camInfo.camImageWidth, webcamVisions.get(0).camInfo.camImageHeight,
                params.showVisionView, params.showVisionStat, visionProcessors);
            activeWebcam = ftcVision.getActiveWebcam();
            setWebcamFocus(params.webcamFocusLength);
            setWebcamExposure(params.webcamExposure, params.webcamGain);
            // Disable all vision until they are needed.
            for (VisionProcessor processor: visionProcessors)
            {
                ftcVision.setProcessorEnabled(processor, false);
            }
        }
        else
        {
            ftcVision = null;
        }
    }   //FtcVisionManager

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
     * This method creates the vision of each job of a webcam.
     *
     * @param camInfo specifies the webcam info.
     * @param jobs specifies the jobs of the webcam.
     * @return created webcam vision.
     * @throws IllegalArgumentException if the webcam has the GameElement job but no color blob parameters are set.
     */
    private WebcamVision createWebcamVision(TrcVision.CameraInfo camInfo, EnumSet<VisionJob> jobs)
    {
        FtcOpMode opMode = FtcOpMode.getInstance();
        WebcamName webcam = opMode.hardwareMap.get(WebcamName.class, camInfo.camName);
        FtcVisionAprilTag aprilTagVision = null;
        FtcVisionEocvColorBlob colorBlobVision = null;

        if (jobs.contains(VisionJob.AprilTag))
        {
            tracer.traceInfo(instanceName, "Creating %s vision for AprilTag...", camInfo.camName);
            FtcVisionAprilTag.Parameters aprilTagParams = new FtcVisionAprilTag.Parameters()
                .setDrawTagIdEnabled(true)
                .setDrawTagOutlineEnabled(true)
                .setDrawAxesEnabled(false)
                .setDrawCubeProjectionEnabled(false)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);
            aprilTagVision = new FtcVisionAprilTag(
                aprilTagParams, params.aprilTagFamily, camInfo, params.aprilTagFieldPose);
        }

        if (jobs.contains(VisionJob.GameElement))
        {
            if (params.colorBlobPipelineParams == null)
            {
                throw new IllegalArgumentException(
                    instanceName + ": " + camInfo.camName + " has the GameElement job but no color blob params.");
            }
            TrcOpenCvColorBlobPipeline.SolvePnpParams solvePnpParams = null;

            // Webcams detect game elements by color blob.
            tracer.traceInfo(instanceName, "Creating %s vision for GameElement (ColorBlob)...", camInfo.camName);
            if (params.solvePnpObjectWidth != null)
            {
                solvePnpParams = new TrcOpenCvColorBlobPipeline.SolvePnpParams()
                    .setObjectSize(params.solvePnpObjectWidth, params.solvePnpObjectHeight);
                if (camInfo.lensInfo != null)
                {
                    solvePnpParams.setSolvePnpParams(camInfo.lensInfo, camInfo.camPose);
                }
            }
            colorBlobVision = new FtcVisionEocvColorBlob(
                camInfo.camName + ".ColorBlob", params.colorBlobPipelineParams, solvePnpParams, camInfo,
                params.targetKnownWidth, params.targetGroundOffset);
        }

        return new WebcamVision(camInfo, webcam, aprilTagVision, colorBlobVision);
    }   //createWebcamVision

    /**
     * This method closes the vision portal and is normally called at the end of an OpMode.
     */
    public void close()
    {
        if (ftcVision != null)
        {
            ftcVision.close();
        }
    }   //close

    /**
     * This method returns the webcam vision portal.
     *
     * @return webcam vision portal, null if there is no webcam.
     */
    public FtcVision getFtcVision()
    {
        return ftcVision;
    }   //getFtcVision

    /**
     * This method returns the Limelight vision.
     *
     * @return Limelight vision, null if the Limelight is not used.
     */
    public FtcLimelightVision getLimelightVision()
    {
        return limelightVision;
    }   //getLimelightVision

    /**
     * This method enables/disables FPS meter on the viewport.
     *
     * @param enabled specifies true to enable FPS meter, false to disable.
     */
    public void setFpsMeterEnabled(boolean enabled)
    {
        if (ftcVision != null)
        {
            ftcVision.setFpsMeterEnabled(enabled);
        }
    }   //setFpsMeterEnabled

    /**
     * This method enables printing the detect results to the specified line on the dashboard.
     *
     * @param lineNum specifies the line on the dashboard to print vision status.
     */
    public void enableStatusUpdate(int lineNum)
    {
        statusUpdateLine = lineNum;
    }   //enableStatusUpdate

    /**
     * This method disables printing the detect results on the dashboard.
     */
    public void disableStatusUpdate()
    {
        statusUpdateLine = -1;
    }   //disableStatusUpdate

    /**
     * This method is called when a detect call finds a target. Override it to react to detections (e.g. LED
     * indicators). The default does nothing.
     *
     * @param job specifies the vision job of the detection.
     * @param target specifies the detected target.
     */
    protected void onTargetDetected(VisionJob job, TrcVision.TargetInfo target)
    {
    }   //onTargetDetected

    //
    // Vision jobs.
    //

    /**
     * This method checks if a camera has the given vision job (it can do the job).
     *
     * @param camInfo specifies the camera to check, null for any camera.
     * @param job specifies the vision job.
     * @return true if the camera (any camera if camInfo is null) has the job, false otherwise.
     */
    public boolean hasVisionJob(TrcVision.CameraInfo camInfo, VisionJob job)
    {
        boolean hasJob =
            limelightVision != null && (camInfo == null || camInfo == params.limelightInfo) &&
            params.limelightJobs.contains(job);

        // Stop at the first camera that has the job.
        for (int i = 0; !hasJob && i < webcamVisions.size(); i++)
        {
            WebcamVision webcamVision = webcamVisions.get(i);
            hasJob = (camInfo == null || webcamVision.camInfo == camInfo) && webcamVision.hasJob(job);
        }

        return hasJob;
    }   //hasVisionJob

    /**
     * This method enables/disables a vision job on a camera, or on every camera that has it. On a webcam, it
     * enables/disables the job's vision processor (only while it is the active webcam). On the Limelight, enabling
     * switches to the job's pipeline and disabling switches to another enabled job of the Limelight, or turns the
     * Limelight off if there is none. Switching pipelines costs a few frames: enable the job ahead of the detect calls.
     * Disable the jobs a camera doesn't need so it doesn't run their processing.
     *
     * @param camInfo specifies the camera, null for every camera that has the job.
     * @param job specifies the vision job.
     * @param enabled specifies true to enable, false to disable.
     * @throws UnsupportedOperationException if the given camera doesn't have the job.
     */
    public void setVisionJobEnabled(TrcVision.CameraInfo camInfo, VisionJob job, boolean enabled)
    {
        boolean found = false;

        tracer.traceInfo(
            instanceName, "%s vision job %s on %s.", enabled? "Enabling": "Disabling", job,
            camInfo != null? camInfo.camName: "every camera");
        for (WebcamVision webcamVision: webcamVisions)
        {
            if ((camInfo == null || webcamVision.camInfo == camInfo) && webcamVision.hasJob(job))
            {
                setJobEnabled(webcamVision.enabledJobs, job, enabled);
                found = true;
            }
        }

        if (limelightVision != null && (camInfo == null || camInfo == params.limelightInfo) &&
            params.limelightJobs.contains(job))
        {
            setJobEnabled(limelightEnabledJobs, job, enabled);
            updateLimelightPipeline(enabled? job: null);
            found = true;
        }

        if (camInfo != null && !found)
        {
            throw new UnsupportedOperationException(
                instanceName + ": " + camInfo.camName + " doesn't have the " + job + " job.");
        }
        updateWebcamProcessors();
    }   //setVisionJobEnabled

    /**
     * This method checks if a vision job is enabled on a camera.
     *
     * @param camInfo specifies the camera to check, null for any camera.
     * @param job specifies the vision job.
     * @return true if the job is enabled on the camera (any camera if camInfo is null), false otherwise.
     */
    public boolean isVisionJobEnabled(TrcVision.CameraInfo camInfo, VisionJob job)
    {
        boolean enabled =
            limelightVision != null && (camInfo == null || camInfo == params.limelightInfo) &&
            limelightEnabledJobs.contains(job);

        // Stop at the first camera that has the job enabled.
        for (int i = 0; !enabled && i < webcamVisions.size(); i++)
        {
            WebcamVision webcamVision = webcamVisions.get(i);
            enabled = (camInfo == null || webcamVision.camInfo == camInfo) && webcamVision.enabledJobs.contains(job);
        }

        return enabled;
    }   //isVisionJobEnabled

    /**
     * This method disables all vision jobs on all cameras.
     */
    public void disableAllVisionJobs()
    {
        tracer.traceInfo(instanceName, "Disabling all vision jobs.");
        for (WebcamVision webcamVision: webcamVisions)
        {
            webcamVision.enabledJobs.clear();
        }
        limelightEnabledJobs.clear();
        updateWebcamProcessors();
        updateLimelightPipeline(null);
    }   //disableAllVisionJobs

    /**
     * This method adds a job to or removes it from a set of enabled jobs.
     *
     * @param enabledJobs specifies the set of enabled jobs.
     * @param job specifies the vision job.
     * @param enabled specifies true to add, false to remove.
     */
    private static void setJobEnabled(EnumSet<VisionJob> enabledJobs, VisionJob job, boolean enabled)
    {
        if (enabled)
        {
            enabledJobs.add(job);
        }
        else
        {
            enabledJobs.remove(job);
        }
    }   //setJobEnabled

    /**
     * This method enables the vision processors of the enabled jobs on the active webcam and disables all the
     * others, so that each processor only sees the frames of its own webcam and uses that webcam's camera pose.
     */
    private void updateWebcamProcessors()
    {
        for (WebcamVision webcamVision: webcamVisions)
        {
            boolean active = webcamVision.webcam == activeWebcam;

            if (webcamVision.aprilTagVision != null)
            {
                setVisionProcessorEnabled(
                    webcamVision.aprilTagVision.getVisionProcessor(),
                    active && webcamVision.enabledJobs.contains(VisionJob.AprilTag));
            }

            if (webcamVision.colorBlobVision != null)
            {
                boolean enabled = active && webcamVision.enabledJobs.contains(VisionJob.GameElement);
                FtcEocvColorBlobProcessor processor = webcamVision.colorBlobVision.getVisionProcessor();

                if (enabled != isVisionProcessorEnabled(processor))
                {
                    if (enabled)
                    {
                        // Start Dashboard Stream before turning on ColorBlob Processor.
                        setDashboardStreamEnabled(processor, true);
                        setVisionProcessorEnabled(processor, true);
                    }
                    else
                    {
                        setVisionProcessorEnabled(processor, false);
                        setDashboardStreamEnabled(processor, false);
                    }
                }
            }
        }
    }   //updateWebcamProcessors

    /**
     * This method switches the Limelight pipeline to match the enabled jobs.
     *
     * @param requestedJob specifies the job just enabled, null if a job was just disabled.
     */
    private void updateLimelightPipeline(VisionJob requestedJob)
    {
        if (limelightVision != null)
        {
            VisionJob currJob = getLimelightJob();
            VisionJob newJob = null;

            if (requestedJob != null && params.limelightJobs.contains(requestedJob))
            {
                newJob = requestedJob;
            }
            else if (currJob != null && limelightEnabledJobs.contains(currJob))
            {
                newJob = currJob;
            }
            else
            {
                for (VisionJob job: params.limelightJobs)
                {
                    if (limelightEnabledJobs.contains(job))
                    {
                        newJob = job;
                        break;
                    }
                }
            }

            if (newJob != currJob)
            {
                LimelightPipeline pipeline = newJob != null? getLimelightPipeline(newJob): null;

                limelightVision.setVisionEnabled(
                    pipeline != null? params.limelightPipelineIndices[pipeline.ordinal()]: -1);
                tracer.traceInfo(instanceName, "Limelight job: %s -> %s (pipeline %s).", currJob, newJob, pipeline);
            }
        }
    }   //updateLimelightPipeline

    /**
     * This method returns the current job of the Limelight.
     *
     * @return current Limelight job, null if the Limelight is off or not used.
     */
    public VisionJob getLimelightJob()
    {
        VisionJob job = null;

        if (limelightVision != null && limelightVision.isVisionEnabled())
        {
            int pipelineIndex = limelightVision.getPipeline();

            if (pipelineIndex == params.limelightPipelineIndices[LimelightPipeline.AprilTag.ordinal()])
            {
                job = VisionJob.AprilTag;
            }
            else if (params.limelightGameElementMethod != null &&
                     pipelineIndex == params.limelightPipelineIndices[
                         getLimelightPipeline(VisionJob.GameElement).ordinal()])
            {
                job = VisionJob.GameElement;
            }
        }

        return job;
    }   //getLimelightJob

    /**
     * This method returns the Limelight pipeline that does the given job: the AprilTag pipeline for AprilTag, the
     * pipeline of the Limelight game element method for GameElement.
     *
     * @param job specifies the vision job.
     * @return Limelight pipeline of the job.
     */
    private LimelightPipeline getLimelightPipeline(VisionJob job)
    {
        LimelightPipeline pipeline;

        if (job == VisionJob.AprilTag)
        {
            pipeline = LimelightPipeline.AprilTag;
        }
        else
        {
            switch (params.limelightGameElementMethod)
            {
                case ColorBlob:
                    pipeline = LimelightPipeline.ColorBlob;
                    break;

                case Python:
                    pipeline = LimelightPipeline.Python;
                    break;

                case NeuralNet:
                default:
                    pipeline = LimelightPipeline.NeuralNet;
                    break;
            }
        }

        return pipeline;
    }   //getLimelightPipeline

    //
    // Webcams.
    //

    /**
     * This method returns the active webcam if we have two webcams.
     *
     * @return active webcam, null if there is no webcam.
     */
    public WebcamName getActiveWebcam()
    {
        return activeWebcam;
    }   //getActiveWebcam

    /**
     * This method sets the active webcam (e.g. front or back). With two webcams, only the active one sends frames,
     * and its vision processors of the enabled jobs are enabled.
     *
     * @param webcam specifies the webcam to be set as active.
     */
    public void setActiveWebcam(WebcamName webcam)
    {
        if (ftcVision != null && webcam != activeWebcam)
        {
            tracer.traceInfo(instanceName, "Active webcam: %s -> %s.", activeWebcam, webcam);
            ftcVision.setActiveWebcam(webcam);
            activeWebcam = webcam;
            updateWebcamProcessors();
        }
    }   //setActiveWebcam

    /**
     * This method returns the webcam of the given camera info.
     *
     * @param camInfo specifies the webcam camera info.
     * @return webcam, null if the webcam is not used.
     */
    public WebcamName getWebcam(TrcVision.CameraInfo camInfo)
    {
        WebcamName webcam = null;

        for (WebcamVision webcamVision: webcamVisions)
        {
            if (webcamVision.camInfo == camInfo)
            {
                webcam = webcamVision.webcam;
                break;
            }
        }

        return webcam;
    }   //getWebcam

    /**
     * This method steps the color blob video output of the active webcam to the next intermediate step of its color
     * blob pipeline (e.g. the input frame, the color converted frame, each color's threshold mask), for tuning the
     * color thresholds. The output is shown on Dashboard and the Driver Station only while the color blob processor
     * streams to Dashboard: Params setStreamOptions streamColorBlobToDashboard set and the GameElement job enabled on
     * that webcam.
     */
    public void setNextColorBlobVideoOutput()
    {
        for (WebcamVision webcamVision: webcamVisions)
        {
            if (webcamVision.colorBlobVision != null && webcamVision.webcam == activeWebcam)
            {
                webcamVision.colorBlobVision.getVisionProcessor().setNextVideoOutput();
                if (params.streamColorBlobToDashboard)
                {
                    tracer.traceInfo(instanceName, "%s: next color blob video output.", webcamVision.camInfo.camName);
                }
                else
                {
                    tracer.traceWarn(
                        instanceName, "%s: color blob video output not shown (color blob Dashboard stream is off).",
                        webcamVision.camInfo.camName);
                }
            }
        }
    }   //setNextColorBlobVideoOutput

    /**
     * This method sets the webcam focus: fixed focus at the given focus length, or autofocus. FtcVision changes the
     * camera only if it differs, because the camera may keep its focus mode from a previous OpMode until it is power
     * cycled.
     *
     * @param focusLength specifies the fixed focus length in camera specific units, null for autofocus.
     */
    private void setWebcamFocus(Double focusLength)
    {
        FocusControl.Mode prevMode = ftcVision.getFocusMode();
        boolean success = focusLength != null? ftcVision.setFixedFocus(focusLength): ftcVision.setAutoFocus();
        double[] focusRange = ftcVision.getFocusSetting();

        tracer.traceInfo(
            instanceName, "Webcam focus: fixed=%s, mode=%s->%s, success=%s, focusLength=%s (range %s)",
            focusLength != null, prevMode, ftcVision.getFocusMode(), success, ftcVision.getCurrentFocusLength(),
            focusRange != null? focusRange[0] + " to " + focusRange[1]: "unknown");
    }   //setWebcamFocus

    /**
     * This method sets the webcam exposure: manual exposure with the given exposure and gain, or auto exposure.
     * FtcVision changes the camera only if it differs, because the camera may keep manual exposure from a previous
     * OpMode until it is power cycled.
     *
     * @param exposureUsec specifies the manual exposure time in usec, null for auto exposure.
     * @param gain specifies the manual gain, null to leave it as is.
     */
    private void setWebcamExposure(Long exposureUsec, Integer gain)
    {
        ExposureControl.Mode prevMode = ftcVision.getExposureMode();
        boolean success =
            exposureUsec != null? ftcVision.setManualExposure(exposureUsec, gain): ftcVision.setAutoExposure();
        long[] exposureRange = ftcVision.getExposureSetting();
        int[] gainRange = ftcVision.getGainSetting();

        tracer.traceInfo(
            instanceName,
            "Webcam exposure: manual=%s, mode=%s->%s, success=%s, exposure=%d usec (range %s), gain=%d (range %s)",
            exposureUsec != null, prevMode, ftcVision.getExposureMode(), success, ftcVision.getCurrentExposure(),
            exposureRange != null? exposureRange[0] + " to " + exposureRange[1]: "unknown",
            ftcVision.getCurrentGain(), gainRange != null? gainRange[0] + " to " + gainRange[1]: "unknown");
    }   //setWebcamExposure

    /**
     * This method displays the webcam exposure settings on the dashboard. This helps tuning camera exposure.
     *
     * @param lineNum specifies the dashboard line number to display the info.
     */
    public void displayExposureSettings(int lineNum)
    {
        if (ftcVision != null)
        {
            long[] exposureSetting = ftcVision.getExposureSetting();
            long currExposure = ftcVision.getCurrentExposure();
            int[] gainSetting = ftcVision.getGainSetting();
            int currGain = ftcVision.getCurrentGain();

            if (exposureSetting != null && gainSetting != null)
            {
                FtcDashboard.getInstance().displayPrintf(
                    lineNum, "Exp: %d (%d:%d), Gain: %d (%d:%d)",
                    currExposure, exposureSetting[0], exposureSetting[1], currGain, gainSetting[0], gainSetting[1]);
            }
        }
    }   //displayExposureSettings

    /**
     * This method enables/disables a webcam vision processor.
     *
     * @param processor specifies the vision processor to enable/disable.
     * @param enabled specifies true to enable, false to disable.
     */
    public void setVisionProcessorEnabled(VisionProcessor processor, boolean enabled)
    {
        if (ftcVision != null && processor != null)
        {
            ftcVision.setProcessorEnabled(processor, enabled);
        }
    }   //setVisionProcessorEnabled

    /**
     * This method checks if a webcam vision processor is enabled.
     *
     * @param processor specifies the vision processor.
     * @return true if enabled, false if disabled.
     */
    public boolean isVisionProcessorEnabled(VisionProcessor processor)
    {
        return ftcVision != null && processor != null && ftcVision.isVisionProcessorEnabled(processor);
    }   //isVisionProcessorEnabled

    /**
     * This method enables/disables the camera stream processor (see Params.setStreamOptions).
     *
     * @param enabled specifies true to enable, false to disable.
     */
    public void setCameraStreamEnabled(boolean enabled)
    {
        if (ftcVision != null && cameraStreamProcessor != null)
        {
            tracer.traceInfo(instanceName, "%s CameraStream Processor.", enabled? "Enabling": "Disabling");
            cameraStreamProcessor.setCameraStreamEnabled(ftcVision, enabled);
        }
    }   //setCameraStreamEnabled

    /**
     * This method checks if the camera stream processor is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    public boolean isCameraStreamEnabled()
    {
        return cameraStreamProcessor != null && cameraStreamProcessor.isCameraStreamEnabled();
    }   //isCameraStreamEnabled

    /**
     * This method enables/disables the Dashboard stream of a color blob processor if streaming is enabled in Params.
     *
     * @param processor specifies the color blob processor.
     * @param enabled specifies true to enable stream, false to disable.
     */
    private void setDashboardStreamEnabled(FtcEocvColorBlobProcessor processor, boolean enabled)
    {
        if (params.streamColorBlobToDashboard)
        {
            if (enabled)
            {
                processor.enableDashboardStream();
            }
            else
            {
                processor.disableDashboardStream();
            }
        }
    }   //setDashboardStreamEnabled

    //
    // AprilTag detection.
    //

    /**
     * This method detects single AprilTags with every camera that has the AprilTag job enabled and returns all of
     * them, merged into one list and sorted.
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param comparator specifies the comparator that sorts the detected AprilTags best first, null for closest first.
     * @param aprilTagIds specifies the IDs of the AprilTags to look for, none or null for any.
     * @return sorted list of detected AprilTags, null if none.
     */
    public ArrayList<TrcVision.TargetInfo> detectAprilTags(
        TrcVision.CameraInfo camInfo, Comparator<? super TrcVision.TargetInfo> comparator, int... aprilTagIds)
    {
        return findAprilTags(camInfo, aprilTagIds, null, false, comparator);
    }   //detectAprilTags

    /**
     * This method detects AprilTag clusters with every camera that has the AprilTag job enabled and returns all of
     * them, merged into one list and sorted. The Limelight doesn't support clusters.
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param comparator specifies the comparator that sorts the detected clusters best first, null for closest first.
     * @param clusterNames specifies the names of the clusters to look for (a cluster matches if its name contains
     *        one of them), none or null for any.
     * @return sorted list of detected AprilTag clusters, null if none.
     */
    public ArrayList<TrcVision.TargetInfo> detectAprilTagClusters(
        TrcVision.CameraInfo camInfo, Comparator<? super TrcVision.TargetInfo> comparator, String... clusterNames)
    {
        return findAprilTags(camInfo, null, clusterNames, true, comparator);
    }   //detectAprilTagClusters

    /**
     * This method detects single AprilTags with every camera that has the AprilTag job enabled and returns the best
     * one according to the comparator.
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param comparator specifies the comparator that sorts the detected AprilTags best first, null for the closest.
     * @param aprilTagIds specifies the IDs of the AprilTags to look for, none or null for any.
     * @return detected AprilTag info, null if none.
     */
    public TrcVision.TargetInfo detectAprilTag(
        TrcVision.CameraInfo camInfo, Comparator<? super TrcVision.TargetInfo> comparator, int... aprilTagIds)
    {
        return getFirstTarget(detectAprilTags(camInfo, comparator, aprilTagIds));
    }   //detectAprilTag

    /**
     * This method detects AprilTag clusters with every camera that has the AprilTag job enabled and returns the best
     * one according to the comparator. The Limelight doesn't support clusters.
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param comparator specifies the comparator that sorts the detected clusters best first, null for the closest.
     * @param clusterNames specifies the names of the clusters to look for (a cluster matches if its name contains
     *        one of them), none or null for any.
     * @return detected AprilTag cluster info, null if none.
     */
    public TrcVision.TargetInfo detectAprilTag(
        TrcVision.CameraInfo camInfo, Comparator<? super TrcVision.TargetInfo> comparator, String... clusterNames)
    {
        return getFirstTarget(detectAprilTagClusters(camInfo, comparator, clusterNames));
    }   //detectAprilTag

    /**
     * This method detects any single AprilTag and returns the best one according to the comparator.
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param comparator specifies the comparator that sorts the detected AprilTags best first, null for the closest.
     * @return detected AprilTag info, null if none.
     */
    public TrcVision.TargetInfo detectAnySingleAprilTag(
        TrcVision.CameraInfo camInfo, Comparator<? super TrcVision.TargetInfo> comparator)
    {
        return getFirstTarget(findAprilTags(camInfo, null, null, false, comparator));
    }   //detectAnySingleAprilTag

    /**
     * This method detects any AprilTag cluster and returns the best one according to the comparator.
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param comparator specifies the comparator that sorts the detected clusters best first, null for the closest.
     * @return detected AprilTag cluster info, null if none.
     */
    public TrcVision.TargetInfo detectAnyAprilTagCluster(
        TrcVision.CameraInfo camInfo, Comparator<? super TrcVision.TargetInfo> comparator)
    {
        return getFirstTarget(findAprilTags(camInfo, null, null, true, comparator));
    }   //detectAnyAprilTagCluster

    /**
     * This method uses vision to find an AprilTag (single, or cluster if no single AprilTag is detected) and returns
     * the robot's field pose computed from it.
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param comparator specifies the comparator that sorts the detected AprilTags best first, null for the closest.
     * @return robot field pose, null if no AprilTag is detected.
     */
    public TrcPose2D getRobotFieldPose(
        TrcVision.CameraInfo camInfo, Comparator<? super TrcVision.TargetInfo> comparator)
    {
        TrcVision.TargetInfo aprilTagInfo = detectAnySingleAprilTag(camInfo, comparator);

        if (aprilTagInfo == null)
        {
            aprilTagInfo = detectAnyAprilTagCluster(camInfo, comparator);
        }

        return aprilTagInfo != null? aprilTagInfo.getRobotPose(): null;
    }   //getRobotFieldPose

    /**
     * This method detects single AprilTags or AprilTag clusters with every camera that has the AprilTag job enabled
     * and returns all of them, merged into one list and sorted.
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param aprilTagIds specifies the IDs of the single AprilTags to look for, null for any.
     * @param clusterNames specifies the names of the clusters to look for, null for any.
     * @param cluster specifies true to look for clusters, false for single AprilTags.
     * @param comparator specifies the comparator that sorts the detected AprilTags best first, null for closest first.
     * @return sorted list of detected AprilTags, null if none.
     */
    private ArrayList<TrcVision.TargetInfo> findAprilTags(
        TrcVision.CameraInfo camInfo, int[] aprilTagIds, String[] clusterNames, boolean cluster,
        Comparator<? super TrcVision.TargetInfo> comparator)
    {
        ArrayList<TrcVision.TargetInfo> targets = new ArrayList<>();

        if (aprilTagIds != null && aprilTagIds.length == 0) aprilTagIds = null;
        if (clusterNames != null && clusterNames.length == 0) clusterNames = null;

        for (WebcamVision webcamVision: webcamVisions)
        {
            // Only the active webcam has its processors enabled.
            if (webcamVision.enabledJobs.contains(VisionJob.AprilTag) && webcamVision.webcam == activeWebcam &&
                (camInfo == null || webcamVision.camInfo == camInfo))
            {
                addTargets(
                    targets,
                    cluster? webcamVision.aprilTagVision.getDetectedClusters(null, clusterNames):
                             webcamVision.aprilTagVision.getDetectedSingles(null, aprilTagIds));
            }
        }

        if (getLimelightJob() == VisionJob.AprilTag && (camInfo == null || camInfo == params.limelightInfo))
        {
            if (!cluster)
            {
                addTargets(
                    targets,
                    limelightVision.getDetectedTargets(FtcLimelightVision.ResultType.Fiducial, null, aprilTagIds));
            }
            else if (!limelightClusterWarned)
            {
                tracer.traceWarn(instanceName, "Limelight doesn't support AprilTag clusters, use a webcam.");
                limelightClusterWarned = true;
            }
        }

        return finishDetection(
            VisionJob.AprilTag, targets, comparator,
            cluster? Arrays.toString(clusterNames): Arrays.toString(aprilTagIds));
    }   //findAprilTags

    //
    // Game element detection.
    //

    /**
     * This method detects game elements with every camera that has the GameElement job enabled and returns all of
     * them, merged into one list and sorted: webcams by color blob (EOCV), the Limelight by its game element method
     * (ColorBlob, Python or NeuralNet). The Limelight built-in color pipeline detects the one color it is configured
     * for and ignores the given game element.
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param comparator specifies the comparator that sorts the detected game elements best first, null for closest
     *        first.
     * @param gameElement specifies the game element to look for, null for any.
     * @return sorted list of detected game elements, null if none.
     */
    public ArrayList<TrcVision.TargetInfo> detectGameElements(
        TrcVision.CameraInfo camInfo, Comparator<? super TrcVision.TargetInfo> comparator, GameElement gameElement)
    {
        ArrayList<TrcVision.TargetInfo> targets = new ArrayList<>();

        for (WebcamVision webcamVision: webcamVisions)
        {
            // Only the active webcam has its processors enabled.
            if (webcamVision.enabledJobs.contains(VisionJob.GameElement) && webcamVision.webcam == activeWebcam &&
                (camInfo == null || webcamVision.camInfo == camInfo))
            {
                addTargets(
                    targets, webcamVision.colorBlobVision.getDetectedTargets(this::colorBlobFilter, gameElement, null));
            }
        }

        if (getLimelightJob() == VisionJob.GameElement && (camInfo == null || camInfo == params.limelightInfo))
        {
            addTargets(targets, getLimelightGameElements(gameElement));
        }

        return finishDetection(VisionJob.GameElement, targets, comparator, "[" + gameElement + "]");
    }   //detectGameElements

    /**
     * This method detects game elements with every camera that has the GameElement job enabled and returns the best
     * one according to the comparator (see detectGameElements).
     *
     * @param camInfo specifies the camera to detect with, null for every camera with the job enabled. A webcam
     *        detects only while it is the active webcam (setActiveWebcam).
     * @param comparator specifies the comparator that sorts the detected game elements best first, null for the
     *        closest.
     * @param gameElement specifies the game element to look for, null for any.
     * @return detected game element info, null if none.
     */
    public TrcVision.TargetInfo detectGameElement(
        TrcVision.CameraInfo camInfo, Comparator<? super TrcVision.TargetInfo> comparator, GameElement gameElement)
    {
        return getFirstTarget(detectGameElements(camInfo, comparator, gameElement));
    }   //detectGameElement

    /**
     * This method gets the game elements detected by the Limelight with its game element method.
     *
     * @param gameElement specifies the game element to look for, null for any.
     * @return detected game elements, null if none.
     */
    private ArrayList<FtcLimelightVision.TargetInfo> getLimelightGameElements(GameElement gameElement)
    {
        ArrayList<FtcLimelightVision.TargetInfo> targets;

        switch (params.limelightGameElementMethod)
        {
            case ColorBlob:
                // The built-in color pipeline detects the one color it is configured for.
                targets = limelightVision.getDetectedTargets(FtcLimelightVision.ResultType.Color, null, null);
                break;

            case Python:
                // The Python script takes the IDs of the game elements to look for as its inputs.
                targets = limelightVision.getDetectedTargets(
                    FtcLimelightVision.ResultType.Python, null,
                    gameElement != null? new double[] {gameElement.getPythonInputId()}: null);
                break;

            case NeuralNet:
            default:
                targets = limelightVision.getDetectedTargets(
                    FtcLimelightVision.ResultType.Detector, null,
                    gameElement != null? gameElement.getNeuralNetClassName(): null);
                break;
        }

        return targets;
    }   //getLimelightGameElements

    /**
     * This method is called by the webcam color blob vision to keep only the color blobs of the expected game
     * element.
     *
     * @param target specifies the detected color blob.
     * @param context specifies the expected game element, null for any.
     * @return true if it matches, false otherwise.
     */
    private boolean colorBlobFilter(TrcVision.TargetInfo target, Object context)
    {
        return context == null || target.label.equals(((GameElement) context).getColorBlobLabel());
    }   //colorBlobFilter

    //
    // Detection helpers.
    //

    /**
     * This method adds the targets detected by one camera to the merged list.
     *
     * @param targets specifies the merged list.
     * @param cameraTargets specifies the targets detected by one camera, can be null.
     */
    private void addTargets(
        ArrayList<TrcVision.TargetInfo> targets, ArrayList<? extends TrcVision.TargetInfo> cameraTargets)
    {
        if (cameraTargets != null)
        {
            targets.addAll(cameraTargets);
        }
    }   //addTargets

    /**
     * This method finishes a detection: it sorts the merged list of all cameras, reports the best target to
     * onTargetDetected and shows it on the status line if enabled.
     *
     * @param job specifies the vision job of the detection.
     * @param targets specifies the merged list of the targets detected by all cameras.
     * @param comparator specifies the comparator that sorts the targets best first, null for closest first.
     * @param targetName specifies the name of what was looked for, for the status line.
     * @return sorted list of detected targets, null if none.
     */
    private ArrayList<TrcVision.TargetInfo> finishDetection(
        VisionJob job, ArrayList<TrcVision.TargetInfo> targets, Comparator<? super TrcVision.TargetInfo> comparator,
        String targetName)
    {
        if (targets.isEmpty())
        {
            targets = null;
        }
        else
        {
            if (targets.size() > 1)
            {
                targets.sort(comparator != null? comparator: this::compareTargetDistance);
            }
            onTargetDetected(job, targets.get(0));
        }

        if (statusUpdateLine != -1)
        {
            FtcDashboard.getInstance().displayPrintf(
                statusUpdateLine, "%s%s: %s", job, targetName, targets != null? targets.get(0): "Not found.");
        }

        return targets;
    }   //finishDetection

    /**
     * This method returns the first (best) target of a sorted list.
     *
     * @param targets specifies the sorted list of targets, can be null.
     * @return first target, null if the list is null.
     */
    private TrcVision.TargetInfo getFirstTarget(ArrayList<TrcVision.TargetInfo> targets)
    {
        return targets != null? targets.get(0): null;
    }   //getFirstTarget

    /**
     * This method is called to sort targets by increasing target distance.
     *
     * @param a specifies the first target.
     * @param b specifies the second target.
     * @return negative value if a is closer than b, 0 if a and b have equal distances or a distance is unknown,
     *         positive value if a is farther than b.
     */
    private int compareTargetDistance(TrcVision.TargetInfo a, TrcVision.TargetInfo b)
    {
        Double distA = a.getTargetDistance();
        Double distB = b.getTargetDistance();

        return distA == null || distB == null? 0: Double.compare(distA, distB);
    }   //compareTargetDistance

}   //class FtcVisionManager
