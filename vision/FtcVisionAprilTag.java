/*
 * Copyright (c) 2023 Titan Robotics Club (http://www.titanrobotics.com)
 * Based on sample code by Robert Atkinson.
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

import org.apache.commons.math3.geometry.euclidean.threed.Rotation;
import org.apache.commons.math3.geometry.euclidean.threed.RotationConvention;
import org.apache.commons.math3.geometry.euclidean.threed.RotationOrder;
import org.firstinspires.ftc.robotcore.external.matrices.MatrixF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.Locale;

import trclib.dataprocessor.TrcUtil;
import trclib.pathdrive.TrcPose2D;
import trclib.pathdrive.TrcPose3D;
import trclib.robotcore.TrcDbgTrace;
import trclib.timer.TrcTimer;
import trclib.vision.TrcVision;

/**
 * This class encapsulates the AprilTag vision processor to make all vision processors conform to our framework
 * library. By doing so, one can switch between different vision processors and have access to a common interface.
 * <p>
 * Frames: the AprilTag pose relative to the camera comes as the raw pose (X right, Y down, Z out of the camera) and
 * ftcPose (X right, Y out of the camera, Z up); the camera field pose (AprilTagDetection.robotPose) is read in the
 * FTC field frame as X right of a red driver facing blue and Y toward the blue alliance wall. They are converted to
 * the TRC frames (WPILib: X forward, Y left, Z up, counter-clockwise positive; field X toward the blue alliance wall)
 * in inches and degrees.
 */
public class FtcVisionAprilTag
{
    private static final String moduleName = FtcVisionAprilTag.class.getSimpleName();
    // Relabels a vector from the right/forward/up axes to the TRC forward/left/up axes: (x, y, z) -> (y, -x, z).
    private static final Rotation RIGHT_FORWARD_UP_TO_TRC =
        new Rotation(new double[][] {{0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 1.0e-9);

    /**
     * This class encapsulates info of the detected target. It extends TrcVision.TargetInfo that requires this class
     * to provide methods to return info of the detected target.
     */
    public static class TargetInfo extends TrcVision.TargetInfo
    {
        // If the detected object is a Single AprilTag detection, TrcVision.TargetInfo.label contains the string
        // form of the AprilTag ID. If the detected object is an AprilTag Cluster, TrcVision.TargetInfo.label
        // contains the Cluster name.
        public final AprilTagDetection aprilTagDetection;
        public final TrcVision.CameraInfo cameraInfo;
        // singleAprilTagId is null for cluster detection.
        public final Integer singleAprilTagId;
        public final double timestampSec;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param aprilTagDetection specifies the detected AprilTag object.
         * @param cameraInfo specifies camera info.
         * @param aprilTagFieldPoseCallback specifies the method to call to get the AprilTag field pose for calculating
         *        robot pose, can be null if not provided.
         */
        public TargetInfo(
            AprilTagDetection aprilTagDetection, TrcVision.CameraInfo cameraInfo,
            TrcVision.AprilTagFieldPose aprilTagFieldPoseCallback)
        {
            super(aprilTagDetection instanceof AprilTagSingleDetection?
                    Integer.toString(((AprilTagSingleDetection) aprilTagDetection).id):
                    ((AprilTagClusterDetection) aprilTagDetection).metadata.name,
                  cameraInfo, aprilTagFieldPoseCallback);
            this.aprilTagDetection = aprilTagDetection;
            this.cameraInfo = cameraInfo;
            this.singleAprilTagId = aprilTagDetection instanceof AprilTagSingleDetection?
                ((AprilTagSingleDetection) aprilTagDetection).id: null;
            this.timestampSec = aprilTagDetection.frameAcquisitionNanoTime/1_000_000_000.0;
        }   //TargetInfo

        /**
         * This method returns the string form of the target info.
         *
         * @return string form of the target info.
         */
        @NonNull
        @Override
        public String toString()
        {
            if (aprilTagDetection.ftcPose != null)
            {
                return super.toString() +
                       String.format(
                           Locale.US,
                           ", singleId=%d, ftpPose=(xyz=%.1f/%.1f/%.1f,pry=%.1f/%.1f/%.1f,rbe=%.1f/%.1f/%.1f)" +
                           ", timestamp=%.3f",
                           singleAprilTagId, aprilTagDetection.ftcPose.x, aprilTagDetection.ftcPose.y,
                           aprilTagDetection.ftcPose.z, aprilTagDetection.ftcPose.pitch,
                           aprilTagDetection.ftcPose.roll, aprilTagDetection.ftcPose.yaw,
                           aprilTagDetection.ftcPose.range, aprilTagDetection.ftcPose.bearing,
                           aprilTagDetection.ftcPose.elevation, timestampSec);
            }
            else
            {
                return super.toString() +
                       String.format(Locale.US, ", singleId=%d, timestamp=%.3f", singleAprilTagId, timestampSec);
            }
        }   //toString

        //
        // Implement TrcVision.TargetInfo abstract methods.
        //

        /**
         * This method returns the robot field pose on the ground.
         *
         * @return robot field pose.
         */
        @Override
        public TrcPose2D getRobotPose()
        {
            if (robotPose == null)
            {
                if (aprilTagFieldPoseCallback == null)
                {
                    // FTC SDK will provide robot pose in camera space.
                    if (aprilTagDetection.robotPose != null)
                    {
                        // TODO: this code path has not been verified.
                        TrcPose3D camFieldPose3d = fromAprilTagFieldPose(aprilTagDetection.robotPose);
                        // Robot Field Pose = Camera Field Pose + (Local Camera Mount Offset Inverse)
                        TrcPose3D robotFieldPose3d = cameraInfo.camPose != null?
                            camFieldPose3d.addRelativePose(cameraInfo.camPose.inverse()): camFieldPose3d;
                        robotPose = new TrcPose2D(
                            robotFieldPose3d.x, robotFieldPose3d.y, TrcUtil.normalizeAngle(robotFieldPose3d.yaw));
                    }
                }
                else
                {
                    robotPose = getRobotPoseByTargetFieldPose(aprilTagFieldPoseCallback.getFieldPose(this));
                }
            }

            return robotPose;
        }   //getRobotPose

        /**
         * This method returns the age of the frame of this detection: the time since the frame was captured.
         *
         * @return frame age in seconds.
         */
        @Override
        public double getFrameAge()
        {
            return (TrcTimer.getNanoTime() - aprilTagDetection.frameAcquisitionNanoTime)/1_000_000_000.0;
        }   //getFrameAge

        /**
         * This method returns the projected 2D pose on the ground of the detected target relative to the camera.
         *
         * @return pose of the detected target relative to camera, null if not supported.
         */
        @Override
        public TrcPose2D getTargetPose()
        {
            if (targetPose2d == null)
            {
                if (aprilTagDetection.ftcPose != null)
                {
                    TrcPose3D trc3dTargetPose = fromAprilTagPose(aprilTagDetection);
                    targetPose3d = cameraInfo.camPose.addRelativePose(trc3dTargetPose);
                    targetPose2d = targetPose3d.toTrcPose2D();
                    targetDistance = aprilTagDetection.ftcPose.range;
                }
            }

            return targetPose2d;
        }   //getTargetPose

        /**
         * This method returns the target's real world ground distance from the camera.
         *
         * @return target real world ground distance, null if not supported.
         */
        @Override
        public Double getTargetDistance()
        {
            if (targetDistance == null)
            {
                // getTargetPose will calculate targetDistance.
                getTargetPose();
            }

            return targetDistance;
        }   //getTargetDistance

        /**
         * This method returns the target's real world width.
         *
         * @return target real world width, null if not supported.
         */
        @Override
        public Double getTargetWidth()
        {
            if (targetWidth == null)
            {
                // Cannot determine width for AprilTag cluster.
                if (aprilTagDetection instanceof AprilTagSingleDetection)
                {
                    // targetWidth is only supported with Single Detection.
                    AprilTagSingleDetection singleDet = (AprilTagSingleDetection) aprilTagDetection;
                    targetWidth = singleDet.metadata.tagsize;
                }
            }

            return targetWidth;
        }   //getTargetWidth

        /**
         * This method returns the normalized area percent of the detected target.
         *
         * @return normalized area percent of the detected target (0.0 to 1.0), null if not supported.
         */
        @Override
        public Double getNormalizedTargetArea()
        {
            if (normalizedTargetArea == null)
            {
                if (rotatedRectVertices == null)
                {
                    getRotatedRectVertices();
                }

                if (rotatedRectVertices != null)
                {
                    // Wrap points inside an OpenCV MatOfPoint container
                    MatOfPoint contour = new MatOfPoint();
                    contour.fromArray(rotatedRectVertices);
                    // Compute the area (false = return absolute value instead of signed area)
                    normalizedTargetArea =
                        Imgproc.contourArea(contour, false) / (cameraInfo.camImageWidth*cameraInfo.camImageHeight);
                    contour.release();
                }
            }

            return normalizedTargetArea;
        }   //getNormalizedTargetArea

        /**
         * This method returns the pixel rect of the detected target.
         *
         * @return pixel rect of the detected target, null if not supported.
         */
        @Override
        public Rect getPixelRect()
        {
            if (pixelRect == null)
            {
                // getRotatedRectVertices will calculate pixelRect.
                getRotatedRectVertices();
            }

            return pixelRect;
        }   //getPixelRect

        /**
         * This method returns the pixel width of the detected target. This may be different from pixel rect width.
         * If the target is rotated, this will give you a more accurate width.
         *
         * @return target pixel width, null if not supported.
         */
        @Override
        public Double getPixelWidth()
        {
            if (pixelWidth == null)
            {
                // getRotatedRectVertices will calculate pixelWidth.
                getRotatedRectVertices();
            }

            return pixelWidth;
        }   //getPixelWidth

        /**
         * This method returns the pixel height of the detected target. This may be different from pixel rect height.
         * If the target is rotated, this will give you a more accurate height.
         *
         * @return target pixel height, null if not supported.
         */
        @Override
        public Double getPixelHeight()
        {
            if (pixelHeight == null)
            {
                // getRotatedRectVertices will calculate pixelHeight.
                getRotatedRectVertices();
            }

            return pixelHeight;
        }   //getPixelHeight

        /**
         * This method returns the target's rotated rectangle angle.
         *
         * @return rotated rectangle angle, null if not supported.
         */
        @Override
        public Double getRotatedRectAngle()
        {
            if (rotatedRectAngle == null)
            {
                // getRotatedRectVertices will calculate rotatedRectAngle.
                getRotatedRectVertices();
            }

            return rotatedRectAngle;
        }   //getRotatedRectAngle

        /**
         * This method returns the rotated rect vertices of the detected target.
         *
         * @return rotated rect vertices, null if not supported.
         */
        @Override
        public Point[] getRotatedRectVertices()
        {
            if (rotatedRectVertices == null)
            {
                // AprilTag cluster does not support vertices.
                if (aprilTagDetection instanceof AprilTagSingleDetection)
                {
                    // rotatedRectVertices is only supported with Single Detection.
                    AprilTagSingleDetection singleDet = (AprilTagSingleDetection) aprilTagDetection;
                    if (singleDet.corners != null && singleDet.corners.length > 0)
                    {
                        double xMin = Double.MAX_VALUE, xMax = -Double.MAX_VALUE;
                        double yMin = Double.MAX_VALUE, yMax = -Double.MAX_VALUE;

                        rotatedRectVertices = singleDet.corners;
                        for (Point point: singleDet.corners)
                        {
                            if (point.x < xMin) xMin = point.x;
                            if (point.x > xMax) xMax = point.x;
                            if (point.y < yMin) yMin = point.y;
                            if (point.y > yMax) yMax = point.y;
                        }
                        pixelRect = new Rect((int)xMin, (int)yMin, (int)(xMax - xMin), (int)(yMax - yMin));
                        // Calculate vertices related info: pixelWidth, pixelHeight and rotatedRectAngle.
                        double side1 = TrcUtil.magnitude(
                            rotatedRectVertices[1].x - rotatedRectVertices[0].x,
                            rotatedRectVertices[1].y - rotatedRectVertices[0].y);
                        double side2 = TrcUtil.magnitude(
                            rotatedRectVertices[2].x - rotatedRectVertices[1].x,
                            rotatedRectVertices[2].y - rotatedRectVertices[1].y);
                        if (side2 > side1)
                        {
                            pixelWidth = side1;
                            pixelHeight = side2;
                            rotatedRectAngle = Math.toDegrees(Math.atan(
                                (rotatedRectVertices[1].y - rotatedRectVertices[0].y) /
                                (rotatedRectVertices[1].x - rotatedRectVertices[0].x)));
                        }
                        else
                        {
                            pixelWidth = side2;
                            pixelHeight = side1;
                            rotatedRectAngle = Math.toDegrees(Math.atan(
                                (rotatedRectVertices[2].y - rotatedRectVertices[1].y) /
                                (rotatedRectVertices[2].x - rotatedRectVertices[1].x)));
                        }
                    }
                }
            }

            return rotatedRectVertices;
        }   //getRotatedRectVertices

    }   //class TargetInfo

    /**
     * This class encapsulates all the parameters for creating the AprilTag vision processor. If this is not used,
     * all default parameters will be applied.
     */
    public static class Parameters
    {
        boolean drawTagId = true;
        boolean drawTagOutline = true;
        boolean drawAxes = false;
        boolean drawCubeProjection = false;
        double[] lensIntrinsics = null;
        DistanceUnit distanceUnit = DistanceUnit.INCH;
        AngleUnit angleUnit = AngleUnit.DEGREES;

        public Parameters setDrawTagIdEnabled(boolean enabled)
        {
            this.drawTagId = enabled;
            return this;
        }   //setDrawTagIdEnabled

        public Parameters setDrawTagOutlineEnabled(boolean enabled)
        {
            this.drawTagOutline = enabled;
            return this;
        }   //setDrawTagOutlineEnabled

        public Parameters setDrawAxesEnabled(boolean enabled)
        {
            this.drawAxes = enabled;
            return this;
        }   //setDrawAxesEnabled

        public Parameters setDrawCubeProjectionEnabled(boolean enabled)
        {
            this.drawCubeProjection = enabled;
            return this;
        }   //setDrawCubeProjectionEnabled

        public Parameters setLensIntrinsics(double fx, double fy, double cx, double cy)
        {
            this.lensIntrinsics = new double[] {fx, fy, cx, cy};
            return this;
        }   //setLensIntrinsics

        public Parameters setOutputUnits(DistanceUnit distanceUnit, AngleUnit angleUnit)
        {
            this.distanceUnit = distanceUnit;
            this.angleUnit = angleUnit;
            return this;
        }   //setOutputUnits
    }   //class Parameters

    public final TrcDbgTrace tracer;
    private final String instanceName;
    private final TrcVision.CameraInfo cameraInfo;
    private final TrcVision.AprilTagFieldPose aprilTagFieldPoseCallback;
    private final AprilTagProcessor aprilTagProcessor;
    private TargetInfo lastDetectedTarget = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param params specifies the AprilTag parameters, can be null if using default parameters.
     * @param tagFamily specifies the tag family.
     * @param cameraInfo specifies camera info.
     * @param aprilTagFieldPoseCallback specifies the method to call to get the AprilTag field pose for calculating
     *                                  robot pose, can be null if not provided.
     */
    public FtcVisionAprilTag(
        Parameters params, AprilTagProcessor.TagFamily tagFamily, TrcVision.CameraInfo cameraInfo,
        TrcVision.AprilTagFieldPose aprilTagFieldPoseCallback)
    {
        this.tracer = new TrcDbgTrace();
        this.instanceName = cameraInfo.camName;
        this.cameraInfo = cameraInfo;
        this.aprilTagFieldPoseCallback = aprilTagFieldPoseCallback;
        // Create the AprilTag processor.
        AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder().setTagFamily(tagFamily);
        if (params != null)
        {
            if (params.lensIntrinsics != null)
            {
                builder.setLensIntrinsics(
                    params.lensIntrinsics[0], params.lensIntrinsics[1],
                    params.lensIntrinsics[2], params.lensIntrinsics[3]);
            }
            builder
                .setDrawTagID(params.drawTagId)
                .setDrawTagOutline(params.drawTagOutline)
                .setDrawAxes(params.drawAxes)
                .setDrawCubeProjection(params.drawCubeProjection)
                .setOutputUnits(params.distanceUnit, params.angleUnit);
        }
        aprilTagProcessor = builder.build();
    }   //FtcVisionAprilTag

    /**
     * This method returns the tag family string.
     *
     * @return tag family string.
     */
    @NonNull
    @Override
    public String toString()
    {
        return instanceName;
    }   //toString

    /**
     * This method returns the AprilTag vision processor.
     *
     * @return AprilTag vision processor.
     */
    public AprilTagProcessor getVisionProcessor()
    {
        return aprilTagProcessor;
    }   //getVisionProcessor

    /**
     * This method returns an array list of target info on the detected targets.
     *
     * @param comparator specifies the comparator to sort the array if provided, can be null if not provided.
     * @return sorted target info array list.
     */
    public ArrayList<TargetInfo> getDetectedTargets(Comparator<? super TargetInfo> comparator)
    {
        ArrayList<TargetInfo> targetsInfo = null;
        ArrayList<AprilTagDetection> targets = aprilTagProcessor.getFreshDetections();

        if (targets != null && !targets.isEmpty())
        {
            targetsInfo = new ArrayList<>();
            for (AprilTagDetection aprilTagDet: targets)
            {
                TargetInfo targetInfo = new TargetInfo(aprilTagDet, cameraInfo, aprilTagFieldPoseCallback);
                tracer.traceDebug(
                    instanceName, "AprilTagInfo=%s, targetPose3d=%s, robotPose=%s",
                    targetInfo, targetInfo.getTargetPose3d(), targetInfo.getRobotPose());
                targetsInfo.add(targetInfo);
            }

            if (comparator != null && targetsInfo.size() > 1)
            {
                targetsInfo.sort(comparator);
            }
        }

        return targetsInfo;
    }   //getDetectedTargets

    /**
     * This method returns the target info of the best detected AprilTag, single or cluster.
     *
     * @param lastTimestamp specifies the timestamp of the detected target in a previous call, null if not provided.
     *                      In the case when there is no fresh data, the last cached target data will be returned if
     *                      it is newer than lastTimestamp.
     * @param comparator specifies the comparator to sort the array if provided, can be null if not provided.
     * @return information about the best detected target.
     */
    public TargetInfo getBestDetectedTarget(Double lastTimestamp, Comparator<? super TargetInfo> comparator)
    {
        TargetInfo bestTarget = null;
        ArrayList<TargetInfo> detectedTargets = getDetectedTargets(comparator);

        if (detectedTargets != null && !detectedTargets.isEmpty())
        {
            bestTarget = detectedTargets.get(0);
            lastDetectedTarget = bestTarget;
        }
        else if (lastTimestamp != null && lastDetectedTarget != null &&
                 lastDetectedTarget.timestampSec > lastTimestamp)
        {
            bestTarget = lastDetectedTarget;
        }

        return bestTarget;
    }   //getBestDetectedTarget

    /**
     * This method returns an array list of target info on the detected single AprilTags.
     *
     * @param comparator specifies the comparator to sort the array if provided, can be null if not provided.
     * @param aprilTagIds specifies the IDs of the AprilTags to look for, none or null if matching for any ID.
     * @return sorted target info array list, null if none.
     */
    public ArrayList<TargetInfo> getDetectedSingles(Comparator<? super TargetInfo> comparator, int... aprilTagIds)
    {
        ArrayList<TargetInfo> detectedTargets = getDetectedTargets(null);

        if (detectedTargets != null)
        {
            // Process the list backward to make sure removing members won't mess up iteration.
            for (int i = detectedTargets.size() - 1; i >= 0; i--)
            {
                TargetInfo targetInfo = detectedTargets.get(i);
                if (targetInfo.aprilTagDetection instanceof AprilTagClusterDetection ||
                    aprilTagIds != null && aprilTagIds.length > 0 &&
                    matchAprilTagId(targetInfo.singleAprilTagId, aprilTagIds) == -1)
                {
                    // Not the one we want, remove it from the list.
                    detectedTargets.remove(i);
                }
            }

            detectedTargets = sortTargets(detectedTargets, comparator);
        }

        return detectedTargets;
    }   //getDetectedSingles

    /**
     * This method returns an array list of target info on the detected AprilTag clusters.
     *
     * @param comparator specifies the comparator to sort the array if provided, can be null if not provided.
     * @param clusterNames specifies the names of the clusters to look for, none or null if matching for any. A
     *        cluster matches if its name contains any of the given names.
     * @return sorted target info array list, null if none.
     */
    public ArrayList<TargetInfo> getDetectedClusters(Comparator<? super TargetInfo> comparator, String... clusterNames)
    {
        ArrayList<TargetInfo> detectedTargets = getDetectedTargets(null);

        if (detectedTargets != null)
        {
            // Process the list backward to make sure removing members won't mess up iteration.
            for (int i = detectedTargets.size() - 1; i >= 0; i--)
            {
                TargetInfo targetInfo = detectedTargets.get(i);
                if (targetInfo.aprilTagDetection instanceof AprilTagSingleDetection ||
                    clusterNames != null && clusterNames.length > 0 &&
                    !matchClusterName(
                        ((AprilTagClusterDetection) targetInfo.aprilTagDetection).metadata.name, clusterNames))
                {
                    // Not the one we want, remove it from the list.
                    detectedTargets.remove(i);
                }
            }

            detectedTargets = sortTargets(detectedTargets, comparator);
        }

        return detectedTargets;
    }   //getDetectedClusters

    /**
     * This method returns the target info of the best detected single AprilTag.
     *
     * @param lastTimestamp specifies the timestamp of the detected target in a previous call, null if not provided.
     *                      In the case when there is no fresh data, the last cached target data will be returned if
     *                      it is newer than lastTimestamp.
     * @param comparator specifies the comparator to sort the array if provided, can be null if not provided.
     * @param aprilTagIds specifies the IDs of the AprilTags to look for, none or null if matching for any ID.
     * @return information about the best detected target.
     */
    public TargetInfo getBestDetectedSingle(
        Double lastTimestamp, Comparator<? super TargetInfo> comparator, int... aprilTagIds)
    {
        TargetInfo bestTarget = null;
        ArrayList<TargetInfo> detectedTargets = getDetectedSingles(comparator, aprilTagIds);

        if (detectedTargets != null)
        {
            bestTarget = detectedTargets.get(0);
            lastDetectedTarget = bestTarget;
        }
        else if (lastTimestamp != null && lastDetectedTarget != null &&
                 lastDetectedTarget.timestampSec > lastTimestamp &&
                 lastDetectedTarget.aprilTagDetection instanceof AprilTagSingleDetection)
        {
            bestTarget = lastDetectedTarget;
        }

        return bestTarget;
    }   //getBestDetectedSingle

    /**
     * This method returns the target info of the best detected AprilTag cluster.
     *
     * @param lastTimestamp specifies the timestamp of the detected target in a previous call, null if not provided.
     *                      In the case when there is no fresh data, the last cached target data will be returned if
     *                      it is newer than lastTimestamp.
     * @param comparator specifies the comparator to sort the array if provided, can be null if not provided.
     * @param clusterNames specifies the names of the clusters to look for, none or null if matching for any. A
     *        cluster matches if its name contains any of the given names.
     * @return information about the best detected target.
     */
    public TargetInfo getBestDetectedCluster(
        Double lastTimestamp, Comparator<? super TargetInfo> comparator, String... clusterNames)
    {
        TargetInfo bestTarget = null;
        ArrayList<TargetInfo> detectedTargets = getDetectedClusters(comparator, clusterNames);

        if (detectedTargets != null)
        {
            bestTarget = detectedTargets.get(0);
            lastDetectedTarget = bestTarget;
        }
        else if (lastTimestamp != null && lastDetectedTarget != null &&
                 lastDetectedTarget.timestampSec > lastTimestamp &&
                 lastDetectedTarget.aprilTagDetection instanceof AprilTagClusterDetection)
        {
            bestTarget = lastDetectedTarget;
        }

        return bestTarget;
    }   //getBestDetectedCluster

    /**
     * This method sorts the filtered targets.
     *
     * @param targets specifies the filtered targets.
     * @param comparator specifies the comparator to sort the array if provided, can be null if not provided.
     * @return sorted targets, null if the list is empty.
     */
    private ArrayList<TargetInfo> sortTargets(ArrayList<TargetInfo> targets, Comparator<? super TargetInfo> comparator)
    {
        if (targets.isEmpty())
        {
            targets = null;
        }
        else if (comparator != null && targets.size() > 1)
        {
            targets.sort(comparator);
        }

        return targets;
    }   //sortTargets

    /**
     * This method checks if the cluster name contains any of the given names.
     *
     * @param name specifies the cluster name.
     * @param clusterNames specifies the names to match.
     * @return true if it matches any of the names, false otherwise.
     */
    private boolean matchClusterName(String name, String[] clusterNames)
    {
        boolean match = false;

        for (String clusterName: clusterNames)
        {
            if (name.contains(clusterName))
            {
                match = true;
                break;
            }
        }

        return match;
    }   //matchClusterName

    /**
     * This method finds a matching AprilTag ID in the specified array and returns the found index.
     *
     * @param id specifies the AprilTag ID to be matched.
     * @param aprilTagIds specifies the AprilTag ID array to find the given ID.
     * @return index in the array that matched the ID, -1 if not found.
     */
    private int matchAprilTagId(int id, int[] aprilTagIds)
    {
        int matchedIndex = -1;

        for (int i = 0; i < aprilTagIds.length; i++)
        {
            if (id == aprilTagIds[i])
            {
                matchedIndex = i;
                break;
            }
        }

        return matchedIndex;
    }   //matchAprilTagId

    //
    // Frame conversions.
    //

    /**
     * This method converts the AprilTag pose relative to the camera (ftcPose position, rawPose rotation) to a TRC
     * pose relative to the camera (X out of the camera, Y left, Z up).
     *
     * @param detection specifies the AprilTag detection.
     * @return the AprilTag pose relative to the camera, in inches and degrees.
     */
    private static TrcPose3D fromAprilTagPose(AprilTagDetection detection)
    {
        MatrixF raw = detection.rawPose.R;
        // Raw axes (right, down, out of the camera) to TRC axes (out of the camera, left, up): R_trc = C*R_raw*C^T,
        // C maps raw (x, y, z) to (z, -x, -y).
        double[][] matrix =
            {
                { raw.get(2, 2), -raw.get(2, 0), -raw.get(2, 1)},
                {-raw.get(0, 2),  raw.get(0, 0),  raw.get(0, 1)},
                {-raw.get(1, 2),  raw.get(1, 0),  raw.get(1, 1)}
            };
        double[] angles = new Rotation(matrix, 1.0e-6).getAngles(RotationOrder.ZYX, RotationConvention.VECTOR_OPERATOR);

        return new TrcPose3D(
            detection.ftcPose.y, -detection.ftcPose.x, detection.ftcPose.z,
            Math.toDegrees(angles[2]), Math.toDegrees(angles[1]), Math.toDegrees(angles[0]));
    }   //fromAprilTagPose

    /**
     * This method converts the camera field pose from the AprilTag processor (AprilTagDetection.robotPose, which is
     * the camera pose when the processor has no camera pose of its own) to a TRC field pose.
     *
     * @param pose specifies the camera field pose from the SDK.
     * @return the camera field pose, in inches and degrees.
     */
    private static TrcPose3D fromAprilTagFieldPose(Pose3D pose)
    {
        Position pos = pose.getPosition().toUnit(DistanceUnit.INCH);
        YawPitchRollAngles orientation = pose.getOrientation();
        return fromRightForwardUp(
            pos.x, pos.y, pos.z, orientation.getPitch(AngleUnit.DEGREES), orientation.getRoll(AngleUnit.DEGREES),
            90.0 - orientation.getYaw(AngleUnit.DEGREES));
    }   //fromAprilTagFieldPose

    /**
     * This method converts a pose given in right/forward/up axes (pitch about the right axis, roll about the
     * forward axis, yaw clockwise positive, applied as yaw, then roll, then pitch about the moving axes) to a TRC
     * pose. Positions in inches, angles in degrees.
     *
     * @param x specifies the right position.
     * @param y specifies the forward position.
     * @param z specifies the up position.
     * @param pitch specifies the pitch angle (about the right axis, positive up).
     * @param roll specifies the roll angle (about the forward axis).
     * @param yaw specifies the yaw angle (clockwise positive).
     * @return TRC pose.
     */
    private static TrcPose3D fromRightForwardUp(double x, double y, double z, double pitch, double roll, double yaw)
    {
        Rotation rfuRotation = new Rotation(
            RotationOrder.ZYX, RotationConvention.VECTOR_OPERATOR,
            Math.toRadians(-yaw), Math.toRadians(roll), Math.toRadians(pitch));
        Rotation trcRotation = RIGHT_FORWARD_UP_TO_TRC.applyTo(rfuRotation.applyTo(RIGHT_FORWARD_UP_TO_TRC.revert()));
        double[] angles = trcRotation.getAngles(RotationOrder.ZYX, RotationConvention.VECTOR_OPERATOR);

        return new TrcPose3D(
            y, -x, z, Math.toDegrees(angles[2]), Math.toDegrees(angles[1]), Math.toDegrees(angles[0]));
    }   //fromRightForwardUp

}   //class FtcVisionAprilTag
