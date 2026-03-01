/*
 * MIT License
 *
 * Copyright (c) PhotonVision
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

package frc.robot.subsystems;

import static frc.robot.Constants.Vision.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;

import org.littletonrobotics.junction.AutoLogOutput;

import java.util.List;
import java.util.Optional;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class Vision extends SubsystemBase {
        // creates a singleton for the AprilTagOdometry subsystem
    private static Vision instance;

    public static  Vision getInstance(EstimateConsumer estConsumer) {
        if (instance == null) {
            instance = new Vision(estConsumer);
        }
        return instance;
    }

    private PhotonCamera camera1;
        private final PhotonPoseEstimator photonEstimator1;

    private PhotonCamera camera2;
        private final PhotonPoseEstimator photonEstimator2;

    private final EstimateConsumer estConsumer;
    private Matrix<N3, N1> curStdDevs1;
    private Matrix<N3, N1> curStdDevs2;

        // Simulation
        private PhotonCameraSim cameraSim;
        private VisionSystemSim visionSim;
    
        /**
         * @param estConsumer Lamba that will accept a pose estimate and pass it to your desired {@link
         *     edu.wpi.first.math.estimator.SwerveDrivePoseEstimator}
         */
        public Vision(EstimateConsumer estConsumer) {
            
            this.estConsumer = estConsumer;
            camera1 = new PhotonCamera("camera1");
            camera2 = new PhotonCamera("camera2");
        photonEstimator1 = new PhotonPoseEstimator(kTagLayout, kRobotToCam1);
        photonEstimator2 = new PhotonPoseEstimator(kTagLayout, kRobotToCam2);

        // // ----- Simulation
        // if (Robot.isSimulation()) {
        //     // Create the vision system simulation which handles cameras and targets on the field.
        //     visionSim = new VisionSystemSim("main");
        //     // Add all the AprilTags inside the tag layout as visible targets to this simulated field.
        //     visionSim.addAprilTags(kTagLayout);
        //     // Create simulated camera properties. These can be set to mimic your actual camera.
        //     var cameraProp = new SimCameraProperties();
        //     cameraProp.setCalibration(960, 720, Rotation2d.fromDegrees(90));
        //     cameraProp.setCalibError(0.35, 0.10);
        //     cameraProp.setFPS(15);
        //     cameraProp.setAvgLatencyMs(50);
        //     cameraProp.setLatencyStdDevMs(15);
        //     // Create a PhotonCameraSim which will update the linked PhotonCamera's values with visible
        //     // targets.
        //     cameraSim = new PhotonCameraSim(camera1, cameraProp);
        //     // Add the simulated camera to view the targets on this simulated field.
        //     visionSim.addCamera(cameraSim, kRobotToCam);

        //     cameraSim.enableDrawWireframe(true);
        // }
    }
@AutoLogOutput
    public Optional<EstimatedRobotPose> estimateCoprocMultiTagPoseCam1(
            PhotonPipelineResult cameraResult) {
        if (cameraResult.getMultiTagResult().isEmpty() ||
         (cameraResult.getTimestampSeconds() < 0) ||
          !cameraResult.hasTargets()){

            return Optional.empty();
          }

        var best_tf = cameraResult.getMultiTagResult().get().estimatedPose.best;
        var best =
                Pose3d.kZero
                        .plus(best_tf) // field-to-camera
                        .relativeTo(photonEstimator1.getFieldTags().getOrigin())
                        .plus(photonEstimator1.getRobotToCameraTransform().inverse()); // field-to-robot
        return Optional.of(
                new EstimatedRobotPose(
                        best,
                        cameraResult.getTimestampSeconds(),
                        cameraResult.getTargets(),
                        PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR));
    }
@AutoLogOutput
    public Optional<EstimatedRobotPose> estimateCoprocMultiTagPoseCam2(
            PhotonPipelineResult cameraResult) {
        if (cameraResult.getMultiTagResult().isEmpty() ||
         (cameraResult.getTimestampSeconds() < 0) ||
          !cameraResult.hasTargets()){

            return Optional.empty();
          }

        var best_tf = cameraResult.getMultiTagResult().get().estimatedPose.best;
        var best =
                Pose3d.kZero
                        .plus(best_tf) // field-to-camera
                        .relativeTo(photonEstimator2.getFieldTags().getOrigin())
                        .plus(photonEstimator2.getRobotToCameraTransform().inverse()); // field-to-robot
        return Optional.of(
                new EstimatedRobotPose(
                        best,
                        cameraResult.getTimestampSeconds(),
                        cameraResult.getTargets(),
                        PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR));
    }

    String table = "Vision/";

    public void periodic() {
        Optional<EstimatedRobotPose> visionEst = Optional.empty();  
        List<PhotonPipelineResult> cam1Results = camera1.getAllUnreadResults();
        List<PhotonPipelineResult> cam2Results = camera2.getAllUnreadResults();
        SmartDashboard.putNumber(table + "list1length", cam1Results.size());
        SmartDashboard.putNumber(table + "list2length", cam2Results.size());
        if (cam1Results.size() > 0) {
            // SmartDashboard.putNumber(table + "area", results.get(0).getBestTarget().area);
        }

// SmartDashboard.putBoolean(table + "is connected", camera1.isConnected());

        // add vision measurement for cam1Results
        for (var result : cam1Results) {
            visionEst =  estimateCoprocMultiTagPoseCam1(result);
            SmartDashboard.putBoolean(table + "hasVisionEst", visionEst.isEmpty());
            
            if (visionEst.isEmpty()) {
                visionEst = photonEstimator1.estimateLowestAmbiguityPose(result);
            } else {
                // SmartDashboard.putNumber(table + "X", visionEst.get().estimatedPose.getX());
                // SmartDashboard.putNumber(table + "Y", visionEst.get().estimatedPose.getY());
            }
            updateEstimationStdDevsCam1(visionEst, result.getTargets());

            if (Robot.isSimulation()) {
                visionEst.ifPresentOrElse(
                        est ->
                                getSimDebugField()
                                        .getObject("VisionEstimation")
                                        .setPose(est.estimatedPose.toPose2d()),
                        () -> {
                            getSimDebugField().getObject("VisionEstimation").setPoses();
                        });
                       
            }

            visionEst.ifPresent(
                    est -> {
                        // Change our trust in the measurement based on the tags we can see
                        var estStdDevs = getEstimationStdDevs1();
                        Pose2d poseWithGyroRotation = new Pose2d(est.estimatedPose.getTranslation().toTranslation2d(), Rotation2d.fromDegrees(DriveTrain.getInstance().getHeading()));
                        if (poseWithGyroRotation.getTranslation().getDistance(DriveTrain.getInstance().getPose().getTranslation()) > 1) {
                            System.out.println(poseWithGyroRotation.getTranslation().getDistance(DriveTrain.getInstance().getPose().getTranslation()));
                        } else {
                            DriveTrain.getInstance().addVisionMeasurement(poseWithGyroRotation, est.timestampSeconds);
                        }
                    });
        }

        // add vision measurement for cam2Results
        for (var result : cam2Results) {
            visionEst =  estimateCoprocMultiTagPoseCam2(result);
            SmartDashboard.putBoolean(table + "hasVisionEst2", visionEst.isEmpty());
            
            if (visionEst.isEmpty()) {
                visionEst = photonEstimator2.estimateLowestAmbiguityPose(result);
            } else {
                SmartDashboard.putNumber(table + "X", visionEst.get().estimatedPose.getX());
                SmartDashboard.putNumber(table + "Y", visionEst.get().estimatedPose.getY());
            }
            updateEstimationStdDevsCam2(visionEst, result.getTargets());

            if (Robot.isSimulation()) {
                visionEst.ifPresentOrElse(
                        est ->
                                getSimDebugField()
                                        .getObject("VisionEstimation")
                                        .setPose(est.estimatedPose.toPose2d()),
                        () -> {
                            getSimDebugField().getObject("VisionEstimation").setPoses();
                        });
                       
            }

            visionEst.ifPresent(
                    est -> {
                        // Change our trust in the measurement based on the tags we can see
                        var estStdDevs = getEstimationStdDevs1();
                        Pose2d poseWithGyroRotation = new Pose2d(est.estimatedPose.getTranslation().toTranslation2d(), Rotation2d.fromDegrees(DriveTrain.getInstance().getHeading()));
                        if (poseWithGyroRotation.getTranslation().getDistance(DriveTrain.getInstance().getPose().getTranslation()) > 1) {
                            System.out.println(poseWithGyroRotation.getTranslation().getDistance(DriveTrain.getInstance().getPose().getTranslation()));
                        } else {
                            DriveTrain.getInstance().addVisionMeasurement(poseWithGyroRotation, est.timestampSeconds);
                        }
                    });
        }

        return;
    }

    /**
     * Calculates new standard deviations This algorithm is a heuristic that creates dynamic standard
     * deviations based on number of tags, estimation strategy, and distance from the tags.
     *
     * @param estimatedPose The estimated pose to guess standard deviations for.
     * @param targets All targets in this camera frame
     */
    private void updateEstimationStdDevsCam1(
            Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets) {
        if (estimatedPose.isEmpty()) {
            // No pose input. Default to single-tag std devs
            curStdDevs1 = kSingleTagStdDevs;

        } else {
            // Pose present. Start running Heuristic
            var estStdDevs = kSingleTagStdDevs;
            int numTags = 0;
            double avgDist = 0;

            // Precalculation - see how many tags we found, and calculate an average-distance metric
            for (var tgt : targets) {
                var tagPose = photonEstimator1.getFieldTags().getTagPose(tgt.getFiducialId());
                if (tagPose.isEmpty()) continue;
                numTags++;
                avgDist +=
                        tagPose
                                .get()
                                .toPose2d()
                                .getTranslation()
                                .getDistance(estimatedPose.get().estimatedPose.toPose2d().getTranslation());
            }

            if (numTags == 0) {
                // No tags visible. Default to single-tag std devs
                curStdDevs1 = kSingleTagStdDevs;
            } else {
                // One or more tags visible, run the full heuristic.
                avgDist /= numTags;
                // Decrease std devs if multiple targets are visible
                if (numTags > 1) estStdDevs = kMultiTagStdDevs;
                // Increase std devs based on (average) distance
                if (numTags == 1 && avgDist > 4)
                    estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
                else estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
                curStdDevs1 = estStdDevs;
            }
        }
    }
    private void updateEstimationStdDevsCam2(
            Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets) {
        if (estimatedPose.isEmpty()) {
            // No pose input. Default to single-tag std devs
            curStdDevs2 = kSingleTagStdDevs;

        } else {
            // Pose present. Start running Heuristic
            var estStdDevs = kSingleTagStdDevs;
            int numTags = 0;
            double avgDist = 0;

            // Precalculation - see how many tags we found, and calculate an average-distance metric
            for (var tgt : targets) {
                var tagPose = photonEstimator2.getFieldTags().getTagPose(tgt.getFiducialId());
                if (tagPose.isEmpty()) continue;
                numTags++;
                avgDist +=
                        tagPose
                                .get()
                                .toPose2d()
                                .getTranslation()
                                .getDistance(estimatedPose.get().estimatedPose.toPose2d().getTranslation());
            }

            if (numTags == 0) {
                // No tags visible. Default to single-tag std devs
                curStdDevs2 = kSingleTagStdDevs;
            } else {
                // One or more tags visible, run the full heuristic.
                avgDist /= numTags;
                // Decrease std devs if multiple targets are visible
                if (numTags > 1) estStdDevs = kMultiTagStdDevs;
                // Increase std devs based on (average) distance
                if (numTags == 1 && avgDist > 4)
                    estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
                else estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
                curStdDevs2 = estStdDevs;
            }
        }
    }
    @AutoLogOutput
    /**
     * Returns the latest standard deviations of the estimated pose from {@link
     * #getEstimatedGlobalPose()}, for use with {@link
     * edu.wpi.first.math.estimator.SwerveDrivePoseEstimator SwerveDrivePoseEstimator}. This should
     * only be used when there are targets visible.
     */
    public Matrix<N3, N1> getEstimationStdDevs1() {
        return curStdDevs1;
    }
    public Matrix<N3, N1> getEstimationStdDevs2() {
        return curStdDevs2;
    }

    // ----- Simulation

    public void simulationPeriodic(Pose2d robotSimPose) {
        visionSim.update(robotSimPose);
    }

    /** Reset pose history of the robot in the vision system simulation. */
    public void resetSimPose(Pose2d pose) {
        if (Robot.isSimulation()) visionSim.resetRobotPose(pose);
    }

    /** A Field2d for visualizing our robot and objects on the field. */
    public Field2d getSimDebugField() {
        if (!Robot.isSimulation()) return null;
        return visionSim.getDebugField();
    }
      
    @FunctionalInterface
    public static interface EstimateConsumer {
        public void accept(Pose2d pose, double timestamp, Matrix<N3, N1> estimationStdDevs);
    }
}