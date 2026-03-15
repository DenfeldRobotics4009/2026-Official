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
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class Vision extends SubsystemBase {
        // creates a singleton for the AprilTagOdometry subsystem
    private static Vision instance;

    public static  Vision getInstance() {
        if (instance == null) {
            instance = new Vision();
        }
        return instance;
    }

    public PhotonCamera leftCam;
        private final PhotonPoseEstimator leftCamPhotonEstimator;

    public PhotonCamera rightCam;
        private final PhotonPoseEstimator rightCamPhotonEstimator;

    // public PhotonCamera frontCam;
    //     private final PhotonPoseEstimator frontCamPhotonEstimator;

    // public PhotonCamera backCam;
    //     private final PhotonPoseEstimator backCamPhotonEstimator;

    private Matrix<N3, N1> curStdDevsLeft = kSingleTagStdDevs;
    private Matrix<N3, N1> curStdDevsRight = kSingleTagStdDevs;
    // private Matrix<N3, N1> curStdDevsFront = kSingleTagStdDevs;
    // private Matrix<N3, N1> curStdDevsBack = kSingleTagStdDevs;
    
    public Vision() {

        leftCam = new PhotonCamera("leftCam");
        rightCam = new PhotonCamera("rightCam");
        // frontCam = new PhotonCamera("frontCam");
        // backCam = new PhotonCamera("backCam");
        leftCamPhotonEstimator = new PhotonPoseEstimator(kTagLayout, kRobotToLeftCam);
        rightCamPhotonEstimator = new PhotonPoseEstimator(kTagLayout, kRobotToRightCam);
        // frontCamPhotonEstimator = new PhotonPoseEstimator(kTagLayout, kRobotToFrontCam);
        // backCamPhotonEstimator = new PhotonPoseEstimator(kTagLayout, kRobotToBackCam);
    }

    String table = "Vision/";

    public void periodic() {
        Optional<EstimatedRobotPose> visionEst = Optional.empty();  
        List<PhotonPipelineResult> leftCamResults = leftCam.getAllUnreadResults();
        List<PhotonPipelineResult> rightCamResults = rightCam.getAllUnreadResults();
        // List<PhotonPipelineResult> frontCamResults = frontCam.getAllUnreadResults();
        // List<PhotonPipelineResult> backCamResults = backCam.getAllUnreadResults();
        // SmartDashboard.putNumber(table + "list1length", cam1Results.size());
        // SmartDashboard.putNumber(table + "list2length", cam2Results.size());
        if (leftCamResults.size() > 0) {
            // SmartDashboard.putNumber(table + "area", results.get(0).getBestTarget().area);
        }

// SmartDashboard.putBoolean(table + "is connected", camera1.isConnected());

        // add vision measurement for leftCamResults
        for (var result : leftCamResults) {
            visionEst =  leftCamPhotonEstimator.estimateCoprocMultiTagPose(result);
            SmartDashboard.putBoolean(table + "hasVisionEst1", !visionEst.isEmpty());
            
            if (visionEst.isEmpty()) {
                visionEst = leftCamPhotonEstimator.estimateLowestAmbiguityPose(result);
            } 
            updateEstimationStdDevsLeftCam(visionEst, result.getTargets());

            visionEst.ifPresent(
                    est -> {
                        // Change our trust in the measurement based on the tags we can see
                        Pose2d poseWithGyroRotation = new Pose2d(est.estimatedPose.getTranslation().toTranslation2d(), Rotation2d.fromDegrees(DriveTrain.getInstance().getHeading()));
                        DriveTrain.getInstance().addVisionMeasurement(poseWithGyroRotation, est.timestampSeconds, getEstimationStdDevsLeft());
                    });
        }

        // add vision measurement for rightCamResults
        for (var result : rightCamResults) {
            visionEst =  rightCamPhotonEstimator.estimateCoprocMultiTagPose(result);
            SmartDashboard.putBoolean(table + "hasVisionEst2", !visionEst.isEmpty());
            
            if (visionEst.isEmpty()) {
                visionEst = rightCamPhotonEstimator.estimateLowestAmbiguityPose(result);
            }
            updateEstimationStdDevsRightCam(visionEst, result.getTargets());

            visionEst.ifPresent(
                    est -> {
                        // Change our trust in the measurement based on the tags we can see
                        Pose2d poseWithGyroRotation = new Pose2d(est.estimatedPose.getTranslation().toTranslation2d(), Rotation2d.fromDegrees(DriveTrain.getInstance().getHeading()));
                        DriveTrain.getInstance().addVisionMeasurement(poseWithGyroRotation, est.timestampSeconds, getEstimationStdDevsLeft());
                    });
        }

        // // add vision measurement for frontCamResults
        // for (var result : frontCamResults) {
        //     visionEst =  frontCamPhotonEstimator.estimateCoprocMultiTagPose(result);
        //     SmartDashboard.putBoolean(table + "hasVisionEst3", !visionEst.isEmpty());
            
        //     if (visionEst.isEmpty()) {
        //         visionEst = frontCamPhotonEstimator.estimateLowestAmbiguityPose(result);
        //     }
        //     updateEstimationStdDevsFrontCam(visionEst, result.getTargets());

        //     visionEst.ifPresent(
        //             est -> {
        //                 // Change our trust in the measurement based on the tags we can see
        //                 DriveTrain.getInstance().addVisionMeasurement(est.estimatedPose.toPose2d(), est.timestampSeconds, getEstimationStdDevsFront());
        //             });
        // }

        // // add vision measurement for backCamResults
        // for (var result : backCamResults) {
        //     visionEst =  backCamPhotonEstimator.estimateCoprocMultiTagPose(result);
        //     SmartDashboard.putBoolean(table + "hasVisionEst3", !visionEst.isEmpty());
            
        //     if (visionEst.isEmpty()) {
        //         visionEst = backCamPhotonEstimator.estimateLowestAmbiguityPose(result);
        //     }
        //     updateEstimationStdDevsBackCam(visionEst, result.getTargets());

        //     visionEst.ifPresent(
        //             est -> {
        //                 // Change our trust in the measurement based on the tags we can see
        //                 DriveTrain.getInstance().addVisionMeasurement(est.estimatedPose.toPose2d(), est.timestampSeconds, getEstimationStdDevsBack());
        //             });
        // }

        SmartDashboard.putBoolean("Cam1 Has Tag", !leftCamResults.isEmpty());
        SmartDashboard.putBoolean("Cam2 Has Tag", !rightCamResults.isEmpty());
        return;
    }

    /**
     * Calculates new standard deviations This algorithm is a heuristic that creates dynamic standard
     * deviations based on number of tags, estimation strategy, and distance from the tags.
     *
     * @param estimatedPose The estimated pose to guess standard deviations for.
     * @param targets All targets in this camera frame
     */
    private void updateEstimationStdDevsLeftCam(
            Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets) {
        if (estimatedPose.isEmpty()) {
            // No pose input. Default to single-tag std devs
            curStdDevsLeft = kSingleTagStdDevs;

        } else {
            // Pose present. Start running Heuristic
            var estStdDevs = kSingleTagStdDevs;
            int numTags = 0;
            double avgDist = 0;

            // Precalculation - see how many tags we found, and calculate an average-distance metric
            for (var tgt : targets) {
                var tagPose = leftCamPhotonEstimator.getFieldTags().getTagPose(tgt.getFiducialId());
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
                curStdDevsLeft = kSingleTagStdDevs;
            } else {
                // One or more tags visible, run the full heuristic.
                avgDist /= numTags;
                // Decrease std devs if multiple targets are visible
                if (numTags > 1) estStdDevs = kMultiTagStdDevs;
                // Increase std devs based on (average) distance
                if (numTags == 1 && avgDist > 4)
                    estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
                else estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
                curStdDevsLeft = estStdDevs;
            }
        }
    }
    private void updateEstimationStdDevsRightCam(
            Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets) {
        if (estimatedPose.isEmpty()) {
            // No pose input. Default to single-tag std devs
            curStdDevsRight = kSingleTagStdDevs;

        } else {
            // Pose present. Start running Heuristic
            var estStdDevs = kSingleTagStdDevs;
            int numTags = 0;
            double avgDist = 0;

            // Precalculation - see how many tags we found, and calculate an average-distance metric
            for (var tgt : targets) {
                var tagPose = rightCamPhotonEstimator.getFieldTags().getTagPose(tgt.getFiducialId());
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
                curStdDevsRight = kSingleTagStdDevs;
            } else {
                // One or more tags visible, run the full heuristic.
                avgDist /= numTags;
                // Decrease std devs if multiple targets are visible
                if (numTags > 1) estStdDevs = kMultiTagStdDevs;
                // Increase std devs based on (average) distance
                if (numTags == 1 && avgDist > 4)
                    estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
                else estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
                curStdDevsRight = estStdDevs;
            }
        }
    }
    // private void updateEstimationStdDevsFrontCam(
    //         Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets) {
    //     if (estimatedPose.isEmpty()) {
    //         // No pose input. Default to single-tag std devs
    //         curStdDevsFront = kSingleTagStdDevs;

    //     } else {
    //         // Pose present. Start running Heuristic
    //         var estStdDevs = kSingleTagStdDevs;
    //         int numTags = 0;
    //         double avgDist = 0;

    //         // Precalculation - see how many tags we found, and calculate an average-distance metric
    //         for (var tgt : targets) {
    //             var tagPose = frontCamPhotonEstimator.getFieldTags().getTagPose(tgt.getFiducialId());
    //             if (tagPose.isEmpty()) continue;
    //             numTags++;
    //             avgDist +=
    //                     tagPose
    //                             .get()
    //                             .toPose2d()
    //                             .getTranslation()
    //                             .getDistance(estimatedPose.get().estimatedPose.toPose2d().getTranslation());
    //         }

    //         if (numTags == 0) {
    //             // No tags visible. Default to single-tag std devs
    //             curStdDevsFront = kSingleTagStdDevs;
    //         } else {
    //             // One or more tags visible, run the full heuristic.
    //             avgDist /= numTags;
    //             // Decrease std devs if multiple targets are visible
    //             if (numTags > 1) estStdDevs = kMultiTagStdDevs;
    //             // Increase std devs based on (average) distance
    //             if (numTags == 1 && avgDist > 4)
    //                 estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
    //             else estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
    //             curStdDevsFront = estStdDevs;
    //         }
    //     }
    // }
    // private void updateEstimationStdDevsBackCam(
    //         Optional<EstimatedRobotPose> estimatedPose, List<PhotonTrackedTarget> targets) {
    //     if (estimatedPose.isEmpty()) {
    //         // No pose input. Default to single-tag std devs
    //         curStdDevsBack = kSingleTagStdDevs;

    //     } else {
    //         // Pose present. Start running Heuristic
    //         var estStdDevs = kSingleTagStdDevs;
    //         int numTags = 0;
    //         double avgDist = 0;

    //         // Precalculation - see how many tags we found, and calculate an average-distance metric
    //         for (var tgt : targets) {
    //             var tagPose = backCamPhotonEstimator.getFieldTags().getTagPose(tgt.getFiducialId());
    //             if (tagPose.isEmpty()) continue;
    //             numTags++;
    //             avgDist +=
    //                     tagPose
    //                             .get()
    //                             .toPose2d()
    //                             .getTranslation()
    //                             .getDistance(estimatedPose.get().estimatedPose.toPose2d().getTranslation());
    //         }

    //         if (numTags == 0) {
    //             // No tags visible. Default to single-tag std devs
    //             curStdDevsBack = kSingleTagStdDevs;
    //         } else {
    //             // One or more tags visible, run the full heuristic.
    //             avgDist /= numTags;
    //             // Decrease std devs if multiple targets are visible
    //             if (numTags > 1) estStdDevs = kMultiTagStdDevs;
    //             // Increase std devs based on (average) distance
    //             if (numTags == 1 && avgDist > 4)
    //                 estStdDevs = VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
    //             else estStdDevs = estStdDevs.times(1 + (avgDist * avgDist / 30));
    //             curStdDevsBack = estStdDevs;
    //         }
    //     }
    // }
    public Matrix<N3, N1> getEstimationStdDevsLeft() {
        return curStdDevsLeft;
    }
    public Matrix<N3, N1> getEstimationStdDevsRight() {
        return curStdDevsRight;
    }
    // public Matrix<N3, N1> getEstimationStdDevsFront() {
    //     return curStdDevsFront;
    // }
    // public Matrix<N3, N1> getEstimationStdDevsBack() {
    //     return curStdDevsBack;
    // }
}