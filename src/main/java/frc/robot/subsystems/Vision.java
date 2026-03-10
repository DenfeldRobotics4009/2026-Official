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

    public PhotonCamera camera1;
        private final PhotonPoseEstimator photonEstimator1;

    public PhotonCamera camera2;
        private final PhotonPoseEstimator photonEstimator2;
    private Matrix<N3, N1> curStdDevs1 = kSingleTagStdDevs;
    private Matrix<N3, N1> curStdDevs2 = kSingleTagStdDevs;
    
    public Vision() {

        camera1 = new PhotonCamera("camera1");
        camera2 = new PhotonCamera("camera2");
        photonEstimator1 = new PhotonPoseEstimator(kTagLayout, kRobotToCam1);
        photonEstimator2 = new PhotonPoseEstimator(kTagLayout, kRobotToCam2);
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
            visionEst =  photonEstimator1.estimateCoprocMultiTagPose(result);
            SmartDashboard.putBoolean(table + "hasVisionEst1", !visionEst.isEmpty());
            
            if (visionEst.isEmpty()) {
                visionEst = photonEstimator1.estimateLowestAmbiguityPose(result);
            } 
            updateEstimationStdDevsCam1(visionEst, result.getTargets());

            visionEst.ifPresent(
                    est -> {
                        // Change our trust in the measurement based on the tags we can see

                        DriveTrain.getInstance().addVisionMeasurement(est.estimatedPose.toPose2d(), est.timestampSeconds, getEstimationStdDevs1());
                    });
        }

        // add vision measurement for cam2Results
        for (var result : cam2Results) {
            visionEst =  photonEstimator2.estimateCoprocMultiTagPose(result);
            SmartDashboard.putBoolean(table + "hasVisionEst2", !visionEst.isEmpty());
            
            if (visionEst.isEmpty()) {
                visionEst = photonEstimator2.estimateLowestAmbiguityPose(result);
            }
            updateEstimationStdDevsCam2(visionEst, result.getTargets());

            visionEst.ifPresent(
                    est -> {
                        // Change our trust in the measurement based on the tags we can see
                        DriveTrain.getInstance().addVisionMeasurement(est.estimatedPose.toPose2d(), est.timestampSeconds, getEstimationStdDevs2());
                    });
        }

        SmartDashboard.putBoolean("Cam1 Has Tag", !cam1Results.isEmpty());
        SmartDashboard.putBoolean("Cam2 Has Tag", !cam2Results.isEmpty());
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
    public Matrix<N3, N1> getEstimationStdDevs1() {
        return curStdDevs1;
    }
    public Matrix<N3, N1> getEstimationStdDevs2() {
        return curStdDevs2;
    }
}