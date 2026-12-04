package org.firstinspires.ftc.teamcode.cameraTurretTesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp
public class AprilTagAutoAlignmentMecanumDriveTrain extends OpMode {
    private final AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    private final MecanumDrive drive = new MecanumDrive();

    double kP = 0.002;
    double error = 0;
    double lastError= 0;
    double goalX = 0; // offset here
    double angleTolerance = 0.4;
    double kD = 0.0001;
    double curTime= 0;
    double lastTime = 0;
    double forward, strafe, rotate;
    double[] stepSizes = {1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 2;



    @Override
    public void init() {
        HardwareMap harwareMap = null;
        aprilTagWebcam.init(harwareMap, telemetry);
        drive.init(hardwareMap, false);

        telemetry.addLine("Initialized");
    }

    public void start() {
        resetRuntime();
        curTime = getRuntime();
    }

    @Override
    public void loop() {
        forward = gamepad1.left_stick_y;
        strafe = gamepad1.left_stick_x;
        rotate = gamepad1.right_stick_x;

        aprilTagWebcam.update();
        AprilTagDetection id2D = aprilTagWebcam.getTagBySpecificId(20);
        
        if (gamepad1.left_trigger > 0.3) {
            if (id2D != null) {
                error = goalX - id2D.ftcPose.bearing;

                if (Math.abs(error) < angleTolerance) {
                    rotate = 0;
                } else {
                    double pTerm = error * kP;

                    curTime = getRuntime();
                    double dT = curTime - lastTime;
                    double dTerm = ((error - lastError) / dT) * kD;

                    rotate = Range.clip(pTerm + dTerm, -0.4, 0.4);

                    lastError = error;
                    lastTime = curTime;
                }
            } else {
                lastTime = getRuntime();
                lastError = 0;
            }
        } else{
            lastError = 0;
            lastTime = getRuntime();
        }

        drive.drive(forward, strafe, rotate);

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            kP -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()) {
            kP += stepSizes[stepIndex];
        }

        if (gamepad1.dpadUpWasPressed()) {
            kP += stepSizes[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            kP -= stepSizes[stepIndex];
        }

        if (id2D != null) {
            if (gamepad1.left_trigger > 0.3) {
                telemetry.addLine("AUTO ALIGN");
            }
            aprilTagWebcam.displayDetectionTelemetry(id2D);
            telemetry.addData("error", error);
        } else {
            telemetry.addLine("MANUAL Rotate Mode");
        }
        telemetry.addLine("__________________________________");
        telemetry.addData("Tuning P", "%.4f (D-pad L/R", kP);
        telemetry.addData("Tuning D", "%.4f (D-pad U/D", kD);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);

    }
}
