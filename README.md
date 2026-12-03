package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@TeleOp(name = "BioBuzz StarterBot Teleop", group = "StarterBot")
public class BioBuzzStarterBotTeleop extends OpMode {

    private static final String CAMERA_NAME = "Webcam 1";

    private static final int LAUNCHER_TARGET_VELOCITY = 1200;
    private static final int LAUNCHER_MIN_VELOCITY = 1150;
    private static final double STABLE_SPEED_TIME = 0.25;
    private static final double INTAKE_ASSIST_TIME = 0.45;
    private static final double INTAKE_ASSIST_POWER = 0.4;

    private DcMotor leftDrive;
    private DcMotor rightDrive;
    private DcMotor intake;
    private DcMotorEx launcher;

    private CRServo leftIntakeServo;
    private CRServo rightIntakeServo;
    private CRServo windmillServo;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private String cameraError;

    private final ElapsedTime feedTimer = new ElapsedTime();
    private double atSpeedSince = -1.0;
    private boolean isFeeding = false;

    private double leftPower;
    private double rightPower;
    private double intakePower;

    @Override
    public void init() {
        leftDrive = hardwareMap.get(DcMotor.class, "left_drive");
        rightDrive = hardwareMap.get(DcMotor.class, "right_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");

        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        windmillServo = hardwareMap.get(CRServo.class, "windmill");

        leftDrive.setDirection(DcMotor.Direction.FORWARD);
        rightDrive.setDirection(DcMotor.Direction.REVERSE);

        leftDrive.setZeroPowerBehavior(BRAKE);
        rightDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        launcher.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(55, 0, 0, 14.2)
        );

        leftIntakeServo.setDirection(DcMotorSimple.Direction.FORWARD);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);

        initCamera();
    }

    private void initCamera() {
        try {
            WebcamName webcam = hardwareMap.get(WebcamName.class, CAMERA_NAME);

            aprilTag = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                    .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                    .setDrawTagOutline(true)
                    .build();

            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(640, 480))
                    .enableLiveView(true)
                    .addProcessor(aprilTag)
                    .build();
        } catch (RuntimeException e) {
            cameraError = e.toString();
        }
    }

    @Override
    public void init_loop() {
        showAprilTags();
    }

    @Override
    public void start() {
        atSpeedSince = -1.0;
        isFeeding = false;
    }

    @Override
    public void loop() {
        arcadeDrive(-gamepad1.left_stick_y, gamepad1.right_stick_x);

        // RT içeri, LT dışarı. Güç tetiğe basma miktarına bağlı.
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;
        launch();

        intakePower = Range.clip(intakePower, -1.0, 1.0);
        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        telemetry.addData("Sürüş", "Sol %.2f | Sağ %.2f", leftPower, rightPower);
        telemetry.addData("Intake", "%.2f", intakePower);
        telemetry.addData("Fırlatıcı hızı", "%.0f", launcher.getVelocity());

        if (isFeeding) {
            telemetry.addData("Besleme", "ÇALIŞIYOR");
        } else if (gamepad1.right_bumper) {
            telemetry.addData("Besleme", "FIRLATICI HIZLANIYOR");
        } else {
            telemetry.addData("Besleme", "BEKLEMEDE");
        }

        showAprilTags();
    }

    private void showAprilTags() {
        if (visionPortal == null) {
            telemetry.addData("Kamera hatası", cameraError);
            return;
        }

        VisionPortal.CameraState state = visionPortal.getCameraState();
        telemetry.addData("Kamera", state);

        if (state != VisionPortal.CameraState.STREAMING) {
            return;
        }

        List<AprilTagDetection> detections = aprilTag.getDetections();
        telemetry.addData("Algılama sayısı", detections.size());

        if (detections.isEmpty()) {
            telemetry.addLine("Kamera açık. Görüş alanında AprilTag algılanmadı.");
            return;
        }

        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster =
                        (AprilTagClusterDetection) detection;

                telemetry.addData("Kovan", cluster.metadata.name);
                telemetry.addData("Görünürlük", cluster.percentClusterFound + "%");

                if (cluster.ftcPose != null) {
                    telemetry.addData("Hücre açıklığı",
                            "Mesafe %.0f cm | Yatay açı %.1f°",
                            cluster.ftcPose.range,
                            cluster.ftcPose.bearing);
                }
            } else if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single =
                        (AprilTagSingleDetection) detection;
                telemetry.addData("Tek etiket ID", single.id);
            }
        }
    }

    private void arcadeDrive(double forward, double rotate) {
        leftPower = forward + rotate;
        rightPower = forward - rotate;

        leftDrive.setPower(leftPower);
        rightDrive.setPower(rightPower);
    }

    private void launch() {
        if (!gamepad1.right_bumper) {
            windmillServo.setPower(0);
            launcher.setVelocity(0);
            atSpeedSince = -1.0;
            isFeeding = false;
            return;
        }

        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

        // İlk beslemeden önce hızın 0,25 saniye boyunca eşikte
        // veya eşiğin üzerinde kalmasını bekle.
        if (!isFeeding) {
            double now = getRuntime();

            if (launcher.getVelocity() < LAUNCHER_MIN_VELOCITY) {
                atSpeedSince = -1.0;
            } else if (atSpeedSince < 0.0) {
                atSpeedSince = now;
            } else if (now - atSpeedSince >= STABLE_SPEED_TIME) {
                isFeeding = true;
                feedTimer.reset();
            }
        }

        if (isFeeding) {
            windmillServo.setPower(-1.0);

            if (feedTimer.seconds() < INTAKE_ASSIST_TIME) {
                intakePower += INTAKE_ASSIST_POWER;
            }
        } else {
            windmillServo.setPower(0);
        }
    }

    @Override
    public void stop() {
        windmillServo.setPower(0);
        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        intake.setPower(0);
        launcher.setVelocity(0);
        leftDrive.setPower(0);
        rightDrive.setPower(0);

        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
