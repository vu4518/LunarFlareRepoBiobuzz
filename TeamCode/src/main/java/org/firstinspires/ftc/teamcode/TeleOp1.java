package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.Map;
import java.util.TreeMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "TeleOp1", group = "Linear Opmode")
public class TeleOp1 extends LinearOpMode {

    GoBildaPinpointDriver pinpoint;

    private DcMotorEx leftFrontDrive;
    private DcMotorEx leftBackDrive;
    private DcMotorEx rightFrontDrive;
    private DcMotorEx rightBackDrive;

    private DcMotorEx intake;
    private DcMotorEx transfer;
    private DcMotorEx flywheel;
    private DcMotor turret;
    private Servo ramp;
    private Servo arm;

    private static final double NORMAL_SPEED = 1.0;
    private static final double TURBO_SPEED = 1.0;
    private static final double SLOW_SPEED = 1.0;

    private static final double RAMP_MAX_ANGLE = 45.0;
    private static final double SERVO_MAX_ANGLE = 180.0;
    private static final double RAMP_SPEED = 45.0;

    private static final double ELC_COUNTS_PER_REVOLUTION = 4000.0;
    private static final double ELC_REVOLUTIONS_PER_TURRET_REVOLUTION = 2.75;
    // The external gear mesh reverses direction. Verify the count sign in INIT.
    private static final double ELC_DIRECTION = 1.0;
    private static final double TURRET_MAX_POWER = 0.7;
    private static final double TURRET_MIN_ANGLE = -100.0;
    private static final double TURRET_MAX_ANGLE = 270.0;

    // ARM SETTINGS
    private static final double ARM_REFERENCE_POSITION = 0.5;
    private static final double ARM_SERVO_RANGE = 360.0;
    private static final double ARM_START_ANGLE = 75.0;
    private static final double ARM_MAX_CCW_ANGLE = ARM_START_ANGLE;
    private static final double ARM_SPEED = 90.0;
    private static final double ARM_OPEN_ANGLE = 0.0;
    private static final double ARM_OPEN_SETTLE_SECONDS = 0.05;

    private static final double ARM_ACTIVATION_PERCENT = 0.30;

    private double driveSpeed = NORMAL_SPEED;

    // Driver 1 intake controls
    private int intakeMode = 0;
    private boolean driver1IntakeOverride = false;

    private boolean sequenceOn = false;

    private boolean previousDpadUp2 = false;
    private boolean previousDpadDown2 = false;

    private boolean previousRightTrigger1 = false;
    private boolean previousLeftTrigger1 = false;

    private boolean previousRightBumper1 = false;
    private boolean previousLeftBumper1 = false;

    private boolean previousRightTrigger2 = false;

    private double rampAngle = 0.0;
    private double armAngle = -ARM_START_ANGLE;

    private ElapsedTime rampTimer = new ElapsedTime();
    static TreeMap<Double, Double> SHOT_TABLE = new TreeMap<>();
    static double shotMultiplier = 0.82;

    @Override
    public void runOpMode() {
        double startX = 8;
        double startY = 10;
        double startHeading = 0;
        double[] hiveX = {60, 60};
        double[] hiveY = {54, 90};
        SHOT_TABLE.put(18.0, 1840.0);
        SHOT_TABLE.put(24.0, 1860.0);
        SHOT_TABLE.put(30.0, 1900.0);
        SHOT_TABLE.put(36.0, 1910.0);
        SHOT_TABLE.put(39.0, 1930.0);
        SHOT_TABLE.put(45.0, 1960.0);
        SHOT_TABLE.put(54.0, 2000.0);
        SHOT_TABLE.put(60.0, 2090.0);

        leftFrontDrive = hardwareMap.get(DcMotorEx.class, "left_front_drive");
        leftBackDrive = hardwareMap.get(DcMotorEx.class, "left_back_drive");
        rightFrontDrive = hardwareMap.get(DcMotorEx.class, "right_front_drive");
        rightBackDrive = hardwareMap.get(DcMotorEx.class, "right_back_drive");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");

        // Plug the ELC's quadrature output into the encoder port paired with this motor.
        turret = hardwareMap.get(DcMotor.class, "turret");

        ramp = hardwareMap.get(Servo.class, "ramp");
        arm = hardwareMap.get(Servo.class, "arm");

        // Drive motor directions
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Mechanism motor directions
        transfer.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        turret.setDirection(DcMotor.Direction.REVERSE);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        // Temporary zero offsets.
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        pinpoint.resetPosAndIMU();

        telemetry.addLine("Pinpoint initialized!");
        telemetry.update();

        // Brake motors when no power is applied.
        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize flywheel variables.
        double flywheelcpr = 28.0;
        double flywheelinputrpm = 2000;
        double flywheeltargetrpm = 0;
        boolean flywheelon = false;
        double flywheelvelocitytps = flywheeltargetrpm * flywheelcpr / 60;
        double flywheelactualrpm = (flywheel.getVelocity() * 60) / flywheelcpr;
        double flywheelrpmchange = 0;
        double calculatedRpm = 0;

        // Initialize ramp.
        rampAngle = 0.0;
        ramp.setPosition(0.0);

        // Initialize arm.
        armAngle = -ARM_START_ANGLE;

        double initialArmPosition = Math.min(1.0,
                ARM_REFERENCE_POSITION + (armAngle / ARM_SERVO_RANGE));

        arm.setPosition(initialArmPosition);

        flywheelon = false;
        flywheel.setVelocity(0.0);

        telemetry.addLine("Lunar Flare TeleOp Ready");
        telemetry.addData("Drive Speed", "Normal");
        telemetry.addData("Arm Angle", armAngle);
        telemetry.addData("Arm Position", initialArmPosition);
        telemetry.addData("Sequence", "OFF");
        telemetry.addData("Flywheel", "OFF");
        telemetry.addData("Flywheel Target RPM ", flywheeltargetrpm);
        telemetry.addData("Turret", "Point forward before START");
        telemetry.update();

        final int initElcTicks = readElcTicks();
        while (opModeInInit()) {
            int elcTicks = readElcTicks() - initElcTicks;
            telemetry.addData("ELC ticks since INIT", elcTicks);
            telemetry.addData("Turret movement since INIT", "%.2f deg", turretDegrees(elcTicks));
            telemetry.addLine("Point turret forward before START");
            telemetry.update();
            sleep(50);
        }

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        rampTimer.reset();
        // Quadrature is relative. Treat the physical starting position as 0 degrees.
        final int initialElcTicks = readElcTicks();
        double xcoords = 0;
        double ycoords = 0;
        double heading = 0;
        double targetHiveX = 72;
        double targetHiveY = 72;
        boolean previousLeftTrigger2 = false;
        ElapsedTime sequenceTimer = new ElapsedTime();
        final double SEQUENCE_DURATION = 2.25;
        ElapsedTime armOpenTimer = new ElapsedTime();

        // Button states for deployable ramp.
        boolean previousA1 = false;
        boolean previousA2 = false;
        boolean rampDeployed = false;

        while (opModeIsActive()) {

            // Odometry
            if (gamepad1.b && !previousA2) {
                pinpoint.resetPosAndIMU();
            }

            previousA2 = gamepad1.a;

            pinpoint.update();
            xcoords = pinpoint.getPosX(DistanceUnit.INCH) + startX;
            ycoords = pinpoint.getPosY(DistanceUnit.INCH) + startY;
            heading = -pinpoint.getHeading(AngleUnit.DEGREES) + startHeading;

            // =====================================
            // DRIVER 1 - DRIVE CONTROLS
            // =====================================

            double axial = -gamepad1.left_stick_y;
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x;
            double speed = 1.0;
            if (gamepad1.right_bumper) {
                speed = 1.0;
            }
            if (gamepad1.left_bumper) {
                speed = 0.50;
            }

            double leftFrontPower = axial + lateral + yaw;
            double rightFrontPower = axial - lateral - yaw;
            double leftBackPower = axial - lateral + yaw;
            double rightBackPower = axial + lateral - yaw;

            // Normalize so no wheel goes above 1.0.
            double max = Math.max(
                    Math.abs(leftFrontPower),
                    Math.abs(rightFrontPower)
            );
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));

            if (max > 1.0) {
                leftFrontPower /= max;
                rightFrontPower /= max;
                leftBackPower /= max;
                rightBackPower /= max;
            }

            leftFrontPower *= speed;
            rightFrontPower *= speed;
            leftBackPower *= speed;
            rightBackPower *= speed;

            leftFrontDrive.setPower(leftFrontPower);
            rightFrontDrive.setPower(rightFrontPower);
            leftBackDrive.setPower(leftBackPower);
            rightBackDrive.setPower(rightBackPower);

            // =====================================
            // INTAKE AND TRANSFER CONTROLS
            // =====================================

            boolean rightTrigger1 = gamepad1.right_bumper;
            boolean leftTrigger1 = gamepad1.left_bumper;

            if (rightTrigger1 && !previousRightTrigger1) {
                driver1IntakeOverride = true;

                if (intakeMode == 1) {
                    intakeMode = 0;
                } else {
                    intakeMode = 1;
                }
            }

            if (leftTrigger1 && !previousLeftTrigger1) {
                driver1IntakeOverride = true;

                if (intakeMode == -1) {
                    intakeMode = 0;
                } else {
                    intakeMode = -1;
                }
            }

            previousRightTrigger1 = rightTrigger1;
            previousLeftTrigger1 = leftTrigger1;

            // =====================================
            // FLYWHEEL SPEED CONTROLS
            // =====================================

            boolean dpadUp2 = gamepad1.dpad_up;
            boolean dpadDown2 = gamepad1.dpad_down;
            if (dpadUp2 & flywheelrpmchange < 5) {
                flywheelrpmchange += 2;
            }

            if (dpadDown2 & flywheelrpmchange > -5) {
                flywheelrpmchange -= 2;
            }
            if (flywheelrpmchange >= 5 & flywheelinputrpm < 6000) {
                flywheelinputrpm += 5;
                flywheelrpmchange = 0;
            }
            if (flywheelrpmchange <= -5 & flywheelinputrpm > 1500) {
                flywheelinputrpm -= 5;
                flywheelrpmchange = 0;
            }

            // =====================================
            // AUTOMATIC SEQUENCE
            // =====================================

            boolean rightTrigger2 = gamepad1.right_trigger > 0.5;

            if (rightTrigger2 && !previousRightTrigger2 && !sequenceOn) {
                sequenceOn = true;
                sequenceTimer.reset();

                // Reset manual intake override when sequence starts.
                driver1IntakeOverride = false;
                intakeMode = 0;
            }
            previousRightTrigger2 = rightTrigger2;

            boolean leftTrigger2 = gamepad1.left_trigger > 0.5;

            if (leftTrigger2 && !previousLeftTrigger2) {
                flywheelon = !flywheelon;
            }

            previousLeftTrigger2 = leftTrigger2;

            if (sequenceOn && sequenceTimer.seconds() >= SEQUENCE_DURATION) {
                sequenceOn = false;
            }

            // =====================================
            // SHARED TIMER
            // =====================================

            double elapsedTime = rampTimer.seconds();
            rampTimer.reset();

            // =====================================
            // DEPLOYABLE RAMP
            // =====================================

            boolean aButton1 = gamepad1.a;

            if (aButton1 && !previousA1) {
                rampDeployed = !rampDeployed;
            }

            previousA1 = aButton1;

            rampAngle = rampDeployed ? 54.5 : 0.0;

            double rampPosition = rampAngle / SERVO_MAX_ANGLE;
            ramp.setPosition(rampPosition);

            // =====================================
            // AUTOMATIC INTAKE
            // =====================================

            double activationAngle = -ARM_START_ANGLE * (1.0 - ARM_ACTIVATION_PERCENT);
            boolean automaticIntakeOn = sequenceOn;

            // Manual intake commands take effect immediately, including during the sequence.
            double intakePower = automaticIntakeOn ? 1.0 : 0.0;
            if (driver1IntakeOverride) {
                intakePower = intakeMode;
            }
            intake.setPower(intakePower);

            // =====================================
            // ARM SERVO
            // =====================================

            // Open during the automatic sequence or when clearing the intake in reverse.
            boolean armShouldOpen = sequenceOn || intakePower < 0.0;
            double previousArmAngle = armAngle;

            if (armShouldOpen) {
                armAngle = Math.min(ARM_OPEN_ANGLE, armAngle + ARM_SPEED * elapsedTime);
            } else {
                armAngle = Math.max(-ARM_MAX_CCW_ANGLE, armAngle - ARM_SPEED * elapsedTime);
            }

            double armPosition = Math.min(1.0, Math.max(0.0,
                    ARM_REFERENCE_POSITION + armAngle / ARM_SERVO_RANGE));
            arm.setPosition(armPosition);

            // This servo has no measured-position input. Let the final command settle.
            if (!armShouldOpen || previousArmAngle < ARM_OPEN_ANGLE) {
                armOpenTimer.reset();
            }

            boolean armReadyForTransfer = armShouldOpen && armAngle >= ARM_OPEN_ANGLE
                    && armOpenTimer.seconds() >= ARM_OPEN_SETTLE_SECONDS;

            // =====================================
            // FLYWHEEL POWER
            // =====================================

            if (flywheelon || sequenceOn) {
                calculatedRpm = interpolateAngle(calculateDistance(
                        xcoords, ycoords, targetHiveX, targetHiveY
                ));
                flywheeltargetrpm = calculatedRpm;

                // Boost when the arm is open and the sequence can feed.
                if (sequenceOn && armReadyForTransfer) {
                    flywheeltargetrpm = Math.pow((calculatedRpm/6000),0.2)*6000;
                }
            } else {
                flywheeltargetrpm = 0;
            }

            flywheelvelocitytps = flywheeltargetrpm * flywheelcpr / 60.0;
            flywheelactualrpm = (flywheel.getVelocity() * 60.0) / flywheelcpr;

            flywheel.setVelocity(flywheelvelocitytps);

            // =====================================
            // TRANSFER
            // =====================================

            double transferPower = 0.0;
            if (armReadyForTransfer) {
                transferPower = sequenceOn ? intakePower : intakePower * 0.5;
            }

            if (sequenceOn &&
                    Math.abs(transfer.getPower()) >= 0.1 &&
                    Math.abs(transfer.getCurrent(CurrentUnit.AMPS)) >= 3) {
                transferPower = 0.0;
            }

            transfer.setPower(transferPower);

            // =====================================
            // TURRET
            // =====================================

            int elcTicks = readElcTicks() - initialElcTicks;
            double turretAngle = turretDegrees(elcTicks);

            if (ycoords < 96) {
                targetHiveX = hiveX[0];
                targetHiveY = hiveY[0];
            } else {
                targetHiveX = hiveX[1];
                targetHiveY = hiveY[1];
            }
            double targetTurretAngle = calculateTurretAngle(
                    xcoords, ycoords, heading, targetHiveX, targetHiveY
            );

            // Use a direct angle difference to preserve the existing travel behavior.
            double turretError = targetTurretAngle - turretAngle;

            // Block outward motion at the travel limits and brake within 1.5 degrees.
            boolean movingPastLimit =
                    (turretAngle >= TURRET_MAX_ANGLE && turretError > 0.0)
                            || (turretAngle <= TURRET_MIN_ANGLE && turretError < 0.0);
            double turretPower = 0.0;
            if (!movingPastLimit && Math.abs(turretError) >= 2) {
                double powerMagnitude = Math.max(0.1, Math.min(TURRET_MAX_POWER,
                        Math.abs(turretError) / 60.0));
                turretPower = Math.copySign(powerMagnitude, turretError);
            }
            turret.setPower(turretPower);

            // =====================================
            // TELEMETRY
            // =====================================

            telemetry.addData("Drive Speed", driveSpeed);

            telemetry.addData("Driver 1 Intake Mode", intakeMode);
            telemetry.addData("Driver 1 Override", driver1IntakeOverride);
            telemetry.addData("Intake Power", intakePower);
            telemetry.addData("Left Back", leftBackPower);
            telemetry.addData("Right Back", rightBackPower);
            telemetry.addData("Right Front", rightFrontPower);
            telemetry.addData("Left Front", leftFrontPower);
            telemetry.addData("Sequence", sequenceOn ? "ON" : "OFF");
            telemetry.addData("Automatic Intake", automaticIntakeOn ? "ON" : "OFF");

            telemetry.addData("Flywheel", flywheelon ? "ON" : "OFF");
            telemetry.addData("Flywheel Target RPM", "%.1f", flywheeltargetrpm);
            telemetry.addData("Flywheel Input RPM", "%.1f", flywheelinputrpm);
            telemetry.addData("Flywheel Actual RPM", "%.1f", flywheelactualrpm);

            telemetry.addData("Ramp Angle", "%.1f", rampAngle);
            telemetry.addData("Ramp Position", "%.3f", rampPosition);

            telemetry.addData("Arm Angle", "%.1f", armAngle);
            telemetry.addData("Arm Position", "%.4f", armPosition);
            telemetry.addData("Activation Angle", "%.1f", activationAngle);
            telemetry.addData("Arm Ready for Transfer", armReadyForTransfer);
            telemetry.addData("Transfer Power", "%.2f", transferPower);

            telemetry.addData("Turret Power", "%.2f", turret.getPower());
            telemetry.addData("ELC ticks since START", elcTicks);
            telemetry.addData("Turret Angle", "%.2f deg", turretAngle);
            telemetry.addData("Target Turret Angle", "%.2f deg", targetTurretAngle);
            telemetry.addData("Turret Speed", "%.2f", Math.abs(turretPower));
            telemetry.addData("Calculated Distance",
                    calculateDistance(xcoords, ycoords, targetHiveX, targetHiveY));
            telemetry.addData("Calculated RPM", calculatedRpm);
            telemetry.addData("Interpolate Function Test", interpolateAngle(56));

            telemetry.addData("Transfer Friction", transfer.getCurrent(CurrentUnit.AMPS));

            telemetry.addData("X (inches)", xcoords);
            telemetry.addData("Y (inches)", ycoords);
            telemetry.addData("Heading (degrees)", heading);

            telemetry.update();
        }

        // Stop motors when OpMode ends.
        leftFrontDrive.setPower(0.0);
        leftBackDrive.setPower(0.0);
        rightFrontDrive.setPower(0.0);
        rightBackDrive.setPower(0.0);

        intake.setPower(0.0);
        transfer.setPower(0.0);
        flywheel.setPower(0.0);
        turret.setPower(0.0);
    }

    private int readElcTicks() {
        // Read the raw hub count so the motor's REVERSE setting does not flip it again.
        return turret.getController().getMotorCurrentPosition(turret.getPortNumber());
    }

    private static double turretDegrees(int elcTicks) {
        return ELC_DIRECTION * elcTicks * (360) / (2.75 * 4000);
    }

    // Calculate the turret's desired angle.
    public static double calculateTurretAngle(
            double robotX,
            double robotY,
            double robotHeading,
            double targetX,
            double targetY
    ) {
        double dx = targetX - robotX;
        double dy = targetY - robotY;

        // Calculate field-relative bearing.
        double bearing = Math.toDegrees(Math.atan2(dx, dy));

        // Convert to robot-relative angle.
        double turretAngle = bearing - robotHeading;

        while (turretAngle > 180) {
            turretAngle -= 360;
        }

        while (turretAngle <= -180) {
            turretAngle += 360;
        }

        return turretAngle;
    }

    private static double interpolateAngle(double distance) {
        Map.Entry<Double, Double> lower = SHOT_TABLE.floorEntry(distance);
        Map.Entry<Double, Double> upper = SHOT_TABLE.ceilingEntry(distance);

        if (lower == null) {
            return SHOT_TABLE.firstEntry().getValue();
        }
        if (upper == null) {
            return SHOT_TABLE.lastEntry().getValue();
        }
        if (lower.getKey().equals(upper.getKey())) {
            return lower.getValue();
        }

        double d1 = lower.getKey();
        double a1 = lower.getValue();
        double d2 = upper.getKey();
        double a2 = upper.getValue();

        return shotMultiplier * (a1 + (distance - d1) * (a2 - a1) / (d2 - d1));
    }

    public static double calculateDistance(
            double robotX,
            double robotY,
            double targetX,
            double targetY
    ) {
        double dx = targetX - robotX;
        double dy = targetY - robotY;

        double distance = Math.sqrt(dx * dx + dy * dy);
        return distance;
    }
}