package org.firstinspires.ftc.teamcode.pedro.swerveBridge;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.utils.Pair;
import com.pedropathing.utils.Utils;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.SwerveConstants.DriveConstants;
import org.firstinspires.ftc.teamcode.swerve.SwerveModule;
import org.firstinspires.ftc.teamcode.swerve.SwerveSubsystem;

import java.util.HashMap;
import java.util.Map;

/**
 * Pedro Pathing 3.x {@link Drivetrain} bridge backed by {@link SwerveSubsystem}.
 *
 * <p>Coordinate conventions match 1:1 between Pedro {@link DrivePowers} and
 * {@link SwerveSubsystem}: +forward = +X, +strafe = +Y (left), +turn = +omega (CCW).</p>
 */
public class Swerve implements Drivetrain {
    private static final double[][] MODULE_LOCATIONS = {
            { DriveConstants.kWheelBaseMeters / 2.0,  DriveConstants.kTrackWidthMeters / 2.0}, // FL
            { DriveConstants.kWheelBaseMeters / 2.0, -DriveConstants.kTrackWidthMeters / 2.0}, // FR
            {-DriveConstants.kWheelBaseMeters / 2.0,  DriveConstants.kTrackWidthMeters / 2.0}, // BL
            {-DriveConstants.kWheelBaseMeters / 2.0, -DriveConstants.kTrackWidthMeters / 2.0}  // BR
    };

    private final SwerveSubsystem subsystem;
    private double lastForward;
    private double lastStrafe;
    private double lastTurn;

    public Swerve(HardwareMap hardwareMap) {
        // Pedro Pathing uses PinpointLocalizer for heading, so the Control Hub IMU is disabled here.
        this.subsystem = new SwerveSubsystem(hardwareMap, false);
        this.subsystem.setDriveZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public SwerveSubsystem getSubsystem() {
        return subsystem;
    }

    @Override
    public void drive(DrivePowers drivePowers, boolean manual) {
        subsystem.setDriveZeroPowerBehavior(
                manual ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT
        );
        subsystem.periodic();

        if (drivePowers == null) {
            lastForward = 0.0;
            lastStrafe = 0.0;
            lastTurn = 0.0;
            subsystem.stopModules();
            return;
        }

        double forward = Double.isFinite(drivePowers.forward()) ? drivePowers.forward() : 0.0;
        double strafe = Double.isFinite(drivePowers.strafe()) ? drivePowers.strafe() : 0.0;
        double turn = Double.isFinite(drivePowers.turn()) ? drivePowers.turn() : 0.0;

        lastForward = forward;
        lastStrafe = strafe;
        lastTurn = turn;

        double vx = forward * DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
        double vy = strafe * DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
        double omega = turn * DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond;

        subsystem.driveRobotRelative(vx, vy, omega);
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        double lambda = 1.0;
        double vMax = DriveConstants.kPhysicalMaxSpeedMetersPerSecond;
        double omegaMax = DriveConstants.kPhysicalMaxAngularSpeedRadiansPerSecond;
        double omegaOverV = omegaMax / vMax;

        for (double[] loc : MODULE_LOCATIONS) {
            double x = loc[0];
            double y = loc[1];

            double aVx = current.forward() - current.turn() * omegaOverV * y;
            double aVy = current.strafe() + current.turn() * omegaOverV * x;

            double bVx = delta.forward() - delta.turn() * omegaOverV * y;
            double bVy = delta.strafe() + delta.turn() * omegaOverV * x;

            double quadraticTerm = bVx * bVx + bVy * bVy;
            double linearTerm = 2.0 * (aVx * bVx + aVy * bVy);
            double constantTerm = aVx * aVx + aVy * aVy - 1.0;

            Pair<Double, Double> wheelSolution = Utils.solveQuadratic(quadraticTerm, linearTerm, constantTerm);
            double t1 = wheelSolution.first();
            double t2 = wheelSolution.second();

            if (t1 >= 0.0 && t1 < lambda) lambda = t1;
            if (t2 >= 0.0 && t2 < lambda) lambda = t2;
        }

        return Utils.clamp(lambda, 0.0, 1.0);
    }

    @Override
    public void stop() {
        stop(true);
    }

    @Override
    public void stop(boolean brake) {
        subsystem.setDriveZeroPowerBehavior(
                brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT
        );
        lastForward = 0.0;
        lastStrafe = 0.0;
        lastTurn = 0.0;
        subsystem.stopModules();
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = new HashMap<>();
        map.put("forward", lastForward);
        map.put("strafe", lastStrafe);
        map.put("turn", lastTurn);
        map.put("ready", subsystem.isReadyForCommand());
        map.put("hasFault", subsystem.hasModuleFault());

        map.put("leftFront", moduleDebug(subsystem.getFrontLeft()));
        map.put("rightFront", moduleDebug(subsystem.getFrontRight()));
        map.put("leftBack", moduleDebug(subsystem.getBackLeft()));
        map.put("rightBack", moduleDebug(subsystem.getBackRight()));
        return map;
    }

    private static Map<String, Object> moduleDebug(SwerveModule module) {
        Map<String, Object> m = new HashMap<>();
        double rawRad = module.getRawWheelAngleRad();
        double curRad = module.getCurrentAngleRad();
        m.put("rawAngleRad", rawRad);
        m.put("rawAngleDeg", Math.toDegrees(rawRad));
        m.put("angleAfterOffsetDeg", Math.toDegrees(curRad));
        m.put("targetAngleDeg", Math.toDegrees(module.getTargetAngleRad()));
        m.put("turningErrorDeg", Math.toDegrees(module.getTurningErrorRad()));
        m.put("turningOutput", module.getTurningOutput());
        m.put("driveOutput", module.getDriveOutput());
        m.put("voltage", module.getLastVoltage());
        m.put("state", module.getModuleState().name());
        m.put("invalidSamples", module.getInvalidSampleCount());
        return m;
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        if (Math.abs(xRadius - yRadius) < 0.001) return xRadius;

        double cos = Math.cos(theta);
        double sin = Math.sin(theta);

        return 1.0 / Math.sqrt(
                (cos * cos) / (xRadius * xRadius) +
                        (sin * sin) / (yRadius * yRadius)
        );
    }
}
