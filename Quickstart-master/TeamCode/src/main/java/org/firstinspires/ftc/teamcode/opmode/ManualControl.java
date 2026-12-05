package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.utils.Debug;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystem.AimTarget;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystem.Intake;

@TeleOp(name = "TeleOp")
public class ManualControl extends OpObject {
    double headingOffset;
    double lockedHeading;
    boolean headingLockEnabled = false;
    boolean headingLocked = false;
    @Override
    public void Init() {

    }

    @Override
    public void Start() {
        Drivetrain.getInstance().getFollower().setPose(OpModeStorage.autonomousEndPose);
        Drivetrain.getInstance().getFollower().update();
        double currentHeading = (OpModeStorage.autonomousEndPose == null) ? OpModeStorage.autonomousEndPose.heading() :
                                                                            Drivetrain.getInstance().getFollower().pose().heading();
        switch(OpModeStorage.team){
            case Blue:
                headingOffset = currentHeading - Math.toRadians(180);
                break;
            case Red:
                headingOffset = currentHeading - Math.toRadians(0);
                break;
        }

        lockedHeading = Drivetrain.getInstance().getFollower().pose().heading();
        headingLocked = true;
    }

    @Override
    public void Loop() {
        // ==========================
        // drive
        // ==========================
        Follower follower = Drivetrain.getInstance().getFollower();
        double currentHeading = follower.pose().heading();

        if (gamepad1.aWasPressed()) {
            headingOffset = currentHeading;
            lockedHeading = currentHeading;
        }
        if(gamepad1.triangleWasPressed()){
            headingLockEnabled = false;
        }

        double fwd = Math.abs(gamepad1.left_stick_y) > 0.05 ? -gamepad1.left_stick_y : 0.0;
        double str = Math.abs(gamepad1.left_stick_x) > 0.05 ? -gamepad1.left_stick_x : 0.0;
        double turn = Math.abs(gamepad1.right_stick_x) > 0.08 ? -gamepad1.right_stick_x : 0.0;

        DrivePowers powers = ManualDrive.fieldCentric(
                fwd, str, turn, currentHeading - headingOffset
        );
        if(headingLockEnabled) {
            if (Math.abs(turn) > 0.0) {
                // 正在手動旋轉 -> 解除鎖定，持續追蹤當前角度
                headingLocked = false;
                lockedHeading = currentHeading;
            } else if (Math.abs(fwd) > 0.0 || Math.abs(str) > 0.0) {
                // 只在平移時：等角速度降下來再鎖住新角度，避免剛轉完又彈回去
                if (!headingLocked && Math.abs(follower.velocity().omega) < 0.15) {
                    lockedHeading = currentHeading;
                    headingLocked = true;
                }
                if (headingLocked) {
                    powers = ManualDrive.headingLock(follower, Config.teleopHeadingPID, powers, lockedHeading);
                }
            }
        }
        ManualDrive.driveOrHold(follower, powers);


        // ==========================
        // intake
        // ==========================
        if(gamepad1.left_trigger > 0.5){
            Intake.setMode(Intake.Mode.INTAKE);
        } else if(gamepad1.right_trigger > 0.5){
            Intake.setMode(Intake.Mode.SHOOT);
        } else if(gamepad1.left_bumper){
            Intake.setMode(Intake.Mode.OUT);
        } else{
            Intake.setMode(Intake.Mode.IDLE);
        }

        Pose currentPose = Drivetrain.getInstance().getFollower().pose();
        Pose targetPose = AimTarget.getInstance().getTargetPose();
        Debug.Log("pose:(", Math.round(currentPose.x()), ",",  Math.round(currentPose.y()),")");
        if(targetPose != null) {
            Debug.Log("targetPose:(", Math.round(targetPose.x()), ",", Math.round(targetPose.y()), ")");
        }
//        Debug.Log("targetDistance", AimTarget.distance());
    }

    @Override
    public void Stop() {

    }
}
