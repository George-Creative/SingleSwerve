package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;

public class Intake extends OpBehavior {
    private Intake(){}
    private static Intake m_instance;
    static {
        m_instance = new Intake();
        OpObject.RegisterGlobalBehavior(m_instance);
    }
    public static Intake getInstance(){
        return m_instance;
    }
    public enum Mode{
        IDLE, INTAKE, SHOOT, OUT;
    }
    private static Mode mode = Mode.IDLE;
    public static void setMode(Mode mode){
        Intake.mode = (mode != null) ? mode : Mode.IDLE;
    }
    public static Mode getMode() {
        return mode;
    }
    private DcMotorEx intake, intakeCtrl;
    @Override
    public void Init() {
        intake = m_object.hardwareMap.get(DcMotorEx.class, Config.intake1.name);
        intake.setDirection(Config.intake1.direction);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setPower(0);

        intakeCtrl = m_object.hardwareMap.get(DcMotorEx.class, Config.intake2.name);
        intakeCtrl.setDirection(Config.intake2.direction);
        intakeCtrl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeCtrl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeCtrl.setPower(0);

        mode = Mode.IDLE;
    }

    @Override
    public void Start() {
        mode = Mode.INTAKE;
    }

    @Override
    public void Loop() {
        if (intake == null || intakeCtrl == null) {
            return;
        }
        Mode currentMode = (mode != null) ? mode : Mode.IDLE;
        double intakeP = 0;
        double intakeCtrlP = 0;
        switch (currentMode){
            case IDLE:
                intakeP = 0.4;
                intakeCtrlP = 0;
                break;
            case INTAKE:
                intakeP = 1;
                intakeCtrlP = -0.5;
                break;
            case SHOOT:
                intakeP = 1;
                intakeCtrlP = 1;
                break;
            case OUT:
                intakeP = -1;
                intakeCtrlP = 0.5;
                break;
        }
        if(!Config.isIntakeEnable){
            intakeP = 0;
            intakeCtrlP = 0;
        }

        intake.setPower(intakeP);
        intakeCtrl.setPower(intakeCtrlP);
    }

    @Override
    public void Stop() {
        if (intake != null) {
            intake.setPower(0);
            intake = null;
        }
        if (intakeCtrl != null) {
            intakeCtrl.setPower(0);
            intakeCtrl = null;
        }
        mode = Mode.IDLE;
    }
}
