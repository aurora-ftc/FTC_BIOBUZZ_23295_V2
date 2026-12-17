package org.firstinspires.ftc.teamcode.opmodes.tele;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "SoloDrive", group = "Test")
public class SoloDrive extends TeleBase {
    public SoloDrive() {
        super(Alliance.RED);
    }

    @Override
    public void controls() {
        bind(Axis.FORWARD, () -> -gamepad1.left_stick_y);
        bind(Axis.LATERAL, () -> -gamepad1.left_stick_x);
        bind(Axis.TURN, () -> -gamepad1.right_stick_x);

        bind(Button.RESET_HEADING, gamepad1::touchpadWasPressed);
    }
}
