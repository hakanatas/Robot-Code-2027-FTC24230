package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * KIRMIZI ittifak teleop'u: BioBuzzV2Teleop ile birebir aynı, sadece hedef AprilTag grupları farklı.
 * İki hedef grup var; robot R1'e basınca daha çok tag'ini gördüğü grubun ORTASINA hizalanır.
 * Ayarların (servolar, atış, nişan) hepsi BioBuzzV2Teleop.java ve subsystems/Superstructure.java'da.
 */
@TeleOp(name = "BioBuzz RED Teleop", group = "BioBuzz")
public class BioBuzzRedTeleop extends BioBuzzV2Teleop {
    @Override
    protected String tagGroups() {
        return "30,31,32,33; 34,35,36,37";
    }
}
