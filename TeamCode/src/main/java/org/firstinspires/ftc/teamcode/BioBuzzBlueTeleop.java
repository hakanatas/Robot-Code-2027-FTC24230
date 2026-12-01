package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * MAVİ ittifak teleop'u: BioBuzzV2Teleop ile birebir aynı, sadece hedef AprilTag grupları farklı.
 * İki hedef grup var; robot R1'e basınca daha çok tag'ini gördüğü grubun ORTASINA hizalanır.
 * Ayarların (servolar, atış, nişan) hepsi BioBuzzV2Teleop.java ve subsystems/Superstructure.java'da.
 */
@TeleOp(name = "BioBuzz BLUE Teleop", group = "BioBuzz")
public class BioBuzzBlueTeleop extends BioBuzzV2Teleop {
    @Override
    protected String tagGroups() {
        return "42,43,44,45; 38,39,40,41";
    }
}
