package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * LIMELIGHT'SIZ teleop: nişanı sürücü alır.
 * BioBuzzV2Teleop ile aynı (sürüş, çiçek servoları A/Y, intake, L1 ile geri çevirme, D-pad ile hız ayarı),
 * tek farkı Limelight hiç kullanılmaz:
 *   - R1 robotu döndürmez; sürücü sağ stickle kutuya çevirir.
 *   - R1 basılıyken launcher hızlanır, hıza ulaşınca windmill topu gönderir.
 *   - Launcher hızı sabit (1220) + D-pad sol/sağ ile kaydırma.
 * Limelight takılı olmasa ya da konfigürasyonda olmasa da çalışır.
 */
@TeleOp(name = "BioBuzz Manual Teleop", group = "BioBuzz")
public class BioBuzzManualTeleop extends BioBuzzV2Teleop {
    @Override
    protected boolean useLimelight() {
        return false;
    }
}
