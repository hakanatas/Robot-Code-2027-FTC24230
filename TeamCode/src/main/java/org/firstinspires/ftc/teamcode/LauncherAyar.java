package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/*
 * LAUNCHER AYAR: launcher PIDF değerlerini denemek için.
 * Değerleri Panels'ten canlı değiştir: 192.168.43.1:8001 > Configurables > LauncherAyar (yeniden yükleme yok).
 *
 *   A  -> launcher'ı durdurup 0'dan HEDEF_HIZ'a çalıştır, hızlanma süresini ölç
 *   X  -> basılı tuttukça windmill topu besler (atıştan sonra toparlanma süresini görmek için)
 *   B  -> launcher'ı durdur
 *
 * Ekranda:
 *   Hızlanma süresi : 0'dan "hedef - PAY"a kaç saniyede çıktı (küçük = iyi)
 *   Taşma           : hedefin en fazla kaç üstüne çıktı (büyükse P fazla)
 *   Atış düşüşü     : son atışta hız en fazla kaç düştü
 *   Toparlanma      : atıştan sonra tekrar "hedef - PAY"a kaç saniyede çıktı (küçük = iyi)
 *
 * İyi değerleri bulunca BioBuzzV2Teleop.java ve auto/BioBuzzOtonom.java'daki
 * new PIDFCoefficients(40, 0, 0, 12.5) satırlarına yaz.
 */
@Configurable
@TeleOp(name = "Launcher Ayar", group = "Test")
public class LauncherAyar extends OpMode {
    public static double P = 40;
    public static double I = 0;
    public static double D = 0;
    public static double F = 12.5;
    public static double HEDEF_HIZ = 1290; // ticks/s
    public static double PAY = 25;         // hedefe bu kadar yaklaşınca "hızda" sayılır

    private DcMotorEx launcher;
    private CRServo windmillServo;
    private double sonP, sonI, sonD, sonF;

    private boolean calisiyor = false;
    private long baslamaNs = 0;
    private double hizlanmaSn = -1;
    private double tasma = 0;

    private boolean dustu = false;
    private long dusmeNs = 0;
    private double dusus = 0;
    private double toparlanmaSn = -1;

    @Override
    public void init() {
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setPower(0);
        pidfUygula();
        telemetry.addData("Durum", "START, sonra A ile launcher'ı çalıştır");
    }

    private void pidfUygula() {
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, D, F));
        sonP = P; sonI = I; sonD = D; sonF = F;
    }

    @Override
    public void loop() {
        // Panels'te değer değiştiyse motora gönder
        if (P != sonP || I != sonI || D != sonD || F != sonF) {
            pidfUygula();
        }

        double hiz = launcher.getVelocity();
        long simdi = System.nanoTime();

        if (gamepad1.aWasPressed()) {
            calisiyor = true;
            baslamaNs = simdi;
            hizlanmaSn = -1;
            tasma = 0;
            dustu = false;
            dusus = 0;
            toparlanmaSn = -1;
        }
        if (gamepad1.bWasPressed()) {
            calisiyor = false;
        }
        launcher.setVelocity(calisiyor ? HEDEF_HIZ : 0);

        boolean hizda = hiz > HEDEF_HIZ - PAY;
        if (calisiyor) {
            // Hızlanma süresi (ilk kez hıza ulaştığı an)
            if (hizlanmaSn < 0 && hizda) {
                hizlanmaSn = (simdi - baslamaNs) / 1e9;
            }
            if (hizlanmaSn >= 0) {
                tasma = Math.max(tasma, hiz - HEDEF_HIZ);
            }
            // Atış düşüşü ve toparlanma (hıza ulaştıktan sonra hız düşerse)
            if (hizlanmaSn >= 0 && !dustu && !hizda) {
                dustu = true;
                dusmeNs = simdi;
                dusus = 0;
                toparlanmaSn = -1;
            }
            if (dustu) {
                dusus = Math.max(dusus, HEDEF_HIZ - hiz);
                if (hizda) {
                    toparlanmaSn = (simdi - dusmeNs) / 1e9;
                    dustu = false;
                }
            }
        }

        windmillServo.setPower(calisiyor && gamepad1.x ? 1.0 : 0.0);

        telemetry.addData("PIDF", "P %.1f  I %.1f  D %.1f  F %.2f   (Panels'ten değiştir)", P, I, D, F);
        telemetry.addData("Hız", "%.0f / %.0f   %s", hiz, HEDEF_HIZ,
                !calisiyor ? "(duruyor)" : hizda ? "(hızda)" : "(hızlanıyor)");
        telemetry.addData("Hızlanma süresi", hizlanmaSn < 0 ? "-" : String.format("%.2f sn", hizlanmaSn));
        telemetry.addData("Taşma", "%.0f", tasma);
        telemetry.addData("Atış düşüşü", "%.0f", dusus);
        telemetry.addData("Toparlanma", toparlanmaSn < 0 ? (dustu ? "toparlanıyor..." : "-")
                : String.format("%.2f sn", toparlanmaSn));
        telemetry.addData("Tuşlar", "A: 0'dan başlat   X: besle (basılı)   B: durdur");
    }

    @Override
    public void stop() {
        launcher.setVelocity(0);
        windmillServo.setPower(0);
    }
}
