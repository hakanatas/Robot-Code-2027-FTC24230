package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/*
 * SERVO AYAR: aynı bara bağlı iki flower servosunun yönünü ve aşağı/yukarı konumlarını bulmak için.
 *
 * DİKKAT: İki servo aynı barı çeviriyor. Yönleri yanlışsa birbirine karşı çalışır, bar hiç kıpırdamaz,
 * servolar vızıldar ve ısınır (yanabilir). Vızıltı/ısınma olursa hemen durdur.
 *
 * Tuşlar (basılı TUTTUKÇA hareket eder):
 *   D-pad yukarı / aşağı   -> servoları hareket ettir
 *   L1 basılı              -> hızlı (saniyede 0.5), normalde yavaş (saniyede 0.1)
 *   B                      -> hangi servo çalışsın: İKİSİ / SADECE SOL / SADECE SAĞ (diğeri boşa alınır)
 *   X                      -> sağ servonun yönünü çevir (REVERSE <-> FORWARD)
 *   Y / A                  -> sağ servonun ince ayarı (iki taraf aynı hizada değilse)
 *
 * 1) YÖN: B ile SADECE SOL seç, D-pad yukarıyı basılı tut, barın hangi yöne döndüğüne bak.
 *    B ile SADECE SAĞ seç, D-pad yukarıyı basılı tut. Bar AYNI yöne dönmeli; ters dönüyorsa X'e bas, tekrar dene.
 * 2) KONUM: B ile İKİSİ seç. Barı istediğin AŞAĞI konuma getir, "Konum"u not et; YUKARI konuma getir, not et.
 * 3) BioBuzzV2Teleop.java'ya yaz: SERVO_DOWN, SERVO_UP, RIGHT_SERVO_TRIM ve RIGHT_SERVO_REVERSED (ekrandaki değer).
 */
@TeleOp(name = "Servo Ayar", group = "Test")
public class ServoAyar extends OpMode {
    public static double ORTA_KONUM = 0.5;

    private enum Mod { IKISI, SADECE_SOL, SADECE_SAG }

    private ServoImplEx solServo;
    private ServoImplEx sagServo;
    private double konum = ORTA_KONUM;
    private double sagInceAyar = 0.0;
    private boolean sagTers = BioBuzzV2Teleop.RIGHT_SERVO_REVERSED;
    private Mod mod = Mod.IKISI;
    private long sonZaman = 0;

    @Override
    public void init() {
        // BioBuzzV2Teleop ile aynı isimler (robot konfigürasyonunda "Servo" olarak tanımlı olmalı)
        solServo = hardwareMap.get(ServoImplEx.class, "left_intake_servo");
        sagServo = hardwareMap.get(ServoImplEx.class, "right_intake_servo");
        telemetry.addData("Durum", "START'a basınca iki servo da %.2f konumuna gider", ORTA_KONUM);
    }

    @Override
    public void start() {
        konum = ORTA_KONUM;
        sagInceAyar = 0.0;
        sonZaman = System.nanoTime();
    }

    @Override
    public void loop() {
        // Basılı tuttukça hareket: hız (konum/saniye) x geçen süre
        long simdi = System.nanoTime();
        double dt = (simdi - sonZaman) / 1e9;
        sonZaman = simdi;
        double hiz = gamepad1.left_bumper ? 0.5 : 0.1;
        double adim = hiz * dt;

        if (gamepad1.dpad_up) konum += adim;
        if (gamepad1.dpad_down) konum -= adim;
        if (gamepad1.y) sagInceAyar += adim;
        if (gamepad1.a) sagInceAyar -= adim;
        if (gamepad1.xWasPressed()) sagTers = !sagTers;
        if (gamepad1.bWasPressed()) mod = Mod.values()[(mod.ordinal() + 1) % Mod.values().length];

        konum = Math.max(0.0, Math.min(1.0, konum));
        sagServo.setDirection(sagTers ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        // Seçili olmayan servo boşa alınır (sinyal kesilir), bar diğerine karşı zorlanmaz
        if (mod == Mod.SADECE_SAG) {
            solServo.setPwmDisable();
        } else {
            solServo.setPwmEnable();
            solServo.setPosition(konum);
        }
        if (mod == Mod.SADECE_SOL) {
            sagServo.setPwmDisable();
        } else {
            sagServo.setPwmEnable();
            sagServo.setPosition(Math.max(0.0, Math.min(1.0, konum + sagInceAyar)));
        }

        telemetry.addData("Çalışan", "%s   (B ile değiştir)",
                mod == Mod.IKISI ? "İKİSİ" : mod == Mod.SADECE_SOL ? "SADECE SOL" : "SADECE SAĞ");
        telemetry.addData("Konum", "%.2f   (D-pad yukarı/aşağı basılı tut)", konum);
        telemetry.addData("Sağ servo yönü", "%s   (X ile çevir) -> RIGHT_SERVO_REVERSED = %s",
                sagTers ? "REVERSE" : "FORWARD", sagTers);
        telemetry.addData("Sağ ince ayar", "%+.2f   (Y / A basılı tut)", sagInceAyar);
        telemetry.addData("Hız", "%.1f / saniye   (L1 basılı: hızlı)", hiz);
        telemetry.addData("Tuşlar", "D-pad↑ %s  D-pad↓ %s", gamepad1.dpad_up, gamepad1.dpad_down);
    }
}
