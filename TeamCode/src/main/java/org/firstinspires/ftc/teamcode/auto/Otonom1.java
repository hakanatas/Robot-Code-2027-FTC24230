package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * OTONOM 1  (Pedro Visualizer dosyası: OTONOM1.pp.json)
 * Pedro'daki değerler inç; burada 2.54 ile çarpılıp cm'ye çevrildi:
 *   START   = (58.14, 7.91)  yön 270°  -> (147.7, 20.1, 270)
 *   "ATIŞ" yolu (eğri, yön 270° -> 0° doğrusal):
 *     kontrol = (22.83, 8.31)          -> (58.0, 21.1)
 *     bitiş   = (9.85, 96.48)  yön 0°  -> (25.0, 245.1, 0)
 */
@Autonomous(name = "At ve Parket", group = "BioBuzz")
public class Otonom1 extends BioBuzzOtonom {

    @Override
    public void otonom() {
        baslangic(147.7, 20.1, 270);   // Pedro START (58.14, 7.91)

        // --- başlangıçta yapılacaklar buraya (ör. atisYap(5, 1220);) ---
        atisYap(7,1290);
        // Pedro yolu "ATIŞ": curve(START, kontrol, bitiş), yön 270° -> 0°
        egriGit(58.0, 21.1, 25.0, 245.1, 0);

        // --- ATIŞ noktasına varınca yapılacaklar buraya (ör. atisYap(3, 1220);) ---
    }
}
