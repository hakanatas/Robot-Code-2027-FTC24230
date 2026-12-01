package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * PATH OTONOM: başladığı yerde atış yapar, sonra Pedro'da çizilen eğri yolu izler.
 * Pedro'daki değerler inç; burada 2.54 ile çarpılıp cm'ye çevrildi:
 *   start    = (56, 8, 90°)            -> (142.24, 20.32, 90)
 *   kontrol  = (21.9988, 8.7244)       -> (55.88, 22.16)
 *   bitiş    = (11.2035, 95.2546, 180°) -> (28.46, 241.95, 180)
 */
@Autonomous(name = "Path Otonom", group = "BioBuzz")
public class PathOtonom extends BioBuzzOtonom {

    @Override
    public void otonom() {
        baslangic(142.24, 20.32, 270);   // Pedro start (56, 8, 90°)

        atisYap(7, 1240);               // başlangıçta 5 saniye, 1290 hızla atış

        // Pedro: curve(start, kontrol, bitiş).linear(start, bitiş)
        egriGit(55.88, 22.16, 28.46, 240, 180);


    }
}
