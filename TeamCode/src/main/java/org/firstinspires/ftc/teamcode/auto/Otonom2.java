package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * OTONOM 2  (Pedro Visualizer dosyası: otonum2.json)
 * Pedro'daki değerler inç; burada 2.54 ile çarpılıp cm'ye çevrildi:
 *   START  = (58.14, 8.5)  yön 270°                                     -> (147.7, 21.6, 270)
 *   Yol 1  = eğri, kontrol (32.67, 49.76), bitiş (7.75, 8.92), yön 270° -> kontrol (83.0, 126.4), bitiş (19.7, 22.7)
 *   Yol 2  = düz, bitiş (12.69, 23.58), yön sabit 270°                 -> (32.2, 59.9)
 *   Yol 3  = eğri, kontrol (7.72, 80.30), bitiş (46.41, 111.59), yön 270° -> 90° -> kontrol (19.6, 204.0), bitiş (117.9, 283.4)
 *   Yol 4  = düz, bitiş (59.82, 134.03), yön 90°                        -> (152.0, 340.4)
 *   Yol 5  = düz, bitiş (10.02, 118.28), yön teğet (ters)               -> (25.5, 300.4), yön 17.6°
 *            (teğet ters: robotun arkası gittiği yöne bakar; bu yolun yönü 197.6°, tersi 17.6°)
 */
@Autonomous(name = "At Flowerdan at parket", group = "BioBuzz")
public class Otonom2 extends BioBuzzOtonom {

    @Override
    public void otonom() {
        baslangic(147.7, 21.6, 270);   // Pedro START (58.14, 8.5)
        atisYap(5,1270);

        // Yol 1: eğri, yön 270° sabit. Servolar yol SIRASINDA iner (yola çıktıktan 1 sn sonra; 0 = hemen)
        intakeAc();                     // intake yol boyunca çalışır (kapatmak için: intakeKapat();)

        egriGit(83.0, 126.4, 19.7, 22.7, 270);
        
        // --- Yol 1 sonunda yapılacaklar buraya ---

        // Yol 2: düz, yön 270° sabit
        noktayaGit(32.2, 59.9, 270);

        // --- Yol 2 sonunda yapılacaklar buraya ---

        // Yol 3: eğri, yön 270° -> 90° (yol boyunca 180° döner)
        egriGit(19.6, 204.0, 117.9, 283.4, 90);

        // --- Yol 3 sonunda yapılacaklar buraya ---

        // Yol 4: düz, yön 90° sabit
        noktayaGit(152.0, 340.4, 90);
        atisYap(5, 1260);
        // --- Yol 4 sonunda yapılacaklar buraya ---

        // Yol 5: düz, robotun arkası gittiği yöne bakar (Pedro'da "tangential, reverse")
        noktayaGit(25.5, 300.4, 17.6);  //PARK

        // --- Yol 5 sonunda yapılacaklar buraya ---
    }
}
