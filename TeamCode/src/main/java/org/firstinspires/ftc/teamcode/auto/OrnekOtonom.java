package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/*
 * ÖRNEK OTONOM: 60 cm ileri git, 3 saniye atış yap, 90 derece sağa dön, 30 cm ileri git, 1 saniye bekle,
 * 1300 hızla 2 saniye atış yap, başlangıç yönüne dön ve başlangıç noktasına geri git.
 * Kendi otonomun için bu dosyayı kopyala, sınıfın ve @Autonomous'un adını değiştir, otonom()'u doldur.
 */
@Autonomous(name = "Ornek Otonom", group = "BioBuzz")
public class OrnekOtonom extends BioBuzzOtonom {

    @Override
    public void otonom() {
        baslangic(213, 343, 90);   // başlangıç
        hizAyarla(120);
        atisYap(7, 1260);                   // 5saniye atış
        noktayaGit(213,90,90);  // hivin diğer tarafına doğru gidiyor
        sagaDon(180);
        servolariIndir();  // hivin oralarda şimdi flowera dönüş
        hizAyarla(45);
        intakeAc();        // intake'i aç
        hizAyarla(40);
        noktayaGit(240,35,270);
        salla(1, 0.2);

        hizAyarla(80);
        noktayaGit(213,73,270);
        servolariKaldir();
        intakeKapat();     // kapat
        noktayaGit(203,27, 270);
        atisYap(6,1270);                  // gördüyse bunu yap
        if (tagGoruyor(0.5, 38, 39)) {   // 1 saniye boyunca 38 veya 39'u ara


        } else {

        }
        noktayaGit(203,63,270); // PARK
        noktayaGit(325,63,270); // PARK

    /*    servolariIndir();             // çiçeği al
        ileriGit(15);
        servolariKaldir();
        noktayaGit(150, 30, 90);   // başlangıca dön
        atisYap(3, 1250);             // 1250 hızla tekrar at
        ileriGit(60);
        atisYap(3);          // 3 saniye, varsayılan hız (1220)
        sagaDon(90);
        ileriGit(30);
        bekle(1);
        atisYap(2, 1300);    // 2 saniye, 1300 hızla
        aciyaDon(0);
        noktayaGit(0, 0, 0);*/
    }
}
