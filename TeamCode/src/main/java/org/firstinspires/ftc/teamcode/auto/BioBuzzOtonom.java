package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.BioBuzzV2Teleop;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.OpModeStorage;
import org.firstinspires.ftc.teamcode.subsystems.Windmill;

/*
 * ÖĞRENCİLER İÇİN BASİT OTONOM KOMUTLARI
 *
 * Kendi otonomunu yazmak için bu sınıftan türet ve otonom() fonksiyonunu doldur:
 *
 *     @Autonomous(name = "Benim Otonomum")
 *     public class BenimOtonomum extends BioBuzzOtonom {
 *         @Override
 *         public void otonom() {
 *             ileriGit(60);    // 60 cm ileri
 *             sagaDon(90);     // yerinde 90 derece sağa dön
 *             ileriGit(30);
 *             bekle(1);        // 1 saniye bekle
 *         }
 *     }
 *
 * Komutlar:
 *   ileriGit(cm)  geriGit(cm)  sagaGit(cm)  solaGit(cm)   -> robotun baktığı yöne göre, dönmeden
 *   sagaDon(derece)  solaDon(derece)                        -> yerinde dön
 *   baslangic(xCm, yCm, derece)                             -> robotu sahada nereye koyduğunu söyle (ilk satır)
 *   noktayaGit(xCm, yCm, derece)                            -> sahadaki bir noktaya git ve o açıya dön
 *   egriGit(kx, ky, xCm, yCm, derece)                       -> bir kontrol noktasına doğru kıvrılarak (eğri)
 *                                                              noktaya git; Pedro'daki curve(...) ile aynı
 *   egriGit(k1x, k1y, k2x, k2y, xCm, yCm, derece)           -> aynısı, iki kontrol noktasıyla
 *   aciyaDon(derece)                                        -> sahaya göre o açıya dön
 *
 * SAHA KOORDİNATLARI (cm): Sahanın bir köşesi (0, 0). O köşede durup sahanın bir kenarı boyunca bakınca
 * önün +x, solun +y olur. Açı: 0 = +x yönüne bakıyor, 90 = +y yönüne bakıyor (sola dönüş +).
 * baslangic() çağırmazsan robotun başladığı yer (0, 0), baktığı yön 0 derece kabul edilir; o zaman
 * noktayaGit(ileriCm, solaCm, derece) başlangıca göre çalışır.
 *   bekle(saniye)
 *   hizAyarla(cmSn)        -> bundan sonraki gidişlerin en yüksek hızı (cm/saniye); başta MAKS_HIZ_CM_SN
 *   tagGoruyor(saniye, id, id, ...)  -> en fazla o kadar saniye bakar; verilen ID'lerden BİRİNİ görürse true
 *   hangiTag(saniye, id, id, ...)    -> aynısı, ama gördüğü tag'in ID'sini verir (hiçbiri yoksa -1)
 *       if (tagGoruyor(1.0, 38, 39)) { atisYap(3); } else { solaDon(30); }
 *   atisYap(saniye)        -> o kadar saniye R1'e basılı tutmuş gibi atış yap (hız: VARSAYILAN_ATIS_HIZI)
 *   atisYap(saniye, hiz)   -> aynısı, launcher hızını sen ver (ticks/s, teleop'taki "Launcher target")
 *   launcherAc(hiz)        -> launcher'ı önceden çalıştır ve hemen sonraki satıra geç (robot sürerken hızlanır,
 *                             atisYap gelince beklemeden atar; atıştan sonra da çalışmaya devam eder)
 *   launcherKapat()        -> launcher'ı durdur
 *   intakeAc()             -> intake'i tam güçle çalıştır ve hemen sonraki satıra geç (robot sürerken de çalışır)
 *   intakeAc(guc)          -> aynısı, güç -1.0 ile 1.0 arası (eksi = ters, topu dışarı atar)
 *   intakeKapat()          -> intake'i durdur
 *   salla(saniye)          -> o kadar saniye küçük geri-ileri hareketler yap: ÖNCE GERİ çekilir, ileri gelirken
 *                             başladığı noktayı geçmez (çiçeğe çarpmaz). Çiçekten top almak için.
 *   salla(saniye, guc)     -> aynısı, sallama gücünü sen ver (0.1 - 0.6; büyük = daha hızlı ve sert)
 *   servolariIndir()       -> çiçek servolarını aşağı indir (teleop'taki A)
 *   servolariKaldir()      -> çiçek servolarını yukarı kaldır (teleop'taki Y)
 *   servolariIndirSonra(saniye)  -> BEKLEMEDEN sonraki satıra geç, servoları o kadar saniye sonra indir.
 *                                   Robot giderken indirmek için yoldan ÖNCE yaz:
 *                                       servolariIndirSonra(1.0);              // yola çıktıktan 1 sn sonra
 *                                       egriGit(83.0, 126.4, 19.7, 22.7, 270);
 *                                   0 yazarsan hemen (yolun başında) indirir.
 *   servolariKaldirSonra(saniye) -> aynısı, kaldırmak için
 * Servolar START'ta yukarı konuma gider. Konumlar BioBuzzV2Teleop.java'daki SERVO_DOWN / SERVO_UP
 * (ve RIGHT_SERVO_TRIM) sayılarıdır; açıyı orada bir kez ayarlamak teleop ve otonom için yeterli.
 *
 * Her komut bitene kadar bekler, sonra bir sonraki satıra geçilir.
 * Robot sürüş ve dönüşü Pedro Pathing ile yapar (Pinpoint odometri + pedro/Constants.java'daki ayarlar).
 * Komutlar hep bir önceki komutun HEDEFİNDEN devam eder; böylece küçük hatalar birikmez.
 * Robot bir hedefe süresi içinde varamazsa (bir şeye dayandıysa) itmeyi bırakır ve bulunduğu yerden devam eder.
 */
public abstract class BioBuzzOtonom extends LinearOpMode {

    // Ayarlar
    public static double DONUS_TOLERANSI_DERECE = 2.0;  // dönüş bu kadar yakınsa bitti sayılır
    public static double KONUM_TOLERANSI_CM = 2.0;      // gidiş bu kadar yakınsa bitti sayılır
    // Gidişlerin en yüksek hızı (cm/saniye). Robot en fazla ~190 cm/s gidebiliyor; 50 = yavaş ve kontrollü.
    // Otonomun içinde hizAyarla(...) ile değiştirilebilir. Zaman aşımı da bu hıza göre hesaplanır.
    public static double MAKS_HIZ_CM_SN = 90.0;
    public static double EK_SURE_SN = 2.0;              // her komuta eklenen güvenlik süresi
    public static int VARSAYILAN_ATIS_HIZI = 1270;      // ticks/s, teleop'taki varsayılan hız
    public static int ATIS_HIZ_PAYI = 10;               // launcher hedef hıza bu kadar yaklaşınca top beslenir
    public static double SERVO_HAREKET_SURESI_SN = 0.5; // servolar yerine varsın diye beklenen süre
    public static double SALLAMA_GUCU = 0.3;            // salla() motor gücü (0-1)
    public static double SALLAMA_GERI_CM = 3.0;         // salla()'da her seferinde kaç cm geri çekilsin
    public static double SALLAMA_ADIM_MAKS_SN = 0.4;    // salla()'da bir geri ya da ileri hareket en fazla bu kadar sürer

    protected Follower follower;
    protected DcMotorEx launcher;
    protected DcMotor intake;
    // intakeAc/intakeKapat ile ayarlanan güç; atış bitince intake bu güce geri döner
    private double intakeAcikGucu = 0.0;
    // launcherAc ile ayarlanan hız; atış bitince launcher bu hıza geri döner (0 = kapalı)
    private double launcherAcikHizi = 0.0;
    // servolariIndirSonra/KaldirSonra ile zamanlanmış servo hareketi (-1 = yok)
    private double bekleyenServoSn = -1;
    private boolean bekleyenServoAsagi = false;
    private final ElapsedTime servoSayaci = new ElapsedTime();
    protected Windmill windmill; // topları adım adım gönderir (dön, dur, dön...)
    protected Limelight3A limelight; // robotta yoksa null; o zaman tag komutları hep "görmedi" der
    protected Servo leftFlowerServo, rightFlowerServo;

    // Bir önceki komutun bittiği hedef konum (Pedro birimi: inç, radyan; başlangıç = 0,0,0)
    private Pose hedef = Pose.zero();
    // Şu anki hız sınırı (cm/saniye)
    private double maksHiz = MAKS_HIZ_CM_SN;

    /** Öğrencilerin dolduracağı kısım. */
    public abstract void otonom();

    /** Mekanizmaları (intake, launcher...) hazırlamak için; istersen override et. */
    public void hazirla() {}

    @Override
    public final void runOpMode() {
        follower = Constants.create(hardwareMap);
        hizAyarla(MAKS_HIZ_CM_SN);
        mekanizmalariKur();
        hazirla();

        telemetry.addData("Durum", "Hazır, START'a bas");
        telemetry.update();
        waitForStart();

        // Robotun START anındaki yeri başlangıç noktası, baktığı yön 0 derece
        follower.setPose(Pose.zero());
        follower.update();
        hedef = Pose.zero();
        // Çiçek servoları yukarıda başlar (init'te hareket etmezler)
        servolariAyarla(false);

        if (opModeIsActive()) {
            otonom();
        }

        follower.stop();
        intakeAcikGucu = 0.0; // otonom bitince her şey dursun
        launcherAcikHizi = 0.0;
        atisMekanizmasiniDurdur();
        // Teleop'un robotun nerede kaldığını bilmesi için
        OpModeStorage.autonomousEndPose = follower.pose();
    }

    // ---------------- HIZ ----------------

    /**
     * Bundan sonraki gidişlerin en yüksek hızı (cm/saniye). Örn. hizAyarla(30) yavaş, hizAyarla(100) hızlı.
     * Robot yine yumuşakça hızlanır ve hedefte yavaşlar; bu sadece üst sınırdır.
     */
    public void hizAyarla(double cmSn) {
        maksHiz = Math.max(5.0, cmSn);
        // Pedro yol takibinin hız sınırı (inç/saniye)
        Constants.foresightConfig.maxVelocityConstraint.set(cmToInch(maksHiz));
    }

    // ---------------- GİTME KOMUTLARI ----------------

    public void ileriGit(double cm) {
        robotaGoreGit(cm, 0);
    }

    public void geriGit(double cm) {
        robotaGoreGit(-cm, 0);
    }

    public void sagaGit(double cm) {
        robotaGoreGit(0, -cm);
    }

    public void solaGit(double cm) {
        robotaGoreGit(0, cm);
    }

    /**
     * Robotu sahada nereye koyduğunu söyle: otonom()'un İLK satırı olmalı.
     * xCm, yCm: saha koordinatı; derece: robotun baktığı yön (0 = +x, 90 = +y).
     */
    public void baslangic(double xCm, double yCm, double derece) {
        Pose p = new Pose(cmToInch(xCm), cmToInch(yCm), Math.toRadians(derece));
        follower.setPose(p);
        follower.update();
        hedef = p;
    }

    /**
     * Sahadaki (xCm, yCm) noktasına EĞRİ bir yolla git ve derece açısına dön. Robot (kx, ky) kontrol noktasına
     * doğru kıvrılır ama oradan geçmez (Pedro'daki curve(baslangic, kontrol, bitis) ile aynı).
     * Örnek: egriGit(55.9, 22.2, 28.5, 241.9, 180);
     */
    public void egriGit(double kxCm, double kyCm, double xCm, double yCm, double derece) {
        git(new Pose(cmToInch(xCm), cmToInch(yCm), Math.toRadians(derece)),
                new Pose[]{new Pose(cmToInch(kxCm), cmToInch(kyCm), 0)});
    }

    /** Aynısı, iki kontrol noktasıyla (Pedro'daki curve(baslangic, kontrol1, kontrol2, bitis)). */
    public void egriGit(double k1xCm, double k1yCm, double k2xCm, double k2yCm,
                        double xCm, double yCm, double derece) {
        git(new Pose(cmToInch(xCm), cmToInch(yCm), Math.toRadians(derece)),
                new Pose[]{new Pose(cmToInch(k1xCm), cmToInch(k1yCm), 0), new Pose(cmToInch(k2xCm), cmToInch(k2yCm), 0)});
    }

    /** Sahadaki (xCm, yCm) noktasına git ve derece açısına dön. */
    public void noktayaGit(double xCm, double yCm, double derece) {
        Pose yeniHedef = new Pose(cmToInch(xCm), cmToInch(yCm), Math.toRadians(derece));
        git(yeniHedef);
    }

    // ---------------- DÖNME KOMUTLARI ----------------

    public void sagaDon(double derece) {
        don(hedef.heading() - Math.toRadians(derece));
    }

    public void solaDon(double derece) {
        don(hedef.heading() + Math.toRadians(derece));
    }

    /** Sahaya göre bu açıya dön (0 = +x, 90 = +y; baslangic() yoksa 0 = ilk baktığı yön). */
    public void aciyaDon(double derece) {
        don(Math.toRadians(derece));
    }

    // ---------------- ATIŞ ----------------

    /** saniye boyunca R1'e basılı tutmuş gibi atış yap, varsayılan hızla. */
    public void atisYap(double saniye) {
        atisYap(saniye, VARSAYILAN_ATIS_HIZI);
    }

    /**
     * saniye boyunca R1'e basılı tutmuş gibi atış yap: launcher hiz'a (ticks/s) çıkar,
     * hıza ulaşınca windmill ve intake topları besler. Süre launcher'ın hızlanma süresini de içerir.
     * Robot bu sırada yerinde durur (Limelight ile hizalanmaz). Süre bitince hepsi durur.
     */
    public void atisYap(double saniye, double hiz) {
        ElapsedTime zaman = new ElapsedTime();
        launcher.setVelocity(hiz);
        while (opModeIsActive() && zaman.seconds() < saniye) {
            follower.update();
            zamanliIsler();
            boolean hizda = launcher.getVelocity() > hiz - ATIS_HIZ_PAYI;
            // Teleop'taki R1 ile aynı: hızdayken windmill tam güç, intake yarım güç besler
            // windmill adım adım besler; yeni adım sadece launcher hızdayken başlar
            windmill.besle(true, hizda);
            // açık intake'in üstüne +0.5 (teleop'ta tetik + 0.5 gibi)
            intakeGucu(hizda ? Math.min(1.0, intakeAcikGucu + 0.5) : intakeAcikGucu);
            telemetry.addData("Durum", "Atış yapıyor (%.1f / %.1f sn)", zaman.seconds(), saniye);
            telemetry.addData("Launcher hızı", "%.0f / %.0f %s", launcher.getVelocity(), hiz, hizda ? "(besleniyor)" : "(hızlanıyor)");
            telemetry.update();
        }
        atisMekanizmasiniDurdur();
    }

    // ---------------- SALLAMA ----------------

    /** saniye boyunca küçük geri-ileri hareketler yap (SALLAMA_GUCU ile), sonra bulunduğu hedefe geri dön. */
    public void salla(double saniye) {
        salla(saniye, SALLAMA_GUCU);
    }

    /**
     * saniye boyunca çiçeğin önünde küçük geri-ileri hareketler yap: topları sert çarpmadan yerinden oynatır.
     * ÖNCE GERİ çekilir (SALLAMA_GERI_CM kadar), sonra ileri gelir; ileri gelirken sallamaya başladığı
     * noktayı GEÇMEZ. Yani robot çiçeğe, salla() çağrıldığı andaki yerinden daha fazla yaklaşmaz.
     * guc: 0.1 - 0.6 arası (büyük = daha hızlı ve sert). Sonunda robot sallamadan önceki hedefine yerleşir.
     * Örnek: hizAyarla(30); intakeAc(); ileriGit(20); salla(1.5); intakeKapat();
     */
    public void salla(double saniye, double guc) {
        guc = Math.max(0.0, Math.min(0.6, guc));
        Pose baslangic = follower.pose();
        double yon = baslangic.heading();
        boolean geri = true; // önce geri
        ElapsedTime zaman = new ElapsedTime();
        ElapsedTime adim = new ElapsedTime();
        while (opModeIsActive() && zaman.seconds() < saniye) {
            Pose p = follower.pose();
            // Başlangıç noktasına göre ileri (+) / geri (-) kaç cm'deyiz (robotun baktığı yön boyunca)
            double ilerleme = inchToCm((p.x() - baslangic.x()) * Math.cos(yon)
                    + (p.y() - baslangic.y()) * Math.sin(yon));

            // Geri: SALLAMA_GERI_CM kadar çekilince ileriye dön. İleri: başlangıca 0.5 cm kala geriye dön.
            // Robot bir şeye takılırsa SALLAMA_ADIM_MAKS_SN sonra yine yön değiştirir.
            if (geri && (ilerleme <= -SALLAMA_GERI_CM || adim.seconds() > SALLAMA_ADIM_MAKS_SN)) {
                geri = false;
                adim.reset();
            } else if (!geri && (ilerleme >= -0.5 || adim.seconds() > SALLAMA_ADIM_MAKS_SN)) {
                geri = true;
                adim.reset();
            }

            // Sallarken yönü koru
            double donus = Math.max(-0.2, Math.min(0.2, 1.5 * aciFarki(yon, p.heading())));
            follower.manual(new DrivePowers(geri ? -guc : guc, 0, donus));
            follower.update();
            zamanliIsler();
            telemetry.addData("Durum", "Sallıyor (%.1f / %.1f sn)  %s  %.1f cm", zaman.seconds(), saniye,
                    geri ? "geri" : "ileri", ilerleme);
            telemetry.update();
        }
        // Sallamaya BAŞLADIĞI yere geri yerleş. Önceki komutun hedefine değil: robot çiçeğe dayandığı için
        // o hedefe varamamış olabilir, o zaman hedefe gitmeye çalışıp çiçeği itmeye devam ederdi.
        hedef = new Pose(baslangic.x(), baslangic.y(), hedef.heading());
        follower.hold(hedef);
        bitmesiniBekle(new ElapsedTime(), EK_SURE_SN);
    }

    // ---------------- LAUNCHER ----------------

    /**
     * Launcher'ı önceden verilen hıza (ticks/s) çalıştır. Beklemez: robot sürerken launcher hızlanır,
     * sonra gelen atisYap launcher zaten hızda olduğu için hemen atmaya başlar.
     * Atıştan sonra launcher bu hızda çalışmaya devam eder; durdurmak için launcherKapat().
     * Örnek: launcherAc(1290); noktayaGit(213, 23, 270); atisYap(3, 1290);
     */
    public void launcherAc(double hiz) {
        launcherAcikHizi = Math.max(0.0, hiz);
        launcher.setVelocity(launcherAcikHizi);
    }

    /** Launcher'ı durdur. */
    public void launcherKapat() {
        launcherAc(0.0);
    }

    // ---------------- INTAKE ----------------

    /** Intake'i tam güçle çalıştır. Beklemez: robot sonraki komutları yaparken intake dönmeye devam eder. */
    public void intakeAc() {
        intakeAc(1.0);
    }

    /** Intake'i verilen güçle çalıştır (-1.0 ile 1.0 arası; eksi = ters, topu dışarı atar). Beklemez. */
    public void intakeAc(double guc) {
        intakeAcikGucu = Math.max(-1.0, Math.min(1.0, guc));
        intakeGucu(intakeAcikGucu);
    }

    /** Intake'i durdur. */
    public void intakeKapat() {
        intakeAc(0.0);
    }

    // ---------------- ÇİÇEK SERVOLARI ----------------

    /** Çiçek servolarını aşağı indir ve yerine varmasını bekle (teleop'taki A). */
    public void servolariIndir() {
        bekleyenServoSn = -1; // zamanlanmış servo hareketi varsa iptal
        servolariAyarla(true);
        bekle(SERVO_HAREKET_SURESI_SN);
    }

    /** Çiçek servolarını yukarı kaldır ve yerine varmasını bekle (teleop'taki Y). */
    public void servolariKaldir() {
        bekleyenServoSn = -1; // zamanlanmış servo hareketi varsa iptal
        servolariAyarla(false);
        bekle(SERVO_HAREKET_SURESI_SN);
    }

    /**
     * Beklemeden sonraki satıra geç; servoları saniye kadar sonra indir (robot giderken bile).
     * Örnek: servolariIndirSonra(1.0); egriGit(...);   -> yolun 1. saniyesinde servolar iner
     */
    public void servolariIndirSonra(double saniye) {
        servoZamanla(true, saniye);
    }

    /** Aynısı, servoları kaldırmak için. */
    public void servolariKaldirSonra(double saniye) {
        servoZamanla(false, saniye);
    }

    private void servoZamanla(boolean asagi, double saniye) {
        bekleyenServoAsagi = asagi;
        bekleyenServoSn = Math.max(0.0, saniye);
        servoSayaci.reset();
        zamanliIsler(); // 0 saniyeyse hemen
    }

    // Her döngüde çağrılır: zamanı gelen bekleyen işleri (servo) yapar
    private void zamanliIsler() {
        if (bekleyenServoSn >= 0 && servoSayaci.seconds() >= bekleyenServoSn) {
            servolariAyarla(bekleyenServoAsagi);
            bekleyenServoSn = -1;
        }
    }

    // ---------------- APRILTAG ----------------

    /**
     * En fazla saniye kadar (robot yerinde dururken) Limelight'a bakar.
     * Verilen ID'lerden BİRİNİ görürse hemen true döner, süre dolarsa false.
     * Örnek: if (tagGoruyor(1.0, 38, 39)) { ... } else { ... }
     */
    public boolean tagGoruyor(double saniye, int... idler) {
        return hangiTag(saniye, idler) != -1;
    }

    /**
     * En fazla saniye kadar bakar ve verilen ID'lerden gördüğü İLK tag'in ID'sini döner; hiçbirini görmezse -1.
     * Örnek: int id = hangiTag(1.0, 21, 22, 23);  if (id == 21) { ... } else if (id == 22) { ... }
     */
    public int hangiTag(double saniye, int... idler) {
        ElapsedTime zaman = new ElapsedTime();
        while (opModeIsActive()) {
            follower.update(); // robot yerini korusun
            zamanliIsler();
            int id = gorunenTag(idler);
            telemetry.addData("Durum", "Tag aranıyor (%.1f / %.1f sn)", zaman.seconds(), saniye);
            telemetry.addData("Aranan", java.util.Arrays.toString(idler));
            telemetry.addData("Limelight", limelight == null ? "YOK (konfigürasyonda 'limelight' bulunamadı)" : "açık");
            telemetry.update();
            if (id != -1 || zaman.seconds() >= saniye) {
                return id;
            }
        }
        return -1;
    }

    // Limelight'ın şu anki görüntüsünde verilen ID'lerden biri var mı? Varsa ID'si, yoksa -1.
    private int gorunenTag(int[] idler) {
        if (limelight == null) return -1;
        LLResult sonuc = limelight.getLatestResult();
        // Yarım saniyeden eski sonuç kullanılmaz
        if (sonuc == null || !sonuc.isValid() || sonuc.getStaleness() > 500) return -1;
        for (LLResultTypes.FiducialResult tag : sonuc.getFiducialResults()) {
            for (int id : idler) {
                if (tag.getFiducialId() == id) return id;
            }
        }
        return -1;
    }

    // ---------------- BEKLEME ----------------

    /** Robot yerini korurken bekle. */
    public void bekle(double saniye) {
        ElapsedTime zaman = new ElapsedTime();
        while (opModeIsActive() && zaman.seconds() < saniye) {
            follower.update();
            durumuYaz("Bekliyor");
        }
    }

    // ---------------- İÇ İŞLEYİŞ (öğrencilerin değiştirmesi gerekmez) ----------------

    // Teleop'taki (BioBuzzFieldCentricTeleop) ile aynı donanım isimleri ve ayarları
    private void mekanizmalariKur() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmill = new Windmill(hardwareMap);
        // V2 robot: konum servoları (konfigürasyonda "Servo" olarak tanımlı olmalı)
        leftFlowerServo = hardwareMap.get(Servo.class, "left_intake_servo");
        rightFlowerServo = hardwareMap.get(Servo.class, "right_intake_servo");
        rightFlowerServo.setDirection(BioBuzzV2Teleop.RIGHT_SERVO_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD); // aynalı takılı, aynı bara bağlı

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        atisMekanizmasiniDurdur();

        // Limelight ("limelight" konfigürasyonda yoksa otonom yine çalışır, sadece tag göremez)
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0); // AprilTag pipeline'ı
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }
    }

    private void intakeGucu(double guc) {
        intake.setPower(guc);
    }

    private void servolariAyarla(boolean asagi) {
        BioBuzzV2Teleop.setFlowerServos(leftFlowerServo, rightFlowerServo,
                asagi ? BioBuzzV2Teleop.SERVO_DOWN : BioBuzzV2Teleop.SERVO_UP);
    }

    // Windmill durur; launcher ve intake launcherAc/intakeAc ile açıldıysa açık kalır
    private void atisMekanizmasiniDurdur() {
        launcher.setVelocity(launcherAcikHizi);
        windmill.dur();
        intakeGucu(intakeAcikGucu);
    }

    // Robotun hedef yönüne göre ileri/sola kaydırılmış yeni hedefe, yön değiştirmeden git
    private void robotaGoreGit(double ileriCm, double solaCm) {
        double h = hedef.heading();
        double ileri = cmToInch(ileriCm);
        double sola = cmToInch(solaCm);
        Pose yeniHedef = new Pose(
                hedef.x() + ileri * Math.cos(h) - sola * Math.sin(h),
                hedef.y() + ileri * Math.sin(h) + sola * Math.cos(h),
                h);
        git(yeniHedef);
    }

    // Şu anki konumdan yeniHedef'e düz çizgi yol oluştur ve takip et
    private void git(Pose yeniHedef) {
        git(yeniHedef, new Pose[0]);
    }

    // Şu anki konumdan yeniHedef'e git: kontrol noktası yoksa düz çizgi, varsa eğri (Pedro Bezier eğrisi).
    // Açı yol boyunca başlangıç açısından hedef açıya düzgünce değişir.
    private void git(Pose yeniHedef, Pose[] kontroller) {
        if (!opModeIsActive()) return;
        Pose baslangic = follower.pose();
        // Zaman aşımı için yol uzunluğu: kontrol noktalarından geçen kırık çizginin uzunluğu (eğri bundan kısadır)
        double mesafeCm = 0;
        Pose onceki = baslangic;
        for (Pose k : kontroller) {
            mesafeCm += inchToCm(onceki.distance(k));
            onceki = k;
        }
        mesafeCm += inchToCm(onceki.distance(yeniHedef));
        double zamanAsimi = EK_SURE_SN + mesafeCm / maksHiz;

        if (mesafeCm > KONUM_TOLERANSI_CM) {
            if (kontroller.length == 0) {
                follower.follow(line(baslangic, yeniHedef).linear(baslangic, yeniHedef));
            } else {
                Pose[] noktalar = new Pose[kontroller.length + 2];
                noktalar[0] = baslangic;
                System.arraycopy(kontroller, 0, noktalar, 1, kontroller.length);
                noktalar[noktalar.length - 1] = yeniHedef;
                follower.follow(curve(noktalar).linear(baslangic, yeniHedef));
            }
        } else {
            follower.hold(yeniHedef);
        }
        hedef = yeniHedef;

        ElapsedTime zaman = new ElapsedTime();
        // Yol bitene kadar takip et (Pedro yol bitince hedefte durmaya geçer)
        while (opModeIsActive() && follower.following() && zaman.seconds() < zamanAsimi) {
            follower.update();
            durumuYaz("Gidiyor");
        }
        // Hedefe yerleşmesini bekle
        follower.hold(yeniHedef);
        bitmesiniBekle(zaman, zamanAsimi);

        // Süre doldu ama hedefe varamadı (ör. çiçeğe ya da duvara dayandı): itmeye devam etmesin,
        // bulunduğu yeri yeni hedef say. Sonraki komutlar buradan devam eder.
        Pose p = follower.pose();
        if (inchToCm(p.distance(hedef)) > KONUM_TOLERANSI_CM) {
            hedef = new Pose(p.x(), p.y(), hedef.heading());
            follower.hold(hedef);
        }
    }

    private void don(double hedefAci) {
        if (!opModeIsActive()) return;
        hedef = hedef.withHeading(hedefAci);
        follower.hold(hedef);
        ElapsedTime zaman = new ElapsedTime();
        bitmesiniBekle(zaman, EK_SURE_SN + 1.0);
    }

    // Konum ve açı toleransa girene kadar (ya da zaman aşımına kadar) hedefte tut
    private void bitmesiniBekle(ElapsedTime zaman, double zamanAsimi) {
        while (opModeIsActive() && zaman.seconds() < zamanAsimi) {
            follower.update();
            Pose p = follower.pose();
            double konumHatasiCm = inchToCm(p.distance(hedef));
            double aciHatasi = Math.toDegrees(Math.abs(aciFarki(hedef.heading(), p.heading())));
            durumuYaz("Yerleşiyor");
            if (konumHatasiCm < KONUM_TOLERANSI_CM && aciHatasi < DONUS_TOLERANSI_DERECE) {
                break;
            }
        }
    }

    private void durumuYaz(String durum) {
        zamanliIsler();
        Pose p = follower.pose();
        telemetry.addData("Durum", durum);
        telemetry.addData("Konum (cm)", "x %.1f  y %.1f", inchToCm(p.x()), inchToCm(p.y()));
        telemetry.addData("Açı (derece)", "%.1f", Math.toDegrees(p.heading()));
        telemetry.addData("Hedef (cm)", "x %.1f  y %.1f  açı %.1f",
                inchToCm(hedef.x()), inchToCm(hedef.y()), Math.toDegrees(hedef.heading()));
        telemetry.update();
    }

    private static double aciFarki(double a, double b) {
        double d = a - b;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d < -Math.PI) d += 2 * Math.PI;
        return d;
    }

    private static double cmToInch(double cm) {
        return cm / 2.54;
    }

    private static double inchToCm(double inch) {
        return inch * 2.54;
    }
}
