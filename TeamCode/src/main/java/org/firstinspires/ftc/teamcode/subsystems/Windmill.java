package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * WINDMILL: topları launcher'a ADIM ADIM gönderir: her adımda TAM ADIM_DERECE (90°) döner, BEKLEME_SN bekler,
 * sonra tekrar döner. Sürekli dönünce top yerine oturmadan sıkışabiliyor ya da geri itilebiliyordu.
 *
 * Adımlar hep bir önceki adımın HEDEFİNE 90° eklenerek hesaplanır (nerede durduğuna değil). Böylece bir adım
 * biraz fazla ya da az giderse bir sonraki adım bunu düzeltir, fark birikmez: 10 adım = tam 900°.
 * Başlangıç konumu önemli değil: windmill'i elle istediğin konuma getir, adımlar oradan 90'ar 90'ar gider.
 * L1 ile elle çevirince sayım sıfırlanır; bir sonraki adım bulunduğu yerden 90° döner.
 *
 * GEREKLİ: Axon servonun 4. kablosu (analog açı geri bildirimi) Control Hub'da bir analog porta takılı
 * ve konfigürasyonda ENKODER_ADI ("windmillEncoder") adıyla "Analog Input" olarak tanımlı olmalı.
 * Takılı değilse yedek olarak süreyle adımlar (ADIM_SURE_SN), ama o zaman 90° garanti edilemez.
 *
 * Telemetride "son adım X°" yazar: windmill son adımda gerçekte kaç derece döndü (durduktan sonraki kayma dahil).
 * Ayarlar Panels'ten canlı değiştirilebilir: Configurables > Windmill.
 */
@Configurable
public class Windmill {
    public static double ADIM_DERECE = 90.0;      // her adımda kaç derece dönsün
    public static double BEKLEME_SN = 0.50;       // her adımdan sonra kaç saniye beklesin
    public static double GUC = 1.0;               // dönerken güç
    public static double YAVASLAMA_DERECE = 35.0; // hedefe bu kadar kala yavaşlamaya başla (taşmasın)
    public static double MIN_GUC = 0.2;           // yavaşlarken en düşük güç
    public static double DURMA_TOLERANSI = 3.0;   // hedefe bu kadar yaklaşınca dur
    public static double TUTMA_KP = 0.02;         // top windmill'i geri iterse ileri getirme gücü (derece başına)
    public static double ADIM_ZAMAN_ASIMI_SN = 1.0; // adım takılırsa en fazla bu kadar dön
    public static double ADIM_SURE_SN = 0.28;     // YEDEK: geri bildirim yoksa her adımda kaç saniye dönsün
    public static String ENKODER_ADI = "windmillEncoder";
    public static double ENKODER_MAKS_VOLT = 3.3; // 360 dereceye karşılık gelen gerilim

    private final CRServo servo;
    private final AnalogInput enkoder; // yoksa null

    private enum Durum { BOSTA, DONUYOR, BEKLIYOR }
    private Durum durum = Durum.BOSTA;
    private final ElapsedTime zaman = new ElapsedTime();
    private int adimSayisi = 0;
    private int zamanAsimiSayisi = 0;

    // Enkoder açısı servo ileri dönerken artıyor (+1) mu azalıyor (-1) mu (ilk harekette öğrenilir)
    private int enkoderYonu = 0;
    private double oncekiAci = Double.NaN;
    // Toplam dönüş (derece, ileri = +, 360'ı geçince sıfırlanmaz). Yön öğrenilene kadar ham değer tutulur.
    private double hamToplam = 0.0;
    private double konum = 0.0;
    private boolean hedefVar = false;
    private double hedef = 0.0;            // bu adımın / son adımın hedef konumu
    private double adimBaslangici = 0.0;
    private double sonAdim = Double.NaN;   // son adımda gerçekte dönülen açı

    public Windmill(HardwareMap hardwareMap) {
        servo = hardwareMap.get(CRServo.class, "windmillServo");
        servo.setDirection(DcMotorSimple.Direction.REVERSE);
        servo.setPower(0);
        AnalogInput e = null;
        try {
            e = hardwareMap.get(AnalogInput.class, ENKODER_ADI);
        } catch (Exception ignored) {
            // geri bildirim kablosu yok: süreyle adımlar
        }
        enkoder = e;
    }

    /** Açı geri bildirimi bağlı mı? */
    public boolean enkoderVar() {
        return enkoder != null;
    }

    /** Servonun şu anki açısı (0-360), geri bildirim yoksa 0. */
    public double aci() {
        return enkoder == null ? 0.0 : enkoder.getVoltage() / ENKODER_MAKS_VOLT * 360.0;
    }

    // Her döngüde: açıyı oku, toplam dönüşü güncelle (360 -> 0 geçişi dahil)
    private void konumuGuncelle() {
        if (enkoder == null) return;
        double a = aci();
        if (!Double.isNaN(oncekiAci)) {
            double fark = aciFarki(a, oncekiAci);
            hamToplam += fark;
            // İlk belirgin ileri dönüşte enkoderin hangi yöne saydığını öğren (sadece biz ileri sürerken)
            if (enkoderYonu == 0 && durum == Durum.DONUYOR && Math.abs(hamToplam - adimBaslangici) > 5.0) {
                enkoderYonu = hamToplam - adimBaslangici > 0 ? 1 : -1;
                // Bu adım ham değerlerle başladı: hepsini ileri yöne çevir
                adimBaslangici *= enkoderYonu;
                hedef = adimBaslangici + ADIM_DERECE;
            }
        }
        oncekiAci = a;
        konum = enkoderYonu == 0 ? hamToplam : hamToplam * enkoderYonu;
    }

    /**
     * Her döngüde çağır. besle = true iken adım adım topları gönderir.
     * launcherHazir = false iken yeni adım başlamaz (başlamış adım tamamlanır).
     */
    public void besle(boolean besle, boolean launcherHazir) {
        konumuGuncelle();
        switch (durum) {
            case DONUYOR:
                if (adimGucu()) {
                    return; // hâlâ dönüyor
                }
                durum = Durum.BEKLIYOR;
                zaman.reset();
                tut();
                return;
            case BEKLIYOR:
                tut();
                if (zaman.seconds() < BEKLEME_SN) return;
                durum = Durum.BOSTA;
                // bekleme bitti, aşağıda yeni adım başlayabilir
            case BOSTA:
            default:
                if (besle && launcherHazir) {
                    adimiBaslat();
                } else {
                    tut();
                }
        }
    }

    private void adimiBaslat() {
        if (hedefVar && adimSayisi > 0) sonAdim = konum - adimBaslangici;
        durum = Durum.DONUYOR;
        zaman.reset();
        adimSayisi++;
        adimBaslangici = konum;
        // Bir önceki hedefe 90 ekle (nerede durduğuna değil): fark birikmez.
        // Önceki hedef yoksa (ilk adım, L1'den sonra) ya da çok gerideyse bulunduğu yerden başla.
        if (!hedefVar || hedef < konum - ADIM_DERECE * 0.5 || hedef > konum + ADIM_DERECE * 0.5) {
            hedef = konum;
        }
        hedef += ADIM_DERECE;
        // Önceki adım hedefi fazla geçtiyse bu adım çok kısa kalmasın (topu itecek kadar dönsün)
        if (hedef - konum < ADIM_DERECE * 0.5) hedef += ADIM_DERECE;
        hedefVar = true;
        servo.setPower(GUC);
    }

    // Dönüyorsa gücü ayarlar ve true döner; adım bittiyse false.
    private boolean adimGucu() {
        if (zaman.seconds() > ADIM_ZAMAN_ASIMI_SN) {
            servo.setPower(0);
            zamanAsimiSayisi++;
            hedefVar = false; // takıldı: bir sonraki adım bulunduğu yerden başlasın
            return false;
        }
        if (enkoder == null) {
            // YEDEK: süreyle
            servo.setPower(zaman.seconds() < ADIM_SURE_SN ? GUC : 0);
            return zaman.seconds() < ADIM_SURE_SN;
        }
        if (enkoderYonu == 0) {
            servo.setPower(GUC); // yön henüz öğrenilmedi
            return true;
        }

        double kalan = hedef - konum;
        if (kalan <= DURMA_TOLERANSI) {
            servo.setPower(0);
            return false;
        }
        // Hedefe yaklaşırken yavaşla (taşmasın)
        double guc = GUC;
        if (kalan < YAVASLAMA_DERECE) {
            guc = MIN_GUC + (GUC - MIN_GUC) * (kalan / YAVASLAMA_DERECE);
        }
        servo.setPower(guc);
        return true;
    }

    // Beklerken: top windmill'i GERİ iterse ileri doğru hedefe getir. Hedefi biraz geçtiyse geri çekmez
    // (geri çekmek ileri-geri sallanmaya ve topu geri itmeye sebep oluyordu). Geri bildirim yoksa sadece dur.
    private void tut() {
        if (enkoder == null || !hedefVar || enkoderYonu == 0) {
            servo.setPower(0);
            return;
        }
        double hata = hedef - konum; // + = hedefin gerisinde
        if (hata < DURMA_TOLERANSI + 2.0) {
            servo.setPower(0);
        } else {
            servo.setPower(Math.min(0.3, TUTMA_KP * hata));
        }
    }

    private static double aciFarki(double a, double b) {
        double d = a - b;
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    /** Elle güç ver (ör. L1 ile yavaşça geri çevirmek için). Adım sayımını sıfırlar. */
    public void elle(double guc) {
        konumuGuncelle();
        durum = Durum.BOSTA;
        hedefVar = false;
        servo.setPower(guc);
    }

    /** Dur ve adım döngüsünü sıfırla. */
    public void dur() {
        elle(0);
    }

    public String durumYazisi() {
        if (enkoder == null) {
            return String.format("%s  adım %d  (GERİ BİLDİRİM YOK: '%s' analog input bulunamadı, süreyle)",
                    durum, adimSayisi, ENKODER_ADI);
        }
        return String.format("%s  adım %d  açı %.0f°  son adım %s  yön %s%s", durum, adimSayisi, aci(),
                Double.isNaN(sonAdim) ? "-" : String.format("%.0f°", sonAdim),
                enkoderYonu == 0 ? "?" : (enkoderYonu > 0 ? "+" : "-"),
                zamanAsimiSayisi > 0 ? "  takılma " + zamanAsimiSayisi : "");
    }
}
