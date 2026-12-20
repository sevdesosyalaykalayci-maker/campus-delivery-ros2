# Görev 2 (SLAM, lokalizasyon, harita birleştirme): kararlar ve yapılanlar

Sahibi: sude. Paket: `campus_delivery_slam` (+ EKF). Günlük ve deney sonuçları: [PROGRESS.md](PROGRESS.md).
Bu dosya madde madde **ne seçildi, alternatifi neydi, neden** sorusunu cevaplar. Yeni bir karar alınınca buraya bir satır eklenir.
Başka bir görevde aynı konuya farklı yaklaşıldıysa (ör. harita, TF, spawn, lokalizasyon), lütfen PR'da sude'yi etiketle.

## 1. Yapılanlar (durum)

| # | İş | Durum | PR / dal |
|---|----|-------|----------|
| 0 | Robot başına slam_toolbox, bilinen pozlu birleştirici (`map_merger`), EKF | ✅ `main` | ilk iskelet |
| 1 | Diğer robotu taramadan çıkarma (`robot_scan_filter`) | ✅ `main` | ilk iskelet |
| 2 | Gerçek poz (Gazebo) + lokalizasyon hatası ölçümü (`localization_error`) | ✅ `main` | PR #5 |
| 3 | Otomatik haritalama turu (`mapping_tour`), tek komutla harita kaydı (`save_maps.sh`, KT1) | ✅ `main` | PR #7 |
| 4 | Harita doğruluğu: plana göre toleranslı IoU (`map_quality`) | ✅ `main` | PR #7 |
| 5 | SLAM parametre deneyleri (`slam_params:=`, `run_slam_experiment.sh`) | ✅ `main` | PR #7 |
| 6 | Kayıtlı haritada lokalizasyon: map_server + AMCL, `bringup localization:=true` (H3) | ✅ `main` | PR #9 |
| 7 | Tur noktalarını dünya planından otomatik üretme (`make_tour`) | ✅ `main` | PR #9 |
| 8 | Plandan kusursuz harita (`map_quality --export-plan`) | ✅ `main` | PR #9 |
| 9 | m-explore `multirobot_map_merge` karşılaştırması (H5) | ⏳ açık | PR #10 |
| 10 | Başlangıç pozu bilinmeyen birleştirme + harita paylaşım gecikmesi (H6, KT3) | ⏳ açık | PR #10 |
| 11 | Yeni dünya: 0.10 m SLAM, odometri cezası (K14), tur atlama + eve dönüş (K15) | 🔧 PR bekliyor | `gorev2-slam/slam-kayma` |
| — | Teslimat haritası (yeni dünyada) | ⏳ heavy'nin meydandaki kayması (PROGRESS sorun 19); şimdilik plan haritası | — |

## 2. Kararlar

### K1. SLAM: robot başına slam_toolbox (online async)
- **Seçilen:** her robotun kendi slam_toolbox örneği, kendi haritası (`/<ns>/map`, çerçeve `<ns>/map`).
- **Alternatif:** tek ortak SLAM (çok robotlu), Cartographer, gmapping.
- **Neden:** slam_toolbox Nav2'nin varsayılanı, Jazzy'de bakımlı, poz grafiği + döngü kapatma var, haritayı kaydedip (`serialize_map`) tekrar yükleyebiliyor. Robot başına ayrı örnek, robotlar arası senkronizasyon gerektirmiyor; birleştirmeyi ayrı bir düğüm yapıyor (K2).

### K2. Harita birleştirme: kendi bilinen pozlu birleştiricimiz
- **Seçilen:** `map_merger`. `map → <ns>/map` dönüşümü robotun spawn pozu; her hücre robot haritalarından ters eşlemeyle okunuyor, kural dolu > boş > bilinmeyen.
- **Alternatif:** m-explore `multirobot_map_merge` (bilinen ya da bilinmeyen pozlu, özellik eşlemeli).
- **Neden (H5/H6 ölçümü, aynı girdiyle):** bilinen pozla bizimki IoU 0.63, m-explore 0.58, CPU ikisinde ~%12. m-explore'un bilinen poz modu pozu **piksel** olarak ve ters yönde alıyor, harita origin'lerini yok sayıyor; spawn metre olarak verilince haritalar üst üste biniyor. Bilinmeyen poz modu heavy–agile haritalarını 7 denemede **hiç** hizalayamadı (robotlar kampüsün farklı yarılarını haritalıyor, ortak bölge az). Bu yüzden başlangıç pozlarının bilinmesi bir tasarım kararı.
- **Diğer görevlere etkisi:** spawn pozları (`campus_layout.yaml` → `robots`) değişirse haritalama ve birleştirme bunu otomatik okur, ama **eski kayıtlı haritalar geçersiz olur**. Görev 1: spawn'ı değiştirirsen haber ver.

### K3. Diğer robotu taramadan çıkarma
- **Seçilen:** `robot_scan_filter`, diğer robotun gövdesine çarpan ışınları `inf` yapıyor → `/<ns>/scan_filtered`. slam_toolbox ve AMCL bunu kullanıyor.
- **Alternatif:** ham tarama.
- **Neden:** hareketli robot haritaya duvar olarak yazılıyordu ve tarama eşlemeyi bozuyordu. `inf` = "engel yok"; slam_toolbox bu ışınları haritaya yazmıyor.
- **Not:** Görev 3'ün `robot_obstacle_scan`'ı bunun tersi (diğer robotu costmap'e **ekler**). İkisi çelişmiyor: harita statik olmalı, costmap güncel.

### K4. Teslimat modunda haritalama yok, kayıtlı haritada lokalizasyon
- **Seçilen:** `localization:=true` → `nav2_map_server` kayıtlı haritayı `/map`'te yayınlar, robot başına `nav2_amcl` `map → <ns>/odom` üretir.
- **Alternatif:** (a) teslimatta da SLAM'e devam, (b) slam_toolbox lokalizasyon modu (robot başına poz grafiği).
- **Neden:** gerçek sistemde robotlar çevrenin haritasını biliyor; teslimatta harita değişmemeli (SLAM kayması 0.70 m kapıyı kapatıyordu, bilinen sorun 9). (b) yerine AMCL: slam_toolbox'ta her robot yalnızca kendi haritaladığı bölgenin poz grafiğini yükleyebiliyor; AMCL ile **iki robot da tüm kampüste aynı haritayı** kullanıyor.
- **Diğer görevlere etkisi:** Nav2 ve Görev 4 için hiçbir şey değişmiyor: iki modda da `global_frame: map` ve `/map` konusu aynı. Varsayılan hâlâ `localization:=false` (SLAM).

### K5. Lokalizasyon modunda statik `map → <ns>/map` TF'i korunuyor
- **Seçilen:** AMCL `map → <ns>/odom` yayınlıyor, ama spawn'daki statik `map → <ns>/map` de açık kalıyor.
- **Neden:** `robot_scan_filter` açılışta diğer robotun pozunu bu zincirden arıyor; yoksa filtrelenmiş tarama çıkmıyor, AMCL de taramayı beklediği için başlamıyordu (kilitlenme). Statik TF ağaçta ayrı bir dal, AMCL'nin zincirini bozmuyor.

### K6. AMCL başlangıç pozu = spawn, global lokalizasyon yok
- **Seçilen:** `set_initial_pose: true`, poz = spawn (launch dosyası `campus_layout.yaml`'dan okuyor), recovery alfaları 0.
- **Alternatif:** RViz'den "2D Pose Estimate", global lokalizasyon (parçacıkları tüm haritaya yay).
- **Neden:** robotlar her zaman dağıtım merkezinden başlıyor. Kampüs x = 0'a göre simetrik; global lokalizasyonda filtre yanlış aynaya yakınsayabilir.

### K7. Odometri: EKF, IMU'dan sadece açısal hız
- **Seçilen:** robot_localization EKF, teker odometrisinden ileri/yanal hız + IMU'dan yaw hızı → `<ns>/odom → <ns>/base_footprint`.
- **Neden:** heavy skid-steer; teker odometrisinin yaw'ı dönüşlerde kayma yüzünden güvenilmez.

### K8. Haritalama: teleop yerine Nav2 ile otomatik tur
- **Seçilen:** `mapping_tour`, iki robotu sabit ara noktalarda Nav2 `follow_waypoints` ile aynı anda sürer; reddedilen hedefi 3 kez yeniden dener.
- **Alternatif:** teleop, otomatik keşif (`explore_lite`).
- **Neden:** teleop'ta robotlar binalara sürtündü; tekerlek kayması SLAM haritasını kalıcı kaydırdı (ölçüldü: RMSE 3.7–11 m). Otomatik tur tekrarlanabilir, deneyleri karşılaştırılabilir yapıyor. Keşif algoritması takım planında yok.

### K9. Tur noktaları dünya planından otomatik (`make_tour`)
- **Seçilen:** robot başına ulaşılabilir alan (gövde genişliğiyle), engellerden ≥ 1.5 m adaylar, LiDAR menzilinden yüzeylerin %90'ını gören en az nokta (açgözlü küme örtüsü), jeodezik sıralama.
- **Alternatif:** elle seçilmiş noktalar (`config/mapping_tour.yaml`).
- **Neden:** dünya değişince (Görev 1'in gerçek ölçekli dünyası) noktaları elle yeniden seçmek gerekmiyor. Bahçe kendiliğinden agile'a düşüyor. Sonuç elle seçilen turla aynı seviyede (0 kaçırılan nokta).

### K10. Teslimat haritası heavy ile, bahçe agile ile
- **Seçilen (öneri, ekip onayı bekliyor):** kampüsü heavy (20 m LiDAR) haritalasın, 0.70 m kapılı bahçeyi agile tamamlasın.
- **Alternatif:** iki robot eşit pay, plandan üretilen harita.
- **Neden:** heavy'nin haritası tutarlı biçimde daha doğru (IoU 0.76, kayma 4–10 cm). agile'ınki (12 m LiDAR) doğu yarıda ~1 m kayıyor. Harita kalitesi lokalizasyonu doğrudan belirliyor: agile'ın AMCL hatası SLAM haritasında 0.65 m, kusursuz haritada 0.31 m.
- **Açık soru (hoca / ekip):** teslimatta plandan üretilen harita kullanılabilir mi? Önerimiz: resmî harita SLAM'den, plan haritası sadece referans.

### K11. SLAM parametreleri değiştirilmedi (eski dünya; yeni dünyada K14 ile güncellendi)
- **Seçilen:** varsayılan `slam_toolbox.yaml`.
- **Neden:** agile için arama penceresi, tarama sıklığı ve döngü kapatma ayarlarıyla 5 deney yapıldı. Koşudan koşuya değişkenlik (~0.3 m) parametre etkisinden büyük çıktı; hiçbir ayar tekrarlanabilir iyileşme vermedi.

### K12. Ölçüm: Gazebo gerçek pozu ve toleranslı IoU
- **Seçilen:** robot modeline Gazebo `OdometryPublisher` (gerçek poz, `map` çerçevesinde); tahmin TF'ten **aynı zaman damgasında** okunuyor. Harita, `campus_layout.yaml`'dan aynı ızgaraya boyanan engel dış çizgileriyle karşılaştırılıyor: IoU = TP / (TP + FP + FN), τ = 0.15 m tolerans.
- **Alternatif:** düz (hücre hücre) IoU, harita kaymasını gözle değerlendirmek.
- **Neden:** düz IoU tek hücrelik (5 cm) kaymada ~0'a düşüyor. Toleranslı tanım görüntü bölütlemedeki sınır F-skoruna benzer (Csurka vd. 2013); projeye özgü, standart bir SLAM metriği değil. Kayma ayrıca `mean_d` ile metre cinsinden veriliyor.

### K13. AMCL `max_beams` 60 → 360 (heavy'nin batı yolunda kaybolması)
- **Seçilen:** AMCL'in her güncellemede kullandığı ışın sayısı 360 (heavy'nin 720 ışınının her ikincisi, agile'ın 360 ışınının hepsi). Diğer AMCL ayarları Nav2 varsayılanında kaldı.
- **Alternatifler:** GNSS'i konum tahminine katmak (navsat_transform + EKF), kurtarma parçacıkları (`recovery_alpha_*`), odometri gürültüsünü büyütmek (`alpha1`, `alpha3`), ölçüm modelini sıkılaştırmak (`z_hit` ↑, `z_rand` ↓), 720 ışın. Hepsi Görev 1'in önerileriydi (`gorev1_ekibe_notlar.md`).
- **Neden:** Görev 1'in ölçümü doğru teşhisti: batı yolunda 720 ışından ~45'i 20 m içinde bir şeye çarpıyor, 60 ışınla AMCL'e 3–6 ölçüm kalıyor. `z_rand` 0.5 olduğu için bu birkaç ışının da ağırlığı düşük; parçacıklar yolun boyu yönünde dağılıp yanlış yere yakınsıyordu. Aynı kayıtlı sürüş üzerinde (PROGRESS 2026-12-18) 360 ışın hatayı 39 m'den 0.30 m'ye indirdi, işlemci yükünü değiştirmedi (%5.5 → %5.6). 720 ışın aynı doğrulukta, biraz daha pahalı. Kurtarma parçacıkları tek başına kötüleştirdi (yanlış yerlere rastgele parçacık), odometri gürültüsü işe yaramadı (Görev 1'in ölçtüğü gibi odometri zaten doğru). GNSS'e gerek kalmadı; ayrıca gerçek kampüste binaların yanında GNSS hatası 0.5 m'den çok büyük olabilir, o yüzden ek bir ölçüm kaynağı olarak tasarıma girmedi.
- **Kaynak:** likelihood field ölçüm modeli ve ışınların bağımsız varsayılması (ışın sayısı arttıkça olabilirlik keskinleşir): Thrun vd., *Probabilistic Robotics*, §6.4; Augmented MCL: §8.3.5.

### K14. SLAM tarama eşleştirmesinde odometri cezası güçlendirildi (agile'ın açık yollardaki kayması)
- **Seçilen:** `slam_toolbox.yaml` `angle_variance_penalty` 1.0 → 0.3, `distance_variance_penalty` 0.5 → 0.1 (iki robot için).
- **Neden önemli:** gerçek ölçekli kampüste agile'ın SLAM hatası odometrisinden kötüydü (canlı koşu 5.3 m; kayıtlı sürüşte SLAM 0.68 m, sadece odometri 0.34 m). Yani tarama eşleştirmesi (scan matching) konumu düzeltmek yerine bozuyordu.
- **Teşhis:** agile'ın 12 m LiDAR'ı açık yollarda ışınlarının sadece ~%9'uyla bir şeye çarpıyor (heavy'de %52). Az nokta, özellikle yol boyunca (along-track) zayıf kısıt demek: eşleştirici yol boyunca birçok konumu neredeyse aynı iyi buluyor ve odometrinin doğru tahmininden uzaklaşıyor. Hatanın büyük kısmı yol boyu bileşeninde (0.52 m; odometride 0.24 m).
- **Mekanizma:** Karto eşleştiricisi her aday pozun skorunu odometri tahminine uzaklığına göre cezalandırıyor: skor × max(1 − 0.2·d²/σ²_d, min_ceza), açı için de aynısı (slam_toolbox `Mapper.cpp`, `ScanMatcher::CorrelateScan`). σ² küçülünce odometriden uzak adaylar daha çok cezalanıyor; bilgi az olduğunda odometri baskın kalıyor, bilgi çok olduğunda (bina köşesi) tarama yine düzeltiyor.
- **Ölçüm (aynı kayıtlı sürüş, `heavy_run` / `agile_run`, PROGRESS 2026-12-19):**

| Ayar (mesafe / açı) | agile RMSE | agile IoU | heavy RMSE | heavy IoU |
|---|---|---|---|---|
| 0.5 / 1.0 (eski) | 0.68 m | 0.27 | 0.21 m | 0.67 |
| sadece odometri | 0.34 m | 0.51 | 0.33 m | 0.59 |
| 0.5 / 0.3 | 0.38 m | 0.53 | | |
| 0.1 / 1.0 | 1.11 m | 0.19 | | |
| 0.2 / 0.5 | 0.26 m | 0.58 | 0.20 m | 0.68 |
| **0.1 / 0.3 (seçilen)** | **0.16 m** | **0.79** | 0.23 m | 0.65 |
| 0.05 / 0.15 | 0.71 m | 0.22 | | |
| 2.0 / 3.0 (zayıf ceza) | 14.5 m | 0.07 | | |

- **heavy'nin meydan geçişi (ayrı kayıt):** eski 0.50 m / IoU 0.52 → seçilen 0.15 m / IoU 0.76; sadece odometri 0.47 m. Canlı koşuda heavy hâlâ ~1 m kayıyor; CPU değil (canlı verinin çevrimdışı oynatılması da kayıyor), nedeni bulunamadı (PROGRESS 2026-12-20, sorun 19).
- **heavy'nin tam turu (60 nokta, 90 dk, kayıtlı sürüş, 2026-12-20):** seçilen 0.20 m / IoU 0.73; eski 0.28 m / IoU 0.55. Daha seçici döngü kapatma heavy'de 0.15 m / 0.81 verdi ama agile'da kötüleştirdi (0.16 → 0.19 m), eklenmedi.
- **Alternatifler (denendi, işe yaramadı):** `use_scan_barycenter` kapalı (0.63 m), küçük arama penceresi (0.66 m), büyük tarama tamponu (3.1 m), seyrek tarama (`minimum_travel_distance` 1 m: 3.0 m). Sadece odometriyle haritalamak (0.34 m) döngü kapatmayı da kapatıyor.
- **Sınırlar:** etki tek yönlü değil (0.05 / 0.15 yine kötü), yani bu değer bu dünya ve bu sensörler için ayarlandı. Çevrimdışı oynatma deterministik: aynı kayıt aynı sonucu veriyor (tekrar 0.68 / 0.68 m), farklı oynatma hızı da sonucu değiştirmedi. Canlı koşudaki doğrulama PROGRESS'te.
- **Önceki karar K11'in güncellemesi:** eski şematik dünyada parametre etkisi koşudan koşuya değişkenlikten küçüktü; gerçek ölçekli dünyanın açık alanlarında öyle değil.

### K15. Haritalama turu: ulaşılamayan nokta atlanır, tur başlangıçta biter
- **Seçilen:** `mapping_tour` bir noktayı 3 denemede geçemezse atlayıp sonrakine geçiyor (önceden tur tamamen bitiyordu); `return_home` (varsayılan açık) ile robot turu kendi spawn pozunda bitiriyor.
- **Neden:** (1) canlı koşuda heavy 45. noktada duvar dibinde ~1000 s takıldı, kalan 15 nokta hiç gezilmedi. (2) Döngü kapatma (loop closure) sadece robot daha önce gördüğü bir yeri tekrar görünce birikmiş kaymayı düzeltebiliyor; tek yönlü uzun turda heavy'nin kayması 1 m'ye birikti ve kaldı. Aynı yoldan geri dönen kayıtlı sürüşte hata sonda 0.12 m'ye indi.
- **Kaynak:** poz grafiği SLAM ve döngü kapatma: Thrun vd., *Probabilistic Robotics*, §11 (GraphSLAM); slam_toolbox: Macenski & Jambrecic, "SLAM Toolbox", JOSS 2021.

## 3. Önerilen KPI'lar (ekip onayı bekliyor)

| KPI | Hedef | heavy | agile | Hedefin gerekçesi |
|---|---|---|---|---|
| Lokalizasyon hatası (AMCL, RMSE) | ≤ 0.3 m | eski dünya 0.21 m ✓; yeni dünya 0.31 m; **yayalı senaryo 0.30 / 0.32 m** (sınırda) | eski 0.65 m ✗; yeni dünya 0.28 m ✓; **yayalı senaryo 0.29 m ✓ / 0.48 m ✗** (kafe bahçesi) | 0.80 m kapı, agile izi 0.49 m → her yanda 0.155 m pay |
| Harita doğruluğu (IoU, τ = 0.15 m) | ≥ 0.7 | eski dünya 0.76 ✓; yeni dünya kayıtlı tam tur **0.73 ✓**, **canlı 0.28 ✗** (sorun 19) | eski 0.49 ✗; yeni dünya kayıtlı sürüş **0.79 ✓** (K14), canlı 0.19 ✗ | birleşik kayıtlı **0.74 ✓** | |
| SLAM konum hatası (RMSE) | ≤ 0.3 m | yeni dünya kayıtlı tam tur 0.20 m ✓, canlı tek başına 0.98 m ✗ | yeni dünya kayıtlı 0.16 m ✓, canlı 0.72 m ✗ (önce 5.3 m) | AMCL'den gevşek: haritalama tek seferlik |
| Harita paylaşım gecikmesi | ≤ 2 s | ~1.5 s ✓ (birleşik) | | |
| Haritalama turu | %100 nokta | eski ✓; yeni dünya 36/61 ✗ | eski ✓; yeni dünya 2/61 ✗ (2. noktaya yol bulamadı, kampüsün batısında dolaştı) | |

## 4. Diğer görevlerin bilmesi gerekenler
- **Görev 1:** batı yolu notunuza cevap K13'te: `max_beams` 360 ile heavy artık kaybolmuyor; GNSS kullanılmadı. Yeni dünya gelince Görev 2 `make_tour` → haritalama → kayıt → IoU yapacak (~1 gün). `campus_layout.yaml`'daki `robots.spawn` ve engel listesi haritalama + doğruluk ölçümünün girdisi; formatı değişirse haber ver.
- **Görev 3:** kayıtlı haritada test için `bringup.launch.py localization:=true [map:=<yaml>]`. Varsayılan harita `campus_delivery_slam/maps/campus.yaml` (şematik dünya, Deney A).
- **Görev 4:** mesafe matrisi için kullanılan `/map` iki modda da aynı konu ve çerçeve.
