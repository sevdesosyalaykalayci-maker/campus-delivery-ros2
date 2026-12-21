# Görev 1'den ekibe notlar

Görev 1 (dünya + robotlar) çalışırken başka görevlerin alanına giren bulgular. Her not: ne
görüldü, nasıl ölçüldü, Görev 1 ne yaptı, sizin için öneri. **Sizin ayar dosyalarınıza
dokunulmadı;** öneriler en fazla tek koşuda denendi, karar sahibinde. Günlük:
[PROGRESS.md](PROGRESS.md).

## 2026-12-21 — GNSS kaldırıldı (herkes; rapor için Görev 2)

Ekip kararıyla GNSS robotlardan ve dünyadan çıkarıldı ([ROBOTLAR.md](ROBOTLAR.md) §3, eski hâller
`legacy/gnss_robots/`). Robotlarda artık 2D LiDAR, IMU ve tekerlek odometrisi var; `/<ns>/gps/fix`
ve `<ns>/gps_link` yok. Hiçbir düğüm kullanmadığı için sizin dosyalarınıza dokunulmadı.

- **Rapor:** taslakta "GNSS is on the robots but not yet fused" cümlesi ve sensör listesi
  güncellenmeli (rapor dalı `final-teslim/rapor-sunum`, Görev 1 değiştirmedi).
- **Test:** 3 duraklı demo GNSS'siz, seed 11 / 4 / 294: 9/9 teslimat; tablo
  [PROGRESS.md](PROGRESS.md) 2026-12-21.

## 2026-12-20 (akşam) — "3 tur" senaryosunun yerleri ve `start:=station` (herkes)

Yeni sunum senaryosu için altı yer ve istasyonun yanında başlama seçeneği eklendi
([KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.8). Varsayılan açılış, harita, eşyalar ve yayalar aynı.

- **Görev 4:** yeni yerlerde `demo: true` var; `delivery_candidates` onları atlıyor (`mobile_depot.py`'de
  bir satır, testinde bir satır), rastgele modlar ve tohumlar aynı. İstasyon: `station`, iki robotun
  `bays` pozu var. Senaryonun istediği üç şey sizin tarafınızda: heavy ağır yükünü kendi teslim edip
  her turda istasyona dönsün; agile kolileri heavy'nin durağında alsın ve heavy ondan önce
  ayrılmasın; tur ve durak sırası sabit kalsın.
- **Görev 2:** `localization.launch.py` artık `start` alıyor; AMCL ilk pozu ve `<ns>/map` TF'i seçilen
  başlangıçtan geliyor. SLAM ve `make_tour` değişmedi.
- **Görev 3:** `bringup.launch.py`'ye `start` argümanı eklendi.

## 2026-12-20 — Yurt koridoru kapısı 1.80 m, artık iki robot da geçiyor (herkes)

agile senaryolarda yurt koridoru kapısında (47.5, −14.6) takılıyordu. Kapı 0.84 m'den **1.80 m**'ye
açıldı ([KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.7). Simde agile 4/4, heavy 4/4 geçti. Konumlar, yayalar
ve bölgeler aynı; dünya ve plan haritası yenilendi, `git pull` + `colcon build` yeterli.

- **Görev 2:** `maps/campus.pgm` yenilendi (yalnız kapının iki direği değişti). Haritalama turuna
  dokunulmadı. Takılma artık senaryoyu kesmemeli; tam senaryo bu kapıyla henüz koşulmadı.
- **Görev 3:** heavy artık koridordan da plan yapıyor (önceden merdivenin etrafından 51 m
  dolaşıyordu). `test_gates.py` ve `speed_zones.yaml` açıklaması buna göre değişti. %35'lik
  `dorm_corridor_gate` yavaş bölgesi duruyor; kapı genişlediği için hızı artırabilir ya da
  bölgeyi kapatabilirsiniz (8 m için agile ~50 s, heavy ~110 s sürüyor).
- **Görev 4:** iki robotun da yemekhane–kafe arası Nav2 mesafesi kısaldı.

## 2026-12-18 (akşam) — Sunum eklentileri: sokak eşyaları, ikinci dar geçit, sepetler, RViz (herkes)

**Dünya** ([KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.7): ekip kararıyla haritada olmayan eşyalar
eklendi: 66 lamba direği, 40 bank, 20 çöp kutusu, 55 çim ağacı ve kütüphanenin batısındaki uzun
merdivenle 1. Erkek Yurdu arasındaki koridorda, 0.84 m kapılı bir çitle **ikinci dar geçit**
(yalnız agile). Eşyalar yol,
patika, durak, yaya rotası ve kapanabilir bölgelerden uzak; yeni dar boşluk açmıyor. Konumlar,
yayalar, bölgeler aynı.

- **Görev 2:** plan haritası (`maps/campus.*`) ve haritalama turu yeniden üretildi (heavy %84.4,
  agile %75.9). Batı yolunda artık yol boyunca lamba direkleri ve banklar var, ama yetmedi: ilk
  denemede heavy aynı yerde yine kayboldu (gerçekte (−59.7, −6.9), AMCL'e göre (−78.8, 33.6));
  GNSS / ışın önerisi (aşağıdaki not) geçerli.
- **Görev 2 ve Görev 3: dar kapılar yarı yarıya geçiliyor** (bilinen sorun 18, KAMPUS_PLANI §6.7).
  agile 0.80 m kafe kapısını da 0.84 m koridor kapısını da 4 denemede 2'şer kez geçti; takıldığında
  kapının ağzında RPP "collision ahead" veriyor. AMCL'in yan hatası (0.15–0.2 m) kapıdaki payla
  (0.155–0.175 m) aynı büyüklükte. Konum doğruluğu (Görev 2) ya da kapıya düz yaklaşma / kapıda
  yavaşlama (Görev 3) bunu çözer; kapıyı daha da açmak heavy'yi de içeri alır.
- **Görev 3:** `pedestrians.yaml` ya da `closures.yaml` değişirse dünyayı yeniden üretin
  (`build_layout.py`, `generate_world.py`, Görev 2'nin iki komutu; KAMPUS_PLANI §7): eşyalar
  onlardan uzak tutuluyor, `test_pedestrians.py` bankları da denetliyor. agile'ın planlayıcısı
  yemekhane tarafından kafe tarafına çitli kapıdan geçebilir; kapıyı kapanabilir bölge yapmak
  isterseniz merkezi (47.51, −14.62).
- **Görev 4:** konum adları ve yerleri aynı; agile için yemekhane ile kafe arasında Nav2
  mesafeleri kısalabilir (çitli kapı).

**Kargo sepetleri** ([ROBOTLAR.md](ROBOTLAR.md) §7): iki robotun üstünde koli dolu sepet. Yalnız
görsel, kütlesi ve çarpışması yok, **hiçbir LiDAR görmüyor** (Gazebo görünürlük bayrağı +
LiDAR maskesi; ölçüldü). Taramalar, SLAM, AMCL ve Nav2 sepetsiz hâlle aynı.

**RViz:** `sim.launch.py` artık `campus_markers.py`'yi de açıyor (`markers:=false` ile kapanır):
`/campus/markers` (durak ve bina adları, yükleme noktaları, dar geçitler, kapanabilir bölgeler),
`/campus/live_markers` (robot etiketleri: model, durum, taşınan koli, sıradaki durak;
`/fleet/robot_status` ve `/<ns>/plan_execution`'dan; yayalar), `/campus/plan_markers`
(`/fleet/plans` numaralı rota). Ortak RViz ayarına
(`campus_delivery_bringup/rviz/campus_delivery.rviz`) bu üç ekran "campus markers" grubu olarak
eklendi ve açılış görünümü bütün kampüsü gösterecek şekilde uzaklaştırıldı; başka ekrana
dokunulmadı. INTERFACES.md'ye bu konular ve `/<ns>/gps/fix` eklendi.

## 2026-12-18 — Yeni robotlar, GNSS ve batı yolunun asıl nedeni (Görev 2 ve Görev 3)

**Robotlar değişti** ([ROBOTLAR.md](ROBOTLAR.md)): heavy Husarion Panther gövdeli (0.81 × 0.85 m,
Nav2 izi 0.87 × 0.91 m), agile Clearpath Jackal gövdeli (0.51 × 0.43 m, iz 0.57 × 0.49 m). Kafe
kapısı 0.80 m. Adlar, konular ve çerçeveler aynı. Sizin dosyalarınızda yalnız ölçüler değişti:
`robots.yaml` (gövde, iz, `robot_radius`), `test_template.py` ve `test_robot_specs.py`'deki beklenen
değerler, `closures.yaml`, `tour_planner.py` ve `interfaces/navigation.md` §7'deki açıklamalar; plan
haritası ve tur yeniden üretildi. Şişirme, hız, AMCL ayarlarına dokunulmadı.

**Yeni: GNSS.** Her robot `/<ns>/gps/fix` (`sensor_msgs/NavSatFix`, `<ns>/gps_link`, 10 Hz, yatayda
0.5 m gürültü) yayınlıyor; dünyanın orijini meydanın merkezi (41.0835749 K, 29.0525287 D). Konum
tahminine bağlamak (navsat_transform + EKF) Görev 2'nin kararı.

**Batı yolu: odometri değil, ışın azlığı.** 2026-12-17'deki "odometri yolu kısa ölçüyor olabilir"
tahmini ölçümle **çürüdü**: düz zeminde iki robotun tekerlek odometrisi gerçek yolla birebir aynı
(oran 1.000); dönüş de kalibre edildi. Buna rağmen Panther'li heavy aynı yerde yine kayboldu. heavy
yolun üzerine konup gerçek tarama haritaya atılan ışınlarla karşılaştırıldı: harita dünyayla
uyuşuyor, ama (−57, 15.5)'te 720 ışından yalnız **45**'i 20 m içinde bir şeye çarpıyor (meydanda
146, depo yolunda 458). `max_beams: 60` ile AMCL'in elinde orada 3–6 işe yarar ölçüm kalıyor.
Görev 2'ye öneri, önem sırasıyla:

1. **GNSS'i katmak** (navsat_transform + ikinci EKF ya da AMCL'e ek): açık alanda tam çözüm.
2. **heavy için çok daha fazla ışın:** `max_beams` 360 ya da 720 (laser modeli ışın başına çalışıyor;
   güncelleme 0.25 m'de bir, işlemci yükü ölçülmeli). 120 ile tek koşuda kısmi iyileşme görülmüştü.
3. Kurtarma parçacıkları (`recovery_alpha_*`): yanlış yakınsamadan dönüş için.

**Görev 3'e: yemekhane durağında yaya ile tıkanma.** heavy `dining_hall` durağına yaklaşırken,
rotası durağın içinden geçen telefona bakan yaya `ped_6` ile ~100 s birbirini tıkadı; kurtarma
hareketleri sırasında 6 temas sayıldı. Yayanın rotası Görev 1'in seçimiydi (durakların yakınında
yaya olsun diye); istenirse rota durağın yanından geçecek şekilde kaydırılabilir. Robot tarafında
kurtarma hareketlerinin yayaya doğru yapılması Nav2 ayarı (Görev 3).

## 2026-12-17 — Kayıtlı haritada lokalizasyon (Görev 2: `amcl.yaml`, Görev 3: kafe kapısı)

**Ne görüldü.** Küçük dünyanın ilk hâlinde (x −80…90) dört uçtan uca koşu (kayıtlı harita +
AMCL, demo senaryosu, 14 yaya, headless, bu dizüstü; ayrıntı
[KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.6):

- **heavy**, her koşuda depodan Rektörlük'e giden batı yolunda, göbekli kavşak çevresinde
  (≈ x −55…−60, y 25…−8) konumunu kaybetti. Gazebo'daki gerçek konum ile AMCL tahmini birlikte
  kaydedildi: ~50 m'lik yolda fark 1 m'den 6 m'ye çıktı, sonra filtre 37–47 m öteye yanlış
  yakınsadı; ardından bütün hedefler düştü. Robot devrilmemişti, yakında yaya yoktu.
- **agile**, iki koşuda 0.70 m'lik kafe bahçesi kapısından geçemedi. Kapı önünde takıldığı
  sırada konum hatası 1–1.5 m idi; agile'ın bu kapıdan sığması için hata ~0.16 m'nin altında olmalı (bilinen sorun 9
  ile aynı tür). 5. ve 6. koşularda kapıdan sorunsuz geçti (kapının 3 m yakınında hata ort. 0.2 m;
  4. koşuda ort. 0.6, en çok 1.7 m), yani koşudan koşuya değişiyor.

**Dünya tarafındaki neden ve Görev 1'in düzeltmesi.** Pencere küçültülürken üreteç kenara değen
duvar ve merdivenleri kırpmak yerine tamamen atıyordu. Batı yolunun yanındaki 3 merdiven ve 1 duvar
(x −63…−84, y 0…48) haritadan da dünyadan da çıkmıştı: (−57, 15) çevresinde 20 m içinde (heavy'nin
LiDAR menzili) dolu hücre geniş dünyada 218, küçük dünyada 67 idi. Düzeltme (aynı gün):

- `build_layout.py` duvar ve merdivenleri pencere kenarında kırpıyor (`clip_line_to_window`).
- Pencere batıya 20 m açıldı: x −100…90 (190 × 180 m). Anderson Hall'un doğu kısmı ve batı
  yolunun yanındaki merdiven ve çitler artık içeride. Aynı noktada 218 dolu hücre (geniş dünyayla
  aynı). Konumlar, yayalar ve bölgeler yerinde kaldı.
- Sonuç (5. koşu): agile 6/6, heavy yine aynı yerde kayboldu (hata 0.6 m'den 7 m'ye, sonra
  43 m'lik sıçrama). Yani dünya tarafı tek başına neden değil.

**Asıl neden ne olabilir.** Gerçek konum kaydına göre heavy o yolda hızlı (~0.7 m/s) giderken AMCL
tahmini gerçek yolun yalnız %83–97'si kadar ilerliyor (10 s'lik dilimler, üç koşu). Yol boyunca
uzanan çit ve merdivenler yana kaymayı düzeltiyor ama ileri-geri konumu sabitlemiyor; tahmin
tekerlek odometrisine kalıyor ve geride düşüyor. heavy skid-steer olduğu için odometrisi yolu kısa
ölçüyor olabilir (bilinen sorun 4). Görev 1 bunu robot aşamasında doğrudan ölçecek.

**Görev 2'ye öneriler** (`src/campus_delivery_slam/config/amcl.yaml`):

1. **Kurtarma parçacıklarını açmak.** `recovery_alpha_slow` ve `recovery_alpha_fast` şu an 0, yani
   filtre yanlış yere yakınsayınca kendi başına geri dönemiyor (heavy'nin 47 m'lik sıçraması
   böyle kaldı). Augmented MCL (Thrun, Probabilistic Robotics, §8.3.5) için ROS AMCL belgesinin
   önerdiği değerler: `recovery_alpha_slow: 0.001`, `recovery_alpha_fast: 0.1`. Risk: birbirine
   benzeyen yerlerde ara sıra sıçrama; uzun bir koşuda denenmeli.
2. **heavy için daha çok ışın.** `max_beams: 60`, heavy'nin 720 ışınlık LiDAR'ından her 12.'sini
   (6°) kullanıyor. Tenha yerlerde engel gören ışın sayısı çok azalıyor; heavy için 120 denenebilir
   (`localization.launch.py` zaten robot başına `laser_max_range` veriyor, aynı yerden verilebilir).
3. **heavy'nin odometri gürültüsü.** heavy skid-steer, dönüşte kayıyor (bilinen sorun 4). `alpha1`
   ve `alpha3` (dönüşten dönme, ilerlemeden ilerleme) heavy için 0.2'den yükseltilirse parçacık
   bulutu kaymayı kapsar. Değer, Görev 2'nin `localization_error` ölçümüyle seçilmeli.

**Denendi (6. koşu, tek koşu, dosya değişmeden):** heavy'de 1 ve 2 birlikte açıldı. heavy batı
yolundan Rektörlük'e teslim etti (gidişte hata 3.9 m'ye çıkıp 0.6 m'ye geri düştü), dönüşte aynı
yolda yine kayboldu (hata 1 → 5 m, sonra 10–15 m): heavy 2/6, agile 6/6. Varsayılan ayarla koşudan
koşuya heavy 1/6 ile 4/6 arasında değiştiği için tek koşuyla kesin değil; yardımcı ama tek başına
çözüm değil. 3. öneri (odometri gürültüsü) yukarıdaki bulguya en çok uyan, henüz denenmedi.

Uyarı: AMCL ayarını çalışırken `ros2 param set` ile değiştirmek parçacık filtresini (0, 0)'dan
yeniden başlatıyor. Ardından `/<robot>/initialpose` gönderilmeli; ilk denemede bu yapılmadı, heavy
kendini 100 m uzakta sandı ve depodan çıkamadı (o koşu sayılmadı).

Ölçüm için Görev 2'nin `localization_error` düğümü yeterli; Görev 1'in kullandığı gerçek konum
kaydı aynı şeyi yapıyor (Gazebo `/world/south_campus/dynamic_pose/info` + AMCL `amcl_pose`).

**Görev 3'e (kafe kapısı).** Kapı 0.70 m, agile'ın Nav2 izi 0.38 m: konum hatası 0.16 m'yi
geçince robot haritada kapı kenarına değiyor ve kapının önünde sıkışıyor (1. ve 4. koşu). AMCL
iyileşmeden de yardımcı olabilecekler: kapıdan ~2 m önce kapıya dik bir ara nokta (robot hizalanıp yavaşlarken AMCL
güncellenir), kapı çevresinde yavaş bölge (`speed_zones.yaml`).

**Kimde:** AMCL ayarı Görev 2 (sude), kapı yaklaşımı Görev 3 (sevde). Dünya tarafı Görev 1'de
kapandı; heavy'nin odometri ölçümü Görev 1'in robot aşamasında. Yeni bulgu olursa bu dosyaya
eklenecek.
