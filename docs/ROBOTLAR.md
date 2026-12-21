# Robotlar: Panther gövdeli heavy, Jackal gövdeli agile (Görev 1)

2026-12-18'de iki robotun kutu gövdeleri, açık kaynak robot tanımlarından alınan gerçek gövdelerle
değişti. Seçim, Görev 1'in dış mekân robot kataloğundan (hava, zemin, yük, kampüs ölçüleri ve
simülasyon hazırlığı ölçütleri) yapıldı:

- **heavy → Husarion Panther gövdesi:** 37 cm arazi lastiği, 14 cm yerden yükseklik, 80–120 kg
  yük, −20 °C, IP54/IP66. Kar ve çamurda tekerlekliler içinde en güçlüsü; bedeli 0.85 m genişlik.
- **agile → Clearpath Jackal gövdesi:** 4 tekerlekli kaykay dönüşü, 20 kg yük, −20 °C, 2 m/s.
  Eski agile'ın sarhoş tekeri (3 cm yerden yükseklik) çim ve taş kaldırımda takılırdı.
- **Sensörler:** 2D LiDAR + IMU (önceki gibi). 2026-12-18'de eklenen GNSS 2026-12-21'de
  kaldırıldı (§3).

![heavy (Panther gövdesi) ve agile (Jackal gövdesi) Gazebo'da](img/robotlar_panther_jackal.jpg)

Robotların adı ve ROS arayüzü değişmedi (`heavy`, `agile`, `/<ns>/cmd_vel`, `/<ns>/odom`,
`/<ns>/scan`, `/<ns>/imu`, çerçeveler `<ns>/...`): Nav2, trafik kuralı, yayalar ve görev atama
aynen çalışıyor. Kutu robotlar `legacy/box_robots/` altında, geri dönüş komutu oradaki README'de.

## 1. Ölçüler

| | heavy (eski kutu) | heavy (Panther) | agile (eski kutu) | agile (Jackal) |
|---|---|---|---|---|
| Gövde, tekerlekler dahil (boy × en) | 1.00 × 0.75 m | 0.81 × 0.85 m | 0.42 × 0.32 m | 0.51 × 0.43 m |
| Nav2 izi (+3 cm her yanda) | 1.06 × 0.81 m | 0.87 × 0.91 m | 0.48 × 0.38 m | 0.57 × 0.49 m |
| Tekerlek | 4 × Ø 30 cm | 4 × Ø 36.5 cm arazi lastiği | 2 × Ø 12 cm + sarhoş teker | 4 × Ø 19.6 cm |
| Yerden yükseklik | 10 cm | 14 cm | 3 cm | 6.4 cm |
| Kütle (yüksüz) | 63 kg | 55 kg | 8 kg | 18.4 kg |
| LiDAR yüksekliği, menzil | 0.68 m, 20 m | 0.51 m, 20 m | 0.26 m, 12 m | 0.29 m, 12 m |
| Kafe bahçesi kapısı | 0.70 m'den geçemez | 0.80 m'den geçemez | 0.70 m, her yanda 0.16 m pay | 0.80 m, her yanda 0.155 m pay |

Panther enine boyundan geniş (tekerlekler gövdenin dışında). Kapı, agile genişlediği için
0.80 m'ye açıldı (ekip kararı); heavy yine sığmıyor. Her durağa iki robot da ulaşıyor (kafe
bahçesine yalnız agile), `build_layout.py` bunu her üretimde `robots.yaml`'daki izlerle denetliyor.

## 2. Nasıl modellendi

Üreticilerin tanımından **yalnız gövde, tekerlek geometrisi ve meshler** alındı; sürüş ve
sensörler bizim makrolarımızla (`urdf/common.xacro`) kaldı:

- `urdf/heavy.urdf.xacro`: Panther'in `base.dae` gövdesi ve WH01 arazi tekerlekleri; aks aralığı,
  tekerlek yerleri, tekerlek yarıçapı ve kütleleri Panther'in tanımından. Gövde çarpışması,
  Panther'in çarpışma meshini saran kutu (hızlı ve yayaların okuyabildiği şekil). Üstte kargo
  sepeti (yalnız görsel, §7) ve önde LiDAR direği.
- `urdf/agile.urdf.xacro`: Jackal'ın gövde, arazi tekerleği ve çamurluk meshleri; ölçüler ve
  kütle Jackal'ın tanımından. Çamurluklar agile'ın rengiyle mavi.
- Sürüş: Gazebo DiffDrive (4 tekerlek, kaykay dönüşü); üreticilerin ros2_control sürüşü alınmadı,
  çünkü hız zinciri (`traffic_manager`, `collision_monitor`) `cmd_vel` → DiffDrive'a bağlı.
- Meshler `meshes/panther/` ve `meshes/jackal/` altında, her birinin yanında kendi lisansı;
  kaynak depo, commit ve neyin değiştiği `meshes/SOURCES.md`'de. Husarion Apache-2.0, Clearpath
  BSD-3-Clause; ikisi de projenin Apache-2.0 lisansıyla uyumlu. Robotlarımız bu firmaların ürünü
  değil, onların onayı da yok; yalnız açık tanımlarının geometrisi kullanıldı.

## 3. GNSS (kaldırıldı, 2026-12-21)

2026-12-18'de iki robota Gazebo `navsat` sensörü (`/<ns>/gps/fix`, `sensor_msgs/NavSatFix`,
çerçeve `<ns>/gps_link`, 10 Hz, yatayda 0.5 m gürültü) ve dünyaya küresel konum
(`<spherical_coordinates>`, Güney Meydan'ın merkezi 41.0835749 K, 29.0525287 D) eklenmişti.
Hiçbir düğüm bu konumu kullanmadı: Görev 2 lokalizasyonu GNSS'siz, AMCL `max_beams` 360 ile
çözdü (`gorev2_kararlar.md` K13). 2026-12-21'de ekip kararıyla robotlardan ve dünyadan çıkarıldı:

- `urdf/common.xacro`: `gnss` makrosu silindi; `heavy.urdf.xacro`, `agile.urdf.xacro`: anten
  (`gps_link`) ve yorumlar.
- `config/bridge_heavy.yaml`, `bridge_agile.yaml`: `/<ns>/gps/fix` köprüsü.
- `scripts/generate_world.py`: NavSat sistemi ve `<spherical_coordinates>`; `south_campus.sdf`
  yeniden üretildi (başka fark yok).
- Kampüs planının enlem/boylam araçları (`data/campus_frame.yaml`, `tools/campus_geo.py`) kaldı:
  onlar haritayı OpenStreetMap'ten çizmek için, robot sensörü değil.

Eski hâller `legacy/gnss_robots/` altında; geri dönüş komutu oradaki README'de. GNSS'siz test
sonuçları: [PROGRESS.md](PROGRESS.md) 2026-12-21.

## 4. Odometri ölçümü ve kalibrasyon

Önceki koşularda heavy'nin batı yolunda konum kaybetmesi için bir olasılık "tekerlek odometrisi
yolu kısa ölçüyor" idi ([gorev1_ekibe_notlar.md](gorev1_ekibe_notlar.md)). Ölçüldü: düz bir test
zemininde robota sabit komut verilip `/<ns>/odom` (tekerlek odometrisi) ile Gazebo'daki gerçek
konum karşılaştırıldı (20 m düz, yerinde 360° dönüş, 180° yay).

| | düz: gerçek / odometri | yerinde dönüş: gerçek / odometri | yay: gerçek / odometri |
|---|---|---|---|
| heavy, kalibrasyondan önce (etkin aks 0.84 m) | 1.000 | 0.839 | 0.832 |
| heavy, sonra (etkin aks 1.00 m) | **1.000** | **0.994** | **0.995** |
| agile, kalibrasyondan önce (etkin aks 0.48 m) | 1.000 | 0.902 | 0.924 |
| agile, sonra (etkin aks 0.53 m) | **1.000** | **1.001** | **1.002** |

- Düz giderken odometri gerçek yolla birebir aynı: **yolu kısa ölçme yok** (en azından düz zeminde
  ve bu robotlarda).
- Kaykay dönüşünde tekerlekler yana kaydığı için robot, geometrik aks aralığına (heavy 0.697 m,
  agile 0.376 m) göre beklenenden yavaş dönüyor. DiffDrive'a verilen etkin aks aralığı ölçümle
  ayarlandı; artık komut, odometri ve gerçek dönüş aynı.

## 5. Uçtan uca deneme

Kayıtlı harita + AMCL, demo senaryosu, 14 yaya, headless, bu dizüstü (2026-12-18):

| Robot | Durak | Hedef (başarılı / toplam) | Yol | Temas | Ramak kala |
|---|---|---|---|---|---|
| agile (Jackal) | **6/6** | 4 / 4 | 314 m | 1 (yaya, 0.03 m) | 3 |
| heavy (Panther) | **5/6** | 4 / 11 | 561 m | 6 (yaya, yemekhane durağında) | 6 |

- agile kafe bahçesine 0.80 m kapıdan kurtarma davranışı olmadan girdi.
- heavy Rektörlük (`engineering`) dışındaki bütün durakları yaptı. Rektörlük'e giden batı yolunda,
  göbekli kavşak çevresinde yine konumunu kaybetti (hata 1 m'den 6.8 m'ye, sonra 19–58 m); AMCL
  ~70 s sonra Rektörlük önünde kendiliğinden toparlandı ve heavy kalan durakları yaptı.
- heavy yemekhane (`dining_hall`) durağına yaklaşırken, rotası durağın içinden geçen telefona bakan
  yaya `ped_6` ile ~100 s birbirini tıkadı; Nav2'nin kurtarma hareketleri sırasında 6 temas
  sayıldı (en derin −0.08 m). Önceki koşularda heavy bu durağa hiç ulaşmamıştı, yani bu durum
  ilk kez görüldü; Panther'e özgü olduğu söylenemez (PROGRESS bilinen sorun 17).
- CSV: [results/2026-12-18_gorev1_panther_jackal_nav_metrics.csv](results/2026-12-18_gorev1_panther_jackal_nav_metrics.csv).

**Batı yolunda konum kaybının nedeni.** Odometri artık doğru ölçüyor (§4), yine de kayıp sürdü.
heavy yolun dört noktasına konup gerçek LiDAR taraması, aynı pozdan plan haritasına atılan
ışınlarla karşılaştırıldı:

| Yer | 720 ışından 20 m içinde bir şeye çarpan | haritayla uyuşan |
|---|---|---|
| batı yolu (−54.5, 22) | 152 | 145 |
| batı yolu (−57, 15.5) | **45** | 41 |
| batı yolu (−59.5, 9.5) | **70** | 68 |
| batı yolu (−60.2, 3) | **71** | 67 |
| depo yolu (−43, 70) | 458 | 429 |
| meydan (0, 0) | 146 | 143 |

![Batı yolunda (−57, 15.5) heavy'nin taraması: 720 ışından yalnız 45'i bir şeye çarpıyor (yeşil: haritayla uyuşan)](img/bati_yolu_lidar_taramasi.png)

Harita dünyayla uyuşuyor; sorun, yerin 2D LiDAR için gerçekten boş olması: geniş asfalt kavşak,
20 m içinde yalnız bir merdiven, bir çit köşesi ve bir bina köşesi. AMCL 720 ışının yalnız 60'ını
kullandığı (`max_beams: 60`) için orada elinde 3–6 işe yarar ölçüm kalıyor. Öneriler Görev 2'ye
([gorev1_ekibe_notlar.md](gorev1_ekibe_notlar.md)): heavy için çok daha fazla ışın ve GNSS'i
konum tahminine katmak. Görev 2 ışın sayısını seçti (360); GNSS kullanılmadı ve 2026-12-21'de
kaldırıldı (§3).

## 6. Ekip dosyalarına etkisi

- **Görev 3:** `robots.yaml` (gövde, iz, `robot_radius`), `test_template.py` (kapı 0.80 m; Panther
  enine boyundan geniş olduğu için "boy ≥ en" varsayımı kaldırıldı), `closures.yaml` ve
  `interfaces/navigation.md` §7'de kapı ve iz ölçüleri. Şişirme, hız ve diğer Nav2 ayarlarına
  dokunulmadı.
- **Görev 2:** plan haritası ve haritalama turu 0.80 m kapı için yeniden üretildi; `robot_specs`
  yeni ölçüleri `robots.yaml`'dan kendiliğinden alıyor, testindeki beklenen değerler güncellendi;
  `tour_planner.py` açıklamasında ölçüler. GNSS 2026-12-21'de kaldırıldı (§3).
- **Görev 4:** değişiklik yok (konum adları ve konumlar aynı).

## 7. Kargo sepetleri (sunum ve video için, 2026-12-18)

![heavy ve agile, üstlerinde koli taşıyan sepetlerle](img/robotlar_sepetli.jpg)

İki robotun üstünde, içinde temsilî kolilerin durduğu birer sepet var (heavy: 0.48 × 0.46 m,
0.26 m yüksek, turuncu kenar, 5 koli; agile: 0.24 × 0.23 m, 0.15 m yüksek, mavi kenar, 3 koli).
Sepet heavy'de LiDAR direğinin arkasında, agile'da LiDAR'ın arkasında. Makro: `urdf/common.xacro` `cargo_basket` ve `parcel`.

**SLAM'i ve navigasyonu etkilemiyor:**

- Sepet ve koliler yalnız görsel: çarpışma şekli ve kütlesi yok (Gazebo bunları gövdeye
  katıyor; Gazebo modelindeki kütle sepetle sepetsiz aynı: heavy 55.25 kg, agile 18.68 kg,
  sensörler dahil).
- Sepetler LiDAR düzleminden yüksek (heavy'de 0.61 m, LiDAR 0.51 m; agile'da 0.45 m, LiDAR
  0.29 m). Gazebo'nun LiDAR'ı görselleri gördüğü için sepetin görsellerine bir görünürlük bayrağı
  (`cargo_flag`, 16) konuldu ve iki robotun LiDAR'ı bu bayrağı dışarıda bırakıyor
  (`<visibility_mask>`). Yani hiçbir LiDAR, kendi sepetini de öbür robotunkini de görmüyor;
  taramalar, SLAM, AMCL ve Nav2 sepetsiz hâlle aynı.
- Ölçüldü (2026-12-18, Gazebo): sepet görünseydi arka ışınlar 0.1–0.6 m'de bir şeye çarpardı;
  arka 60°'lik dilimde en yakın ölçüm heavy'de 16.5 m, agile'da 5.7 m (açık alan).
- Gazebo arayüzü, foto kameraları ve RViz (robot_description) sepeti gösteriyor.
- Sepetsiz robot dosyaları: `legacy/no_basket_robots/`.
