# Görev 2 — Haritalama (SLAM), konum belirleme ve harita birleştirme: rapor bölümü taslağı

Taslak, 2026-12-20. Sayılar [PROGRESS.md](PROGRESS.md) ve [gorev2_kararlar.md](gorev2_kararlar.md)'den; ham tablolar `docs/results/` altında.

## 1. Görev ve sistem

İki robot (heavy: Panther gövdeli, 20 m LiDAR, 720 ışın; agile: Jackal gövdeli, 12 m LiDAR, 360 ışın) Güney Kampüs'ün gerçek ölçekli Gazebo modelinde (yaklaşık 190 m × 180 m) çalışıyor. Görev 2'nin üç parçası var:

1. **Haritalama (SLAM):** her robot kendi haritasını `slam_toolbox` (asenkron mod, Karto tarama eşleştirici, Ceres çözücü) ile çıkarır.
2. **Harita birleştirme (map merging):** iki robot haritası, robotların bilinen başlangıç pozlarıyla tek bir `map` çerçevesinde birleştirilir (`map_merger`, kural: dolu > boş > bilinmeyen).
3. **Konum belirleme (localization):** teslimat sırasında kayıtlı harita üzerinde AMCL (`nav2_amcl`), odometri olarak tekerlek + IMU'nun EKF füzyonu (`robot_localization`).

### Çerçeveler (frames)

`map → <ns>/odom → <ns>/base_link → <ns>/lidar_link`. `map → <ns>/odom` dönüşümünü AMCL (ya da SLAM) yayınlar, `<ns>/odom → <ns>/base_link`'i EKF. SLAM modunda her robotun haritası kendi `<ns>/map` çerçevesindedir; bu çerçeve robotun spawn pozunda başlar, yani `map → <ns>/map` sabit ve bilinen bir katı dönüşümdür (spawn yaw'ı 0, sadece öteleme). Birleştirici her birleşik harita hücresinin merkezini bu dönüşümün tersiyle robot haritasına taşır ve oradaki değeri okur (ters eşleme, inverse mapping).

## 2. Yöntem

### 2.1 SLAM: tarama eşleştirme ve odometri cezası

Karto her yeni taramayı önceki taramalara karşı korelatif arama (correlative scan matching) ile eşleştirir: odometrinin önerdiği poz çevresinde bir pencere taranır, her aday poz için taramanın haritaya uyum skoru (response) hesaplanır. Adayın odometriden uzaklaşması cezalandırılır (slam_toolbox `Mapper.cpp`):

    response ← response · max(1 − 0.2·d² / distance_variance_penalty, minimum_distance_penalty)

ve açı için aynısı (`angle_variance_penalty`). Ceza parametresi küçüldükçe odometriden uzak adaylar daha çok cezalanır, yani SLAM odometriye daha çok güvenir.

**Neden değiştirdik (K14):** agile'ın 12 m LiDAR'ı açık yollarda ışınlarının yalnızca ~%9'uyla bir yüzeye çarpıyor. Böyle seyrek bir taramada yol boyunca kaydırılmış bir poz da neredeyse aynı skoru alıyor ve eşleştirici yanlış pozu seçebiliyor. Odometri (EKF) kısa mesafede bundan daha iyi olduğu için ceza güçlendirildi: `distance_variance_penalty` 0.5 → 0.1, `angle_variance_penalty` 1.0 → 0.3. 13 farklı ayar karşılaştırıldı ([K14](gorev2_kararlar.md)).

Kaynak: Olson, "Real-Time Correlative Scan Matching", ICRA 2009; Macenski & Jambrecic, "SLAM Toolbox: SLAM for the dynamic world", JOSS 2021; poz grafiği ve döngü kapatma: Thrun, Burgard, Fox, *Probabilistic Robotics*, 2005, Bölüm 11.

### 2.2 Ölçüm yöntemi

- **Gerçek poz (ground truth):** Gazebo'nun robot pozu `/<ns>/ground_truth/odom` olarak yayınlanıyor; `localization_error` düğümü tahmin edilen pozu (`map → base_link`) bununla karşılaştırıp konum hatası `e_xy`, yol boyu / yana hata ve yön hatası `e_yaw` yazıyor.
- **Harita doğruluğu:** SLAM haritasının dolu hücreleri Gazebo dünyasından üretilen referans yüzeylerle karşılaştırılır; τ = 0.15 m toleranslı IoU, kesinlik (precision), duyarlılık (recall), kapsama. Hedef IoU ≥ 0.7 ([K12](gorev2_kararlar.md)).
- **Tekrar oynatma (replay):** robot gerçek pozla sürülüp tüm sensör verisi (`/scan`, `/odom`, `/imu`, EKF çıktısı, `/tf`, gerçek poz) kaydedilir; `slam_toolbox` aynı kayıt üzerinde farklı ayarlarla çevrimdışı çalıştırılır. Sürüş aynı kaldığı için sonuçlar arasındaki fark yalnızca SLAM ayarından gelir. Gerçek pozla sürmenin nedeni, SLAM hatasının robotun rotasını değiştirip karşılaştırmayı bozmasını önlemek.

### 2.3 Konum belirleme: AMCL ışın sayısı (K13)

AMCL'in ölçüm modeli olasılık alanı (likelihood field) modeli: her ışının uç noktasının haritadaki en yakın engele uzaklığı Gauss olasılığına çevrilir, parçacık ağırlığı ışınların olasılıklarının çarpımıdır (*Probabilistic Robotics* §6.4; MCL: §8.3). AMCL varsayılan olarak 60 ışın kullanır. heavy'nin batı yolunda 720 ışından yalnız ~45'i 20 m içinde bir yüzeye çarpıyor; 60 ışınla seçilen ışınlardan sadece 3–6'sı ölçüm taşıyordu ve AMCL konumu kaybediyordu. `max_beams` 360'a çıkarıldı.

## 3. Sonuçlar

### 3.1 Konum belirleme (AMCL)

| Deney | heavy RMSE | agile RMSE | Not |
|---|---|---|---|
| Batı yolu kayıtlı sürüş, 60 ışın | 39 m (kayboldu) | – | |
| Aynı kayıt, 360 ışın | 0.30 m (en çok 0.81 m) | – | K13 |
| **Yayalı sunum senaryosu, 1. koşu** (6 kargo isteği, meydan 60.–300. s arası kapalı) | **0.30 m** (en çok 0.67 m), yön 1.1° | **0.29 m** (en çok 1.42 m), yön 1.7° | hedef ≤ 0.3 m: sınırda ✓ |
| **Yayalı sunum senaryosu, 2. koşu** | **0.32 m** (en çok 1.74 m) | **0.48 m** (en çok 1.71 m) | agile kafe bahçesinde ~2 dk 1 m'nin üstünde ✗ |

Yürüyen yayalar LiDAR'da görünüyor ama AMCL'i bozmuyor: olasılık alanı modeli haritada olmayan engellere çarpan ışınları "rastgele ölçüm" terimiyle düşük ağırlıkla karşılıyor.

### 3.2 Haritalama (SLAM), kayıtlı sürüşler

| Kayıt | Eski ayar (0.5 / 1.0) | Yeni ayar (0.1 / 0.3, K14) |
|---|---|---|
| agile, doğu kampüs (14 nokta) | 0.68 m, IoU 0.27 | **0.16 m, IoU 0.79** |
| heavy, Güney Meydan geçişi (26 dk) | 0.50 m, IoU 0.52 | **0.15 m, IoU 0.76** |
| heavy, tam tur (60 nokta, 90 dk) | 0.28 m, IoU 0.55 | **0.20 m, IoU 0.73** |
| **Birleşik harita** (heavy tam tur + agile doğu) | – | **IoU 0.74** (batı 0.72, doğu 0.83), duvara ortalama uzaklık 0.12 m |

Birleşik harita görseli: [results/2026-12-20_gorev2_birlesik_slam_haritasi.png](results/2026-12-20_gorev2_birlesik_slam_haritasi.png). Kapsama %38: kampüsün güneydoğusu gezilmedi (agile'ın oradaki kaydında SLAM 2.3 m kaydı, haritaya eklenmedi).

### 3.3 Canlı haritalama ve açık sorun

Robot SLAM haritasıyla kendi kendine gezerken (canlı) SLAM hatası ~1 m'ye çıkıyor (heavy tek başına, 37 dk: RMSE 0.98 m, IoU 0.28). Aynı turun gerçek pozla sürülen kaydında hata 0.20 m. İşlemci yükü neden değil: canlı koşunun kendi ham verisi çevrimdışı oynatıldığında da SLAM ~1 m kayıyor. O veride 6 farklı ayar denendi, hiçbiri 0.78 m'nin altına inmedi. Kayıtlı ve canlı sürüş arasındaki farkın kaynağı bulunamadı; bu raporda açık sorun olarak bırakılıyor.

**Sonuç olarak teslimat için:** kayıtlı harita olarak kampüs plan haritası (`maps/campus.yaml`) ve üzerinde AMCL kullanılıyor; SLAM haritası doğruluk ölçümü ve harita birleştirme gösterimi için.

### 3.4 Harita paylaşımı

Birleşik `/map` ~1.5 s gecikmeyle güncelleniyor (hedef ≤ 2 s).

## 4. Tartışma

- **Seyrek tarama + açık alan:** gerçek ölçekli kampüste kısa menzilli LiDAR'ın çoğu ışını hiçbir şeye çarpmıyor. Bu durumda tarama eşleştirme yol boyu yönünde belirsizleşiyor; odometriye güveni artırmak (K14) bunu çözdü. Bedeli: odometri yön hatası (EKF'de 15–20 dakikada 0.5–0.8°) uzun turda birikebilir; döngü kapatma bu birikimi düzeltiyor, bu yüzden tur başladığı yerde bitiyor (K15).
- **Ayarın genelliği:** etki tek yönlü değil (0.05 / 0.15 gibi daha güçlü cezalar yine kötü), yani değer bu dünya ve bu sensörler için ayarlandı.
- **Sınırlar:** canlı haritalamadaki ~1 m kayma çözülemedi (3.3). Sunum senaryosunda 6 teslimin 4'ü (1. koşu) ve 5'i (2. koşu) yapıldı; agile iki koşuda da aynı yerde, yurt koridoru kapısında Nav2 "collision ahead" ile takıldı, o sırada konum hatası 0.11–0.15 m idi, yani takılma konum belirlemeden değil (Görev 3, dar kapı). agile'ın kafe bahçesindeki (çitle çevrili, az yüzey) AMCL hatası 2. koşuda geçici olarak 1.2 m'ye çıktı; bu bölge için GNSS ile düzeltme ya da bahçeye referans yüzey eklemek açık iş.

## 5. Tekrarlama

```bash
# yayalı senaryo + konum hatası
ros2 launch campus_delivery_bringup bringup.launch.py localization:=true
ros2 launch campus_delivery_slam ground_truth.launch.py log_dir:=<klasör>
ros2 launch campus_delivery_navigation scenario.launch.py
# robot robot canlı haritalama
SEQUENTIAL=1 SEQ_ROBOTS=heavy src/campus_delivery_slam/scripts/run_slam_experiment.sh <ad>
```
