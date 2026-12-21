# Yol Haritası — Boğaziçi Güney Kampüs'te İş Birlikli Çok Robotlu Kargo Teslimatı

**Altyapı:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic (gz-sim 8) · Nav2 · SLAM Toolbox · Python

Ekip görev dağılımı ve 8 haftalık takvim: [docs/TEAM_PLAN.md](docs/TEAM_PLAN.md) · Sabit arayüzler (topic/TF/servis): [docs/INTERFACES.md](docs/INTERFACES.md)

Durum işaretleri: ✅ bitti · 🟡 devam ediyor · ⬜ başlanmadı

---

## Genel mimari

```
                 ┌──────────────────────────────────────────┐
  Kargo istekleri│  fleet_manager (Python)                   │
  ─────────────▶ │   • task_allocator  (hangi robot?)        │
  (srv / topic)  │   • route_optimizer (hangi sırayla?)      │
                 │   • maliyet = Nav2 ComputePathToPose      │
                 └───────┬──────────────────────┬───────────┘
                         │ NavigateThroughPoses │
             ┌───────────▼─────────┐  ┌─────────▼───────────┐
             │ /heavy  (Nav2+SLAM) │  │ /agile  (Nav2+SLAM) │
             │ büyük, 4 tekerlek   │  │ küçük, diferansiyel │
             └───────────┬─────────┘  └─────────┬───────────┘
                         │   /heavy/map    /agile/map
                         └──────► map_merge ◄────┘ ─▶ /map (ortak harita)
                                     │
                         Gazebo Harmonic: Güney Kampüs dünyası + yayalar
```

- Her robotun kendi namespace'i var (`/heavy`, `/agile`). Tek ortak TF ağacı (`/tf`), çerçeveler önekli:
  `map → heavy/map → heavy/odom → heavy/base_footprint` (agile için aynı). Ayrıntı: docs/INTERFACES.md.
- Gazebo ↔ ROS köprüsü `ros_gz_bridge` ile, robot başına ayrı YAML.

---

## Aşama 0 — Ortam ve proje altyapısı (Hafta 1)

| # | İş | Durum |
|---|----|-------|
| 0.1 | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, ros_gz, xacro | ✅ kurulu |
| 0.2 | Nav2 + SLAM Toolbox + yardımcı paketleri kur → `setup/install_deps.sh` (sudo ister) | ✅ kuruldu |
| 0.3 | NVIDIA sürücüsü (RTX 3050 var ama sürücü yok; Gazebo + LiDAR çok daha akıcı çalışır) | ⬜ önerilir |
| 0.4 | Workspace iskeleti: `campus_delivery_{interfaces,description,gazebo,tasks}` | ✅ |
| 0.5 | Git deposu + GitHub (ekip çalışması için), `.gitignore` (build/install/log) | ⬜ |

**Çıktı:** `colcon build` hatasız geçiyor.

## Aşama 1 — Robot modelleri (Hafta 1–2)

| # | İş | Durum |
|---|----|-------|
| 1.1 | **Heavy** robot: Husarion Panther gövdesi ve arazi tekerlekleri, 0.81×0.85 m, 4 tekerlek (skid-steer), 55 kg, kapasite 50 kg, max 0.8 m/s | ✅ Panther gövdeli ([ROBOTLAR.md](docs/ROBOTLAR.md), 2026-12-18; ilk sürüm 1.0×0.75 m kutu) |
| 1.2 | **Agile** robot: Clearpath Jackal gövdesi, 0.51×0.43 m, 4 tekerlek (skid-steer), 18 kg, kapasite 8–20 kg, max 1.2 m/s | ✅ Jackal gövdeli ([ROBOTLAR.md](docs/ROBOTLAR.md), 2026-12-18; ilk sürüm sarhoş tekerli 0.42×0.32 m) |
| 1.3 | Sensörler: 2D LiDAR (`gpu_lidar`), IMU, tekerlek enkoderleri (joint_state + diff-drive odometrisi) | ✅ (2026-12-18'de eklenen GNSS kullanılmadı, 2026-12-21'de kaldırıldı: [ROBOTLAR.md](docs/ROBOTLAR.md) §3) |
| 1.4 | `ros_gz_bridge` ile `/<ns>/scan`, `/<ns>/imu`, `/<ns>/odom`, `/<ns>/tf`, `/<ns>/cmd_vel`, `/clock` | ✅ |
| 1.4b | Sunum için robotların üstünde koli taşıyan kargo sepetleri (yalnız görsel, LiDAR'lar görmüyor) ve RViz işaretleri (durak adları, dar geçitler, robot etiketleri, yayalar, planlar) | ✅ 2026-12-18 ([ROBOTLAR.md](docs/ROBOTLAR.md) §7, `campus_markers.py`) |
| 1.5 | Teleop ile iki robotu ayrı ayrı sürüp RViz'de lazer + TF kontrolü | ⬜ |
| 1.6 | (İsteğe bağlı) robot_localization EKF: tekerlek odometrisi + IMU füzyonu | ⬜ |

**Çıktı:** İki robot aynı dünyada doğuyor, sensör verileri namespace'li topiclerde.

## Aşama 2 — Güney Kampüs dünyası (Hafta 2–3)

| # | İş | Durum |
|---|----|-------|
| 2.1 | Şematik ilk dünya: meydan, binalar, yollar, dar geçit, dağıtım merkezi | ✅ ilk sürüm |
| 2.2 | Gerçek yerleşimi oturt: OpenStreetMap / Google Earth'ten ölçekli plan → bina konumları (Kuzey/Güney Kampüs meydanı, Kare Blok, Albert Long Hall, Kütüphane, Yemekhane, M Blok vb.) | 🟡 gerçek ölçekli dünya, ekip kararıyla Güney Meydan çevresine küçültüldü; ekip dosyaları taşındı ([KAMPUS_PLANI.md](docs/KAMPUS_PLANI.md) §6, §6.5, §6.6); kalan: dar çit boşlukları ([PROGRESS.md](docs/PROGRESS.md) bilinen sorun 14) |
| 2.3 | Statik engeller: banklar, ağaçlar, duvarlar, saksılar | ✅ haritadan duvar, çit, merdiven, 29 ağaç; 2026-12-18'de uydurma 66 lamba direği, 40 bank, 20 çöp kutusu, 55 çim ağacı ([KAMPUS_PLANI.md](docs/KAMPUS_PLANI.md) §6.7) |
| 2.4 | Teslimat noktaları (≥6) + dağıtım merkezi → `campus_layout.yaml` (`locations`) tek kaynak | ✅ ilk sürüm |
| 2.5 | Dar geçitler (≤0.7 m): sadece agile robotun sığacağı en az 2 kısa yol | ⚠️ 1 tane: kafe bahçesi kapısı 0.80 m (agile Jackal olunca 0.70 m'den açıldı). İkincisi, uzun merdivenle 1. Erkek Yurdu arasındaki koridor kapısı, 0.84 m idi; agile orada takıldığı için 2026-12-20'de 1.80 m'ye açıldı, artık iki robot da geçiyor ([KAMPUS_PLANI.md](docs/KAMPUS_PLANI.md) §6.7) |
| 2.6 | Yollar farklı genişlikte; kapanabilir yol (bariyer modeli, servis ile ekle/kaldır) | ✅ yol genişlikleri OSM türünden (1.2–6 m); kapanabilir yol Görev 3'ün `closure_manager`'ı ile (Gazebo'da turuncu çit, `/fleet/blocked_paths`, PR #8) |

**Çıktı:** `ros2 launch campus_delivery_gazebo sim.launch.py` ile kampüs + 2 robot açılıyor.

## Aşama 3 — Tek robot SLAM + Nav2 (Hafta 3–4)

| # | İş | Durum |
|---|----|-------|
| 3.1 | SLAM Toolbox (online async) ile heavy robotla harita çıkar, `.yaml/.pgm` kaydet | ⬜ |
| 3.2 | Nav2 parametreleri robot bazında: footprint, hız/ivme sınırları, inflation, controller (heavy: RPP / MPPI, agile: MPPI/DWB) | ⬜ |
| 3.3 | Tek robotla hedefe gitme, waypoint takibi | ⬜ |
| 3.4 | Footprint farkı testi: heavy dar geçidi planlayamıyor, agile planlayabiliyor | ⬜ |

## Aşama 4 — Çoklu robot: namespace, SLAM, harita paylaşımı (Hafta 4–6)

| # | İş | Durum |
|---|----|-------|
| 4.1 | İki robot için namespace'li Nav2 + SLAM Toolbox launch'ı (`bringup.launch.py robot:=heavy`) | ⬜ |
| 4.2 | Harita birleştirme: `multirobot_map_merge` (m-explore-ros2, kaynaktan derleme) — başlangıç pozları biliniyorsa doğrudan, bilinmiyorsa özellik eşleme | ⬜ |
| 4.3 | Alternatif/yedek: başlangıç pozları bilinen basit kendi `map_merger` düğümümüz (OccupancyGrid hizalayıp birleştirme) | ⬜ |
| 4.4 | Birleşik haritada lokalizasyon (AMCL / SLAM Toolbox localization mode) | ⬜ |
| 4.5 | Robotlar arası paylaşım: her robot pozunu/durumunu (`RobotStatus`) yayınlıyor; diğer robot costmap'inde görünüyor | ⬜ |

**Çıktı:** İki robot keşif yapıp tek ortak harita üretiyor; ikisi de bu haritada kendi yerini biliyor.

## Aşama 5 — Dinamik engeller (yayalar) ve yeniden planlama (Hafta 6–7)

| # | İş | Durum |
|---|----|-------|
| 5.1 | Yürüyen öğrenciler: Gazebo `<actor>` (yörüngeli) ya da hareketli silindir modelleri | ✅ yürüme animasyonlu Gazebo insanları, 14 yaya ([KAMPUS_PLANI.md](docs/KAMPUS_PLANI.md) §6.6) |
| 5.2 | LiDAR'ın yayaları gördüğünü doğrula; costmap obstacle/voxel layer ayarı | 🟡 iki LiDAR da insanları görüyor (2026-12-17 ölçümü); costmap ayarı Görev 3 |
| 5.3 | Nav2 `collision_monitor` (yavaşla/dur bölgeleri) | ⬜ |
| 5.4 | Kapanan yol senaryosu: bariyer düşünce global planın yeniden hesaplanması (replanning BT) | ⬜ |
| 5.5 | Robot-robot karşılaşması: dar geçitte öncelik / bekleme kuralı | ⬜ |

## Aşama 6 — Görev atama (Hafta 7–8)

| # | İş | Durum |
|---|----|-------|
| 6.1 | Arayüzler: `CargoRequest`, `RobotStatus`, `DeliveryPlan`, `SubmitCargoRequests.srv` | ✅ ilk sürüm |
| 6.2 | Uygunluk kuralları: ağırlık ≤ kapasite, varış noktası dar geçit gerektiriyorsa sadece agile | ✅ çekirdek |
| 6.3 | Maliyet fonksiyonu: mesafe/hız (süre) + öncelik cezası + yük | ✅ çekirdek (Öklid) |
| 6.4 | Algoritma: açgözlü en ucuz ekleme (baseline) → sıralı müzayede / CBBA-lite | 🟡 baseline hazır |
| 6.5 | Gerçek maliyet: Öklid yerine Nav2 `ComputePathToPose` yol uzunluğu matrisi | ⬜ |
| 6.6 | `fleet_manager` ROS düğümü: istekleri al, planla, robotlara gönder, durum takibi | ⬜ |

## Aşama 7 — Çok duraklı rota optimizasyonu (Hafta 8–9)

| # | İş | Durum |
|---|----|-------|
| 7.1 | Problem: kapasiteli, alma-bırakma (pickup & delivery) öncelikli araç rotalama (CVRP-PD) | ✅ tanımlı |
| 7.2 | Heuristik: en ucuz ekleme + 2-opt / or-opt iyileştirme (kapasite + "önce al sonra bırak" kısıtı) | 🟡 ekleme hazır |
| 7.3 | Karşılaştırma: Google OR-Tools (`pip install ortools`) ile optimal/yakın-optimal çözüm | ⬜ |
| 7.4 | Yürütme: `NavigateThroughPoses` / `FollowWaypoints`, her durakta yükleme/boşaltma bekleme süresi | ⬜ |
| 7.5 | Dinamik yeniden planlama: yeni istek geldiğinde veya yol kapandığında planı güncelle | ⬜ |

## Aşama 8 — Uzatma: kargo aktarımı (Hafta 10, zaman kalırsa)

- Buluşma noktaları (ör. meydan kenarı): heavy uzun mesafe + agile "son metre" (dar geçitli binalara).
- Plan içinde aktarım düğümü: iki robotun zaman pencerelerinin eşleşmesi (senkronizasyon).

## Aşama 9 — Değerlendirme, rapor, sunum (Hafta 10–11)

| Metrik | Nasıl ölçülür |
|--------|---------------|
| Toplam yol / toplam süre | odometri + sim zamanı |
| Teslimat başarı oranı | tamamlanan / toplam istek |
| Öncelikli teslim gecikmesi | istek zamanı → teslim zamanı |
| Çarpışma sayısı, yayaya min. mesafe | lazer min. mesafe kaydı |
| Harita doğruluğu | birleşik harita vs. dünya planı (IoU) |
| Atama kalitesi | baseline vs müzayede vs OR-Tools |

Senaryolar: (S1) 6 hafif paket, (S2) karışık ağırlık, (S3) dar geçitli hedefler, (S4) yaya yoğunluğu,
(S5) kapanan yol, (S6) çalışma sırasında yeni istek. `rosbag2` ile kayıt, grafikler, demo videosu.

---

## Haftalık özet

| Hafta | Hedef |
|-------|-------|
| 1 | Aşama 0 + robot modelleri |
| 2–3 | Kampüs dünyası gerçek ölçeklerle |
| 3–4 | Tek robot SLAM + Nav2 |
| 4–6 | Çoklu robot + harita birleştirme |
| 6–7 | Yayalar + yeniden planlama |
| 7–9 | Görev atama + rota optimizasyonu + fleet_manager |
| 10 | (Uzatma) aktarım noktaları |
| 10–11 | Deney, rapor, sunum |

## Paket yapısı

```
campus_delivery_ws/
├── ROADMAP.md, README.md
├── setup/install_deps.sh            # Nav2, SLAM Toolbox vb. kurulum
└── src/
    ├── campus_delivery_interfaces/  # msg/srv tanımları
    ├── campus_delivery_description/ # heavy & agile xacro modelleri
    ├── campus_delivery_gazebo/      # dünya, köprü ayarları, sim launch
    ├── campus_delivery_tasks/       # atama + rota optimizasyonu (Python)
    ├── campus_delivery_navigation/  # (Aşama 3) Nav2 + SLAM parametreleri
    └── campus_delivery_bringup/     # (Aşama 4) her şeyi açan launch
```
