# Ekip Planı — 4 kişi, 8 hafta

Genel aşamalar: [ROADMAP.md](../ROADMAP.md) · Sabit arayüzler: [INTERFACES.md](INTERFACES.md)

**Hafta 1 = 8 Aralık 2026.** Kilometre taşı (KT) demoları her haftanın son iş günü yapılır.

| Hafta | Tarih | Demo / KT |
|-------|-------|-----------|
| H1 | 8–14 Ara | **KT0** herkes derliyor, sim açılıyor |
| H2 | 15–21 Ara | **KT1** teleop + harita (iki robot, birleşik /map) |
| H3 | 22–28 Ara | ara demo: harita kaydı, Nav2 parametre taslakları, Nav2 mesafe matrisi |
| H4 | 29 Ara–4 Oca | **KT2** tek robot otonom (kayıtlı haritada hedefe gitme, dar geçit farkı) |
| H5 | 5–11 Oca | ara demo: iki robot otonom + fleet_manager planı |
| H6 | 12–18 Oca | **KT3** uçtan uca teslimat (istek → atama → çok duraklı yürütme) |
| H7 | 19–25 Oca | **KT4** yayalar + kapanan yol + metrik kaydı |
| H8 | 26 Oca–1 Şub | **KT5** rapor + video + sunum |

## Görevler (bir kişi = bir görev)

| Görev | Konu | Paketler | ROADMAP aşamaları |
|-------|------|----------|-------------------|
| **Görev 1** | Dünya + robotlar | `campus_delivery_gazebo`, `campus_delivery_description` | 1, 2, 5.1, 5.4 (senaryo) |
| **Görev 2** | SLAM + lokalizasyon + harita birleştirme | `campus_delivery_slam` (+ EKF) | 1.6, 3.1, 4.2–4.4 |
| **Görev 3** | Nav2 + engelden kaçınma | `campus_delivery_navigation` | 3.2–3.4, 4.5, 5.2–5.5 |
| **Görev 4** | Görev atama + rota | `campus_delivery_tasks`, `campus_delivery_interfaces` | 6, 7, 8, 9 (metrikler) |

`campus_delivery_bringup` ortaktır: launch argümanı ekleyen kişi PR'da diğerlerini etiketler.

---

### Görev 1 — Dünya ve robotlar

| Hafta | İş |
|-------|----|
| H1 | Depoyu klonla, derle (KT0). OSM / Google Earth'ten Güney Kampüs meydanının ölçekli planını çıkar; bina köşe koordinatlarını tabloya geçir |
| H2 | `campus_layout.yaml`'ı gerçek ölçülerle güncelle (binalar, yol genişlikleri, en az 2 dar geçit ≤0.70 m); teleop ile iki robotu sürdür (KT1'e destek) |
| H3 | Gazebo Fuel modelleri: ağaç, bank, çöp kutusu, lamba direği (`generate_world.py`'ye `fuel_models:` bölümü); doku/zemin; dağıtım merkezi modeli |
| H4 | Robot modellerini iyileştir: heavy için gerçekçi gövde + yük kasası, ağırlık/atalet; LiDAR yükseklikleri bankları görüyor mu kontrol (KT2) |
| H5 | Yayalar: Gazebo `<actor>` yörüngeleri (meydanda 6–10 öğrenci); LiDAR'ın actor'ü gördüğünü doğrula, görmüyorsa hareketli silindir modeli + `gz-sim-trajectory-follower` ya da hunav_sim değerlendirmesi |
| H6 | Kapanan yol senaryosu: `scripts/block_path.py` — servis/CLI ile bariyer modelini spawn/remove eder (`ros_gz_sim create` / `/world/south_campus/remove`), `/fleet/blocked_paths` yayınlar (KT3 desteği) |
| H7 | Senaryo dosyaları S1–S6 (yaya yoğunluğu, kapanan yol zamanları) + tek komutla çalıştırma scripti (KT4) |
| H8 | Dünya/robot bölümü raporu, ekran görüntüleri, video çekimi (KT5) |

### Görev 2 — SLAM, lokalizasyon, harita birleştirme

| Hafta | İş |
|-------|----|
| H1 | Derle (KT0); `slam.launch.py` ile iki robotu teleop sürerek `/heavy/map`, `/agile/map`, `/map` kontrolü |
| H2 | SLAM parametre ayarı (menzil, minimum_travel, loop closure); tüm kampüsü haritala, `save_map` + `serialize_map` ile kaydet (**KT1**) |
| H3 | Lokalizasyon modu: kayıtlı haritada `slam_toolbox` localization (ya da `nav2_map_server` + AMCL) — `localization.launch.py`; `map → <ns>/map` statik TF'i kayıtlı harita ile tutarlı hale getir |
| H4 | `robot_localization` EKF: `/<ns>/odom` + `/<ns>/imu` → `/<ns>/odometry/filtered`, `<ns>/odom → <ns>/base_footprint` TF'ini EKF'ye devret (bridge'deki `/tf` satırı kaldırılır) (KT2) |
| H5 | `multirobot_map_merge` (m-explore-ros2, kaynaktan derleme) kur; bizim bilinen-pozlu birleştirici ile karşılaştır (IoU, hizalama hatası, CPU) |
| H6 | Başlangıç pozu bilinmeyen durum için deney (merge'in özellik eşleme modu); harita paylaşımı gecikme ölçümü (KT3) |
| H7 | Metrikler: harita doğruluğu (dünya planından üretilen referans ızgara ile IoU), lokalizasyon hatası (Gazebo ground truth vs `map → base_footprint`) (KT4) |
| H8 | Rapor bölümü + grafikler (KT5) |

### Görev 3 — Nav2 ve engelden kaçınma

| Hafta | İş |
|-------|----|
| H1 | Derle (KT0); `navigation.launch.py robots:=agile` ile tek robotla RViz'den hedef ver |
| H2 | `nav2_template.yaml` + `robots.yaml` ayarı: footprint/inflation; heavy dar geçitten **geçemiyor**, agile **geçiyor** testi (KT1'e destek) |
| H3 | Heavy için `footprint` poligonu (dikdörtgen) + SmacPlanner2D vs SmacHybrid/NavFn karşılaştırması; ilk parametre seti donduruluyor |
| H4 | Kayıtlı haritada tek robot otonom navigasyon, waypoint takibi (**KT2**) |
| H5 | Controller karşılaştırması: RPP vs MPPI (süre, min. engel mesafesi, salınım); `collision_monitor` (yavaşla/dur poligonları, `cmd_vel_nav → cmd_vel_smoothed → collision_monitor → cmd_vel`) |
| H6 | Costmap filtreleri: Keepout (çimler, merdivenler) ve Speed filter (meydanda yavaşla) maske haritaları; iki robot aynı anda otonom (KT3) |
| H7 | Robotlar arası yol verme: diğer robotun pozunu (`/fleet/robot_status`) local costmap'e engel olarak ekleme + dar geçitte öncelik kuralı; yaya ve kapanan yolda yeniden planlama BT ayarı (**KT4**) |
| H8 | Rapor bölümü, RPP/MPPI grafikleri (KT5) |

### Görev 4 — Görev atama ve rota optimizasyonu

| Hafta | İş |
|-------|----|
| H1 | Derle (KT0); `planning.py` + testleri oku, `demo_requests` ile `/fleet/submit_requests` dene |
| H2 | İstek üreticisi (rastgele senaryo, seed'li) + CSV/YAML'dan istek okuma; metrik iskeleti (plan maliyeti, hesap süresi) |
| H3 | Nav2 `ComputePathToPose` ile **robot başına** gerçek mesafe matrisi (`DistanceFn(robot, a, b)`), önbellekli; plan yoksa `inf` → `narrow_only` otomatik |
| H4 | Google OR-Tools CVRP (pickup & delivery + kapasite + zaman/öncelik) çözücüsü; baseline (en ucuz ekleme + yerel arama) ile karşılaştırma (KT2 haftası: çevrimdışı karşılaştırma tablosu) |
| H5 | Sıralı tek-öğe müzayede (SSI auction): her robot teklif = marjinal maliyet; baseline/OR-Tools ile karşılaştırma |
| H6 | Yürütücü: plan → `/<ns>/follow_waypoints` (durakta yükleme/boşaltma bekleme), `/fleet/robot_status` yayını; uçtan uca teslimat (**KT3**) |
| H7 | Dinamik: çalışma sırasında yeni sipariş + kapanan yol → yeniden atama; metrik kaydı (toplam yol, süre, gecikme, başarı oranı) CSV + rosbag (KT4) |
| H8 | (Zaman kalırsa) aktarım noktaları uzantısı; deney tabloları ve rapor (KT5) |

---

## Görevler arası bağımlılıklar

```
Görev 1 (dünya/robot) ──► Görev 2 (SLAM)  ──► Görev 3 (Nav2) ──► Görev 4 (atama yürütme)
       │                        │                   ▲                    ▲
       └── layout.yaml ─────────┴───────────────────┴── locations ───────┘
```

| Kim bekliyor | Neyi | Kimden | Ne zamana | Beklerken ne yapılır |
|--------------|------|--------|-----------|----------------------|
| Görev 2 | gerçek ölçekli dünya | Görev 1 | H2 sonu | şematik dünyada SLAM ayarı |
| Görev 3 | kayıtlı harita + lokalizasyon | Görev 2 | H3 sonu | canlı SLAM `/map` ile çalışma (şu an çalışıyor) |
| Görev 3 | EKF odometrisi | Görev 2 | H4 sonu | Gazebo odometrisi ile |
| Görev 4 | `compute_path_to_pose` çalışan Nav2 | Görev 3 | H3 başı | Öklid mesafe (hazır) |
| Görev 4 | yürütme için kararlı Nav2 | Görev 3 | H5 sonu | tek robotla deneme |
| Görev 3 | yayalar | Görev 1 | H5 sonu | elle eklenen hareketli kutu |
| Görev 4 | kapanan yol bildirimi | Görev 1 | H6 sonu | elle `/fleet/blocked_paths` yayını |
| Herkes | arayüz değişikliği | — | — | önce [INTERFACES.md](INTERFACES.md) PR'ı |

## Git düzeni

- `main`: her zaman derlenir ve `bringup.launch.py gui:=false` açılır. Doğrudan push yok, PR + 1 onay.
- Dallar: `gorev1-dunya/<konu>`, `gorev2-slam/<konu>`, `gorev3-nav/<konu>`, `gorev4-gorev-atama/<konu>` (ör. `gorev3-nav/collision-monitor`).
- Ortak dosyalar (`bringup`, `interfaces`, `INTERFACES.md`, `campus_layout.yaml`): PR'da ilgili kişileri etiketle.
- Her PR: `colcon build` + `colcon test --packages-select <paket>` geçmeli; PR açıklamasında hangi KT'ye katkı olduğu.
- Haftalık: Pazartesi `main`'den dal güncelle, Cuma demo öncesi birleştir; demo sonrası `kt<N>` etiketi (`git tag kt1`).
- `build/ install/ log/` commit'lenmez (`.gitignore` hazır). Büyük dosyalar (rosbag, video) depoya değil paylaşılan klasöre.

## Kilometre taşı kabul kriterleri

| KT | Kabul |
|----|-------|
| KT0 | 4 kişinin bilgisayarında `colcon build` + `colcon test` geçiyor, `bringup.launch.py` açılıyor |
| KT1 | iki robot teleop ile sürülüyor, `/map` tüm meydanı kapsıyor, harita kaydedildi |
| KT2 | bir robot kayıtlı haritada RViz'den verilen 5 hedefe çarpmadan gidiyor; heavy bahçeye plan üretemiyor, agile üretiyor |
| KT3 | 6 istek → fleet_manager → iki robot çok duraklı rotayı tamamlıyor, tüm paketler teslim |
| KT4 | yayalı ve kapanan yollu senaryoda çarpışmasız tamamlanma; metrik CSV'leri üretiliyor |
| KT5 | rapor, 3–5 dk video, sunum |
