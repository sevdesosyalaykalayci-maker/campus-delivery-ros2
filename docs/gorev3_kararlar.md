# Görev 3 (Nav2 + engelden kaçınma): kararlar ve yapılanlar

Sahibi: sevde. Paket: `campus_delivery_navigation`. Ayrıntılı arayüz: [interfaces/navigation.md](interfaces/navigation.md).
Günlük ve deney sonuçları: [PROGRESS.md](PROGRESS.md). Bu dosya madde madde **ne seçildi, alternatifi neydi, neden** sorusunu
cevaplar; yeni bir karar alınınca buraya bir satır eklenir.

## 1. Yapılanlar (durum)

| # | İş | Durum | PR / dal |
|---|----|-------|----------|
| 0 | Robot başına Nav2, tek şablondan (`nav2_template.yaml` + `robots.yaml`) | ✅ `main` | ilk iskelet |
| 1 | Robotlar birbirini görüyor (`robot_obstacle_scan` → `robots_layer`) | ✅ `main` | PR #2 |
| 2 | Yol verme kuralı (`traffic_manager`) | ✅ `main` | PR #2 |
| 3 | Boyuta göre planlama (dikdörtgen footprint; heavy 0.70 m kapıdan geçemez) | ✅ `main` | PR #2 |
| 4 | Yürüyen öğrenciler (`pedestrian_sim`) + `collision_monitor` | ✅ `main` | PR #2 |
| 5 | Kapanan yollar (`closure_manager` → KeepoutFilter) | ✅ `main` | PR #2 |
| 6 | Çok duraklı yürütme (`plan_executor` → `follow_waypoints`) | ✅ `main` | PR #2 |
| 7 | Metrikler (`nav_metrics` CSV) | ✅ `main` | PR #2 |
| 8 | Kod tamamen İngilizce | ✅ `main` | PR #3 / #4 |
| 9 | Yavaş bölgeler (SpeedFilter) + `SlowNear` + dikkatsiz yayalar | ✅ `main` | PR #4 |
| 10 | Kapanan yolda Gazebo'da fiziksel çit (`closure_mode`) | ✅ `main` | PR #8 |
| 11 | Robot başına yükleme noktası (`bays`) desteği | ✅ `main` | PR #8 |
| 12 | Senaryo çalıştırıcı (`scenario_runner`, `scenario.launch.py`) | ✅ `main` | PR #8 |
| 13 | Büyük küçüğe yol verir, aynı hedef kuralı, dağıtım merkezinde yan yana yükleme (`config/bays.yaml`) | ✅ `main` | PR #13 |
| 14 | Depo modu uyumu: `plan_execution`/`robot_status` sözleşmesi, plan dışı hedeflerde durum, istek göndermeyen senaryo (`depot.yaml`) | ✅ `main` | PR #13 |
| 15 | Kayıtlı harita (AMCL, `localization:=true`) modunda ölçüm | ✅ yapıldı (sonuç PROGRESS 2026-12-11) | — |
| 16 | Hüseyin'in yeni dünyası ve robotlarına göre final düzeltmeleri: planlayıcı sınırı, `robots_scan` takılması, yayaya karşı kurtarma sırası, dar kapılara düz yaklaşma + kapı yavaş bölgeleri (K15–K18) | ⏳ PR | `gorev3-nav/final-duzeltmeler` |
| — | Rapor işleri: RPP/MPPI ve planlayıcı karşılaştırması, metrik grafikleri | ⏸ ertelendi (sevde: sistem birleşince) | — |

## 2. Kararlar

### K1. Robot başına tek şablon
- **Seçilen:** tek `nav2_template.yaml`, robota özel değerler `robots.yaml`'dan launch sırasında yerleştirilir.
- **Alternatif:** her robot için ayrı Nav2 params dosyası.
- **Neden:** iki dosya zamanla birbirinden kopuyor; yeni robot = `robots.yaml`'a bir blok. Şablon testi (`test_template.py`) her robotun parametre dosyasının geçerli olduğunu kontrol ediyor.

### K2. Kontrolcü: Regulated Pure Pursuit (RPP)
- **Seçilen:** iki robotta da RPP.
- **Alternatif:** MPPI, DWB.
- **Neden:** az parametre, CPU'da ucuz (sim yükte controller ~12 Hz'e düşüyordu), yol takibi kararlı; engelden kaçınmayı zaten costmap + yeniden planlama + collision_monitor yapıyor. MPPI ile karşılaştırma rapor için ertelendi.

### K3. Planlayıcı: SmacPlanner2D
- **Seçilen:** `SmacPlanner2D`, `allow_unknown: true`, tolerans 0.125 m.
- **Alternatif:** NavFn, SmacHybrid/Lattice.
- **Neden:** footprint'i (dikdörtgen) planlarken hesaba katıyor, bu yüzden heavy dar kapıdan **plan üretmiyor** (Görev 4 için "yol yok" bilgisi). Hybrid/Lattice diferansiyel ve skid-steer robot için gereksiz pahalı. `allow_unknown` haritalama sırasında gerekli (bilinen sorun 3: kayıtlı haritada kapatılabilir).

### K4. Footprint: dikdörtgen, gövde + 3 cm
- **Seçilen:** poligon footprint (heavy 1.06×0.81 m, agile 0.48×0.38 m); `robot_radius` = çevrel yarıçap (0.67 / 0.31).
- **Güncelleme (Görev 1, 2026-12-18):** robotlar Panther / Jackal gövdeli → footprint heavy 0.87×0.91 m, agile 0.57×0.49 m (`robot_radius` 0.63 / 0.38; agile payı 2026-12-18'de 1 cm'e indi → 0.53×0.45 m, 0.35, bkz. K15); kapılar 0.80 ve 0.84 m. heavy'nin gövdesi (0.81 m) 0.84 m kapıya fiziksel olarak sığardı, planlayıcıyı footprint'in 0.87 m genişliği dışarıda tutuyor (`test_gates.py` denetler).
- **Alternatif:** dairesel `robot_radius`.
- **Neden:** ilk sürümde heavy dairesel (r 0.62) idi; daire 1.24 m genişlik varsayar, gerçek gövde 0.81 m. Dikdörtgen gerçeğe uygun, dar yolları gereksiz kapatmaz ve 0.70 m kapı farkını doğru verir. Inflation: heavy 1.10 m (geniş yolları tercih etsin), agile 0.70 m (dar yollar ucuz kalsın).

### K5. Costmap katmanları
- **Seçilen:** local: `obstacle_layer` (LiDAR) + `robots_layer` + `inflation`; global: `static_layer` (`/map`) + `obstacle_layer` + `robots_layer` + `inflation` + `KeepoutFilter` (+ PR #4'te `SpeedFilter`).
- **Neden:** diğer robot ayrı katmanda çünkü her güncellemede tamamen temizlenebilmeli (eski konumu iz bırakmasın) ama LiDAR'ın gördüğü gerçek engeller silinmemeli.

### K6. Robotların birbirini görmesi: TF'ten sanal tarama
- **Seçilen:** `robot_obstacle_scan`, diğer robotların TF pozundan gövde kutusunu çizen sanal LaserScan (`/<ns>/robots_scan`).
- **Alternatif:** LiDAR yüksekliğini değiştirmek (Görev 1), 3B sensör, sadece paylaşılan poz ile ayrı bir katman eklentisi (C++).
- **Neden:** heavy'nin LiDAR'ı 0.68 m'de, agile ~0.28 m yüksekliğinde, yani heavy agile'ı **göremiyordu** (testte çarptı: maliyet 0, min 0.44 m). Robotlar zaten pozlarını paylaşıyor (görev tanımı: iletişim); Python düğümü + standart ObstacleLayer yeterli, eklenti yazmaya gerek yok. Sonra: maliyet 100, min 1.35 m, çarpışma yok.

### K7. Yol verme kuralı
- **Seçilen:** filo için tek `traffic_manager`, hız zincirine girer (`cmd_vel_nav → cmd_vel_gated`). Önündeki 4 m planlar çakışırsa: zaten yolda olan geçer, değilse `priority` küçük olan (agile) bekler; 20 s'de kilitlenme kırıcı.
- **Alternatif:** merkezi çok robotlu planlama (zaman pencereli), sadece costmap'e güvenmek.
- **Güncelleme (sevde, 2026-12-11):** öncelik ters çevrildi: **heavy bekler, agile geçer** (`priority` heavy 1, agile 2). Ayrıca **aynı hedef** kuralı: iki robot aynı durağa gidiyorsa durağa yakın olan tutar, değilse düşük öncelikli bekler ve roller değişmez. Sebep: demo koşusunda iki robot aynı dağıtım merkezi noktasına gönderildi, kilitlenme kırıcı 20 s'de bir rolleri değiştirdi, ikisi sırayla bekledi; heavy'nin ilk hedefi 97 s sonra düştü.
- **Neden:** sadece costmap ile iki robot dar yerde karşı karşıya kilitleniyordu. Kural basit, açıklanabilir ve Nav2 hedefini iptal etmeden sadece durduruyor. agile bekler çünkü küçük ve çevik, yeniden hızlanması ucuz. `movement_time_allowance` 25 s (> 20 s bekleme) yapıldı ki bekleyen robot "ilerlemiyor" diye hata vermesin.

### K8. Yayalar ve son güvenlik katmanı
- **Seçilen:** yayalar sadece LiDAR ile görülür (Nav2'ye konumları verilmez); `collision_monitor` (`approach`, heavy 1.0 s / agile 0.6 s) hız zincirinin sonunda.
- **Alternatif:** yaya konumlarını doğrudan costmap'e vermek, sosyal navigasyon (HuNavSim).
- **Neden:** gerçek robotta yaya konumu bilinmez; gerçekçi test. Test yayaları `pedestrian_sim` ile ışınlanan silindirler (Görev 1'in `<actor>`'ü gelene kadar). Robotun içinden geçmesinler diye önünde duruyorlar; PR #4'te "dikkatsiz" yayalar da var (robotu fark etmezler, sadece gövdeye girmeden dururlar).

### K9. Kapanan yollar: bildirim + fiziksel çit
- **Seçilen:** `closure_manager` bölgeyi `KeepoutFilter` maskesine yazar; PR #8 ile ayrıca Gazebo'ya turuncu çit koyar. `closure_mode`: `keepout` (sadece bildirim), `physical` (sadece çit: robot kendisi görmeli), `both` (varsayılan).
- **Alternatif:** sadece maske (önceki hali), sadece fiziksel engel.
- **Neden:** görev tanımı "yol geçici olarak kapanır, robot planını günceller" diyor. Maske tek başına "filoya söylendi" senaryosu, çit tek başına "robot kendisi fark eder" senaryosu; ikisini ayrı ölçebilmek rapor için değerli. Çit bir kez oluşturulur, açılınca `set_pose` ile yerin altına alınır (silme servisine gerek yok). Robot/yaya 1 m yakınsa çit konmaz, saniyede bir denenir (kimse kutunun içinde kalmasın).
- **Bilinen sınır:** test yayaları çitleri bilmiyor, kapalı meydanın içinden geçebilir.

### K10. Yavaş bölgeler (PR #4)
- **Seçilen:** `speed_zone_manager` → `SpeedFilter` → `/<ns>/speed_limit` → RPP. Meydan %60, dağıtım merkezi %40, giriş önleri %50; `collision_monitor`'da `SlowNear` (yakında bir şey varsa yarı hız).
- **Neden:** kalabalık alanda daha yavaş gitmek gerçekçi ve güvenli. Ölçülen: dağıtım merkezinde 0.28 m/s, meydanda 0.42 m/s, dışarıda 0.70 m/s.

### K11. Çok duraklı yürütme: `follow_waypoints`
- **Seçilen:** `plan_executor` Görev 4'ün `DeliveryPlan`'ını `/<ns>/follow_waypoints`'e çevirir; aynı yerdeki ardışık duraklar birleşir; `stop_on_failure: true` + başarısız durağı 3 s arayla 3 kez dene, sonra atla. Yeni plan eskisini iptal eder.
- **Alternatif:** `navigate_through_poses` (durakta beklemiyor), her durak için ayrı `navigate_to_pose`.
- **Neden:** durakta bekleme (yükleme) Nav2'de hazır (`WaitAtWaypoint`); hangi durağın kaçtığı sonuçta geliyor, Görev 4 yeniden atayabiliyor.
- **Güncelleme (2026-12-11):** Görev 4'ün hareketli depo modu taşıyıcının turlarını `plan_executor` ile yürütüyor (`executor:=false` ile çalışmaz), `/<ns>/plan_execution` JSON'unu ve `/fleet/robot_status`'u okuyor. Bu ikisi artık sabit sözleşme ([navigation.md §3](interfaces/navigation.md)). `robot_status` artık plan dışı Nav2 hedeflerini de (depo heavy'si, RViz) `NAVIGATING` gösteriyor; önce depo hareket ederken `IDLE` görünüyordu.

### K12. Robot başına yükleme noktası (PR #8)
- **Seçilen:** konumun `bays.<robot>` pozu varsa o kullanılır, yoksa `pose`.
- **Neden:** uçtan uca test 2'de iki robotun ilk durağı aynı noktaydı (dağıtım merkezi), agile heavy'yi bekledi ve ilk denemesi başarısız oldu.
- **Güncelleme (sevde, 2026-12-11):** Görev 3'ün kendi `config/bays.yaml` dosyası eklendi: dağıtım merkezinde heavy (−11.0, −10.2), agile (−8.0, −10.5), küçük büyüğün yanında, 3 m arayla (heavy ilk denemede (−12.0, −10.3)'teydi, bina köşesinde takıldı). `campus_layout.yaml`'da `bays` tanımlanırsa (Görev 1) o geçerli.

### K13. Metrikler
- **Seçilen:** `nav_metrics`, hedef başına bir CSV satırı: süre, sonuç, yol, yeniden planlama, kurtarma, yol verme süresi, en küçük boşluk, çarpışma (< 0.03 m) ve ramak kala (< 0.20 m).
- **Neden:** rapordaki karşılaştırmalar (RPP/MPPI vb.) aynı tabloyla yapılacak. Gerçek gövde Gazebo pozundan değil TF'ten alınıyor; ileride Görev 2'nin gerçek pozu (`/<ns>/ground_truth/odom`) kullanılabilir.

### K14. Tekrarlanabilir senaryo (PR #8)
- **Seçilen:** `scenario_runner` + `config/scenarios/demo.yaml`: sim zamanına göre kargo istekleri ve yol kapatma/açma.
- **Neden:** elle `ros2 topic pub` ile yapılan testler her seferinde farklı zamanda oluyordu; aynı senaryo + `nav_metrics` = karşılaştırılabilir koşu (rapor deneyleri bunun üstüne kurulacak).

### K15. Dar kapılar: düz yaklaşma + yavaş bölge (2026-12-18, bilinen sorun 18)
- **Sorun:** agile 0.80 m kafe kapısını ve 0.84 m koridor kapısını AMCL ile 4 denemede 2'şer kez geçti; kapı ağzında RPP "collision ahead". AMCL'in yan hatası (0.15–0.2 m) kapıdaki pay (0.155–0.175 m) kadar; robot kapıya çapraz geliyordu. (Görev 2'nin PR #20'si, `max_beams` 360, ile kapı çevresinde yan hata ort. 0.05 m; Görev 3'ün sim ölçümleri 60 ışınla yapıldı.)
- **Seçilen:** (1) `plan_executor` her kapı geçişini kapı ekseninde iki pozla (kapının 1.5 m önü ve arkası, ikisi de geçiş yönüne bakar) düz sürdürür: `narrow_only` durağa girerken ve çıkarken, ayrıca düz çizgisi bir kapı çitini kesen bacaklarda (`gates.py`, kapılar `campus_layout.yaml` duvarlarından).
- **Sim ölçümü 1 (2026-12-18, yalnız giriş pozu varken):** kafe girişi 3/4 (önce 2/4), çıkış 0/3: robot kapının ortasında 0.13 m yana kaymış, 20–30° dönmüş takıldı; AMCL hatası 0.02–0.07 m, yani sorun konum değil çapraz geçiş. Bu yüzden çıkışa da aynı düz geçiş eklendi. Koridor kapısı (doğrudan `navigate_to_pose`, kapı pozu yok) 2/4.
- **Sim ölçümü 2 (giriş + çıkış düz geçiş):** kafe girişi 3/3, çıkışı 3/3, temas 0. Koridor kapısı agile payı 1 cm ile (çalışırken verildi) 4/4 kapıdan geçti, 3/4 hedefe vardı (biri kapının 2.3 m ötesinde takıldı). Bu yüzden agile footprint payı 3 cm → 1 cm (`robots.yaml`). Ayrıca iki koşuda agile'ın global costmap'inde kapı açıklığı eski LiDAR izleriyle tamamen dolu kaldı (haritada boş) ve planlayıcı 48 m dolaştı; global costmap temizlenince 8 m'lik kapı yolu geri geldi → `gate_clearer`: kapıya 15 m yakın, kapıdan geçebilen robotun global costmap'i en çok 15 s'de bir temizlenir (yerel costmap ve collision_monitor'a dokunmaz).
- **Sim ölçümü 3 (dosyalar olduğu gibi):** kafe girişi 4/4, çıkışı 4/4 (temas 0); koridor 4/4, dolaşma yok, 1 hafif temas. Ayrıca `default_server_timeout` 200 ms (yük altında 20 ms'lik kabul süresi hedefleri kurtarmasız düşürüyordu). (2) İki kapıya %35 yavaş bölge (`speed_zones.yaml`): RPP'nin çarpışma kontrolü daha kısa mesafeye bakar, 1 Hz yeniden planlama LiDAR'ın gördüğü direkleri gövde gelmeden alır.
- **Son durakta da çıkış (2026-12-19, Görev 1'in incelemesi):** çıkış pozları önce yalnız durak planın sonuncusu değilken ekleniyordu. Depo modu (Görev 4, PR #19) her yere ayrı plan gönderip depoya `navigate_to_pose` ile gittiği için kafe hep son duraktı ve düz çıkış hiç sürülmüyordu: simde kafeden çıkış **0/4** (200 s içinde; 3'ü kapının ~0.2 m içinde takılı; agile payı 1 cm, `max_beams` 360). Şimdi narrow_only duraktan her zaman düz çıkılır; plan robot kapının arkasındayken başlarsa da önce çıkış pozları gelir. Sim: robot kafedeyken gelen yeni planla 4/4, son durağı kafe olan planla 3/3 (kapıda eksenden en çok 0.02 m), "collision ahead" 0. Bedeli: plan ~90 s geç `succeeded` olur.
- **Alternatif:** kapıyı açmak (heavy de girer, Görev 1 reddetti), MPPI (yoldan sapabilir, ama rapor karşılaştırmasına kadar ertelendi), AMCL'i iyileştirmek (Görev 2'nin işi, GNSS önerisi açık).
- **Sınır:** koridor kapısı bir durağa ait değil (kısayol); orada yalnız yavaş bölge var. Ölçüm (4 deneme/kapı) Ubuntu'da tekrarlanacak.

### K16. Kurtarma sırası: önce bekle (2026-12-18, bilinen sorun 17)
- **Sorun:** heavy yemekhane durağında yaya `ped_6` ile ~100 s tıkandı, Nav2'nin Spin/BackUp kurtarmalarında 6 temas.
- **Seçilen:** kendi BT'miz (`behavior_trees/navigate_to_pose_pedestrian_aware.xml`, Nav2 Jazzy varsayılanının kopyası): temizle → **5 s bekle** → 0.3 m geri → 5 s bekle → 90° dön. Varsayılan: temizle → dön → bekle → geri.
- **Neden:** yaya kendiliğinden geçer; önce dönmek 0.87×0.91 m gövdeyi yayaya savuruyor. Yeniden planlama ve bağlam kurtarmaları aynı. Alternatif: yaya rotasını kaydırmak (Görev 1'in seçimi, dokunulmadı).

### K17. Planlayıcı sınırları (2026-12-18, bilinen sorun 12)
- **Seçilen:** `max_iterations` 1 M → 4 M, `max_planning_time` 2 → 5 s (Hüseyin'in ölçümü: heavy → yemekhane 4 M ile ~1.4 s).
- **Neden:** gerçek ölçekli dünyada yamaçtaki sürülemeyen alan düz hattı kesiyor, A* geniş arıyor. Bedeli: gerçekten yol yoksa (heavy → bahçe) "yol yok" cevabı 5 s'ye kadar sürebilir.

### K18. `robots_scan` takılırsa robot durmasın (2026-12-18, bilinen sorun 13)
- **Sorun:** `robot_obstacle_scan` bir açılışta canlı ama yayınsız kaldı, `collision_monitor` "invalid source" ile iki robotu durdurdu.
- **Seçilen:** `collision_monitor`'da `robots` kaynağı `source_timeout: 0.0` (Jazzy: bu kaynak hiç "geçersiz" sayılmaz; gerçek LiDAR kaynağı 1 s ile korumaya devam eder). Düğüm: zamanlayıcı duvar saatinde (geç başlayan `/clock` onu durduramaz), kendi TF'i yokken de boş tarama yayınlar ve bunu loglar.
- **Bedeli:** düğüm gerçekten durursa `collision_monitor` diğer robotun son görülen yerini tutar (costmap'teki `robots_layer` da öyle); LiDAR, traffic_manager ve costmap'ler korumaya devam eder.

## 3. Açık konular

- Bilinen sorun 2: heavy hedefini bitirip agile'ın dar yolunda park ederse agile dolaşamaz → park/yükleme noktaları yol dışında olmalı (Görev 1/4).
- Bilinen sorun 3 ve 9: bilinmeyen alanda plan ve SLAM kayması; Görev 2'nin kayıtlı harita + AMCL modu birleşince tekrar ölçülecek.
- Rapor deneyleri (RPP/MPPI, planlayıcı, grafikler) sistem birleşince.
