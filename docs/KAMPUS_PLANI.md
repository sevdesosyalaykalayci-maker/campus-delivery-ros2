# Güney Kampüs ölçekli planı ve dünyası (Görev 1, H1 + H2)

Simülasyon dünyasının gerçek Güney Kampüs'e oturtulması ([ROADMAP](../ROADMAP.md) 2.2,
[TEAM_PLAN](TEAM_PLAN.md) H1: "ölçekli plan + bina köşe koordinatları tablosu", H2: gerçek ölçekli
dünya). §1–5 planı (H1), §6 bu plandan üretilen Gazebo dünyasını (H2) anlatır.

![Güney Kampüs simülasyon alanı](img/kampus_plani.jpg)

## 1. Kaynaklar ve atıf

| Kaynak | Ne için | Atıf / dosya |
|---|---|---|
| **OpenStreetMap** (Overpass, 11.12.2026 verisi) | Bina çokgenleri, araç ve yaya yolları, merdivenler. Binaların yeri ve şekli için tek kaynak. | © OpenStreetMap katkıcıları, [ODbL 1.0](https://www.openstreetmap.org/copyright). `src/campus_delivery_gazebo/data/osm/south_campus.osm.json` |
| **Boğaziçi Üniversitesi oryantiring haritası** (OpenOrienteering Mapper, 1:4000) | OSM'de olmayan ayrıntılar: ağaçlar, duvar ve çitler, kaldırım / çim / bitki sınırları; plan görselinin zemini. | Haritacı Büşra Nur Kulakoğlu (Aralık 2017), güncelleme Mehmet Akif Öğrenir (Mart 2026). Oryantiringci arkadaşlarımızın desteğiyle kullanılıyor. `src/campus_delivery_gazebo/data/orienteering/bogazici_guney_oryantiring.pdf` |
| Google uydu görüntüsü | Yalnızca gözle kontrol; görüntüden veri çıkarılmadı. | — |

## 2. Koordinat çerçevesi

- **Eksenler:** x = doğu, y = kuzey (ENU, REP-103), metre. Gazebo dünyası ve ROS `map` çerçevesi
  aynı eksenleri kullanacak.
- **Orijin:** Güney Meydan'ın merkezi, yani meydanın beş yaya yolunun buluştuğu nokta (OSM düğümü
  1745943277: 41.0835749 K, 29.0525287 D). Şematik dünyada da orijin "meydanın merkezi" idi.
- **Dönüşüm:** WGS84 üzerinde yerel teğet düzlem (`tools/campus_geo.py`); birkaç yüz metrede hata
  milimetrenin altında, harita projeksiyonu kütüphanesi gerekmiyor.
- **Simülasyon alanı (pencere):** x −240…90, y −215…100 → **330 × 315 m** (şematik dünyanın ~15
  katı). İçinde: Güney Meydan ve çevresindeki binalar, Perkins / Anderson / Bilgi İşlem,
  Rektörlük yanından inen yol, Güney Yemekhane – Natuk Birkan tarafı ve y = −215'e kadar virajlı yol.

Değerler `src/campus_delivery_gazebo/data/campus_frame.yaml` dosyasında.

## 3. Oryantiring haritasının OSM'ye oturtulması

PDF tek bir resimden oluşuyor (vektör katmanı yok); 300 dpi'da işleniyor (1 piksel ≈ 0.34 m).
Elle kontrol noktası seçilmedi (`tools/georef_orienteering.py`):

1. Haritadaki gri bina alanları (RGB 124–128) ve OSM bina çokgenleri iki ayrı maske olur.
2. Kaba arama: ölçek 1:3000–1:6000, dönme ±12°, kayma şablon eşlemeyle (2 m/piksel).
3. İnce ayar: OpenCV ECC ile afin dönüşüm (ölçek, dönme, eğiklik, kayma), 1 m ve 0.5 m/piksel.
4. Doğruluk: pencere içinde iki maskenin örtüşmesi (IoU) ve tek tek binaların merkez farkı.

Sonuç (`src/campus_delivery_gazebo/data/orienteering/georef.yaml`):

- **Ölçek 1:4008** (harita 1:4000 basılmış); harita yukarısı gerçek kuzeyden **2.1° doğuya** dönük;
  eğiklik 0.6°.
- Birebir eşleşen 22 binada merkez farkı **medyan 1.9 m**. Meydan çevresindeki büyük binalar
  (Perkins, Anderson, Rektörlük, Albert Long Hall, Washburn, 1. Erkek Yurdu) 1–3 m içinde.
- 10–13 m fark: Dodge Hall, Rektörlük Konutu, Natuk Birkan. Bu yerlerde ya harita bitişik binaları
  tek blok çizmiş ya da iki kaynak gerçekten ayrışıyor (haritadaki "yanlış çizilmiş düzeltilecek"
  notlarından biri Natuk Birkan – Sloane tarafını gösteriyor). H2'de uydudan kontrol edilecek.
- Haritada olmayan 9 OSM binası: kampüs sınırı dışındaki binalar ve haritacının sildiği İBB
  Aşiyan Müzesi.

**Karar:** binaların yeri ve şekli OSM'den alınır. Oryantiring haritası OSM'de olmayan ayrıntılar
(ağaç, duvar, zemin türü) ve kontrol için kullanılır. ~2 m'lik genel fark ağaç gibi küçük öğelerde
yerel düzeltme isteyebilir (H2).

## 4. Plan görseli

Yukarıdaki görsel (`docs/img/kampus_plani.jpg`): zeminde kuzeyi yukarı çevrilmiş oryantiring
haritası, kırmızı çizgiler OSM binaları, mavi çerçeve simülasyon alanı, turuncu noktalar yemekhane
ve kafeler, 50 m ızgara.

## 5. Bina ve yol tablosu

Bütün köşe koordinatları [kampus_binalari.csv](kampus_binalari.csv) dosyasında (OSM kimliği,
köşeler, en küçük döndürülmüş dikdörtgen, oryantiring farkı). Aşağıdaki tablo her binanın en küçük
döndürülmüş dikdörtgenini verir; **"Dikdörtgene uyum"** = bina alanı / dikdörtgen alanı. 0.85'in
altındaki binalar H2'de 2–3 kutuya bölünecek. "Kenarda" = binanın bir kısmı pencerenin dışında.
"Oryantiring farkı" boşsa harita o binayı bitişiğindeki binalarla tek blok çizmiş, birebir
karşılaştırılamadı.

<!-- uretilen:basla -->
| Bina | Merkez (x, y) m | Boyut m | Yön ° | Köşe | Dikdörtgene uyum | Oryantiring farkı m |
|---|---|---|---|---|---|---|
| Perkins Hall | (-166.5, 39.0) | 88.3 × 24.1 | -10.0 | 9 | 0.97 | 1.9 |
| Natuk Birkan Building | (-48.5, -114.2) | 48.5 × 33.3 | -41.5 | 18 | 0.87 | 10.1 |
| 1. Erkek Yurdu | (46.4, -39.9) | 36.0 × 35.8 | 48.9 | 4 | 1.0 | 2.3 |
| John Freely (kenarda) | (-104.1, 83.1) | 44.0 × 35.8 | 81.0 | 16 | 0.67 | 1.0 |
| Social Hall | (32.4, 37.2) | 52.5 × 22.4 | -42.0 | 13 | 0.79 |  |
| Anderson Hall | (-98.2, 14.6) | 42.5 × 27.2 | 80.0 | 8 | 0.75 | 2.8 |
| Bilgi İşlem Merkezi | (-194.4, -18.1) | 31.4 × 27.8 | -10.9 | 8 | 0.94 | 1.1 |
| Kız Yurdu | (-61.4, 60.7) | 36.5 × 21.8 | -8.0 | 5 | 1.0 | 2.3 |
| Albert Long Hall | (8.9, -60.2) | 30.9 × 25.3 | 48.8 | 8 | 0.87 | 1.0 |
| Washburn Hall | (63.4, 3.6) | 32.9 × 25.2 | 48.7 | 12 | 0.75 | 2.0 |
| Sociology and Psychology Building | (-8.5, -152.6) | 36.7 × 15.0 | 22.7 | 5 | 1.0 | 1.6 |
| Rektörlük Binası | (-75.3, -47.4) | 30.1 × 18.1 | 50.8 | 5 | 1.0 | 0.7 |
| Dodge Hall | (23.2, 45.7) | 29.7 × 16.1 | -42.0 | 5 | 0.99 | 13.2 |
| Rektörlük Konutu (kenarda) | (-248.3, 11.5) | 28.5 × 17.8 | -4.2 | 11 | 0.79 | 11.3 |
| Hülya Bozkurt Güzel Sanatlar Atölyesi | (-61.7, -153.8) | 28.6 × 16.4 | -43.3 | 6 | 0.77 | 5.6 |
| Kreş | (-1.7, 83.9) | 18.6 × 18.4 | 89.0 | 4 | 0.97 | 1.1 |
| Atatürk İlkeleri ve İnkılap Tarihi… | (43.9, -150.5) | 16.3 × 14.9 | 47.3 | 4 | 1.0 | 1.4 |
| Sosyal Bilimler Enstitüsü | (-11.6, -87.3) | 26.8 × 8.4 | -24.3 | 4 | 1.0 | 0.5 |
| Aşiyan Müzesi | (77.6, -101.9) | 14.1 × 13.2 | -41.6 | 4 | 1.0 | haritada yok |
| Park 1 (kenarda) | (-29.0, 106.5) | 16.9 × 9.8 | 78.0 | 4 | 1.0 | haritada yok |
| Teknoloji Transfer Ofisi | (-157.8, -36.8) | 13.4 × 10.6 | 20.0 | 4 | 1.0 | 1.3 |
| Mithat Alam Film Merkezi | (-185.1, -68.7) | 16.7 × 9.2 | -20.5 | 6 | 0.87 | 5.4 |
| OSM 162852678 | (-66.0, -83.8) | 38.2 × 19.2 | 48.5 | 4 | 1.0 |  |
| OSM 1318604578 | (34.2, -194.0) | 22.5 × 21.0 | 29.6 | 4 | 1.0 | haritada yok |
| OSM 1318604579 (kenarda) | (11.2, -204.7) | 22.5 × 21.0 | 29.7 | 4 | 1.0 | haritada yok |
| OSM 162852660 | (58.2, 57.8) | 43.1 × 9.1 | -8.6 | 4 | 1.0 | 1.9 |
| OSM 738177370 | (30.2, 88.0) | 15.8 × 15.6 | -4.6 | 4 | 1.0 | 1.5 |
| OSM 1322131457 | (-229.2, -90.4) | 17.6 × 8.9 | -31.6 | 4 | 0.96 | haritada yok |
| OSM 746788640 | (-88.2, -132.8) | 9.1 × 8.7 | 51.2 | 4 | 1.0 | haritada yok |
| OSM 1322132545 | (-196.5, -108.8) | 9.3 × 8.0 | -57.6 | 6 | 0.86 | haritada yok |
| OSM 746783197 | (-65.4, 36.3) | 7.7 × 3.3 | -4.4 | 5 | 1.0 | 1.9 |
| OSM 746789615 (kenarda) | (89.2, 63.0) | 4.7 × 4.7 | 70.7 | 4 | 1.0 | haritada yok |
| OSM 746788644 | (-39.4, -79.9) | 4.3 × 4.2 | 50.5 | 4 | 1.0 | haritada yok |

| Yol türü (OSM) | Pencere içindeki uzunluk |
|---|---|
| servis / araç yolu (`service`) | 2319 m |
| yaya yolu (`footway`) | 1548 m |
| merdiven (`steps`) | 509 m |
| mahalle yolu (`residential`) | 193 m |
| sınıfsız yol (`unclassified`) | 50 m |

Ölçek 1:4008, harita yukarısı gerçek kuzeyden +2.1° dönük; bina maskelerinin örtüşmesi (IoU) 0.669; birebir eşleşen 22 binada merkez farkı medyan 1.91 m, %90 9.64 m, en çok 13.2 m.
<!-- uretilen:bitir -->

## 6. H2: gerçek ölçekli Gazebo dünyası

![Gazebo dünyası, üstten](img/dunya_ustten.jpg)

![Güney Meydan, Gazebo'dan](img/dunya_meydan.jpg)

`config/campus_layout.yaml` artık elle yazılmıyor: `tools/build_layout.py` onu OSM'den,
oryantiring haritasından ve elle tutulan tasarım dosyası `data/campus_design.yaml`'dan üretir.
Dünya (`worlds/south_campus.sdf`) yine `scripts/generate_world.py` ile bu dosyadan üretilir.

| | Şema dünya | Gerçek ölçekli dünya |
|--|--|--|
| Alan | 90 × 76 m | 330 × 315 m (x −240…90, y −215…100) |
| Bina | 7 kutu | 26 gerçek bina → 42 döndürülmüş kutu, + depo |
| Engel | 5 duvar, 15 ağaç, 6 bank | 836 çit parçası, 36 merdiven, 13 OSM duvarı, 5 bahçe duvarı, 48 ağaç |
| Model sayısı | 46 | 124 (çitler ve merdivenler tek model) |
| Açılış (başsız) | – | ~6 s; iki robotla gerçek zaman oranı ~0.95 |

### 6.1 Nasıl üretiliyor

1. **Zemin sınıfları** (`tools/ground_classes.py`): oryantiring haritası kampüs çerçevesine
   0.25 m/piksel ile çevrilir, her piksel en yakın sembol rengine göre sınıflanır: kaldırım (bej),
   açık alan/çim (sarı), bitki örtüsü (yeşil, çalılık), orman/boş (beyaz), girilmez (zeytin).
   Çizgi sembolleri (yükselti eğrileri, siyah kenarlar) yanındaki sınıfı alır; çizgili
   "zor geçilen bitki" sembolü düz çalılığa çevrilir.
2. **Yollar** OSM'den: araç yolları asfalt (4–6 m), yaya yolları 1.6 m genişlikte her zaman
   sürülebilir kalır; harita orada bitki gösterse bile. Kampüs dışındaki iki Bebek sokağı alınmadı.
3. **Binalar** OSM ayak izlerinden: en küçük alanlı dikdörtgen; dikdörtgeni %93'ten az dolduran
   (L, U biçimli) binalar en fazla 4 kutuya bölünür. Yükseklik kat sayısından (yoksa alandan).
   Kampüs dışı 5 bina (Bebek tarafındaki evler, İBB Aşiyan Müzesi) alınmadı.
4. **Sürülemeyen alan** (bitki, orman, girilmez bahçe): kenarı boyunca 1.0 m yüksekliğinde, 0.4 m
   kalınlığında çit. Dünya düz, gerçek kampüs eğimli: çitler robotun yokuşu ya da çalılığı kesip
   geçmesini önler ve iki LiDAR da onları görür. Görev 3'ün keepout katmanına gerek kalmaz.
5. **Merdivenler** (OSM `highway=steps`): 1.6 m genişliğinde, 0.8 m yüksekliğinde engel; yola
   uzanan uçları kırpılır.
6. **Ağaçlar**: haritadaki tekil ağaç sembolleri (yeşil halkalar); yolların, binaların ve
   duraklama noktalarının yakınındakiler atlanır.
7. **Zemin dokusu** (`tools/ground_texture.py`): sınıf haritasından 4096 × 3910 piksel (~8 cm)
   tek bir JPEG: asfalt, parke taşı, çim, çalılık, orman toprağı. `generate_world.py` bunu sınırın
   üzerine tek düzlem olarak gerer (dünya dosyasına göre göreli yol, ek ortam değişkeni gerekmez).

### 6.2 Virajlı yol

Rektörlük yanından Bebek kapısına inen yol haritada ~3–4 m yarıçaplı, ~10 m aralıklı çok sayıda
keskin virajdan oluşuyor. `data/campus_design.yaml` → `switchback` bölgesinde bu yol aynı türde ama
daha rahat bir yolla değiştirildi: 5 m genişlik, 14 m aralıklı 6 kol, 7 m yarıçaplı dönüşler,
kollarda hafif yanal kavis; son dönüş 5 m yarıçapla kampüs sınırına iner. Kollar arasındaki yamaç
çalılık olarak kalır (çitli), böylece robot virajları kesemez.

![Virajlı yol, Gazebo'dan](img/dunya_viraj.jpg)

### 6.3 Konumlar

Konum adları değişmedi (diğer görevlerin ayarları ve testleri bunları kullanıyor); her konuma
gerçek binayı söyleyen `building` alanı eklendi. Poz, binanın ilgili cephesinin 2 m önünde,
yüzü binaya dönük olarak hesaplanır (`near` / `toward` / `shift`).

| Anahtar | Gerçek yer | Poz [x, y, yaw] |
|--|--|--|
| `distribution_center` | Kargo dağıtım merkezi (Kız Yurdu kuzeyi, açık saha) | [-60.0, 91.5, -1.57] |
| `albert_long_hall` | Albert Long Hall | [-1.2, -49.6, -0.72] |
| `dining_hall` | Güney Yemekhane | [-80.0, -99.6, 0.85] |
| `engineering` | Mühendislik Fakültesi (Perkins Hall) | [-183.1, 27.3, 1.40] |
| `student_center` | Öğrenci Faaliyetleri Binası (Social Hall) | [40.3, 47.7, -2.30] |
| `library` | İşletme Fakültesi (Washburn Hall) | [53.0, 12.2, -0.72] |
| `kare_blok` | Natuk Birkan Binası | [-27.0, -132.0, 2.42] |
| `garden_cafe` | COFFEE 1863 bahçesi (yalnız agile) | [71.0, -25.2, 0.75] |

- `library` ve `kare_blok` gerçek bir kütüphane / Kare Blok değil; uyumluluk için tutulan
  anahtarlar, sırasıyla Washburn Hall ve Natuk Birkan önüne konuldu.
- **Dağıtım merkezi:** kampüste gerçek bir kargo deposu yok. Kız Yurdu'nun kuzeyindeki açık
  sahaya 6 × 4 m kırmızı bir bina kondu; yükleme noktaları (`bays`) şema dünyadaki gibi binanın
  önünde.
- **Başlangıç noktaları:** heavy [-62.0, 82.0, 0.0], agile [-56.0, 82.0, 0.0] (yaw 0, doğuya bakıyor); depo
  köşelerinden en az 9 m uzakta, aralarında 6 m (bilinen sorun 11).
- **Dar geçit:** COFFEE 1863'ün yanındaki girilmez bahçe 18 × 14.5 m duvarlı bir kafe bahçesi
  oldu; tek girişi 0.80 m genişliğinde (2026-12-18'e kadar 0.70 m), yani yalnız agile sığar
  (`garden_cafe`, `narrow_only`).
  Tasarım dosyası ek dar geçitler için `bollards` (baba sırası) da destekliyor; şimdilik
  kullanılmadı.
- `build_layout.py` her çalıştığında iki robotun her konuma ulaşıp ulaşamadığını denetler
  (robot genişliği kadar şişirilmiş engel haritasında taşma doldurma); `test/test_world.py` aynı
  denetimi test olarak çalıştırır.

### 6.4 Format değişikliği ve ekip etkisi

- `buildings` satırlarına 6. değer olarak **yaw** eklendi: `[cx, cy, sx, sy, h, yaw]`.
  Görev 2'nin `map_metrics.reference_occupancy` fonksiyonu yaw'ı okuyacak ve her engeli yalnız
  çevresindeki hücrelerde hesaplayacak şekilde güncellendi (42 M hücrelik ızgarada 0.6 s).
  Görev 4'ün `mobile_depot.clear_of_buildings` fonksiyonu yaw'ı yok sayıyor (binaları eksene
  hizalı varsayıyor); çalışıyor ama döndürülmüş binalarda depo kaçırma payı kaba kalır.
- Eski şema dünyanın koordinatlarını taşıyan ekip dosyaları yeni dünyaya taşındı (§6.5);
  eski hâlleri `legacy/schematic_world/` altında duruyor.
- Alan ~15 kat büyüdü: 0.05 m çözünürlükte tüm sınır 6640 × 6340 ≈ 42 M hücre. Denemede
  (başsız Gazebo + iki robotun SLAM'i + `map_merger`, 2026-12-11) birleşik `/map` 6640 × 6340
  hücre (saniyede bir ~42 MB) çıktı ve gerçek zaman oranı ~0.95'ten 0.5–0.75'e düştü. `map_merger`
  ızgarası ve Nav2 global costmap için 0.10 m önerilir (4 kat az hücre; Görev 2 / 3 kararı).
  `map_merger`'ın `resolution` parametresi `slam.launch.py`'de dışarı açık değil.
- Görev 2'nin `make_tour` aracı yeni dünyada bitmiyordu: her aday nokta için tüm kampüs
  boyutunda bir görünürlük ızgarası tutuyordu (binlerce aday × 10 M hücre). `tour_planner`
  artık görünürlüğü adayın çevresindeki pencerede hesaplayıp yalnız hücre indekslerini
  saklıyor; algoritma aynı, şema dünyada çıktı birebir aynı (§6.5).
- Dünya düz; gerçek eğim yok. Yokuşlar çitlerle temsil ediliyor.

### 6.5 Taşınan ekip dosyaları

Kimlikler (bölge, yaya ve konum adları) ve senaryolar değişmedi; yalnız koordinatlar yeni
dünyadaki karşılıklarına taşındı. Eski hâller `legacy/schematic_world/` altında, depodaki
yollarıyla birebir; geri dönüş komutu oradaki README'de.

![Yeni dünyada kapatılabilir yollar, yavaş bölgeler, yaya yolları ve depo duruş noktaları](img/dunya_ekip_bolgeleri.jpg)

| Dosya (sahibi) | Yeni dünyada |
|---|---|
| `closures.yaml` (Görev 3) | `square_center`: meydan parkının ortasındaki yol kavşağı · `garden_gate`: kafe bahçesinin 0.80 m kapısı (çit kapının 0.6 m dışında) · `east_walkway`: Perkins girişinin güneyindeki yürüme yolu (asfalt açık kalır) · `albert_lawn`: Albert Long Hall önündeki çim |
| `speed_zones.yaml` (Görev 3) | `campus_square`: meydan parkının ortası (50 × 45 m) · `distribution_center`: depo önü, iki duruş noktası içinde · giriş bölgeleri konum pozunun çevresinde 7 m derin × 12 m cephe boyunca: Social Hall, Güney Yemekhane, Washburn (kapalı başlar) |
| `pedestrians.yaml` (Görev 3) | aynı altı rol: depo çıkış şeridini kesen, meydanda kuzey–güney ve çapraz yürüyen (dikkatsiz), kafe kapısının önünden geçen, Social Hall ve yemekhane girişlerinden 2 m uzaktan geçen |
| `bays.yaml` (Görev 3) | `campus_layout.yaml`'daki depo duruş noktalarıyla aynı (layout'taki kazanır); `test_barriers.py` depo duvarını artık layout'tan okuyor |
| `mapping_tour.yaml` (Görev 2) | `make_tour` ile üretildi (aşağıda) |
| `maps/campus.pgm/.yaml` (Görev 2) | plan haritası: kusursuz bir SLAM'in çıkaracağı harita, 0.10 m (`map_quality --export-plan --plan-resolution 0.1`); SLAM koşusu değil, yeni dünya haritalanınca kayıtlı haritayla değiştirilmeli |

Denetim (`legacy` dışı her şey için): yaya yollarının engellere en yakın mesafesi 2.0 m, kafe
kapısına 3.9 m; her kapatılabilir yol tek tek kapatıldığında iki robot da bütün konumlarına
ulaşıyor (`garden_gate` kapalıyken çevik robot kafeye ulaşamıyor; beklenen).

Kayıtlı harita neden 0.10 m: AMCL haritanın her hücresi için bir mesafe tablosu kurar
(~16 bayt/hücre). 0.05 m'de 42 M hücre robot başına ~670 MB eder; 0.10 m'de 10.5 M hücre
~170 MB. Dosya 10.5 MB, git'te sıkıştırılmış ~0.14 MB. SLAM 0.05 m'de çalışmaya devam ediyor.

İlk uçtan uca deneme (kayıtlı harita + AMCL, demo senaryosu, 2026-12-12): agile 6/6 durak
(kafe bahçesi dahil), heavy 5/6, 0 çarpışma. Taşınan bölgeler, yayalar ve duruş noktaları
senaryoda çalıştı. heavy'nin yemekhane yolu planlayıcının arama sınırına takıldı; agile Kare
Blok yakınında çit ile merdiven arasındaki dar boşlukta zorlandı. Ayrıntılar ve öneriler:
[PROGRESS.md](PROGRESS.md) 2026-12-12 ve bilinen sorunlar 12–15.

### 6.6 Küçük dünya: yalnız Güney Meydan çevresi ve yürüyen insanlar (2026-12-17)

Ekip haritanın küçülmesini istedi. Dünya penceresi artık x −100…90, y −80…100 m (190 × 180 m,
eski dünyanın %33'ü, `data/campus_frame.yaml`): kuzeybatıda depo ve Kız Yurdu, kuzeyde Kreş ve
Heritage Müzesi, doğuda Sağlık Merkezi, Social/Dodge Hall, Washburn, 1. Erkek Yurdu ve kafe
bahçesi, güneyde Albert Long Hall, batıda Rektörlük ve Anderson Hall'un doğu kısmı. Perkins,
Anderson'un geri kalanı, Güney Yemekhane'nin büyük kısmı, Natuk Birkan ve kıvrımlı yol dışarıda
kaldı. Pencere kenarına taşan binalar, duvarlar ve merdivenler kenarda kırpılıyor
(`build_layout.py`: `clip_to_window`, `clip_line_to_window`); önceden binalar merkezine göre ya
tamamen alınıyor ya atılıyor, ucu dışarıda kalan duvar ve merdivenler atılıyordu. Pencere ilk
hâlinde x −80'den başlıyordu; aynı gün batıya 20 m açıldı (aşağıda, "Batıya genişletme").
Geniş dünyanın dosyaları `legacy/wide_world/` altında, geri dönüş komutu oradaki README'de.

![Küçük dünya: teslimat noktaları, kapatılabilir yollar, yavaş bölgeler ve 14 yayanın yolları](img/dunya_meydan_yayalar.jpg)

| | Geniş dünya | Küçük dünya |
|---|---|---|
| Alan | 330 × 315 m | 190 × 180 m |
| Bina kutusu / çit parçası / merdiven parçası / ağaç | 43 / 836 / 36 / 48 | 27 / 277 / 12 / 29 |
| Çit ile engel arasında 1.3 m'den dar boşluk | 90 | 32 |
| Plan haritası (0.10 m) | 3320 × 3170 hücre, 10.5 MB | 1920 × 1820 hücre, 3.5 MB |
| Haritalama turu, görülen yüzey | heavy %65, agile %46 (60'ar nokta) | heavy %81, agile %79 (60'ar nokta) |
| Yayalar | 6 turuncu silindir | 14 yürüyen insan |

**Konumlar.** Adlar aynı kaldı (diğer görevlerin kodu ve senaryoları kullanıyor); pencere dışında
kalan üçü içerideki binalara taşındı, diğer beşi yerinde:

| Konum | Geniş dünyada | Küçük dünyada |
|---|---|---|
| `engineering` | Perkins Hall | Rektörlük, meydana bakan kuzeydoğu cephe |
| `dining_hall` | Güney Yemekhane | 1. Erkek Yurdu, meydana bakan kuzeybatı cephe |
| `kare_blok` | Natuk Birkan | Kreş, yola bakan güney cephe |

İki robot da her konuma ulaşıyor; kafe bahçesine yalnız agile girebiliyor (değişmedi).

**Taşınan ekip dosyaları:** `closures.yaml` `east_walkway` → Rektörlük'ün kuzeybatısındaki yol
kaldırımı (asfalt açık kalır); `speed_zones.yaml` `dining_hall_entrance` → 1. Erkek Yurdu girişi
(7 m × 12 m, diğer girişlerle aynı kural); `pedestrians.yaml` 14 yaya; `mapping_tour.yaml` ve
`maps/campus.*` yeniden üretildi. `bays.yaml`, senaryolar ve Görev 4'ün dosyaları değişmedi
(yalnız konum adlarını kullanıyorlar). `scenarios/depot.yaml`'daki "`east_walkway` depo durağının
kenarında" notu artık geçerli değil: yeni bölge `engineering` durağından ~10 m uzakta.

**Yürüyen insanlar** (`campus_delivery_gazebo`):

- `models/walking_person`: Gazebo Fuel'deki "Walking actor" (chapulina, CC0 1.0, 2.3 MB Collada,
  yürüme animasyonlu). Depoda duruyor; simülasyon internete bağlanmıyor.
- `src/pedestrian_walker.cc`: her insanı yolu boyunca gidip getiren Gazebo sistemi (C++).
  Animasyon yürünen yola göre ilerliyor, ayaklar kaymıyor. Davranış Görev 3'ün
  `pedestrian_sim`'iyle aynı: dikkatli yaya önüne robot gelince bekliyor, telefona bakan
  yürümeye devam ediyor ama robotun gövdesine girmeden duruyor. Bir fark var: 8 s'den uzun
  bekleyen yaya geri dönüp yolunu öbür yöne yürüyor; yoksa bekleyen yaya ile onu bekleyen robot
  birbirini sonsuza kadar bekliyordu (ilk denemede heavy depo yolunda `ped_11` ile 160 s).
  Robot gövdeleri robotların kendi çarpışma şekillerinden okunuyor, yani yeni robot tasarımında
  bu dosya değişmeyecek.
- `launch/pedestrians.launch.py`: `pedestrians.yaml`'daki her kaydı çalışan simülasyona insan
  olarak ekliyor ve konumlarını `/pedestrians/poses`'a (10 Hz, `map` çerçevesi) köprülüyor;
  `nav_metrics` bunları kullanıyor.
- Başlatma: `ros2 launch campus_delivery_navigation pedestrians.launch.py` (Görev 3'ün dosyası;
  varsayılan artık insanlar, `actors:=false` eski silindirler). `scenario.launch.py`
  `pedestrians:=true` ile ikisini de başlatıyor. Haritalamada yaya yok (`sim.launch.py` tek başına
  insan eklemiyor).
- İnsanlar yalnız görüntü: LiDAR'lar görüyor, fizik görmüyor (robot itemez, temas
  `nav_metrics`'te çarpışma sayılıyor). Ölçüm: depo önünde yürüyen `ped_1`'i heavy (0.68 m, kalça)
  ve agile (0.26 m, bacak) 8–14 m'den 14 taramanın 14'ünde gördü.
- Hata ve düzeltme: Gazebo'nun "oluştur" servisi, sistem başladıktan sonra insanın konumunu bir
  kez daha yazıyor; konum iki kez eklenip insanlar dünyanın dışında çiziliyordu. Sistem ilk adımda
  bu konumu sıfırlıyor.

![Gazebo: meydanda yürüyen insanlar](img/dunya_yayalar_meydan.jpg)

![Gazebo: depo önünde heavy (turuncu), agile (mavi) ve yürüyen bir yaya](img/dunya_yayalar_depo.jpg)

**Uçtan uca deneme** (kayıtlı harita + AMCL, demo senaryosu, 14 yaya, headless, bu dizüstü;
ilk dört koşu x −80 penceresinde; 3. koşudan sonra robotların gerçek konumu da kaydedildi):

| Koşu | agile durak | heavy durak | Çarpışma | Ramak kala | Ne oldu |
|---|---|---|---|---|---|
| 1 | 4/6 | 1/6 | 1 (agile) | 3 | agile kafe kapısının önünde sıkıştı; heavy Rektörlük yolunda konumunu kaybetti |
| 2 | 6/6 | 2/6 | 1 (agile, Albert Long Hall) | 3 | heavy Rektörlük'e teslim etti, dönüşte konumunu kaybetti |
| 3 | 6/6 | 1/6 | 0 | 3 | heavy depo yolunda `ped_11` ile 160 s birbirini bekledi; sonra kavşakta konumunu kaybetti |
| 4 (yaya geri dönüyor) | 5/6 | 4/6 | 2 (heavy, kütüphane yolu) | 7 | bekleşme yok (yaya yanında en uzun durma 12 s); agile kafe kapısında 1–1.5 m konum hatasıyla geçemedi; heavy kavşakta konumunu kaybetti, kendiliğinden düzelince depo ve kütüphane teslimatlarını yaptı, yemekhaneye süre yetmedi |

Robotlar yayalara çarpmadı (4. koşuda en yakın: heavy'nin merkezine 0.68 m). Çarpışmalar
yayalardan uzakta, ~1 m konum hatasıyla oldu. Asıl engel yerelleştirme: heavy depodan
Rektörlük'e giden batı yolunda, göbekli kavşak çevresinde her koşuda konumunu kaybediyor
(PROGRESS bilinen sorun 16); agile'ın 0.70 m kafe kapısından geçmesi için konum hatası 0.16 m'nin
altında olmalı (bilinen sorun 9 ile aynı tür). 12 Aralık'taki geniş dünya denemesinde agile 6/6,
heavy 5/6 idi; o denemede yayalar silindirdi ve heavy'nin rotası bu bölgeden geçmiyordu.
CSV (4. koşu): [results/2026-12-17_gorev1_kucuk_dunya_yayalar_nav_metrics.csv](results/2026-12-17_gorev1_kucuk_dunya_yayalar_nav_metrics.csv).

**Batıya genişletme (aynı gün).** Haritayı geniş dünyayla karşılaştırınca bir üreteç hatası
çıktı: pencere kenarına değen duvar ve merdivenler kırpılmak yerine atılıyordu. Batı yolunun
yanındaki 3 merdiven ve 1 duvar (x −63…−84, y 0…48) dünyada da haritada da yoktu; (−57, 15)
çevresinde 20 m içinde (heavy'nin LiDAR menzili) 67 dolu hücre kalmıştı, geniş dünyada 218.
Düzeltme: duvar ve merdivenler kenarda kırpılıyor, pencere batıya 20 m açıldı (x −100; Anderson
Hall'un doğu kısmı ve o yoldaki çit ve merdivenler içeride). Aynı noktada 218 dolu hücre, yani o
bölge artık geniş dünyadakiyle aynı. Konumlar, yayalar ve bölgeler yerinde kaldı; plan haritası
ve haritalama turu yeniden üretildi (yukarıdaki genel görünüm yeni pencereyi gösteriyor).

| Koşu | agile durak | heavy durak | Çarpışma | Ramak kala | Ne oldu |
|---|---|---|---|---|---|
| 5 (x −100) | 6/6 | 1/6 | 0 | 2 (agile) | agile kafe kapısından kurtarma davranışı olmadan geçti (kapının 3 m yakınında konum hatası ort. 0.19 m; 4. koşuda 0.58 m); heavy aynı yerde yine konumunu kaybetti: kavşağı dönerken hata 0.6 m'den 7 m'ye büyüdü, sonra 43 m'lik yanlış sıçrama |
| 6 (x −100; heavy AMCL'de kurtarma parçacıkları + 120 ışın) | 6/6 | 2/6 | 0 | 2 (agile) | heavy batı yolundan Rektörlük'e teslim etti (gidişte hata 3.9 m'ye çıkıp 0.6 m'ye geri düştü); dönüşte aynı yolda hata 1 m'den 5 m'ye, sonra 10–15 m'ye çıktı, kalan hedefler düştü |

Altıncı koşuda iki AMCL önerisi (ekibe not, aşağıda) heavy'ye dosyaya dokunmadan, çalışırken
(`ros2 param set`) verildi. Bu, parçacık filtresini (0, 0)'dan yeniden başlatıyor: ilk denemede
heavy kendini 100 m uzakta sandı ve depodan çıkamadı (sayılmadı); ikincisinde başlangıç konumu
`/heavy/initialpose` ile yeniden verildi. Sonuç: dünya düzeltmesi o bölgeyi geniş dünyayla aynı
yaptı ama heavy'nin konum kaybı onunla açıklanmıyor. Gerçek konum kaydına göre heavy o yolda hızlı
(~0.7 m/s) giderken AMCL tahmini gerçek yolun yalnız %83–97'si kadar ilerliyor: yol boyunca uzanan
çitler yana kaymayı düzeltiyor ama ileri-geri konumu sabitlemiyor, tahmin tekerlek odometrisine
kalıyor ve geride düşüyor. heavy skid-steer, odometrisi yolu kısa ölçüyor olabilir (PROGRESS
bilinen sorun 4). Kurtarma parçacıkları tek koşuda kısmen yardım etti; koşudan koşuya değişkenlik
büyük (varsayılan ayarla heavy 1/6 ile 4/6 arası), kesin değil. Kalan iki iş: AMCL ayarı (Görev 2)
ve heavy'nin odometrisi (Görev 1, robot aşaması). CSV'ler:
[results/2026-12-17_gorev1_bati_genisletme_kosu5_nav_metrics.csv](results/2026-12-17_gorev1_bati_genisletme_kosu5_nav_metrics.csv),
[results/2026-12-17_gorev1_amcl_deneme_kosu6_nav_metrics.csv](results/2026-12-17_gorev1_amcl_deneme_kosu6_nav_metrics.csv).
Ekibe not: [gorev1_ekibe_notlar.md](gorev1_ekibe_notlar.md).

### 6.7 Uydurma sokak eşyaları ve ikinci dar geçit (2026-12-18)

Ekip kararı: dünya bundan sonra birebir Güney Kampüs olmak zorunda değil; sunum ve video için
meydan daha canlı olsun, eksik dar geçit tamamlansın. Haritada olmayan şunlar eklendi:

| Ne | Kaç | Nerede, nasıl |
|---|---|---|
| Lamba direği | 66 | yollar ve kaldırımlar boyunca ~20 m arayla, sırayla iki yanda, kolu yola bakıyor; 4.5 m |
| Bank | 40 | patikalar boyunca ~16 m arayla, yüzü patikaya dönük; beton taban, ahşap oturak ve sırtlık |
| Çöp kutusu | 20 | her ikinci bankın ucunda |
| Ağaç (çim) | 55 | çimlerde, en az 5 m arayla; üç tepe biçimi (yuvarlak, servi, çift tepe). Haritadan gelen 29 ağaç yerinde |
| Çitli dar geçit | 1 kapı | kütüphanenin batısındaki uzun merdivenle 1. Erkek Yurdu arasındaki 3.5 m'lik koridoru dik kesen 1.2 m'lik çit, ortasında kapı: **1.80 m**, iki robot da geçiyor (2026-12-20'ye kadar 0.84 m, yalnız agile) |

![Meydan, batı yolu ve çitli dar geçit](img/dunya_sokak_esyalari.jpg)

**Nasıl yerleşiyor.** `tools/street_furniture.py`, ayarlar `data/campus_design.yaml` →
`furniture` (tohumlu, deterministik). `build_layout.py` haritadan gelen her şeyi koyduktan sonra
eşyaları yerleştiriyor ve `campus_layout.yaml`'a yazıyor: lamba ve çöp kutusu `lamp_*`, `bin_*`
duvar satırı, bank `benches`, ağaç `trees`. Böylece Gazebo dünyası, Görev 2'nin plan haritası ve
testler eşyaları başka bir şey değiştirmeden görüyor. Kurallar:

- yol ve patikaların üstüne konmuyor (lamba kaldırım kenarına konabilir);
- durak, yükleme noktası ve başlangıç noktasının 3 m'sine, yaya rotalarının 1.2 m'sine,
  kapanabilir bölgelerin (Görev 3 `closures.yaml`) 1 m'sine, çitli kapının 4.5 m'sine girmiyor;
- her eşya ya bir engele yaslanıyor (aradaki boşluk ≤ 0.3 m) ya da her engelden en az 1.6 m
  uzakta duruyor. Yani **yeni dar boşluk açılmıyor**: robotun girip sıkışabileceği türden
  boşluk yok (bilinen sorun 14'teki 32 eski boşluk yerinde, onlar haritadan).

**LiDAR'lar görüyor.** Hepsi iki tarama düzlemini kesiyor: bankın beton tabanı agile'ın 0.29 m'lik
düzlemini, sırtlığı ve kolçakları heavy'nin 0.51 m'lik düzlemini; lamba, çöp kutusu ve çit
yerden yükseliyor. Çarpışma şekilleri plan haritasındakiyle aynı kutular.

**Koridor kapısı 1.80 m'ye genişletildi (2026-12-20).** Görev 2'nin iki yayalı sunum koşusunda da
agile bu kapıda takılıp teslimi kaçırdı (konumu doğruydu, hata 0.11–0.15 m). Ekip kararıyla kapı
iki robota da açıldı. Genişlik simde seçildi; (44.5, −12.0) ile (50.6, −17.2) arasında gidip
gelme, kayıtlı harita + AMCL, yaya yok:

| Kapı | agile | heavy |
|---|---|---|
| 0.84 m (eski) | 2/4 (2026-12-18) | sığmıyor |
| 1.30 m | 4/4 | **1/3**: kapının ağzında "collision ahead" |
| **1.80 m** | **4/4** | **4/4** |

1.30 m'de heavy'ye her yanda 0.2 m kalıyor; bu, agile'ın 0.84 m'de takıldığı payla aynı.
1.80 m'de her yanda 0.46 m var. Bedeli: yalnız agile'ın geçtiği yol artık bir tane
(kafe bahçesi). Haritalama turu değişmedi. Eski dünya `legacy/narrow_corridor_gate/` altında;
aşağıdaki iki paragraf ve tablo 0.84 m'lik kapıyı anlatıyor.

**İkinci dar geçit (2026-12-20'ye kadar).** Plan "yalnız agile'ın sığacağı en az 2 kısa yol" istiyordu, kafe kapısı
tek başınaydı. Uzun merdivenle 1. Erkek Yurdu arasındaki 3.5 m'lik düz koridor, kafe bahçesininki
gibi bir çitle dik kesildi; ortasında 0.84 m kapı var. agile'ın izi 0.49 m (her yanda 0.175 m
pay); heavy'nin planlayıcısı robotu 0.435 m yarıçaplı daire sayıyor, aralığın yarısı (0.42 m)
bundan küçük, yani heavy buradan plan yapamıyor ve merdivenin kütüphane tarafındaki koridoru
kullanıyor. Kayıtlı haritada aynı iş soruldu, (44.5, −12.0) → (50.6, −17.2), düz çizgide 8.0 m:
agile kapıdan **8.1 m**, heavy merdivenlerin etrafından **51.1 m** yol buldu. `build_layout.py`
her durağa iki robotun da ulaştığını yine denetliyor (kafe bahçesine yalnız agile).

Önce iki merdivenin uçları arasına dikme sırası denendi (önce 0.80, sonra 0.84 m aralık), ama sıra
yola ~46° çapraz duruyordu: agile önünde 0.84 m değil, kabaca 0.3 m'lik eğik bir yarık gördü ve
6 geçişin 5'inde takıldı. Kapı bu yüzden koridora, yola dik olarak taşındı.

**Dar kapılar yarı yarıya geçiliyor (bilinen sorun 18).** agile kayıtlı haritada (AMCL) iki kapı
arasında 3'er kez gidip geldi:

| Kapı | Kapıdan geçmeye çalıştı | Geçti | Takıldı ya da yol bulamadı |
|---|---|---|---|
| Koridor kapısı, 0.84 m | 4 | 2 | 2 (sonraki 2 denemede etrafından dolaştı, ulaştı) |
| Kafe bahçesi kapısı, 0.80 m | 4 | 2 | 2 |

Takıldığında agile kapının ağzında duruyor ve Nav2'nin denetleyicisi (RPP) sürekli "collision
ahead" veriyor. Neden: AMCL'in yan hatası (0.15–0.2 m) kapıdaki payla (0.155–0.175 m) aynı
büyüklükte. Rota haritaya göre kapının ortasından geçse de, robotun gerçek konumuna göre bir
kenara kayıyor. Bir kez takıldıktan sonra LiDAR kapıyı haritada tıkalı işaretliyor ve plan
etrafından dolaşıyor. Gerçekte 0.43 m'lik Jackal 0.80 m'den rahat geçer; kısıt simülasyondaki
konum doğruluğu ve denetleyici. Daha geniş kapı heavy'yi de içeri alır (aralığın yarısı
0.435 m'yi geçince heavy'nin planlayıcısı geçer). Çözüm Görev 2'de (konum doğruluğu: GNSS,
daha çok ışın) ve Görev 3'te (kapıya düz yaklaşma, kapıda yavaşlama).

**Ekip dosyaları.** Görev 2'nin plan haritası ve haritalama turu yeniden üretildi (heavy
yüzeylerin %84.4'ünü, agile %75.9'unu 60'ar noktada görüyor). Yaya rotaları ve kapanabilir
bölgeler değişmedi; `test_pedestrians.py` artık bankları da denetliyor. Eşyalar yaya rotalarından
ve bölgelerden uzak tutulduğu için onlar değişirse dünya yeniden üretilmeli (§7). Eşyasız dünya
`legacy/no_furniture_world/` altında.

### 6.8 "3 tur" sunum senaryosunun yerleri (2026-12-20)

Ekip kararı: teslimatlar birbirine yakın olsun, kısa bir sunumda üç tur görünsün. Büyük robot
her turda istasyondan 1 ağır (25 kg) ve 2 hafif (5 kg) koli alıp ağırını kendi götürür; küçük robot
onu o durakta yakalar, hafif kolileri alıp dağıtır; büyük robot istasyona döner.

| Tur | heavy | agile |
|---|---|---|
| 1 | `dining_hall` (1. Erkek Yurdu) | `square` → `square_north` |
| 2 | `student_center` | `parking_lot` → `library_back` |
| 3 | `library` | `cafe_front` → `garden_cafe` (yalnız agile) |

Bunun için altı yer eklendi (yerler haritada var, adları bizim):

| Anahtar | Yer | Poz |
|---|---|---|
| `station` | 1. Erkek Yurdu önü, yükleme istasyonu; `bays` ile iki robot yan yana | (37.5, −15.0) |
| `square` | Güney Meydan ortası | (10.0, −2.0) |
| `square_north` | Güney Meydan kuzeyi | (12.0, 28.0) |
| `parking_lot` | Social Hall doğusundaki açık alan | (72.0, 40.0) |
| `library_back` | Washburn Hall'un doğu tarafı | (85.5, 2.0) |
| `cafe_front` | COFFEE 1863 önü | (60.5, −18.5) |

Hepsinde `demo: true` var: Görev 4'ün rastgele teslimat modu bu yerleri kullanmaz, eski tohumlu
koşular aynı kalır. Dünyada yalnız yer işaretleri değişti; engeller, eşyalar ve plan haritası aynı.

**Robotları istasyonun yanında başlatmak.** Depodan istasyona heavy için 157 m, ~5 dakika var:

```bash
ros2 launch campus_delivery_bringup bringup.launch.py localization:=true start:=station
```

Pozlar `robots.<robot>.starts.station` altında. Varsayılan (`start:=spawn`) eskisi gibi depo. SLAM ve
haritalama turu hep depodan başlar; `start:=station` yalnız kayıtlı haritayla çalışır, yoksa açılış
bir hata mesajıyla durur.

**Tam prova (2026-12-20, simülasyon).** Görev 4'ün kısmı henüz olmadığı için turları geçici bir betik
yönetti (repoda yok). Kayıtlı harita + AMCL, 14 yaya, `start:=station`: **9 teslimatın 9'u yapıldı,
17:03** (simülasyon süresi; RTF ~0.5 olduğu için 37 dakika duvar saati).

| Tur | Buluşma | heavy'nin bekleme süresi | Tur sonu |
|---|---|---|---|
| 1 | 3:25 | 118 s | 6:19 |
| 2 | 9:24 | 93 s | 11:57 |
| 3 | 14:03 | 10 s (agile 29 s bekledi) | 17:03 |

AMCL konum hatası: heavy RMSE 0.24 m (en çok 0.99 m), agile 0.27 m (en çok 0.93 m); kafe bahçesinde
agile 0.19 m. Yaya teması: 5 (`nav_metrics`). Üçü `ped_6`'nın o koşudaki yolundaydı; yol bundan sonra
taşındı (aşağıda).

**Yayalar.** İlk provada heavy ile telefona bakan `ped_10` kütüphane yolunda birbirini kilitledi
(12 dakika sonra koşu durduruldu). Sebep `pedestrian_walker.cc`'deydi: robota değen yaya 8 s sonra geri dönüyor, ama robottan
uzaklaşan adımı da "robotun içine giriyor" sayılıp engelleniyordu. Artık uzaklaşan adım serbest.
`ped_6` ve `ped_10` de robotların yolu boyunca değil, yolu keserek yürüyor. `ped_6`'nın son
yoluyla yalnız 1. tur tekrarlandı: temas 0, kurtarma 0, buluşma 1:55'te; üç tur baştan koşulmadı.

Loglar: [results/2026-12-20_gorev1_3tur_prova_loglari.zip](results/2026-12-20_gorev1_3tur_prova_loglari.zip)
(`localization_error` CSV'leri, zaman çizelgesi, `nav_metrics`, özet).

## 7. Yeniden üretme

```bash
cd src/campus_delivery_gazebo
python3 tools/osm_fetch.py --force       # OSM verisini yeniden indir (internet gerekir)
python3 tools/georef_orienteering.py     # haritayı OSM'ye oturt (~30 s)
python3 tools/campus_plan.py             # görsel, CSV ve bu belgedeki tablolar
python3 tools/build_layout.py            # config/campus_layout.yaml + data/ground/classes.png
                                         # (--preview x.png: kontrol görseli)
python3 tools/ground_texture.py          # worlds/textures/south_campus_ground.jpg
python3 scripts/generate_world.py        # worlds/south_campus.sdf
```

Dünya değişince Görev 2'nin dosyaları da yeniden üretilir (`src/campus_delivery_slam`):

```bash
ros2 run campus_delivery_slam map_quality --export-plan maps/campus --plan-resolution 0.1
ros2 run campus_delivery_slam make_tour -o config/mapping_tour.yaml --max-points 60
```

Konum, depo, başlangıç noktası, virajlı yol, kafe bahçesi, dikmeli geçit ya da sokak eşyaları
(`furniture`) değişecekse `data/campus_design.yaml` düzenlenir, sonra son üç komut çalıştırılır.
Sokak eşyaları `build_layout.py` içinde yeniden yerleşir; yaya rotaları ya da kapanabilir bölgeler
(Görev 3) değişirse de yeniden üretmek gerekir, çünkü eşyalar onlardan uzak tutuluyor. Çıktılar
deterministiktir (aynı girdiyle aynı dosyalar).

Gerekenler: `python3-opencv`, `python3-numpy`, `python3-pil`, `python3-yaml`, `ghostscript`,
`fonts-dejavu-core`. Bu araçlar çalışma zamanında kullanılmaz ve paketle kurulmaz.
