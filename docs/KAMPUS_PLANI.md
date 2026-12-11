# Güney Kampüs ölçekli planı (Görev 1, H1)

Simülasyon dünyasını gerçek Güney Kampüs'e oturtmanın ilk adımı ([ROADMAP](../ROADMAP.md) 2.2,
[TEAM_PLAN](TEAM_PLAN.md) H1: "ölçekli plan + bina köşe koordinatları tablosu"). Dünya henüz
değişmedi; `campus_layout.yaml` bu plana göre H2'de yeniden yazılacak (bkz. §6).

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

## 6. H2 için notlar

- **Bina formatı:** gerçek binalar döndürülmüş durumda. `campus_layout.yaml`'daki bina satırına yön
  (yaw) eklenecek; L/U biçimli binalar birden çok kutu olacak. Görev 2'nin `map_metrics.py`
  dosyası binaları 5 değerle okuyor, birlikte değişmeli.
- **Sınır:** dikdörtgen yerine kampüs sınırı (haritadaki siyah sınır çizgisi) duvar olabilir;
  pencere içindeki kampüs dışı binalar dünyaya alınmaz.
- **Virajlı yol:** haritada çok sayıda keskin virajlı bir zikzak. Robotların rahat dönebileceği,
  doğal görünen yumuşak eğrilerle ya da aynı virajlar daha geniş yarıçapla yeniden çizilecek;
  dümdüz bir yol yapay görünür.
- **Düz zemin:** kampüs eğimli, dünya düz olacak. Yokuş yüzünden kıvrılan yolları robot düz
  dünyada kesip geçmesin diye "sürülebilir alan" maskesi (Görev 3'ün keepout altyapısıyla) ya da
  yol kenarı engelleri gerekecek. Merdivenler engel olacak (≥ 0.8 m, iki LiDAR da görsün).
- **Zemin dokuları:** asfalt, kaldırım, çim, toprak. Oryantiring renklerinden sınıf haritası; tek
  düzlem ve tek doku (H3'ten öne alındı).
- **Konumlar:** Güney Yemekhane (`dining_hall`), Perkins Hall (`engineering`), Albert Long Hall,
  Öğrenci Faaliyetleri Binası (`student_center`) gerçek karşılıklı. Diğer konumlar ve dağıtım
  merkezi ekipçe seçilecek; başlangıç noktaları merkezden uzak olacak (bilinen sorun 11).
- **Dar geçitler (≤ 0.70 m, en az 2):** gerçek yaya girişlerine babalar.
- **Ekip etkisi:** alan ~15 kat büyüyor. Görev 2: haritalama turu, kayıtlı harita, harita
  çözünürlüğü (0.10 m önerisi). Görev 3: kapanan yollar, hız bölgeleri, yayalar ve yükleme
  noktalarının koordinatları.

## 7. Yeniden üretme

```bash
cd src/campus_delivery_gazebo
python3 tools/osm_fetch.py --force       # OSM verisini yeniden indir (internet gerekir)
python3 tools/georef_orienteering.py     # haritayı OSM'ye oturt (~30 s)
python3 tools/campus_plan.py             # görsel, CSV ve bu belgedeki tablolar
```

Gerekenler: `python3-opencv`, `python3-numpy`, `python3-pil`, `python3-yaml`, `ghostscript`,
`fonts-dejavu-core`. Bu araçlar çalışma zamanında kullanılmaz ve paketle kurulmaz.
