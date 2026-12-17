# Geniş dünya yedeği

Ekip kararıyla dünya Güney Meydan çevresine küçültülürken (2026-12-17, Görev 1 —
[docs/KAMPUS_PLANI.md](../../docs/KAMPUS_PLANI.md) §6.6) değişen dosyaların **geniş gerçek
ölçekli dünyadaki hâlleri** (x −240…90, y −215…100 m: meydan, Perkins / Anderson, Rektörlük,
Güney Yemekhane, Natuk Birkan ve kıvrımlı yol). Takım kararına göre geri dönmek ya da
karşılaştırmak için silinmedi; klasör yapısı depodaki yerlerini birebir izler. `COLCON_IGNORE`
sayesinde derlemeye girmez. Dosyalar `8f5a0d2` commit'indekilerle bayt bayt aynı, bu yüzden git
deposunu büyütmez.

| Dosya | Sahibi | Geniş dünyada ne idi |
|---|---|---|
| `src/campus_delivery_gazebo/data/campus_frame.yaml` | Görev 1 | dünya penceresi (330 × 315 m) |
| `src/campus_delivery_gazebo/data/campus_design.yaml` | Görev 1 | konumlar: `engineering` Perkins, `dining_hall` Güney Yemekhane, `kare_blok` Natuk Birkan |
| `src/campus_delivery_gazebo/data/ground/classes.png` | Görev 1 | zemin sınıfları |
| `src/campus_delivery_gazebo/config/campus_layout.yaml` | Görev 1 | üretilmiş plan (43 bina kutusu, 836 çit, 36 merdiven parçası) |
| `src/campus_delivery_gazebo/worlds/south_campus.sdf`, `textures/south_campus_ground.jpg` | Görev 1 | Gazebo dünyası ve zemin dokusu |
| `src/campus_delivery_gazebo/test/test_world.py` | Görev 1 | en az 30 bina kutusu bekleyen test |
| `src/campus_delivery_navigation/config/closures.yaml` | Görev 3 | `east_walkway` Perkins girişinde |
| `src/campus_delivery_navigation/config/speed_zones.yaml` | Görev 3 | `dining_hall_entrance` Güney Yemekhane'de |
| `src/campus_delivery_navigation/config/pedestrians.yaml` | Görev 3 | 6 yaya, `ped_6` yemekhanede |
| `src/campus_delivery_slam/config/mapping_tour.yaml` | Görev 2 | haritalama turu (robot başına 60 nokta) |
| `src/campus_delivery_slam/maps/campus.pgm`, `campus.yaml` | Görev 2 | 0.10 m plan haritası (3320 × 3170) |

Konum, bölge ve yaya adları iki dünyada da aynı; yalnız koordinatlar değişti. Yürüyen insanlar
(Gazebo actor) iki dünyada da çalışır.

**Geniş dünyaya dönmek** (depo kökünden):

```bash
cp -r legacy/wide_world/src/. src/
colcon build --symlink-install
```

Dünyayı yeniden üretmek gerekirse (`campus_frame.yaml` ve `campus_design.yaml` geri
konduktan sonra) `src/campus_delivery_gazebo` içinde:

```bash
python3 tools/build_layout.py && python3 tools/ground_texture.py && python3 scripts/generate_world.py
```

Not: `build_layout.py` artık pencere kenarına taşan binaları kenarda kırpıyor (eskiden merkezine
göre ya tamamen alıyor ya atıyordu); yeniden üretilen geniş dünya bu yüzden kenarlarda yedektekinden
biraz farklı olur.
