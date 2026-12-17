# Kutu robotlar yedeği

2026-12-18'de robotlar Husarion Panther (heavy) ve Clearpath Jackal (agile) gövdelerine geçerken
(Görev 1 — [docs/ROBOTLAR.md](../../docs/ROBOTLAR.md)) değişen dosyaların **önceki hâlleri**:
kutu gövdeli heavy (1.00 × 0.75 m) ve sarhoş tekerli agile (0.42 × 0.32 m), kafe bahçesi kapısı
0.70 m. Takım kararına göre geri dönmek ya da karşılaştırmak için silinmedi; klasör yapısı depodaki
yerlerini birebir izler. `legacy/COLCON_IGNORE` sayesinde derlemeye girmez. Dosyalar
`gorev1-dunya/kampus-plani` dalının son commit'indekilerle bayt bayt aynı.

| Dosya | Sahibi | Ne idi |
|---|---|---|
| `src/campus_delivery_description/urdf/heavy.urdf.xacro`, `agile.urdf.xacro`, `common.xacro` | Görev 1 | kutu robotlar; GNSS yok |
| `src/campus_delivery_gazebo/config/bridge_heavy.yaml`, `bridge_agile.yaml` | Görev 1 | GNSS köprüsü yok |
| `src/campus_delivery_gazebo/data/campus_design.yaml`, `config/campus_layout.yaml`, `worlds/south_campus.sdf` | Görev 1 | kapı 0.70 m; dünyada GNSS konumu yok |
| `src/campus_delivery_navigation/config/robots.yaml` | Görev 3 | eski gövde ve iz ölçüleri |
| `src/campus_delivery_navigation/test/test_template.py` | Görev 3 | kapı 0.70 m, gövde boyu ≥ eni |
| `src/campus_delivery_slam/maps/campus.pgm`, `campus.yaml`, `config/mapping_tour.yaml` | Görev 2 | 0.70 m kapılı plan haritası ve tur |

`src/campus_delivery_slam/test/test_robot_specs.py` (Görev 2) yedeklenmedi: yalnız beklenen ölçüler
değişti, geri dönülürse eski değerlere (heavy 1.00 × 0.75, agile 0.42 × 0.32) çevrilmeli; eski hâli
git geçmişinde. `campus_delivery_gazebo/tools/build_layout.py` artık robot ölçülerini `robots.yaml`'dan
okuduğu için iki robot takımıyla da çalışır.

**Kutu robotlara dönmek** (depo kökünden):

```bash
cp -r legacy/box_robots/src/. src/
colcon build --symlink-install
```

`src/campus_delivery_description/meshes/` kalabilir; kutu robotlar onu kullanmaz.
