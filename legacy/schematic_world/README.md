# Şematik dünya yedeği

Gerçek ölçekli Güney Kampüs dünyasına geçerken (Görev 1, H2 —
[docs/KAMPUS_PLANI.md](../../docs/KAMPUS_PLANI.md) §6) koordinatları değişen dosyaların
**eski hâlleri**. Takım kararına göre geri dönmek ya da karşılaştırmak için silinmedi; klasör
yapısı depodaki yerlerini birebir izler. `COLCON_IGNORE` sayesinde derlemeye girmez.

| Dosya | Sahibi | Eski dünyada ne idi |
|---|---|---|
| `src/campus_delivery_gazebo/config/campus_layout.yaml` | Görev 1 | 92 × 78 m şematik plan |
| `src/campus_delivery_gazebo/worlds/south_campus.sdf` | Görev 1 | ondan üretilen Gazebo dünyası |
| `src/campus_delivery_navigation/config/closures.yaml` | Görev 3 | kapatılabilir yollar |
| `src/campus_delivery_navigation/config/speed_zones.yaml` | Görev 3 | yavaş bölgeler |
| `src/campus_delivery_navigation/config/pedestrians.yaml` | Görev 3 | yürüyen öğrenciler |
| `src/campus_delivery_navigation/config/bays.yaml` | Görev 3 | depo önündeki duruş noktaları |
| `src/campus_delivery_navigation/test/test_barriers.py` | Görev 3 | depo duvarını y = −12 sabitiyle denetleyen test |
| `src/campus_delivery_slam/config/mapping_tour.yaml` | Görev 2 | haritalama turu |
| `src/campus_delivery_slam/maps/campus.pgm`, `campus.yaml` | Görev 2 | kayıtlı harita (Deney A) |

Konum adları (`distribution_center`, `library` …), bölge adları (`square_center`,
`garden_gate` …) ve senaryolar iki dünyada da aynı; yalnız koordinatlar değişti.

**Eski dünyaya dönmek** (depo kökünden):

```bash
cp -r legacy/schematic_world/src/. src/
colcon build --symlink-install
```

Tek bir dosyayı karşılaştırmak için örneğin:

```bash
diff legacy/schematic_world/src/campus_delivery_navigation/config/closures.yaml \
     src/campus_delivery_navigation/config/closures.yaml
```

Aynı içerik git geçmişinde de var (`202c921`, gerçek ölçekli dünyadan önceki main).
