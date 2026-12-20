# Dar koridor kapılı dünya (2026-12-20'ye kadar)

2026-12-20'de uzun merdivenle 1. Erkek Yurdu arasındaki koridor kapısı 0.84 m'den 1.80 m'ye
açıldı ([docs/KAMPUS_PLANI.md](../../docs/KAMPUS_PLANI.md) §6.7). Buradaki dosyalar o değişiklikten
hemen önceki hâller, `main` dalının 56d7660 commit'iyle bayt bayt aynı.

| Dosya | Ne |
|---|---|
| `src/campus_delivery_gazebo/data/campus_design.yaml` | koridor kapısı 0.84 m (yalnız agile) |
| `src/campus_delivery_gazebo/config/campus_layout.yaml` | yerleşim |
| `src/campus_delivery_gazebo/worlds/south_campus.sdf` | Gazebo dünyası |
| `src/campus_delivery_slam/maps/campus.{pgm,yaml}` | plan haritası (Görev 2) |

Geri dönmek için (repo kökünden):

```bash
cp -r legacy/narrow_corridor_gate/src/. src/
colcon build --symlink-install --packages-select campus_delivery_gazebo campus_delivery_slam
```

`test_world.py` ve `test_gates.py` 1.80 m'lik kapıyı bekler; geri dönünce o iki test başarısız olur.
