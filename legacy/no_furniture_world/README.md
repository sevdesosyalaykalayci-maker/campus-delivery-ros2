# Sokak eşyasız dünya (2026-12-18'e kadar)

2026-12-18'de dünyaya uydurma sokak eşyaları (66 lamba direği, 40 bank, 20 çöp kutusu, 55 çim
ağacı) ve ikinci dar geçit (merdivenle 1. Erkek Yurdu arasındaki koridorda 0.84 m kapılı çit)
eklendi ([docs/KAMPUS_PLANI.md](../../docs/KAMPUS_PLANI.md) §6.7). Buradaki dosyalar o değişiklikten
hemen önceki hâller, `gorev1-robot/panther-jackal` dalının 017689b commit'iyle bayt bayt aynı
(git aynı içeriği bir kez saklar, depo büyümez).

| Dosya | Ne |
|---|---|
| `src/campus_delivery_gazebo/data/campus_design.yaml` | `furniture` ve koridor kapısı yok |
| `src/campus_delivery_gazebo/config/campus_layout.yaml` | eşyasız yerleşim |
| `src/campus_delivery_gazebo/worlds/south_campus.sdf` | eşyasız Gazebo dünyası |
| `src/campus_delivery_slam/maps/campus.{pgm,yaml}` | eşyasız plan haritası (Görev 2) |
| `src/campus_delivery_slam/config/mapping_tour.yaml` | eşyasız haritalama turu (Görev 2) |

Geri dönmek için (repo kökünden):

```bash
cp -r legacy/no_furniture_world/src/. src/
colcon build --symlink-install --packages-select campus_delivery_gazebo campus_delivery_slam
```

Ya da yalnız eşyaları kapatmak için `campus_design.yaml`'dan `furniture` bölümünü silip
dünyayı yeniden üretin (KAMPUS_PLANI §7).
