# GNSS'li robotlar yedeği

2026-12-21'de GNSS (Gazebo `navsat` sensörü, `/<ns>/gps/fix`) robotlardan ve dünyadan çıkarılırken
(Görev 1, ekip kararı; [docs/ROBOTLAR.md](../../docs/ROBOTLAR.md) §3) değişen dosyaların
**önceki hâlleri**. Klasör yapısı depodaki yerlerini birebir izler; `legacy/COLCON_IGNORE`
sayesinde derlemeye girmez. Dosyalar `main`'in `b780587` commit'indekilerle bayt bayt aynı.

| Dosya | Sahibi | Ne idi |
|---|---|---|
| `src/campus_delivery_description/urdf/common.xacro` | Görev 1 | `gnss` makrosu (navsat sensörü, `gps_link`) |
| `src/campus_delivery_description/urdf/heavy.urdf.xacro`, `agile.urdf.xacro` | Görev 1 | GNSS antenleri |
| `src/campus_delivery_gazebo/config/bridge_heavy.yaml`, `bridge_agile.yaml` | Görev 1 | `/<ns>/gps/fix` köprüsü |
| `src/campus_delivery_gazebo/scripts/generate_world.py`, `worlds/south_campus.sdf` | Görev 1 | NavSat sistemi ve `<spherical_coordinates>` |

`meshes/SOURCES.md` ve dokümanlardaki GNSS cümleleri yedeklenmedi; eski hâlleri git geçmişinde.

**GNSS'e dönmek** (depo kökünden):

```bash
cp -r legacy/gnss_robots/src/. src/
colcon build --symlink-install
```

Sonra `docs/INTERFACES.md`'ye `/<ns>/gps/fix` satırını geri ekleyin.
