# Sepetsiz robotlar (2026-12-18'e kadar)

2026-12-18'de iki robota koli taşıyan kargo sepetleri eklendi ([docs/ROBOTLAR.md](../../docs/ROBOTLAR.md)
§7). Sepetler yalnız görsel; LiDAR'lar görmüyor. Buradaki xacro dosyaları o değişiklikten hemen
önceki hâller, `gorev1-robot/panther-jackal` dalının 017689b commit'iyle bayt bayt aynı (heavy'de
sepet yerine alçak turuncu kutu vardı, agile'da hiçbir şey yoktu).

Geri dönmek için (repo kökünden):

```bash
cp -r legacy/no_basket_robots/src/. src/
colcon build --symlink-install --packages-select campus_delivery_description
```

Eski Panther öncesi kutu robotlar ayrı: [legacy/box_robots/](../box_robots/).
