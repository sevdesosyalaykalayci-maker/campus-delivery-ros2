# Prompt: ME 48B kampüs teslimat demosunun 4 pencereli simülasyon videosunu çek

> Bu metni olduğu gibi bir Claude Code oturumuna yapıştır. Betikler ve ayar dosyaları repoda bu dosyanın
> yanında, `tools/video_kit/` klasöründe; içerikleri aşağıdaki Ek A'daki dosyaların aynısıdır.

---

## 0. Görev özeti

Sen bir Ubuntu 24.04 makinesinde, `campus-delivery-ros2` reposuyla (ROS 2 Jazzy + Gazebo Harmonic / gz-sim 8 +
Nav2 + AMCL) çalışan bir Claude'sun. Amacın, iki robotlu kampüs teslimat demosunun (`three_stop_demo`)
**tek bir 1920×1080 videosunu** çekmek. Ekran 2×2 bölünmüş olacak:

| Konum | İçerik | Kaynak |
|---|---|---|
| Sol üst | Robotların haritası: harita, AMCL pozu, AMCL parçacıkları, Nav2 planlanan yolları (kalın), teslimat noktaları | RViz 2, `map_view.rviz`, TopDownOrtho |
| Sağ üst | Simülasyonun kuşbakışı görüntüsü, RViz ile **aynı alan ve aynı yön** | Gazebo GUI istemcisi, `gz_overview.config` |
| Sol alt | `heavy` robotu (Clearpath Panther) arkadan-yukarıdan takip eden kamera | Gazebo GUI istemcisi, `gz_heavy.config` |
| Sağ alt | `agile` robotu (Clearpath Jackal) arkadan-yukarıdan takip eden kamera | Gazebo GUI istemcisi, `gz_agile.config` |

Videoda şunlar **mutlaka** görünmeli:
1. `heavy` ağır koliyi kendi teslimat noktasına bırakıyor (demo her zaman bunu yapar; yer seed'e bağlı).
2. `agile` iki hafif koliyi `heavy`'den alıp kendi iki noktasına götürüyor.
3. Robotlar **yayaların arasından** geçiyor (meydan bölgesi). Takip kameralarında yaya görünmeli.
4. Robotların bütün rotası RViz ve Gazebo üstten görünümde **baştan sona pencerenin içinde** kalmalı.

Son çıktı: ham kayıttan kırpılmış, etiketli, ~10× hızlandırılmış, 1–2 dakikalık bir `.mp4`
(H.264, yuv420p, faststart, < 20 MB). Videoyu slayta koyma; sadece dosyayı teslim et.

## 1. Kurallar (önce bunları oku)

- **Kullanıcının bilgisayarında çalışıyorsun.** Kayıt sırasında ekranda ne varsa videoya girer. Kayda başlamadan
  kullanıcıya "kayıt bitene kadar (~20–25 dk) bilgisayara dokunma" de.
- **İzole ortam.** Her ROS/Gazebo süreci şu değişkenlerle çalışır, böylece ekip arkadaşlarının veya kullanıcının
  başka simülasyonlarıyla karışmaz:
  `ROS_DOMAIN_ID=77 GZ_PARTITION=claudetest ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET GZ_IP=127.0.0.1`
- **`pgrep`/`pkill` tuzağı (çok önemli).** `pgrep -f "map_view.rviz"` gibi bir desen, o deseni **komut satırında
  içeren kendi Bash kabuğunu da** bulur ve öldürür. Desen metnini asla doğrudan Bash aracına yazma. Süreçleri
  sadece yardımcı betiklerle durdur: `kill77.sh` (her şey), `stop_gui.sh NAME`, `stop_rviz.sh`. Bu betikleri
  çağıran komutun kendisinde `gz_overview.config`, `map_view.rviz` gibi metinler geçmesin.
- Uzun süren her komutu (simülasyon kurulumu ~2–4 dk, kayıt ~20 dk) arka planda çalıştır, bitince bildirim bekle,
  dosyayı yoklama (poll) yapma.
- Repoya commit/push yapma; bu iş sadece yerel bir video üretir.
- Emin olmadığın bir yer varsa tahmin etme; ekran görüntüsü alıp bak.

## 2. Ortam kontrolü

```bash
echo $DISPLAY                     # genelde :1 (GNOME, X11). Wayland ise x11grab çalışmaz: kullanıcıya X11 oturumu açtır.
xdpyinfo | grep dimensions        # 1920x1080 bekleniyor; farklıysa place.py/compose.sh kırpma değerlerini yeniden ölç
ls ~/campus-delivery-ros2/install/setup.bash   # repo derlenmiş olmalı (main dalı, colcon build --symlink-install)
which ffmpeg gz rviz2
python3 -c "import Xlib" || echo "python-xlib yok"
```

- `wmctrl` ve `xdotool` kurulu olmayabilir; pencere yerleştirme bu yüzden **python-xlib** ile yapılıyor.
  Yoksa: `python3 -m venv ~/videovenv && ~/videovenv/bin/pip install python-xlib` ve betikleri
  `PY=~/videovenv/bin/python` ile çalıştır. (venv'de pip yoksa `python3 -m venv --without-pip` + `get-pip.py`.)
- `/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf` etiket fontu olarak kullanılıyor; yoksa `fc-list` ile
  başka bir kalın font seç.
- Repo başka bir yerdeyse `REPO=/yol/campus-delivery-ros2` ver.

## 3. Kiti kur

Kit repoda: `tools/video_kit/`. `git pull` ile main'i güncelle, derle (`colcon build --symlink-install`), sonra
`K=~/campus-delivery-ros2/tools/video_kit` (repo başka yerdeyse `REPO=...` ve `K=$REPO/tools/video_kit`).
Çıktıları repo dışına yaz (ör. `~/campus_delivery_logs/video_out/`); ham kayıtlar yüzlerce MB olur, commit etme.
Kitteki dosyaları değiştirmek istersen (görünüm, seed'e göre ölçek) bir kopyasında çalış:
`cp -r $K ~/campus_delivery_logs/video_kit && K=~/campus_delivery_logs/video_kit`.

Dosyaların görevi:

| Dosya | Ne yapar |
|---|---|
| `kill77.sh` | Ortamında `ROS_DOMAIN_ID=77` veya `GZ_PARTITION=claudetest` olan her süreci öldürür, fastdds shm temizler. |
| `video_up.sh OUT` | Her şeyi sıfırdan açar: kill77 → bringup (GUI'siz Gazebo sunucusu, AMCL, iki Nav2 yığını, robotlar istasyonda) → iki Nav2 de "active" olana kadar bekler → yayalar → `windows_up.sh`. Sonunda `UP_DONE`. |
| `windows_up.sh OUT` | Sadece 4 pencereyi (yeniden) açar: RViz, üstten Gazebo, agile takip, heavy takip; takip modunu açar; pencereleri 2×2 yerleştirir. Sonunda `WIN_DONE`. Sim çalışırken görünüm ayarını değiştirdiysen bunu çalıştır. |
| `place.py` | X11 EWMH ile pencereleri GNOME çalışma alanına (üst çubuk ve dock hariç) 2×2 yerleştirir, başlık çubuklarını kaldırır. |
| `record_run.sh OUT SEED` | ffmpeg ile tüm ekranı 15 fps kaydeder, aynı anda `three_stop_demo`yu verilen seed ile koşar, demo bitince kaydı durdurur. `REC_DONE`. |
| `compose.sh RAW OUT HIZ [a,b]` | Ham kayıttan 4 pencerenin iç kısımlarını kırpar, 1920×1080 temiz 2×2 yapar, etiket ve "10x speed" yazısı ekler, hızlandırır. İsteğe bağlı `a,b` ham kayıttan saniye aralığı keser. |
| `rviz_restart.sh OUT` | Kayıt sürerken sadece RViz'i yeni görünümle yeniden açar (acil durum; boşluk sonradan kesilir). |
| `stop_gui.sh NAME`, `stop_rviz.sh` | Tek bir pencereyi durdurur. |

## 4. Senaryo seç (seed)

`three_stop_demo` 10 yerden 3'ünü seed ile rastgele ama tekrarlanabilir seçer: biri `heavy` için (ağır koli,
aynı zamanda aktarma noktası), ikisi `agile` için (yakın olan önce). Liste ve koordinatlar:
`src/campus_delivery_tasks/config/three_stop_demo.yaml` ve `src/campus_delivery_gazebo/config/campus_layout.yaml`.
Çizim mantığı `three_stop_demo.py` içindeki `draw_stops()`: `random.Random(seed).sample(sorted(places), 3)`,
`heavy` = ilk `narrow_only` olmayan yer, `light` = kalanlar (`narrow_only` en sona, sonra uzaklığa göre).

Yerler (harita çerçevesi, metre):
istasyon (37.5, −15.0); robot başlangıçları heavy (24, −24), agile (20, −27);
square (10, −2); square_north (12, 28); albert_long_hall (−1.2, −49.6); dining_hall (31.4, −26.8);
cafe_front (60.5, −18.5); library (53.0, 12.2); library_back (85.5, 2.0); student_center (40.3, 47.7);
parking_lot (72, 40); garden_cafe (71, −25.2, dar kapı, sadece agile).

Yayalar (`src/campus_delivery_navigation/config/pedestrians.yaml`), ileri-geri yürürler:
meydanda ped_2 (−3,10)↔(−3,−5), ped_3 (−16,−9)↔(8,3), ped_12 (18,−7)↔(27,6), ped_13 (−20,20)→(5,20)→(20,0),
ped_14 (−25,−20)↔(−5,−30); yemekhane kuzeyi ped_6 (24,−13)↔(29.2,−10); kütüphane ped_10 (59,15)↔(52.1,19);
öğrenci merkezi ped_5 (35.3,54.5)↔(47.3,44.5); Albert Long Hall ped_9 (−5.6,−52.5)↔(1,−44.9);
cafe ped_4 (58,−21.8)↔(70,−33.8). `attentive: false` olanlar (2, 3, 6, 10, 12, 8) telefona bakar, robotu fark etmez.

Seed'leri dosyayı çalıştırmadan listelemek için:

```bash
python3 - <<'EOF'
import random, math
P = sorted("dining_hall library student_center albert_long_hall garden_cafe cafe_front square square_north parking_lot library_back".split())
L = {'albert_long_hall':(-1.2,-49.6),'dining_hall':(31.4,-26.8),'student_center':(40.3,47.7),'library':(53,12.2),
     'garden_cafe':(71,-25.2),'square':(10,-2),'square_north':(12,28),'parking_lot':(72,40),'library_back':(85.5,2),
     'cafe_front':(60.5,-18.5)}
for s in range(200):
    p = random.Random(s).sample(P, 3); h = next(x for x in p if x != 'garden_cafe')
    l = sorted((x for x in p if x != h), key=lambda x: (x == 'garden_cafe', math.dist(L[h], L[x])))
    if h in ('square', 'square_north'): print(s, h, l)
EOF
```

Öneriler (meydan yayaları + heavy teslimatı görünür):
- **seed 11**: heavy → square, agile → square_north, student_center. (Önerilen; denendi, 3/3, sim süresi 6:37.)
- seed 40: heavy → square, agile → square_north, albert_long_hall (rota uzun ve dikey; ölçeği küçült).
- seed 27: heavy → square, agile → square_north, library.
- seed 1 (eski video): heavy → dining_hall, agile → cafe_front, library. Yayalar rotada değil, **kullanma**.

> Kayıttan önce (isteğe bağlı ama tavsiye): pencereler olmadan (`video_up.sh` yerine sadece bringup + yayalar) seed'i
> bir kez koş ve `/pedestrians/poses` ile robot konumlarından en küçük robot–yaya mesafesini hesapla. 3 m altına
> inen anlar yoksa başka seed dene.

## 5. Görünümü rotaya göre ayarla (kayıttan ÖNCE)

Önceki denemede en büyük hata buydu: görünüm sadece başlangıç alanına göre ayarlanmıştı, agile kuzeye gidince
RViz'in dışına çıktı, kayıt sırasında RViz yeniden başlatılmak zorunda kalındı. **Rotanın tamamını** kapsa.

1. Sınır kutusu: istasyon + iki başlangıç noktası + seçilen 3 yer, her yöne +8 m pay.
   seed 11 için x ≈ 2…48, y ≈ −35…56 → merkez (25, 10), boy ~91 m.
2. **RViz** (`map_view.rviz`, `Views: Current: Class: rviz_default_plugins/TopDownOrtho`): `X`, `Y` = merkez,
   `Scale` = metre başına piksel. RViz'in çizim alanı yaklaşık 748×421 piksel (960×540 pencerede menü, araç çubuğu
   ve durum çubuğu düşünce). Yani `Scale ≤ min(748/genişlik, 421/boy)`. seed 11: 421/91 ≈ 4.6 → **4.7** civarı
   (kitte X 25, Y 10, Scale 4.7 ayarlı). `Angle` 0 kalsın: +x sağa, +y yukarı.
3. **Gazebo üstten** (`gz_overview.config`, `MinimalScene` içindeki `<camera_pose>x y z roll pitch yaw</camera_pose>`):
   `x y` = aynı merkez, `pitch 1.5707` (dik aşağı), `yaw 1.5707` (böylece +x sağa, +y yukarı, RViz ile aynı).
   `z` yüksekliği görünen alanı belirler; kitte 75 m. Bu değer **kalibre edilmedi**: açınca ekran görüntüsü al,
   RViz ile aynı binaların aynı yerde olduğuna bak, gerekirse `z`'yi değiştirip `windows_up.sh` ile pencereleri
   yeniden aç. 100 m'de yayalar birkaç piksellik nokta olur; 45–75 m arası iyi.
4. **Takip kameraları** (`gz_heavy.config`, `gz_agile.config`, `CameraTracking` eklentisi):
   `<follow_target>heavy|agile</follow_target>`, `<follow_offset>-3.5 0 3.5</follow_offset>` (heavy),
   `-2.5 0 2.5` (agile), `<follow_pgain>0.05</follow_pgain>`. Ofset robotun gövde çerçevesinde: x negatif =
   arkasında, z = yükseklik. Daha alçak/yakın = robot ve yayalar daha büyük, ama binalar görüşü kapatabilir.
   İlk denemedeki −6 0 10 çok yüksekti (kullanıcı "alçaltalım" dedi).
5. RViz'de yollar: `heavy plan` ve `agile plan` `Line Width: 0.8` (0.06 görünmüyordu), heavy turuncu, agile mavi.

## 6. Bilinen Gazebo tuzakları (deneyerek bulundu)

- Gazebo GUI'yi sunucudan ayrı aç: `gz sim -g --gui-config DOSYA`. Bringup `gui:=false` ile başsız sunucu açar.
- Konfigürasyondaki `<follow_target>` **tek başına takibi başlatmaz**; eklenti hedefi okur ama `trackMode`
  `NONE` kalır (gz-gui8 `CameraTracking.cc`).
- `/gui/follow` bir **servis**: birden çok GUI açıkken istek sadece birine gider (genelde en son açılana), hangisi
  olduğu güvenilmez. Kullanma.
- **Çözüm:** her GUI hedefini kendi config'inden okusun, sonra hepsine birden giden **topic**'e boş hedefli bir
  mesaj at: `gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW'` (2 kez, 2 s arayla).
  Her GUI kendi hedefini takip etmeye başlar. `windows_up.sh` bunu yapıyor.
- Config'teki pencere konumu GNOME tarafından yok sayılıyor; yerleştirme `place.py` ile.
- RViz'de sol paneli gizlemek için `Hide Left Dock` işe yaramadı; `Panels: []` işe yaradı.

## 7. Adım adım çalıştırma

```bash
K=~/campus_delivery_logs/video_kit
bash $K/video_up.sh ~/campus_delivery_logs/video_out/up     # arka planda; ~3-4 dk; "nav active: 2", "UP_DONE"
```

Sonra ekran görüntüsü al ve **dikkatle bak**:

```bash
ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -video_size 1920x1080 -i :1 -frames:v 1 -vf scale=960:-1 /tmp/shot.png
```

Kontrol listesi:
- [ ] 4 pencere 2×2, başlık çubuğu yok, üstte GNOME çubuğu ve solda dock dışında boşluk yok.
- [ ] Sol üst RViz: harita gri/siyah, robotlar istasyonda, teslimat noktası etiketleri görünüyor, sol panel yok.
- [ ] Sağ üst: aynı bölge, aynı yön (binalar RViz ile aynı köşelerde).
- [ ] Sol alt arkadan **heavy** (büyük, 4 tekerlekli, üstünde koliler), sağ alt arkadan **agile** (küçük mavi).
      İkisi ters ise `place.py`'deki `order` satırını değiştir (açılış sırası: overview, agile, heavy).
- [ ] Takip kamerası varsayılan pozda kaldıysa (robot yok, sabit sahne) `windows_up.sh`'yi tekrar çalıştır.

Görünümü değiştirmen gerekirse sadece config'i düzenle ve `bash $K/windows_up.sh OUT` (sim yeniden başlamaz).

Hepsi doğruysa kullanıcıya "kayıt başlıyor, ~20 dk dokunma" de ve kaydet:

```bash
bash $K/record_run.sh ~/campus_delivery_logs/video_out/rec 11     # arka planda; demo bitince REC_DONE
```

4 pencere açıkken simülasyon gerçek zamanın ~0.4 katı hızında ilerler: 6–7 dk'lık sim ≈ 17–19 dk kayıt.
Kayıt sürerken birkaç dakikada bir ekran görüntüsü alıp robotların pencerelerde kaldığını kontrol edebilirsin,
ama ekranla etkileşime geçme. `demo.log` ilerlemeyi gösterir (`heavy parcel delivered at ...`, `DONE: 3/3`).

## 8. Kurgu

```bash
cd ~/campus_delivery_logs/video_out/rec
bash $K/compose.sh screen_raw.mkv demo_4view.mp4 10            # 10× hız
ffprobe -v error -show_entries format=duration,size -of csv=p=0 demo_4view.mp4
```

- Kırpma değerleri (1920×1080 ekran, GNOME çalışma alanı 66,35 → 1854×1045, pencere 927×522):
  RViz iç alanı `crop=748:421:155:102`, Gazebo pencerelerinin 3B alanı `crop=841:473:X:Y` (sağ üst 1036:83,
  sol alt 109:605, sağ alt 1036:605). Ekran boyutu veya dock farklıysa bir kareden ölç:
  `ffmpeg -ss 60 -i screen_raw.mkv -frames:v 1 f.png` ve renk geçişlerinden kenarları bul.
- Kayıtta bozuk bir aralık varsa (ör. RViz yeniden açıldı) 4. argümanla kes: `... 10 1067.3,1079.7`.
- Dosya 20 MB'tan büyükse `-crf 25` ile yeniden kodla.
- Kontrol: 6 karelik bir temas sayfası çıkar ve bak:
  `ffmpeg -i demo_4view.mp4 -vf "select='not(mod(n\,500))',scale=640:360,tile=2x3" -frames:v 1 sheet.png`
  Robotlar her karede RViz ve üstten görünümde mi, takip kameraları doğru robotta mı, etiketler okunuyor mu?
- Etiketler: "Robots map (RViz)  AMCL pose, plans", "Simulation (Gazebo), top view", "heavy (Panther)",
  "agile (Jackal)", sağ altta "10x speed".

## 9. Bitiş

- `bash $K/kill77.sh` ile her şeyi kapat.
- Kullanıcıya videoyu gönder; süreyi, seed'i, demo sonucunu (`DONE: 3/3 ...` ve sim süresi) ve videoda neyin iyi,
  neyin zayıf olduğunu dürüstçe yaz (ör. "takip kamerasında sadece 2 yaya görünüyor").
- Slayta koyma; kullanıcı kendisi koyacak.

---

## Ek A: Kit dosyalarının tam içeriği

### `kill77.sh`

```bash
# kill every process of the isolated test (ROS_DOMAIN_ID 77 or GZ_PARTITION claudetest)
for p in $(pgrep -f "gz|ruby|ros|python3|bag|bridge|nav2|amcl|ekf|slam"); do
  [ "$p" = "$$" ] && continue; [ "$p" = "$PPID" ] && continue
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qE "^ROS_DOMAIN_ID=77$|^GZ_PARTITION=claudetest$" && kill -9 $p 2>/dev/null
done
source /opt/ros/jazzy/setup.bash; sleep 2; fastdds shm clean >/dev/null 2>&1
true
```

### `video_up.sh`

```bash
#!/bin/bash
# Bring up the 3-stop demo world for screen recording: headless server + bringup (AMCL, Nav2),
# then RViz (top-left) and three Gazebo GUI clients (overview, heavy follow, agile follow), and pedestrians.
# Usage: video_up.sh OUTDIR     (prints UP_DONE when everything is running)
OUT=$1; D=$(dirname "$(realpath "$0")")
bash $D/kill77.sh >/dev/null 2>&1
source /opt/ros/jazzy/setup.bash; source ${REPO:-$HOME/campus-delivery-ros2}/install/setup.bash
export ROS_DOMAIN_ID=77 GZ_PARTITION=claudetest ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET GZ_IP=127.0.0.1
export DISPLAY=${DISPLAY:-:1}
mkdir -p $OUT
ros2 launch campus_delivery_bringup bringup.launch.py gui:=false rviz:=false localization:=true start:=station fleet:=false > $OUT/bringup.log 2>&1 &
for i in $(seq 120); do [ $(grep -c "lifecycle_manager_navigation.*Managed nodes are active" $OUT/bringup.log) -ge 2 ] && break; sleep 3; done
echo "nav active: $(grep -c 'lifecycle_manager_navigation.*Managed nodes are active' $OUT/bringup.log)"
ros2 launch campus_delivery_navigation pedestrians.launch.py > $OUT/pedestrians.log 2>&1 &
sleep 20
bash $D/windows_up.sh $OUT | tail -1
echo UP_DONE
```

### `windows_up.sh`

```bash
#!/bin/bash
# (Re)start the 4 windows on a running sim: RViz map, Gazebo overview, Gazebo follow heavy, Gazebo follow agile.
# Each follow GUI reads its target and offset from its config (follow_target/follow_offset); a single
# /gui/track message with track_mode FOLLOW (no target name) then switches every follow GUI into follow
# mode with its own target. (/gui/follow is a service and would reach only one GUI.)
OUT=$1; D=$(dirname "$(realpath "$0")")
source /opt/ros/jazzy/setup.bash; source ${REPO:-$HOME/campus-delivery-ros2}/install/setup.bash
export ROS_DOMAIN_ID=77 GZ_PARTITION=claudetest ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET GZ_IP=127.0.0.1
export DISPLAY=${DISPLAY:-:1}
mkdir -p $OUT
for v in overview heavy agile; do bash $D/stop_gui.sh $v; done
bash $D/stop_rviz.sh
sleep 5
rviz2 -d $D/map_view.rviz --ros-args -p use_sim_time:=true > $OUT/rviz.log 2>&1 &
sleep 4
gz sim -g --gui-config $D/gz_overview.config > $OUT/gz_overview.log 2>&1 &
sleep 8
gz sim -g --gui-config $D/gz_agile.config > $OUT/gz_agile.log 2>&1 &
sleep 8
gz sim -g --gui-config $D/gz_heavy.config > $OUT/gz_heavy.log 2>&1 &
sleep 12
for i in 1 2; do
  gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW'
  sleep 2
done
${PY:-python3} $D/place.py | tail -1
echo WIN_DONE
```

### `place.py`

```python
# Move the 4 windows into a 2x2 grid inside the GNOME work area, without title bars.
import sys, time
from Xlib import display, X, protocol
d=display.Display(); r=d.screen().root
A=lambda n: d.intern_atom(n)
wa=r.get_full_property(A('_NET_WORKAREA'),X.AnyPropertyType).value[:4]
x0,y0,W,H=[int(v) for v in wa]; w,h=W//2,H//2
print('workarea',x0,y0,W,H)
def name(win):
    for p in ('_NET_WM_NAME','WM_NAME'):
        v=win.get_full_property(A(p),X.AnyPropertyType)
        if v: return v.value.decode('utf-8','ignore') if isinstance(v.value,bytes) else str(v.value)
    return ''
def pid(win):
    v=win.get_full_property(A('_NET_WM_PID'),X.AnyPropertyType); return v.value[0] if v else None
wins=[d.create_resource_object('window',i) for i in r.get_full_property(A('_NET_CLIENT_LIST'),X.AnyPropertyType).value]
rviz=[x for x in wins if 'RViz' in name(x) or name(x).startswith('map_view')]
gz=sorted([x for x in wins if name(x)=='Gazebo Sim'],key=pid)
print('rviz',[name(x) for x in rviz],'gz',len(gz))
g=gz[-3:]; order=rviz[-1:]+[g[0],g[2],g[1]]   # started overview, agile, heavy: TR overview, BL heavy, BR agile
slots=[(x0,y0),(x0+w,y0),(x0,y0+h),(x0+w,y0+h)]
for win,(x,y) in zip(order,slots):
    # no decorations
    win.change_property(A('_MOTIF_WM_HINTS'),A('_MOTIF_WM_HINTS'),32,[2,0,0,0,0])
    st=A('_NET_WM_STATE')
    for s in ('_NET_WM_STATE_MAXIMIZED_VERT','_NET_WM_STATE_MAXIMIZED_HORZ'):
        ev=protocol.event.ClientMessage(window=win,client_type=st,data=(32,[0,A(s),0,1,0]))
        r.send_event(ev,event_mask=X.SubstructureRedirectMask|X.SubstructureNotifyMask)
    d.flush(); time.sleep(0.2)
    win.configure(x=x,y=y,width=w,height=h); win.map()
    ev=protocol.event.ClientMessage(window=win,client_type=A('_NET_ACTIVE_WINDOW'),data=(32,[2,X.CurrentTime,0,0,0]))
    r.send_event(ev,event_mask=X.SubstructureRedirectMask|X.SubstructureNotifyMask)
    d.flush(); time.sleep(0.3)
    win.configure(x=x,y=y,width=w,height=h); d.flush()
print('placed',len(order), 'grab', f'{W}x{H}+{x0},{y0}')
```

### `record_run.sh`

```bash
#!/bin/bash
# record_run.sh OUTDIR SEED : record the whole screen while the three-stop demo runs
OUT=$1; SEED=${2:-1}
source /opt/ros/jazzy/setup.bash; source ${REPO:-$HOME/campus-delivery-ros2}/install/setup.bash
export ROS_DOMAIN_ID=77 GZ_PARTITION=claudetest ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET GZ_IP=127.0.0.1
export DISPLAY=${DISPLAY:-:1}
mkdir -p $OUT
ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -framerate 15 -video_size 1920x1080 -i :1 \
  -c:v libx264 -preset ultrafast -crf 20 -pix_fmt yuv420p $OUT/screen_raw.mkv < /dev/null &
FF=$!
sleep 3
timeout 3000 ros2 run campus_delivery_tasks three_stop_demo --ros-args -p seed:=$SEED > $OUT/demo.log 2>&1
sleep 5
kill -INT $FF; wait $FF
echo REC_DONE
```

### `compose.sh`

```bash
#!/bin/bash
# compose.sh RAW OUT SPEED : crop the 4 windows out of the screen recording, build a clean 2x2 1920x1080 video with labels
RAW=$1; OUT=$2; SP=${3:-10}; CUT=$4   # CUT: optional "a,b" seconds of the raw to drop
PRE=""; [ -n "$CUT" ] && PRE="select='not(between(t\,${CUT%,*}\,${CUT#*,}))',setpts=N/15/TB,"
F=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf
lab() { echo "drawtext=fontfile=$F:text='$1':x=14:y=12:fontsize=26:fontcolor=white:box=1:boxcolor=0x14213D@0.75:boxborderw=8"; }
ffmpeg -loglevel error -y -i $RAW -filter_complex "
[0:v]${PRE}setpts=PTS/$SP,fps=30,split=4[a][b][c][d];
[a]crop=748:421:155:102,scale=960:540,$(lab 'Robots map (RViz)  AMCL pose, plans')[tl];
[b]crop=841:473:1036:83,scale=960:540,$(lab 'Simulation (Gazebo), top view')[tr];
[c]crop=841:473:109:605,scale=960:540,$(lab 'heavy (Panther)')[bl];
[d]crop=841:473:1036:605,scale=960:540,$(lab 'agile (Jackal)')[br];
[tl][tr]hstack[top];[bl][br]hstack[bot];[top][bot]vstack,
drawtext=fontfile=$F:text='${SP}x speed':x=w-tw-16:y=h-th-14:fontsize=28:fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=8[v]" \
 -map "[v]" -c:v libx264 -preset slow -crf 22 -pix_fmt yuv420p -movflags +faststart $OUT
```

### `rviz_restart.sh`

```bash
#!/bin/bash
D=$(dirname "$(realpath "$0")"); OUT=$1
bash $D/stop_rviz.sh
source /opt/ros/jazzy/setup.bash; source ${REPO:-$HOME/campus-delivery-ros2}/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET DISPLAY=${DISPLAY:-:1}
date +%s.%N > $OUT/rviz_restart_t0
rviz2 -d $D/map_view.rviz --ros-args -p use_sim_time:=true > $OUT/rviz2.log 2>&1 &
sleep 6
${PY:-python3} $D/place.py | tail -1
date +%s.%N > $OUT/rviz_restart_t1
echo RVIZ_DONE
```

### `stop_gui.sh`

```bash
#!/bin/bash
# stop_gui.sh NAME : kill the Gazebo GUI client started with gz_NAME.config (and its child)
NAME=$1
for p in $(pgrep -f "gz_${NAME}.config"); do
  [ "$p" = "$$" ] && continue
  pkill -9 -P $p 2>/dev/null; kill -9 $p 2>/dev/null
done
true
```

### `stop_rviz.sh`

```bash
#!/bin/bash
# stop the RViz started with map_view.rviz
for p in $(pgrep -f "map_view.rviz"); do
  [ "$p" = "$$" ] && continue
  kill -9 $p 2>/dev/null
done
true
```

### `gz_heavy.config`

```xml
<?xml version="1.0"?>
<!-- Quick start dialog -->
<dialog name="quick_start" show_again="false"/>
<!-- Window -->
<window>
  <width>960</width>
  <height>540</height>
  <position_x>0</position_x>
  <position_y>540</position_y>
  <style
    material_theme="Light"
    material_primary="DeepOrange"
    material_accent="LightBlue"
    toolbar_color_light="#f3f3f3"
    toolbar_text_color_light="#111111"
    toolbar_color_dark="#414141"
    toolbar_text_color_dark="#f3f3f3"
    plugin_toolbar_color_light="#bbdefb"
    plugin_toolbar_text_color_light="#111111"
    plugin_toolbar_color_dark="#607d8b"
    plugin_toolbar_text_color_dark="#eeeeee"
  />
  <menus>
    <drawer default="false">
    </drawer>
  </menus>
  <dialog_on_exit>false</dialog_on_exit>
</window>
<!-- GUI plugins -->
<!-- 3D scene -->
<plugin filename="MinimalScene" name="3D View">
  <gz-gui>
    <title>3D View</title>
    <property type="bool" key="showTitleBar">false</property>
    <property type="string" key="state">docked</property>
  </gz-gui>
  <engine>ogre2</engine>
  <scene>scene</scene>
  <ambient_light>0.4 0.4 0.4</ambient_light>
  <background_color>0.8 0.8 0.8</background_color>
  <camera_pose>20 -35 10 0 0.9 1.57</camera_pose>
</plugin>
<!-- Plugins that add functionality to the scene -->
<plugin filename="GzSceneManager" name="Scene Manager">
  <gz-gui>
    <property key="resizable" type="bool">false</property>
    <property key="width" type="double">5</property>
    <property key="height" type="double">5</property>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>
<plugin filename="InteractiveViewControl" name="Interactive view control">
  <gz-gui>
    <property key="resizable" type="bool">false</property>
    <property key="width" type="double">5</property>
    <property key="height" type="double">5</property>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>
<plugin filename="CameraTracking" name="Camera Tracking">
  <follow_target>heavy</follow_target>
  <follow_offset>-3.5 0 3.5</follow_offset>
  <follow_pgain>0.05</follow_pgain>
  <gz-gui>
    <property key="resizable" type="bool">false</property>
    <property key="width" type="double">5</property>
    <property key="height" type="double">5</property>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>
<!-- World control -->
<!-- World statistics -->
<!-- Insert simple shapes -->
<!-- Insert lights -->
<!-- Translate / rotate -->
<!-- Screenshot -->
<!-- Copy/Paste -->
<!-- Inspector -->
<!-- Entity tree -->
```

### `gz_agile.config`

```xml
<?xml version="1.0"?>
<!-- Quick start dialog -->
<dialog name="quick_start" show_again="false"/>
<!-- Window -->
<window>
  <width>960</width>
  <height>540</height>
  <position_x>960</position_x>
  <position_y>540</position_y>
  <style
    material_theme="Light"
    material_primary="DeepOrange"
    material_accent="LightBlue"
    toolbar_color_light="#f3f3f3"
    toolbar_text_color_light="#111111"
    toolbar_color_dark="#414141"
    toolbar_text_color_dark="#f3f3f3"
    plugin_toolbar_color_light="#bbdefb"
    plugin_toolbar_text_color_light="#111111"
    plugin_toolbar_color_dark="#607d8b"
    plugin_toolbar_text_color_dark="#eeeeee"
  />
  <menus>
    <drawer default="false">
    </drawer>
  </menus>
  <dialog_on_exit>false</dialog_on_exit>
</window>
<!-- GUI plugins -->
<!-- 3D scene -->
<plugin filename="MinimalScene" name="3D View">
  <gz-gui>
    <title>3D View</title>
    <property type="bool" key="showTitleBar">false</property>
    <property type="string" key="state">docked</property>
  </gz-gui>
  <engine>ogre2</engine>
  <scene>scene</scene>
  <ambient_light>0.4 0.4 0.4</ambient_light>
  <background_color>0.8 0.8 0.8</background_color>
  <camera_pose>20 -35 10 0 0.9 1.57</camera_pose>
</plugin>
<!-- Plugins that add functionality to the scene -->
<plugin filename="GzSceneManager" name="Scene Manager">
  <gz-gui>
    <property key="resizable" type="bool">false</property>
    <property key="width" type="double">5</property>
    <property key="height" type="double">5</property>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>
<plugin filename="InteractiveViewControl" name="Interactive view control">
  <gz-gui>
    <property key="resizable" type="bool">false</property>
    <property key="width" type="double">5</property>
    <property key="height" type="double">5</property>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>
<plugin filename="CameraTracking" name="Camera Tracking">
  <follow_target>agile</follow_target>
  <follow_offset>-2.5 0 2.5</follow_offset>
  <follow_pgain>0.05</follow_pgain>
  <gz-gui>
    <property key="resizable" type="bool">false</property>
    <property key="width" type="double">5</property>
    <property key="height" type="double">5</property>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>
<!-- World control -->
<!-- World statistics -->
<!-- Insert simple shapes -->
<!-- Insert lights -->
<!-- Translate / rotate -->
<!-- Screenshot -->
<!-- Copy/Paste -->
<!-- Inspector -->
<!-- Entity tree -->
```

### `gz_overview.config`

```xml
<?xml version="1.0"?>
<!-- Quick start dialog -->
<dialog name="quick_start" show_again="false"/>
<!-- Window -->
<window>
  <width>960</width>
  <height>540</height>
  <position_x>960</position_x>
  <position_y>0</position_y>
  <style
    material_theme="Light"
    material_primary="DeepOrange"
    material_accent="LightBlue"
    toolbar_color_light="#f3f3f3"
    toolbar_text_color_light="#111111"
    toolbar_color_dark="#414141"
    toolbar_text_color_dark="#f3f3f3"
    plugin_toolbar_color_light="#bbdefb"
    plugin_toolbar_text_color_light="#111111"
    plugin_toolbar_color_dark="#607d8b"
    plugin_toolbar_text_color_dark="#eeeeee"
  />
  <menus>
    <drawer default="false">
    </drawer>
  </menus>
  <dialog_on_exit>false</dialog_on_exit>
</window>
<!-- GUI plugins -->
<!-- 3D scene -->
<plugin filename="MinimalScene" name="3D View">
  <gz-gui>
    <title>3D View</title>
    <property type="bool" key="showTitleBar">false</property>
    <property type="string" key="state">docked</property>
  </gz-gui>
  <engine>ogre2</engine>
  <scene>scene</scene>
  <ambient_light>0.4 0.4 0.4</ambient_light>
  <background_color>0.8 0.8 0.8</background_color>
  <camera_pose>25 10 75 0 1.5707 1.5707</camera_pose>
</plugin>
<!-- Plugins that add functionality to the scene -->
<plugin filename="GzSceneManager" name="Scene Manager">
  <gz-gui>
    <property key="resizable" type="bool">false</property>
    <property key="width" type="double">5</property>
    <property key="height" type="double">5</property>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>
<plugin filename="InteractiveViewControl" name="Interactive view control">
  <gz-gui>
    <property key="resizable" type="bool">false</property>
    <property key="width" type="double">5</property>
    <property key="height" type="double">5</property>
    <property key="state" type="string">floating</property>
    <property key="showTitleBar" type="bool">false</property>
  </gz-gui>
</plugin>

<!-- World control -->
<!-- World statistics -->
<!-- Insert simple shapes -->
<!-- Insert lights -->
<!-- Translate / rotate -->
<!-- Screenshot -->
<!-- Copy/Paste -->
<!-- Inspector -->
<!-- Entity tree -->
```

### `map_view.rviz`

```yaml
Panels: []
Visualization Manager:
  Class: ""
  Global Options:
    Fixed Frame: map
    Background Color: 48; 48; 48
    Frame Rate: 30
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: false
      Cell Size: 5
      Plane Cell Count: 20
    - Class: rviz_default_plugins/Map
      Name: merged map (/map)
      Enabled: true
      Topic:
        Value: /map
        Durability Policy: Transient Local
      Alpha: 0.8
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: false
    - Class: rviz_common/Group
      Name: campus markers (Task 1, campus_markers.py)
      Enabled: true
      Displays:
        - Class: rviz_default_plugins/MarkerArray
          Name: places, bays, narrow passages, closable zones
          Enabled: true
          Topic:
            Value: /campus/markers
            Durability Policy: Transient Local
        - Class: rviz_default_plugins/MarkerArray
          Name: robot labels, pedestrians
          Enabled: true
          Topic:
            Value: /campus/live_markers
        - Class: rviz_default_plugins/MarkerArray
          Name: delivery plans (/fleet/plans)
          Enabled: true
          Topic:
            Value: /campus/plan_markers
            Durability Policy: Transient Local
    - Class: rviz_common/Group
      Name: heavy
      Enabled: true
      Displays:
        - Class: rviz_default_plugins/RobotModel
          Name: heavy model
          Enabled: true
          Description Source: Topic
          Description Topic:
            Value: /heavy/robot_description
            Durability Policy: Transient Local
          TF Prefix: heavy
        - Class: rviz_default_plugins/LaserScan
          Name: heavy scan
          Enabled: true
          Topic:
            Value: /heavy/scan
            Reliability Policy: Best Effort
          Size (m): 0.05
          Color Transformer: FlatColor
          Color: 245; 128; 25
        - Class: rviz_default_plugins/Map
          Name: heavy SLAM map
          Enabled: false
          Topic:
            Value: /heavy/map
            Durability Policy: Transient Local
          Alpha: 0.5
        - Class: rviz_default_plugins/Map
          Name: heavy global costmap
          Enabled: false
          Color Scheme: costmap
          Topic:
            Value: /heavy/global_costmap/costmap
          Alpha: 0.4
        - Class: rviz_default_plugins/Map
          Name: heavy local costmap
          Enabled: true
          Color Scheme: costmap
          Topic:
            Value: /heavy/local_costmap/costmap
          Alpha: 0.5
        - Class: rviz_default_plugins/Path
          Name: heavy plan
          Enabled: true
          Topic:
            Value: /heavy/plan
          Color: 245; 128; 25
          Line Style: Billboards
          Line Width: 0.8
        - Class: rviz_default_plugins/Polygon
          Name: heavy footprint
          Enabled: true
          Topic:
            Value: /heavy/local_costmap/published_footprint
          Color: 245; 128; 25
    - Class: rviz_common/Group
      Name: agile
      Enabled: true
      Displays:
        - Class: rviz_default_plugins/RobotModel
          Name: agile model
          Enabled: true
          Description Source: Topic
          Description Topic:
            Value: /agile/robot_description
            Durability Policy: Transient Local
          TF Prefix: agile
        - Class: rviz_default_plugins/LaserScan
          Name: agile scan
          Enabled: true
          Topic:
            Value: /agile/scan
            Reliability Policy: Best Effort
          Size (m): 0.05
          Color Transformer: FlatColor
          Color: 25; 100; 230
        - Class: rviz_default_plugins/Map
          Name: agile SLAM map
          Enabled: false
          Topic:
            Value: /agile/map
            Durability Policy: Transient Local
          Alpha: 0.5
        - Class: rviz_default_plugins/Map
          Name: agile global costmap
          Enabled: false
          Color Scheme: costmap
          Topic:
            Value: /agile/global_costmap/costmap
          Alpha: 0.4
        - Class: rviz_default_plugins/Map
          Name: agile local costmap
          Enabled: true
          Color Scheme: costmap
          Topic:
            Value: /agile/local_costmap/costmap
          Alpha: 0.5
        - Class: rviz_default_plugins/Path
          Name: agile plan
          Enabled: true
          Topic:
            Value: /agile/plan
          Color: 25; 100; 230
          Line Style: Billboards
          Line Width: 0.8
        - Class: rviz_default_plugins/Polygon
          Name: agile footprint
          Enabled: true
          Topic:
            Value: /agile/local_costmap/published_footprint
          Color: 25; 100; 230
    - Class: nav2_rviz_plugins/ParticleCloud
      Name: heavy AMCL particles
      Enabled: true
      Topic:
        Value: /heavy/particle_cloud
        Reliability Policy: Best Effort
      Color: 230; 120; 40
      Shape: Arrow (Flat)
      Arrow Length: 0.3
    - Class: nav2_rviz_plugins/ParticleCloud
      Name: agile AMCL particles
      Enabled: true
      Topic:
        Value: /agile/particle_cloud
        Reliability Policy: Best Effort
      Color: 25; 100; 230
      Shape: Arrow (Flat)
      Arrow Length: 0.3
  Tools:
    - Class: rviz_default_plugins/Interact
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/Measure
    - Class: rviz_default_plugins/SetGoal
      Topic:
        Value: /heavy/goal_pose
    - Class: rviz_default_plugins/SetGoal
      Topic:
        Value: /agile/goal_pose
    - Class: rviz_default_plugins/PublishPoint
      Topic:
        Value: /clicked_point
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Name: Current View
      Scale: 4.7
      X: 25
      Y: 10
Window Geometry:
  X: 0
  Y: 0
  Width: 960
  Height: 540
  Hide Left Dock: true
  Hide Right Dock: true
  Displays:
    collapsed: true
```
