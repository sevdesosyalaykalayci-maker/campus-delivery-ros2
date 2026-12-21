# Görev 4 — Hareketli depo ile teslimat: tasarım kararları

Bu belge Görev 4'te (görev atama + rota) **neyi, neden** yaptığımızı anlatır. Kodun nasıl
kullanılacağı [INTERFACES.md](INTERFACES.md)'de, günlük ilerleme [PROGRESS.md](PROGRESS.md)'de.
Dal: `gorev4-gorev-atama/hareketli-depo` (PR #6). İlk sabit liste sürümü: `gorev4-gorev-atama/hareketli-depo-v1`.

## 1. Özet

- **Depo sabit değil:** ağır robot (heavy) kolileri taşıyan hareketli depo. Önceden verilmiş bir saat
  çizelgesiyle duraktan durağa gidiyor.
- **Taşıyıcı:** çevik robot (agile) bir seferde en fazla **Y** koli alıyor (örnek görevde 3). Yükleme
  yalnızca depo bir durakta park halindeyken yapılabiliyor.
- **Amaç:** son kolinin teslim zamanını (makespan) en aza indirmek. Eşitlikte toplam yol kısa olan seçiliyor.
- **Çözüm:** ROS'tan bağımsız bir planlayıcı (`mobile_depot.py`) ve onu Gazebo/Nav2'de uygulayan bir düğüm
  (`mobile_depot_manager.py`). Planlayıcı üç katmanlı: turlara bölme → sabit turlar için kesin dinamik
  programlama → üstte yerel arama.
- **Dinamik mod:** koliler zamanla geliyor (başta 5, sonra her 20 s'de 1). Plan her seferde ve her yüklemede
  baştan yapılıyor, sadece ilk tur uygulanıyor (kayan ufuk).

## 2. Problem

**Girdiler** (`config/mobile_depot.yaml`, `config/mobile_depot_dynamic.yaml`):

| Girdi | Anlamı |
|-------|--------|
| `depot_schedule` | Durak listesi: `location`, `arrive`, `depart`. Depo `[arrive, depart]` arası o durakta. Son durakta `depart` yoksa depo orada kalır (∞) |
| `deliveries` | Teslimat noktaları (`campus_layout.yaml` konum adları), her biri varsayılan 1 koli |
| `carrier` | `capacity` (Y), `speed_mps`, `start_location`, `load_time_s`, `unload_time_s`, `return_to_depot`, `time_limit_s` |
| `dynamic` | `enabled`, `initial_parcels`, `every_s`, `max_parcels`, `seed`, `candidates` |

**Kısıtlar**

1. Bir turda en fazla Y koli.
2. Buluşma kuralı: agile durağa erken gelirse depoyu bekler. Yükleme (`load_time_s`) deponun **kalkışından
   önce bitmelidir**. Bitmeyecekse o durak o tur için kullanılamaz.
3. Depo durağı `narrow_only` bir konum olamaz (heavy dar geçitten geçemez).

**Varsayımlar** (bilerek basitleştirdik)

- Zamanlar görev başlangıcından itibaren sim saniyesi.
- Buluşma yalnızca deponun park ettiği duraklarda olur, yolda yakalama yok. Hareket halindeki robotu
  yakalamak hem planlamayı hem Nav2 tarafını çok zorlaştırırdı, kazancı da az.
- Seyahat süresi = mesafe / `speed_mps`. Mesafe varsayılan olarak Öklid. `distance_matrix` düğümüyle Nav2 yol
  uzunlukları verilebiliyor.
- Depo çizelgeye uyar. Gecikirse manager bunu algılar (bkz. 5).

Bu, **zamana bağlı, hareketli depolu kapasiteli araç rotalama problemi** (CVRP'nin bir türü). NP-zor, ama
bizim ölçekte (≤ 40 koli, ≤ 10 durak) iyi bir sezgisel + kesin alt problem yeterli.

## 3. Neden bu yaklaşım?

| Seçenek | Neden seçmedik / seçtik |
|---------|-------------------------|
| Mevcut `planning.py` (sabit depo, en ucuz ekleme + yerel arama) | Depo sabit varsayıyor, zaman pencereli yükleme yok. Yapısını örnek aldık (sezgisel başlangıç + yerel arama, takılabilir mesafe fonksiyonu) |
| Google OR-Tools CVRP | "Deponun yeri zamana göre değişiyor" kısıtını doğrudan ifade etmiyor. Her durak için kopya depo düğümleri + zaman pencereleriyle modellenebilir ama model büyür, hata ayıklaması zorlaşır, yeni bir bağımlılık gelir. İleride karşılaştırma için hâlâ iyi bir aday (TEAM_PLAN H4) |
| MILP (tam çözüm) | Küçük örneklerde mümkün, ama dinamik modda her yüklemede saniyeden kısa sürede cevap lazım |
| **Seçilen: tur bölme + kesin DP + yerel arama** | Problemin zor kısmı (hangi tur hangi durakta yüklenecek, tur içi sıra) sabit turlar için **kesin** çözülüyor. Sadece "hangi koli hangi turda" sezgisel. Hızlı (15 koli < 0,02 s), açıklanabilir, ROS'suz test edilebilir |

**ROS'tan bağımsız çekirdek:** planlayıcı saf Python. Bu sayede Gazebo açmadan birim test, kaba kuvvetle
karşılaştırma ve binlerce senaryoluk çevrimdışı deneme yapılabiliyor. Düğüm sadece "yürütücü".

## 4. Planlayıcı (`campus_delivery_tasks/mobile_depot.py`)

### 4.1 Tur içi sıra: Held-Karp

Bir turun noktalarını depodan başlayarak gezmenin en kısa sırası (açık TSP yolu). ≤ 3 noktada tüm
permütasyonlar denenir, ≤ 9 noktada Held-Karp (kesin), daha büyüklerde en yakın komşu + 2-opt. Sonuç her
bitiş noktası için ayrı tutulur. Sebebi: bir sonraki turun buluşma yolu, bu turun nerede bittiğine bağlı.
Önbellekte tutulur (`lru_cache`).

### 4.2 Sabit tur dizisi için dinamik programlama (`evaluate`)

Durum `(tur i, depo durağı w, son nokta j)` → (en erken bitiş zamanı, toplam mesafe). Her tur ve her durak
için önceki turun tüm bitiş durumlarından "bu durakta en erken yüklü çıkış" seçilir, ardından tur içi yollar
eklenir. **Neden kesin:** erken varmak hiçbir zaman kötü değil (gerekirse beklenir). Bu yüzden her durumda
sadece en erken zamanı tutmak yeterli. `return_to_depot` açıksa son turdan sonra bir depo buluşması daha eklenir.

### 4.3 Turlara bölme ve yerel arama (`plan`)

- **Başlangıç çözümleri:** ilk duraktan en yakın komşu sırası. Ayrıca merkez etrafında açıya göre süpürme
  (birkaç farklı başlangıç açısı, iki yön). Sıra, kapasiteye göre turlara bölünür.
- **Komşuluklar:** iki turun sırasını değiştir. Bir koliyi başka bir tura (ya da yeni tura) taşı. İki turdan
  birer koli takas et.
- İlk iyileşmede kabul. İyileşme kalmayınca ya da `time_limit_s` dolunca durulur.
- **Amaç fonksiyonu:** `bitiş + 0.001 × mesafe`. Küçük mesafe ağırlığı yalnızca eşitliği bozar.
  Böylece aynı sürede biten iki plandan yolu kısa olan seçilir.
- Kapasiteden büyük koli veya hiç buluşma bulunamayan koliler `rejected` listesine girer.

### 4.4 Ara yerden yeniden planlama (`replan_from`)

Dinamik mod ve aksaklıklar için: bekleyen kolileri "şu an buradayım, saat şu" durumundan baştan planlar.
Sadece `now`'dan sonra hâlâ kullanılabilir duraklar tutulur. `loading_at=w` verilirse ilk tur "şimdi w'de
yükle" olarak sabitlenir. **Düzeltme (3fa8d36):** w durağının kalan penceresi `[şimdi + yükleme, kalkış]`
sonraki turlar için de listede kalır. Bkz. 7.

## 5. ROS düğümü (`campus_delivery_tasks/mobile_depot_manager.py`)

Planı Gazebo'da uygular. Heavy'yi `navigate_to_pose` ile sürer, agile'ın teslimatlarını Görev 3'ün
`plan_executor`'ına `/fleet/plans` üzerinden yollar, durumu `/fleet/depot_mission`'a (JSON, transient local) yayınlar.

**Agile fazları:** `to_depot → waiting → loading → delivering → (returning) → done`. Dinamik modda ek olarak `idle`.

Simde karşılaştığımız her sorun bir tasarım kararına dönüştü:

| Karar | Neden (simde ne oldu) |
|-------|-----------------------|
| Görev, `plan_executor` `/fleet/plans`'a abone olunca başlar. Onaylanmayan plan `resend_after_s` (5 s) sonra tekrar gönderilir | İlk planlar executor bağlanmadan yayınlanıp kayboluyordu |
| **Üç ayrı poz:** depo durağın 2,5 m soluna park eder (`depot_offset_m`). Agile 2,5 m sağında yüklenir (`loading_offset_m`). Durağın kendisi o konuma yapılacak teslimata boş kalır | Agile deponun pozuna gidip heavy'yi tıkıyordu. Aynı konuma teslimat (D5) park halindeki depoya çarpıp sıkışıyordu |
| Depo park pozu bina cephelerinden en az `depot_clearance_m` (2,5 m) uzakta | Heavy student_center'da binaya yapışık park edip çıkarken "Start occupied" alıyordu |
| Agile yüklerken depo kalkmaz (kalkışı erteler) | Yükleme sürerken depo gidiyordu |
| Bekleme fazında önce "yükleme kalkıştan önce biter mi?" kontrolü. Bitmezse kalan koliler o noktadan yeniden planlanır | Depo giderken yükleme başlıyordu |
| Buluşma = heavy park pozuna ya da agile'a `rendezvous_radius_m` (3 m) yakın. Heavy durumu gelmezse çizelgeye güvenilir | Heavy pozu tam tutmayabiliyor |
| Başarısız Nav2 hedefinde costmap temizlenip yeniden deneme. Depo ayağında 10 s arayla, durak penceresi boyunca | Bayat engel / diğer robotun eski izi yüzünden "no path" |
| `speed_mps` 0,8'den 0,6'ya düşürüldü | Turlar simde Öklid tahminden %30–40 uzun sürdü |
| Demo için `load_time_s: 10` | İzlerken beklemek sıkıcıydı (gerçekte ~30 s) |

## 6. Dinamik mod

- Başta `initial_parcels` (5) rastgele koli. Sonra her `every_s` (20 s) saniyede bir koli, en fazla
  `max_parcels` (15). Teslim noktası `candidates` arasından rastgele (boşsa `distribution_center` dışındaki 7 isimli
  nokta, 2026-12-18'e kadar tüm konumlar). `seed` ile tekrarlanabilir.
- **Kayan ufuk:** (1) agile sefere çıkarken bekleyen tüm kolilerle plan baştan yapılır, ilk turun durağına
  gidilir. (2) Durağa varıp yüklemeye başlarken o ana kadar gelen yeni kolilerle plan **bir kez daha**
  yapılır, ilk tur "burada şimdi" diye sabitlenir. (3) Sadece ilk tur uygulanır.
- **Neden iki kez planlıyoruz:** agile'ın buluşmaya yolu 1–2 dakika sürebiliyor, bu arada 3–6 koli gelebiliyor.
  Yükleme anındaki plan arabaya hangi kolilerin konacağını en güncel bilgiyle seçiyor.
- **Neden sadece ilk tur:** sonraki turlar zaten yeni kolilerle değişecek, onları taahhüt etmenin anlamı yok.
- Koli yoksa ama gelecekse `idle`. Hepsi üretilip teslim edildiyse `done`.

### 6.1 Yolda ekstra yükleme (2026-12-18, `check_top_up`)

- **Soru:** agile'da hâlâ koli varken depoya uğrayıp kapasiteyi doldurmak toplam süreyi kısaltır mı?
  Depo hareket ettiği ve koliler sonradan geldiği için bazen evet: depo yoldaysa ya da yeni koliler araçtakilerle aynı
  bölgeye gidiyorsa ayrı bir sefer kazanılıyor.
- **Ne zaman:** her teslimattan sonra, araçta koli varsa ve depoda koli bekliyorsa (manager teslimatları bu yüzden tek
  tek gönderiyor).
- **Nasıl:** iki seçenek o anki mesafelerle baştan planlanıyor. *Devam:* araçtakiler Held-Karp sırasıyla, her olası son
  noktadan kalan depo kolileri `replan_from` ile. *Uğra:* tüm koliler `replan_from(..., pinned=araçtakiler)` ile; ilk tur
  araçtakileri içermek zorunda, kapasite kalanı ekstra koliyle doluyor. Uğramak bitişi en az `min_gain_s` öne çekiyorsa
  (ya da daha çok koli teslim edilebiliyorsa) yapılıyor. Eşik, tahmin hatasından küçük kazançlar için geri dönülmesin diye.
- **Neden açgözlü (tek adım):** karar her teslimattan sonra yeniden soruluyor, yani "bir koli daha bırak, sonra uğra"
  seçeneği bir sonraki karar noktasında zaten değerlendiriliyor. Tüm ara yükleme konumlarını tek planda aramak durum
  uzayını büyütür, dinamik modda gelecek koliler zaten bilinmiyor.
- **Mesafe:** `live_path_costs` açıkken Nav2 yol uzunlukları (`path_costs.py`); karar öncesi bulunulan yerden yollar
  yenileniyor. İstekler yalnız agile dururken gidiyor (aynı planner_server navigasyonu da planlıyor).

## 7. Bulunan hatalar ve düzeltmeler

| Tarih | Sorun | Çözüm | Commit |
|-------|-------|-------|--------|
| 12-10 | İlk planlar kayboluyor. Agile heavy'yi tıkıyor. Depo ayağı vazgeçiyor | Abone bekleme + yeniden gönderme, ayrı yükleme pozu, yeniden deneme | `5bc0a58` |
| 12-10 | Aynı konuma teslimat sıkışması. Yükleme sürerken depo kalkıyor | Depo durağın yanına park, yükleme bitmeden kalkış yok | `2a21170` |
| 12-10 | Heavy bina cephesine yapışık park, çıkışta takılma | Cephe mesafesi, costmap temizleyip pencere boyunca yeniden deneme | `331572e` |
| 12-10 | **Son durakta sonsuz döngü:** yükleme anındaki yeniden planda bulunulan durağın kalan penceresi atılıyordu. Son durakta (∞) Y'den fazla koli varsa hepsi reddediliyor, agile aynı noktada yükle-planla döngüsüne giriyordu (40 kolide 18'de kilit). Diğer duraklarda aynı durağa ikinci kez dönülemiyordu | Kalan pencere sonraki turlar için listede tutuluyor, test eklendi | `3fa8d36` |

## 8. Doğrulama

- **Birim testleri** (`test/test_mobile_depot.py`, 23 test): kapasite ve kapsama, geç gelen depoyu bekleme,
  kaçırılan pencerede sonraki durak, ulaşılamayan depo, Held-Karp = kaba kuvvet, küçük örneklerde kaba kuvvete
  yakınlık, mesafe matrisi, zaman ayrıştırma, poz yardımcıları, seed'li koli üretici, `replan_from`, son durakta
  tekrar yükleme, uçtan uca çevrimdışı dinamik döngü.
- **Çevrimdışı dinamik denemeler** (manager mantığının ROS'suz kopyası, Öklid, 0,6 m/s):

  | Senaryo | Önce | Sonra |
  |---------|------|-------|
  | 15 koli, seed 1–10 | 15/15, ort. 14,7 dk | 15/15, ort. 12,3 dk |
  | 20 koli, seed 11–15 | — | 5/5 başarılı, 13,8–15,3 dk |
  | 40 koli, seed 7 ve 4 | 18/40'ta kilit | 40/40, 25,7 ve 29,0 dk |

- **Gazebo (GUI):** sabit görev (v1) 7/7 teslim. Dinamik mod 2026-12-11'de başlatıldı, ilk tur teslim edildi,
  tam koşu henüz yapılmadı.

## 9. Sınırlar ve sıradaki işler

- **Süre tahmini kaba:** sabit hız. 2026-12-18'den beri mesafeler Nav2 yol uzunlukları (`live_path_costs`), ama
  `speed_mps` (0,6) Öklid mesafeye göre ayarlanmıştı; yol uzunluklarıyla yeniden kalibre edilmeli.
- **Depo çizelgesi sabit:** depo kolilere göre yer değiştirmiyor. Çizelgeyi de optimize etmek ayrı ve daha zor bir problem.
- **Öncelik / son teslim zamanı yok:** her koli eşit. Bekleme süresi uzun kalabiliyor (15 kolide en kötü ~13 dk).
  Gerekirse amaç fonksiyonuna bekleme cezası eklenebilir.
- **Tek taşıyıcı:** iki agile için atama katmanı (müzayede / OR-Tools) gerekir.
- **Karşılaştırma:** TEAM_PLAN'daki OR-Tools ve müzayede baseline'larıyla aynı senaryolarda tablo.

## 9a. Sabit turlar: "3 tur" sunum senaryosu (2026-12-20)

Görev 1'in eklediği sunum senaryosu (KAMPUS_PLANI §6.8) planlama istemiyor, Görev 4'ten üç şey istiyor.
Görev dosyasında `fixed_tours` bölümü varsa `mobile_depot_manager` planlayıcıyı ve saat çizelgesini
kullanmadan şunu yapıyor (`fixed_tours.py`, `config/mobile_depot_3tur.yaml`):

1. **heavy ağır yükünü kendi teslim eder, her turda istasyona döner:** istasyonda yüklenir
   (`station_load_time_s`), kendi durağının yanına park eder, ağır koliyi verir (`unload_time_s`),
   sonra istasyona döner. Son turdan sonra da döner (`depot_return`).
2. **agile kolileri heavy'nin durağında alır, heavy ondan önce ayrılmaz:** agile o turun durağının diğer
   yanındaki yükleme pozuna gider, heavy park edince yüklenir (`load_time_s`). heavy, agile yüklemeyi
   bitirene kadar durakta bekler; saat yok, olaya bağlı.
3. **Tur ve durak sırası sabit:** turlar ve agile'ın durakları dosyadaki sırayla; agile bir turun
   duraklarını tek plan olarak plan_executor'a verir. Yeniden planlama, top-up, yol maliyeti hesabı yok.

Bitişte log'a ve `/fleet/depot_mission`'a tur başına buluşma, bekleme ve tur sonu zamanları yazılır
(KAMPUS_PLANI §6.8'deki tabloyla aynı biçim).

## 10. Çalıştırma

```bash
# ROS'suz plan (sabit görev)
ros2 run campus_delivery_tasks plan_depot [görev.yaml] [--matrix m.yaml] [--capacity Y]

# Gazebo + Nav2 + RViz, sonra görev
ros2 launch campus_delivery_bringup bringup.launch.py fleet:=false [use_nvidia:=true]
ros2 launch campus_delivery_tasks mobile_depot.launch.py                       # sabit görev
ros2 launch campus_delivery_tasks mobile_depot.launch.py \
  mission_file:=$(ros2 pkg prefix campus_delivery_tasks)/share/campus_delivery_tasks/config/mobile_depot_dynamic.yaml

# "3 tur" sunum senaryosu (sabit turlar, KAMPUS_PLANI §6.8)
ros2 launch campus_delivery_bringup bringup.launch.py localization:=true start:=station [use_nvidia:=true]
ros2 launch campus_delivery_tasks mobile_depot.launch.py \
  mission_file:=$(ros2 pkg prefix campus_delivery_tasks)/share/campus_delivery_tasks/config/mobile_depot_3tur.yaml

# Durumu izle
ros2 topic echo /fleet/depot_mission

# Testler
cd src/campus_delivery_tasks && python3 -m pytest -q test/test_mobile_depot.py
```

Düğüm parametreleri: `mission_file`, `layout_file`, `distance_matrix_file`, `depot_robot` (heavy),
`carrier_robot` (agile), `drive_depot` (true), `rendezvous_radius_m` (3.0), `loading_offset_m` (-2.5),
`depot_offset_m` (2.5), `depot_clearance_m` (2.5), `resend_after_s` (5.0).
