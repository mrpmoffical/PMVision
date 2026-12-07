# PMVision — Kullanım kılavuzu

Bu belge kütüphanenin derlenmesini, kamera demosunun çalıştırılmasını, uygulamaya entegrasyonu ve hızlı hareket eden araçlar için ayarları anlatır. Mimari ayrıntılar için [ARCHITECTURE.md](ARCHITECTURE.md).

## 1. Derleme

### Windows, MSYS2 MinGW64

MSYS2 "MINGW64" kabuğunda:

```bash
pacman -S --needed mingw-w64-x86_64-gcc mingw-w64-x86_64-cmake mingw-w64-x86_64-ninja
cmake -S pmvision -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
build/tests/pmvision_tests.exe          # tüm testler
```

Media Foundation adaptörü Windows'ta otomatik derlenir (`PMVISION_MEDIA_FOUNDATION=ON`). Yalnızca Windows sistem kütüphanelerini bağlar: `mfplat mf mfreadwrite mfuuid ole32 strmiids`. Demo ayrıca `user32 gdi32` kullanır.

### Windows, Visual Studio (MSVC)

```bat
cmake -S pmvision -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

MSVC ile derleme bu projede **henüz test edilmedi**. Uyarı seti `/W4` olarak ayarlı.

### Linux

```bash
cmake -S pmvision -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build && ctest --test-dir build
```

Linux'ta V4L2 kamera adaptörü (`V4l2FrameSource`) ve konsol demosu (`pmvision_v4l2_demo`) otomatik derlenir (`PMVISION_V4L2=ON`). Yalnızca çekirdek başlıklarını ve POSIX çağrılarını kullanır. Bkz. §2.2.

### ARM64 / Jetson

Jetson üzerinde doğrudan derleme (JetPack'teki GCC yeterlidir):

```bash
cmake -S pmvision -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-mcpu=cortex-a78ae   # Orin
cmake --build build && build/tests/pmvision_tests
build/benchmarks/pmvision_bench_detect 1 && build/benchmarks/pmvision_bench_detect 4
```

x86 Linux'tan çapraz derleme:

```bash
sudo apt install g++-aarch64-linux-gnu qemu-user          # qemu yalnızca test için
cmake -S pmvision -B build-arm64 -DCMAKE_TOOLCHAIN_FILE=$PWD/pmvision/cmake/toolchains/aarch64-linux-gnu.cmake -DCMAKE_BUILD_TYPE=Release
cmake --build build-arm64
qemu-aarch64 -L /usr/aarch64-linux-gnu build-arm64/tests/pmvision_tests   # doğruluk testi; süreler anlamsız
```

NEON çekirdekleri AArch64'te otomatik etkindir. Testlerin başındaki `active SIMD level: NEON` satırı bunu doğrular.

### Kurulum ve `find_package`

```bash
cmake --install build --prefix C:/libs/pmvision
```

```cmake
find_package(pmvision 0.1 REQUIRED)          # CMAKE_PREFIX_PATH=C:/libs/pmvision
target_link_libraries(app PRIVATE pmvision::pmvision)
```

## 2. Kamera demoları

### 2.1 Windows (Media Foundation, önizleme penceresi)

```bash
build/examples/pmvision_camera_demo.exe --list
build/examples/pmvision_camera_demo.exe --device 0 --size 1280x720 --fps 30
```

| Seçenek | Anlamı |
|---|---|
| `--list` | Kameraları ve her birinin yerel formatlarını (çözünürlük, FPS, NV12/YUY2/MJPG) listeler |
| `--device ID` | Dizin (`0`), ad parçası (`"Logitech"`) veya `--list` çıktısındaki sembolik bağlantı |
| `--size WxH`, `--fps N` | İstenen format; en yakın yerel format seçilir (`0x0` = en büyük) |
| `--exposure-us N` | Elle pozlama, mikrosaniye. Verilmezse kamera otomatik pozlamada kalır |
| `--shutter global\|rolling\|auto` | Sensör tipi; `auto` (varsayılan) hareketten öğrenir |
| `--line-delay-ns X` | Rolling sensörün satır gecikmesi (biliniyorsa) |
| `--seconds N` | N saniye sonra durur. Verilmezse pencere kapanana kadar çalışır |
| `--cores C,D,E` | Yakalama, tespit, çözme iş parçacıklarını bu çekirdeklere sabitler |
| `--no-window` | Önizleme penceresi açmaz, yalnızca konsol |

**Önizleme penceresi:**
- Kamera görüntüsü gösterilir.
- Takip edilen kodların tahmini ROI'si sarı noktalı dikdörtgenle çizilir.
- Finder merkezleri camgöbeği çember olarak işaretlenir.
- Sembol çerçevesi okunduysa yeşil, bulunup okunamadıysa kırmızı çizilir.
- Okunan metin sembolün üstünde, son 6 okuma alt kısımda görünür.
- Üst satırlarda cihaz/format bilgisi ve saniyelik istatistikler yer alır: işlenen FPS, düşürülen kareler, gecikme, ROI ile işlenen kare sayısı, shutter kararı.
- Pencere kapatılınca, Esc'e ya da konsolda Ctrl+C'ye basılınca durur.

### Kamera açılmıyorsa

Konsol beş adımı sırayla yazar. Hata olursa adımı, HRESULT kodunu ve bilinen durumlar için nedenini gösterir. Aynı mesaj bir pencerede de çıkar.

| Belirti | Neden / çözüm |
|---|---|
| `[1/5] 0 camera(s) found` | Kamera bağlı değil, Aygıt Yöneticisi'nde devre dışı ya da gizlilik ayarı tüm erişimi kapatmış |
| `HRESULT 0x80070005 ... access denied` | Ayarlar > Gizlilik ve güvenlik > Kamera: "Kamera erişimi" ve "Masaüstü uygulamalarının kameranıza erişmesine izin verin" açık olmalı |
| `HRESULT 0xC00D3704` veya `0xC00D3EA3` | Kamera başka bir uygulamada (Teams, Zoom, Kamera uygulaması). O uygulamayı kapatın |
| `no device matches "..."` | `--device` değeri hiçbir kamerayla eşleşmedi; `--list` çıktısındaki dizini kullanın |
| `manual exposure requested but the device does not support it` | Kamera UVC elle pozlamayı desteklemiyor; `--exposure-us` vermeden çalıştırın |
| `no decoder/converter ... NV12` | Seçilen yerel format çözülemiyor (nadir). `--list` çıktısından NV12 veya YUY2 bir format seçin |
| `MFStartup failed` | Windows "N" sürümünde Media Feature Pack kurulu değil |
| `no frame from the camera after 3 s` | Akış başladı ama kare gelmiyor. Çoğunlukla kamera başka uygulamada ya da sürücü takılı; konsoldaki ek satıra bakın |

### 2.2 Linux ve Jetson (V4L2, konsol)

```bash
ls /dev/video*                                   # kamera düğümleri
v4l2-ctl --list-formats-ext -d /dev/video0       # (isteğe bağlı, v4l-utils) formatlar
build/examples/pmvision_v4l2_demo --device 0 --size 1280x720 --fps 60 --exposure-us 200
```

| Seçenek | Anlamı |
|---|---|
| `--device N\|yol` | `0` = `/dev/video0`; kalıcı ad için `/dev/v4l/by-id/...` |
| `--size WxH`, `--fps N` | İstenen format; sürücü en yakın boyutu uygular, demo uygulanan değeri yazar |
| `--exposure-us N` | Elle pozlama (V4L2 `EXPOSURE_ABSOLUTE`, 100 µs adımlı). Desteklenmiyorsa demo açıkça hata verir |
| `--format FOURCC` | Formatı zorlar (`GREY`, `YUYV`, `RG10` …). Verilmezse en iyisi seçilir: GREY > Y16/Y12/Y10 > NV12 > YUYV > Bayer |
| `--shift N` | 10/12 bit ham veride 16 bitten 8 bite kaydırma. Görüntü çok karanlık/doygunsa ayarlayın (MSB hizalı veri için 8) |
| `--detect-threads N` | Tespit aşamasındaki ek iş parçacığı sayısı (0 = otomatik) |
| `--cores C,D,E[,W]` | Yakalama, tespit, çözme ve (W) tespit işçilerinin ilk çekirdeği |
| `--seconds N` | N saniye sonra durur; verilmezse Ctrl+C'ye kadar çalışır |

Saniyede bir satır yazılır: kamera FPS, işlenen FPS, tespit/çözme/uçtan uca süre, sürücü/yakalama/çözme düşürmeleri. Her okunan kod `[track N] frame F  x.x ms "metin"` olarak yazılır.

| Belirti | Neden / çözüm |
|---|---|
| `No such file or directory` | Kamera düğümü yok: `ls /dev/video*`, sürücü yüklü mü? |
| `Permission denied` | Kullanıcıyı `video` grubuna ekleyin: `sudo usermod -aG video $USER`, sonra oturumu yenileyin |
| `Device or resource busy` | Kamera başka bir süreçte (ör. `nvargus-daemon`, başka bir demo) |
| `no supported format ... offers: MJPG` | Kamera yalnızca sıkıştırılmış veriyor. Aynı kameranın YUYV modunu (`--format YUYV`, daha düşük çözünürlük/fps) ya da GREY/YUYV veren bir kamera kullanın |
| `no V4L2_CID_EXPOSURE_ABSOLUTE control` | Pozlama bu düğümden ayarlanamıyor (Jetson CSI sensörlerinde Argus üzerinden olabilir). `--exposure-us` vermeden çalıştırın ve pozlamayı sensörün kendi aracıyla ayarlayın |
| `USB bandwidth exhausted` | Aynı USB denetleyicisinde çok kamera veya yüksek çözünürlük; fps/çözünürlüğü düşürün |

**Jetson notları:**
- USB/UVC kameralar ve `GREY`/`YUYV` veren endüstriyel kameralar doğrudan çalışır.
- CSI sensörlerinin V4L2 düğümleri ham Bayer verir (ISP'siz). Kütüphane bunu yeşil kanal üzerinden griye çevirir; siyah seviye/beyaz dengesi uygulanmaz.
- Bu adaptör gerçek bir Jetson veya V4L2 cihazında **henüz çalıştırılmadı**; yalnızca simüle cihazla test edildi (ARCHITECTURE §14).

## 3. Uygulamaya entegrasyon

### Üç iş parçacıklı mod (kamera → pipeline)

```cpp
#include <pmvision/pmvision.hpp>

class Sink final : public pmvision::IResultObserver {
public:
    void onDetection(const pmvision::QrDetection& d) noexcept override {
        // d.decoded.text(): UTF-8 metin; d.corners: görüntüdeki köşeler;
        // d.trackId: aynı kod kareler boyunca aynı kimliği taşır.
        // Varsayılan olarak aynı izde değişmeyen içerik bir kez bildirilir.
    }
    void onFrameProcessed(const pmvision::FrameStats& s) noexcept override {}
    void onError(pmvision::ErrorCode code, std::uint64_t frameIndex) noexcept override {}
    // İsteğe bağlı: her karenin geometrisi (okunamayan adaylar dahil).
    void onFrameAnnotated(const pmvision::FrameAnnotations& a) noexcept override {}
};

pmvision::MediaFoundationFrameSource camera;
pmvision::CameraConfig cam;
cam.resolution = {1280, 720};
cam.frameRate = {60, 1};
cam.bufferCount = 8;
cam.exposureNs = 200'000;                     // 200 µs elle pozlama (0 = otomatik)
cam.shutter.mode = pmvision::ShutterMode::AutoDetect;
if (!camera.open(cam)) { /* camera.lastError() nedeni verir */ }

pmvision::PipelineConfig cfg;                 // varsayılan: ThreeStage
std::unique_ptr<pmvision::IQrPipeline> pipeline;
(void)pmvision::createPipeline(cfg, pipeline);
Sink sink;
(void)pipeline->addObserver(sink);            // start()'tan önce
(void)pipeline->start(camera);
// ...
pipeline->stop();                             // iş parçacıklarını bekler, tamponları geri verir
camera.close();
```

Observer geri çağırmaları çözme iş parçacığında çalışır. Bu çağrılar **bloklamamalıdır**. Ağa veya veritabanına yazma gibi işler için sonucu kendi kuyruğunuza kopyalayın.

### Senkron mod (kendi kare döngünüz varsa)

```cpp
pmvision::PipelineConfig cfg;
cfg.threading = pmvision::ThreadingModel::Synchronous;
cfg.shutter.mode = pmvision::ShutterMode::GlobalShutter;
(void)pmvision::createPipeline(cfg, pipeline);
(void)pipeline->addObserver(sink);

pmvision::FrameMetadata meta;
meta.timestampNs = captureTimeNs;             // takip ve rolling telafisi için gerçek zaman
meta.frameIndex = index;
auto frame = pmvision::FrameView::fromContiguous(bytes, pmvision::PixelFormat::NV12,
                                                 width, height, stride, meta);
(void)pipeline->processFrame(*frame);         // observer'lar bu çağrının içinde çalışır
```

`FrameView` kopyalamaz. Gray8, NV12, NV21, I420 ve YV12 formatlarında luma düzlemi doğrudan kullanılır; RGB24/BGR24 bir kez dönüştürülür.

### Kendi kamera kaynağınız

Linux'ta V4L2 kameralar için hazır `V4l2FrameSource` vardır (Windows örneğindeki `MediaFoundationFrameSource` yerine):

```cpp
pmvision::V4l2FrameSource camera;                 // V4l2Options ile format/kaydırma zorlanabilir
pmvision::CameraConfig cam;
cam.setDeviceId("/dev/video0");
cam.resolution = {1280, 720};
cam.frameRate = {60, 1};
cam.exposureNs = 200'000;                          // 200 µs elle pozlama (0 = otomatik)
if (!camera.open(cam)) { /* camera.lastError() nedenini söyler */ }
```

Üretici SDK'sı (GenICam, GigE Vision, Jetson Argus) için `IFrameSource` uygulayın:

* `acquire()` sürücü tamponuna bir `FrameView` vermeli ve `metadata().bufferToken` ile etiketlemelidir.
* `release(token)` her tampon için tam bir kez çağrılır. Bu çağrı herhangi bir iş parçacığından gelebilir, yani thread-safe olmalıdır.
* `capabilities().maxBuffersInFlight` en az 5 olmalıdır.

Daha kolay yol olarak SDK'nın geri çağırmasında `MemoryFrameSource::submit()` kullanabilirsiniz. Bu yol bir kopya içerir.

## 4. Hızlı hareket için ayar

### Pozlama süresi: en önemli ayar

Hareket bulanıklığı = görüntüdeki hız × pozlama süresi. Ölçülen zarfa göre (§5) **1.5 modüle kadar bulanıklık 8/8 okunur, 2 modülde okuma oranı düşer.**

Pozlama üst sınırı:

```
pozlama_max = 1.5 × modül_px / hız_px_s
```

Örnek: araç 72 km/h (20 m/s) hızla geçiyor, kod modülü 0.5 mm ve görüntüde 3 px. Bu durumda 1 mm = 6 px ve hız 120 000 px/s olur. Pozlama_max = 1.5 × 3 / 120 000 ≈ **37 µs** çıkar. Bu kadar kısa pozlama güçlü (tercihen flaşlı/strobe) aydınlatma gerektirir. UVC kameralarda pozlama 2'nin kuvvetleriyle ayarlanır: 2⁻¹⁵ s = 30.5 µs, 2⁻¹⁴ s = 61 µs.

### Diğer ayarlar

| Ayar | Varsayılan | Ne zaman değiştirilir |
|---|---|---|
| `PipelineConfig::threshold.bias` | 0.15 | Varsayılan, aralık terimiyle birlikte 20 gri seviyelik kontrastı okur. 0.05 kontrast 15'e kadar okur, ama küçük modüllerde (2.5 px) okuma oranı 8/8'den 6/8'e düşer |
| `threshold.rangeFraction` | 0.25 | Düşük kontrast terimi (Faz 7). 0 = Faz 6 davranışı. Genelde değiştirmeyin |
| `detectThreads` | 0 (otomatik) | Tespit aşamasının çekirdek sayısı. Otomatik: donanım iş parçacığı ≤ 4 ise 1, değilse min(4, hw − 3). Bulanık karelerde ve deblur'da en çok fark yaratır (4 iş parçacığında deblur ~3 kat hızlı); keskin, küçük ROI'li karelerde fark yoktur |
| `fullScanIntervalFrames` | 15 | Yeni kodların ne kadar çabuk yakalanacağı. Küçük değer = daha sık tam tarama = daha yüksek ortalama gecikme |
| `maxPyramidLevels` | 3 | Çok büyük kodlar (kareyi dolduran) için 4. Yalnızca küçük kodlar varsa 2 (daha hızlı) |
| `maxCodesPerFrame` | 4 | Karede aynı anda olabilecek kod sayısı (≤ 8) |
| `deduplicateResults` | true | Her karede bildirim isteniyorsa false |
| `affinity` | yok | Gerçek zamanlı sistemlerde üç aşamayı ayrı fiziksel çekirdeklere sabitleyin; `detectWorkersFirstCore` tespit işçilerini ardışık çekirdeklere sabitler |
| `CameraConfig::shutter` | AutoDetect | Sensör biliniyorsa açıkça `GlobalShutter` veya `RollingShutter` + `lineDelayNs`. AutoDetect karar için hareketli birkaç okuma gerektirir (testte 24 kare) |
| `arenas.detectBytes` | 96 MiB | 4K'dan küçük görüntülerde düşürülebilir; `OutOfMemory` hatası gelirse artırın |

### Kamera seçimi

* **Global shutter** sensör tercih edin. Rolling shutter telafisi vardır, ama bulanıklığı azaltmaz.
* Modül başına en az **3 px** hedefleyin. 2.5 px'te okuma 8/8, 2 px'te 6/8, 1.5 px'te 4/8'dir.
* Kodun görüş alanında kaldığı süre boyunca en az 3–4 kare alınacak bir FPS seçin. Takip ROI'si ikinci kareden itibaren devreye girer.

## 5. Ölçülen sağlamlık zarfı

Sentetik, 640×480 görüntüler kullanıldı. Her satırda tek bir bozulma değiştirildi, 8 farklı açı denendi ve sonuç okunan kare sayısı olarak verildi. Kaynak: `tests/test_robustness.cpp`. Testler bu değerleri sabitler ve hiçbir durumda yanlış içerik döndürülmediğini kontrol eder.

| Bozulma | Sonuç |
|---|---|
| Hareket bulanıklığı (v4, 6 px/modül) | 0–1.5 modül 8/8; 2 modül 7/8; 2.5 modül 0/8 |
| Gürültü σ | 50 gri seviyeye kadar 8/8 |
| Yatay aydınlatma eğimi | sağ/sol 0.15'e kadar 8/8 |
| Kontrast (varsayılan) | 20 gri seviyeye kadar 8/8; 15'te 2/8; 12'de 0/8 (Faz 6'da 30'da 0/8 idi) |
| Kontrast (bias 0.05) | 15 gri seviyeye kadar 8/8; 12'de 1/8 |
| Modül boyutu (v10) | 1.5 px 4/8, 2 px 6/8, 2.5 px ve üstü 8/8 |
| Perspektif (keystone) | 0.2'ye kadar 8/8; 0.3'te 7/8; 0.4'te 0/8 |

Bu değerler sentetik görüntülere aittir. Gerçek kamerada (odak, lens, yansıma, kir) sınırların ölçülmesi için gerçek kayıtlardan bir regresyon seti gerekir; bu henüz yapılmadı.
