# PMVision — Mimari (Faz 1–7)

Kurulum, kamera demosu, entegrasyon ve ayarlar için: [USAGE.md](USAGE.md).

Bağımlılıksız C++20 QR kod yakalama, izleme ve çözme kütüphanesi. Bu belge Faz 1'de kurulan paket yapısını, soyut arayüzleri ve bellek/gecikme kararlarını açıklar. Kod tanımlayıcıları ve kod yorumları İngilizcedir (dil bağlamaları ve uluslararası katkı için), dokümantasyon Türkçedir.

## 1. Klasör ağacı

```
pmvision/
├── CMakeLists.txt                  # statik/dinamik, install + find_package export
├── cmake/
│   ├── PmvisionCompilerOptions.cmake   # -Wall -Wextra -Wpedantic (+ -Wconversion vb.) / MSVC /W4
│   ├── PmvisionSanitizers.cmake        # PMVISION_SANITIZER = address;undefined | thread
│   └── pmvisionConfig.cmake.in
├── include/pmvision/
│   ├── pmvision.hpp                # şemsiye başlık
│   ├── export.hpp, version.hpp
│   ├── core/          status, types, static_vector, pixel_format, image_view, frame_view,
│   │                  arena_allocator (+SlabPool), ring_buffer (SPSC/MPMC/LatestValue), matrix, simd
│   ├── camera/        camera_config, shutter_model, frame_source (IFrameSource, FrameLease, IFrameSourceFactory)
│   │                  Faz 5: memory_frame_source (MemoryFrameSource),
│   │                  media_foundation_source (yalnızca Windows)
│   ├── preprocessing/ preprocessor (ILumaExtractor, IIntegralImageBuilder, IThresholder,
│   │                  IBlurAnalyzer, IDeblurFilter, IPreprocessor)
│   │                  Faz 3: luma_extractor, integral_image, adaptive_thresholder,
│   │                  blur_analyzer, deblur_filter (+ applyMotionKernel), standard_preprocessor
│   ├── detection/     detection_types, finder_detector (IFinderDetector, IFinderGrouper),
│   │                  alignment_detector, multi_scale_scanner
│   │                  Faz 3: finder_pattern_detector (+ FinderPatternGrouper),
│   │                  alignment_pattern_detector, pyramid_scanner (MultiScaleScanner)
│   ├── geometry/      homography, sampling_grid, shutter_compensator, module_sampler
│   │                  Faz 4: shutter_compensators (Global/RollingShutterCompensator),
│   │                  symbol_edge_locator, alignment_grid_refiner, grid_module_sampler
│   ├── decoding/      qr_types (ModuleMatrix, QrDecodeResult), galois_field, reed_solomon,
│   │                  bch_decoder, qr_decoder (IFunctionInfoReader, ICharsetConverter,
│   │                  IBitstreamParser, IQrDecoder)
│   │                  Faz 2: gf256 (constexpr tablolar, GaloisField256), bch (BchDecoder),
│   │                  reed_solomon_codec (ReedSolomonDecoder / ReedSolomonEncoder)
│   │                  Faz 3: qr_spec (hizalama deseni koordinatları, Tablo E.1)
│   │                  Faz 4: qr_spec (blok tabloları, fonksiyon modülleri, maskeler,
│   │                  misdecode koruması), charset_converter, bitstream_parser,
│   │                  function_info_reader, standard_qr_decoder (QrDecoder)
│   ├── tracking/      motion_types, motion_tracker (IMotionTracker)
│   │                  Faz 5: kalman_tracker (KalmanMotionTracker)
│   └── pipeline/      pipeline_config, result_observer (IResultObserver), qr_pipeline
│                      (IQrPipeline, IComponentFactory, PipelineComponents)
│                      Faz 4: symbol_reader (QrSymbolReader: aday → çözülmüş metin)
│                      Faz 5: component_factory (DefaultComponentFactory),
│                      standard_pipeline (createPipeline → StandardQrPipeline)
├── src/               core/, camera/, geometry/, decoding/, preprocessing/ (threshold_avx2.cpp ayrı
│                      derleme birimi), detection/, interfaces/ (vtable anchor'ları), version.cpp
├── tests/             sıfır bağımlılıklı test koşucusu + başlık bağımsızlık kontrolü;
│                      golden_symbols.inc: bağımsız kodlayıcıdan (segno) üretilmiş 22 sembol
├── tools/             gen_charset_tables.py, gen_golden_symbols.py (yalnızca geliştirme; derlemeye girmez)
├── benchmarks/        mikrosaniye ölçüm düzeneği + çekirdek primitif benchmark'ları
│                      (Faz 5: bench_pipeline, uçtan uca gecikme)
├── examples/          scan_image (PGM dosyalarından okuma, her platform),
│                      camera_demo (Media Foundation canlı okuma, Windows)
├── cmake/toolchains/  mingw-w64-x86_64.cmake (Linux'tan Windows'a çapraz derleme)
└── docs/ARCHITECTURE.md, docs/USAGE.md (kullanım kılavuzu)
```

## 2. Sınıf diyagramı

```mermaid
classDiagram
    direction LR

    class IFrameSource {
        <<interface>>
        +open(CameraConfig) Status
        +start() Status
        +stop()
        +acquire(FrameView&, timeoutNs) Status
        +release(bufferToken)
        +capabilities() FrameSourceCapabilities
    }
    class FrameView {
        +fromContiguous(span, PixelFormat, w, h, stride, meta) Result
        +fromPlanes(span~PlaneView~, ...) Result
        +luma() GrayView
        +metadata() FrameMetadata
    }
    class ShutterModel {
        +effectiveMode() ShutterMode
        +lineDelayNs() double
        +captureTimeNs(t0, p) TimestampNs
        +motionDisplacement(p, v, refLine) Point2f
        +observeLineDelay(est, weight)
    }
    class IPreprocessor {
        <<interface>>
        +process(FrameView, roi, motionHint, Arena&, PreprocessedFrame&) Status
    }
    class ILumaExtractor { <<interface>> }
    class IIntegralImageBuilder { <<interface>> }
    class IThresholder { <<interface>> }
    class IBlurAnalyzer { <<interface>> }
    class IDeblurFilter { <<interface>> }
    class IMultiScaleScanner {
        <<interface>>
        +scan(FrameView, ScanRequest, motionHint, span~QrCandidate~, Arena&) Result
    }
    class IFinderDetector { <<interface>> }
    class IFinderGrouper { <<interface>> }
    class IAlignmentDetector { <<interface>> }
    class IShutterCompensator {
        <<interface>>
        +buildGrid(GeometryObservation, MotionEstimate, ShutterModel, SamplingGrid&) Status
        +estimateLineDelay(...) Result~LineDelayObservation~
    }
    class SamplingGrid {
        +map(u, v) Point2f
        H(u,v) + D(u,v)
    }
    class Homography
    class IModuleSampler { <<interface>> }
    class IQrDecoder {
        <<interface>>
        +decode(ModuleMatrix, confidence, Arena&, QrDecodeResult&) Status
    }
    class IFunctionInfoReader { <<interface>> }
    class IBchDecoder { <<interface>> }
    class IReedSolomonDecoder { <<interface>> }
    class IGaloisField { <<interface>> }
    class IBitstreamParser { <<interface>> }
    class ICharsetConverter { <<interface>> }
    class IMotionTracker {
        <<interface>>
        +predict(t, frameSize) PredictedRoi
        +update(TrackObservation)
        +markMissed(t)
        +motion() MotionEstimate
    }
    class IQrPipeline {
        <<interface>>
        +addObserver(IResultObserver&)
        +start(IFrameSource&)
        +processFrame(FrameView) Status
        +stats() PipelineStats
    }
    class IResultObserver {
        <<interface>>
        +onDetection(QrDetection)
        +onFrameProcessed(FrameStats)
        +onError(code, frameIndex)
    }
    class IComponentFactory {
        <<interface>>
        +populate(PipelineConfig, PipelineComponents&) Status
    }

    IFrameSource ..> FrameView : üretir
    IPreprocessor o-- ILumaExtractor
    IPreprocessor o-- IBlurAnalyzer
    IPreprocessor o-- IDeblurFilter
    IPreprocessor o-- IIntegralImageBuilder
    IPreprocessor o-- IThresholder
    IMultiScaleScanner o-- IPreprocessor
    IMultiScaleScanner o-- IFinderDetector
    IMultiScaleScanner o-- IFinderGrouper
    IShutterCompensator ..> ShutterModel : kullanır
    IShutterCompensator ..> SamplingGrid : doldurur
    SamplingGrid *-- Homography
    IModuleSampler ..> SamplingGrid
    IQrDecoder o-- IFunctionInfoReader
    IFunctionInfoReader o-- IBchDecoder
    IQrDecoder o-- IReedSolomonDecoder
    IReedSolomonDecoder ..> IGaloisField
    IQrDecoder o-- IBitstreamParser
    IBitstreamParser o-- ICharsetConverter
    IQrPipeline o-- IMultiScaleScanner
    IQrPipeline o-- IAlignmentDetector
    IQrPipeline o-- IShutterCompensator
    IQrPipeline o-- IModuleSampler
    IQrPipeline o-- IQrDecoder
    IQrPipeline o-- IMotionTracker
    IQrPipeline --> IResultObserver : Observer
    IComponentFactory ..> IQrPipeline : PipelineComponents
```

`o--` ilişkileri yapıcı enjeksiyonudur (Dependency Injection): somut sınıflar işbirlikçilerini arayüz referansı/`unique_ptr` olarak alır, hiçbiri somut bir başka sınıfı doğrudan oluşturmaz.

## 3. Tasarım desenleri ve SOLID eşlemesi

| İlke / desen | Uygulama |
|---|---|
| SRP | Eşikleme, bulanıklık ölçümü, dekonvolüsyon, integral görüntü, finder tespiti, gruplama, hizalama, ızgara, örnekleme, BCH, RS, bit akışı ayrıştırma ve karakter seti dönüşümü ayrı arayüzlerdir. |
| OCP | Yeni eşikleyici (ör. Sauvola), yeni shutter telafisi veya yeni kamera adaptörü mevcut koda dokunmadan yeni bir sınıf olarak eklenir. |
| LSP | Arayüz sözleşmeleri (ön koşul, hata kodu, iş parçacığı kuralları) başlıklarda belgelidir; `noexcept` sözleşmenin parçasıdır. |
| ISP | Örn. `IFunctionInfoReader` yalnızca format/sürüm okur; `IQrDecoder` tüketicisi RS ayrıntılarını görmez. |
| DIP | `IQrPipeline` yalnızca arayüzlere bağlıdır; `PipelineComponents` + `IComponentFactory` ile bağlanır. |
| Strategy | `IThresholder`, `IShutterCompensator`, `IFrameSource`, `IDeblurFilter` |
| Abstract Factory | `IComponentFactory`, `IFrameSourceFactory` |
| Pipeline | Capture → Preprocess/Detect → Geometry/Decode, kilitsiz kuyruklarla |
| Observer | `IResultObserver` |
| RAII | `ArenaAllocator`, `SlabPool`, `ScopedArenaRewind`, `FrameLease` |

Tüm arayüzler: saf sanal, kopyalanamaz/taşınamaz, `protected` varsayılan yapıcı, sanal yıkıcı. Yıkıcılar `src/interfaces/interface_anchors.cpp` içinde satır dışı tanımlıdır; böylece her arayüzün vtable ve `type_info`'su paylaşımlı kütüphanede tek kopya olarak üretilir (DSO sınırında `dynamic_cast` tutarlılığı ve ileride Python/C#/JNI bağlamaları için). Bu kurallar `tests/test_interfaces.cpp` içinde `static_assert` ile denetlenir.

## 4. Bellek mimarisi (sıfır tahsisli sıcak yol)

1. **Tahsis yalnızca yapılandırma anında.** `ArenaAllocator` ve `SlabPool` tek bir `::operator new(n, align_val_t{64})` çağrısıyla bloklarını yapıcıda alır. Bu, istisna fırlatabilen tek noktadır.
2. **Kare başına bump-pointer arena.** Her aşama (detect, decode) kendi arenasına sahiptir; `processFrame` içindeki tüm ara görüntüler (luma dönüşümü, integral, ikili görüntü, piramit katmanları, RS çalışma alanı) arenadan alınır ve kare sonunda `reset()` ile O(1) bırakılır. Tükenme `nullptr`/boş span döndürür, `failedAllocations()` sayılır ve `ErrorCode::OutOfMemory` raporlanır; yığına (heap) geri düşülmez.
3. **Önbellek hizalaması.** `allocateImage<T>()` her satırı 64 bayt sınırında başlatır (stride 64 baytın katına yuvarlanır); SIMD yüklemeleri hizalı ve satırlar arası false sharing yoktur. Kuyruk slotları, üretici/tüketici indeksleri `alignas(64)` ile ayrı önbellek satırlarındadır.
4. **Sabit kapasiteli kaplar.** `StaticVector<T, N>`, `ModuleMatrix` (177×177), `QrDecodeResult` (7168 baytlık yük), `SamplingGrid` (17×17 düğüm) yığına dokunmaz ve trivially copyable'dır; kuyruklardan ve arenadan kopyalanarak geçebilir.
5. **Sıfır kopya kare girişi.** `FrameView` sürücü belleğine `std::span<const uint8_t>` görünümüdür. YUV formatlarında (NV12/NV21/I420/YV12) ve Y8'de luma düzlemi doğrudan `GrayView` olarak kullanılır; yalnızca RGB24/BGR24 bir kez arenaya luma'ya dönüştürülür.
6. **Arena boyutlandırma.** `highWaterMark()` üretim yapılandırmasında bütçeyi belirlemek için ölçülür (`ArenaBudget`).

## 5. Gecikme ve eşzamanlılık mimarisi

```
 [Capture thread]               [Detect thread]                          [Decode thread]
 IFrameSource::acquire ──► LatestValue<FrameView> ──► tracker.predict → ROI tarama ──► MpmcRingBuffer<DecodeJob> ──► grid → örnekleme → ISO 18004 → observer'lar
       ▲                (üçlü tampon, en yeni kare                (kilit kaybında piramit)        (DropOldest)                                   │
       └─────────────────── release(token) ◄── üzerine yazılan kare ──────────────────────────── release(token) ◄──────────────────────────────┘
```

* **Latest-frame-wins:** Capture→Detect arasında `LatestValue<T>` (wait-free üçlü tampon). Yazıcı asla beklemez; okunmamış eski kare `publish()` ile geri verilir ve kamera tamponu hemen `release()` edilir. Böylece tespit aşaması her zaman en yeni kareyi işler, kuyrukta biriken gecikme sıfırdır.
* **SPSC:** `SpscRingBuffer` — serbest çalışan 64-bit indeksler, karşı indeksin önbelleklenmiş kopyası, `acquire`/`release` sıralaması. Tek üretici/tek tüketici aşamalar için.
* **MPMC:** `MpmcRingBuffer` — slot başına sıra numarası (Vyukov şeması). `OverflowPolicy::DropOldest` desteği: dolu kuyrukta üretici en eskiyi çıkarıp tahliye edilen öğeyi çağırana verir (tampon serbest bırakma için).
* **Kilit yok:** Çalışma sırasında mutex, koşul değişkeni veya tahsis yok. Observer listesi `start()` öncesi sabitlenir.
* **Zaman damgaları:** `FrameMetadata::timestampNs` ilk satırın okunma başlangıcıdır (t0). Rolling shutter düzeltmesi ve Kalman tahmini bu zaman tabanını kullanır.

Faz 1 ölçümleri (bu konteyner, x86-64, AVX2, Clang 18 Release; donanıma göre değişir):

| İşlem | Ortalama |
|---|---|
| Arena: 1080p görüntü tahsisi + reset | 0.003 µs |
| SPSC push+pop (tek iş parçacığı) | 0.003 µs |
| SPSC iki iş parçacığı arası verim | ~127 M mesaj/s |
| LatestValue publish+acquire (FrameView) | 0.015 µs |
| 4 noktalı homografi DLT çözümü | 0.30 µs |

## 6. Global / Rolling shutter modeli

`ShutterModel` satır zaman modelini uygular: `t(line) = t0 + Δt_row · line`.

* `ReadoutDirection` döndürülmüş sensörleri kapsar (TopToBottom, BottomToTop, LeftToRight, RightToLeft).
* `motionDisplacement(p, v, refLine) = v · Δt_row · (line(p) − refLine)`: sabit hız varsayımıyla satır gecikmesinin yarattığı görünür kayma. `IShutterCompensator` (Faz 4) bunu `SamplingGrid` düzeltme alanına yazar.
* `SamplingGrid` doğrusal olmayan eşlemedir: `p(u,v) = H(u,v) + D(u,v)`. `H` projektif tabandır (global shutter'da tek başına kesin), `D` en fazla 17×17 kontrol düğümünde saklanıp çift doğrusal enterpole edilen düzeltme alanıdır (bant bazlı rolling shutter telafisi, kalan lens bozulması).
* **AutoDetect:** Geometri aşaması finder desenlerinin rijit projektif düzenden sapmasını takip edilen hızla karşılaştırıp `Δt_row` kanıtı üretir (`LineDelayObservation`). `ShutterModel` bunları üstel unutmalı ağırlıklı ortalamayla birleştirir; toplam okuma süresi `rollingDecisionReadoutNs` (varsayılan 1 ms) eşiğini aşarsa sensör rolling kabul edilir. Kalibre edilmiş bir `Δt_row` önsel (prior) olarak verilebilir.
* `CameraConfig::validate()` fiziksel tutarlılığı denetler: rolling okuma süresi kare periyodunu aşamaz.

## 7. Derleme

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release            # statik
cmake -S . -B build -G Ninja -DBUILD_SHARED_LIBS=ON                 # dinamik (.so / .dll)
cmake -S . -B build -DPMVISION_SANITIZER="address;undefined"        # ASan + UBSan
cmake -S . -B build -DPMVISION_SANITIZER=thread                     # TSan
cmake -S . -B build -DPMVISION_ENABLE_SIMD=OFF                      # yalnızca skaler yol
cmake --build build && ctest --test-dir build
cmake --install build --prefix /opt/pmvision
```

Tüketici projede:

```cmake
find_package(pmvision 0.1 REQUIRED)
target_link_libraries(app PRIVATE pmvision::pmvision)
```

Seçenekler: `PMVISION_BUILD_TESTS`, `PMVISION_BUILD_BENCHMARKS`, `PMVISION_BUILD_EXAMPLES`, `PMVISION_WARNINGS_AS_ERRORS` (üst seviye projede varsayılan AÇIK), `PMVISION_ENABLE_SIMD`, `PMVISION_INSTALL`, `PMVISION_SANITIZER`, `PMVISION_CJK_CHARSETS`, `PMVISION_MEDIA_FOUNDATION` (yalnızca Windows'ta görünür, varsayılan AÇIK; `mfplat mf mfreadwrite mfuuid ole32 strmiids` sistem kütüphanelerini bağlar).

Linux'tan Windows'a çapraz derleme (MinGW-w64, posix iş parçacıkları):

```bash
cmake -S . -B build-mingw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/mingw-w64-x86_64.cmake
cmake --build build-mingw
```

Uyarı seti (GCC/Clang): `-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion -Wold-style-cast -Wnon-virtual-dtor -Woverloaded-virtual -Wcast-align -Wnull-dereference -Wdouble-promotion -Wformat=2 -Wimplicit-fallthrough` (+ GCC'de `-Wduplicated-cond -Wduplicated-branches -Wlogical-op`). MSVC: `/W4 /permissive- /Zc:__cplusplus /Zc:preprocessor /utf-8`.

## 8. Doğrulama durumu (Faz 7 sonu)

| Kontrol | Sonuç |
|---|---|
| GCC 13 Debug statik, GCC 13 paylaşımlı, `-Werror` | 0 uyarı, 140/140 test |
| Clang 18 Release paylaşımlı, `-Werror` | 0 uyarı, 140/140 test |
| GCC ASan + UBSan | temiz, 140/140 |
| GCC TSan (üç iş parçacıklı pipeline, iş havuzu ve simüle V4L2 kamera testleri dahil) | temiz, 140/140 |
| `PMVISION_ENABLE_SIMD=OFF` | 140/140 |
| `PMVISION_CJK_CHARSETS=OFF` | 140/140; GBK/Big5/EUC-KR ECI'leri `UnsupportedFeature` döner |
| Her genel başlığın tek başına derlenmesi (`pmvision_header_check`) | geçti |
| Kare başına heap tahsisi (senkron pipeline kararlı durum, tespit + okuma + takip) | 0 |
| aarch64 çapraz derleme (GCC 13, `-Werror`) + qemu-aarch64 altında testler | 0 uyarı, 140/140; NEON aktif, NEON = skaler bit düzeyinde |
| MinGW-w64 GCC 13 çapraz derleme: statik kütüphane + testler + benchmark'lar + örnekler | 0 uyarı, `-Werror` |
| MinGW çıktılarının çalıştırılması | **bu ortamda yapılamadı** (wine bu konteynerde çalışmıyor) |
| Media Foundation adaptörü, V4L2 adaptörü, gerçek kamera | **test edilmedi** (bu ortamda kamera yok; V4L2 durum makinesi simüle cihazla test edildi) |
| Jetson üzerinde hız | **ölçülmedi** (qemu süreleri anlamsızdır) |
| Windows MSYS2 MinGW64 GCC 15.2 (kullanıcı makinesi) | Faz 4'te 100/100; Faz 5–7 test paketi henüz çalıştırılmadı |
| MSVC, Clang sanitizer'ları | **test edilmedi** |

## 9. Faz 2: Hata düzeltme çekirdeği

### GF(2^8) — `decoding/gf256.hpp`
* İlkel polinom `0x11D` (x^8 + x^4 + x^3 + x^2 + 1), üreteç α = 2.
* `exp` (512 girdi, mod işlemsiz çarpım için iki katı) ve `log` tabloları `constexpr makeTables()` ile **derleme zamanında** üretilir. `static_assert` kontrolleri polinomun ilkel olduğunu ve tablo çarpımının tablosuz referans çarpımla (`multiplySlow`) aynı sonucu verdiğini doğrular.
* Serbest `constexpr` fonksiyonlar (`mul`, `div`, `inv`, `exp`, `log`, `pow`, `evalHighFirst/LowFirst`) sıcak yolda kullanılır. `GaloisField256` ise DI ve test için `IGaloisField` uygulamasıdır.

### BCH(15,5) ve BCH(18,6) — `decoding/bch.hpp`
* Format: G(x) = 0x537, maske 0x5412. Sürüm: G(x) = 0x1F25.
* 32 format ve 64 sürüm kod sözcüğü `constexpr` tablo olarak üretilir. Spesifikasyondaki örnek değerler (L/maske 0 = 0x77C4, M/maske 0 = 0x5412, sürüm 7 = 0x07C94, sürüm 40 = 0x28C69) ve en küçük Hamming uzaklığının ≥ 7 olduğu derleme zamanında doğrulanır.
* Çözme yöntemi en yakın kod sözcüğü aramasıdır (maximum-likelihood): 32 ya da 64 XOR+popcount işlemi. Bu kadar küçük kodlarda bu yöntem optimaldir; sınırlı-uzaklık cebirsel bir çözücü daha iyi karar veremez. 3 bitten fazla hata içeren sözcükler reddedilir. `decodePair` QR'daki iki kopyadan daha iyi olanı seçer. Sürüm çözümü varsayılan olarak geçerli sürümlerle (7–40) sınırlıdır.

### Reed-Solomon — `decoding/reed_solomon_codec.hpp`
1. Sendromlar S_j = r(α^j), j = 0..ecc−1 (QR üreteci, b = 0). Hesap log alanında yapılır: sıfır olmayan kod sözcükleri önce sıkıştırılır, ardından her sendrom birbirinden bağımsız lookup+XOR adımlarıyla hesaplanır.
2. Silme bulucu Γ(x) = Π(1 − X_k x).
3. Γ ile başlatılan Berlekamp-Massey (Blahut formu): güncelleme koşulu 2L ≤ k + f, L ← k + 1 + f − L.
4. Chien araması yalnızca bloğun n geçerli konumunda yapılır. Kök sayısı deg Λ'ya eşit değilse blok çözülemez sayılır.
5. Ω(x) = S(x)Λ(x) mod x^ecc ve Forney: e_k = X_k · Ω(X_k⁻¹) / Λ'(X_k⁻¹).
6. Düzeltme uygulandıktan sonra sendromlar yeniden hesaplanır. Sıfır değilse blok eski haline döndürülür ve `TooManyErrors` döner. Böylece başarı dönen her çıktının geçerli bir kod sözcüğü olduğu garanti edilir.
* Kapasite 2e + f ≤ ecc, blok uzunluğu ≤ 255. Durumsuz ve thread-safe. Heap tahsisi yok; yaklaşık 2 KB yığın (stack) kullanır.
* `ReedSolomonEncoder` sistematik LFSR kodlayıcıdır. Faz 6'daki sentetik test üreteci ve testler bunu kullanır.

### Faz 2 testleri (`tests/test_ecc.cpp`)
* GF: 65.536 çarpım çiftinin tamamı referansla karşılaştırılır. Ayrıca bölme/ters, exp/log/pow tutarlılığı ve 0x11B'nin (AES polinomu) α=2 için ilkel *olmadığı* doğrulanır.
* BCH(15,5): 32 kod sözcüğü × ≤3 bitlik 576 hata deseninin tamamı (18.432 durum) doğru çözülür. Geri kalan 14.336 sözcüğün tamamı reddedilir.
* BCH(18,6): 7–40 arası tüm sürümler, rastgele ≤3 bit hata ile. Çift kopya seçimi ve geçersiz sürümlerin reddi de test edilir.
* RS: ISO/IEC 18004 Annex I örneği ("01234567", 1-M) için EC kod sözcükleri birebir eşleşir ve 5 hata düzeltilir. 7-EC üreteç polinomu Annex A ile karşılaştırılır. 7 blok biçiminde (26/7 … 255/32) 2.100 rastgele hata+silme denemesinin tamamı düzeltilir. Kapasite aşıldığında 1.000 denemede bozuk çıktı sayısı 0'dır. Yalnızca silmeli durum ve geçersiz argümanlar da test edilir.

### Faz 2 ölçümleri (bu konteyner, Xeon 2.1 GHz, Clang 18 Release)
| İşlem | Ortalama |
|---|---|
| BCH(15,5) çift kopya çözme, 3 hata | ~0.13 µs |
| BCH(18,6) çözme, 3 hata | ~0.13 µs |
| RS kodlama 15+30 | ~0.7–1.0 µs |
| RS çözme 15+30, hatasız | ~1.3–1.5 µs |
| RS çözme 15+30, 15 hata (azami) | ~5–8 µs |
| RS çözme 15+30, 30 silme (azami) | ~10 µs |

Hatasız blokta sendrom hesabı toplam sürenin büyük kısmını oluşturur. Sürüm 40 en kötü durumda 81 blok içerir; bu da sembol başına yaklaşık 100 µs eder. Gerekirse sendrom döngüsü ileride SIMD'ye (PSHUFB tabanlı GF çarpımı) taşınabilir.

## 10. Faz 3: Ön işleme ve desen tespiti

### Akış
`MultiScaleScanner` → (ROI ya da piramit seviyesi başına) `StandardPreprocessor` [luma → bulanıklık analizi → gerekirse deblur → integral → eşikleme] → `FinderPatternDetector` → `FinderPatternGrouper` → `QrCandidate`. `AlignmentPatternDetector` Faz 4'te homografiden tahmin edilen konumda çağrılır. Tüm ara görüntüler kare arenasından gelir; her tarama arenayı geri sarar.

### Luma ve integral görüntü
* `LumaExtractor`: Gray8, NV12, NV21, I420 ve YV12 için **kopyasız** çalışır; Y düzlemi doğrudan görünüm olarak döner. Yalnızca RGB24/BGR24 arenaya dönüştürülür (BT.601 tamsayı katsayıları 77/150/29). YUY2 (YUYV) `PixelFormat` içinde yok. Media Foundation adaptörü (Faz 5) kameradan NV12 isteyecek; kamera NV12 veremiyorsa YUY2 desteği o fazda eklenecek.
* `IntegralImageBuilder`: uint32 toplamlı alan tablosu (summed-area table), (w+1)×(h+1). Toplamalar modulo 2^32 sarar. Pencere toplamı 2^32'nin altında kaldıkça sonuç tamdır: 255 piksel genişliğe kadar her pencere için garanti.

### Adaptif eşikleme — `AdaptiveThresholder`
* Bradley-Roth: `p·area < S·(1−bias)`. Sauvola: `T = m·(1 + k·(s/R − 1))`. Sauvola için ikinci bir uint64 kare-integral kullanılır.
* Pencere `auto = max(w,h)/6` olarak seçilir, tek sayıya yuvarlanır ve [3, 255] aralığına kıstırılır. `minContrast` altındaki düz bölgeler açık (light) sayılır; bu, gürültüden sahte modül çıkmasını önler.
* AVX2 çekirdeği ayrı bir derleme biriminde (`threshold_avx2.cpp`, `-mavx2` / `/arch:AVX2`) bulunur. Seçim çalışma zamanında CPUID ile yapılır. Skaler ve AVX2 aynı float aritmetiğini kullanır; çıktıların **bit bit aynı** olduğu testle doğrulanır.
* MinGW'de AVX2 birimine `-Wa,-muse-unaligned-vector-move` eklenir (GCC PR 54412: Windows'ta 32 bayt yığın hizalaması garanti edilmez).

### Hareket bulanıklığı analizi — `BlurAnalyzer`
* Kontrast C: yapı içeren 32×32 blokların min–max aralığının 90. yüzdeliği. Küresel yüzdelik, kod görüntünün küçük bir kısmını kapladığında yanlış sonuç verir.
* Eksen: tracker bir hareket ipucu (motion hint) verirse o kullanılır. Vermezse yapı tensörünün küçük özvektörü alınır.
* Uzunluk: kenar yayılma uzunluğu L = C·Σ|g|/Σg². Eksen boyunca ve eksene dik ölçülür; hareket bileşeni karesel farktır: `L = √(L_along² − L_across²)`.
* Gürültü eşiği: |g| ≥ max(%2·C, 3σ). σ, hareket eksenine dik gradyanların medyanından gelir (medyan|N(0,σ)| = 0.6745σ). Histogramlarla tek geçişte hesaplanır. Bu eşik olmadan σ=3 gürültüde 12 px'lik bulanıklık 17.4 px tahmin ediliyordu; eşikle 12.3–13.3 px.
* Ölçülen tahmin hatası (gürültüsüz, 6 ve 12 px, 4 açı): uzunluk −%10 … +%11, açı ≤ 0.11 rad.

### Deblur — `DirectionalDeblurFilter` (Landweber)
* Model: L uzunluğunda doğrusal kutu (box) çekirdeği K. Yineleme: `u ← clamp(u + β·K(g − K·u))`, varsayılan 4 iterasyon, β = 1.5.
* Neden Van Cittert değil: `u ← u + β(g − K·u)` kutu spektrumunun negatif loblarında (H < 0) hatayı |1 − H| > 1 ile büyütür ve kontrastı ters çevirir. Ölçümde eğik açılarda modül doğruluğunu **düşürdüğü** görüldü (1.3 rad, 9 px: 0.988 → 0.945). Landweber'de geri kazanım `1 − (1 − βH²)^k` olur; işaret hiçbir frekansta dönmez. Ölçülen 24 senaryonun (2 sembol yönü × 4 hareket açısı × 4 uzunluk) hiçbirinde doğruluk düşmedi.
* Maliyet bulanıklık uzunluğundan bağımsızdır. İşlem üç adımdan oluşur:
  1. Shear ile her hareket çizgisi bir satıra dönüşür (|eğim| ≤ 1; dikeye yakın hareket için önce transpoz alınır).
  2. 8 satır iç içe (interleaved) demetler halinde işlenir. Kutu filtresi, kesirli uç hücreli prefix-sum ile örnek başına O(1)'dir. Tüm iterasyonlar demet önbellekteyken bitirilir.
  3. Unshear.
  İnterpolasyon iterasyon başına değil, yalnızca giriş ve çıkışta birer kez uygulanır. Sabit satır kaymalı sütun dizileri (run) sayesinde yükler bitişiktir ve vektörleşir.
* `applyMotionKernel()`, K'yı genel API olarak sunar. Testte, piksel başına 4L örnekli bağımsız referans bulanıklaştırmayla 7 açı × 3 uzunlukta karşılaştırılır: ortalama fark < 0.5, en büyük fark < 3 gri seviye.

### Finder tespiti — `FinderPatternDetector`, `FinderPatternGrouper`
* Satır taramasında 1:1:3:1:1 koşu uzunluğu oranı aranır. Tolerans bulanıklıkla genişler: `tol + 0.5·L·|projeksiyon|/modül`, üst sınır 0.9. Her aday dikey, yatay ve çapraz çapraz-kontrolden (cross-check) geçer; ardından birleştirilir.
* Alt piksel merkez: gri görüntüde halka geçişleri kullanılır. Çekirdek sınırı her zaman sayılır. Dış halkalar yalnızca orta noktaları 0.3 modül içinde tutarlıysa sayılır; bulanıklıkta dış halka asimetrik kaydığı için bu kural gereklidir.
* Gruplayıcı tüm üçlüleri dener ve dik açı, bacak oranı ve modül tutarlılığına göre puanlar. Dönmüş sembolde modül boyutu max(|cos|,|sin|) ile düzeltilir. Bir desen yalnızca bir sembole ait olabilir. **Yeni:** kabul edilmiş daha güçlü bir sembolün alanına giren (ya da o sembolün desenlerini kendi alanına alan) üçlüler reddedilir. QR sembolleri üst üste binemez ve 4 modüllük sessiz bölge bırakır; deblur sonrası veri alanında oluşan finder benzeri yapılar bu kuralla elenir.

### Hizalama deseni — `AlignmentPatternDetector`
* Konumlar ISO/IEC 18004 Tablo E.1'den kapalı formülle hesaplanır (`spec::alignmentCoordinates`). Sürüm 32'nin 26'lık istisnası dahil 40 sürümün tamamı `static_assert` ile tabloya karşı doğrulanır.
* Arama, tahmini konum çevresinde 1:1:1 çekirdek kontrolü, birleştirme, ve gri görüntüde alt piksel iyileştirme adımlarından oluşur. En iyi aday indeksle seçilir; tüm puanlar negatif olsa bile geçerli bir aday döner.

### Piramit tarayıcı — `MultiScaleScanner`
* Önce tahmini ROI'ler tam çözünürlükte taranır. Sonuç yoksa ve `fullFrameFallback` açıksa 2×2 ortalama piramidi kabadan inceye taranır (en küçük kenar ≥ 96 px).
* Kaba seviyede bulunan aday, onu hâlâ çözebilen en ince seviyede kutusu içinde yeniden tespit edilir. Önce seviye 0 denenir; ağır bulanıklık yalnızca ara seviyede çözülebiliyorsa o seviye kullanılır.

### Ölçülen doğruluk (sentetik, testlerde sabitlenmiş)
| Senaryo | Sonuç |
|---|---|
| Finder merkezi, keskin, modül 4–6 px, döndürülmüş | ≤ 0.09 px |
| Finder merkezi, keystone 0.10 / 0.15 | 0.32 / 0.70 px (perspektif yanlılığı ≈ 0.1 modül) |
| Finder merkezi, 10 px bulanıklık, 3 açı | ≤ 0.33 px |
| Hizalama deseni, sürüm 2 / 7 / 15 | 0.23 / 0.16 / 0.40 px |
| Eşikleme modül doğruluğu, eğik aydınlatma, Bradley ve Sauvola | 1.000 |
| Deblur, 9 px yatay / 5 px modül | 0.918 → 0.986 |

### Hareket bulanıklığı sınırı (ölçüm)
6 px modül, σ=3 gürültü. Her satır 18 senaryodan oluşur: 3 hareket açısı (0.05 / 0.8 / 1.5 rad) × 6 farklı sembol ve yön. Doğru tespit ölçütü: tek aday ve sol üst merkez hatası < 1.5 px.

| Bulanıklık (modül) | Deblur ile | Deblur olmadan |
|---|---|---|
| 1.00 – 1.50 | 18/18 | 16–18/18 |
| 1.67 | 18/18 | 8/18 |
| 1.75 | 17/18 | 5/18 |
| 1.83 | 15/18 | 3/18 |
| 2.00 | 9/18 | 1/18 |

**Fiziksel sınır:** Finder halkalarının periyodu 2 modüldür. Bulanıklık uzunluğu L = 2 modül olduğunda bu frekans kutu çekirdeğinin spektral sıfırına düşer ve hareket ekseni boyunca bilgi yok olur. Hiçbir doğrusal filtre bu bilgiyi geri getiremez. Sistem tasarımında pozlama süresi bu yüzden sınırlanmalıdır:

`t_pozlama ≤ 1.5 · modül_px / hız_px/s`

Örnek: 100 km/h (27.8 m/s), 1 mm/px görüntüleme ve 10 cm genişliğinde sürüm 3 kod (29 modül → 3.4 mm ≈ 3.4 px/modül) için hız ≈ 27.800 px/s olur. 1.5 modüllük sınır 5.2 px'e karşılık gelir; bu da t ≤ ~0.19 ms (≈ 1/5000 s) demektir. Faz 5'teki kamera adaptörü pozlama süresini bu formüle göre kısıtlayabilecek şekilde tasarlanacaktır.

### Faz 3 ölçümleri (bu konteyner, Xeon 2.1 GHz paylaşımlı sanal makine, Clang 18 -O3, 1920×1080)
| İşlem | Ortalama |
|---|---|
| Integral görüntü | 1.5–1.8 ms |
| Bradley-Roth, skaler / AVX2 | 4.8–5.7 / 1.4 ms |
| Sauvola | 13–15 ms |
| Bulanıklık analizi | 5.3 ms |
| Hareket çekirdeği K (L = 9) | 12–14 ms |
| Deblur, 4 Landweber iterasyonu, L = 9 ve L = 24, 0.2 / 1.3 rad | ~25 ms (L'den bağımsız) |
| Deblur, 45° (shear alanı ≈ 2.4× büyür) | ~59 ms |
| Tam kare tarama, kod var, keskin | 1.85 ms |
| Tam kare tarama, 8 px hareket bulanıklığı | 11.7 ms |
| Tam kare tarama, kod yok (en kötü durum) | 6.3 ms |
| Tahmini ROI 400×400, keskin / bulanık | 0.9 / 2.6 ms |
| Arena tepe kullanımı | 26 MB (1080p, deblur dahil) |

Kullanıcı makinesi (Windows, MinGW GCC 15.2 Release, AVX2), aynı benchmark:

| İşlem | Ortalama |
|---|---|
| Integral görüntü | 0.61 ms |
| Bradley-Roth, skaler / AVX2 | 2.7 / 0.75 ms |
| Sauvola | 11.8 ms |
| Bulanıklık analizi | 3.3 ms |
| Hareket çekirdeği K (L = 9) | 12.7 ms |
| Deblur, L = 9 / L = 24 | 28–35 ms |
| Tam kare, keskin / 8 px bulanık / kod yok | 0.88 / 11.1 / 3.1 ms |
| ROI 400×400, keskin / bulanık | 0.49 / 2.5 ms |

Not: Basit geçişler kullanıcı makinesinde ~2× daha hızlı olduğu hâlde deblur ve K neredeyse aynı kaldı. Bu, bu yolların hesap değil bellek/vektörleştirme tarafından sınırlandığına işaret ediyor (8 kanallı demet döngüleri SSE2 taban hedefinde GCC tarafından tam vektörleştirilmemiş olabilir). Bu iddia henüz profillenmedi. Deblur yalnızca bulanıklık eşiği aşıldığında ve izleme sırasında yalnızca ROI'de çalıştığı için sıcak yol etkisi ROI başına ~2.5 ms'dir.

Bu sanal makinede ölçüm gürültüsü ±%30'a ulaşıyor. Masaüstü bir CPU'da değerlerin daha düşük olması beklenir; bu iddia burada ölçülmedi. İzleme (tracking) aktifken sıcak yol ROI taramasıdır (keskin 0.9 ms, bulanık 2.6 ms). Tam kare piramit taraması yalnızca ilk yakalamada ve izleme kaybında çalışır.

### Faz 3'ün bilinen sınırları
* NEON çekirdeği yok. ARM'da skaler yollar kullanılır ve bu yollar ARM'da test edilmedi.
* Deblur yalnızca doğrusal (kutu) hareket bulanıklığını modeller; odak bulanıklığı ve dönme bulanıklığı modellenmez.
* Bulanıklık tahmini, gürültüde ve 2 modül civarında +%5–10 fazla tahmin eğilimindedir.
* Güçlü perspektifte (keystone 0.15) finder merkezinde ~0.1 modül sistematik kayma vardır. Faz 4'teki homografi bunu hizalama desenleriyle düzeltir.

## 11. Faz 4: Geometri, shutter telafisi ve ISO/IEC 18004 çözücü

### Akış (`QrSymbolReader::read`)

```
QrCandidate (tam kare koordinatı)
  → bölge: 3 finder + paralelkenar tamamlaması, (5 + 5) modül pay, kırpılmış
  → IPreprocessor (yalnızca bölge: luma, gerekirse deblur, eşikleme)
  → sürüm hipotezleri: finder aralığından tahmin, sonra ±1, ±2
      → SymbolEdgeLocator: finder dış kenarlarından 4 köşe
      → sağ-alt hizalama deseni: köşe homografisiyle (yoksa afin) tahmin, 4 sonra 8 modül arama
      → IShutterCompensator::buildGrid (tam kare koordinatında; satır indeksi mutlak)
      → bölge koordinatına öteleme → AlignmentGridRefiner (v ≥ 7)
      → IModuleSampler → IQrDecoder
      → çözücü VersionInfoUnreadable + okunan sürüm verirse o sürüm sıradaki denemedir
  → SymbolGeometry: köşeler, merkez, modül boyu, kullanılan ızgara (Faz 5 izleyicisi için)
```

Çapa modelleri güçlüden zayıfa denenir: hizalama deseni → ölçülen sağ-alt köşe → paralelkenar tamamlaması. Bir model çözülemezse sonraki denenir (yanlış hizalama eşleşmesi veya finder kenarındaki kir).

### ISO/IEC 18004 çözücü (`QrDecoder`)

* Format bilgisi (BCH(15,5), iki kopya), sürüm bilgisi (v ≥ 7, BCH(18,6), iki kopya), fonksiyon modülü maskesi, 8 veri maskesi, zig-zag kod sözcüğü okuma, blok ayrıştırma (kısa bloklar önce; uzun bloklar +1 veri kod sözcüğü), blok başına Reed-Solomon, bit akışı ayrıştırma.
* Modlar: Numeric, Alphanumeric, Byte, Kanji, ECI (1/2/3 baytlık belirteç), FNC1 birinci/ikinci konum (Alphanumeric'te `%` → GS, `%%` → `%`), Structured Append (sıra, toplam, eşlik).
* Aynalanmış semboller: transpoze edilmiş matrisle ikinci deneme (`metrics.mirrored`).
* **Misdecode koruması (ISO Tablo 9):** 1-L/M/Q/H için p = 3/2/1/1, 2-L için 2, 3-L için 1. Düzeltme `e + 2t ≤ ecc − p` ile sınırlanır. Örnek: 1-L'de kod 3 hata düzeltebilir, standart yalnızca 2'ye izin verir.
* **Silme (erasure) desteği ve güvenlik payı:** Örnekleyici modül başına güven (0–255) verir. Yalnızca hatalarla çözüm başarısız olursa güveni 96'nın altındaki kod sözcükleri silme olarak işaretlenir. Kabul koşulu `e + 2t ≤ ecc − p − 4`'tür. Bu 4 kod sözcüğü hata tespiti için ayrılır. Pay olmadan, artıklığın neredeyse tamamı silme olarak harcandığında gürültü "geçerli" bir sözcüğe düzeltilebilir. Payın etkisi şöyle tahmin ediliyor:
  * Pay 2 iken yanlış düzeltme olasılığı ≈ n·255/256² (n = blok uzunluğu; 70 sözcükte ≈ %27).
  * Pay 4 iken blok başına ≈ 10⁻⁹ civarı.

  Bu iki değer test edilmiş ölçümler değil, kodlama teorisinden kaba tahminlerdir. Ölçülen şu: bu pay eklenmeden önce, yanlış ızgarayla örneklenmiş bir aynalı sembol boş yükle "başarılı" çözülüyordu. Ek bir koruma olarak hiç segment içermeyen bit akışı da reddedilir.
* Karakter setleri: Varsayılan (ECI yok) `Utf8IfValid` modundadır: geçerli UTF-8 ise UTF-8, değilse ISO 8859-1. ECI eşlemesi AIM ECI tablosuna göredir (0/2 = CP437, 1/3 = ISO 8859-1, 4–13 = ISO 8859-2..11, 15–18 = ISO 8859-13..16 (8859-12 tanımlı değil), 20 = Shift JIS, 21–24 = cp1250/1251/1252/1256, 25 = UTF-16BE, 26 = UTF-8, 27 = ASCII, 28 = Big5, 29 = GBK, 30 = EUC-KR, 899 = ikili). Tablolar CPython codec'lerinden `tools/gen_charset_tables.py` ile üretilir ve kaynağa gömülüdür (~600 KB kaynak). CJK tabloları `PMVISION_CJK_CHARSETS=OFF` ile çıkarılabilir; Shift JIS her zaman vardır (Kanji modu için gerekli).

### Geometri

* **`SymbolEdgeLocator`:** Projektif eşleme doğruları doğru olarak korur. Bu yüzden sembolün üst kenarı TL ve TR finder'larının üst kenarlarından, sol kenarı TL ve BL'nin sol kenarlarından, sağ kenarı TR'nin sağ kenarından, alt kenarı BL'nin alt kenarından geçer. Her kenar boyunca 13 alt-piksel kenar noktası ölçülür (koyu halka → sessiz bölge geçişi, yarım seviye kesişimi). Ardından toplam en küçük kareler ile doğru uydurulur, aykırı noktalar atılır ve doğruların kesişimlerinden 4 köşe elde edilir. Böylece hizalama deseni olmayan v1 sembollerinde de perspektif yakalanır.
* **Homografi:** 4 noktalı DLT. `fromLeastSquares` (Hartley normalizasyonlu normal denklemler) N ≥ 4 nokta içindir.
* **`AlignmentGridRefiner` (v ≥ 7):** Tüm hizalama desenleri (v40'ta 46) mevcut ızgara üzerinden aranır. Gözlenen ile tahmin arasındaki farklar ve finder artıkları, 1. derece hareketli en küçük karelerle (Gauss ağırlığı, σ = 0.6 hizalama aralığı) kafes düğümlerine aktarılır. Yerel düzlem, lens bozulmasının en büyük olduğu sembol kenarına doğrusal olarak uzanır. Ağırlıklı ortalamadan bu yönteme geçince v25'teki ızgara hatası 0.42 modülden 0.14 modüle indi.
* **`GridModuleSampler`:**
  * Haritalama modül köşelerinde (dim+1)² kez hesaplanır. Her modülün merkezi ve eksenleri dört köşesinden türetilir.
  * Modül başına 5 örnek alınır (merkez ± 0.22 modül).
  * Otsu ile karanlık/aydınlık sınıflarına ayrılır. Eşik, sınıf ortalamalarının orta noktasıdır. Temiz iki seviyeli sinyalde Otsu'nun ara değer varyansı boşluk boyunca düzdür ve ilk bin seçilirse eşik koyu seviyeye yapışır. Bu hata testte bulundu ve düzeltildi.
  * Aydınlatma telafisi: eşik `yerel ortalama / global ortalama` ile ölçeklenir. Pencere max(15, dim/3) modüldür.
  * Güven: `|s − T| / (0.5 · yerel kontrast)`.

### Shutter telafisi

* **`GlobalShutterCompensator`:** Tek homografi uygulanır, düzeltme alanı yoktur. `estimateLineDelay` her zaman `NotFound` döner.
* **`RollingShutterCompensator`:**
  * Satır l'nin okunma zamanı t0 + Δt_row · l'dir. Hız alanı şöyledir: v(p) = v + ω × (p − c) + s · (p − c), yani öteleme + dönme + ölçek hızı (yaklaşma).
  * Çapalar önce sembol merkezinin okunma zamanına taşınır; bu yüzden izlenen konum o ana aittir.
  * Kafes düğümlerinde q = q0 + D(q) sabit nokta iterasyonu (4 adım) çözülür.
  * Saf öteleme afin bir shear üretir ve bunu homografi zaten soğurur. Dönme ve ölçek hızı projektif olmayan bozulma üretir ve bunlar düzeltme alanına yazılır.
* **`estimateLineDelay`:** p_i = S(m_i) + Δt · v(p_i)(l(p_i) − l_ref) modelini (S benzerlik dönüşümü) 5×5 en küçük karelerle çözer. Ağırlığı min(1, (1 µs)² / Var(Δt))'dir. Model yaklaşık cepheden bakışı varsayar. Perspektif tek tahminleri saptırır, bu yüzden AutoDetect kanıtı birçok kare boyunca biriktirir.

### Tarayıcı ve gruplayıcı düzeltmeleri (Faz 3 kodunda, Faz 4 testleriyle bulundu)

* **v40 adayı bulunamıyordu.** Finder aralığından sürüm tahmini 1–2 %'lik modül boyu hatasıyla v40'ta 40.5'i aşıyor, 41'e yuvarlanıp reddediliyordu. Düzeltme: tolerans `max(0.5, 0.015 · modül aralığı)` oldu ve 1–40'a kırpılıyor.
* **Kaba piramit seviyesindeki sahte üçlü aramayı bitiriyordu.** Gerçek finder'lar veri bölgesindeki finder benzeri bir yapıyla eşleşiyor ve tarama erken duruyordu. Düzeltme: aday ancak daha ince seviyede yeniden bulunursa "doğrulanmış" sayılır. Doğrulanmamış adaylar 0.25 skorla tutulur ve aramayı bitirmez; çıktı skora göre sıralanır.

### Ölçülen doğruluk (sentetik, testlerde sabitlenmiş)

| Senaryo | Sonuç |
|---|---|
| 22 bağımsız kodlayıcı sembolü × 4 poz (döndürme 0 / 0.45 / 2.1 / −2.6 rad, keystone 0–0.18, 3–5 px/modül, gürültü σ = 4) → tarayıcı + okuyucu | 88/88 (CJK kapalıyken 76/76) |
| v1 köşe ölçümü, keystone 0 / 0.15 / 0.25 | köşe hatası 0.01 / 0.00 / 0.04 modül (paralelkenar tahmini: 0 / 2.2 / 3.6 modül) |
| Radyal lens bozulması, köşelerde 2.5 modül | maks. ızgara hatası v25: 0.53 → 0.14, v40: 0.58 → 0.09 modül (iyileştirmesiz v40 çözülemiyor) |
| Rolling shutter: 30 µs/satır, v = (2500, 400) px/s, ω = 6 rad/s, s = 3 /s, v7 | maks. ızgara hatası global 0.59, rolling 0.031 modül |
| Rolling uçtan uca: v10, 3000 px/s, ω = 9 rad/s, s = 4 /s, 30 µs/satır | rolling çözüldü (0 RS düzeltmesi); global ızgara `TooManyErrors` |
| Δt_row tahmini (öteleme 4000 px/s, gerçek 25 µs) | 25.0 µs (bu ideal çapalarla; gerçek finder gürültüsüyle tek kare tahmini daha gürültülü olacaktır) |
| 1 modül (7 px) hareket bulanıklığı, σ = 2 gürültü | deblur ile çözüldü |
| Yanlış sürüm tahmini (v7 için 5/6/8/9), aynalı sembol | çözüldü |
| Rastgele veri bölgesi + düşük güven, 22 sembol × 20 | 0 kabul |
| 1-L'de 3 kod sözcüğü hatası (standart sınırın üstü) | 20 denemede ≥ 18 ret, kalan durumlarda yanlış metin üretilmedi |

### Faz 4 ölçümleri (bu konteyner, Xeon 2.1 GHz paylaşımlı sanal makine, GCC 13 -O3, 1920×1080)

Ölçüm sırasında makine Faz 3'tekinden belirgin biçimde yavaştı. Aynı deblur benchmark'ı 25 ms yerine 43–52 ms ölçüldü. Bu yüzden aşağıdaki değerleri üst sınır olarak okuyun.

| İşlem | Ortalama |
|---|---|
| Matris çözme: 1-M / 7-H / 10-M / 25-Q / 40-L | 0.003 / 0.03–0.05 / 0.06 / 0.41 / 1.07 ms |
| 40-L, 31 kod sözcüğü hatası düzeltmeli | 1.2 ms |
| Modül örnekleme v10 / v40 | 0.29 / 3.2 ms |
| Sembol okuma (aday → metin), v4 keskin / bulanık | 0.68 / 2.25 ms |
| Sembol okuma v10 / v25 / v40 | 0.9–1.2 / 4.0 / 6.9–9.7 ms |
| Tam kare tarama + okuma, v4 / v10 | 4.9 / 6.3 ms |
| Tam kare tarama + okuma, v25 / v40 | 20 / 23 ms |

Kullanıcı makinesi (Windows, MinGW GCC 15.2 Release, AVX2), aynı benchmark:

| İşlem | Ortalama |
|---|---|
| Matris çözme: 1-M / 7-H / 10-M / 25-Q / 40-L | 0.0016 / 0.019 / 0.035 / 0.22 / 0.59 ms |
| 40-L, 31 kod sözcüğü hatası düzeltmeli | 0.67 ms |
| Modül örnekleme v10 / v40 | 0.15 / 1.39 ms |
| Sembol okuma v4 keskin / bulanık (global) | 0.29 / 1.23 ms |
| Sembol okuma v10 / v25 / v40 (global; rolling +%2–12) | 0.61 / 1.96 / 4.45 ms |
| Tam kare tarama + okuma v4 keskin / bulanık | 2.4 / 3.0 ms |
| Tam kare tarama + okuma v10 / v25 / v40 | 2.9 / 9.0 / 13.0 ms |
| Arena tepe kullanımı | 10.6 MB |

Rolling ve global okuma maliyeti aynıdır: kafes, örneklemeye göre ihmal edilebilir. Büyük sürümlerde tam kare taramanın pahalı olmasının nedeni şudur: yoğun veri bölgesi kaba seviyelerde finder benzeri üçlüler üretir ve doğrulama kuralı aramayı ince seviyeye taşır. Bu bir doğruluk/hız takasıdır. İzleme aktifken (Faz 5) sıcak yol ROI taraması + okumadır.

### Faz 4'ün bilinen sınırları

* **Sağlamlık sınırları ölçülmedi.** Okuyucu sentetik verilerde doğrulandı. Gerçek kamera görüntüsünde (lens, odak, yansıma, kir) sağlamlık sınırları henüz ölçülmedi. Bu Faz 5'teki kamera adaptörüyle mümkün olacak.
* **Δt_row tahmini fronto-paralel model kullanır.** Güçlü perspektifte tek kare tahmini sapar.
* **Hız alanı sabit kabul edilir.** Rolling telafisi kare içinde sabit hız/açısal hız/ölçek hızı varsayar; ivme kullanılmaz.
* **Kenar ölçümü bozulmalara açık.** Köşe ölçümü finder kenarlarının görünür ve sessiz bölgenin temiz olmasını gerektirir. Bozuk kenarlar `NotFound` ile sonuçlanır ve afin/hizalama modeline düşülür.
* **Modül örnekleme v40'ta ~3 ms sürer.** Bu, sembol okumanın en büyük kalemidir ve henüz vektörleştirilmedi (Faz 6 adayı).
* **Bazı durumlar kapsam dışı.** Micro QR, rMQR, renkli QR ve ters renkli (açık üzerine koyu olmayan) semboller desteklenmez. Ters renk, örnekleme sonrası tüm matrisin ters çevrilmesiyle eklenebilir; bu Faz 4'te yapılmadı.

## 12. Faz 5: Takip, pipeline ve kamera adaptörü

### Kalman takipçisi — `KalmanMotionTracker`

* Her eksen için 3 durumlu (konum, hız, ivme) sabit ivme filtresi, sürekli beyaz sarsıntı (jerk) süreç gürültüsü. x ve y ayrı filtrelenir; aynı filtre yönelim açısına (sarılmamış) ve log(modül boyutu) değerine uygulanır. Böylece `MotionEstimate` hız, ivme, açısal hız ve ölçek hızını (yaklaşma/uzaklaşma) birlikte verir.
* Zaman adımı kare zaman damgalarından alınır; titreşimli kare aralıkları, tekrarlanan ve geriye giden zaman damgaları güvenle işlenir (test edildi).
* ROI yarı boyutu = sembol yarı genişliği + k·σ(konum) + kenar payı·modül boyutu (en az `minRoiSizePx/2`). Kayıp karelerde σ büyüdüğü için ROI kendiliğinden genişler. `maxConsecutiveMisses` aşılınca kilit bırakılır.
* `motion().valid` en az iki ölçümden sonra doğru olur; tek ölçümle hız uydurulmaz.

### Pipeline — `createPipeline()` → `StandardQrPipeline`

```
capture thread ──► LatestValue<CapturedFrame> ──► detect thread ──► MpmcRingBuffer<DecodeJob, 2> ──► decode thread
```

* **Capture:** `IFrameSource::acquire` (50 ms zaman aşımı; `stop()` gecikmesini sınırlar). Okunmamış eski kare `LatestValue` tarafından geri verilir ve hemen `release()` edilir.
* **Detect:** Her izlenen kod için Kalman tahmini, kodun merkez satırının yakalanma anında (rolling shutter'da satır zamanı) yapılır ve ROI üretilir. İzlenen kod yoksa veya her `fullScanIntervalFrames` (varsayılan 15) karede bir tam kare taranır; yeni kodlar böyle yakalanır. Adaylar izlere en yakın tahmini merkez ölçütüyle (ROI yarıçapı içinde, açgözlü) eşlenir; eşleşmeyen aday yeni iz açar, eşleşmeyen iz "miss" alır.
* **Decode:** `QrSymbolReader` izin hareket kestirimini ve shutter modelini kullanır. Aynı iz üzerinde değişmeyen yük (FNV-1a özeti) tekrar bildirilmez (`deduplicateResults`). AutoDetect modunda her başarılı okumanın `estimateLineDelay` kanıtı `ShutterModel`'e eklenir; karar (rolling/global ve Δt_row) atomik değişkenlerle tespit aşamasına yayımlanır.
* **Eşzamanlılık:** İş parçacıkları boşta `std::atomic::wait/notify` ile bekler; mutex ve koşul değişkeni yoktur. Aynı anda en fazla 5 kare tutulur (`kPipelineFramesInFlight`); kaynağın `maxBuffersInFlight` değeri bundan küçükse `start()` `InvalidArgument` döner.
* **Çekirdek sabitleme:** `PipelineConfig::affinity` her aşamayı bir çekirdeğe bağlar. Sabitleme iş parçacığının kendi içinde yapılır (Windows'ta `SetThreadAffinityMask(GetCurrentThread())`, Linux'ta `pthread_setaffinity_np(pthread_self())`). MinGW'de `std::thread::native_handle()` bir `HANDLE` değil winpthreads `pthread_t` olduğu için önceki dışarıdan sabitleme kodu MinGW'de derlenmiyordu; çapraz derleme bunu yakaladı.
* **Senkron mod:** `processFrame()` tespit ve okumayı çağıranın iş parçacığında çalıştırır; kendi kare döngüsü olan uygulamalar içindir. Kararlı durumda kare başına heap tahsisi 0'dır (testte sayılır).
* **DI / Fabrika:** `PipelineComponents` içindeki her bileşen (ön işlemci, tarayıcı, hizalama dedektörü, shutter telafisi, örnekleyici, çözücü, takipçiler) dışarıdan verilebilir; boş kalanları `DefaultComponentFactory` doldurur.

### Kare kaynakları

* **`MemoryFrameSource`:** Uygulamanın beslediği kaynak (dosya oynatma, adaptörü olmayan bir üretici SDK'sı, testler). `submit()` tampon boşalana kadar bekler (sınırsız bellek yerine geri basınç). Jetonlar nesil sayacı taşır; tekrar veya bilinmeyen `release()` yok sayılır ve sayılır.
* **`MediaFoundationFrameSource` (Windows):** IMFSourceReader asenkron modda (geri çağırma).
  * Cihaz seçimi: `deviceId` boş (ilk cihaz), dizin, sembolik bağlantı veya ad parçası. `enumerateDevices()` ve `enumerateFormats()` sorguları vardır.
  * Format seçimi: istenen çözünürlüğe ve FPS'e en yakın yerel tür seçilir; eşitlikte L8 > NV12 > YUY2 > MJPG. Okuyucu YUY2/MJPG'yi NV12'ye kendisi çevirir.
  * Yalnızca Y düzlemi, önceden ayrılmış max(bufferCount, 7) Gray8 yuvaya satır satır kopyalanır. Bu kopya zorunludur: MF örnek belleğini geri çağırma döner dönmez geri dönüştürür. Bu yüzden `zeroCopy = false` raporlanır.
  * Boş yuva yoksa en eski kuyruktaki kare ezilir; akış yavaş tüketicinin arkasında durmaz.
  * `CameraConfig::exposureNs > 0` ise IAMCameraControl ile elle pozlama ayarlanır. UVC birimi log2(saniye) olduğu için değer 2'nin kuvvetlerine yuvarlanır; örneğin 500 µs isteği 488 µs (2⁻¹¹ s) olur. Cihaz elle pozlamayı desteklemiyorsa `open()` `UnsupportedFeature` döner; sessizce otomatik pozlamada kalmaz.
  * Zaman damgası MF örnek zamanıdır (100 ns, yakalama cihazlarında QPC tabanlı). Pozlama başlangıcını mı okuma sonunu mu gösterdiği sürücüye bağlıdır.
  * COM her soğuk yol çağrısında MTA olarak başlatılıp kapatılır; nesneler MF'nin kendi iş parçacıkları sayesinde geçerli kalır. `acquire()` ve `release()` COM'a dokunmaz.
  * `stop()` okuyucuyu boşaltır (`Flush`) ve en fazla 2 s bekler; takılmış bir sürücü kontrol iş parçacığını sonsuza dek kilitleyemez.

### Örnekler

* `pmvision_scan_image a.pgm b.pgm`: senkron pipeline ile PGM (P5) dosyalarını okur. Bu konteynerde altın sembollerden üretilmiş iki dosyada doğrulandı (17° ve −30° döndürülmüş v1-Q ve v4-Q; Türkçe karakterli UTF-8 yük doğru).
* `pmvision_camera_demo --list` cihazları ve yerel formatları listeler. `pmvision_camera_demo --device 0 --size 1280x720 --fps 60 --exposure-us 500 --shutter auto` canlı okur ve saniyede bir istatistik basar: işlenen FPS, kamera ve pipeline düşürmeleri, ortalama gecikme, ROI kare sayısı, AutoDetect kararı. Ctrl+C ile durur.

### Ölçülen doğruluk (sentetik, testlerde sabitlenmiş)

| Test | Sonuç |
|---|---|
| Kalman, sabit ivme + titreşimli kare aralığı | hız hatası 12.5 px/s (\|v\| 1130 px/s, %1.1), 1 kare ileri tahmin hatası 0.77 px |
| Kalman, açısal hız ve ölçek hızı | −3.000 rad/s (gerçek −3.0), 0.800 /s (gerçek 0.8) |
| Pipeline, 1500 px/s hareket eden kod, 60 fps, 30 kare | 30/30 çözüldü; 29'u tahmini ROI'den; en kötü merkez hatası 0.27 px |
| AutoDetect, rolling sensör (Δt_row = 25 µs) | 24 karede rolling kararı, Δt_row = 25.3 µs |
| Üç iş parçacıklı çalışma, tampon muhasebesi | her tampon tam bir kez geri verildi (açık 0, geçersiz release 0); çalışırken `stop()` temiz |

### Faz 5 ölçümleri (bu konteyner, Xeon 2.1 GHz, 4 vCPU paylaşımlı sanal makine, GCC 13 -O3)

`pmvision_bench_pipeline`: v4-Q kod, 4 px/modül, 1500 px/s hareket, kareler zamanlamadan önce üretilir. Süreler pipeline'ın kendi `FrameStats` değerleridir (steady clock). Bu sanal makinede ardışık koşular arasında ±%30 oynama gözlendi.

| Senaryo | 1280×720 p50 / p99 | 1920×1080 p50 / p99 |
|---|---|---|
| Senkron, takip açık: tahmini ROI kareleri | 0.92 / 8.6 ms | 0.64 / 1.5 ms |
| Senkron, takip açık: periyodik tam tarama kareleri | 3.4 / 11.6 ms | 4.4 / 20.2 ms |
| Senkron, takip kapalı (her kare tam tarama) | 3.1 / 10.7 ms | 5.8 / 22.1 ms |
| 3 aşamalı, 60 fps üretici: yakalama → çözüm bitişi | 1.08 / 9.1 ms, 0 düşürme | 1.14 / 17.6 ms, 0 düşürme |
| 3 aşamalı, 240 fps üretici | 1.00 / 11.0 ms, 227.6 kare/s işlendi, 14/480 düşürme | 0.99 / 19.5 ms, 207.6 kare/s işlendi, 55/480 düşürme |

* Tüm senkron koşularda 300/300 kare çözüldü. 60 fps threaded koşuda 120 karenin 119'u çözüldü; kaçan kare, bench'in diziyi ileri-geri oynattığı dönüş anına denk geliyor (hız anlık ters dönüyor, gerçekçi değil). 240 fps koşusunda aynı görüntü dizisi 4 kat sık zaman damgasıyla verildiği için görünür hız 6000 px/s'dir.
* **Bench sırasında bulunup düzeltilen sorun:** Takip açıkken periyodik tam taramada izlenen kodun hız vektörü bulanıklık analizine "ipucu" olarak verildi. Analiz bu yönü tüm kareye zorladı, gereksiz tam kare deblur tetiklendi ve 1080p tam tarama p50 değeri 11 ms'ye çıktı. Artık tam taramalarda ipucu verilmiyor, eksen yapı tensöründen kestiriliyor; p50 4.4 ms'ye indi.

### Faz 5'in bilinen sınırları

* **Media Foundation adaptörü gerçek donanımda çalıştırılmadı.** Yalnızca uyarısız derlendiği doğrulandı. İlk Windows koşusunda doğrulanması gerekenler: cihaz listeleme, format seçimi, MJPG→NV12 dönüşümü, elle pozlama, `stop()`/`close()` sırası ve cihaz çıkarılınca `DeviceError`.
* **MF zaman damgası sensör saati değil.** Rolling shutter Δt_row için kalibrasyon veya AutoDetect gerekir. Global/rolling ayrımı sürücüden okunamaz.
* **UVC pozlaması kaba.** Pozlama 2'nin kuvvetleri adımlarıyla ayarlanır. Daha ince ayar üretici SDK'sı (GenICam vb.) gerektirir; bu adaptörün kapsamı dışında.
* **Tek hareket ipucu.** Tarayıcıya ROI başına değil, kare başına tek hız ipucu gider. Birden çok kod farklı yönlerde hareket ederse son izin hızı kullanılır.
* **Tam tarama maliyeti.** 1080p'de tam tarama p99 ~20 ms'dir. 60 fps'de bu, periyodik tam tarama karesinde bir kare bütçesini aşabilir; threaded modda latest-frame-wins bunu düşürmeye çevirir ve gecikme birikmez.

## 13. Faz 6: Canlı önizleme, tanı, sağlamlık zarfı ve kılavuz

### Kare başına geometri — `IResultObserver::onFrameAnnotated`

* Yeni `FrameAnnotations` yapısı her işlenen karede verilir. Tekilleştirme `onDetection` çağrısını bastırsa bile bu çağrı yapılır. İçeriği:
  * taranan tahmini ROI'ler
  * her aday için üç finder merkezi
  * dış çerçeve (okunduysa ölçülen köşeler, okunmadıysa finder tabanlı tahmin)
  * `trackId` ve okunma durumu
* Varsayılan gövdesi boş, sanal bir fonksiyondur. Mevcut observer'lar değişmeden derlenir.
* Sabit kapasitelidir (`StaticVector<…, 8>`), sıcak yolda tahsis yapmaz.
* Test: `Pipeline.AnnotationsReportEveryFrameDespiteDeduplication`. 12 karede 1 `onDetection` ve 12 annotation alındı. Finder ve merkez hatası < 1.5 px, ROI gerçek merkezi içeriyor.

### Kamera demosu: önizleme penceresi (Win32 + GDI)

* Ek bağımlılık yoktur, yalnızca `user32` ve `gdi32` kullanılır.
* **Görüntü akışı:** `PreviewTapSource` bir dekoratördür (`IFrameSource`). Kamerayı sarar ve en yeni luma düzlemini kopyalar. Kilit `try_lock` ile alınır, bu yüzden yakalama iş parçacığı arayüzü hiç beklemez.
* **Çizim:** Pencere ~30 Hz'de çift tamponla (bellek DC + `StretchDIBits`, 8 bit gri palet) boyanır. Üzerine ROI, finder, çerçeve, metin ve istatistikler çizilir.
* **Süre:** Pencere kapanana, Esc'e ya da Ctrl+C'ye kadar çalışır. `--seconds` verilmezse süre sınırı yoktur. `--no-window` yalnızca konsol modudur.

### Kamera tanısı — `MediaFoundationFrameSource::lastError()`

* Her hata yolu, başarısız adımı ve HRESULT kodunu kaydeder.
* Bilinen durumlar için açıklama eklenir:
  * `E_ACCESSDENIED`: gizlilik ayarı
  * `MF_E_HW_MFT_FAILED_START_STREAMING` ve `…_PREEMPTED`: kamera başka uygulamada
  * `…_INVALIDATED`: kamera çıkarıldı
  * eşleşmeyen cihaz kimliği, elle pozlama desteği yok, NV12 dönüştürücü yok, `MFStartup` (Windows N)
* Demo beş başlangıç adımını yazar. 3 s içinde kare gelmezse uyarır. Hatayı konsolda ve bir mesaj kutusunda gösterir.

### Sağlamlık zarfı — `tests/test_robustness.cpp`

Uçtan uca okuma oranı senkron pipeline ile, tek bozulma değiştirilerek ve 8 açıda ölçüldü. Testler bu değerleri sabitler ve yanlış içerik döndürülmediğini kontrol eder. Tablo [USAGE.md §5](USAGE.md)'te. Öne çıkanlar:

* Hareket bulanıklığı 1.5 modüle kadar 8/8, 2 modülde 7/8, 2.5 modülde 0/8. Pozlama süresi seçimi bu sınıra göre yapılmalıdır (USAGE §4).
* **Düşük kontrast sınırı Bradley-Roth eşiğinden gelir.** Bias 0.15 iken bir piksel ancak yerel ortalamanın 0.85 katının altındaysa koyu sayılır. Orta griye yakın etiketlerde ~37 gri seviyeden küçük fark ayrılamaz: kontrast 40'ta 8/8, 30'da 0/8.
  * Bias 0.05 ile 20 gri seviye 8/8 okunur, ama 2.5 px modüllerde oran 6/8'e düşer.
  * Ayrıca bias 0.08 ve 0.05, iki mevcut tarayıcı testini bozdu (büyük/küçük sembol ve 11 px bulanıklık). Bu yüzden varsayılan değiştirilmedi; ayar belgelendi.

### Faz 6'nın bilinen sınırları

* **Önizleme ve MF adaptörü gerçek donanımda çalıştırılmadı.** Bu konteynerde wine çalışmıyor ve kamera yok.
* **Planlanıp yapılmayanlar:** Modül örnekleyicinin vektörleştirilmesi ve tam taramanın hızlandırılması bu fazda yapılmadı. Ölçümler Faz 4–5 ile aynıdır (1080p tam tarama p50 ~4–6 ms, p99 ~20 ms).
* **Sağlamlık zarfı sentetiktir.** Gerçek kamera kayıtlarından bir regresyon seti yoktur. Bu set ancak kullanıcı tarafında kaydedilen görüntülerle kurulabilir.
* **Düşük kontrast için otomatik eşik yoktur.** Kontrasta uyarlanan bir eşik (örneğin hiçbir şey bulunamayınca düşük bias ile tekrar tarama) eklenmedi; bias elle ayarlanır.

## 14. Faz 7: Yüksek hız, çok çekirdek, ARM/NEON ve V4L2

Hedef: dizüstü bilgisayarda ve Jetson Orin NX gibi ARM64 kartlarda kare başına süreyi düşürmek, okuma oranını düşürmeden. Hazır bir kütüphane kullanılmadı. Aşağıdaki her yol, skaler ve tek iş parçacıklı yolla **bit-özdeş** çıktı verir ve bu testlerle sabitlenmiştir (`tests/test_parallel.cpp`).

### Çok çekirdek — `core/parallel.hpp`

* `IParallelExecutor` (Strategy): `forEach(count, TaskRef)`. `SerialExecutor` ve `ThreadPoolExecutor` iki uygulamadır. `TaskRef` sahiplenmeyen, tahsissiz bir çağrılabilir referansıdır.
* **İş havuzu:** Kalıcı işçi iş parçacıkları. Görevler (nesil, indeks) çiftini tutan 64 bitlik bir bilet üzerinde compare-exchange ile alınır. Yeni iş tanımlanmadan önce bilet "kapatılır" (yeni nesil, tükenmiş indeks), tanımdan sonra açılır. Bekleme önce en fazla 20 µs döner, sonra koşul değişkeninde uyur. Kilit yalnızca uyumayı korur, görev çalışırken tutulmaz. İş sırasında tahsis yoktur.
* **Testlerin bulduğu iki yarış koşulu (düzeltildi):**
  1. Önceki işi bitmiş bir işçi, eski bilet değerini *yeni* işin görev sayısıyla karşılaştırıp yeni nesil yayımlanmadan önce hayali bir indeksi alabiliyordu. Sonuç: tamamlanma sayacı hedefi aşıyor, çağıran sonsuza dek bekliyordu. Çözüm: bileti kapatma adımı ve `count` üzerinde release/acquire.
  2. Yıkıcı `stop` bayrağını, işçi "son görülen bileti" okuduktan sonra koyarsa işçi uyanmıyordu. Çözüm: `stop` bekleme koşulunun parçası.
  Her ikisi de `Parallel.EveryTaskRunsExactlyOnce` testinde (400 iş, 1–7 iş parçacığı) yakalandı. Döngüde 30 tekrar ve TSan altında temiz.
* **Tane (grain):** `kParallelGrainPixels = 128K`. Daha küçük görüntüler (tahmini ROI'ler, kaba piramit seviyeleri) çağıran iş parçacığında kalır. Ölçüm: 64K tanede ve 270 µs'lik bir dönme süresinde 4 iş parçacığı tam taramayı yavaşlatıyordu (SMT kardeş çekirdeklerde dönen işçiler ana iş parçacığını yavaşlatıyor). Mevcut ayarlarla tek iş parçacığına göre fark ölçüm gürültüsü içinde.
* **Pipeline'a bağlantı:** `PipelineConfig::detectThreads` (0 = otomatik: donanım iş parçacığı ≤ 4 ise 1, değilse min(4, hw − 3), yani yakalama, çözme ve uygulama için birer çekirdek bırakılır). Havuzu tespit aşamasının tarayıcısı sahiplenir. `affinity.detectWorkersFirstCore` işçileri ardışık çekirdeklere sabitler. `resolveDetectThreads()` seçilen sayıyı verir.
* **Paralelleşen adımlar:**
  * Bradley-Roth eşikleme: satır bantları ve karo aralığı geçişi.
  * Bulanıklık analizi: yapı tensörü ve histogram geçişleri, bantlar halinde. Tamsayı sayaçlar atomik olarak birleştirilir, bu yüzden sonuç sıradan bağımsızdır.
  * Yönlü deblur: kaydırma (shear) satırları, 8 satırlık demetler (her işçinin kendi satır tamponları vardır), geri kaydırma satırları ve transpoze blokları.
* **Bilinçli olarak seri kalanlar:**
  * İntegral görüntü bellek yazma bant genişliğiyle sınırlı. Sütun bantlı paralel sürüm denendi, daha hızlı değildi, kaldırıldı.
  * Bulucu tarayıcı seri kaldı. Bant birleştirmesi, isabet ortalamasının sırasını değiştirip sonucu bit düzeyinde etkiler.
  * Sauvola seri kaldı. Varsayılan yöntem değil.

### Tek çekirdek hızlandırmaları

* **İntegral görüntü:** Satır önek toplamı ile önceki satırın eklenmesi tek geçişte birleştirildi. AVX2 ve NEON çekirdekleri 16 pikselik blokları yazmaç içinde önek toplar. Blok toplamları taşıma zincirinin dışında yayınlanır, böylece döngüde taşınan bağımlılık 16 pikselde bir vektör toplamaya iner (skalerde piksel başına bir toplama). 1080p: ~0.9 → ~0.5 ms.
* **Bradley-Roth aralık terimi (düşük kontrast):** Bir piksel ayrıca, pencere ortalamasının yerel karo aralığının `rangeFraction` (0.25) katından daha altında kalırsa koyu sayılır. Bu fark hiçbir zaman `minContrast/2`'nin altına inmez ve gürültü tabanı (karo aralıklarının 10. yüzdeliğinin yarısı) ile alttan sınırlanır. Yüksek kontrastta klasik bias terimi baskındır, davranış değişmez. Sonuç: varsayılan ayarlar 20 gri seviyelik kontrastı 8/8 okur (Faz 6'da 40'ın altı 0/8'di). Tablo USAGE §5'te.
* **Eşikleme çekirdekleri:** Kenar sütunları dahil her kırpma bölgesi için tek çağrı yapılır. Karo ofsetleri sütun başına tabloya çevrilir. Karo min/max sütun yönünde vektörleştirildi. AVX2, NEON ve skaler yollar aynı float ifadeleri aynı sırada hesaplar (`-ffp-contract=off`), sonuç bit-özdeştir.
* **Bulanıklık analizi:** Tamsayı merkezi farklar kullanılır. Histogramlar yalnızca sayaç tutar, toplamlar kutu merkezlerinden hesaplanır. Örnek adımı uyarlamalıdır (en fazla 262 144 örnek). 1080p: 5.3 → ~1.4 ms (tek iş parçacığı).
* **Bulucu tarayıcı:** Tekdüze piksel dizileri 8'er bayt atlanır. 64 bitlik okuma, tekrarlanan değerle XOR alınır ve ilk farklı bayt sondaki sıfırların sayısından bulunur (big-endian'da baştaki sıfırlar). Sahnelerin büyük kısmı uzun tekdüze dizilerden oluştuğu için piksel başına karşılaştırma yerine 8 pikselde bir karşılaştırma yapılır.
* **Matris okuma:** Veri modülü gezintisinde, modül başına hizalama koordinatı döngüsü yerine `FunctionModuleMap` (sürüm başına bit haritası, dikdörtgenlerden O(dim) sürede kurulur) ve `MaskTile` (Tablo 10 maskeleri 12×12 periyotludur) kullanılır. Her ikisi de spesifikasyon fonksiyonlarıyla 40 sürüm × tüm modüller için karşılaştırılarak test edildi. v40 matris çözümü: 0.98 → 0.31 ms.
* **Modül örnekleyici:** İç bölgedeki modüllerde (beş örneğin hepsi görüntü içindeyse) kırpmasız çift doğrusal örnekleme yapılır; sonuç aynıdır. Sınıflandırmada modül başına iki bölme yerine sembol başına bir bölme yapılır. Ölçülen kazanç küçüktür (v40: ~2.2 → ~1.9 ms, gürültü içinde). Örnekleyici v40'ta hâlâ modül başına ~60 ns harcıyor.

### Kamera: V4L2 adaptörü (Linux, Jetson)

* `V4l2FrameSource` (`camera/v4l2_source.hpp`). Yalnızca çekirdek UAPI başlığı ve POSIX çağrıları (`open`, `ioctl`, `mmap`, `poll`) kullanılır.
* **Sistem çağrıları arayüz arkasında:** `IV4l2Device` (Strategy). Testlerde çekirdeğin tampon durum makinesini taklit eden bir cihaz kullanılır: REQBUFS, QUERYBUF, mmap, QBUF/DQBUF, STREAMON/OFF, kontroller ve çok düzlemli (MPLANE) düğümler.
* **Format sırası:** GREY > Y16/Y12/Y10 > NV12/NV21/YU12/YV12 > YUYV/UYVY/YVYU/VYUY > 8 bit Bayer > 10/12/16 bit Bayer. `V4l2Options::preferredFourcc` ile zorlanabilir. MJPEG ve H.264 reddedilir: çözmeleri tüm QR hattından pahalıdır.
* **Sıfır kopya:** GREY ve 4:2:0 formatlarında FrameView doğrudan mmap tamponunu gösterir. Diğer formatlar `acquire()` içinde, sürücü tamponu başına önceden ayrılmış bir gri yuvaya dönüştürülür. `open()` sonrası tahsis yoktur.
* **Tampon sözleşmesi:** En az 6 tampon istenir (üç aşamalı pipeline 5 kare tutar). Tampon `release()` ile sürücüye geri verilir. Token'lar `start()` neslini taşır: yeniden başlatmadan önceki ve ikinci kez yapılan release'ler yok sayılır. Hatalı (`V4L2_BUF_FLAG_ERROR`) kareler yeniden kuyruğa konur, iletilmez. Sıra numarası boşlukları ve hatalı kareler `framesDropped()` sayacına eklenir.
* **Zaman damgası:** Sürücü CLOCK_MONOTONIC veriyorsa o kullanılır (Linux'ta `steady_clock` ile aynı saattir), vermiyorsa kuyruktan alma anı. Damga pozlama başlangıcıysa (SOE) uygulanan pozlama eklenir, böylece okuma başlangıcına yaklaşılır. Kare sonu (EOF) damgaları olduğu gibi geçer.
* **Pozlama:** `V4L2_CID_EXPOSURE_AUTO = manual` ve `V4L2_CID_EXPOSURE_ABSOLUTE` (100 µs birimi; aralığa kırpılır, adıma yuvarlanır). Düğüm desteklemiyorsa `open()` `UnsupportedFeature` döner, sessizce otomatik pozlamada kalmaz.
* **Ham format dönüştürücüleri** (`camera/raw_convert.hpp`, tüm platformlar): paketli 4:2:2 luma, 16 bitlik kaplardan 8 bite kaydırma, Bayer → gri.
  * Bayer → gri tam çözünürlükte yeşil kanaldır. Kırmızı/mavi noktalarda yeşil, yeşil farkı ve aynı rengin ikinci farkının toplamı küçük olan yönde (yatay veya dikey) enterpole edilir. Aynı rengin ikinci farkının dörtte biri çıkarılarak kenar konumu korunur.
  * Eksene paralel kenarlarda sonuç tam olarak doğrudur (test edildi). 0.2 rad döndürülmüş bir kodda en büyük hata 59 gri seviyedir (kenar piksellerinde).
* **Demo:** `pmvision_v4l2_demo` (konsol; SSH ile başsız çalışır). Format, pozlama, kaydırma, iş parçacığı ve çekirdek seçenekleri vardır. Saniyede bir kare hızı, düşürmeler ve aşama süreleri yazılır.

### ARM64 / Jetson derlemesi

* `cmake/toolchains/aarch64-linux-gnu.cmake`: GNU çapraz derleyici. qemu varsa `CMAKE_CROSSCOMPILING_EMULATOR` olarak ayarlanır.
* NEON çekirdekleri (eşikleme, integral) AArch64'te her zaman etkindir. `simd::forceScalar()` ile kapatılabilir.
* Bu konteynerde: aarch64 derlemesi `-Werror` ile uyarısız. qemu-aarch64 altında 140/140 test geçti; NEON aktifti ve NEON ile skaler çıktılar bit-özdeşti. **qemu süreleri Jetson performansı hakkında bilgi vermez.**

### Faz 7 ölçümleri (bu konteyner, Xeon 2.1 GHz, 4 vCPU paylaşımlı sanal makine, GCC 13 -O3, 1920×1080)

`pmvision_bench_detect [iş parçacığı]`. Değerler üç koşunun p50 medyanıdır. Bu sanal makinede ardışık koşular arasında ±%30 oynama var. Faz 6 sütunu aynı makinede Faz 7 öncesi ölçümdür.

| Ölçüm | Faz 6 | Faz 7, 1 iş parçacığı | Faz 7, 4 iş parçacığı |
|---|---|---|---|
| İntegral görüntü | ~1.1 ms | 0.63 ms | 0.49 ms (seri yol) |
| Bradley-Roth (AVX2) | 1.57 ms | 1.47 ms (aralık terimi dahil) | 0.71 ms |
| Bulanıklık analizi | 5.3 ms | 2.18 ms | 0.71 ms |
| Deblur, L = 9 px | 30–50 ms | 41–47 ms | 13.8–14.2 ms |
| Tam tarama, kod var | 1.38 ms | 1.67 ms | 1.80 ms |
| Tam tarama, 8 px hareket bulanıklığı | 13.9 ms | 17.9 ms | 9.1 ms |
| Tam tarama, kod yok (en kötü durum) | 5.8 ms | 4.3 ms | 4.0 ms |
| Tahmini ROI 400×400, bulanık | – | 2.8 ms | 2.2 ms |

* Tek iş parçacıklı satırlar Faz 6 ile aynı koşuda ölçülmedi. Aynı kodun ayrı koşularında (`scanprof`, 400–1000 tekrar) "kod var" taraması tek ve dört iş parçacığında 1.12–1.14 ms (en iyi), 1.2–1.6 ms (ortalama) ölçüldü. Tablodaki farklar bu gürültü aralığındadır.
* Pipeline (`pmvision_bench_pipeline`, 1080p, otomatik iş parçacığı = bu 4 vCPU makinede 1):
  * takip kapalı tam tarama p50/p99: 5.8/22.1 ms (Faz 5) → 4.3/13.9 ms
  * 240 fps üreticide düşürme: 55/480 → 30/480
* Kod çözme (`pmvision_bench_decode`): v40 matris çözümü 0.98 → 0.31 ms, v25 0.35 → 0.11 ms.

### Faz 7'nin bilinen sınırları

* **Jetson üzerinde hiçbir şey ölçülmedi.** NEON yolu qemu altında doğruluk açısından test edildi. Jetson'daki hız, çekirdek sayısı ve ARM çekirdeklerinin bellek bant genişliği bu ortamda ölçülemez. İlk Jetson koşusunda `pmvision_bench_detect 1` ve `pmvision_bench_detect 4` çalıştırılmalıdır.
* **V4L2 adaptörü gerçek bir cihazla çalıştırılmadı.** Bu konteynerde `/dev/video*` yok ve `vivid` modülü yüklenemiyor. Durum makinesi simüle cihazla, uçtan uca okuma dahil test edildi. Gerçek sürücülerde doğrulanması gerekenler:
  * Jetson VI düğümlerinde RAW10/12 verisinin 16 bit içinde hangi bitlere yerleştiği. Varsayılan kaydırma LSB hizalı veri içindir. Görüntü çok karanlık veya doygunsa `--shift` ile ayarlanmalıdır.
  * Sürücünün pozlama kontrolü. Jetson CSI sensörleri pozlamayı çoğunlukla Argus/ISP üzerinden verir, V4L2 kontrolü olmayabilir. Bu durumda `open()` açıkça hata döner.
* **Ham Bayer ISP'siz kullanılır.** Siyah seviye, lens gölgelenmesi ve beyaz dengesi uygulanmaz. Siyah-beyaz kodlarda yeşil kanal yeterlidir. Renkli etiketlerde kontrast değişebilir.
* **Fizik yazılımla aşılamaz.** Pozlama süresince oluşan bulanıklık 2.3 modülü aşınca bilgi kaybolur (kutu çekirdeğinin sıfırı modül frekansına düşer). Deblur bu sınırın altında çalışır. Çözüm kısa pozlama ve güçlü/flaşlı aydınlatmadır (USAGE §4).
* **Tam tarama hâlâ en pahalı kare.** 1080p'de 4–18 ms sürer. Takip açıkken 15 karede bir yapılır. Çok çekirdek bulanık karelerde belirgin kazanç sağlar, keskin karelerde fark ölçüm gürültüsü içindedir.
* **MJPEG desteklenmez.** Yalnızca MJPEG veren USB kameralar için YUYV modu seçilmelidir (çözünürlük/fps düşebilir) ya da GREY/YUYV veren bir endüstriyel kamera kullanılmalıdır.
