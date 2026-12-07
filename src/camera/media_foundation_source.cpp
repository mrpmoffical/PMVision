// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/camera/media_foundation_source.hpp"

#if defined(_WIN32)

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>

#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfobjects.h>
#include <mfreadwrite.h>
#include <strmif.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <limits>
#include <mutex>

namespace pmvision {

namespace {

// ---------------------------------------------------------------------------
// Small COM helpers (no WRL / ATL dependency).

template <typename T>
class ComPtr {
public:
    ComPtr() noexcept = default;
    ~ComPtr() { reset(); }
    ComPtr(const ComPtr& o) noexcept : p_(o.p_) {
        if (p_ != nullptr) {
            p_->AddRef();
        }
    }
    ComPtr& operator=(const ComPtr& o) noexcept {
        if (this != &o) {
            ComPtr tmp(o);
            std::swap(p_, tmp.p_);
        }
        return *this;
    }
    ComPtr(ComPtr&& o) noexcept : p_(o.p_) { o.p_ = nullptr; }
    ComPtr& operator=(ComPtr&& o) noexcept {
        if (this != &o) {
            reset();
            p_ = o.p_;
            o.p_ = nullptr;
        }
        return *this;
    }

    /// Takes ownership of an already AddRef'ed pointer.
    void attach(T* p) noexcept {
        reset();
        p_ = p;
    }
    void reset() noexcept {
        if (p_ != nullptr) {
            p_->Release();
            p_ = nullptr;
        }
    }
    [[nodiscard]] T** put() noexcept {
        reset();
        return &p_;
    }
    [[nodiscard]] T* get() const noexcept { return p_; }
    T* operator->() const noexcept { return p_; }
    explicit operator bool() const noexcept { return p_ != nullptr; }

    template <typename U>
    [[nodiscard]] ComPtr<U> as() const noexcept {
        ComPtr<U> out;
        if (p_ != nullptr) {
            void* raw = nullptr;
            if (p_->QueryInterface(__uuidof(U), &raw) >= 0) {
                out.attach(static_cast<U*>(raw));
            }
        }
        return out;
    }

private:
    T* p_ = nullptr;
};

[[nodiscard]] constexpr bool failed(HRESULT hr) noexcept { return hr < 0; }

/// Per-call COM apartment scope. Media Foundation's own work-queue threads
/// keep the MTA alive while MF is started, so objects created inside one
/// scope stay valid after it ends and calls may come from any thread.
class ComScope {
public:
    ComScope() noexcept {
        const HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        uninit_ = !failed(hr);                // S_OK or S_FALSE: balanced by CoUninitialize.
        ok_ = uninit_ || hr == RPC_E_CHANGED_MODE; // Caller's STA is usable too.
    }
    ~ComScope() {
        if (uninit_) {
            CoUninitialize();
        }
    }
    ComScope(const ComScope&) = delete;
    ComScope& operator=(const ComScope&) = delete;
    ComScope(ComScope&&) = delete;
    ComScope& operator=(ComScope&&) = delete;
    [[nodiscard]] bool ok() const noexcept { return ok_; }

private:
    bool uninit_ = false;
    bool ok_ = false;
};

/// MFStartup / MFShutdown pair (MF reference-counts them).
class MfScope {
public:
    MfScope() noexcept : ok_(!failed(MFStartup(MF_VERSION, MFSTARTUP_LITE))) {}
    ~MfScope() { reset(); }
    MfScope(const MfScope&) = delete;
    MfScope& operator=(const MfScope&) = delete;
    MfScope(MfScope&&) = delete;
    MfScope& operator=(MfScope&&) = delete;
    void reset() noexcept {
        if (ok_) {
            MFShutdown();
            ok_ = false;
        }
    }
    [[nodiscard]] bool ok() const noexcept { return ok_; }

private:
    bool ok_ = false;
};

[[nodiscard]] std::string toUtf8(const wchar_t* w, std::size_t len) {
    if (w == nullptr || len == 0) {
        return {};
    }
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, static_cast<int>(len), nullptr, 0, nullptr, nullptr);
    if (n <= 0) {
        return {};
    }
    std::string s(static_cast<std::size_t>(n), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w, static_cast<int>(len), s.data(), n, nullptr, nullptr);
    return s;
}

[[nodiscard]] std::string allocatedString(IMFAttributes* attrs, const GUID& key) {
    LPWSTR w = nullptr;
    UINT32 len = 0;
    if (failed(attrs->GetAllocatedString(key, &w, &len))) {
        return {};
    }
    std::string s = toUtf8(w, len);
    CoTaskMemFree(w);
    return s;
}

/// Plain-language hints for the HRESULTs users actually meet.
[[nodiscard]] const char* hintFor(HRESULT hr) noexcept {
    switch (static_cast<std::uint32_t>(hr)) {
    case 0x80070005U: // E_ACCESSDENIED
        return ": access denied - check Settings > Privacy & security > Camera "
               "(camera access and 'let desktop apps access your camera' must be on)";
    case 0xC00D3704U: // MF_E_HW_MFT_FAILED_START_STREAMING
    case 0xC00D3EA3U: // MF_E_VIDEO_RECORDING_DEVICE_PREEMPTED
        return ": the camera is in use by another application (close Teams, Zoom, the Camera app, ...)";
    case 0xC00D3EA2U: // MF_E_VIDEO_RECORDING_DEVICE_INVALIDATED
        return ": the camera was disconnected";
    case 0x80070020U: // ERROR_SHARING_VIOLATION
        return ": the camera is locked by another process";
    default:
        return "";
    }
}

[[nodiscard]] char asciiLower(char c) noexcept {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

[[nodiscard]] bool equalsIgnoreCase(std::string_view a, std::string_view b) noexcept {
    return a.size() == b.size() &&
           std::equal(a.begin(), a.end(), b.begin(), [](char x, char y) { return asciiLower(x) == asciiLower(y); });
}

[[nodiscard]] bool containsIgnoreCase(std::string_view hay, std::string_view needle) noexcept {
    if (needle.empty()) {
        return true;
    }
    const auto it = std::search(hay.begin(), hay.end(), needle.begin(), needle.end(),
                                [](char x, char y) { return asciiLower(x) == asciiLower(y); });
    return it != hay.end();
}

[[nodiscard]] bool allDigits(std::string_view s) noexcept {
    return !s.empty() && std::all_of(s.begin(), s.end(), [](char c) { return c >= '0' && c <= '9'; });
}

/// Owns the IMFActivate array returned by MFEnumDeviceSources.
class DeviceList {
public:
    DeviceList() noexcept = default;
    ~DeviceList() {
        for (UINT32 i = 0; i < count_; ++i) {
            devices_[i]->Release();
        }
        CoTaskMemFree(devices_);
    }
    DeviceList(const DeviceList&) = delete;
    DeviceList& operator=(const DeviceList&) = delete;
    DeviceList(DeviceList&&) = delete;
    DeviceList& operator=(DeviceList&&) = delete;

    [[nodiscard]] Status enumerate() noexcept {
        ComPtr<IMFAttributes> attrs;
        if (failed(MFCreateAttributes(attrs.put(), 1)) ||
            failed(attrs->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID)) ||
            failed(MFEnumDeviceSources(attrs.get(), &devices_, &count_))) {
            return ErrorCode::DeviceError;
        }
        return Status::ok();
    }
    [[nodiscard]] UINT32 size() const noexcept { return count_; }
    [[nodiscard]] IMFActivate* operator[](UINT32 i) const noexcept { return devices_[i]; }

    /// Resolves a CameraConfig::deviceId to an index (see header).
    [[nodiscard]] Result<UINT32> select(std::string_view id) const {
        if (count_ == 0) {
            return ErrorCode::NotFound;
        }
        if (id.empty()) {
            return UINT32{0};
        }
        if (allDigits(id)) {
            std::uint64_t v = 0;
            for (const char c : id) {
                v = v * 10U + static_cast<std::uint64_t>(c - '0');
                if (v >= count_) {
                    return ErrorCode::NotFound;
                }
            }
            return static_cast<UINT32>(v);
        }
        const bool isLink = id.size() > 4 && id.substr(0, 4) == "\\\\?\\";
        for (UINT32 i = 0; i < count_; ++i) {
            if (isLink) {
                if (equalsIgnoreCase(allocatedString(devices_[i], MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK), id)) {
                    return i;
                }
            } else if (containsIgnoreCase(allocatedString(devices_[i], MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME), id)) {
                return i;
            }
        }
        return ErrorCode::NotFound;
    }

private:
    IMFActivate** devices_ = nullptr;
    UINT32 count_ = 0;
};

constexpr DWORD kVideoStream = static_cast<DWORD>(MF_SOURCE_READER_FIRST_VIDEO_STREAM);
constexpr DWORD kAllStreams = static_cast<DWORD>(MF_SOURCE_READER_ALL_STREAMS);

[[nodiscard]] int subtypeRank(const GUID& g) noexcept {
    if (g == MFVideoFormat_L8) {
        return 0;
    }
    if (g == MFVideoFormat_NV12) {
        return 1;
    }
    if (g == MFVideoFormat_YUY2) {
        return 2;
    }
    if (g == MFVideoFormat_MJPG) {
        return 3;
    }
    return 4;
}

[[nodiscard]] std::string subtypeName(const GUID& g) {
    if (g == MFVideoFormat_L8) {
        return "L8";
    }
    // Every other MF video subtype is a FOURCC in Data1 (or a D3DFORMAT number).
    std::string s;
    const auto v = static_cast<std::uint32_t>(g.Data1);
    for (int i = 0; i < 4; ++i) {
        const auto c = static_cast<char>((v >> (8 * i)) & 0xFFU);
        if (c < 0x20 || c > 0x7E) {
            return std::to_string(v);
        }
        s.push_back(c);
    }
    return s;
}

struct NativeType {
    ComPtr<IMFMediaType> type;
    GUID subtype{};
    UINT32 width = 0;
    UINT32 height = 0;
    UINT32 fpsNum = 0;
    UINT32 fpsDen = 1;
};

[[nodiscard]] bool describe(IMFMediaType* t, NativeType& out) noexcept {
    GUID major{};
    if (failed(t->GetGUID(MF_MT_MAJOR_TYPE, &major)) || major != MFMediaType_Video ||
        failed(t->GetGUID(MF_MT_SUBTYPE, &out.subtype)) ||
        failed(MFGetAttributeSize(t, MF_MT_FRAME_SIZE, &out.width, &out.height)) || out.width == 0 ||
        out.height == 0) {
        return false;
    }
    if (failed(MFGetAttributeRatio(t, MF_MT_FRAME_RATE, &out.fpsNum, &out.fpsDen)) || out.fpsDen == 0) {
        out.fpsNum = 0;
        out.fpsDen = 1;
    }
    return true;
}

/// Lexicographic cost: resolution distance, frame-rate distance, subtype rank.
struct TypeCost {
    double resolution = 0.0;
    double fps = 0.0;
    int rank = 0;
    [[nodiscard]] bool operator<(const TypeCost& o) const noexcept {
        if (resolution != o.resolution) {
            return resolution < o.resolution;
        }
        if (fps != o.fps) {
            return fps < o.fps;
        }
        return rank < o.rank;
    }
};

[[nodiscard]] TypeCost costOf(const NativeType& t, const CameraConfig& want) noexcept {
    TypeCost c;
    const double w = static_cast<double>(t.width);
    const double h = static_cast<double>(t.height);
    if (want.resolution.empty()) {
        c.resolution = -w * h;
    } else {
        c.resolution = std::abs(w - want.resolution.width) + std::abs(h - want.resolution.height);
    }
    const double fps = t.fpsDen == 0 ? 0.0 : static_cast<double>(t.fpsNum) / static_cast<double>(t.fpsDen);
    const double wantFps = want.frameRate.value();
    // Rounded so that 29.97 vs 30.0 differences do not override the subtype preference.
    c.fps = std::round((wantFps > 0.0 ? std::abs(fps - wantFps) : -fps) * 10.0) / 10.0;
    c.rank = subtypeRank(t.subtype);
    return c;
}

constexpr std::uint64_t kSlotBits = 16;

[[nodiscard]] std::uint64_t makeToken(std::uint32_t slot, std::uint32_t generation) noexcept {
    return (static_cast<std::uint64_t>(generation) << kSlotBits) | (static_cast<std::uint64_t>(slot) + 1U);
}

std::atomic<std::uint32_t> gNextSourceId{0x4D460000U}; // "MF" prefix, distinct from other adapters.

class ReaderCallback;

} // namespace

// ---------------------------------------------------------------------------

struct MediaFoundationFrameSource::Impl {
    enum class SlotState : std::uint8_t { Free, Writing, Queued, Acquired };
    struct Slot {
        std::unique_ptr<std::uint8_t[]> pixels;
        FrameMetadata meta{};
        std::uint32_t generation = 0;
        SlotState state = SlotState::Free;
    };

    CameraConfig config{};
    std::string nativeSubtype;
    std::string friendlyName;
    DurationNs exposureNs = 0;
    std::uint32_t sourceId = 0;

    std::unique_ptr<MfScope> mf;
    ComPtr<IMFMediaSource> source;
    ComPtr<IMFSourceReader> reader;
    ReaderCallback* callback = nullptr; // Owned via COM reference.

    std::int32_t width = 0;
    std::int32_t height = 0;
    LONG defaultStride = 0;

    std::vector<Slot> slots;
    std::vector<std::uint32_t> queue; // Ring of slot indices, oldest first.
    std::size_t queueHead = 0;
    std::size_t queueSize = 0;

    mutable std::mutex mutex;
    std::condition_variable frameReady;
    std::condition_variable idle;
    bool open = false;
    bool running = false;
    bool readPending = false;
    bool flushPending = false;
    bool endOfStream = false;
    ErrorCode streamError = ErrorCode::Ok;
    std::uint64_t frameIndex = 0;

    std::atomic<std::uint64_t> dropped{0};
    std::atomic<std::uint64_t> captured{0};

    /// Human-readable cause of the last failure (step + HRESULT).
    char lastError[384] = {};
    Status fail(ErrorCode code, const char* what, HRESULT hr = S_OK) noexcept {
        if (hr != S_OK) {
            std::snprintf(lastError, sizeof(lastError), "%s (HRESULT 0x%08lX)%s", what,
                          static_cast<unsigned long>(static_cast<std::uint32_t>(hr)), hintFor(hr));
        } else {
            std::snprintf(lastError, sizeof(lastError), "%s", what);
        }
        return code;
    }
    /// True if `hr` succeeded; otherwise records `what` and the HRESULT.
    bool ok(HRESULT hr, const char* what) noexcept {
        if (failed(hr)) {
            (void)fail(ErrorCode::DeviceError, what, hr);
            return false;
        }
        return true;
    }

    // Reader callback entry points (MF work-queue threads).
    void onReadSample(HRESULT hr, DWORD flags, LONGLONG timestamp, IMFSample* sample) noexcept;
    void onFlush() noexcept;

    [[nodiscard]] Status configureStream(const CameraConfig& want);
    [[nodiscard]] Status applyExposure(DurationNs requested) noexcept;
    [[nodiscard]] Status refreshOutputGeometry() noexcept;
    [[nodiscard]] bool copyLuma(IMFSample* sample, std::uint8_t* dst) const noexcept;
    void pushQueued(std::uint32_t index) noexcept {
        queue[(queueHead + queueSize) % queue.size()] = index;
        ++queueSize;
    }
    [[nodiscard]] std::uint32_t popQueued() noexcept {
        const std::uint32_t i = queue[queueHead];
        queueHead = (queueHead + 1U) % queue.size();
        --queueSize;
        return i;
    }
    void requeueFreeAll() noexcept {
        while (queueSize > 0) {
            slots[popQueued()].state = SlotState::Free;
        }
    }
};

namespace {

// COM interfaces have no virtual destructor by design: objects are destroyed
// by their own Release(), never through `delete` on an interface pointer.
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wnon-virtual-dtor"
#endif

/// IMFSourceReaderCallback forwarding to Impl. detach() blocks until a
/// callback in progress has returned, after which no call reaches Impl.
class ReaderCallback final : public IMFSourceReaderCallback {
public:
    explicit ReaderCallback(MediaFoundationFrameSource::Impl* owner) noexcept : owner_(owner) {}

    ReaderCallback(const ReaderCallback&) = delete;
    ReaderCallback& operator=(const ReaderCallback&) = delete;
    ReaderCallback(ReaderCallback&&) = delete;
    ReaderCallback& operator=(ReaderCallback&&) = delete;

    void detach() noexcept {
        const std::lock_guard<std::mutex> lock(mutex_);
        owner_ = nullptr;
    }

    HRESULT STDMETHODCALLTYPE QueryInterface(REFIID riid, void** ppv) override {
        if (ppv == nullptr) {
            return E_POINTER;
        }
        if (riid == __uuidof(IUnknown) || riid == __uuidof(IMFSourceReaderCallback)) {
            *ppv = static_cast<IMFSourceReaderCallback*>(this);
            AddRef();
            return S_OK;
        }
        *ppv = nullptr;
        return E_NOINTERFACE;
    }
    ULONG STDMETHODCALLTYPE AddRef() override { return refs_.fetch_add(1, std::memory_order_relaxed) + 1U; }
    ULONG STDMETHODCALLTYPE Release() override {
        const ULONG n = refs_.fetch_sub(1, std::memory_order_acq_rel) - 1U;
        if (n == 0) {
            delete this;
        }
        return n;
    }

    HRESULT STDMETHODCALLTYPE OnReadSample(HRESULT hr, DWORD /*streamIndex*/, DWORD flags, LONGLONG timestamp,
                                           IMFSample* sample) override {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (owner_ != nullptr) {
            owner_->onReadSample(hr, flags, timestamp, sample);
        }
        return S_OK;
    }
    HRESULT STDMETHODCALLTYPE OnFlush(DWORD /*streamIndex*/) override {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (owner_ != nullptr) {
            owner_->onFlush();
        }
        return S_OK;
    }
    HRESULT STDMETHODCALLTYPE OnEvent(DWORD /*streamIndex*/, IMFMediaEvent* /*event*/) override { return S_OK; }

private:
    ~ReaderCallback() = default; // Only through Release().

    std::atomic<ULONG> refs_{1};
    std::mutex mutex_;
    MediaFoundationFrameSource::Impl* owner_;
};

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

} // namespace

// ---------------------------------------------------------------------------
// Impl: stream setup.

Status MediaFoundationFrameSource::Impl::configureStream(const CameraConfig& want) {
    NativeType best;
    TypeCost bestCost{};
    bool found = false;
    for (DWORD i = 0;; ++i) {
        ComPtr<IMFMediaType> t;
        const HRESULT hr = reader->GetNativeMediaType(kVideoStream, i, t.put());
        if (hr == MF_E_NO_MORE_TYPES) {
            break;
        }
        if (failed(hr)) {
            return fail(ErrorCode::DeviceError, "IMFSourceReader::GetNativeMediaType failed", hr);
        }
        NativeType nt;
        if (!describe(t.get(), nt)) {
            continue;
        }
        nt.type = t;
        const TypeCost c = costOf(nt, want);
        if (!found || c < bestCost) {
            best = nt;
            bestCost = c;
            found = true;
        }
    }
    if (!found) {
        return fail(ErrorCode::UnsupportedFormat, "the device offers no video media type");
    }
    if (!ok(reader->SetStreamSelection(kAllStreams, FALSE), "SetStreamSelection(all, FALSE) failed") ||
        !ok(reader->SetStreamSelection(kVideoStream, TRUE), "SetStreamSelection(video, TRUE) failed") ||
        !ok(reader->SetCurrentMediaType(kVideoStream, nullptr, best.type.get()),
            "SetCurrentMediaType(native type) failed")) {
        return ErrorCode::DeviceError;
    }
    nativeSubtype = subtypeName(best.subtype);

    const bool direct = best.subtype == MFVideoFormat_L8 || best.subtype == MFVideoFormat_NV12;
    if (!direct) {
        // Ask the reader to decode / convert to NV12 at the native size and rate.
        ComPtr<IMFMediaType> out;
        if (failed(MFCreateMediaType(out.put())) || failed(out->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video)) ||
            failed(out->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_NV12)) ||
            failed(MFSetAttributeSize(out.get(), MF_MT_FRAME_SIZE, best.width, best.height)) ||
            failed(out->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive)) ||
            failed(MFSetAttributeRatio(out.get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1))) {
            return fail(ErrorCode::DeviceError, "creating the NV12 output media type failed");
        }
        if (best.fpsNum != 0 && failed(MFSetAttributeRatio(out.get(), MF_MT_FRAME_RATE, best.fpsNum, best.fpsDen))) {
            return fail(ErrorCode::DeviceError, "creating the NV12 output media type failed");
        }
        if (const HRESULT hr = reader->SetCurrentMediaType(kVideoStream, nullptr, out.get()); failed(hr)) {
            return fail(ErrorCode::UnsupportedFormat,
                        "no decoder/converter from the native format to NV12 (SetCurrentMediaType)", hr);
        }
    }
    if (const Status s = refreshOutputGeometry(); !s) {
        return s;
    }
    config.resolution = {width, height};
    if (best.fpsNum != 0) {
        config.frameRate = {best.fpsNum, best.fpsDen};
    }
    return Status::ok();
}

Status MediaFoundationFrameSource::Impl::refreshOutputGeometry() noexcept {
    ComPtr<IMFMediaType> cur;
    NativeType d;
    if (failed(reader->GetCurrentMediaType(kVideoStream, cur.put())) || !describe(cur.get(), d)) {
        return fail(ErrorCode::DeviceError, "reading the current output media type failed");
    }
    if (d.subtype != MFVideoFormat_NV12 && d.subtype != MFVideoFormat_L8) {
        return fail(ErrorCode::UnsupportedFormat, "the reader did not deliver NV12 or L8");
    }
    if (d.width > static_cast<UINT32>(std::numeric_limits<std::int32_t>::max() / 4) ||
        d.height > static_cast<UINT32>(std::numeric_limits<std::int32_t>::max() / 4)) {
        return ErrorCode::UnsupportedFormat;
    }
    const auto w = static_cast<std::int32_t>(d.width);
    const auto h = static_cast<std::int32_t>(d.height);
    if (open && (w != width || h != height)) {
        // Mid-stream size change: the pipeline's buffers are fixed.
        return fail(ErrorCode::UnsupportedFormat, "the frame size changed while streaming");
    }
    width = w;
    height = h;
    UINT32 stride = 0;
    defaultStride = failed(cur->GetUINT32(MF_MT_DEFAULT_STRIDE, &stride)) ? static_cast<LONG>(w)
                                                                        : static_cast<LONG>(static_cast<INT32>(stride));
    return Status::ok();
}

Status MediaFoundationFrameSource::Impl::applyExposure(DurationNs requested) noexcept {
    exposureNs = 0;
    if (requested <= 0) {
        return Status::ok();
    }
    const ComPtr<IAMCameraControl> control = source.as<IAMCameraControl>();
    if (!control) {
        return fail(ErrorCode::UnsupportedFeature,
                    "manual exposure requested but the device has no IAMCameraControl (omit --exposure-us)");
    }
    long minV = 0;
    long maxV = 0;
    long step = 0;
    long def = 0;
    long caps = 0;
    if (failed(control->GetRange(CameraControl_Exposure, &minV, &maxV, &step, &def, &caps)) ||
        (caps & CameraControl_Flags_Manual) == 0) {
        return fail(ErrorCode::UnsupportedFeature,
                    "manual exposure requested but the device does not support it (omit --exposure-us)");
    }
    // UVC / DirectShow exposure unit: log2(seconds), e.g. -10 = 1/1024 s.
    const double log2s = std::log2(static_cast<double>(requested) * 1.0e-9);
    long value = std::lround(log2s);
    value = std::clamp(value, minV, maxV);
    if (const HRESULT hr = control->Set(CameraControl_Exposure, value, CameraControl_Flags_Manual); failed(hr)) {
        return fail(ErrorCode::DeviceError, "IAMCameraControl::Set(exposure) failed", hr);
    }
    long applied = value;
    long flags = 0;
    if (!failed(control->Get(CameraControl_Exposure, &applied, &flags))) {
        value = applied;
    }
    exposureNs = static_cast<DurationNs>(std::llround(std::exp2(static_cast<double>(value)) * 1.0e9));
    return Status::ok();
}

bool MediaFoundationFrameSource::Impl::copyLuma(IMFSample* sample, std::uint8_t* dst) const noexcept {
    ComPtr<IMFMediaBuffer> buffer;
    if (failed(sample->GetBufferByIndex(0, buffer.put()))) {
        return false;
    }
    const auto rowBytes = static_cast<std::size_t>(width);
    const auto copyRows = [&](const BYTE* scan0, LONG pitch) {
        for (std::int32_t y = 0; y < height; ++y) {
            std::memcpy(dst + static_cast<std::size_t>(y) * rowBytes,
                        scan0 + static_cast<std::ptrdiff_t>(y) * static_cast<std::ptrdiff_t>(pitch), rowBytes);
        }
    };
    if (const ComPtr<IMF2DBuffer> buf2d = buffer.as<IMF2DBuffer>()) {
        BYTE* scan0 = nullptr;
        LONG pitch = 0;
        if (!failed(buf2d->Lock2D(&scan0, &pitch))) {
            const bool ok = scan0 != nullptr && std::abs(pitch) >= static_cast<LONG>(width);
            if (ok) {
                copyRows(scan0, pitch);
            }
            buf2d->Unlock2D();
            return ok;
        }
    }
    BYTE* data = nullptr;
    DWORD maxLen = 0;
    DWORD curLen = 0;
    if (failed(buffer->Lock(&data, &maxLen, &curLen))) {
        return false;
    }
    const LONG absStride = defaultStride < 0 ? -defaultStride : defaultStride;
    const std::size_t needed = static_cast<std::size_t>(absStride) * static_cast<std::size_t>(height);
    const bool ok = data != nullptr && absStride >= static_cast<LONG>(width) && curLen >= needed;
    if (ok) {
        const BYTE* scan0 = defaultStride < 0 ? data + static_cast<std::size_t>(absStride) * static_cast<std::size_t>(height - 1)
                                              : data;
        copyRows(scan0, defaultStride);
    }
    buffer->Unlock();
    return ok;
}

// ---------------------------------------------------------------------------
// Impl: callbacks.

void MediaFoundationFrameSource::Impl::onReadSample(HRESULT hr, DWORD flags, LONGLONG timestamp,
                                                    IMFSample* sample) noexcept {
    std::unique_lock<std::mutex> lock(mutex);
    readPending = false;
    if (!running) {
        lock.unlock();
        idle.notify_all();
        return;
    }
    if (failed(hr) || (flags & MF_SOURCE_READERF_ERROR) != 0) {
        // Unplugged, driver reset, camera taken by another application, ...
        streamError = fail(ErrorCode::DeviceError, "the camera stream failed while running", hr).code();
        lock.unlock();
        frameReady.notify_all();
        idle.notify_all();
        return;
    }
    if ((flags & MF_SOURCE_READERF_ENDOFSTREAM) != 0) {
        endOfStream = true;
        lock.unlock();
        frameReady.notify_all();
        idle.notify_all();
        return;
    }
    if ((flags & MF_SOURCE_READERF_CURRENTMEDIATYPECHANGED) != 0) {
        if (const Status s = refreshOutputGeometry(); !s) {
            streamError = s.code();
            lock.unlock();
            frameReady.notify_all();
            idle.notify_all();
            return;
        }
    }

    if (sample != nullptr) {
        // Pick a slot: free first, else overwrite the oldest queued frame.
        std::uint32_t index = static_cast<std::uint32_t>(slots.size());
        for (std::uint32_t i = 0; i < slots.size(); ++i) {
            if (slots[i].state == SlotState::Free) {
                index = i;
                break;
            }
        }
        if (index == slots.size() && queueSize > 0) {
            index = popQueued();
            dropped.fetch_add(1, std::memory_order_relaxed);
        }
        if (index == slots.size()) {
            dropped.fetch_add(1, std::memory_order_relaxed); // Every slot held by the consumer.
        } else {
            Slot& slot = slots[index];
            slot.state = SlotState::Writing;
            lock.unlock(); // The copy runs without the lock: no other party touches a Writing slot.
            const bool copied = copyLuma(sample, slot.pixels.get());
            lock.lock();
            if (copied && running) {
                ++slot.generation;
                slot.meta = FrameMetadata{};
                slot.meta.timestampNs = static_cast<TimestampNs>(timestamp) * 100;
                slot.meta.exposureNs = exposureNs;
                slot.meta.frameIndex = frameIndex++;
                slot.meta.sourceId = sourceId;
                slot.meta.bufferToken = makeToken(index, slot.generation);
                slot.state = SlotState::Queued;
                pushQueued(index);
                captured.fetch_add(1, std::memory_order_relaxed);
                frameReady.notify_one();
            } else {
                slot.state = SlotState::Free;
                if (!copied) {
                    dropped.fetch_add(1, std::memory_order_relaxed);
                }
            }
        }
    }

    if (running) {
        readPending = !failed(reader->ReadSample(kVideoStream, 0, nullptr, nullptr, nullptr, nullptr));
        if (!readPending) {
            streamError = fail(ErrorCode::DeviceError, "IMFSourceReader::ReadSample failed").code();
            frameReady.notify_all();
        }
    }
    lock.unlock();
    idle.notify_all();
}

void MediaFoundationFrameSource::Impl::onFlush() noexcept {
    {
        const std::lock_guard<std::mutex> lock(mutex);
        flushPending = false;
    }
    idle.notify_all();
}

// ---------------------------------------------------------------------------
// Public interface.

MediaFoundationFrameSource::MediaFoundationFrameSource() : impl_(std::make_unique<Impl>()) {}

MediaFoundationFrameSource::~MediaFoundationFrameSource() { close(); }

Status MediaFoundationFrameSource::open(const CameraConfig& config) {
    Impl& m = *impl_;
    m.lastError[0] = '\0';
    if (m.open) {
        return m.fail(ErrorCode::AlreadyStarted, "open() called twice");
    }
    if (config.bufferCount == 0 || config.exposureNs < 0 || config.frameRate.denominator == 0 ||
        config.resolution.width < 0 || config.resolution.height < 0 ||
        config.bufferCount > (1U << kSlotBits) - 2U) {
        return m.fail(ErrorCode::InvalidArgument, "invalid CameraConfig (bufferCount, exposure, size or frame rate)");
    }
    if (const Status s = ShutterModel::validate(config.shutter); !s) {
        return m.fail(s.code(), "invalid shutter configuration");
    }
    const ComScope com;
    if (!com.ok()) {
        return m.fail(ErrorCode::DeviceError, "CoInitializeEx failed");
    }
    auto mf = std::make_unique<MfScope>();
    if (!mf->ok()) {
        return m.fail(ErrorCode::DeviceError, "MFStartup failed (Media Foundation missing: Windows N edition needs the Media Feature Pack)");
    }

    m.config = config;
    m.config.kind = SourceKind::Usb;
    m.config.format = PixelFormat::Gray8;

    {
        DeviceList devices;
        if (const Status s = devices.enumerate(); !s) {
            return m.fail(s.code(), "MFEnumDeviceSources failed");
        }
        if (devices.size() == 0) {
            return m.fail(ErrorCode::NotFound, "no video capture device found (is the camera connected and enabled in Device Manager?)");
        }
        const Result<UINT32> index = devices.select(config.deviceIdView());
        if (!index) {
            char what[256];
            std::snprintf(what, sizeof(what), "no device matches \"%.*s\" (%u device(s) present; run with --list)",
                          static_cast<int>(std::min<std::size_t>(config.deviceIdView().size(), 120)),
                          config.deviceIdView().data(), static_cast<unsigned>(devices.size()));
            return m.fail(index.status().code(), what);
        }
        IMFActivate* activate = devices[*index];
        if (const HRESULT hr =
                activate->ActivateObject(__uuidof(IMFMediaSource), reinterpret_cast<void**>(m.source.put()));
            failed(hr)) {
            return m.fail(ErrorCode::DeviceError, "IMFActivate::ActivateObject (opening the camera) failed", hr);
        }
        const std::string link = allocatedString(activate, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK);
        m.config.setDeviceId(link.empty() ? allocatedString(activate, MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME) : link);
        m.friendlyName = allocatedString(activate, MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME);
    }

    // Undo everything on failure; the message is already in lastError.
    auto abort = [&](Status s) {
        m.reader.reset();
        if (m.source) {
            m.source->Shutdown();
            m.source.reset();
        }
        if (m.callback != nullptr) {
            m.callback->detach();
            m.callback->Release();
            m.callback = nullptr;
        }
        return s;
    };

    m.callback = new ReaderCallback(&m);
    ComPtr<IMFAttributes> attrs;
    if (failed(MFCreateAttributes(attrs.put(), 4)) ||
        failed(attrs->SetUnknown(MF_SOURCE_READER_ASYNC_CALLBACK, m.callback)) ||
        failed(attrs->SetUINT32(MF_SOURCE_READER_ENABLE_ADVANCED_VIDEO_PROCESSING, TRUE)) ||
        failed(attrs->SetUINT32(MF_READWRITE_DISABLE_CONVERTERS, FALSE)) ||
        failed(attrs->SetUINT32(MF_LOW_LATENCY, TRUE))) {
        return abort(m.fail(ErrorCode::DeviceError, "creating the source reader attributes failed"));
    }
    if (const HRESULT hr = MFCreateSourceReaderFromMediaSource(m.source.get(), attrs.get(), m.reader.put());
        failed(hr)) {
        return abort(m.fail(ErrorCode::DeviceError, "MFCreateSourceReaderFromMediaSource failed", hr));
    }
    if (const Status s = m.configureStream(config); !s) {
        return abort(s);
    }
    if (const Status s = m.applyExposure(config.exposureNs); !s) {
        return abort(s);
    }
    m.config.exposureNs = m.exposureNs;
    // Re-check the rolling-shutter readout against the negotiated size and rate.
    if (const Status s = m.config.validate(); !s) {
        return abort(m.fail(s.code(), "line delay x lines exceeds the frame period of the negotiated format"));
    }

    const std::uint32_t slotCount = std::max<std::uint32_t>(config.bufferCount, 7U);
    const std::size_t frameBytes = static_cast<std::size_t>(m.width) * static_cast<std::size_t>(m.height);
    m.slots.clear();
    m.slots.resize(slotCount);
    for (Impl::Slot& s : m.slots) {
        s.pixels = std::make_unique<std::uint8_t[]>(frameBytes);
    }
    m.queue.assign(slotCount, 0);
    m.queueHead = 0;
    m.queueSize = 0;
    m.frameIndex = 0;
    m.sourceId = gNextSourceId.fetch_add(1, std::memory_order_relaxed);
    m.dropped.store(0, std::memory_order_relaxed);
    m.captured.store(0, std::memory_order_relaxed);
    m.mf = std::move(mf);
    const std::lock_guard<std::mutex> lock(m.mutex);
    m.streamError = ErrorCode::Ok;
    m.endOfStream = false;
    m.open = true;
    return Status::ok();
}

Status MediaFoundationFrameSource::start() {
    Impl& m = *impl_;
    const ComScope com;
    std::unique_lock<std::mutex> lock(m.mutex);
    if (!m.open) {
        return ErrorCode::NotStarted;
    }
    if (m.running) {
        return ErrorCode::AlreadyStarted;
    }
    // A previous stop() may still be draining its flush.
    m.idle.wait_for(lock, std::chrono::seconds(2), [&] { return !m.readPending && !m.flushPending; });
    if (m.readPending || m.flushPending) {
        return m.fail(ErrorCode::DeviceError, "the previous stop() has not finished (driver not responding)");
    }
    m.streamError = ErrorCode::Ok;
    m.endOfStream = false;
    m.running = true;
    const HRESULT hr = m.reader->ReadSample(kVideoStream, 0, nullptr, nullptr, nullptr, nullptr);
    m.readPending = !failed(hr);
    if (!m.readPending) {
        m.running = false;
        return m.fail(ErrorCode::DeviceError, "IMFSourceReader::ReadSample (starting the stream) failed", hr);
    }
    return Status::ok();
}

void MediaFoundationFrameSource::stop() noexcept {
    Impl& m = *impl_;
    const ComScope com;
    {
        std::unique_lock<std::mutex> lock(m.mutex);
        if (!m.running) {
            return;
        }
        m.running = false;
        m.flushPending = true;
    }
    m.frameReady.notify_all();
    if (failed(m.reader->Flush(kAllStreams))) {
        const std::lock_guard<std::mutex> lock(m.mutex);
        m.flushPending = false;
    }
    std::unique_lock<std::mutex> lock(m.mutex);
    // Bounded: a wedged driver must not hang the control thread forever.
    m.idle.wait_for(lock, std::chrono::seconds(2), [&] { return !m.readPending && !m.flushPending; });
    m.requeueFreeAll();
}

void MediaFoundationFrameSource::close() noexcept {
    Impl& m = *impl_;
    if (!m.open) {
        return;
    }
    stop();
    const ComScope com;
    if (m.callback != nullptr) {
        m.callback->detach(); // Waits for a callback still running after a timed-out stop().
    }
    m.reader.reset();
    if (m.source) {
        m.source->Shutdown();
        m.source.reset();
    }
    if (m.callback != nullptr) {
        m.callback->Release();
        m.callback = nullptr;
    }
    {
        const std::lock_guard<std::mutex> lock(m.mutex);
        m.open = false;
        m.readPending = false;
        m.flushPending = false;
        m.requeueFreeAll();
    }
    m.frameReady.notify_all();
    m.mf.reset();
}

Status MediaFoundationFrameSource::acquire(FrameView& out, DurationNs timeoutNs) noexcept {
    Impl& m = *impl_;
    std::unique_lock<std::mutex> lock(m.mutex);
    const auto ready = [&] {
        return m.queueSize > 0 || !m.running || m.endOfStream || m.streamError != ErrorCode::Ok;
    };
    if (timeoutNs < 0) {
        m.frameReady.wait(lock, ready);
    } else if (timeoutNs > 0) {
        m.frameReady.wait_for(lock, std::chrono::nanoseconds(timeoutNs), ready);
    }
    if (m.queueSize == 0) {
        if (m.streamError != ErrorCode::Ok) {
            return m.streamError;
        }
        if (m.endOfStream) {
            return ErrorCode::EndOfStream;
        }
        return m.running ? Status{ErrorCode::Timeout} : Status{ErrorCode::NotStarted};
    }
    const std::uint32_t index = m.popQueued();
    Impl::Slot& slot = m.slots[index];
    const std::size_t bytes = static_cast<std::size_t>(m.width) * static_cast<std::size_t>(m.height);
    Result<FrameView> v = FrameView::fromContiguous({slot.pixels.get(), bytes}, PixelFormat::Gray8, m.width,
                                                    m.height, 0, slot.meta);
    if (!v) {
        slot.state = Impl::SlotState::Free;
        return v.status();
    }
    slot.state = Impl::SlotState::Acquired;
    out = *v;
    return Status::ok();
}

void MediaFoundationFrameSource::release(std::uint64_t bufferToken) noexcept {
    Impl& m = *impl_;
    const std::uint64_t slotField = bufferToken & ((std::uint64_t{1} << kSlotBits) - 1U);
    if (slotField == 0) {
        return;
    }
    const auto index = static_cast<std::size_t>(slotField - 1U);
    const auto generation = static_cast<std::uint32_t>(bufferToken >> kSlotBits);
    const std::lock_guard<std::mutex> lock(m.mutex);
    if (index < m.slots.size() && m.slots[index].state == Impl::SlotState::Acquired &&
        m.slots[index].generation == generation) {
        m.slots[index].state = Impl::SlotState::Free;
    }
}

const CameraConfig& MediaFoundationFrameSource::config() const noexcept { return impl_->config; }

FrameSourceCapabilities MediaFoundationFrameSource::capabilities() const noexcept {
    FrameSourceCapabilities c;
    c.zeroCopy = false;
    c.hardwareTimestamps = false;
    c.reportsExposure = impl_->exposureNs > 0;
    c.reportsLineDelay = false;
    const auto n = static_cast<std::uint32_t>(impl_->slots.size());
    c.maxBuffersInFlight = n > 2U ? n - 2U : 1U;
    return c;
}

std::string_view MediaFoundationFrameSource::name() const noexcept { return "media-foundation"; }

std::uint64_t MediaFoundationFrameSource::framesDropped() const noexcept {
    return impl_->dropped.load(std::memory_order_relaxed);
}

std::uint64_t MediaFoundationFrameSource::framesCaptured() const noexcept {
    return impl_->captured.load(std::memory_order_relaxed);
}

DurationNs MediaFoundationFrameSource::appliedExposureNs() const noexcept { return impl_->exposureNs; }

std::string_view MediaFoundationFrameSource::nativeSubtype() const noexcept { return impl_->nativeSubtype; }

std::string_view MediaFoundationFrameSource::friendlyName() const noexcept { return impl_->friendlyName; }

std::string_view MediaFoundationFrameSource::lastError() const noexcept {
    // Written by open()/start() on the control thread and by the reader
    // callback under the mutex; read it after a failed call or after acquire()
    // reported DeviceError.
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->lastError;
}

Status MediaFoundationFrameSource::enumerateDevices(std::vector<CaptureDeviceInfo>& out) {
    out.clear();
    const ComScope com;
    const MfScope mf;
    if (!com.ok() || !mf.ok()) {
        return ErrorCode::DeviceError;
    }
    DeviceList devices;
    if (const Status s = devices.enumerate(); !s) {
        return s;
    }
    out.reserve(devices.size());
    for (UINT32 i = 0; i < devices.size(); ++i) {
        CaptureDeviceInfo d;
        d.index = i;
        d.friendlyName = allocatedString(devices[i], MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME);
        d.symbolicLink = allocatedString(devices[i], MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK);
        out.push_back(std::move(d));
    }
    return Status::ok();
}

Status MediaFoundationFrameSource::enumerateFormats(std::string_view deviceId, std::vector<CaptureFormatInfo>& out) {
    out.clear();
    const ComScope com;
    const MfScope mf;
    if (!com.ok() || !mf.ok()) {
        return ErrorCode::DeviceError;
    }
    ComPtr<IMFMediaSource> source;
    {
        DeviceList devices;
        if (const Status s = devices.enumerate(); !s) {
            return s;
        }
        const Result<UINT32> index = devices.select(deviceId);
        if (!index) {
            return index.status();
        }
        if (failed(devices[*index]->ActivateObject(__uuidof(IMFMediaSource), reinterpret_cast<void**>(source.put())))) {
            return ErrorCode::DeviceError;
        }
    }
    ComPtr<IMFSourceReader> reader;
    Status result = Status::ok();
    if (failed(MFCreateSourceReaderFromMediaSource(source.get(), nullptr, reader.put()))) {
        result = ErrorCode::DeviceError;
    } else {
        for (DWORD i = 0;; ++i) {
            ComPtr<IMFMediaType> t;
            const HRESULT hr = reader->GetNativeMediaType(kVideoStream, i, t.put());
            if (hr == MF_E_NO_MORE_TYPES) {
                break;
            }
            if (failed(hr)) {
                result = ErrorCode::DeviceError;
                break;
            }
            NativeType nt;
            if (!describe(t.get(), nt)) {
                continue;
            }
            CaptureFormatInfo f;
            f.resolution = {static_cast<std::int32_t>(nt.width), static_cast<std::int32_t>(nt.height)};
            f.frameRate = {nt.fpsNum, nt.fpsDen};
            f.subtype = subtypeName(nt.subtype);
            out.push_back(std::move(f));
        }
    }
    reader.reset();
    source->Shutdown();
    return result;
}

} // namespace pmvision

#endif // _WIN32
