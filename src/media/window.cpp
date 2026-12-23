#include "media/window.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#include <mmsystem.h>
#include <windowsx.h>

namespace vy {

struct Screen::Impl {
    HWND wnd = nullptr;
    bool open = true, full = false, paused = false;
    WINDOWPLACEMENT place{sizeof(WINDOWPLACEMENT)};
    std::vector<std::uint8_t> bgr;
    int iw = 0, ih = 0;

    Track sound;
    HWAVEOUT out = nullptr;
    WAVEHDR hdr{};
    double base = 0;                     // film time at which the current playback began
    LARGE_INTEGER freq{}, t0{};
    double held = 0;

    double length() const { return sound.pcm.size() / 2 / (double)sound.rate; }

    double now() {
        if (paused) return held;
        double t;
        MMTIME mt{};
        mt.wType = TIME_SAMPLES;
        if (out && waveOutGetPosition(out, &mt, sizeof mt) == MMSYSERR_NOERROR && mt.wType == TIME_SAMPLES) {
            t = mt.u.sample / (double)sound.rate;
        } else {
            LARGE_INTEGER c;
            QueryPerformanceCounter(&c);
            t = (c.QuadPart - t0.QuadPart) / (double)freq.QuadPart;
        }
        return base + t;
    }
    void stop() {
        if (!out) return;
        waveOutReset(out);
        if (hdr.dwFlags & WHDR_PREPARED) waveOutUnprepareHeader(out, &hdr, sizeof hdr);
        hdr = {};
    }
    void playFrom(double t) {
        t = std::fmod(t, length());
        if (t < 0) t += length();
        stop();
        base = t;
        QueryPerformanceCounter(&t0);
        if (!out) return;
        size_t at = (size_t)(t * sound.rate) * 2;
        hdr.lpData = (LPSTR)(sound.pcm.data() + at);
        hdr.dwBufferLength = (DWORD)((sound.pcm.size() - at) * 2);
        waveOutPrepareHeader(out, &hdr, sizeof hdr);
        waveOutWrite(out, &hdr, sizeof hdr);
    }
    void toggleFull() {
        LONG_PTR style = GetWindowLongPtrW(wnd, GWL_STYLE);
        full = !full;
        if (full) {
            MONITORINFO mi{sizeof(MONITORINFO)};
            GetWindowPlacement(wnd, &place);
            GetMonitorInfoW(MonitorFromWindow(wnd, MONITOR_DEFAULTTONEAREST), &mi);
            SetWindowLongPtrW(wnd, GWL_STYLE, style & ~WS_OVERLAPPEDWINDOW);
            SetWindowPos(wnd, HWND_TOP, mi.rcMonitor.left, mi.rcMonitor.top, mi.rcMonitor.right - mi.rcMonitor.left,
                         mi.rcMonitor.bottom - mi.rcMonitor.top, SWP_NOOWNERZORDER | SWP_FRAMECHANGED);
        } else {
            SetWindowLongPtrW(wnd, GWL_STYLE, style | WS_OVERLAPPEDWINDOW);
            SetWindowPlacement(wnd, &place);
            SetWindowPos(wnd, nullptr, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_FRAMECHANGED);
        }
    }
    void paint(HDC dc) {
        RECT r;
        GetClientRect(wnd, &r);
        int W = r.right, H = r.bottom;
        if (!iw || !W || !H) { FillRect(dc, &r, (HBRUSH)GetStockObject(BLACK_BRUSH)); return; }
        double s = (std::min)(W / (double)iw, H / (double)ih);
        int w = (int)(iw * s + 0.5), h = (int)(ih * s + 0.5), x = (W - w) / 2, y = (H - h) / 2;
        BITMAPINFO bi{};
        bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bi.bmiHeader.biWidth = iw;
        bi.bmiHeader.biHeight = -ih;
        bi.bmiHeader.biPlanes = 1;
        bi.bmiHeader.biBitCount = 32;
        SetStretchBltMode(dc, HALFTONE);
        SetBrushOrgEx(dc, 0, 0, nullptr);
        StretchDIBits(dc, x, y, w, h, 0, 0, iw, ih, bgr.data(), &bi, DIB_RGB_COLORS, SRCCOPY);
        if (x > 0) { PatBlt(dc, 0, 0, x, H, BLACKNESS); PatBlt(dc, x + w, 0, W - x - w, H, BLACKNESS); }
        if (y > 0) { PatBlt(dc, 0, 0, W, y, BLACKNESS); PatBlt(dc, 0, y + h, W, H - y - h, BLACKNESS); }
    }

    static LRESULT CALLBACK proc(HWND h, UINT m, WPARAM wp, LPARAM lp) {
        Impl* p = (Impl*)GetWindowLongPtrW(h, GWLP_USERDATA);
        if (!p) return DefWindowProcW(h, m, wp, lp);
        switch (m) {
            case WM_CLOSE: case WM_DESTROY: p->open = false; return 0;
            case WM_ERASEBKGND: return 1;
            case WM_PAINT: {
                PAINTSTRUCT ps;
                HDC dc = BeginPaint(h, &ps);
                p->paint(dc);
                EndPaint(h, &ps);
                return 0;
            }
            case WM_SETCURSOR:
                if (p->full && LOWORD(lp) == HTCLIENT) { SetCursor(nullptr); return TRUE; }
                break;
            case WM_LBUTTONDBLCLK: p->toggleFull(); return 0;
            case WM_KEYDOWN:
                if (wp == VK_ESCAPE) p->open = false;
                else if (wp == VK_F11) p->toggleFull();
                else if (wp == VK_SPACE) {
                    if (p->paused) { p->paused = false; p->playFrom(p->held); }
                    else { p->held = p->now(); p->paused = true; p->stop(); }
                } else if (wp == VK_LEFT || wp == VK_RIGHT) {
                    double t = p->now() + (wp == VK_LEFT ? -5.0 : 5.0);
                    if (p->paused) p->held = (std::max)(0.0, t); else p->playFrom((std::max)(0.0, t));
                }
                return 0;
        }
        return DefWindowProcW(h, m, wp, lp);
    }
};

Screen::Screen(int w, int h, bool fullscreen, const Track& sound) : p_(new Impl) {
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
    p_->sound = sound;
    WNDCLASSEXW wc{sizeof(WNDCLASSEXW)};
    wc.style = CS_DBLCLKS;
    wc.lpfnWndProc = Impl::proc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.hCursor = LoadCursorW(nullptr, MAKEINTRESOURCEW(32512));
    wc.lpszClassName = L"voyage";
    RegisterClassExW(&wc);
    RECT r{0, 0, w, h};
    AdjustWindowRect(&r, WS_OVERLAPPEDWINDOW, FALSE);
    p_->wnd = CreateWindowExW(0, L"voyage", L"Voyage", WS_OVERLAPPEDWINDOW | WS_VISIBLE, CW_USEDEFAULT, CW_USEDEFAULT,
                              r.right - r.left, r.bottom - r.top, nullptr, nullptr, wc.hInstance, nullptr);
    SetWindowLongPtrW(p_->wnd, GWLP_USERDATA, (LONG_PTR)p_.get());
    if (fullscreen) p_->toggleFull();
    QueryPerformanceFrequency(&p_->freq);
    WAVEFORMATEX f{};
    f.wFormatTag = WAVE_FORMAT_PCM;
    f.nChannels = 2;
    f.nSamplesPerSec = sound.rate;
    f.wBitsPerSample = 16;
    f.nBlockAlign = 4;
    f.nAvgBytesPerSec = sound.rate * 4;
    if (waveOutOpen(&p_->out, WAVE_MAPPER, &f, 0, 0, CALLBACK_NULL) != MMSYSERR_NOERROR) p_->out = nullptr;
    p_->playFrom(0);
}
Screen::~Screen() {
    p_->stop();
    if (p_->out) waveOutClose(p_->out);
    SetWindowLongPtrW(p_->wnd, GWLP_USERDATA, 0);
    DestroyWindow(p_->wnd);
}
bool Screen::pump() {
    MSG m;
    while (PeekMessageW(&m, nullptr, 0, 0, PM_REMOVE)) { TranslateMessage(&m); DispatchMessageW(&m); }
    return p_->open;
}
double Screen::clock() {
    double t = p_->now();
    if (t >= p_->length() && !p_->paused) { p_->playFrom(0); t = 0; }     // the film is a loop
    return (std::min)(t, p_->length() - 1e-3);
}
void Screen::show(const std::uint8_t* rgb, int w, int h) {
    p_->iw = w; p_->ih = h;
    p_->bgr.resize((size_t)w * h * 4);
    for (size_t i = 0, n = (size_t)w * h; i < n; i++) {
        p_->bgr[i * 4] = rgb[i * 3 + 2]; p_->bgr[i * 4 + 1] = rgb[i * 3 + 1]; p_->bgr[i * 4 + 2] = rgb[i * 3];
    }
    HDC dc = GetDC(p_->wnd);
    p_->paint(dc);
    ReleaseDC(p_->wnd, dc);
}

}  // namespace vy

#else
namespace vy {
struct Screen::Impl {};
Screen::Screen(int, int, bool, const Track&) {}
Screen::~Screen() = default;
bool Screen::pump() { return false; }
double Screen::clock() { return 0; }
void Screen::show(const std::uint8_t*, int, int) {}
}  // namespace vy
#endif
