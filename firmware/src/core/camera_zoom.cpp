#include "camera_zoom.h"

namespace tg {

namespace {

// 4:3 row of ratio_table in esp32-camera 2.2.0: max_width, max_height, start_x, start_y, end_x, end_y, offset_x,
// offset_y, total_x, total_y.
struct OvTable { int32_t mw, mh, sx, sy, ex, ey, ox, oy, tx, ty; };
constexpr OvTable kOv3660{2048, 1536, 0, 0, 2079, 1547, 16, 6, 2300, 1564};
constexpr OvTable kOv5640{2560, 1920, 0, 0, 2623, 1951, 32, 16, 2844, 1968};

// OV2640 4:3 row: offset_x, offset_y, max_x, max_y, in full-resolution (UXGA) pixels.
constexpr int32_t kOv2640Mx = 1600, kOv2640My = 1200;

const OvTable* ovTable(uint16_t pid) {
    if (pid == kSensorPidOV3660) return &kOv3660;
    if (pid == kSensorPidOV5640) return &kOv5640;
    return nullptr;
}

SensorWindow none() { return SensorWindow{}; }

// Offsets and totals set_framesize() writes when binning, which differ between the two sensors.
void binnedTiming(uint16_t pid, const OvTable& t, uint16_t w, int32_t& ox, int32_t& oy, int32_t& tx, int32_t& ty) {
    if (pid == kSensorPidOV3660) {
        ox = 8; oy = 2; tx = t.tx; ty = t.ty / 2 + 1;
    } else {
        ox = t.ox / 2; oy = t.oy / 2; tx = w > 920 ? t.tx - 200 : 2060; ty = t.ty / 2;
    }
}

// OV3660 and OV5640: the array window stays the table's. The ISP takes that window, halved when binning, less offset_x
// on each side and offset_y at top and bottom, then scales it to the output size.
SensorWindow ovWindow(const OvTable& t, bool binning, int32_t ox, int32_t oy, int32_t tx, int32_t ty, uint16_t w,
                      uint16_t h) {
    SensorWindow s{};
    const int32_t f = binning ? 2 : 1;
    const int32_t isp_w = (t.ex - t.sx + 1) / f - 2 * ox, isp_h = (t.ey - t.sy + 1) / f - 2 * oy;
    s.ok = isp_w > 0 && isp_h > 0;
    s.start_x = t.sx; s.start_y = t.sy; s.end_x = t.ex; s.end_y = t.ey;
    s.offset_x = ox; s.offset_y = oy; s.total_x = tx; s.total_y = ty;
    s.output_x = w; s.output_y = h;
    s.binning = binning;
    s.scale = !(isp_w == w && isp_h == h);
    s.area_w = isp_w * f; s.area_h = isp_h * f;
    s.centre_x2 = t.sx + t.ex + 1; s.centre_y2 = t.sy + t.ey + 1;
    return s;
}

// OV2640: a window of win_w x win_h mode pixels at (ox, oy) in a mode that reads every f-th pixel.
SensorWindow ov2640Window(Ov2640Mode mode, int32_t f, int32_t ox, int32_t oy, int32_t win_w, int32_t win_h, uint16_t w,
                          uint16_t h) {
    SensorWindow s{};
    s.ok = win_w >= w && win_h >= h && win_w % 4 == 0 && win_h % 4 == 0;   // set_window() writes sizes in 4-pixel units
    s.start_x = static_cast<int32_t>(mode);
    s.offset_x = ox; s.offset_y = oy; s.total_x = win_w; s.total_y = win_h;
    s.output_x = w; s.output_y = h;
    s.area_w = win_w * f; s.area_h = win_h * f;
    s.centre_x2 = (2 * ox + win_w) * f; s.centre_y2 = (2 * oy + win_h) * f;
    return s;
}

}  // namespace

void videoProfileSize(uint8_t profile, uint16_t& w, uint16_t& h) {
    switch (profile) {
        case 0:  w = 320; h = 240; break;
        case 2:  w = 800; h = 600; break;
        default: w = 640; h = 480; break;
    }
}

bool cameraZoomSupported(uint16_t pid) {
    return pid == kSensorPidOV2640 || pid == kSensorPidOV3660 || pid == kSensorPidOV5640;
}

SensorWindow cameraNormalWindow(uint16_t pid, uint8_t profile) {
    uint16_t w = 0, h = 0;
    videoProfileSize(profile, w, h);
    if (pid == kSensorPidOV2640) {
        if (profile == 0) {                       // QVGA is at most CIF: CIF mode, a quarter, height capped at 296
            const int32_t my = kOv2640My / 4 > 296 ? 296 : kOv2640My / 4;
            return ov2640Window(Ov2640Mode::CIF, 4, 0, 0, kOv2640Mx / 4, my, w, h);
        }
        return ov2640Window(Ov2640Mode::SVGA, 2, 0, 0, kOv2640Mx / 2, kOv2640My / 2, w, h);   // VGA and SVGA
    }
    const OvTable* t = ovTable(pid);
    if (t == nullptr) return none();
    const bool binning = w <= t->mw / 2 && h <= t->mh / 2;
    int32_t ox = t->ox, oy = t->oy, tx = t->tx, ty = t->ty;
    if (binning) binnedTiming(pid, *t, w, ox, oy, tx, ty);
    SensorWindow s = ovWindow(*t, binning, ox, oy, tx, ty, w, h);
    s.scale = !((w == t->mw && h == t->mh) || (w == t->mw / 2 && h == t->mh / 2));    // set_framesize()'s own rule
    return s;
}

SensorWindow cameraZoomWindow(uint16_t pid, uint8_t profile) {
    const SensorWindow n = cameraNormalWindow(pid, profile);
    if (!n.ok) return none();
    uint16_t w = 0, h = 0;
    videoProfileSize(profile, w, h);
    if (pid == kSensorPidOV2640) {
        // The next finer mode reads twice the pixels per degree, so the normal window size in that mode's pixels covers
        // half the area. Same centre.
        const bool from_cif = n.start_x == static_cast<int32_t>(Ov2640Mode::CIF);
        const Ov2640Mode mode = from_cif ? Ov2640Mode::SVGA : Ov2640Mode::UXGA;
        const int32_t f = from_cif ? 2 : 1;
        const int32_t ox = (n.centre_x2 / f - n.total_x) / 2, oy = (n.centre_y2 / f - n.total_y) / 2;
        return ov2640Window(mode, f, ox, oy, n.total_x, n.total_y, w, h);
    }
    const OvTable* t = ovTable(pid);
    if (t == nullptr) return none();
    // Bin only while the binned crop still has at least the output's pixels: the ISP scales down, never up.
    const bool binning = w <= t->mw / 4 && h <= t->mh / 4;
    const int32_t f = binning ? 2 : 1;
    const int32_t arr_w = (t->ex - t->sx + 1) / f, arr_h = (t->ey - t->sy + 1) / f;
    const int32_t isp_w = n.area_w / 2 / f, isp_h = n.area_h / 2 / f;
    const int32_t ox = (arr_w - isp_w) / 2, oy = (arr_h - isp_h) / 2;
    int32_t bx = 0, by = 0, tx = t->tx, ty = t->ty;
    if (binning) binnedTiming(pid, *t, w, bx, by, tx, ty);
    SensorWindow s = ovWindow(*t, binning, ox, oy, tx, ty, w, h);
    if (s.area_w / f < w || s.area_h / f < h) return none();
    return s;
}

}  // namespace tg
