// ----------------------------------------------------------------------------------
//  Title      : evdev input: keyboards and game controllers of Linux as PS2 pad 1 (fpga-recomp)
//  File       : evdev_pad.cpp
//  Author     : Konstantin Schmidt (mr_pleasant@gmx.de)
//  Company    : OHRZ
//  Created    : 2026-11-08
//  License    : MIT
// ----------------------------------------------------------------------------------
//  Description: A program without a window (the FPGA GS on the ZCU106 shows the picture
//               through DRM) has no SDL input. This unit reads /dev/input/event* directly.
//               A thread looks for new devices each second, thus a virtual device that
//               appears later (uinput of the capture server) also works.
//
//               Keyboard (the keys of keys.ini, keymap.cpp, where possible):
//                 arrows D-pad, W A S D left stick, I J K L right stick, Space or Enter cross,
//                 E circle, U square, O triangle, Left Shift L1, F R1, Q L2, R R2, X L3, C R3,
//                 Esc start, Tab or Backspace select.
//               Game controller (Linux gamepad codes, hid-playstation and xpad):
//                 BTN_SOUTH cross, BTN_EAST circle, BTN_WEST square, BTN_NORTH triangle,
//                 BTN_TL/TR L1/R1, BTN_TL2/TR2 or ABS_Z/ABS_RZ L2/R2 (with pressure),
//                 BTN_THUMBL/R L3/R3, BTN_SELECT, BTN_START, D-pad buttons or ABS_HAT0X/Y,
//                 ABS_X/Y left stick, ABS_RX/RY right stick.
//
//               PS2_EVDEV=0 switches the unit off. start_evdev_pad() starts it one time.
// ----------------------------------------------------------------------------------
//  Copyright (c) 2026 by OHRZ
// ----------------------------------------------------------------------------------

#include "evdev_pad.hpp"

#include "ps2/system.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#if defined(__linux__)
#include <atomic>
#include <chrono>
#include <cerrno>
#include <dirent.h>
#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <vector>
#endif

namespace ps2::evdev {

#if defined(__linux__)
namespace {

enum : std::uint16_t {  // the pad bits of sio2 (window.cpp)
    kSelect = 1u << 0, kL3 = 1u << 1, kR3 = 1u << 2, kStart = 1u << 3,
    kUp = 1u << 4, kRight = 1u << 5, kDown = 1u << 6, kLeft = 1u << 7,
    kL2 = 1u << 8, kR2 = 1u << 9, kL1 = 1u << 10, kR1 = 1u << 11,
    kTriangle = 1u << 12, kCircle = 1u << 13, kCross = 1u << 14, kSquare = 1u << 15,
};

struct KeyBit {
    unsigned code;
    std::uint16_t mask;
};

constexpr KeyBit kKeyboard[] = {
    {KEY_UP, kUp}, {KEY_DOWN, kDown}, {KEY_LEFT, kLeft}, {KEY_RIGHT, kRight},
    {KEY_SPACE, kCross}, {KEY_ENTER, kCross}, {KEY_KPENTER, kCross}, {KEY_E, kCircle}, {KEY_U, kSquare}, {KEY_O, kTriangle},
    {KEY_LEFTSHIFT, kL1}, {KEY_F, kR1}, {KEY_Q, kL2}, {KEY_R, kR2}, {KEY_X, kL3}, {KEY_C, kR3},
    {KEY_ESC, kStart}, {KEY_TAB, kSelect}, {KEY_BACKSPACE, kSelect},
};

constexpr KeyBit kGamepad[] = {
    {BTN_SOUTH, kCross}, {BTN_EAST, kCircle}, {BTN_WEST, kSquare}, {BTN_NORTH, kTriangle},
    {BTN_TL, kL1}, {BTN_TR, kR1}, {BTN_TL2, kL2}, {BTN_TR2, kR2}, {BTN_THUMBL, kL3}, {BTN_THUMBR, kR3},
    {BTN_SELECT, kSelect}, {BTN_START, kStart},
    {BTN_DPAD_UP, kUp}, {BTN_DPAD_DOWN, kDown}, {BTN_DPAD_LEFT, kLeft}, {BTN_DPAD_RIGHT, kRight},
};

// keyboard stick keys: axis (set_pad_axis numbers: 0 right x, 1 right y, 2 left x, 3 left y) and direction
struct StickKey {
    unsigned code;
    int axis;
    int dir;
};
constexpr StickKey kStickKeys[] = {
    {KEY_W, 3, -1}, {KEY_S, 3, 1}, {KEY_A, 2, -1}, {KEY_D, 2, 1},
    {KEY_I, 1, -1}, {KEY_K, 1, 1}, {KEY_J, 0, -1}, {KEY_L, 0, 1},
};

bool test_bit(const std::vector<unsigned long> &bits, unsigned n) {
    const unsigned w = sizeof(unsigned long) * 8;
    return n / w < bits.size() && (bits[n / w] >> (n % w)) & 1ul;
}

std::vector<unsigned long> get_bits(int fd, unsigned type, unsigned max) {
    std::vector<unsigned long> bits(max / (sizeof(unsigned long) * 8) + 1, 0);
    if (ioctl(fd, EVIOCGBIT(type, static_cast<int>(bits.size() * sizeof(unsigned long))), bits.data()) < 0) bits.assign(bits.size(), 0);
    return bits;
}

struct Device {
    int fd = -1;
    std::string path;
    bool keyboard = false, gamepad = false;
    input_absinfo abs[ABS_CNT] = {};
    bool has_abs[ABS_CNT] = {};
    bool keys[KEY_CNT] = {};
    bool pressed[KEY_CNT] = {};  // a press since the last publish(), also when the release came in the same read
    int abs_value[ABS_CNT] = {};
};

class Reader {
  public:
    void run() {
        for (;;) {
            scan();
            std::vector<pollfd> fds;
            for (const Device &d : devices_) fds.push_back({d.fd, POLLIN, 0});
            const int wait = held_ ? 10 : 1000;  // a held button must be released on time
            const int r = fds.empty() ? (sleep_ms(wait), 0) : poll(fds.data(), fds.size(), wait);
            if (r < 0 && errno != EINTR) sleep_ms(1000);
            for (std::size_t i = 0; i < fds.size() && r > 0; ++i)
                if (fds[i].revents) read_device(i);
            drop_closed();
            publish();
        }
    }

  private:
    std::vector<Device> devices_;
    static constexpr int kHoldMs = 150;
    std::uint16_t last_buttons_ = 0xFFFF;
    std::uint16_t raw_buttons_ = 0, held_ = 0;
    std::chrono::steady_clock::time_point held_until_[16] = {};
    std::uint8_t last_axes_[4] = {0, 0, 0, 0}, last_l2_ = 0, last_r2_ = 0;

    static void sleep_ms(int ms) { usleep(static_cast<useconds_t>(ms) * 1000u); }

    void scan() {
        DIR *dir = opendir("/dev/input");
        if (!dir) return;
        while (dirent *e = readdir(dir)) {
            if (std::strncmp(e->d_name, "event", 5) != 0) continue;
            const std::string path = std::string("/dev/input/") + e->d_name;
            bool known = false;
            for (const Device &d : devices_) known = known || d.path == path;
            if (!known) open_device(path);
        }
        closedir(dir);
    }

    void open_device(const std::string &path) {
        const int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) return;
        const auto key = get_bits(fd, EV_KEY, KEY_MAX);
        const auto abs = get_bits(fd, EV_ABS, ABS_MAX);
        Device d;
        d.fd = fd;
        d.path = path;
        d.keyboard = test_bit(key, KEY_A) && test_bit(key, KEY_SPACE);
        d.gamepad = test_bit(key, BTN_SOUTH) || test_bit(key, BTN_GAMEPAD);
        if (!d.keyboard && !d.gamepad) {
            close(fd);
            devices_.push_back(Device{-1, path});  // remember it, do not open it again each second
            return;
        }
        for (unsigned a = 0; a < ABS_CNT; ++a)
            if (test_bit(abs, a) && ioctl(fd, EVIOCGABS(a), &d.abs[a]) == 0) {
                d.has_abs[a] = true;
                d.abs_value[a] = d.abs[a].value;
            }
        char name[128] = "?";
        ioctl(fd, EVIOCGNAME(sizeof name), name);
        std::fprintf(stderr, "[evdev] %s: %s (%s)\n", path.c_str(), name, d.gamepad ? "game controller" : "keyboard");
        devices_.push_back(d);
    }

    void read_device(std::size_t i) {
        Device &d = devices_[i];
        if (d.fd < 0) return;
        input_event ev[64];
        for (;;) {
            const ssize_t n = read(d.fd, ev, sizeof ev);
            if (n <= 0) {
                if (n == 0 || (errno != EAGAIN && errno != EINTR)) {  // the device is gone (uinput closed)
                    close(d.fd);
                    d.fd = -2;
                }
                return;
            }
            for (std::size_t k = 0; k < static_cast<std::size_t>(n) / sizeof ev[0]; ++k) {
                if (ev[k].type == EV_KEY && ev[k].code < KEY_CNT) {
                    d.keys[ev[k].code] = ev[k].value != 0;
                    if (ev[k].value == 1) d.pressed[ev[k].code] = true;
                }
                if (ev[k].type == EV_ABS && ev[k].code < ABS_CNT) d.abs_value[ev[k].code] = ev[k].value;
            }
        }
    }

    void drop_closed() {
        for (std::size_t i = 0; i < devices_.size();) {
            if (devices_[i].fd == -2) {
                std::fprintf(stderr, "[evdev] %s: removed\n", devices_[i].path.c_str());
                devices_.erase(devices_.begin() + static_cast<std::ptrdiff_t>(i));
            } else {
                ++i;
            }
        }
    }

    // 0..255, 128 in the middle
    static std::uint8_t scale(const Device &d, unsigned a) {
        if (!d.has_abs[a]) return 0x80;
        const input_absinfo &i = d.abs[a];
        if (i.maximum <= i.minimum) return 0x80;
        const long v = (static_cast<long>(d.abs_value[a]) - i.minimum) * 255 / (i.maximum - i.minimum);
        const long c = v < 0 ? 0 : v > 255 ? 255 : v;
        return (c > 0x70 && c < 0x90) ? 0x80 : static_cast<std::uint8_t>(c);  // a small dead zone
    }

    void publish() {
        std::uint16_t buttons = 0;
        std::uint8_t axes[4] = {0x80, 0x80, 0x80, 0x80};
        int kstick[4] = {0, 0, 0, 0};
        std::uint8_t l2 = 0xFF, r2 = 0xFF;  // as window.cpp: full pressure, an analog trigger gives less
        for (const Device &d : devices_) {
            if (d.fd < 0) continue;
            if (d.keyboard) {
                for (const KeyBit &k : kKeyboard)
                    if (d.keys[k.code] || d.pressed[k.code]) buttons |= k.mask;
                for (const StickKey &s : kStickKeys)
                    if (d.keys[s.code]) kstick[s.axis] += s.dir;
            }
            if (d.gamepad) {
                for (const KeyBit &k : kGamepad)
                    if (d.keys[k.code] || d.pressed[k.code]) buttons |= k.mask;
                const unsigned map[4] = {ABS_RX, ABS_RY, ABS_X, ABS_Y};
                for (int a = 0; a < 4; ++a)
                    if (d.has_abs[map[a]] && scale(d, map[a]) != 0x80) axes[a] = scale(d, map[a]);
                if (d.has_abs[ABS_HAT0X]) buttons |= d.abs_value[ABS_HAT0X] < 0 ? kLeft : d.abs_value[ABS_HAT0X] > 0 ? kRight : 0;
                if (d.has_abs[ABS_HAT0Y]) buttons |= d.abs_value[ABS_HAT0Y] < 0 ? kUp : d.abs_value[ABS_HAT0Y] > 0 ? kDown : 0;
                auto trigger = [&](unsigned a, std::uint16_t bit, std::uint8_t &p) {
                    if (!d.has_abs[a] || (buttons & bit)) return;
                    const input_absinfo &i = d.abs[a];
                    const long range = i.maximum - i.minimum;
                    const long v = range > 0 ? (static_cast<long>(d.abs_value[a]) - i.minimum) * 255 / range : 0;
                    if (v <= 15) return;
                    buttons |= bit;
                    p = static_cast<std::uint8_t>(v > 255 ? 255 : v);
                };
                trigger(ABS_Z, kL2, l2);
                trigger(ABS_RZ, kR2, r2);
            }
        }
        for (int a = 0; a < 4; ++a)
            if (kstick[a]) axes[a] = kstick[a] < 0 ? 0x00 : 0xFF;
        for (Device &d : devices_) std::memset(d.pressed, 0, sizeof d.pressed);
        // A game that skips frames (PS2_EE_SCALE) reads the pad seldom: a new press stays on for at least kHoldMs.
        const auto now = std::chrono::steady_clock::now();
        held_ = 0;
        for (int b = 0; b < 16; ++b) {
            const std::uint16_t bit = static_cast<std::uint16_t>(1u << b);
            if ((buttons & bit) && !(raw_buttons_ & bit)) held_until_[b] = now + std::chrono::milliseconds(kHoldMs);
            if (!(buttons & bit) && now < held_until_[b]) buttons |= bit, held_ |= bit;
        }
        raw_buttons_ = static_cast<std::uint16_t>(buttons & ~held_);
        if (buttons != last_buttons_) set_pad_buttons(buttons, 0);
        for (int a = 0; a < 4; ++a)
            if (axes[a] != last_axes_[a]) set_pad_axis(a, axes[a], 0);
        if (l2 != last_l2_) set_pad_pressure(8, l2, 0);
        if (r2 != last_r2_) set_pad_pressure(9, r2, 0);
        last_buttons_ = buttons;
        std::memcpy(last_axes_, axes, 4);
        last_l2_ = l2;
        last_r2_ = r2;
    }
};

std::atomic<bool> g_started{false};

}  // namespace

void start_evdev_pad() {
    if (const char *e = std::getenv("PS2_EVDEV"); e && std::strcmp(e, "0") == 0) return;
    if (g_started.exchange(true)) return;
    std::thread([] {
        Reader r;
        r.run();
    }).detach();
    std::fprintf(stderr, "[evdev] input from /dev/input/event* (keyboard and game controller as pad 1, PS2_EVDEV=0 switches it off)\n");
}

#else

void start_evdev_pad() {}

#endif

}  // namespace ps2::evdev
