// SPDX-FileCopyrightText: Copyright 2026 shadPS4 Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include <algorithm>
#include <array>
#include <atomic>
#include <mutex>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

#include <SDL3/SDL_gamepad.h>

#include "common/logging/log.h"
#include "common/singleton.h"
#include "core/emulator_settings.h"
#include "core/libraries/pad/pad.h"
#include "core/user_settings.h"
#include "input/controller.h"
#include "input/hid_instrument.h"
#include "input/instrument_report.h"
#include "input/instruments.h"
#include "input/midi_drums.h"

namespace Input::Instruments {

using namespace InstrumentReport;
using Libraries::Pad::OrbisPadButtonDataOffset;
using Libraries::Pad::OrbisPadData;
using Libraries::Pad::OrbisPadDeviceClass;

constexpr std::string_view MidiPrefix = "midi:";
constexpr std::string_view HidPrefix = "hid:";
// Reads a drum kit controller with the Guitar Hero layout instead of the Rock Band one.
constexpr std::string_view GuitarHeroDrums = "gh";

// The device of a player that joined by pressing a button, with the players entry it uses.
struct Seat {
    std::string key;
    std::optional<size_t> entry;
    bool present = false;
    // Until the device releases the buttons it joined with, which the game should not see.
    bool joining = false;
};

static std::mutex seats_mutex;
static std::array<Seat, 4> seats;
static std::atomic<u32> seats_generation{0};

static std::optional<PlayerInput> GetPlayer(s32 player) {
    const auto players = EmulatorSettings.GetPlayers();
    if (EmulatorSettings.IsJoinByButton()) {
        if (player < 1 || player > static_cast<s32>(seats.size())) {
            return std::nullopt;
        }
        std::scoped_lock lock{seats_mutex};
        const auto entry = seats[player - 1].entry;
        return entry && *entry < players.size() ? players[*entry] : PlayerInput{};
    }
    if (player < 1 || player > static_cast<s32>(players.size())) {
        return std::nullopt;
    }
    return players[player - 1];
}

static bool IsSeparateDevice(std::string_view device) {
    return device.starts_with(MidiPrefix) || device.starts_with(HidPrefix);
}

static bool IsSeated(size_t entry) {
    return std::ranges::any_of(seats, [entry](const Seat& seat) { return seat.entry == entry; });
}

std::optional<size_t> FindEntry(const char* path, const std::string& usb_id) {
    const auto players = EmulatorSettings.GetPlayers();
    std::scoped_lock lock{seats_mutex};
    const auto find = [&](std::string_view id) -> std::optional<size_t> {
        for (size_t entry = 0; entry < players.size(); entry++) {
            if (!IsSeated(entry) && !IsSeparateDevice(players[entry].instrument_device) &&
                players[entry].controller == id) {
                return entry;
            }
        }
        return std::nullopt;
    };
    if (path) {
        if (const auto entry = find(path)) {
            return entry;
        }
    }
    return find(usb_id);
}

std::optional<s32> Rejoin(const std::string& key) {
    std::scoped_lock lock{seats_mutex};
    for (size_t i = 0; i < seats.size(); i++) {
        if (seats[i].key == key && !seats[i].present) {
            seats[i].present = true;
            return static_cast<s32>(i + 1);
        }
    }
    return std::nullopt;
}

std::optional<s32> Join(const std::string& key, std::optional<size_t> entry) {
    if (const auto player = Rejoin(key)) {
        return player;
    }
    std::scoped_lock lock{seats_mutex};
    if (entry && IsSeated(*entry)) {
        return std::nullopt;
    }
    for (size_t i = 0; i < seats.size(); i++) {
        if (seats[i].key.empty() && UserManagement.GetUserByPlayerIndex(static_cast<s32>(i + 1))) {
            seats[i] = {.key = key, .entry = entry, .present = true, .joining = true};
            seats_generation++;
            LOG_INFO(Input, "{} joined as player {}", key, i + 1);
            return static_cast<s32>(i + 1);
        }
    }
    return std::nullopt;
}

u32 GetSeatsGeneration() {
    return seats_generation;
}

void Leave(s32 player) {
    std::scoped_lock lock{seats_mutex};
    if (player >= 1 && player <= static_cast<s32>(seats.size())) {
        seats[player - 1].present = false;
    }
}

std::vector<s32> JoinInstrumentDevices() {
    const auto players = EmulatorSettings.GetPlayers();
    std::vector<s32> joined;
    for (size_t entry = 0; entry < players.size(); entry++) {
        const std::string_view device = players[entry].instrument_device;
        if (!IsSeparateDevice(device)) {
            continue;
        }
        {
            std::scoped_lock lock{seats_mutex};
            if (IsSeated(entry)) {
                continue;
            }
        }
        OrbisPadData data{};
        if (device.starts_with(MidiPrefix)) {
            MidiDrums::Apply(std::string{device.substr(MidiPrefix.size())}, data);
        } else {
            HidInstrument::Apply(std::string{device.substr(HidPrefix.size())}, data);
        }
        if (data.buttons == OrbisPadButtonDataOffset::None) {
            continue;
        }
        if (const auto player = Join(std::string{device}, entry)) {
            joined.push_back(*player);
        }
    }
    return joined;
}

static SDL_Gamepad* GetGamepad(s32 player) {
    return (*Common::Singleton<GameControllers>::Instance())[player - 1]->m_sdl_gamepad;
}

// Instruments read from a controller, such as the Xbox 360 instruments, use the raw controller
// state rather than the mapped one, as their axes carry instrument data.
class ControllerState {
public:
    explicit ControllerState(SDL_Gamepad* gamepad) : gamepad{gamepad} {}

    bool Button(SDL_GamepadButton button) const {
        return SDL_GetGamepadButton(gamepad, button);
    }

    int Axis(SDL_GamepadAxis axis) const {
        return SDL_GetGamepadAxis(gamepad, axis);
    }

    Navigation GetNavigation() const {
        // Hat directions indexed by the up, right, down and left bits.
        static constexpr std::array<u8, 16> hats = {8, 0, 2, 1, 4, 8, 3, 8, 6, 7, 8, 8, 5, 8, 8, 8};
        const int index =
            Button(SDL_GAMEPAD_BUTTON_DPAD_UP) | Button(SDL_GAMEPAD_BUTTON_DPAD_RIGHT) << 1 |
            Button(SDL_GAMEPAD_BUTTON_DPAD_DOWN) << 2 | Button(SDL_GAMEPAD_BUTTON_DPAD_LEFT) << 3;
        return {.hat = hats[index],
                .start = Button(SDL_GAMEPAD_BUTTON_START),
                .select = Button(SDL_GAMEPAD_BUTTON_BACK)};
    }

private:
    SDL_Gamepad* gamepad;
};

static u8 Scale(int value) {
    return static_cast<u8>(std::clamp(value, 0, 255));
}

// Xbox 360 guitars: frets on the face buttons and left bumper, solo flag on the left stick click,
// whammy on the right stick X axis, tilt on the right stick Y axis and pickup switch on the left
// trigger.
static void ApplyControllerGuitar(const ControllerState& controller, OrbisPadData& data) {
    const u8 frets = static_cast<u8>(controller.Button(SDL_GAMEPAD_BUTTON_SOUTH) |
                                     controller.Button(SDL_GAMEPAD_BUTTON_EAST) << 1 |
                                     controller.Button(SDL_GAMEPAD_BUTTON_NORTH) << 2 |
                                     controller.Button(SDL_GAMEPAD_BUTTON_WEST) << 3 |
                                     controller.Button(SDL_GAMEPAD_BUTTON_LEFT_SHOULDER) << 4);
    const bool solo = controller.Button(SDL_GAMEPAD_BUTTON_LEFT_STICK);
    const int pickup = controller.Axis(SDL_GAMEPAD_AXIS_LEFT_TRIGGER) >> 7;
    ClearInstrumentButtons(data);
    EncodeGuitar({.frets = solo ? u8{0} : frets,
                  .solo_frets = solo ? frets : u8{0},
                  .pickup = static_cast<u8>(std::min(pickup / (255 / 5), 4)),
                  .whammy = Scale((controller.Axis(SDL_GAMEPAD_AXIS_RIGHTX) + 32768) >> 8),
                  // SDL points the Y axes down, while the guitars report tilting up as positive.
                  .tilt = Scale(-controller.Axis(SDL_GAMEPAD_AXIS_RIGHTY) >> 7)},
                 data);
    EncodeNavigation(controller.GetNavigation(), data);
}

// Xbox 360 Rock Band drums: pads on the face buttons with pad (right stick click) and cymbal
// (right bumper) flags, kicks on the left bumper and left stick click, and velocities on the
// sticks.
static void ApplyControllerRockBandDrums(s32 player, const ControllerState& controller,
                                         OrbisPadData& data) {
    static std::array<bool, 4> has_flags{};
    const u8 hits =
        DecodeFourLaneHits({.red = controller.Button(SDL_GAMEPAD_BUTTON_EAST),
                            .yellow = controller.Button(SDL_GAMEPAD_BUTTON_NORTH),
                            .blue = controller.Button(SDL_GAMEPAD_BUTTON_WEST),
                            .green = controller.Button(SDL_GAMEPAD_BUTTON_SOUTH),
                            .pad = controller.Button(SDL_GAMEPAD_BUTTON_RIGHT_STICK),
                            .cymbal = controller.Button(SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER),
                            .dpad_up = controller.Button(SDL_GAMEPAD_BUTTON_DPAD_UP),
                            .dpad_down = controller.Button(SDL_GAMEPAD_BUTTON_DPAD_DOWN)},
                           has_flags[player - 1]);
    // The 15 bit velocities are inverted, the hardest hit is zero. The Y axes are inverted as
    // well, which SDL undoes.
    const auto velocity = [&controller](SDL_GamepadAxis axis) {
        return static_cast<u8>(std::max((0x7FFF - (controller.Axis(axis) & 0x7FFF)) >> 7, 1));
    };
    DrumState state =
        FourLaneDrums(hits, velocity(SDL_GAMEPAD_AXIS_LEFTX), velocity(SDL_GAMEPAD_AXIS_LEFTY),
                      velocity(SDL_GAMEPAD_AXIS_RIGHTX), velocity(SDL_GAMEPAD_AXIS_RIGHTY));
    state.kick1 = controller.Button(SDL_GAMEPAD_BUTTON_LEFT_SHOULDER);
    state.kick2 = controller.Button(SDL_GAMEPAD_BUTTON_LEFT_STICK);
    ClearInstrumentButtons(data);
    EncodeDrums(state, data);
    // Kits with separate face buttons press them without the pad or cymbal flags.
    const bool flagged = controller.Button(SDL_GAMEPAD_BUTTON_RIGHT_STICK) ||
                         controller.Button(SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER);
    if (has_flags[player - 1] && !flagged) {
        static constexpr std::array<std::pair<SDL_GamepadButton, OrbisPadButtonDataOffset>, 4>
            face_buttons = {{{SDL_GAMEPAD_BUTTON_SOUTH, OrbisPadButtonDataOffset::Cross},
                             {SDL_GAMEPAD_BUTTON_EAST, OrbisPadButtonDataOffset::Circle},
                             {SDL_GAMEPAD_BUTTON_WEST, OrbisPadButtonDataOffset::Square},
                             {SDL_GAMEPAD_BUTTON_NORTH, OrbisPadButtonDataOffset::Triangle}}};
        for (const auto& [button, orbis_button] : face_buttons) {
            if (controller.Button(button)) {
                data.buttons |= orbis_button;
            }
        }
    }
    // Cymbal hits also press the d-pad, which only navigates when nothing is hit.
    if (hits == 0) {
        EncodeNavigation(controller.GetNavigation(), data);
    }
}

// Xbox 360 Guitar Hero drums: five lanes on the face buttons and right bumper, and the kick on the
// left bumper. Hits use the full velocity.
static void ApplyControllerGuitarHeroDrums(const ControllerState& controller, OrbisPadData& data) {
    const auto hit = [&controller](SDL_GamepadButton button) {
        return controller.Button(button) ? u8{255} : u8{0};
    };
    DrumState state{.kick1 = controller.Button(SDL_GAMEPAD_BUTTON_LEFT_SHOULDER)};
    state.velocities[Red] = hit(SDL_GAMEPAD_BUTTON_EAST);
    state.velocities[YellowCymbal] = hit(SDL_GAMEPAD_BUTTON_NORTH);
    state.velocities[Blue] = hit(SDL_GAMEPAD_BUTTON_WEST);
    state.velocities[GreenCymbal] = hit(SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER);
    state.velocities[Green] = hit(SDL_GAMEPAD_BUTTON_SOUTH);
    ClearInstrumentButtons(data);
    EncodeDrums(state, data);
    EncodeNavigation(controller.GetNavigation(), data);
}

OrbisPadDeviceClass GetDeviceClass(s32 player) {
    if (EmulatorSettings.IsUsingSpecialPad()) {
        return static_cast<OrbisPadDeviceClass>(EmulatorSettings.GetSpecialPadClass());
    }
    const auto input = GetPlayer(player);
    return input ? static_cast<OrbisPadDeviceClass>(input->instrument)
                 : OrbisPadDeviceClass::Standard;
}

bool HasInstrumentDevice(s32 player) {
    const auto input = GetPlayer(player);
    return input && IsSeparateDevice(input->instrument_device);
}

static void ApplyDevice(s32 player, OrbisPadData& data) {
    const auto input = GetPlayer(player);
    if (!input) {
        return;
    }
    const std::string_view device = input->instrument_device;
    if (IsSeparateDevice(device) && !data.connected) {
        // The instrument is the player's only device, report it with idle sticks.
        data.leftStick = {128, 128};
        data.rightStick = {128, 128};
        data.connected = true;
        data.connectedCount = 1;
    }
    if (device.starts_with(MidiPrefix)) {
        MidiDrums::Apply(std::string{device.substr(MidiPrefix.size())}, data);
        return;
    }
    if (device.starts_with(HidPrefix)) {
        HidInstrument::Apply(std::string{device.substr(HidPrefix.size())}, data);
        return;
    }
    SDL_Gamepad* gamepad = GetGamepad(player);
    if (!gamepad) {
        return;
    }
    const ControllerState controller{gamepad};
    switch (GetDeviceClass(player)) {
    case OrbisPadDeviceClass::Guitar:
        ApplyControllerGuitar(controller, data);
        break;
    case OrbisPadDeviceClass::Drum:
        if (device == GuitarHeroDrums) {
            ApplyControllerGuitarHeroDrums(controller, data);
        } else {
            ApplyControllerRockBandDrums(player, controller, data);
        }
        break;
    default:
        break;
    }
}

void Apply(s32 player, OrbisPadData& data) {
    ApplyDevice(player, data);
    if (!EmulatorSettings.IsJoinByButton() || player < 1 ||
        player > static_cast<s32>(seats.size())) {
        return;
    }
    const auto device_class = GetDeviceClass(player);
    const bool attached = HasInstrumentDevice(player) || GetGamepad(player);
    {
        std::scoped_lock lock{seats_mutex};
        auto& seat = seats[player - 1];
        if (!seat.joining) {
            return;
        }
        if (attached && data.buttons == OrbisPadButtonDataOffset::None) {
            seat.joining = false;
            return;
        }
    }
    data.buttons = OrbisPadButtonDataOffset::None;
    std::ranges::fill(data.deviceUniqueData, u8{0});
    if (device_class == OrbisPadDeviceClass::Guitar) {
        EncodeGuitar({}, data);
    } else if (device_class == OrbisPadDeviceClass::Drum) {
        EncodeDrums({}, data);
    }
}

std::string GetMicrophone(s32 player) {
    // Players without an instrument come first, as they are the ones who can sing.
    const auto order = [](s32 index) {
        return std::pair{GetDeviceClass(index) != OrbisPadDeviceClass::Standard, index};
    };
    size_t slot = 0;
    for (s32 other = 1; other <= 4; other++) {
        const auto user = UserManagement.GetUserByPlayerIndex(other);
        if (user && user->logged_in && order(other) < order(player)) {
            slot++;
        }
    }
    const auto mics = EmulatorSettings.GetMics();
    if (slot >= mics.size() || mics[slot].empty()) {
        return "None";
    }
    return mics[slot];
}

} // namespace Input::Instruments
