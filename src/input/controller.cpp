// SPDX-FileCopyrightText: Copyright 2024-2026 shadPS4 Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <unordered_set>
#include <utility>

#include <SDL3/SDL.h>
#include <fmt/format.h>

#include "common/logging/log.h"
#include "core/emulator_settings.h"
#include "core/libraries/kernel/time.h"
#include "core/libraries/system/userservice.h"
#include "core/user_settings.h"
#include "input/controller.h"
#include "input/instruments.h"

namespace Input {

using Libraries::Pad::OrbisPadButtonDataOffset;

namespace {

void CalculateOrientation(const Libraries::Pad::OrbisFVector3& angular_velocity, float delta_time,
                          const Libraries::Pad::OrbisFQuaternion& last_orientation,
                          Libraries::Pad::OrbisFQuaternion& orientation) {
    if (delta_time > 1.0f) {
        orientation = last_orientation;
        return;
    }
    Libraries::Pad::OrbisFQuaternion q = last_orientation;
    const Libraries::Pad::OrbisFQuaternion omega = {angular_velocity.x, angular_velocity.y,
                                                    angular_velocity.z, 0.0f};

    const Libraries::Pad::OrbisFQuaternion q_omega = {
        q.w * omega.x + q.x * omega.w + q.y * omega.z - q.z * omega.y,
        q.w * omega.y + q.y * omega.w + q.z * omega.x - q.x * omega.z,
        q.w * omega.z + q.z * omega.w + q.x * omega.y - q.y * omega.x,
        q.w * omega.w - q.x * omega.x - q.y * omega.y - q.z * omega.z};

    const Libraries::Pad::OrbisFQuaternion q_dot = {0.5f * q_omega.x, 0.5f * q_omega.y,
                                                    0.5f * q_omega.z, 0.5f * q_omega.w};

    q.x += q_dot.x * delta_time;
    q.y += q_dot.y * delta_time;
    q.z += q_dot.z * delta_time;
    q.w += q_dot.w * delta_time;

    const float norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    q.x /= norm;
    q.y /= norm;
    q.z /= norm;
    q.w /= norm;
    orientation = q;
}

} // namespace

GameController::GameController() : m_states_queue(64) {}

State GameController::ReadState() {
    std::lock_guard lock{m_state_mutex};
    return m_state;
}

int GameController::ReadStates(State* states, int states_num) {
    std::lock_guard lock{m_state_mutex};
    if (states_num <= 0) {
        return 0;
    }

    if (!m_state.connected) {
        states[0] = m_state;
        return 1;
    }

    if (states_num == 1) {
        // Retained history can make a later multi-sample read return up to 64 stale reports, so
        // mixed single- and multi-sample reads require dedicated tests.
        states[0] = m_state;
        return 1;
    }

    int read_count = 0;
    while (read_count < states_num) {
        auto state = m_states_queue.Pop();
        if (!state) {
            break;
        }
        states[read_count++] = std::move(*state);
    }
    return read_count;
}

void GameController::Button(OrbisPadButtonDataOffset button, bool is_pressed) {
    std::lock_guard lock{m_state_mutex};
    m_state.OnButton(button, is_pressed);
    PushStateLocked();
}

void GameController::Axis(Input::Axis axis, int value, bool smooth) {
    std::lock_guard lock{m_state_mutex};
    const u64 timestamp = Libraries::Kernel::sceKernelGetProcessTime();
    m_state.OnAxis(axis, value, timestamp, smooth);
    PushStateLocked(timestamp);
}

void GameController::UpdateGyro(const float gyro[3]) {
    std::lock_guard lock{m_state_mutex};
    std::memcpy(gyro_buf, gyro, sizeof(gyro_buf));
}

void GameController::UpdateAcceleration(const float acceleration[3]) {
    std::lock_guard lock{m_state_mutex};
    std::memcpy(accel_buf, acceleration, sizeof(accel_buf));
}

void GameController::PollState() {
    std::lock_guard lock{m_state_mutex};
    PushStateLocked();
}

void GameController::ResetOrientation() {
    std::lock_guard lock{m_state_mutex};
    m_state.orientation = {0.0f, 0.0f, 0.0f, 1.0f};
    m_last_orientation_update = 0;
    PushStateLocked();
}

void GameController::SetTouchpadState(int touch_index, bool touch_down, float x, float y) {
    if (touch_index < 0 || touch_index >= 2) {
        return;
    }

    std::lock_guard lock{m_state_mutex};
    const u64 timestamp = Libraries::Kernel::sceKernelGetProcessTime();
    const bool was_pressed = m_state.touchpad[0].state || m_state.touchpad[1].state;
    auto& touch = m_state.touchpad[touch_index];
    if (touch_down && !touch.state) {
        touch.ID = m_next_touch_id;
        m_next_touch_id = m_next_touch_id == 127 ? 1 : m_next_touch_id + 1;
    }
    m_state.OnTouchpad(touch_index, touch_down, x, y);
    const bool is_pressed = m_state.touchpad[0].state || m_state.touchpad[1].state;
    if (!was_pressed && is_pressed) {
        m_touch_down_timestamp = timestamp;
    } else if (was_pressed && !is_pressed) {
        m_touch_down_timestamp = 0;
    }
    PushStateLocked(timestamp);
}

void GameController::ConnectController(SDL_Gamepad* pad) {
    std::lock_guard lock{m_state_mutex};
    m_sdl_gamepad = pad;
    if (override_colour) {
        SetLightBarRGB({});
    }
    m_states_queue.Clear();
    if (!m_state.connected) {
        ++m_state.connected_count;
        if (m_state.connected_count == 0) {
            m_state.connected_count = 1;
        }
    }
    m_state.connected = true;
    m_last_orientation_update = 0;
    PushStateLocked();
}

void GameController::DisconnectController() {
    std::lock_guard lock{m_state_mutex};
    m_states_queue.Clear();
    m_sdl_gamepad = nullptr;

    const u8 connected_count = m_state.connected_count;
    m_state = {};
    m_state.connected_count = connected_count;
    std::fill(gyro_buf, gyro_buf + 3, 0.0f);
    std::fill(accel_buf, accel_buf + 3, 0.0f);
    accel_buf[1] = 9.81f;
    m_next_touch_id = 1;
    m_touch_down_timestamp = 0;
    m_state.connected = false;
    m_last_orientation_update = 0;
    PushStateLocked();
}

void GameController::UpdateOrientationLocked(u64 timestamp) {
    if (m_last_orientation_update == 0 || timestamp <= m_last_orientation_update) {
        m_last_orientation_update = timestamp;
        return;
    }
    const float delta_time =
        static_cast<float>(timestamp - m_last_orientation_update) / 1'000'000.f;
    Libraries::Pad::OrbisFQuaternion orientation{};
    CalculateOrientation(m_state.angularVelocity, delta_time, m_state.orientation, orientation);
    m_state.orientation = orientation;
    m_last_orientation_update = timestamp;
}

void GameController::PushStateLocked(u64 timestamp) {
    if (timestamp == 0) {
        timestamp = Libraries::Kernel::sceKernelGetProcessTime();
    }
    m_state.UpdateAxisSmoothing(timestamp);
    m_state.OnGyro(gyro_buf);
    m_state.OnAccel(accel_buf);
    UpdateOrientationLocked(timestamp);
    m_state.time = timestamp;
    m_state.touch_time_since_held_down =
        m_touch_down_timestamp == 0 ? 0 : timestamp - m_touch_down_timestamp;
    m_states_queue.Push(m_state);
}

void GameController::SetLightBarRGB(u8 const r, u8 const g, u8 const b) {
    if (override_colour.has_value()) {
        if (m_sdl_gamepad) {
            SDL_SetGamepadLED(m_sdl_gamepad, override_colour->r, override_colour->g,
                              override_colour->b);
        }
        return;
    }
    colour = {r, g, b};
    if (m_sdl_gamepad != nullptr) {
        SDL_SetGamepadLED(m_sdl_gamepad, r, g, b);
    }
}

void GameController::SetLightBarRGB(Colour const c) {
    SetLightBarRGB(c.r, c.g, c.b);
}

Colour GameController::GetLightBarRGB() {
    return colour;
}

void GameController::PollLightColour() {
    if (m_sdl_gamepad != nullptr) {
        SDL_SetGamepadLED(m_sdl_gamepad, colour.r, colour.g, colour.b);
    }
}

void GameControllers::ResetLightbarColors() {
    for (auto& c : controllers) {
        auto const* u = UserManagement.GetUserByID(c->user_id);
        if (!u || !c->m_sdl_gamepad) {
            continue;
        }
        auto const i = u->user_color - 1;
        if (i < 0 || i > 3) {
            continue;
        }
        auto const& col = g_user_colours[i];
        c->override_colour = std::nullopt;
        c->SetLightBarRGB(col);
    }
}

bool GameController::SetVibration(u8 smallMotor, u8 largeMotor) {
    if (m_sdl_gamepad != nullptr) {
        return SDL_RumbleGamepad(m_sdl_gamepad, (smallMotor / 255.0f) * 0xFFFF,
                                 (largeMotor / 255.0f) * 0xFFFF, -1);
    }
    return true;
}

static bool is_first_check = true;
// Devices join from the SDL thread and instruments from the game's pad reads.
static std::mutex join_mutex;

static std::string UsbId(SDL_Gamepad* pad) {
    return fmt::format("{:04x}:{:04x}", SDL_GetGamepadVendor(pad), SDL_GetGamepadProduct(pad));
}

bool GameControllers::ConnectPlayer(int i, SDL_Gamepad* pad) {
    using namespace Libraries::UserService;
    auto u = UserManagement.GetUserByPlayerIndex(i + 1);
    if (!u) {
        LOG_INFO(Input, "User {} not found", i + 1);
        return false; // for now, if you don't specify who Player N is in the config,
                      // Player N won't be registered at all
    }
    auto* c = controllers[i];
    const char* path = SDL_GetGamepadPath(pad);
    LOG_INFO(Input, "Gamepad registered for slot {}! Handle: {}, path: {}", i,
             SDL_GetGamepadID(pad), path ? path : "");
    std::scoped_lock lock{join_mutex};
    c->user_id = u->user_id;
    c->ConnectController(pad);
    UserManagement.LoginUser(u, i + 1);
    if (EmulatorSettings.IsMotionControlsEnabled()) {
        if (SDL_SetGamepadSensorEnabled(c->m_sdl_gamepad, SDL_SENSOR_GYRO, true)) {
            const float poll_rate = SDL_GetGamepadSensorDataRate(c->m_sdl_gamepad, SDL_SENSOR_GYRO);
            LOG_INFO(Input, "Gyro initialized, poll rate: {}", poll_rate);
        } else {
            LOG_ERROR(Input, "Failed to initialize gyro controls for gamepad {}", c->user_id);
        }
        if (SDL_SetGamepadSensorEnabled(c->m_sdl_gamepad, SDL_SENSOR_ACCEL, true)) {
            const float poll_rate =
                SDL_GetGamepadSensorDataRate(c->m_sdl_gamepad, SDL_SENSOR_ACCEL);
            LOG_INFO(Input, "Accel initialized, poll rate: {}", poll_rate);
        } else {
            LOG_ERROR(Input, "Failed to initialize accel controls for gamepad {}", c->user_id);
        }
    }
    return true;
}

void GameControllers::OpenJoiningControllers(const SDL_JoystickID* joysticks, int count) {
    using namespace Libraries::UserService;
    const auto connected = [&](SDL_JoystickID id) {
        return std::find(joysticks, joysticks + count, id) != joysticks + count;
    };
    std::unordered_set<SDL_JoystickID> open_ids;
    for (int i = 0; i < 4; i++) {
        SDL_Gamepad* pad = controllers[i]->m_sdl_gamepad;
        if (!pad) {
            continue;
        }
        if (connected(SDL_GetGamepadID(pad))) {
            open_ids.insert(SDL_GetGamepadID(pad));
            continue;
        }
        SDL_CloseGamepad(pad);
        controllers[i]->DisconnectController();
        Instruments::Leave(i + 1);
    }
    std::erase_if(waiting_pads, [&](const auto& waiting) {
        if (connected(waiting.first)) {
            return false;
        }
        SDL_CloseGamepad(waiting.second);
        return true;
    });

    for (int j = 0; j < count; j++) {
        const SDL_JoystickID id = joysticks[j];
        if (open_ids.contains(id) || waiting_pads.contains(id)) {
            continue;
        }
        SDL_Gamepad* pad = SDL_OpenGamepad(id);
        if (!pad) {
            continue;
        }
        if (const auto player = Instruments::Rejoin(UsbId(pad))) {
            ConnectPlayer(*player - 1, pad);
        } else {
            waiting_pads.emplace(id, pad);
        }
    }

    if (is_first_check) [[unlikely]] {
        is_first_check = false;
        std::scoped_lock lock{join_mutex};
        if (auto u = UserManagement.GetUserByPlayerIndex(1)) {
            controllers[0]->user_id = u->user_id;
            if (!controllers[0]->m_sdl_gamepad) {
                controllers[0]->ConnectController(nullptr);
            }
            UserManagement.LoginUser(u, 1);
        }
    }
}

bool GameControllers::JoinWaitingController(SDL_JoystickID id, bool button_down) {
    const auto it = waiting_pads.find(id);
    if (it == waiting_pads.end()) {
        return false;
    }
    if (!button_down) {
        return true;
    }
    SDL_Gamepad* pad = it->second;
    const auto usb_id = UsbId(pad);
    const auto entry = Instruments::FindEntry(SDL_GetGamepadPath(pad), usb_id);
    if (const auto player = Instruments::Join(usb_id, entry)) {
        waiting_pads.erase(it);
        ConnectPlayer(*player - 1, pad);
    }
    return true;
}

void GameControllers::JoinInstrumentDevices() {
    using namespace Libraries::UserService;
    for (const s32 player : Instruments::JoinInstrumentDevices()) {
        std::scoped_lock lock{join_mutex};
        if (auto u = UserManagement.GetUserByPlayerIndex(player)) {
            controllers[player - 1]->user_id = u->user_id;
            UserManagement.LoginUser(u, player);
        }
    }
}

void GameControllers::TryOpenSDLControllers() {
    using namespace Libraries::UserService;
    int controller_count;
    SDL_JoystickID* new_joysticks = SDL_GetGamepads(&controller_count);
    LOG_INFO(Input, "{} controllers are currently connected", controller_count);
    if (EmulatorSettings.IsJoinByButton()) {
        OpenJoiningControllers(new_joysticks, controller_count);
        SDL_free(new_joysticks);
        return;
    }

    std::unordered_set<SDL_JoystickID> assigned_ids;
    std::array<bool, 4> slot_taken{false, false, false, false};

    for (int i = 0; i < 4; i++) {
        SDL_Gamepad* pad = controllers[i]->m_sdl_gamepad;
        if (pad) {
            SDL_JoystickID id = SDL_GetGamepadID(pad);
            bool still_connected = false;
            for (int j = 0; j < controller_count; j++) {
                if (new_joysticks[j] == id) {
                    still_connected = true;
                    assigned_ids.insert(id);
                    slot_taken[i] = true;
                    break;
                }
            }
            if (!still_connected) {
                SDL_CloseGamepad(pad);
                controllers[i]->DisconnectController();
                controllers[i]->user_id = -1;
                slot_taken[i] = false;
            }
        }
    }

    // Players can have a specific controller assigned to them, identified by its path or USB
    // "vid:pid". The other controllers fill the remaining players in connection order.
    const auto players = EmulatorSettings.GetPlayers();
    const auto assigned_controller = [&players](int i) {
        return i < static_cast<int>(players.size()) ? players[i].controller : std::string{};
    };

    for (int j = 0; j < controller_count; j++) {
        SDL_JoystickID id = new_joysticks[j];
        if (assigned_ids.contains(id))
            continue;

        SDL_Gamepad* pad = SDL_OpenGamepad(id);
        if (!pad) {
            continue;
        }

        const char* path = SDL_GetGamepadPath(pad);
        const auto usb_id = UsbId(pad);
        std::optional<int> assigned_slot;
        for (int i = 0; i < 4; i++) {
            const auto& assigned = assigned_controller(i);
            if (!slot_taken[i] && !assigned_slot &&
                ((path && assigned == path) || assigned == usb_id)) {
                assigned_slot = i;
            }
        }

        for (int i = 0; i < 4; i++) {
            if (assigned_slot ? i != *assigned_slot : !assigned_controller(i).empty()) {
                continue;
            }
            if (!slot_taken[i] && ConnectPlayer(i, pad)) {
                slot_taken[i] = true;
                break;
            }
        }
    }
    if (is_first_check) [[unlikely]] {
        is_first_check = false;
        if (controller_count == 0) {
            auto u = UserManagement.GetUserByPlayerIndex(1);
            controllers[0]->user_id = u->user_id;
            controllers[0]->ConnectController(nullptr);
            UserManagement.LoginUser(u, 1);
        }
    }
    // An instrument with its own device, such as a MIDI drum kit, lets a player join without a
    // controller.
    for (int i = 0; i < 4; i++) {
        if (slot_taken[i] || !Instruments::HasInstrumentDevice(i + 1)) {
            continue;
        }
        if (auto u = UserManagement.GetUserByPlayerIndex(i + 1)) {
            controllers[i]->user_id = u->user_id;
            UserManagement.LoginUser(u, i + 1);
        }
    }
    // Games such as Rock Band 4 need each microphone on a different user. When there are more
    // microphones than players, users without a controller hold the rest, from the last slot so
    // that controllers connected later still fill the first ones.
    const auto mics = EmulatorSettings.GetMics();
    auto unheld_mics = std::ranges::count_if(mics, [](const auto& mic) { return !mic.empty(); });
    for (int i = 0; i < 4; i++) {
        const auto u = UserManagement.GetUserByPlayerIndex(i + 1);
        if (u && u->logged_in) {
            unheld_mics--;
        }
    }
    for (int i = 3; i >= 0 && unheld_mics > 0; i--) {
        auto u = UserManagement.GetUserByPlayerIndex(i + 1);
        if (slot_taken[i] || !assigned_controller(i).empty() || !u || u->logged_in) {
            continue;
        }
        LOG_INFO(Input, "Logging in player {} without a controller to hold a microphone", i + 1);
        controllers[i]->user_id = u->user_id;
        UserManagement.LoginUser(u, i + 1);
        unheld_mics--;
    }
    SDL_free(new_joysticks);
}
u8 GameControllers::GetGamepadIndexFromJoystickId(SDL_JoystickID id) {
    auto g = SDL_GetGamepadFromID(id);
    ASSERT(g != nullptr);
    for (int i = 0; i < 5; i++) {
        if (controllers[i]->m_sdl_gamepad == g) {
            return i;
        }
    }
    // LOG_TRACE(Input, "Gamepad index: {}", index);
    return -1;
}

std::optional<u8> GameControllers::GetControllerIndexFromUserID(s32 user_id) {
    auto const u = UserManagement.GetUserByID(user_id);
    if (!u) {
        return std::nullopt;
    }
    return u->player_index - 1;
}

std::optional<u8> GameControllers::GetControllerIndexFromControllerID(s32 controller_id) {
    if (controller_id < 1 || controller_id > 5) {
        return std::nullopt;
    }
    return controller_id - 1;
}

} // namespace Input
