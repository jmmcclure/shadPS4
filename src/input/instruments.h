// SPDX-FileCopyrightText: Copyright 2026 shadPS4 Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <optional>
#include <string>
#include <vector>

#include "common/types.h"

namespace Libraries::Pad {
enum class OrbisPadDeviceClass;
struct OrbisPadData;
} // namespace Libraries::Pad

namespace Input::Instruments {

// The device class reported for a player, from 1 to 4.
Libraries::Pad::OrbisPadDeviceClass GetDeviceClass(s32 player);

// Whether the player's instrument is a device of its own rather than their controller.
bool HasInstrumentDevice(s32 player);

// Merges the state of the player's instrument into their pad data report.
void Apply(s32 player, Libraries::Pad::OrbisPadData& data);

// The microphone device of a player. Games such as Rock Band 4 use the microphones of all users
// for their singers, so the logged in players get the configured microphones in player order,
// those without an instrument first, and a silent one when none is left.
std::string GetMicrophone(s32 player);

// With join_by_button, the players entry of the controller at `path` with USB "vid:pid" `usb_id`
// that has not joined yet. Entries with a hid: or midi: instrument device join on their own.
std::optional<size_t> FindEntry(const char* path, const std::string& usb_id);

// The player a device identified by `key` joins as: the one it left, or the first free one with a
// user, holding back its buttons until released. Fails when `entry` has joined already.
std::optional<s32> Join(const std::string& key, std::optional<size_t> entry);

// The player a device identified by `key` left, taken back when it reconnects.
std::optional<s32> Rejoin(const std::string& key);

// Changes whenever a device joins as a new player, changing that player's device class.
u32 GetSeatsGeneration();

// Keeps the player of a disconnected device for when it reconnects.
void Leave(s32 player);

// Joins the instruments with a device of their own whose buttons are pressed, giving the players.
std::vector<s32> JoinInstrumentDevices();

} // namespace Input::Instruments
