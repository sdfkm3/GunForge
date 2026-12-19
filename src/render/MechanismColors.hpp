#pragma once

#include "raylib.h"

namespace gunforge
{

// Light pastel tones, one per mechanism, mirrored in the UI legend.
// NOTE: keep this file ASCII-only - MSVC reads headers in the system
// codepage (936) and UTF-8 Chinese comments corrupt neighboring lines.
inline constexpr Color kColorBolt = {170, 200, 235, 255};      // light blue: bolt (incl. charging handle)
inline constexpr Color kColorFiringPin = {255, 150, 140, 255}; // light red: firing pin
inline constexpr Color kColorHammer = {255, 195, 140, 255};    // light orange: hammer
inline constexpr Color kColorSear = {215, 175, 255, 255};      // light purple: sear
inline constexpr Color kColorTrigger = {170, 230, 170, 255};   // light green: trigger
inline constexpr Color kColorExtractor = {150, 230, 220, 255}; // light teal: extractor
inline constexpr Color kColorEjector = {250, 240, 170, 255};   // light yellow: ejector
inline constexpr Color kColorRound = {255, 215, 0, 255};       // gold: live round
inline constexpr Color kColorCase = {255, 170, 80, 255};       // orange: spent case

} // namespace gunforge
