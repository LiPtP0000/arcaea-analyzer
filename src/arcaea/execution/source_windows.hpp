#pragma once
#include "arcaea/execution/eda/macro_routes.hpp"
namespace arcaea::schedule {
using SourceControlClock = eda::MacroRouteClock;
using SourceExclusiveCurve = eda::MacroTranslation;
inline constexpr auto source_control_clocks = eda::macro_route_clocks;
inline constexpr auto source_control_point = eda::macro_route_point;
inline constexpr auto source_window_calendar = eda::route_macro_contact;
inline constexpr auto source_window_early_entry = eda::advance_macro_entry;
inline constexpr auto source_window_stitch = eda::stitch_macro_contacts;
inline constexpr auto source_window_exclusive_curves = eda::macro_translations;
inline constexpr auto source_window_exclusive_variant = eda::translate_macro_contact;
inline constexpr auto source_window_exclusive_acquisition = eda::propose_acquisition_eco;
}
