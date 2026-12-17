#ifndef NAV_ARROWS_H
#define NAV_ARROWS_H

// Стрелки манёвра экрана Nav. Сгенерировано tools/generate_nav_arrows.py
// из tools/nav-arrow-*.txt: 1 символ маски = 1 пиксель экрана.
constexpr int NAV_ARROW_W = 56;
constexpr int NAV_ARROW_H = 56;

extern const char* const NAV_ARROW_RIGHT[NAV_ARROW_H];
extern const char* const NAV_ARROW_LEFT[NAV_ARROW_H];
extern const char* const NAV_ARROW_STRAIGHT[NAV_ARROW_H];
extern const char* const NAV_ARROW_UTURN[NAV_ARROW_H];
extern const char* const NAV_ARROW_ARRIVE[NAV_ARROW_H];
extern const char* const NAV_ARROW_SLIGHT_RIGHT[NAV_ARROW_H];
extern const char* const NAV_ARROW_SLIGHT_LEFT[NAV_ARROW_H];
extern const char* const NAV_ARROW_KEEP_RIGHT[NAV_ARROW_H];
extern const char* const NAV_ARROW_KEEP_LEFT[NAV_ARROW_H];
extern const char* const NAV_ARROW_EXIT_RIGHT[NAV_ARROW_H];
extern const char* const NAV_ARROW_EXIT_LEFT[NAV_ARROW_H];
extern const char* const NAV_ARROW_EXIT[NAV_ARROW_H];
extern const char* const NAV_ARROW_MERGE[NAV_ARROW_H];
extern const char* const NAV_ARROW_ROUNDABOUT[NAV_ARROW_H];

#endif
