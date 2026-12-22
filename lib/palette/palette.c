//
// palette.c
// Brenden Zounes
// 12/18/2026

#include "palette.h"

// Builds a palette_t initializer from one of the RGB arrays in palette.h
#define PAL_ENTRY(name) { &name[0], PAL_SIZE(name) }

// The position in this table is the idx passed to GetPalette().
// Append new palettes at the end to keep existing indices stable.
static const palette_t PALETTES[] = {
    // --- FastLED predefined palette approximations ---
    PAL_ENTRY(RAINBOW),             // 0
    PAL_ENTRY(RAINBOW_STRIPE),
    PAL_ENTRY(PARTY),
    PAL_ENTRY(HEAT),
    PAL_ENTRY(LAVA),
    PAL_ENTRY(OCEAN),
    PAL_ENTRY(FOREST),
    PAL_ENTRY(CLOUD),

    // --- cpt-city gradient set ---
    PAL_ENTRY(SUNSET),              // 8
    PAL_ENTRY(RIVENDELL),
    PAL_ENTRY(OCEAN_BREEZE),
    PAL_ENTRY(RETRO_CLOWN),
    PAL_ENTRY(ANALOGOUS),
    PAL_ENTRY(PINK_SPLASH),
    PAL_ENTRY(CORAL_REEF),
    PAL_ENTRY(AQUAMARINE),
    PAL_ENTRY(EMERALD_DRAGON),
    PAL_ENTRY(FIRE),
    PAL_ENTRY(COLORFULL),
    PAL_ENTRY(MAGENTA_EVENING),
    PAL_ENTRY(PINK_PURPLE),
    PAL_ENTRY(AUTUMN),
    PAL_ENTRY(BLUE_CYAN_YELLOW),
    PAL_ENTRY(BLUE_MAGENTA_WHITE),
    PAL_ENTRY(BLACK_MAGENTA_RED),
    PAL_ENTRY(RED_MAGENTA_YELLOW),

    // --- WLED-inspired built-ins ---
    PAL_ENTRY(AURORA),              // 26
    PAL_ENTRY(ATLANTICA),
    PAL_ENTRY(SAKURA),
    PAL_ENTRY(ORANGERY),
    PAL_ENTRY(TIAMAT),
    PAL_ENTRY(CANDY),
    PAL_ENTRY(VINTAGE),
    PAL_ENTRY(C9),
    PAL_ENTRY(PASTEL),
    PAL_ENTRY(ICEFIRE),
    PAL_ENTRY(YELBLU),

    // --- Holiday / event ---
    PAL_ENTRY(CHRISTMAS),           // 37
    PAL_ENTRY(HALLOWEEN),
    PAL_ENTRY(INDEPENDENCE),
    PAL_ENTRY(VALENTINE),
    PAL_ENTRY(ST_PATRICK),
    PAL_ENTRY(EASTER),
    PAL_ENTRY(HANUKKAH),
    PAL_ENTRY(MARDI_GRAS),
    PAL_ENTRY(PRIDE),

    // --- Nature / mood / theme ---
    PAL_ENTRY(TWILIGHT),            // 46
    PAL_ENTRY(DESERT),
    PAL_ENTRY(JUNGLE),
    PAL_ENTRY(GALAXY),
    PAL_ENTRY(NEBULA),
    PAL_ENTRY(MERMAID),
    PAL_ENTRY(FLAMINGO),
    PAL_ENTRY(PEACOCK),
    PAL_ENTRY(CYBERPUNK),
    PAL_ENTRY(SYNTHWAVE),
    PAL_ENTRY(MIAMI),
    PAL_ENTRY(TROPICAL),
    PAL_ENTRY(WATERMELON),
    PAL_ENTRY(COTTON_CANDY),
    PAL_ENTRY(GOLD),
    PAL_ENTRY(ROSE_GOLD),
    PAL_ENTRY(TOXIC),
    PAL_ENTRY(ICE),                 // 63

    // -- Whites --
    PAL_ENTRY(WARMWHITE),
    PAL_ENTRY(COOLWHITE),           // 65
};

#define PALETTE_COUNT (sizeof(PALETTES) / sizeof(PALETTES[0]))

palette_t GetPalette(uint8_t idx)
{
    // Out-of-range indices fall back to the first palette (RAINBOW)
    if (idx >= PALETTE_COUNT)
    {
        idx = 0;
    }

    return PALETTES[idx];
}

size_t PaletteCount(void)
{
    return sizeof(PALETTES)/sizeof(palette_t);
}