#pragma once

#include <stdbool.h>

#include "options/m_option.h"

struct ad_ac4_params {
    int presentation;
    int dialogue_enhancement;
    int drc_mode;
    bool binaural;
    int output_mode;
    int engine;
    char *hrtf;
    char *layout;
    int binaural_mode;
    int head_track_mode;
    double recenter_sec;
    bool int24;
    double gain_db;
    int ctrl_port;
    int scene_port;
};

extern const struct m_sub_options ad_ac4_conf;