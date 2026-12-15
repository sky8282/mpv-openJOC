#pragma once

#include <stdbool.h>

#include "options/m_option.h"

struct ad_joc_params {
    bool binaural;
    int output_mode;
    int engine;
    char *hrtf;
    char *layout;
    char *layout_file;
    bool int24;
    int binaural_mode;
    int head_track_mode;
    double recenter_sec;
    double gain_db;
    int ctrl_port;
    int scene_port;
};

extern const struct m_sub_options ad_joc_conf;