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
    double yaw_deg;
    double pitch_deg;
    double roll_deg;
    double rotate_dps;
    int ctrl_port;
    int scene_port;
    char *ims_profile;
    int ims_mode;
    double ims_room_mix;
    double ims_direct_mix;
    double ims_room_tilt;
    double ims_room_size;
    double ims_decay;
    double ims_hf_damp;
    double ims_diffusion;
    int ims_predelay;
};

extern const struct m_sub_options ad_ac4_conf;