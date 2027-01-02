#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <libavcodec/avcodec.h>

#include "config.h"

#include "mpv_talloc.h"

#include "audio/aframe.h"
#include "audio/chmap.h"
#include "audio/format.h"
#include "common/codecs.h"
#include "common/common.h"
#include "common/msg.h"
#include "demux/packet.h"
#include "demux/stheader.h"
#include "filters/f_decoder_wrapper.h"
#include "filters/filter_internal.h"
#include "options/m_config.h"
#include "options/options.h"
#include "options/path.h"

#include "audio/decode/ac4_native.h"
#include "audio/decode/ad_ac4.h"

#define OPT_BASE_STRUCT struct ad_ac4_params

const struct m_sub_options ad_ac4_conf = {
    .opts = (const m_option_t[]) {
        {"presentation", OPT_INT(presentation), M_RANGE(-1, 511)},
        {"dialogue-enhancement", OPT_INT(dialogue_enhancement), M_RANGE(0, 12)},
        {"drc", OPT_CHOICE(drc_mode,
                           {"off", 0}, {"normal", 1}, {"heavy", 2})},
        {"binaural", OPT_BOOL(binaural)},
        {"output", OPT_CHOICE(output_mode,
                              {"auto", 0}, {"speaker", 1}, {"binaural", 2})},
        {"engine", OPT_CHOICE(engine,
                              {"auto", 0}, {"legacy", 1}, {"openjoc", 2})},
        {"hrtf", OPT_STRING(hrtf), .flags = M_OPT_FILE},
        {"layout", OPT_STRING(layout)},
        {"mode", OPT_CHOICE(binaural_mode,
                            {"near", 1}, {"far", 2}, {"mid", 3})},
        {"head-track", OPT_CHOICE(head_track_mode,
                                  {"off", 0}, {"fixed", 1}, {"airpods", 2})},
        {"recenter-sec", OPT_DOUBLE(recenter_sec), M_RANGE(0.5, 30.0)},
        {"int24", OPT_BOOL(int24)},
        {"gain-db", OPT_DOUBLE(gain_db), M_RANGE(-60.0, 12.0)},
        {"yaw", OPT_DOUBLE(yaw_deg), M_RANGE(-180.0, 180.0)},
        {"pitch", OPT_DOUBLE(pitch_deg), M_RANGE(-90.0, 90.0)},
        {"roll", OPT_DOUBLE(roll_deg), M_RANGE(-90.0, 90.0)},
        {"rotate-dps", OPT_DOUBLE(rotate_dps), M_RANGE(-360.0, 360.0)},
        {"ctrl-port", OPT_INT(ctrl_port), M_RANGE(0, 65535)},
        {"scene-port", OPT_INT(scene_port), M_RANGE(0, 65535)},
        {"ims-profile", OPT_STRING(ims_profile), .flags = M_OPT_FILE},
        {"ims-mode", OPT_CHOICE(ims_mode,
                                {"auto", 0}, {"headphones", 1}, {"core", 2})},
        {"ims-room-mix", OPT_DOUBLE(ims_room_mix), M_RANGE(0.0, 2.5)},
        {"ims-direct-mix", OPT_DOUBLE(ims_direct_mix), M_RANGE(0.0, 2.0)},
        {"ims-room-tilt", OPT_DOUBLE(ims_room_tilt), M_RANGE(-1.0, 1.0)},
        {"ims-room-size", OPT_DOUBLE(ims_room_size), M_RANGE(0.5, 2.5)},
        {"ims-decay", OPT_DOUBLE(ims_decay), M_RANGE(0.25, 2.5)},
        {"ims-hf-damp", OPT_DOUBLE(ims_hf_damp), M_RANGE(-1.0, 1.0)},
        {"ims-diffusion", OPT_DOUBLE(ims_diffusion), M_RANGE(-1.0, 0.95)},
        {"ims-predelay", OPT_INT(ims_predelay), M_RANGE(0, 63)},
        {0}
    },
    .size = sizeof(struct ad_ac4_params),
    .defaults = &(const struct ad_ac4_params){
        .presentation = -1,
        .dialogue_enhancement = 0,
        .drc_mode = 0,
        .binaural = false,
        .output_mode = 0,
        .engine = 0,
        .hrtf = "",
        .layout = "5.1",
        .binaural_mode = 3,
        .head_track_mode = 1,
        .recenter_sec = 4.0,
        .int24 = false,
        .gain_db = 0.0,
        .yaw_deg = 0.0,
        .pitch_deg = 0.0,
        .roll_deg = 0.0,
        .rotate_dps = 0.0,
        .ctrl_port = 0,
        .scene_port = 0,
        .ims_profile = "",
        .ims_mode = 0,
        .ims_room_mix = 1.0,
        .ims_direct_mix = 1.0,
        .ims_room_tilt = 0.0,
        .ims_room_size = 1.0,
        .ims_decay = 1.0,
        .ims_hf_damp = 0.0,
        .ims_diffusion = -1.0,
        .ims_predelay = 0,
    },
};

#define AC4_PULL_BLOCK 2048

#define AC4_CTRL_MAGIC     0x43434F4Au
#define AC4_UDP_VERSION_V1 1u
#define AC4_UDP_VERSION_V2 2u

#define AC4_CTRL_FLAG_GAINS    (1u << 0)
#define AC4_CTRL_FLAG_GAIN_DB  (1u << 1)
#define AC4_CTRL_FLAG_RESET    (1u << 2)
#define AC4_CTRL_FLAG_AIRPODS  (1u << 3)
#define AC4_CTRL_FLAG_FIXED    (1u << 4)
#define AC4_CTRL_FLAG_RECENTER (1u << 5)
#define AC4_CTRL_FLAG_OFF      (1u << 6)

struct ac4_ctrl_packet {
    uint32_t magic;
    uint32_t version;
    uint32_t flags;
    uint32_t seq;
    float yaw;
    float pitch;
    float roll;
    float x;
    float y;
    float z;
    float focus;
    float height;
    float gain_db;
    float gains[16];
};

struct ac4_ctrl_packet_v2 {
    uint32_t magic;
    uint32_t version;
    uint32_t flags;
    uint32_t seq;
    float yaw;
    float pitch;
    float roll;
    float x;
    float y;
    float z;
    float focus;
    float height;
    float gain_db;
    float gains[AC4_MAX_CHANNELS];
};

#define AC4_IMS_CTRL_MAGIC   0x43534D49u
#define AC4_IMS_CTRL_VERSION 1u

#define AC4_IMS_FLAG_TUNING  (1u << 0)
#define AC4_IMS_FLAG_MODE    (1u << 1)
#define AC4_IMS_FLAG_PROFILE (1u << 2)
#define AC4_IMS_FLAG_RESET   (1u << 3)

struct ac4_ims_ctrl_packet {
    uint32_t magic;
    uint32_t version;
    uint32_t flags;
    uint32_t seq;
    float room_mix;
    float direct_mix;
    float room_tilt;
    float room_size;
    float decay;
    float hf_damp;
    float diffusion;
    int32_t predelay;
    uint32_t mode;
    char profile[64];
};

_Static_assert(sizeof(struct ac4_ctrl_packet) == 116, "ac4_ctrl_packet size mismatch");
_Static_assert(sizeof(struct ac4_ctrl_packet_v2) == 180, "ac4_ctrl_packet_v2 size mismatch");
_Static_assert(sizeof(struct ac4_ims_ctrl_packet) == 116, "ac4_ims_ctrl_packet size mismatch");

#ifdef _WIN32
typedef SOCKET ac4_sock_t;
#define AC4_INVALID_SOCK INVALID_SOCKET
#define AC4_UDP_MSG_FLAGS 0
#define ac4_close_sock(s) closesocket(s)
typedef SRWLOCK ac4_mutex_t;
#define AC4_MUTEX_INIT SRWLOCK_INIT
#define ac4_mutex_lock(m) AcquireSRWLockExclusive(m)
#define ac4_mutex_unlock(m) ReleaseSRWLockExclusive(m)
#ifndef SIO_UDP_CONNRESET
#define SIO_UDP_CONNRESET _WSAIOW(IOC_VENDOR, 12)
#endif
#else
typedef int ac4_sock_t;
#define AC4_INVALID_SOCK (-1)
#define AC4_UDP_MSG_FLAGS MSG_DONTWAIT
#define ac4_close_sock(s) close(s)
typedef pthread_mutex_t ac4_mutex_t;
#define AC4_MUTEX_INIT PTHREAD_MUTEX_INITIALIZER
#define ac4_mutex_lock(m) pthread_mutex_lock(m)
#define ac4_mutex_unlock(m) pthread_mutex_unlock(m)
#endif

struct ac4_udp_hub {
    ac4_mutex_t lock;
    ac4_sock_t ctrl_fd;
    ac4_sock_t scene_fd;
#ifdef _WIN32
    bool wsa_started;
#endif
    int active_streams;
    int bound_ctrl_port;
    int connected_scene_port;
    bool have_ctrl_seq;
    uint32_t last_ctrl_seq;
    bool have_ims_seq;
    uint32_t last_ims_seq;
    uint32_t last_any_seq;
    uint64_t ctrl_gen;
    uint64_t gain_gen;
    uint64_t ht_gen;
    uint32_t ht_mode;
    bool ht_mode_set;
    uint32_t ht_recenter_seq;
    double yaw;
    double pitch;
    double roll;
    double x;
    double y;
    double z;
    double focus;
    double height;
    double gain_db;
    float gains[AC4_MAX_CHANNELS];
    uint64_t ims_tuning_gen;
    uint64_t ims_mode_gen;
    uint64_t ims_profile_gen;
    float ims_room_mix;
    float ims_direct_mix;
    float ims_room_tilt;
    float ims_room_size;
    float ims_decay;
    float ims_hf_damp;
    float ims_diffusion;
    int32_t ims_predelay;
    uint32_t ims_mode;
    char ims_profile[64];
};

static struct ac4_udp_hub g_ac4_udp = {
    .lock = AC4_MUTEX_INIT,
    .ctrl_fd = AC4_INVALID_SOCK,
    .scene_fd = AC4_INVALID_SOCK,
    .bound_ctrl_port = -1,
    .connected_scene_port = -1,
    .height = 1.0,
    .gains = {
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    },
    .ims_room_mix = 1.0f,
    .ims_direct_mix = 1.0f,
    .ims_room_tilt = 0.0f,
    .ims_room_size = 1.0f,
    .ims_decay = 1.0f,
    .ims_hf_damp = 0.0f,
    .ims_diffusion = -1.0f,
    .ims_predelay = 0,
    .ims_mode = 1,
};

static void ac4_udp_reset_state_locked(void)
{
    g_ac4_udp.yaw = 0.0;
    g_ac4_udp.pitch = 0.0;
    g_ac4_udp.roll = 0.0;
    g_ac4_udp.x = 0.0;
    g_ac4_udp.y = 0.0;
    g_ac4_udp.z = 0.0;
    g_ac4_udp.focus = 0.0;
    g_ac4_udp.height = 1.0;
    for (int i = 0; i < AC4_MAX_CHANNELS; i++)
        g_ac4_udp.gains[i] = 1.0f;
}

static void ac4_udp_configure_nonblock(ac4_sock_t fd)
{
#ifdef _WIN32
    u_long nb = 1;
    ioctlsocket(fd, FIONBIO, &nb);
    BOOL connreset = FALSE;
    DWORD bytes_ret = 0;
    WSAIoctl(fd, SIO_UDP_CONNRESET, &connreset, sizeof(connreset),
             NULL, 0, &bytes_ret, NULL, NULL);
#else
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0)
        fcntl(fd, F_SETFL, flags | O_NONBLOCK);
#endif
}

static void ac4_udp_ensure_socket(struct mp_filter *log_f, int ctrl_port, int scene_port)
{
    if (ctrl_port <= 0 && scene_port <= 0)
        return;

    ac4_mutex_lock(&g_ac4_udp.lock);
    g_ac4_udp.active_streams++;
#ifdef _WIN32
    if (!g_ac4_udp.wsa_started) {
        WSADATA wsa;
        if (WSAStartup(MAKEWORD(2, 2), &wsa) == 0)
            g_ac4_udp.wsa_started = true;
    }
#endif
    if (ctrl_port > 0 &&
        (g_ac4_udp.ctrl_fd == AC4_INVALID_SOCK || g_ac4_udp.bound_ctrl_port != ctrl_port))
    {
        if (g_ac4_udp.ctrl_fd != AC4_INVALID_SOCK) {
            ac4_close_sock(g_ac4_udp.ctrl_fd);
            g_ac4_udp.ctrl_fd = AC4_INVALID_SOCK;
            g_ac4_udp.bound_ctrl_port = -1;
        }
        ac4_sock_t fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd != AC4_INVALID_SOCK) {
            ac4_udp_configure_nonblock(fd);
            int reuse = 1;
            setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, (const char *)&reuse, sizeof(reuse));
            struct sockaddr_in addr;
            memset(&addr, 0, sizeof(addr));
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            addr.sin_port = htons((uint16_t)ctrl_port);
            if (bind(fd, (const struct sockaddr *)&addr, sizeof(addr)) == 0) {
                g_ac4_udp.ctrl_fd = fd;
                g_ac4_udp.bound_ctrl_port = ctrl_port;
                g_ac4_udp.have_ctrl_seq = false;
                g_ac4_udp.last_ctrl_seq = 0;
                g_ac4_udp.have_ims_seq = false;
                g_ac4_udp.last_ims_seq = 0;
                g_ac4_udp.last_any_seq = 0;
                MP_VERBOSE(log_f, "ac4 udp control listening on 127.0.0.1:%d\n", ctrl_port);
            } else {
                MP_WARN(log_f, "ac4 udp bind 127.0.0.1:%d failed\n", ctrl_port);
                ac4_close_sock(fd);
            }
        }
    }

    if (scene_port > 0 &&
        (g_ac4_udp.scene_fd == AC4_INVALID_SOCK || g_ac4_udp.connected_scene_port != scene_port))
    {
        if (g_ac4_udp.scene_fd != AC4_INVALID_SOCK) {
            ac4_close_sock(g_ac4_udp.scene_fd);
            g_ac4_udp.scene_fd = AC4_INVALID_SOCK;
            g_ac4_udp.connected_scene_port = -1;
        }
        ac4_sock_t fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd != AC4_INVALID_SOCK) {
            ac4_udp_configure_nonblock(fd);
            struct sockaddr_in dst;
            memset(&dst, 0, sizeof(dst));
            dst.sin_family = AF_INET;
            dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            dst.sin_port = htons((uint16_t)scene_port);
            if (connect(fd, (const struct sockaddr *)&dst, sizeof(dst)) == 0) {
                g_ac4_udp.scene_fd = fd;
                g_ac4_udp.connected_scene_port = scene_port;
            } else {
                MP_WARN(log_f, "ac4 udp connect 127.0.0.1:%d failed\n", scene_port);
                ac4_close_sock(fd);
            }
        }
    }
    ac4_mutex_unlock(&g_ac4_udp.lock);
}

static void ac4_udp_release_socket(void)
{
    ac4_mutex_lock(&g_ac4_udp.lock);
    if (g_ac4_udp.active_streams > 0)
        g_ac4_udp.active_streams--;
    if (g_ac4_udp.active_streams == 0) {
        if (g_ac4_udp.ctrl_fd != AC4_INVALID_SOCK) {
            ac4_close_sock(g_ac4_udp.ctrl_fd);
            g_ac4_udp.ctrl_fd = AC4_INVALID_SOCK;
            g_ac4_udp.bound_ctrl_port = -1;
            g_ac4_udp.have_ctrl_seq = false;
            g_ac4_udp.last_ctrl_seq = 0;
            g_ac4_udp.have_ims_seq = false;
            g_ac4_udp.last_ims_seq = 0;
            g_ac4_udp.last_any_seq = 0;
        }
        if (g_ac4_udp.scene_fd != AC4_INVALID_SOCK) {
            ac4_close_sock(g_ac4_udp.scene_fd);
            g_ac4_udp.scene_fd = AC4_INVALID_SOCK;
            g_ac4_udp.connected_scene_port = -1;
        }
    }
    ac4_mutex_unlock(&g_ac4_udp.lock);
}

static void ac4_udp_drain_controls_locked(void)
{
    if (g_ac4_udp.ctrl_fd == AC4_INVALID_SOCK || g_ac4_udp.bound_ctrl_port <= 0)
        return;

    union {
        struct ac4_ctrl_packet_v2 v2;
        struct ac4_ims_ctrl_packet ims;
    } u;
    for (;;) {
        int n = (int)recvfrom(g_ac4_udp.ctrl_fd, (char *)&u, (int)sizeof(u),
                              AC4_UDP_MSG_FLAGS, NULL, NULL);
        if (n < 0) {
#ifdef _WIN32
            int err = WSAGetLastError();
            if (err == WSAEINTR || err == WSAECONNRESET)
                continue;
#else
            if (errno == EINTR)
                continue;
#endif
            break;
        }
        if ((size_t)n >= sizeof(struct ac4_ims_ctrl_packet) &&
            u.ims.magic == AC4_IMS_CTRL_MAGIC &&
            u.ims.version == AC4_IMS_CTRL_VERSION)
        {
            bool ims_reset = (u.ims.flags & AC4_IMS_FLAG_RESET) != 0;
            if (!ims_reset && u.ims.seq != 0 && g_ac4_udp.have_ims_seq) {
                int32_t diff = (int32_t)(u.ims.seq - g_ac4_udp.last_ims_seq);
                if (diff <= 0 && diff > -1024)
                    continue;
            }
            if (u.ims.seq != 0) {
                g_ac4_udp.last_ims_seq = u.ims.seq;
                g_ac4_udp.have_ims_seq = true;
                g_ac4_udp.last_any_seq = u.ims.seq;
            }
            if (ims_reset) {
                g_ac4_udp.ims_room_mix = 1.0f;
                g_ac4_udp.ims_direct_mix = 1.0f;
                g_ac4_udp.ims_room_tilt = 0.0f;
                g_ac4_udp.ims_room_size = 1.0f;
                g_ac4_udp.ims_decay = 1.0f;
                g_ac4_udp.ims_hf_damp = 0.0f;
                g_ac4_udp.ims_diffusion = -1.0f;
                g_ac4_udp.ims_predelay = 0;
                g_ac4_udp.ims_tuning_gen++;
            } else if (u.ims.flags & AC4_IMS_FLAG_TUNING) {
                g_ac4_udp.ims_room_mix = u.ims.room_mix;
                g_ac4_udp.ims_direct_mix = u.ims.direct_mix;
                g_ac4_udp.ims_room_tilt = u.ims.room_tilt;
                g_ac4_udp.ims_room_size = u.ims.room_size;
                g_ac4_udp.ims_decay = u.ims.decay;
                g_ac4_udp.ims_hf_damp = u.ims.hf_damp;
                g_ac4_udp.ims_diffusion = u.ims.diffusion;
                g_ac4_udp.ims_predelay = u.ims.predelay;
                g_ac4_udp.ims_tuning_gen++;
            }
            if (u.ims.flags & AC4_IMS_FLAG_MODE) {
                g_ac4_udp.ims_mode = u.ims.mode;
                g_ac4_udp.ims_mode_gen++;
            }
            if (u.ims.flags & AC4_IMS_FLAG_PROFILE) {
                memcpy(g_ac4_udp.ims_profile, u.ims.profile, sizeof(g_ac4_udp.ims_profile));
                g_ac4_udp.ims_profile[sizeof(g_ac4_udp.ims_profile) - 1] = '\0';
                g_ac4_udp.ims_profile_gen++;
            }
            continue;
        }
        if ((size_t)n < sizeof(struct ac4_ctrl_packet))
            continue;
        struct ac4_ctrl_packet_v2 pkt = u.v2;
        if (pkt.magic != AC4_CTRL_MAGIC)
            continue;
        bool is_v2 = (pkt.version == AC4_UDP_VERSION_V2 && (size_t)n >= sizeof(pkt));
        if (!is_v2 && pkt.version != AC4_UDP_VERSION_V1)
            continue;

        bool is_reset = (pkt.flags & AC4_CTRL_FLAG_RESET) != 0;
        if (!is_reset && pkt.seq != 0 && g_ac4_udp.have_ctrl_seq) {
            int32_t diff = (int32_t)(pkt.seq - g_ac4_udp.last_ctrl_seq);
            if (diff <= 0 && diff > -1024)
                continue;
        }
        if (pkt.seq != 0) {
            g_ac4_udp.last_ctrl_seq = pkt.seq;
            g_ac4_udp.have_ctrl_seq = true;
            g_ac4_udp.last_any_seq = pkt.seq;
        }

        if (is_reset) {
            ac4_udp_reset_state_locked();
            g_ac4_udp.ht_recenter_seq++;
            g_ac4_udp.ht_gen++;
        } else {
            g_ac4_udp.yaw = (double)pkt.yaw;
            g_ac4_udp.pitch = (double)pkt.pitch;
            g_ac4_udp.roll = (double)pkt.roll;
            g_ac4_udp.x = (double)pkt.x;
            g_ac4_udp.y = (double)pkt.y;
            g_ac4_udp.z = (double)pkt.z;
            g_ac4_udp.focus = (double)pkt.focus;
            g_ac4_udp.height = (double)pkt.height;
            if (pkt.flags & AC4_CTRL_FLAG_GAINS) {
                if (is_v2) {
                    memcpy(g_ac4_udp.gains, pkt.gains, sizeof(g_ac4_udp.gains));
                } else {
                    memcpy(g_ac4_udp.gains, pkt.gains, 16 * sizeof(float));
                    for (int i = 16; i < AC4_MAX_CHANNELS; i++)
                        g_ac4_udp.gains[i] = 1.0f;
                }
            }
        }
        g_ac4_udp.ctrl_gen++;

        if (pkt.flags & AC4_CTRL_FLAG_AIRPODS) {
            g_ac4_udp.ht_mode = AC4_HEAD_TRACK_AIRPODS;
            g_ac4_udp.ht_mode_set = true;
            g_ac4_udp.ht_gen++;
        } else if (pkt.flags & AC4_CTRL_FLAG_FIXED) {
            g_ac4_udp.ht_mode = AC4_HEAD_TRACK_FIXED;
            g_ac4_udp.ht_mode_set = true;
            g_ac4_udp.ht_gen++;
        } else if (pkt.flags & AC4_CTRL_FLAG_OFF) {
            g_ac4_udp.ht_mode = AC4_HEAD_TRACK_OFF;
            g_ac4_udp.ht_mode_set = true;
            g_ac4_udp.ht_gen++;
        }
        if (pkt.flags & AC4_CTRL_FLAG_RECENTER) {
            g_ac4_udp.ht_recenter_seq++;
            g_ac4_udp.ht_gen++;
        }
        if (pkt.flags & AC4_CTRL_FLAG_GAIN_DB) {
            double gdb = (double)pkt.gain_db;
            if (isfinite(gdb)) {
                if (gdb < -60.0) gdb = -60.0;
                if (gdb > 12.0) gdb = 12.0;
                g_ac4_udp.gain_db = gdb;
                g_ac4_udp.gain_gen++;
            }
        }
    }
}

struct priv {
    struct mp_decoder public;
    Ac4Stream *stream;
    struct mp_aframe *fmt;
    struct mp_aframe_pool *pool;
    int out_channels;
    int samplerate;
    bool binaural;
    bool int24;
    uint32_t profile;
    uint32_t head_track_mode;
    double recenter_sec;
    double base_gain_db;
    double base_yaw;
    double base_pitch;
    double base_roll;
    double rotate_rad_per_sec;
    uint64_t last_rotate_frame;
    bool cli_pose_pending;
    double udp_yaw;
    double udp_pitch;
    double udp_roll;
    double udp_x;
    double udp_y;
    double udp_z;
    double udp_focus;
    double udp_height;
    float udp_gains[AC4_MAX_CHANNELS];
    int ctrl_port;
    int scene_port;
    bool udp_registered;
    uint64_t applied_ctrl_gen;
    uint64_t applied_gain_gen;
    uint64_t applied_ht_gen;
    uint64_t applied_ims_tuning_gen;
    uint64_t applied_ims_mode_gen;
    uint64_t applied_ims_profile_gen;
    uint32_t applied_recenter_seq;
    uint32_t applied_ctrl_seq;
    bool logged_hrtf_fallback;
    uint64_t frames_in;
    uint64_t samples_out;
    uint64_t last_diag_frame;
    uint32_t last_logged_non_finite;
    uint32_t last_logged_concealed;
    double last_pkt_pts;
    bool have_last_pkt_pts;
    double next_pts;
    bool have_pts;
    bool eof;
    bool eof_pending;
    struct mp_frame eof_frame;
};

static float quantize_int24(float v)
{
    if (!isfinite(v))
        return 0.0f;
    if (v > 1.0f) v = 1.0f;
    if (v < -1.0f) v = -1.0f;
    return floorf(v * 8388607.0f + 0.5f) / 8388607.0f;
}

static double ac4_wrap_rad(double a)
{
    const double pi = 3.14159265358979323846;
    const double tau = 6.28318530717958647692;
    if (!isfinite(a))
        return 0.0;
    a = fmod(a + pi, tau);
    if (a < 0.0)
        a += tau;
    return a - pi;
}

static double ac4_clamp_angle(double a, double limit)
{
    if (!isfinite(a))
        return 0.0;
    if (a > limit)
        return limit;
    if (a < -limit)
        return -limit;
    return a;
}

static void poll_and_apply_controls(struct priv *p)
{
    if (!p->stream)
        return;

    bool do_ctrl = false;
    bool do_gain = false;
    bool do_ht = false;
    bool do_ims_tuning = false;
    bool do_ims_mode = false;
    bool do_ims_profile = false;
    uint32_t ht_mode = p->head_track_mode;
    uint32_t recenter_now = 0;
    double gain_db = 0.0;
    float ims_room_mix = 1.0f, ims_direct_mix = 1.0f, ims_room_tilt = 0.0f;
    float ims_room_size = 1.0f, ims_decay = 1.0f, ims_hf_damp = 0.0f, ims_diffusion = -1.0f;
    int32_t ims_predelay = 0;
    uint32_t ims_mode = 1;
    char ims_profile[64] = {0};

    if (p->ctrl_port > 0) {
        ac4_mutex_lock(&g_ac4_udp.lock);
        ac4_udp_drain_controls_locked();
        p->applied_ctrl_seq = g_ac4_udp.last_any_seq;
        if (g_ac4_udp.ctrl_gen != p->applied_ctrl_gen) {
            p->applied_ctrl_gen = g_ac4_udp.ctrl_gen;
            p->udp_yaw = g_ac4_udp.yaw;
            p->udp_pitch = g_ac4_udp.pitch;
            p->udp_roll = g_ac4_udp.roll;
            p->udp_x = g_ac4_udp.x;
            p->udp_y = g_ac4_udp.y;
            p->udp_z = g_ac4_udp.z;
            p->udp_focus = g_ac4_udp.focus;
            p->udp_height = g_ac4_udp.height;
            memcpy(p->udp_gains, g_ac4_udp.gains, sizeof(p->udp_gains));
            do_ctrl = true;
        }
        if (g_ac4_udp.gain_gen != p->applied_gain_gen) {
            p->applied_gain_gen = g_ac4_udp.gain_gen;
            gain_db = g_ac4_udp.gain_db;
            do_gain = true;
        }
        if (g_ac4_udp.ht_gen != p->applied_ht_gen) {
            p->applied_ht_gen = g_ac4_udp.ht_gen;
            if (g_ac4_udp.ht_mode_set) {
                ht_mode = g_ac4_udp.ht_mode;
                p->head_track_mode = ht_mode;
                do_ctrl = true;
            }
            if (g_ac4_udp.ht_recenter_seq != p->applied_recenter_seq) {
                p->applied_recenter_seq = g_ac4_udp.ht_recenter_seq;
                recenter_now = 1;
            }
            do_ht = true;
        }
        if (g_ac4_udp.ims_tuning_gen != p->applied_ims_tuning_gen) {
            p->applied_ims_tuning_gen = g_ac4_udp.ims_tuning_gen;
            ims_room_mix = g_ac4_udp.ims_room_mix;
            ims_direct_mix = g_ac4_udp.ims_direct_mix;
            ims_room_tilt = g_ac4_udp.ims_room_tilt;
            ims_room_size = g_ac4_udp.ims_room_size;
            ims_decay = g_ac4_udp.ims_decay;
            ims_hf_damp = g_ac4_udp.ims_hf_damp;
            ims_diffusion = g_ac4_udp.ims_diffusion;
            ims_predelay = g_ac4_udp.ims_predelay;
            do_ims_tuning = true;
        }
        if (g_ac4_udp.ims_mode_gen != p->applied_ims_mode_gen) {
            p->applied_ims_mode_gen = g_ac4_udp.ims_mode_gen;
            ims_mode = g_ac4_udp.ims_mode;
            do_ims_mode = true;
        }
        if (g_ac4_udp.ims_profile_gen != p->applied_ims_profile_gen) {
            p->applied_ims_profile_gen = g_ac4_udp.ims_profile_gen;
            memcpy(ims_profile, g_ac4_udp.ims_profile, sizeof(ims_profile));
            do_ims_profile = true;
        }
        ac4_mutex_unlock(&g_ac4_udp.lock);
    }

    if (p->cli_pose_pending) {
        p->cli_pose_pending = false;
        p->last_rotate_frame = p->frames_in;
        do_ctrl = true;
    } else if (p->rotate_rad_per_sec != 0.0 && p->frames_in != p->last_rotate_frame) {
        p->last_rotate_frame = p->frames_in;
        do_ctrl = true;
    }

    if (do_ctrl) {
        double rot_yaw = 0.0;
        if (p->rotate_rad_per_sec != 0.0) {
            int32_t buf = ac4_buffered(p->stream);
            uint64_t total_samples = p->samples_out + (buf > 0 ? (uint64_t)buf : 0);
            double sr = (double)(p->samplerate > 0 ? p->samplerate : 48000);
            rot_yaw = p->rotate_rad_per_sec * ((double)total_samples / sr);
        }
        double yaw = ac4_wrap_rad(p->base_yaw + rot_yaw + p->udp_yaw);
        double pitch = ac4_clamp_angle(p->base_pitch + p->udp_pitch, 1.5707963267948966);
        double roll = ac4_clamp_angle(p->base_roll + p->udp_roll, 1.5707963267948966);
        double eff_yaw = (p->head_track_mode == AC4_HEAD_TRACK_OFF) ? 0.0 : yaw;
        double eff_pitch = (p->head_track_mode == AC4_HEAD_TRACK_OFF) ? 0.0 : pitch;
        double eff_roll = (p->head_track_mode == AC4_HEAD_TRACK_OFF) ? 0.0 : roll;
        ac4_set_controls_v2(p->stream, eff_yaw, eff_pitch, eff_roll,
                            p->udp_x, p->udp_y, p->udp_z,
                            p->udp_focus, p->udp_height, p->udp_gains, AC4_MAX_CHANNELS);
    }
    if (do_ht)
        ac4_set_head_tracking(p->stream, ht_mode, p->recenter_sec, recenter_now);
    if (do_gain)
        ac4_set_gain(p->stream, p->base_gain_db + gain_db);
    if (do_ims_profile) {
        char *expanded = (ims_profile[0] && p->public.f)
            ? mp_get_user_path(NULL, p->public.f->global, ims_profile)
            : NULL;
        const char *target = expanded ? expanded : ims_profile;
        if (ac4_set_ims_profile(p->stream, target) != 0) {
            MP_WARN(p->public.f, "ac4 ims udp profile '%s' failed: %s\n",
                    target, ac4_last_error_cstr());
        } else {
            MP_VERBOSE(p->public.f, "ac4 ims udp profile applied (seq=%u): '%s'\n",
                       p->applied_ctrl_seq, target);
        }
        talloc_free(expanded);
    }
    if (do_ims_mode) {
        ac4_set_ims_mode(p->stream, ims_mode != 0 ? 1u : 0u);
        MP_VERBOSE(p->public.f, "ac4 ims udp mode applied (seq=%u): %s\n",
                   p->applied_ctrl_seq, ims_mode != 0 ? "headphones" : "core");
    }
    if (do_ims_tuning) {
        ac4_set_ims_tuning(p->stream, ims_room_mix, ims_direct_mix, ims_room_tilt,
                           ims_room_size, ims_decay, ims_hf_damp, ims_diffusion, ims_predelay);
        MP_VERBOSE(p->public.f,
                   "ac4 ims udp tuning applied (seq=%u): room=%.2f direct=%.2f tilt=%.2f size=%.2f decay=%.2f hf=%.2f diff=%.2f predelay=%d\n",
                   p->applied_ctrl_seq, ims_room_mix, ims_direct_mix, ims_room_tilt,
                   ims_room_size, ims_decay, ims_hf_damp, ims_diffusion, ims_predelay);
    }
}

static void ac4_send_scene_bytes(const uint8_t *buf, int len)
{
    if (len <= 0)
        return;
    ac4_sock_t fd = AC4_INVALID_SOCK;
    ac4_mutex_lock(&g_ac4_udp.lock);
    fd = g_ac4_udp.scene_fd;
    ac4_mutex_unlock(&g_ac4_udp.lock);
    if (fd == AC4_INVALID_SOCK)
        return;
    (void)send(fd, (const char *)buf, len, AC4_UDP_MSG_FLAGS);
}

static void emit_scene_udp(struct mp_filter *f, struct priv *p, double frame_pts)
{
    if (!p->stream)
        return;

    uint8_t buf[AC4_SCENE_V2_EXT_BYTES];
    JocSceneMeta meta;
    memset(&meta, 0, sizeof(meta));
    double pts = (frame_pts != MP_NOPTS_VALUE) ? frame_pts : 0.0;
    int32_t n = ac4_pack_scene(p->stream, pts, p->profile, p->binaural ? 1u : 0u,
                               p->applied_ctrl_seq, buf, sizeof(buf), &meta);
    if (n <= 0)
        return;

    if (meta.hrtf_fallback && !p->logged_hrtf_fallback) {
        p->logged_hrtf_fallback = true;
        MP_WARN(f, "ac4 hrtf fallback active (epoch=%u)\n", meta.scene_epoch);
    }

    if (meta.non_finite_samples > p->last_logged_non_finite ||
        meta.dropped_or_concealed > p->last_logged_concealed)
    {
        p->last_logged_non_finite = meta.non_finite_samples;
        p->last_logged_concealed = meta.dropped_or_concealed;
        MP_WARN(f, "ac4 diag: frame=%llu epoch=%u non_finite=%u concealed=%u seq=%u\n",
                (unsigned long long)meta.frame_id,
                meta.scene_epoch,
                meta.non_finite_samples,
                meta.dropped_or_concealed,
                meta.sequence);
    }

    if (meta.frame_id >= p->last_diag_frame + 128) {
        p->last_diag_frame = meta.frame_id;
        MP_VERBOSE(f, "ac4 scene: frame=%llu epoch=%u confirmed=%u pres=%d sub=%u seq=%u "
                      "obj=%u->%u delay=%u buf=%u samples_out=%llu\n",
                   (unsigned long long)meta.frame_id,
                   meta.scene_epoch,
                   meta.confirmed,
                   meta.presentation_id,
                   meta.substream_id,
                   meta.sequence,
                   meta.source_object_count,
                   meta.visible_object_count,
                   meta.delay_samples,
                   meta.buffered_samples,
                   (unsigned long long)p->samples_out);
    }

    if (p->scene_port <= 0)
        return;

    ac4_send_scene_bytes(buf, (int)n);
}

static void emit_reset_scene_udp(struct priv *p)
{
    if (!p->stream || p->scene_port <= 0)
        return;

    uint8_t buf[AC4_SCENE_V2_EXT_BYTES];
    JocSceneMeta meta;
    memset(&meta, 0, sizeof(meta));
    int32_t n = ac4_pack_reset_scene(p->stream, 0.0, p->profile, p->binaural ? 1u : 0u,
                                     p->applied_ctrl_seq, buf, sizeof(buf), &meta);
    if (n > 0)
        ac4_send_scene_bytes(buf, (int)n);
}

static bool ensure_format(struct mp_filter *f)
{
    struct priv *p = f->priv;
    uint32_t rate = ac4_sample_rate(p->stream);
    if (rate == 0)
        rate = 48000;
    uint32_t ch = ac4_output_channels(p->stream);
    if (ch == 0)
        ch = 2;
    if (ch > MP_NUM_CHANNELS) {
        MP_ERR(f, "ac4 output channels %u exceed mpv limit %d\n",
               ch, MP_NUM_CHANNELS);
        return false;
    }

    if (p->fmt && p->samplerate == (int)rate && p->out_channels == (int)ch)
        return true;

    const char *chmap_str = ac4_chmap_cstr(p->stream);
    struct mp_chmap chmap = {0};
    if (!chmap_str || !chmap_str[0] ||
        !mp_chmap_from_str(&chmap, bstr0(chmap_str)) ||
        chmap.num != (int)ch)
    {
        if (ch <= 8) {
            mp_chmap_from_channels(&chmap, (int)ch);
        } else {
            mp_chmap_set_unknown(&chmap, (int)ch);
        }
    }

    talloc_free(p->fmt);
    p->fmt = mp_aframe_create();
    if (!p->fmt)
        return false;
    mp_aframe_set_format(p->fmt, AF_FORMAT_FLOAT);
    mp_aframe_set_chmap(p->fmt, &chmap);
    mp_aframe_set_rate(p->fmt, (int)rate);
    p->samplerate = (int)rate;
    p->out_channels = (int)ch;
    return true;
}

static bool emit(struct mp_filter *f)
{
    struct priv *p = f->priv;
    if (!p->stream || !mp_pin_in_needs_data(f->ppins[1]))
        return false;
    int32_t avail = ac4_buffered(p->stream);
    if (avail <= 0)
        return false;
    if (!ensure_format(f))
        return false;

    poll_and_apply_controls(p);

    int want = avail < AC4_PULL_BLOCK ? avail : AC4_PULL_BLOCK;
    struct mp_aframe *frame = mp_aframe_new_ref(p->fmt);
    if (!frame)
        return false;
    if (mp_aframe_pool_allocate(p->pool, frame, want) < 0) {
        talloc_free(frame);
        return false;
    }
    uint8_t **data = mp_aframe_get_data_rw(frame);
    if (!data) {
        talloc_free(frame);
        return false;
    }

    int32_t rc = ac4_pull(p->stream, (float *)data[0], (uint32_t)want);
    if (rc < 0) {
        MP_ERR(f, "ac4 pull failed: %s\n", ac4_last_error_cstr());
        talloc_free(frame);
        return false;
    }
    if (rc == 0) {
        talloc_free(frame);
        return false;
    }

    if (p->int24) {
        float *s = (float *)data[0];
        size_t total = (size_t)rc * (size_t)p->out_channels;
        for (size_t i = 0; i < total; i++)
            s[i] = quantize_int24(s[i]);
    }

    double frame_pts = p->have_pts ? p->next_pts : MP_NOPTS_VALUE;
    mp_aframe_set_size(frame, (int)rc);
    mp_aframe_set_pts(frame, frame_pts);
    if (p->have_pts)
        p->next_pts += (double)rc / (double)p->samplerate;
    p->samples_out += (uint64_t)rc;
    mp_pin_in_write(f->ppins[1], MAKE_FRAME(MP_FRAME_AUDIO, frame));
    emit_scene_udp(f, p, frame_pts);
    return true;
}

static void ad_ac4_process(struct mp_filter *f)
{
    struct priv *p = f->priv;
    if (!mp_pin_in_needs_data(f->ppins[1]))
        return;

    if (p->eof_pending) {
        if (emit(f))
            return;
        struct mp_frame eof = p->eof_frame;
        p->eof_pending = false;
        p->eof_frame = MP_NO_FRAME;
        mp_pin_in_write(f->ppins[1], eof);
        return;
    }

    if (p->stream && ac4_buffered(p->stream) > 0) {
        if (emit(f))
            return;
    }

    struct mp_frame in = mp_pin_out_read(f->ppins[0]);
    if (in.type == MP_FRAME_EOF) {
        if (!p->eof && p->stream) {
            p->eof = true;
            ac4_flush(p->stream);
        }
        p->eof_frame = in;
        p->eof_pending = true;
        if (emit(f))
            return;
        struct mp_frame eof = p->eof_frame;
        p->eof_pending = false;
        p->eof_frame = MP_NO_FRAME;
        mp_pin_in_write(f->ppins[1], eof);
        return;
    }
    if (in.type != MP_FRAME_PACKET) {
        if (in.type) {
            MP_ERR(f, "unexpected frame type\n");
            mp_frame_unref(&in);
        }
        return;
    }

    struct demux_packet *pkt = in.data;
    if (pkt->pts != MP_NOPTS_VALUE) {
        if (p->have_last_pkt_pts) {
            double dp = pkt->pts - p->last_pkt_pts;
            if (dp < -0.25 || dp > 1.0) {
                MP_VERBOSE(f, "ac4 pts jump: %.3f -> %.3f (delta=%.3fs)\n",
                           p->last_pkt_pts, pkt->pts, dp);
            }
        }
        p->last_pkt_pts = pkt->pts;
        p->have_last_pkt_pts = true;
        if (!p->have_pts) {
            p->next_pts = pkt->pts;
            p->have_pts = true;
        }
    }
    poll_and_apply_controls(p);
    if (pkt->len > 0) {
        if (ac4_push(p->stream, pkt->buffer, (size_t)pkt->len) != 0)
            MP_ERR(f, "ac4 push failed (%zu bytes): %s\n", pkt->len, ac4_last_error_cstr());
        else
            p->frames_in++;
    }
    mp_frame_unref(&in);

    if (emit(f))
        return;
    mp_filter_internal_mark_progress(f);
}

static void ad_ac4_reset(struct mp_filter *f)
{
    struct priv *p = f->priv;
    p->frames_in = 0;
    p->samples_out = 0;
    p->last_rotate_frame = UINT64_MAX;
    p->cli_pose_pending = (p->base_yaw != 0.0 || p->base_pitch != 0.0 ||
                           p->base_roll != 0.0 || p->rotate_rad_per_sec != 0.0);
    if (p->stream) {
        if (ac4_reset(p->stream) != 0)
            MP_ERR(f, "ac4 reset failed: %s\n", ac4_last_error_cstr());
        ac4_set_head_tracking(p->stream, p->head_track_mode, p->recenter_sec, 0);
        p->applied_ctrl_gen = 0;
        p->applied_gain_gen = 0;
        poll_and_apply_controls(p);
        emit_reset_scene_udp(p);
    }
    p->last_diag_frame = 0;
    p->last_logged_non_finite = 0;
    p->last_logged_concealed = 0;
    p->have_last_pkt_pts = false;
    p->last_pkt_pts = MP_NOPTS_VALUE;
    p->have_pts = false;
    p->next_pts = MP_NOPTS_VALUE;
    p->eof = false;
    p->eof_pending = false;
    mp_frame_unref(&p->eof_frame);
}

static void ad_ac4_destroy(struct mp_filter *f)
{
    struct priv *p = f->priv;
    mp_frame_unref(&p->eof_frame);
    talloc_free(p->fmt);
    p->fmt = NULL;
    if (p->stream) {
        ac4_close(p->stream);
        p->stream = NULL;
    }
    if (p->udp_registered) {
        p->udp_registered = false;
        ac4_udp_release_socket();
    }
}

static const struct mp_filter_info ad_ac4_filter = {
    .name = "ad_ac4",
    .priv_size = sizeof(struct priv),
    .process = ad_ac4_process,
    .reset = ad_ac4_reset,
    .destroy = ad_ac4_destroy,
};

static struct mp_decoder *create(struct mp_filter *parent,
                                 struct mp_codec_params *codec,
                                 const char *decoder)
{
    if (!codec->codec || strcmp(codec->codec, "ac4") != 0)
        return NULL;

    struct mp_filter *da = mp_filter_create(parent, &ad_ac4_filter);
    if (!da)
        return NULL;
    mp_filter_add_pin(da, MP_PIN_IN, "in");
    mp_filter_add_pin(da, MP_PIN_OUT, "out");
    da->log = mp_log_new(da, parent->log, NULL);

    (void)decoder;
    struct priv *p = da->priv;
    struct ad_ac4_params *opts = mp_get_config_group(p, da->global, &ad_ac4_conf);
    const char *layout = (opts->layout && opts->layout[0]) ? opts->layout : "5.1";
    char *hrtf_expanded = (opts->hrtf && opts->hrtf[0])
        ? mp_get_user_path(p, da->global, opts->hrtf)
        : NULL;
    const char *hrtf = hrtf_expanded ? hrtf_expanded : "";
    char *ims_profile_expanded = (opts->ims_profile && opts->ims_profile[0])
        ? mp_get_user_path(p, da->global, opts->ims_profile)
        : NULL;

    uint32_t eff_mode = (uint32_t)opts->output_mode;
    if (eff_mode == AC4_MODE_AUTO)
        eff_mode = opts->binaural ? AC4_MODE_BINAURAL : AC4_MODE_SPEAKER;

    uint32_t profile = 1u;
    if (opts->binaural_mode == 1)
        profile = 0u;
    else if (opts->binaural_mode == 2)
        profile = 2u;

    const uint8_t *extradata = codec->extradata;
    size_t extradata_size = codec->extradata_size > 0 ? (size_t)codec->extradata_size : 0;
    if ((!extradata || extradata_size == 0) && codec->lav_codecpar &&
        codec->lav_codecpar->extradata && codec->lav_codecpar->extradata_size > 0)
    {
        extradata = codec->lav_codecpar->extradata;
        extradata_size = (size_t)codec->lav_codecpar->extradata_size;
    }

    uint32_t init_ht_mode = (uint32_t)opts->head_track_mode;
    if (opts->ctrl_port > 0) {
        ac4_mutex_lock(&g_ac4_udp.lock);
        if (g_ac4_udp.ht_mode_set)
            init_ht_mode = g_ac4_udp.ht_mode;
        ac4_mutex_unlock(&g_ac4_udp.lock);
    }

    const double deg2rad = 3.14159265358979323846 / 180.0;
    p->binaural = (eff_mode == AC4_MODE_BINAURAL);
    p->int24 = opts->int24;
    p->profile = profile;
    p->head_track_mode = init_ht_mode;
    p->recenter_sec = opts->recenter_sec;
    p->base_gain_db = opts->gain_db;
    p->base_yaw = opts->yaw_deg * deg2rad;
    p->base_pitch = opts->pitch_deg * deg2rad;
    p->base_roll = opts->roll_deg * deg2rad;
    p->rotate_rad_per_sec = opts->rotate_dps * deg2rad;
    p->last_rotate_frame = UINT64_MAX;
    p->cli_pose_pending = (p->base_yaw != 0.0 || p->base_pitch != 0.0 ||
                           p->base_roll != 0.0 || p->rotate_rad_per_sec != 0.0);
    p->udp_height = 1.0;
    for (int i = 0; i < AC4_MAX_CHANNELS; i++)
        p->udp_gains[i] = 1.0f;
    p->ctrl_port = opts->ctrl_port;
    p->scene_port = opts->scene_port;
    if (p->ctrl_port > 0 || p->scene_port > 0) {
        ac4_udp_ensure_socket(da, p->ctrl_port, p->scene_port);
        p->udp_registered = true;
    }

    p->stream = ac4_open_v3(extradata,
                            extradata_size,
                            (int32_t)opts->presentation,
                            (int32_t)opts->dialogue_enhancement,
                            (uint32_t)opts->drc_mode,
                            eff_mode,
                            (uint32_t)opts->engine,
                            layout,
                            hrtf,
                            profile,
                            p->head_track_mode,
                            p->recenter_sec,
                            opts->gain_db);
    if (!p->stream) {
        MP_ERR(da, "cannot create ac4_native stream: %s\n", ac4_last_error_cstr());
        talloc_free(da);
        return NULL;
    }

    if (ims_profile_expanded && ims_profile_expanded[0]) {
        if (ac4_set_ims_profile(p->stream, ims_profile_expanded) != 0) {
            MP_WARN(da, "ac4 ims profile '%s' failed: %s\n",
                    ims_profile_expanded, ac4_last_error_cstr());
        }
    }
    if (opts->ims_mode == 1)
        ac4_set_ims_mode(p->stream, 1u);
    else if (opts->ims_mode == 2)
        ac4_set_ims_mode(p->stream, 0u);
    ac4_set_ims_tuning(p->stream,
                       (float)opts->ims_room_mix,
                       (float)opts->ims_direct_mix,
                       (float)opts->ims_room_tilt,
                       (float)opts->ims_room_size,
                       (float)opts->ims_decay,
                       (float)opts->ims_hf_damp,
                       (float)opts->ims_diffusion,
                       (int32_t)opts->ims_predelay);

    p->pool = mp_aframe_pool_create(p);
    p->public.f = da;
    p->next_pts = MP_NOPTS_VALUE;
    p->last_pkt_pts = MP_NOPTS_VALUE;
    p->applied_ht_gen = 0;
    ac4_mutex_lock(&g_ac4_udp.lock);
    if (!g_ac4_udp.ht_mode_set)
        g_ac4_udp.ht_mode = p->head_track_mode;
    p->applied_recenter_seq = g_ac4_udp.ht_recenter_seq;
    ac4_mutex_unlock(&g_ac4_udp.lock);
    poll_and_apply_controls(p);
    if (!ensure_format(da)) {
        talloc_free(da);
        return NULL;
    }

    const char *engine_name = opts->engine == 1 ? "legacy" :
                              (opts->engine == 2 ? "openjoc" : "auto");
    codec->codec_desc = "Dolby AC-4 (ac4_native decoder)";
    MP_VERBOSE(da, "ac4_native v%u: %dHz, %dch, mode=%s, engine=%s, layout=%s, hrtf=%s, ims_profile=%s, pres=%d, extradata=%zu\n",
               ac4_version(), p->samplerate, p->out_channels,
               p->binaural ? "binaural" : "speaker", engine_name, layout,
               hrtf[0] ? hrtf : "default",
               (ims_profile_expanded && ims_profile_expanded[0]) ? ims_profile_expanded : "builtin",
               opts->presentation, extradata_size);
    return &p->public;
}

static void add_decoders(struct mp_decoder_list *list)
{
    mp_add_decoder(list, "ac4", "ac4", "Dolby AC-4 decoder (ac4_native)");
}

const struct mp_decoder_fns ad_ac4 = {
    .create = create,
    .add_decoders = add_decoders,
};