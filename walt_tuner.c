/*
 * walt_tuner.c
 *
 * Dynamic performance daemon untuk kernel berbasis QTI WALT.
 * Target: peridot / SM8635 (policy0, policy3, policy7).
 *
 * Fungsi:
 *  - Deteksi beban kerja dari /proc/stat
 *  - Klasifikasi scene: IDLE / UI / GAME / GAME_HEAVY
 *  - Prediksi beban dengan EWMA + sustained counter
 *  - Atur frekuensi CPU + parameter WALT secara dinamis
 *  - Kontrol suhu dengan thermal throttling bertahap
 *  - Overhead rendah: write hanya jika berubah, polling adaptif
 *
 * Compile contoh:
 *   aarch64-linux-android31-clang -O2 -static -o walt_tuner walt_tuner.c
 * atau:
 *   aarch64-linux-gnu-gcc -O2 -static -o walt_tuner walt_tuner.c
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <dirent.h>
#include <ctype.h>
#include <time.h>
#include <errno.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/types.h>

#define LOG_PATH "/data/adb/walt_tuner.log"
#define PID_PATH "/data/adb/walt_tuner.pid"

#define CPUFREQ_BASE "/sys/devices/system/cpu/cpufreq"
#define WALT_BASE    "/proc/sys/walt"

#define CORE_CTL_BIG_MIN   "/sys/devices/system/cpu/cpu3/core_ctl/min_cpus"
#define CORE_CTL_PRIME_MIN "/sys/devices/system/cpu/cpu7/core_ctl/min_cpus"
#define SCHED_BOOST_PATH   WALT_BASE "/sched_boost"
#define CONS_PL_PATH       WALT_BASE "/sched_conservative_pl"

#define NUM_POLICY 3
#define MAX_FREQS  64
#define MAX_THERMAL 8

#define ALPHA_EWMA 0.35f

typedef enum {
    SCENE_IDLE = 0,
    SCENE_UI,
    SCENE_GAME,
    SCENE_HEAVY,
    SCENE_COUNT
} scene_t;

typedef struct {
    int policy_id;

    long freqs[MAX_FREQS];
    int nfreqs;

    long hw_min_freq;
    long hw_max_freq;

    char path_min[256];
    char path_max[256];
    char path_hispeed[256];
    char path_hispeed_load[256];
    char path_pl[256];
    char path_up_rate[256];
    char path_down_rate[256];
    char path_rtg_boost[256];

    long cache_min;
    long cache_max;
    long cache_hispeed;
    long cache_hispeed_load;
    long cache_pl;
    long cache_up_rate;
    long cache_down_rate;
    long cache_rtg_boost;
} policy_t;

typedef struct {
    long min_freq[NUM_POLICY];
    long max_freq[NUM_POLICY];
    long hispeed[NUM_POLICY];
    int hispeed_load[NUM_POLICY];
    int pl[NUM_POLICY];
    long up_rate[NUM_POLICY];
    long down_rate[NUM_POLICY];
    long rtg_boost[NUM_POLICY];
    int big_min_cpus;
    int prime_min_cpus;
} scene_cfg_t;

typedef struct {
    long min_freq[NUM_POLICY];
    long max_freq[NUM_POLICY];
    long hispeed[NUM_POLICY];
    long hispeed_load[NUM_POLICY];
    long pl[NUM_POLICY];
    long up_rate[NUM_POLICY];
    long down_rate[NUM_POLICY];
    long rtg_boost[NUM_POLICY];
    long big_min_cpus;
    long prime_min_cpus;
    long sched_boost;
    long cons_pl;
    int valid;
} saved_cfg_t;

static volatile sig_atomic_t g_stop = 0;
static int g_verbose = 0;

static policy_t g_pol[NUM_POLICY];
static const int g_policy_ids[NUM_POLICY] = {0, 3, 7};

static char g_thermal_paths[MAX_THERMAL][256];
static int g_thermal_count = 0;

static unsigned long long g_prev_busy[8];
static unsigned long long g_prev_total[8];
static double g_ewma[8];
static int g_ewma_init = 0;

static scene_t g_scene = SCENE_UI;

static int g_game_enter_cnt = 0;
static int g_game_exit_cnt = 0;
static int g_heavy_cnt = 0;
static int g_heavy_exit_cnt = 0;
static int g_idle_cnt = 0;

static double g_prev_total_util = 0.0;
static long long g_burst_until_ms = 0;

static int g_thermal_level = 0;
static int g_thermal_cooldown_cnt = 0;

static saved_cfg_t g_saved_cfg;

static FILE *g_logfp = NULL;

static const scene_cfg_t g_scene_cfg[SCENE_COUNT] = {
    [SCENE_IDLE] = {
        .min_freq = {364800, 480000, 480000},
        .max_freq = {1017600, 1286400, 1094400},
        .hispeed = {787200, 940800, 960000},
        .hispeed_load = {90, 90, 90},
        .pl = {1, 1, 1},
        .up_rate = {0, 0, 0},
        .down_rate = {0, 0, 0},
        .rtg_boost = {595200, 768000, 0},
        .big_min_cpus = 2,
        .prime_min_cpus = 0,
    },
    [SCENE_UI] = {
        .min_freq = {595200, 787200, 633600},
        .max_freq = {1593600, 1920000, 1900800},
        .hispeed = {1113600, 1190400, 1459200},
        .hispeed_load = {85, 85, 85},
        .pl = {1, 1, 1},
        .up_rate = {0, 0, 0},
        .down_rate = {0, 0, 0},
        .rtg_boost = {595200, 768000, 0},
        .big_min_cpus = 3,
        .prime_min_cpus = 0,
    },
    [SCENE_GAME] = {
        .min_freq = {595200, 940800, 960000},
        .max_freq = {2016000, 2572800, 2668800},
        .hispeed = {1344000, 1593600, 1900800},
        .hispeed_load = {80, 80, 80},
        .pl = {0, 0, 0},
        .up_rate = {0, 0, 0},
        .down_rate = {10000, 10000, 10000},
        .rtg_boost = {787200, 940800, 0},
        .big_min_cpus = 3,
        .prime_min_cpus = 1,
    },
    [SCENE_HEAVY] = {
        .min_freq = {787200, 1190400, 1209600},
        .max_freq = {2016000, 2707200, 2803200},
        .hispeed = {1478400, 1824000, 2150400},
        .hispeed_load = {80, 80, 80},
        .pl = {0, 0, 0},
        .up_rate = {0, 0, 0},
        .down_rate = {10000, 10000, 10000},
        .rtg_boost = {902400, 1056000, 0},
        .big_min_cpus = 4,
        .prime_min_cpus = 1,
    },
};

static const long g_burst_min_freq[NUM_POLICY] = {
    1113600, 1190400, 1324800
};

static const int g_thermal_pct[5] = {100, 85, 70, 55, 40};
static const int g_thermal_up_thresholds[4] = {45, 50, 55, 60};
#define THERMAL_HYSTERESIS 4
#define THERMAL_COOLDOWN_CYCLES 12

static void log_msg(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);

    if (g_logfp) {
        time_t t = time(NULL);
        struct tm tm;
        localtime_r(&t, &tm);
        char tbuf[32];
        strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M:%S", &tm);
        fprintf(g_logfp, "[%s] ", tbuf);
        vfprintf(g_logfp, fmt, ap);
        fprintf(g_logfp, "\n");
        fflush(g_logfp);
    }

    if (g_verbose) {
        va_end(ap);
        va_start(ap, fmt);
        vfprintf(stderr, fmt, ap);
        fprintf(stderr, "\n");
    }

    va_end(ap);
}

static void sig_handler(int sig) {
    (void)sig;
    g_stop = 1;
}

static long long now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000LL + ts.tv_nsec / 1000000LL;
}

static void sleep_ms(int ms) {
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

static void str_lower(char *s) {
    for (; *s; s++) *s = (char)tolower((unsigned char)*s);
}

static int read_file_str(const char *path, char *buf, size_t len) {
    int fd = open(path, O_RDONLY);
    if (fd < 0) return -1;

    ssize_t n = read(fd, buf, len - 1);
    close(fd);

    if (n < 0) {
        buf[0] = '\0';
        return -1;
    }

    buf[n] = '\0';

    while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r' || buf[n - 1] == ' '))
        buf[--n] = '\0';

    return 0;
}

static int read_file_int(const char *path, long *out) {
    char buf[64];
    if (read_file_str(path, buf, sizeof(buf)) < 0)
        return -1;

    char *end = NULL;
    long v = strtol(buf, &end, 10);
    if (end == buf)
        return -1;

    *out = v;
    return 0;
}

static int write_file_int(const char *path, long val) {
    int fd = open(path, O_WRONLY);
    if (fd < 0)
        return -1;

    char buf[32];
    int n = snprintf(buf, sizeof(buf), "%ld", val);
    ssize_t w = write(fd, buf, (size_t)n);
    close(fd);

    return (w == n) ? 0 : -1;
}

static int write_cached(const char *path, long val, long *cache) {
    if (*cache == val)
        return 0;

    if (write_file_int(path, val) == 0) {
        *cache = val;
        return 1;
    }

    return -1;
}

static long snap_down(const policy_t *p, long target) {
    long best = p->freqs[0];

    for (int i = 0; i < p->nfreqs; i++) {
        if (p->freqs[i] <= target && p->freqs[i] > best)
            best = p->freqs[i];
    }

    return best;
}

static int parse_freq_list(policy_t *p, const char *buf) {
    const char *s = buf;
    p->nfreqs = 0;

    while (*s && p->nfreqs < MAX_FREQS) {
        while (*s && isspace((unsigned char)*s)) s++;
        if (!*s) break;

        char *end = NULL;
        long v = strtol(s, &end, 10);
        if (end == s) break;

        int exists = 0;
        for (int i = 0; i < p->nfreqs; i++) {
            if (p->freqs[i] == v) {
                exists = 1;
                break;
            }
        }

        if (!exists)
            p->freqs[p->nfreqs++] = v;

        s = end;
    }

    if (p->nfreqs < 2)
        return -1;

    for (int i = 0; i < p->nfreqs - 1; i++) {
        for (int j = i + 1; j < p->nfreqs; j++) {
            if (p->freqs[j] < p->freqs[i]) {
                long t = p->freqs[i];
                p->freqs[i] = p->freqs[j];
                p->freqs[j] = t;
            }
        }
    }

    return 0;
}

static int init_policy(policy_t *p, int policy_id) {
    memset(p, 0, sizeof(*p));
    p->policy_id = policy_id;

    snprintf(p->path_min, sizeof(p->path_min),
             CPUFREQ_BASE "/policy%d/scaling_min_freq", policy_id);
    snprintf(p->path_max, sizeof(p->path_max),
             CPUFREQ_BASE "/policy%d/scaling_max_freq", policy_id);
    snprintf(p->path_hispeed, sizeof(p->path_hispeed),
             CPUFREQ_BASE "/policy%d/walt/hispeed_freq", policy_id);
    snprintf(p->path_hispeed_load, sizeof(p->path_hispeed_load),
             CPUFREQ_BASE "/policy%d/walt/hispeed_load", policy_id);
    snprintf(p->path_pl, sizeof(p->path_pl),
             CPUFREQ_BASE "/policy%d/walt/pl", policy_id);
    snprintf(p->path_up_rate, sizeof(p->path_up_rate),
             CPUFREQ_BASE "/policy%d/walt/up_rate_limit_us", policy_id);
    snprintf(p->path_down_rate, sizeof(p->path_down_rate),
             CPUFREQ_BASE "/policy%d/walt/down_rate_limit_us", policy_id);
    snprintf(p->path_rtg_boost, sizeof(p->path_rtg_boost),
             CPUFREQ_BASE "/policy%d/walt/rtg_boost_freq", policy_id);

    char path[256];
    char buf[2048];

    snprintf(path, sizeof(path),
             CPUFREQ_BASE "/policy%d/cpuinfo_min_freq", policy_id);
    if (read_file_int(path, &p->hw_min_freq) < 0)
        p->hw_min_freq = 0;

    snprintf(path, sizeof(path),
             CPUFREQ_BASE "/policy%d/cpuinfo_max_freq", policy_id);
    if (read_file_int(path, &p->hw_max_freq) < 0)
        p->hw_max_freq = 0;

    snprintf(path, sizeof(path),
             CPUFREQ_BASE "/policy%d/scaling_available_frequencies", policy_id);
    if (read_file_str(path, buf, sizeof(buf)) < 0)
        return -1;

    if (parse_freq_list(p, buf) < 0)
        return -1;

    snprintf(path, sizeof(path),
             CPUFREQ_BASE "/policy%d/scaling_boost_frequencies", policy_id);
    if (read_file_str(path, buf, sizeof(buf)) == 0) {
        policy_t tmp;
        memcpy(&tmp, p, sizeof(tmp));
        if (parse_freq_list(&tmp, buf) == 0) {
            for (int i = 0; i < tmp.nfreqs && p->nfreqs < MAX_FREQS; i++) {
                int exists = 0;
                for (int j = 0; j < p->nfreqs; j++) {
                    if (p->freqs[j] == tmp.freqs[i]) {
                        exists = 1;
                        break;
                    }
                }
                if (!exists)
                    p->freqs[p->nfreqs++] = tmp.freqs[i];
            }

            for (int i = 0; i < p->nfreqs - 1; i++) {
                for (int j = i + 1; j < p->nfreqs; j++) {
                    if (p->freqs[j] < p->freqs[i]) {
                        long t = p->freqs[i];
                        p->freqs[i] = p->freqs[j];
                        p->freqs[j] = t;
                    }
                }
            }
        }
    }

    read_file_int(p->path_min, &p->cache_min);
    read_file_int(p->path_max, &p->cache_max);
    read_file_int(p->path_hispeed, &p->cache_hispeed);
    read_file_int(p->path_hispeed_load, &p->cache_hispeed_load);
    read_file_int(p->path_pl, &p->cache_pl);
    read_file_int(p->path_up_rate, &p->cache_up_rate);
    read_file_int(p->path_down_rate, &p->cache_down_rate);
    read_file_int(p->path_rtg_boost, &p->cache_rtg_boost);

    return 0;
}

static void init_thermal(void) {
    DIR *d = opendir("/sys/class/thermal");
    if (!d)
        return;

    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        if (strncmp(e->d_name, "thermal_zone", 12) != 0)
            continue;

        char typepath[300];
        char type[64];

        snprintf(typepath, sizeof(typepath),
                 "/sys/class/thermal/%s/type", e->d_name);

        if (read_file_str(typepath, type, sizeof(type)) < 0)
            continue;

        str_lower(type);

        if (strstr(type, "cpu") || strstr(type, "soc") || strstr(type, "gpu")) {
            char temppath[300];
            snprintf(temppath, sizeof(temppath),
                     "/sys/class/thermal/%s/temp", e->d_name);

            if (access(temppath, R_OK) == 0 && g_thermal_count < MAX_THERMAL) {
                strncpy(g_thermal_paths[g_thermal_count], temppath,
                        sizeof(g_thermal_paths[g_thermal_count]) - 1);
                g_thermal_paths[g_thermal_count][sizeof(g_thermal_paths[g_thermal_count]) - 1] = '\0';
                g_thermal_count++;
            }
        }
    }

    closedir(d);
}

static int read_thermal_temp_c(void) {
    int max_c = -1;

    for (int i = 0; i < g_thermal_count; i++) {
        long v = 0;
        if (read_file_int(g_thermal_paths[i], &v) < 0)
            continue;

        if (v < 1000)
            v *= 1000;

        if (v > 200000)
            continue;

        int c = (int)(v / 1000);
        if (c > max_c)
            max_c = c;
    }

    return max_c;
}

static int read_cpu_util(double out_util[8]) {
    FILE *f = fopen("/proc/stat", "r");
    if (!f)
        return -1;

    char line[512];
    int found = 0;

    while (fgets(line, sizeof(line), f)) {
        if (strncmp(line, "cpu", 3) != 0)
            continue;

        if (line[3] == ' ')
            continue;

        int id = atoi(line + 3);
        if (id < 0 || id >= 8)
            continue;

        unsigned long long user = 0, nice = 0, system = 0, idle = 0;
        unsigned long long iowait = 0, irq = 0, softirq = 0, steal = 0;

        sscanf(line + 4,
               "%llu %llu %llu %llu %llu %llu %llu %llu",
               &user, &nice, &system, &idle,
               &iowait, &irq, &softirq, &steal);

        unsigned long long total =
            user + nice + system + idle + iowait + irq + softirq + steal;
        unsigned long long busy = total - idle - iowait;

        if (g_prev_total[id] != 0 && total > g_prev_total[id]) {
            unsigned long long dt = total - g_prev_total[id];
            unsigned long long db = busy - g_prev_busy[id];
            out_util[id] = (double)db * 100.0 / (double)dt;
            if (out_util[id] < 0.0) out_util[id] = 0.0;
            if (out_util[id] > 100.0) out_util[id] = 100.0;
        } else {
            out_util[id] = 0.0;
        }

        g_prev_busy[id] = busy;
        g_prev_total[id] = total;
        found = 1;
    }

    fclose(f);
    return found ? 0 : -1;
}

static void update_ewma(const double util[8]) {
    if (!g_ewma_init) {
        for (int i = 0; i < 8; i++)
            g_ewma[i] = util[i];
        g_ewma_init = 1;
        return;
    }

    for (int i = 0; i < 8; i++) {
        g_ewma[i] = (ALPHA_EWMA * util[i]) + ((1.0 - ALPHA_EWMA) * g_ewma[i]);
    }
}

static double avg_ewma_range(int start, int end) {
    double sum = 0.0;
    int n = 0;
    for (int i = start; i <= end; i++) {
        sum += g_ewma[i];
        n++;
    }
    return n ? sum / n : 0.0;
}

static void update_scene(double little, double big, double prime, double total) {
    (void)little;

    if (g_scene != SCENE_GAME && g_scene != SCENE_HEAVY) {
        if (big > 50.0 || prime > 45.0)
            g_game_enter_cnt++;
        else
            g_game_enter_cnt = 0;

        if (g_game_enter_cnt >= 6) {
            g_scene = SCENE_GAME;
            g_game_exit_cnt = 0;
            g_heavy_cnt = 0;
            g_heavy_exit_cnt = 0;
            log_msg("scene -> GAME (big=%.1f prime=%.1f total=%.1f)",
                    big, prime, total);
        }
    }

    if (g_scene == SCENE_GAME || g_scene == SCENE_HEAVY) {
        if (big < 22.0 && prime < 18.0 && total < 30.0)
            g_game_exit_cnt++;
        else
            g_game_exit_cnt = 0;

        if (g_game_exit_cnt >= 15) {
            g_scene = (total < 12.0) ? SCENE_IDLE : SCENE_UI;
            g_game_enter_cnt = 0;
            g_heavy_cnt = 0;
            g_heavy_exit_cnt = 0;
            log_msg("scene -> %s (exit game: big=%.1f prime=%.1f total=%.1f)",
                    g_scene == SCENE_IDLE ? "IDLE" : "UI",
                    big, prime, total);
        }
    }

    if (g_scene == SCENE_GAME) {
        if (big > 75.0 || prime > 65.0 || total > 70.0)
            g_heavy_cnt++;
        else
            g_heavy_cnt = 0;

        if (g_heavy_cnt >= 8) {
            g_scene = SCENE_HEAVY;
            g_heavy_exit_cnt = 0;
            log_msg("scene -> GAME_HEAVY (big=%.1f prime=%.1f total=%.1f)",
                    big, prime, total);
        }
    }

    if (g_scene == SCENE_HEAVY) {
        if (big < 60.0 && prime < 50.0)
            g_heavy_exit_cnt++;
        else
            g_heavy_exit_cnt = 0;

        if (g_heavy_exit_cnt >= 10) {
            g_scene = SCENE_GAME;
            log_msg("scene -> GAME (heavy load turun)");
        }
    }

    if (g_scene == SCENE_UI) {
        if (total < 10.0)
            g_idle_cnt++;
        else
            g_idle_cnt = 0;

        if (g_idle_cnt >= 10) {
            g_scene = SCENE_IDLE;
            log_msg("scene -> IDLE (total=%.1f)", total);
        }
    } else if (g_scene == SCENE_IDLE) {
        if (total > 15.0 || g_ewma[0] > 25.0 || g_ewma[1] > 25.0 || g_ewma[2] > 25.0) {
            g_scene = SCENE_UI;
            g_idle_cnt = 0;
            log_msg("scene -> UI (total=%.1f)", total);
        }
    }
}

static void update_thermal_level(int temp_c) {
    if (temp_c < 0)
        return;

    int new_level = 0;

    if (temp_c >= g_thermal_up_thresholds[3])
        new_level = 4;
    else if (temp_c >= g_thermal_up_thresholds[2])
        new_level = 3;
    else if (temp_c >= g_thermal_up_thresholds[1])
        new_level = 2;
    else if (temp_c >= g_thermal_up_thresholds[0])
        new_level = 1;
    else
        new_level = 0;

    if (new_level > g_thermal_level) {
        g_thermal_level = new_level;
        g_thermal_cooldown_cnt = 0;
        log_msg("thermal level naik -> %d (temp=%d C)", g_thermal_level, temp_c);
    } else if (new_level < g_thermal_level) {
        int exit_threshold = g_thermal_up_thresholds[g_thermal_level - 1] - THERMAL_HYSTERESIS;
        if (temp_c <= exit_threshold) {
            g_thermal_cooldown_cnt++;
            if (g_thermal_cooldown_cnt >= THERMAL_COOLDOWN_CYCLES) {
                g_thermal_level--;
                g_thermal_cooldown_cnt = 0;
                log_msg("thermal level turun -> %d (temp=%d C)", g_thermal_level, temp_c);
            }
        } else {
            g_thermal_cooldown_cnt = 0;
        }
    } else {
        g_thermal_cooldown_cnt = 0;
    }
}

static int set_policy_range(policy_t *p, long min_freq, long max_freq) {
    if (min_freq == p->cache_min && max_freq == p->cache_max)
        return 0;

    int changed = 0;

    if (p->cache_max < 0 || max_freq > p->cache_max) {
        if (write_cached(p->path_max, max_freq, &p->cache_max) > 0)
            changed = 1;
    }

    if (write_cached(p->path_min, min_freq, &p->cache_min) > 0)
        changed = 1;

    if (max_freq < p->cache_max) {
        if (write_cached(p->path_max, max_freq, &p->cache_max) > 0)
            changed = 1;
    }

    return changed;
}

static void apply_scene(void) {
    const scene_cfg_t *cfg = &g_scene_cfg[g_scene];
    int pct = g_thermal_pct[g_thermal_level];

    int burst_active = (now_ms() < g_burst_until_ms);

    for (int i = 0; i < NUM_POLICY; i++) {
        policy_t *p = &g_pol[i];

        long target_max = (cfg->max_freq[i] * pct) / 100;
        long target_min = cfg->min_freq[i];

        if (burst_active && g_burst_min_freq[i] > target_min)
            target_min = g_burst_min_freq[i];

        if (target_min < p->hw_min_freq)
            target_min = p->hw_min_freq;

        if (target_max < p->hw_min_freq)
            target_max = p->hw_min_freq;

        if (target_min > target_max)
            target_min = target_max;

        long max_freq = snap_down(p, target_max);
        long min_freq = snap_down(p, target_min);

        if (min_freq > max_freq)
            min_freq = max_freq;

        set_policy_range(p, min_freq, max_freq);

        long hispeed = cfg->hispeed[i];
        if (hispeed > max_freq)
            hispeed = max_freq;
        hispeed = snap_down(p, hispeed);
        write_cached(p->path_hispeed, hispeed, &p->cache_hispeed);

        write_cached(p->path_hispeed_load, cfg->hispeed_load[i],
                     &p->cache_hispeed_load);

        int pl = cfg->pl[i];
        if (g_thermal_level >= 1)
            pl = 1;
        write_cached(p->path_pl, pl, &p->cache_pl);

        write_cached(p->path_up_rate, cfg->up_rate[i], &p->cache_up_rate);
        write_cached(p->path_down_rate, cfg->down_rate[i], &p->cache_down_rate);

        long rtg = cfg->rtg_boost[i];
        if (rtg > max_freq)
            rtg = max_freq;
        rtg = snap_down(p, rtg);
        write_cached(p->path_rtg_boost, rtg, &p->cache_rtg_boost);
    }

    int big_min_cpus = cfg->big_min_cpus;
    int prime_min_cpus = cfg->prime_min_cpus;

    if (g_thermal_level >= 3) {
        if (big_min_cpus > 2)
            big_min_cpus = 2;
        prime_min_cpus = 0;
    }

    static long cache_big_min = -1;
    static long cache_prime_min = -1;

    write_cached(CORE_CTL_BIG_MIN, big_min_cpus, &cache_big_min);
    write_cached(CORE_CTL_PRIME_MIN, prime_min_cpus, &cache_prime_min);
}

static void apply_globals(void) {
    static long cache_boost = -1;
    static long cache_cons_pl = -1;

    write_cached(SCHED_BOOST_PATH, 0, &cache_boost);
    write_cached(CONS_PL_PATH, 1, &cache_cons_pl);
}

static void save_initial_cfg(void) {
    memset(&g_saved_cfg, 0, sizeof(g_saved_cfg));

    for (int i = 0; i < NUM_POLICY; i++) {
        policy_t *p = &g_pol[i];

        g_saved_cfg.min_freq[i] = p->cache_min;
        g_saved_cfg.max_freq[i] = p->cache_max;
        g_saved_cfg.hispeed[i] = p->cache_hispeed;
        g_saved_cfg.hispeed_load[i] = p->cache_hispeed_load;
        g_saved_cfg.pl[i] = p->cache_pl;
        g_saved_cfg.up_rate[i] = p->cache_up_rate;
        g_saved_cfg.down_rate[i] = p->cache_down_rate;
        g_saved_cfg.rtg_boost[i] = p->cache_rtg_boost;
    }

    read_file_int(CORE_CTL_BIG_MIN, &g_saved_cfg.big_min_cpus);
    read_file_int(CORE_CTL_PRIME_MIN, &g_saved_cfg.prime_min_cpus);
    read_file_int(SCHED_BOOST_PATH, &g_saved_cfg.sched_boost);
    read_file_int(CONS_PL_PATH, &g_saved_cfg.cons_pl);

    g_saved_cfg.valid = 1;
}

static void restore_initial_cfg(void) {
    if (!g_saved_cfg.valid)
        return;

    for (int i = 0; i < NUM_POLICY; i++) {
        policy_t *p = &g_pol[i];

        if (g_saved_cfg.max_freq[i] > 0)
            write_file_int(p->path_max, g_saved_cfg.max_freq[i]);
        if (g_saved_cfg.min_freq[i] > 0)
            write_file_int(p->path_min, g_saved_cfg.min_freq[i]);
        if (g_saved_cfg.hispeed[i] > 0)
            write_file_int(p->path_hispeed, g_saved_cfg.hispeed[i]);
        if (g_saved_cfg.hispeed_load[i] > 0)
            write_file_int(p->path_hispeed_load, g_saved_cfg.hispeed_load[i]);
        if (g_saved_cfg.pl[i] >= 0)
            write_file_int(p->path_pl, g_saved_cfg.pl[i]);
        if (g_saved_cfg.up_rate[i] >= 0)
            write_file_int(p->path_up_rate, g_saved_cfg.up_rate[i]);
        if (g_saved_cfg.down_rate[i] >= 0)
            write_file_int(p->path_down_rate, g_saved_cfg.down_rate[i]);
        if (g_saved_cfg.rtg_boost[i] >= 0)
            write_file_int(p->path_rtg_boost, g_saved_cfg.rtg_boost[i]);
    }

    if (g_saved_cfg.big_min_cpus >= 0)
        write_file_int(CORE_CTL_BIG_MIN, g_saved_cfg.big_min_cpus);
    if (g_saved_cfg.prime_min_cpus >= 0)
        write_file_int(CORE_CTL_PRIME_MIN, g_saved_cfg.prime_min_cpus);
    if (g_saved_cfg.sched_boost >= 0)
        write_file_int(SCHED_BOOST_PATH, g_saved_cfg.sched_boost);
    if (g_saved_cfg.cons_pl >= 0)
        write_file_int(CONS_PL_PATH, g_saved_cfg.cons_pl);

    log_msg("konfigurasi awal dikembalikan");
}

static void daemonize(void) {
    pid_t pid = fork();
    if (pid < 0)
        exit(EXIT_FAILURE);
    if (pid > 0)
        exit(EXIT_SUCCESS);

    if (setsid() < 0)
        exit(EXIT_FAILURE);

    pid = fork();
    if (pid < 0)
        exit(EXIT_FAILURE);
    if (pid > 0)
        exit(EXIT_SUCCESS);

    umask(0);
    if (chdir("/") != 0) {
        /* ignore */
    }

    int fd = open(LOG_PATH, O_CREAT | O_WRONLY | O_APPEND, 0644);
    if (fd >= 0) {
        dup2(fd, STDIN_FILENO);
        dup2(fd, STDOUT_FILENO);
        dup2(fd, STDERR_FILENO);
        if (fd > STDERR_FILENO)
            close(fd);
        g_logfp = fdopen(STDERR_FILENO, "a");
    }
}

static void write_pid_file(void) {
    FILE *f = fopen(PID_PATH, "w");
    if (!f)
        return;

    fprintf(f, "%d\n", getpid());
    fclose(f);
}

static void cleanup_pid_file(void) {
    unlink(PID_PATH);
}

static int already_running(void) {
    FILE *f = fopen(PID_PATH, "r");
    if (!f)
        return 0;

    int pid = 0;
    if (fscanf(f, "%d", &pid) != 1)
        pid = 0;
    fclose(f);

    if (pid <= 0)
        return 0;

    if (kill(pid, 0) == 0)
        return 1;

    return 0;
}

static void main_loop(void) {
    double util[8];

    while (!g_stop) {
        if (read_cpu_util(util) == 0) {
            update_ewma(util);

            double little = avg_ewma_range(0, 2);
            double big = avg_ewma_range(3, 6);
            double prime = g_ewma[7];

            double total = 0.0;
            for (int i = 0; i < 8; i++)
                total += g_ewma[i];
            total /= 8.0;

            long long now = now_ms();

            if ((total - g_prev_total_util) > 25.0 && total > 50.0) {
                g_burst_until_ms = now + 900;
            }

            update_scene(little, big, prime, total);

            int temp_c = read_thermal_temp_c();
            update_thermal_level(temp_c);

            apply_scene();
            apply_globals();

            g_prev_total_util = total;

            int interval_ms;
            if (g_scene == SCENE_HEAVY)
                interval_ms = 200;
            else if (g_scene == SCENE_GAME)
                interval_ms = 250;
            else if (g_scene == SCENE_UI)
                interval_ms = 350;
            else
                interval_ms = 1000;

            if (g_thermal_level >= 3 && interval_ms > 300)
                interval_ms = 300;

            sleep_ms(interval_ms);
        } else {
            sleep_ms(1000);
        }
    }
}

static void print_usage(const char *prog) {
    fprintf(stderr,
            "Usage: %s [options]\n"
            "  -d          daemonize\n"
            "  -v          verbose\n"
            "  -h          help\n",
            prog);
}

int main(int argc, char **argv) {
    int opt;
    int do_daemon = 0;

    while ((opt = getopt(argc, argv, "dvh")) != -1) {
        switch (opt) {
            case 'd':
                do_daemon = 1;
                break;
            case 'v':
                g_verbose = 1;
                break;
            case 'h':
                print_usage(argv[0]);
                return 0;
            default:
                print_usage(argv[0]);
                return 1;
        }
    }

    if (geteuid() != 0) {
        fprintf(stderr, "walt_tuner butuh root\n");
        return 1;
    }

    if (already_running()) {
        fprintf(stderr, "walt_tuner sudah berjalan\n");
        return 1;
    }

    if (do_daemon) {
        daemonize();
    } else {
        g_logfp = stderr;
    }

    signal(SIGTERM, sig_handler);
    signal(SIGINT, sig_handler);
    signal(SIGPIPE, SIG_IGN);

    write_pid_file();

    for (int i = 0; i < NUM_POLICY; i++) {
        if (init_policy(&g_pol[i], g_policy_ids[i]) < 0) {
            log_msg("gagal init policy%d", g_policy_ids[i]);
        } else {
            log_msg("policy%d siap, %d freq, hw min=%ld max=%ld",
                    g_policy_ids[i], g_pol[i].nfreqs,
                    g_pol[i].hw_min_freq, g_pol[i].hw_max_freq);
        }
    }

    init_thermal();
    log_msg("thermal sensor dipakai: %d", g_thermal_count);

    save_initial_cfg();
    apply_globals();

    log_msg("walt_tuner started");

    main_loop();

    restore_initial_cfg();
    cleanup_pid_file();

    log_msg("walt_tuner stopped");

    if (g_logfp && g_logfp != stderr)
        fclose(g_logfp);

    return 0;
}
