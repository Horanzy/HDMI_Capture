#define _POSIX_C_SOURCE 200809L
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <ftd3xx.h>

#define XFER_SIZE   (512 * 1024)
#define KEEP_BYTES  (64 * 1024 * 1024)
#define LINE_BYTES  1616
#define CROP_W      640
#define CROP_H      640
#define MAX_H       2160
#define MAX_W       2560
#define NSLOTS      8

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static inline uint16_t u16le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t u32le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint8_t clamp8(float x) {
    int v = (int)(x + 0.5f);
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

static int save_ppm(const char *path, const uint8_t *rows[CROP_H]) {
    FILE *fp = fopen(path, "wb");
    if (!fp) {
        perror("fopen");
        return -1;
    }
    fprintf(fp, "P6\n%d %d\n255\n", CROP_W, CROP_H);

    uint8_t rgb_line[CROP_W * 3];
    for (int y = 0; y < CROP_H; y++) {
        const uint8_t *pay = rows[y];
        for (int x = 0; x < CROP_W; x += 2) {
            int g = (x / 2) * 5;
            uint64_t v = (uint64_t)pay[g] |
                         ((uint64_t)pay[g + 1] << 8) |
                         ((uint64_t)pay[g + 2] << 16) |
                         ((uint64_t)pay[g + 3] << 24) |
                         ((uint64_t)pay[g + 4] << 32);
            float cb = (float)(v & 0x3FFu);
            float y0 = (float)((v >> 10) & 0x3FFu);
            float y1 = (float)((v >> 20) & 0x3FFu);
            float cr = (float)((v >> 30) & 0x3FFu);

            float cbn = (cb - 512.0f) * (255.0f / 896.0f);
            float crn = (cr - 512.0f) * (255.0f / 896.0f);

            float yf0 = (y0 - 64.0f) * (255.0f / 876.0f);
            rgb_line[x * 3 + 0] = clamp8(yf0 + 1.5748f * crn);
            rgb_line[x * 3 + 1] = clamp8(yf0 - 0.1873f * cbn - 0.4681f * crn);
            rgb_line[x * 3 + 2] = clamp8(yf0 + 1.8556f * cbn);

            float yf1 = (y1 - 64.0f) * (255.0f / 876.0f);
            rgb_line[(x + 1) * 3 + 0] = clamp8(yf1 + 1.5748f * crn);
            rgb_line[(x + 1) * 3 + 1] = clamp8(yf1 - 0.1873f * cbn - 0.4681f * crn);
            rgb_line[(x + 1) * 3 + 2] = clamp8(yf1 + 1.8556f * cbn);
        }
        fwrite(rgb_line, 1, sizeof(rgb_line), fp);
    }
    fclose(fp);
    return 0;
}

static int save_ppm_yuy2(const char *path, const uint8_t **rows, int width, int height) {
    FILE *fp = fopen(path, "wb");
    if (!fp) {
        perror("fopen");
        return -1;
    }
    fprintf(fp, "P6\n%d %d\n255\n", width, height);

    uint8_t *rgb_line = (uint8_t *)malloc((size_t)width * 3);
    if (!rgb_line) {
        fclose(fp);
        return -1;
    }
    for (int y = 0; y < height; y++) {
        const uint8_t *pay = rows[y];
        for (int x = 0; x < width; x += 2) {
            float y0 = (float)pay[x * 2 + 0];
            float cb = (float)pay[x * 2 + 1];
            float y1 = (float)pay[x * 2 + 2];
            float cr = (float)pay[x * 2 + 3];

            float cbn = (cb - 128.0f) * (255.0f / 224.0f);
            float crn = (cr - 128.0f) * (255.0f / 224.0f);

            float yf0 = (y0 - 16.0f) * (255.0f / 219.0f);
            rgb_line[x * 3 + 0] = clamp8(yf0 + 1.5748f * crn);
            rgb_line[x * 3 + 1] = clamp8(yf0 - 0.1873f * cbn - 0.4681f * crn);
            rgb_line[x * 3 + 2] = clamp8(yf0 + 1.8556f * cbn);

            float yf1 = (y1 - 16.0f) * (255.0f / 219.0f);
            rgb_line[(x + 1) * 3 + 0] = clamp8(yf1 + 1.5748f * crn);
            rgb_line[(x + 1) * 3 + 1] = clamp8(yf1 - 0.1873f * cbn - 0.4681f * crn);
            rgb_line[(x + 1) * 3 + 2] = clamp8(yf1 + 1.8556f * cbn);
        }
        fwrite(rgb_line, 1, (size_t)width * 3, fp);
    }
    free(rgb_line);
    fclose(fp);
    return 0;
}

static int run_capture(double secs, const char *out_ppm, int monitor_mode, int crop_en) {
    FT_HANDLE h = NULL;
    FT_STATUS st = FT_Create((PVOID)0, FT_OPEN_BY_INDEX, &h);
    if (st != FT_OK || !h) {
        fprintf(stderr, "FT_Create failed st=%d (is FT601 connected and udev rules installed?)\n", (int)st);
        return 1;
    }
    FT_SetPipeTimeout(h, 0x82, 2000);
    FT_SetPipeTimeout(h, 0x02, 2000);

    /* Ensure normal video mode (BFCP 0x11 = TX_TEST_OFF) and set crop/full mode */
    uint8_t bfcp[16] = {'B', 'F', 'C', 'P', 0x11, 8};
    ULONG sent = 0;
    FT_WritePipe(h, 0x02, bfcp, sizeof(bfcp), &sent, 500);
    bfcp[4] = crop_en ? 0x20 : 0x21;
    FT_WritePipe(h, 0x02, bfcp, sizeof(bfcp), &sent, 500);

    uint8_t *bufs[NSLOTS];
    OVERLAPPED ovs[NSLOTS];
    ULONG got_arr[NSLOTS];
    for (int i = 0; i < NSLOTS; i++) {
        bufs[i] = (uint8_t *)malloc(XFER_SIZE);
        if (!bufs[i]) {
            fprintf(stderr, "malloc failed\n");
            return 1;
        }
        memset(&ovs[i], 0, sizeof(OVERLAPPED));
        got_arr[i] = 0;
        st = FT_InitializeOverlapped(h, &ovs[i]);
        if (st != FT_OK) {
            fprintf(stderr, "FT_InitializeOverlapped(%d) st=%d\n", i, (int)st);
            return 1;
        }
    }

    uint8_t *ring = NULL;
    if (!monitor_mode) {
        ring = (uint8_t *)malloc(KEEP_BYTES);
        if (!ring) {
            fprintf(stderr, "malloc ring failed\n");
            return 1;
        }
    }

    for (int i = 0; i < NSLOTS; i++) {
        st = FT_ReadPipeAsync(h, 0, bufs[i], XFER_SIZE, &got_arr[i], &ovs[i]);
        if (st != FT_OK && st != FT_IO_PENDING) {
            fprintf(stderr, "initial FT_ReadPipeAsync(%d) st=%d\n", i, (int)st);
            return 1;
        }
    }

    uint16_t pages[8] = {0};
    uint8_t page_mask = 0;
    uint16_t last_st = 0;
    uint64_t last_sig = 0;
    int have_sig = 0;
    int hb_lines = 0;
    int drop_events = 0;
    int was_online = -1;

    size_t ring_len = 0;
    size_t tot_bytes = 0, sec_bytes = 0;
    int ncomp = 0, nshort = 0, sec_hb = 0;
    int slot = 0;

    double t0 = now_sec();
    double t_sec = t0;

    while (1) {
        double now = now_sec();
        if (now - t0 >= secs) break;

        ULONG got = 0;
        st = FT_GetOverlappedResult(h, &ovs[slot], &got, TRUE);
        if (st != FT_OK && st != FT_IO_INCOMPLETE && st != FT_TIMEOUT) {
            fprintf(stderr, "FT_GetOverlappedResult(%d) st=%d\n", slot, (int)st);
            break;
        }
        now = now_sec();

        if (got > 0) {
            ncomp++;
            if (got < XFER_SIZE) nshort++;
            tot_bytes += got;
            sec_bytes += got;

            if (monitor_mode) {
                const uint8_t *b = bufs[slot];
                for (ULONG p = 0; p + 16 <= got; p += 16) {
                    if ((b[p + 9] & 0xEF) == 0xC2 && b[p + 10] == 0x51 && b[p + 11] == 0xA5) {
                        last_st = u16le(b + p + 14);
                        break;
                    }
                }
                if (got <= 4096) {
                    for (ULONG p = 0; p + 16 <= got; ) {
                        if ((b[p + 9] & 0xEF) == 0xC2 && b[p + 10] == 0x51 && b[p + 11] == 0xA5) {
                            uint8_t typ = (b[p + 8] >> 5) & 7;
                            uint8_t pg  = (b[p + 8] >> 2) & 7;
                            uint16_t pay = u16le(b + p + 12);
                            uint16_t stw = u16le(b + p + 14);
                            last_st = stw;
                            if (typ == 1) {
                                sec_hb++;
                                pages[pg] = pay;
                                page_mask |= (uint8_t)(1u << pg);
                                if ((page_mask & 0xF5u) == 0xF5u) {
                                    uint8_t gear = (pages[0] >> 9) & 15;
                                    uint8_t soft = (pages[0] >> 14) & 1;
                                    uint16_t cur = pages[2];
                                    uint8_t r98  = (pages[4] >> 8) & 0xFF;
                                    uint8_t e5   = (pages[4] >> 5) & 7;
                                    uint8_t fsm  = pages[5] >> 8;
                                    uint8_t crop = (fsm >> 7) & 1;
                                    uint8_t det  = (fsm >> 6) & 1;
                                    uint8_t dim  = (fsm >> 2) & 1;
                                    uint8_t r16  = pages[6] >> 8;
                                    uint8_t r17  = pages[6] & 0xFF;
                                    uint8_t mst  = (pages[7] >> 12) & 15;
                                    uint8_t sen  = (pages[7] >> 3) & 1;
                                    uint8_t stab = (pages[7] >> 2) & 1;
                                    uint8_t htot = (pages[7] >> 1) & 1;

                                    int is_online = (mst == 8);
                                    if (was_online == 1 && !is_online) drop_events++;
                                    was_online = is_online;

                                    uint64_t sig = ((uint64_t)(stw & 0xFFFEu) << 48) |
                                                   ((uint64_t)mst << 44) |
                                                   ((uint64_t)gear << 40) |
                                                   ((uint64_t)dim << 39) |
                                                   ((uint64_t)stab << 38) |
                                                   ((uint64_t)htot << 37) |
                                                   ((uint64_t)e5 << 32) |
                                                   ((uint64_t)r16 << 16) |
                                                   ((uint64_t)r17 << 8) |
                                                   ((uint64_t)r98);
                                    if (!have_sig || sig != last_sig) {
                                        last_sig = sig;
                                        have_sig = 1;
                                        if (hb_lines < 150) {
                                            printf("[HB %5.2fs] st=0x%04X mst=%u gear=%2u soft=%u det=%u crop=%u dim=%u stab=%u htot=%u sen=%u r16=0x%02X r17=0x%02X r98=0x%02X e5=%u cur=0x%04X\n",
                                                   now - t0, stw, mst, gear, soft, det, crop, dim, stab, htot, sen,
                                                   r16, r17, r98, e5, cur);
                                            hb_lines++;
                                        }
                                    }
                                }
                            }
                            p += 16;
                        } else {
                            p += 4;
                        }
                    }
                }
            } else {
                if (ring_len + got > KEEP_BYTES) {
                    ring_len = 0;
                }
                memcpy(ring + ring_len, bufs[slot], got);
                ring_len += got;
            }
        }

        if (monitor_mode && (now - t_sec >= 1.0)) {
            double sdt = now - t_sec;
            printf("[t=%5.1fs] %6.2f MB/s  st=0x%04X  hb_pkts=%d\n",
                   now - t0, sec_bytes / sdt / 1e6, last_st, sec_hb);
            fflush(stdout);
            sec_bytes = 0;
            sec_hb = 0;
            t_sec = now;
        }

        got_arr[slot] = 0;
        st = FT_ReadPipeAsync(h, 0, bufs[slot], XFER_SIZE, &got_arr[slot], &ovs[slot]);
        if (st != FT_OK && st != FT_IO_PENDING) {
            fprintf(stderr, "requeue FT_ReadPipeAsync(%d) st=%d\n", slot, (int)st);
            break;
        }
        slot = (slot + 1) % NSLOTS;
    }
    double dt = now_sec() - t0;

    FT_AbortPipe(h, 0x82);
    for (int i = 0; i < NSLOTS; i++) {
        FT_ReleaseOverlapped(h, &ovs[i]);
        free(bufs[i]);
    }
    FT_Close(h);

    if (monitor_mode) {
        printf("[SUMMARY] avg=%.2f MB/s (%.3f GB in %.2fs), drop_events=%d, hb_lines=%d\n",
               tot_bytes / dt / 1e6, tot_bytes / 1e9, dt, drop_events, hb_lines);
        return 0;
    }

    printf("[RX] %.2f MB/s (%zu B in %.2fs), comp=%d, short=%d (%.1f%%)\n",
           tot_bytes / dt / 1e6, tot_bytes, dt, ncomp, nshort,
           nshort * 100.0 / (ncomp ? ncomp : 1));

    const uint8_t **rows = (const uint8_t **)calloc(MAX_H, sizeof(uint8_t *));
    const uint8_t **best_rows = (const uint8_t **)calloc(MAX_H, sizeof(uint8_t *));
    if (!rows || !best_rows) {
        fprintf(stderr, "calloc rows failed\n");
        free(rows); free(best_rows); free(ring);
        return 1;
    }

    uint32_t cur_f = 0, last_complete_f = 0;
    uint8_t cur_fmt = 5, best_fmt = 5;
    int cur_w = CROP_W, cur_h = CROP_H, best_w = CROP_W, best_h = CROP_H;
    int cur_lines = 0, complete_frames = 0;
    uint16_t first_drop = 0, last_drop = 0, last_status = 0;
    int have_drop = 0;
    for (size_t p = 0; p + 16 <= ring_len; ) {
        if ((ring[p + 9] & 0xEF) == 0xC2 && ring[p + 10] == 0x51 && ring[p + 11] == 0xA5) {
            uint8_t typ = (ring[p + 8] >> 5) & 7;
            uint8_t fmt = (ring[p + 8] >> 2) & 7;
            uint8_t eolf = ring[p + 8] & 1;
            uint16_t drop = u16le(ring + p + 12);
            last_status = u16le(ring + p + 14);
            if (typ == 0) {
                int w = 0, exp_h = 0;
                size_t line_bytes = 0;
                if (fmt == 5) {
                    w = CROP_W; exp_h = CROP_H; line_bytes = LINE_BYTES;
                } else if (fmt == 6) {
                    w = (int)u16le(ring + p + 6);
                    if (w < 160 || w > MAX_W || (w & 7)) { p += 4; continue; }
                    exp_h = 0;
                    line_bytes = (size_t)(16 + w * 2);
                } else {
                    p += 16;
                    continue;
                }
                if (p + line_bytes > ring_len) break;
                int next_ok = (p + line_bytes + 16 > ring_len) ||
                              ((ring[p + line_bytes + 9] & 0xEF) == 0xC2 &&
                               ring[p + line_bytes + 10] == 0x51 &&
                               ring[p + line_bytes + 11] == 0xA5);
                if (!next_ok) {
                    p += 4;
                    continue;
                }
                if (!have_drop) { first_drop = drop; have_drop = 1; }
                last_drop = drop;
                uint32_t f = u32le(ring + p);
                uint16_t l = u16le(ring + p + 4);
                if (f != cur_f || fmt != cur_fmt || w != cur_w) {
                    if (cur_h > 0 && cur_lines == cur_h) {
                        complete_frames++;
                        last_complete_f = cur_f;
                        best_fmt = cur_fmt; best_w = cur_w; best_h = cur_h;
                        memcpy(best_rows, rows, (size_t)cur_h * sizeof(uint8_t *));
                    }
                    memset(rows, 0, MAX_H * sizeof(uint8_t *));
                    cur_f = f; cur_fmt = fmt; cur_w = w; cur_h = exp_h;
                    cur_lines = 0;
                }
                if (fmt == 6 && eolf) cur_h = (int)l + 1;
                if (l < MAX_H) {
                    if (!rows[l]) cur_lines++;
                    rows[l] = ring + p + 16;
                }
                p += line_bytes;
            } else {
                p += 16;
            }
        } else {
            p += 4;
        }
    }
    if (cur_h > 0 && cur_lines == cur_h) {
        complete_frames++;
        last_complete_f = cur_f;
        best_fmt = cur_fmt; best_w = cur_w; best_h = cur_h;
        memcpy(best_rows, rows, (size_t)cur_h * sizeof(uint8_t *));
    }

    printf("  complete_frames=%d (%dx%d fmt=%u last_f=%u), drop_cnt=%u->%u, status=0x%04X\n",
           complete_frames, best_w, best_h, best_fmt, last_complete_f, first_drop, last_drop, last_status);

    if (out_ppm && complete_frames > 0) {
        int rc = (best_fmt == 5) ? save_ppm(out_ppm, best_rows)
                                 : save_ppm_yuy2(out_ppm, best_rows, best_w, best_h);
        if (rc == 0) {
            printf("  saved %s\n", out_ppm);
        }
    }
    free(rows);
    free(best_rows);
    free(ring);
    return (complete_frames > 0) ? 0 : 2;
}

static void print_usage(const char *prog) {
    printf("Usage:\n"
           "  %s [--secs N] [--out frame.ppm] [--full]   Capture N seconds (default 5; --full = 8-bit full frame)\n"
           "  %s --monitor [N] [--full]                  Print per-second throughput and heartbeat transitions\n",
           prog, prog);
}

int main(int argc, char **argv) {
    double secs = 5.0;
    const char *out_ppm = "frame_jetson.ppm";
    int monitor_mode = 0;
    int crop_en = 1;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--monitor") == 0) {
            monitor_mode = 1;
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                secs = atof(argv[++i]);
            } else {
                secs = 60.0;
            }
        } else if (strcmp(argv[i], "--secs") == 0 && i + 1 < argc) {
            secs = atof(argv[++i]);
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_ppm = argv[++i];
        } else if (strcmp(argv[i], "--full") == 0) {
            crop_en = 0;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            print_usage(argv[0]);
            return 1;
        }
    }

    return run_capture(secs, out_ppm, monitor_mode, crop_en);
}
