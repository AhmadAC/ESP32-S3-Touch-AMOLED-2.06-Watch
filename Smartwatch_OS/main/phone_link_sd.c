

// File: Smartwatch_OS/main/phone_link_sd.c
#include "phone_link_sd.h"
#include "sd_card.h"
#include "ui_app.h"
#include "cJSON.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>

static const char *TAG = "PL_SD";

#define PL_TMP_UPLOAD     SD_MOUNT_POINT "/PL_TMP.TMP"
#define PL_WF_JPG         SD_MOUNT_POINT "/WFACE.JPG"
#define PL_WF_PNG         SD_MOUNT_POINT "/WFACE.PNG"
#define PL_BLE_MAX_READ   (512 * 1024)
#define PL_BLE_CHUNK_SZ   180

static SemaphoreHandle_t s_up_mtx = NULL;
static FILE   *s_up_file = NULL;
static char    s_up_target[256];
static uint32_t s_up_expected = 0;
static uint32_t s_up_written = 0;
static bool    s_up_wf = false;
static volatile bool s_get_abort = false;
static volatile uint32_t s_ls_seq = 0;

static void ensure_mtx(void) {
    if (!s_up_mtx) s_up_mtx = xSemaphoreCreateMutex();
}

void pl_url_decode(char *dst, const char *src, size_t max) {
    if (!dst || max == 0) return;
    size_t i = 0;
    while (src && *src && i + 1 < max) {
        if (*src == '%' && isxdigit((unsigned char)src[1]) && isxdigit((unsigned char)src[2])) {
            char hex[3] = { src[1], src[2], '\0' };
            dst[i++] = (char)strtol(hex, NULL, 16);
            src += 3;
        } else if (*src == '+') {
            dst[i++] = ' ';
            src++;
        } else {
            dst[i++] = *src++;
        }
    }
    dst[i] = '\0';
}

bool pl_sd_valid_path(const char *path) {
    if (!path) return false;
    size_t sl = strlen(SD_MOUNT_POINT);
    if (strncmp(path, SD_MOUNT_POINT, sl) != 0) return false;
    if (path[sl] != '\0' && path[sl] != '/') return false;
    if (strstr(path, "..") != NULL) return false;
    return strlen(path) < 250;
}

bool pl_sd_is_watchface_path(const char *path) {
    if (!path) return false;
    return strcasecmp(path, PL_WF_JPG) == 0 || strcasecmp(path, PL_WF_PNG) == 0;
}

bool pl_sd_rm_recursive(const char *path) {
    if (!pl_sd_valid_path(path) || strcmp(path, SD_MOUNT_POINT) == 0) return false;
    if (!sd_card_is_mounted() && !sd_card_mount()) return false;

    struct stat st;
    if (stat(path, &st) != 0) return false;
    if (!S_ISDIR(st.st_mode)) return unlink(path) == 0;

    for (;;) {
        DIR *d = opendir(path);
        if (!d) return false;
        char child[512];
        bool found = false;
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            if (strcmp(e->d_name, ".") == 0 || strcmp(e->d_name, "..") == 0) continue;
            size_t pl = strlen(path), nl = strlen(e->d_name);
            if (pl + 1 + nl < sizeof(child)) {                 // memcpy instead of snprintf: -O2 cannot prove the length check
                memcpy(child, path, pl);
                child[pl] = '/';
                memcpy(child + pl + 1, e->d_name, nl + 1);
                found = true;
            }
            break;
        }
        closedir(d);
        if (!found) return rmdir(path) == 0;
        if (!pl_sd_rm_recursive(child)) return false;
    }
}

bool pl_sd_mkdir(const char *path) {
    if (!pl_sd_valid_path(path) || strcmp(path, SD_MOUNT_POINT) == 0) return false;
    if (!sd_card_is_mounted() && !sd_card_mount()) return false;
    return mkdir(path, 0775) == 0 || errno == EEXIST;
}

bool pl_sd_mv(const char *from, const char *to) {
    if (!pl_sd_valid_path(from) || !pl_sd_valid_path(to)) return false;
    if (strcmp(from, SD_MOUNT_POINT) == 0 || strcmp(to, SD_MOUNT_POINT) == 0) return false;
    if (!sd_card_is_mounted() && !sd_card_mount()) return false;
    return rename(from, to) == 0;
}

bool pl_sd_clear_watchface(void) {
    if (!sd_card_is_mounted() && !sd_card_mount()) return false;
    unlink(PL_WF_JPG);
    unlink(PL_WF_PNG);
    ui_reload_watchface();
    return true;
}

bool pl_sd_up_begin(const char *path, uint32_t expected_size, bool reload_wf) {
    if (!pl_sd_valid_path(path) || strcmp(path, SD_MOUNT_POINT) == 0) return false;
    if (!sd_card_is_mounted() && !sd_card_mount()) {
        ESP_LOGE(TAG, "up_begin: SD card mount failed");
        return false;
    }
    ensure_mtx();
    xSemaphoreTake(s_up_mtx, portMAX_DELAY);
    if (s_up_file) { fclose(s_up_file); s_up_file = NULL; unlink(PL_TMP_UPLOAD); }
    s_up_file = fopen(PL_TMP_UPLOAD, "wb");
    if (!s_up_file) {
        ESP_LOGE(TAG, "fopen(%s) failed: errno=%d", PL_TMP_UPLOAD, errno);
        xSemaphoreGive(s_up_mtx);
        return false;
    }
    setvbuf(s_up_file, NULL, _IOFBF, 4096);
    snprintf(s_up_target, sizeof(s_up_target), "%s", path);
    s_up_expected = expected_size;
    s_up_written = 0;
    s_up_wf = reload_wf || pl_sd_is_watchface_path(path);
    xSemaphoreGive(s_up_mtx);
    return true;
}

bool pl_sd_up_write(uint32_t offset, const uint8_t *data, size_t len) {
    if (!s_up_mtx) return false;
    xSemaphoreTake(s_up_mtx, portMAX_DELAY);
    bool ok = false;
    if (s_up_file && offset == s_up_written && len > 0) {
        ok = (fwrite(data, 1, len, s_up_file) == len);
        if (ok) s_up_written += (uint32_t)len;
    }
    xSemaphoreGive(s_up_mtx);
    return ok;
}

bool pl_sd_up_finish(void) {
    if (!s_up_mtx) return false;
    xSemaphoreTake(s_up_mtx, portMAX_DELAY);
    bool ok = false;
    bool reload = false;
    if (s_up_file) {
        fflush(s_up_file);
        fclose(s_up_file);
        s_up_file = NULL;
        if (s_up_expected == 0 || s_up_written == s_up_expected) {
            unlink(s_up_target);
            if (rename(PL_TMP_UPLOAD, s_up_target) == 0) {
                ok = true;
                reload = s_up_wf;
                if (reload && strcasecmp(s_up_target, PL_WF_JPG) == 0) {
                    unlink(PL_WF_PNG);
                }
            } else {
                ESP_LOGE(TAG, "rename(%s -> %s) failed: errno=%d", PL_TMP_UPLOAD, s_up_target, errno);
            }
        }
        if (!ok) unlink(PL_TMP_UPLOAD);
    }
    s_up_wf = false;
    xSemaphoreGive(s_up_mtx);
    if (ok && reload) ui_reload_watchface();
    return ok;
}

void pl_sd_up_abort(void) {
    if (!s_up_mtx) return;
    xSemaphoreTake(s_up_mtx, portMAX_DELAY);
    if (s_up_file) { fclose(s_up_file); s_up_file = NULL; }
    unlink(PL_TMP_UPLOAD);
    s_up_written = 0;
    s_up_wf = false;
    xSemaphoreGive(s_up_mtx);
}

uint32_t pl_crc32_update(uint32_t crc, const uint8_t *buf, size_t len) {
    uint32_t c = crc ^ 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        c ^= buf[i];
        for (int k = 0; k < 8; k++) c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
    }
    return c ^ 0xFFFFFFFFu;
}

static void send_line(pl_ble_send_fn send_fn, const char *tag, cJSON *obj) {
    char *s = cJSON_PrintUnformatted(obj);
    cJSON_Delete(obj);
    if (!s) return;
    size_t tl = strlen(tag), sl = strlen(s);
    char *line = malloc(tl + sl + 3);
    if (line) {
        memcpy(line, tag, tl);
        line[tl] = ':';
        memcpy(line + tl + 1, s, sl);
        line[tl + 1 + sl] = '\n';
        send_fn((const uint8_t *)line, tl + sl + 2);
        free(line);
    }
    free(s);
}

typedef struct {
    char path[256];
    uint32_t seq;
    pl_ble_send_fn send_fn;
} sd_job_t;

static void sd_ls_task(void *arg) {
    sd_job_t *job = (sd_job_t *)arg;
    bool mounted = sd_card_is_mounted() || sd_card_mount();
    if (!mounted) {
        if (job->seq == s_ls_seq) {
            cJSON *err = cJSON_CreateObject();
            cJSON_AddStringToObject(err, "op", "sd_ls");
            cJSON_AddStringToObject(err, "msg", "SD card not mounted");
            cJSON_AddNumberToObject(err, "seq", job->seq);
            send_line(job->send_fn, "ERR", err);
        }
        free(job);
        vTaskDelete(NULL);
        return;
    }
    DIR *d = opendir(job->path);
    if (!d) {
        if (job->seq == s_ls_seq) {
            cJSON *err = cJSON_CreateObject();
            cJSON_AddStringToObject(err, "op", "sd_ls");
            cJSON_AddStringToObject(err, "msg", "Cannot open directory");
            cJSON_AddNumberToObject(err, "seq", job->seq);
            send_line(job->send_fn, "ERR", err);
        }
        free(job);
        vTaskDelete(NULL);
        return;
    }
    int count = 0;
    bool aborted = false;
    struct dirent *e;
    while ((e = readdir(d)) != NULL && count < 180) {
        if (job->seq != s_ls_seq) { aborted = true; break; }
        if (strcmp(e->d_name, ".") == 0 || strcmp(e->d_name, "..") == 0) continue;
        if (strcasecmp(e->d_name, "PL_TMP.TMP") == 0) continue;
        char full[512];
        if (strlen(job->path) + 1 + strlen(e->d_name) >= sizeof(full)) continue;
        snprintf(full, sizeof(full), "%s/%s", job->path, e->d_name);
        struct stat st;
        bool is_dir = (e->d_type == DT_DIR);
        uint32_t sz = 0;
        if (stat(full, &st) == 0) {
            is_dir = S_ISDIR(st.st_mode);
            sz = is_dir ? 0 : (uint32_t)st.st_size;
        }
        cJSON *item = cJSON_CreateObject();
        cJSON_AddStringToObject(item, "name", e->d_name);
        cJSON_AddBoolToObject(item, "dir", is_dir);
        cJSON_AddNumberToObject(item, "size", sz);
        cJSON_AddNumberToObject(item, "seq", job->seq);
        send_line(job->send_fn, "SDLS", item);
        count++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    closedir(d);

    if (!aborted && job->seq == s_ls_seq) {
        cJSON *end = cJSON_CreateObject();
        cJSON_AddBoolToObject(end, "mounted", true);
        cJSON_AddStringToObject(end, "path", job->path);
        cJSON_AddNumberToObject(end, "count", count);
        cJSON_AddNumberToObject(end, "seq", job->seq);
        send_line(job->send_fn, "SDLSEND", end);
    }
    free(job);
    vTaskDelete(NULL);
}

void pl_sd_ble_list_async(const char *path, uint32_t seq, pl_ble_send_fn send_fn) {
    s_ls_seq = seq;
    sd_job_t *job = malloc(sizeof(sd_job_t));
    if (!job) return;
    snprintf(job->path, sizeof(job->path), "%s", path ? path : SD_MOUNT_POINT);
    job->seq = seq;
    job->send_fn = send_fn;
    if (xTaskCreate(sd_ls_task, "pl_sd_ls", 4096, job, 4, NULL) != pdPASS) free(job);
}

static void sd_rm_task(void *arg) {
    sd_job_t *job = (sd_job_t *)arg;
    bool is_wf = pl_sd_is_watchface_path(job->path);
    bool ok = pl_sd_rm_recursive(job->path);
    if (ok && is_wf) ui_reload_watchface();

    cJSON *res = cJSON_CreateObject();
    cJSON_AddStringToObject(res, "op", "sd_rm");
    if (!ok) cJSON_AddStringToObject(res, "msg", "Delete failed");
    send_line(job->send_fn, ok ? "OK" : "ERR", res);
    free(job);
    vTaskDelete(NULL);
}

void pl_sd_ble_rm_async(const char *path, pl_ble_send_fn send_fn) {
    sd_job_t *job = malloc(sizeof(sd_job_t));
    if (!job) return;
    snprintf(job->path, sizeof(job->path), "%s", path ? path : "");
    job->seq = 0;
    job->send_fn = send_fn;
    if (xTaskCreate(sd_rm_task, "pl_sd_rm", 4096, job, 4, NULL) != pdPASS) free(job);
}

static void sd_get_task(void *arg) {
    sd_job_t *job = (sd_job_t *)arg;
    s_get_abort = false;
    if (!sd_card_is_mounted() && !sd_card_mount()) {
        cJSON *err = cJSON_CreateObject();
        cJSON_AddStringToObject(err, "op", "sd_get");
        cJSON_AddStringToObject(err, "msg", "SD card not mounted");
        send_line(job->send_fn, "ERR", err);
        free(job);
        vTaskDelete(NULL);
        return;
    }

    struct stat st;
    if (stat(job->path, &st) != 0 || S_ISDIR(st.st_mode)) {
        cJSON *err = cJSON_CreateObject();
        cJSON_AddStringToObject(err, "op", "sd_get");
        cJSON_AddStringToObject(err, "msg", "File not found");
        send_line(job->send_fn, "ERR", err);
        free(job);
        vTaskDelete(NULL);
        return;
    }
    if (st.st_size > PL_BLE_MAX_READ) {
        cJSON *err = cJSON_CreateObject();
        cJSON_AddStringToObject(err, "op", "sd_get");
        cJSON_AddStringToObject(err, "msg", "File > 512 KB: use Wi-Fi to download");
        send_line(job->send_fn, "ERR", err);
        free(job);
        vTaskDelete(NULL);
        return;
    }

    FILE *f = fopen(job->path, "rb");
    if (!f) {
        cJSON *err = cJSON_CreateObject();
        cJSON_AddStringToObject(err, "op", "sd_get");
        cJSON_AddStringToObject(err, "msg", "Cannot open file");
        send_line(job->send_fn, "ERR", err);
        free(job);
        vTaskDelete(NULL);
        return;
    }

    uint32_t total = (uint32_t)st.st_size;
    cJSON *hdr = cJSON_CreateObject();
    cJSON_AddNumberToObject(hdr, "size", total);
    cJSON_AddBoolToObject(hdr, "ok", true);
    send_line(job->send_fn, "SDGET", hdr);
    vTaskDelay(pdMS_TO_TICKS(15));

    uint8_t pkt[5 + PL_BLE_CHUNK_SZ];
    uint32_t off = 0, crc = 0;
    while (!s_get_abort && off < total) {
        size_t n = fread(pkt + 5, 1, PL_BLE_CHUNK_SZ, f);
        if (n == 0) break;
        pkt[0] = 0x01;
        pkt[1] = (uint8_t)(off & 0xFF);
        pkt[2] = (uint8_t)((off >> 8) & 0xFF);
        pkt[3] = (uint8_t)((off >> 16) & 0xFF);
        pkt[4] = (uint8_t)((off >> 24) & 0xFF);
        crc = pl_crc32_update(crc, pkt + 5, n);
        job->send_fn(pkt, 5 + n);
        off += (uint32_t)n;
        vTaskDelay(pdMS_TO_TICKS(12));
    }
    fclose(f);

    if (s_get_abort) {
        cJSON *err = cJSON_CreateObject();
        cJSON_AddStringToObject(err, "op", "sd_get");
        cJSON_AddStringToObject(err, "msg", "Cancelled");
        send_line(job->send_fn, "ERR", err);
    } else {
        char crc_hex[12];
        snprintf(crc_hex, sizeof(crc_hex), "%08lx", (unsigned long)crc);
        cJSON *end = cJSON_CreateObject();
        cJSON_AddNumberToObject(end, "size", off);
        cJSON_AddStringToObject(end, "crc", crc_hex);
        send_line(job->send_fn, "SDGETEND", end);
    }
    ESP_LOGI(TAG, "BLE sd_get %s (%u bytes)", job->path, (unsigned)off);
    free(job);
    vTaskDelete(NULL);
}

void pl_sd_ble_get_async(const char *path, pl_ble_send_fn send_fn) {
    sd_job_t *job = malloc(sizeof(sd_job_t));
    if (!job) return;
    snprintf(job->path, sizeof(job->path), "%s", path ? path : "");
    job->seq = 0;
    job->send_fn = send_fn;
    if (xTaskCreate(sd_get_task, "pl_sd_get", 4096, job, 4, NULL) != pdPASS) free(job);
}

void pl_sd_ble_get_abort(void) {
    s_get_abort = true;
}


