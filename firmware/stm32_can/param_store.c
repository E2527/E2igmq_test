#include "param_store.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

int param_store_keeps(const param_entry_t *e)
{
    return e->set != NULL && e->id < PARAM_ID_ANGLE;
}

uint32_t param_store_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t float_bits(float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

/* 保存する値を (番号, 値) の並びにする。数を返す */
static uint32_t pack_values(const param_table_t *t, uint8_t *out)
{
    uint32_t n = 0;
    for (uint8_t i = 0; t != NULL && i < t->count && n < PARAM_STORE_MAX; i++) {
        const param_entry_t *e = &t->entries[i];
        if (param_store_keeps(e)) {
            put32(&out[n * 8u], e->id);
            put32(&out[n * 8u + 4u], float_bits(e->get(t->ctx)));
            n++;
        }
    }
    return n;
}

uint32_t param_store_values_crc(const param_table_t *table)
{
    uint8_t values[PARAM_STORE_MAX * 8u];
    uint32_t n = pack_values(table, values);
    return param_store_crc32(values, n * 8u);
}

uint32_t param_store_pack(const param_table_t *table, uint32_t defaults_crc, uint8_t *buf,
                          uint32_t size)
{
    if (size < PARAM_STORE_BYTES) {
        return 0;
    }
    uint32_t n = pack_values(table, &buf[12]);
    put32(&buf[0], PARAM_STORE_MAGIC);
    put32(&buf[4], defaults_crc);
    put32(&buf[8], n);
    uint32_t len = 12u + n * 8u;
    put32(&buf[len], param_store_crc32(buf, len));
    return len + 4u;
}

static const param_entry_t *find(const param_table_t *t, uint32_t id)
{
    for (uint8_t i = 0; i < t->count; i++) {
        if (t->entries[i].id == id) {
            return &t->entries[i];
        }
    }
    return NULL;
}

int param_store_load(const param_table_t *table, uint32_t defaults_crc, const uint8_t *buf,
                     uint32_t size)
{
    if (table == NULL || buf == NULL || size < 16u || get32(&buf[0]) != PARAM_STORE_MAGIC) {
        return PARAM_STORE_EMPTY;
    }
    uint32_t n = get32(&buf[8]);
    uint32_t len = 12u + n * 8u;
    if (n > PARAM_STORE_MAX || len + 4u > size || get32(&buf[len]) != param_store_crc32(buf, len)) {
        return PARAM_STORE_EMPTY;
    }
    if (get32(&buf[4]) != defaults_crc) {
        return PARAM_STORE_STALE;
    }
    int used = 0;
    for (uint32_t i = 0; i < n; i++) {
        const param_entry_t *e = find(table, get32(&buf[12u + i * 8u]));
        uint32_t bits = get32(&buf[16u + i * 8u]);
        float value;
        memcpy(&value, &bits, sizeof(value));
        if (e != NULL && param_store_keeps(e) && isfinite(value) && value >= e->min
            && value <= e->max) {
            e->set(table->ctx, value);
            used++;
        }
    }
    return used;
}
