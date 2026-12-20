/**
 * @file pd_link.c
 * @brief COBS + CRC16 autour des trames pd_frame_t (voir pd_link.h).
 */
#include "pd_link.h"

#include <string.h>

uint16_t pd_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* COBS : renvoie la taille encodée (sans délimiteur), 0 si cap insuffisant. */
static size_t cobs_encode(const uint8_t *in, size_t len, uint8_t *out, size_t cap)
{
    size_t code_pos = 0, o = 1;
    uint8_t code = 1;
    if (cap == 0) return 0;
    for (size_t i = 0; i < len; i++) {
        if (in[i] == 0) {
            out[code_pos] = code;
            code_pos = o++;
            code = 1;
        } else {
            if (o >= cap) return 0;
            out[o++] = in[i];
            code++;
            if (code == 0xFF) {
                out[code_pos] = code;
                code_pos = o++;
                code = 1;
            }
        }
        if (o > cap) return 0;
    }
    out[code_pos] = code;
    return o;
}

/* COBS inverse : renvoie la taille décodée, ou (size_t)-1 si le paquet est mal formé. */
static size_t cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t cap)
{
    size_t i = 0, o = 0;
    while (i < len) {
        const uint8_t code = in[i++];
        if (code == 0) return (size_t)-1;
        for (uint8_t k = 1; k < code; k++) {
            if (i >= len || o >= cap) return (size_t)-1;
            out[o++] = in[i++];
        }
        if (code != 0xFF && i < len) {
            if (o >= cap) return (size_t)-1;
            out[o++] = 0;
        }
    }
    return o;
}

size_t pd_link_encode(const pd_frame_t *f, uint8_t *out, size_t cap)
{
    if (f == NULL || f->len > 8u) return 0;
    uint8_t raw[PD_LINK_RAW_MAX];
    size_t n = 0;
    pd_put_u16(&raw[n], f->id); n += 2;
    raw[n++] = f->len;
    memcpy(&raw[n], f->data, f->len); n += f->len;
    pd_put_u16(&raw[n], pd_crc16(raw, n)); n += 2;

    if (cap < 2) return 0;
    const size_t enc = cobs_encode(raw, n, out, cap - 1u);
    if (enc == 0) return 0;
    out[enc] = 0x00;
    return enc + 1u;
}

void pd_link_rx_init(pd_link_rx_t *rx)
{
    memset(rx, 0, sizeof(*rx));
}

bool pd_link_feed(pd_link_rx_t *rx, uint8_t byte, pd_frame_t *out)
{
    if (byte != 0x00) {
        if (rx->n < sizeof(rx->buf)) {
            rx->buf[rx->n++] = byte;
        } else {
            rx->overflow = true;
        }
        return false;
    }

    /* Délimiteur : fin de paquet. */
    const size_t n = rx->n;
    const bool overflow = rx->overflow;
    rx->n = 0;
    rx->overflow = false;
    if (n == 0) return false; /* délimiteurs consécutifs : rien */
    if (overflow) { rx->format_errors++; return false; }

    uint8_t raw[PD_LINK_RAW_MAX + 1];
    const size_t m = cobs_decode(rx->buf, n, raw, sizeof(raw));
    if (m == (size_t)-1 || m < 5u || m > PD_LINK_RAW_MAX) { rx->format_errors++; return false; }
    const uint8_t len = raw[2];
    if (len > 8u || m != (size_t)len + 5u) { rx->format_errors++; return false; }
    if (pd_get_u16(&raw[m - 2]) != pd_crc16(raw, m - 2)) { rx->crc_errors++; return false; }

    memset(out, 0, sizeof(*out));
    out->id = pd_get_u16(raw);
    out->len = len;
    memcpy(out->data, &raw[3], len);
    rx->ok++;
    return true;
}
