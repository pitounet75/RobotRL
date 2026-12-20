/**
 * @file pd_link.h
 * @brief Transport des trames pd_frame_t sur un flux d'octets (USB CDC, UART).
 *
 * Paquet avant encodage : id u16 LE | len u8 | data[len] | crc16 u16 LE
 *   (CRC-16/CCITT-FALSE : poly 0x1021, init 0xFFFF, sur id..data)
 * Encodé en COBS puis terminé par un octet 0x00 : un 0x00 marque toujours une fin de paquet,
 * donc le récepteur se resynchronise tout seul après des octets perdus ou parasites.
 */
#ifndef PD_LINK_H
#define PD_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "pd_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PD_LINK_RAW_MAX     (2u + 1u + 8u + 2u)        /* 13 octets */
#define PD_LINK_ENCODED_MAX (PD_LINK_RAW_MAX + 2u + 1u) /* COBS (+1 par 254) + délimiteur */

uint16_t pd_crc16(const uint8_t *data, size_t len);

/** Encode une trame. Renvoie le nombre d'octets écrits (délimiteur compris), 0 si cap trop petit. */
size_t pd_link_encode(const pd_frame_t *f, uint8_t *out, size_t cap);

typedef struct {
    uint8_t  buf[PD_LINK_ENCODED_MAX];
    size_t   n;
    bool     overflow;
    uint32_t ok, crc_errors, format_errors;
} pd_link_rx_t;

void pd_link_rx_init(pd_link_rx_t *rx);

/** Ajoute un octet reçu. Renvoie true (et remplit *out) quand une trame valide est complète. */
bool pd_link_feed(pd_link_rx_t *rx, uint8_t byte, pd_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif /* PD_LINK_H */
