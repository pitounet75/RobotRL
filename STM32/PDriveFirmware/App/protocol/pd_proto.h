/**
 * @file pd_proto.h
 * @brief Protocole de commande de la carte PDrive (CAN et USB), inspiré d'ODrive « CAN Simple ».
 *
 * Spécification : STM32/PDriveFirmware/docs/CAN_PROTOCOL.md
 *
 * Code portable (aucune dépendance HAL) : l'application fournit un pd_backend_t
 * (envoi d'une trame, application des consignes, état des axes) et appelle
 *   - pd_proto_handle_rx() pour chaque trame reçue (CAN ou USB) ;
 *   - pd_proto_poll() périodiquement (≥ 1 kHz conseillé) pour les messages cycliques et le watchdog.
 * Les deux fonctions s'appellent depuis la même tâche (pas de verrou interne).
 */
#ifndef PD_PROTO_H
#define PD_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ identifiants */

#define PD_PROTO_VERSION    2u /* 2 : commandes renumérotées par section */

#define PD_NODE_BITS        6u
#define PD_CMD_BITS         5u
#define PD_NODE_MAX         0x3Fu
#define PD_CMD_MASK         0x1Fu
#define PD_NUM_AXES         2u
#define PD_NODES_PER_BOARD  3u  /* base = système, base+1 = axe 0, base+2 = axe 1 */
#define PD_BASE_NODE_MIN    1u /* 0 interdit : l'identifiant 0x000 est le NMT CANopen */
#define PD_BASE_NODE_MAX    (PD_NODE_MAX - PD_NODES_PER_BOARD + 1u)
#define PD_DEFAULT_BASE_NODE 0x10u

#define PD_CAN_ID(node, cmd) \
    ((uint16_t)((((unsigned)(node) & PD_NODE_MAX) << PD_CMD_BITS) | ((unsigned)(cmd) & PD_CMD_MASK)))
#define PD_CAN_NODE(id) ((uint8_t)(((id) >> PD_CMD_BITS) & PD_NODE_MAX))
#define PD_CAN_CMD(id)  ((uint8_t)((id) & PD_CMD_MASK))

/** Clé exigée par les commandes destructrices (sauvegarde, redémarrage) : octets 'P','D','R','V'. */
#define PD_KEY 0x56524450u

/** Trame CAN classique (identifiant standard 11 bits). Sur USB, même contenu. */
typedef struct {
    uint16_t id;
    uint8_t  len;
    uint8_t  data[8];
} pd_frame_t;

/* Numéros de commande : même organisation sur les trois nœuds, par urgence (petit identifiant = prioritaire)
 *   0x00–0x07 sécurité et état · 0x08–0x0F consignes · 0x10–0x17 mesures · 0x18–0x1F réglages et maintenance */

/** Commandes des nœuds d'axe (formats repris de CAN Simple). */
typedef enum {
    /* sécurité et état */
    PD_AX_ESTOP             = 0x00, /* rx : vide */
    PD_AX_CLEAR_ERRORS      = 0x01, /* rx : vide */
    PD_AX_SET_STATE         = 0x02, /* rx : state u32 */
    PD_AX_HEARTBEAT         = 0x03, /* tx : error u32, state u8, control_mode u8, flags u8, seq u8 */
    PD_AX_ERROR             = 0x04, /* tx : active_errors u32, disarm_reason u32 */
    /* consignes */
    PD_AX_SET_INPUT_TORQUE  = 0x08, /* rx : torque f32 [N·m] */
    PD_AX_SET_INPUT_VEL     = 0x09, /* rx : vel f32 [tr/s], torque_ff f32 [N·m] */
    PD_AX_SET_INPUT_POS     = 0x0A, /* rx : pos f32 [tr], vel_ff i16 [1e-3 tr/s], torque_ff i16 [1e-3 N·m] */
    PD_AX_SET_CONTROLLER_MODE = 0x0B, /* rx : control_mode u32, input_mode u32 */
    /* mesures */
    PD_AX_ENCODER_ESTIMATES = 0x10, /* tx : pos f32 [tr], vel f32 [tr/s] */
    PD_AX_IQ                = 0x11, /* tx : iq_setpoint f32 [A], iq_measured f32 [A] */
    /* réglages */
    PD_AX_SET_LIMITS        = 0x18, /* rx : vel_limit f32 [tr/s], current_limit f32 [A] */
    PD_AX_SET_VEL_GAINS     = 0x19, /* rx : vel_gain f32, vel_integrator_gain f32 */
    PD_AX_SET_POS_GAIN      = 0x1A, /* rx : pos_gain f32 */
} pd_axis_cmd_t;

/** Commandes du nœud système (propres à PDrive). */
typedef enum {
    /* sécurité et état */
    PD_SYS_ESTOP        = 0x00, /* rx : vide — arrêt des deux axes */
    PD_SYS_CLEAR_ERRORS = 0x01, /* rx : vide — tous les axes */
    PD_SYS_HEARTBEAT    = 0x03, /* tx : board_error u32, board_state u8, axis0_state u8, axis1_state u8, seq u8 */
    PD_SYS_ERROR        = 0x04, /* tx : board_errors u32, last_disarm_reason u32 */
    PD_SYS_VERSION      = 0x05, /* tx : proto u8, hw u8, fw_major u8, fw_minor u8, fw_patch u8, git_hash 24 bits */
    /* consignes */
    PD_SYS_SET_TORQUE_BOTH = 0x08, /* rx : torque0 f32, torque1 f32 [N·m] */
    PD_SYS_SET_VEL_BOTH = 0x09, /* rx : vel0 f32, vel1 f32 [tr/s] */
    /* mesures */
    PD_SYS_BUS          = 0x10, /* tx : vbus f32 [V], ibus f32 [A] */
    PD_SYS_WHEEL_VEL    = 0x11, /* tx : vel0 f32, vel1 f32 [tr/s] */
    PD_SYS_WHEEL_POS    = 0x12, /* tx : pos0 f32, pos1 f32 [tr] */
    /* 0x13–0x17 : réservés (IMU, équilibrage) */
    /* réglages et maintenance */
    PD_SYS_PARAM_ACCESS = 0x18, /* rx : opcode u8, param_id u16, type u8, value[4] */
    PD_SYS_PARAM_REPLY  = 0x19, /* tx : status u8, param_id u16, type u8, value[4] */
    PD_SYS_STORAGE      = 0x1A, /* rx : op u8, 3 octets nuls, key u32 */
    PD_SYS_STORAGE_RESULT = 0x1B, /* tx : op u8, status u8 */
    PD_SYS_REBOOT       = 0x1C, /* rx : action u8, 3 octets nuls, key u32 */
    /* 0x1D–0x1F : réservés (transfert de blocs : poids du réseau) */
} pd_sys_cmd_t;

/** États d'axe (valeurs d'ODrive). */
typedef enum {
    PD_STATE_UNDEFINED          = 0,
    PD_STATE_IDLE               = 1,
    PD_STATE_FULL_CALIBRATION   = 3,
    PD_STATE_MOTOR_CALIBRATION  = 4,
    PD_STATE_ENCODER_OFFSET_CAL = 7,
    PD_STATE_CLOSED_LOOP        = 8,
} pd_axis_state_t;

typedef enum {
    PD_CTRL_VOLTAGE  = 0,
    PD_CTRL_TORQUE   = 1,
    PD_CTRL_VELOCITY = 2,
    PD_CTRL_POSITION = 3,
} pd_control_mode_t;

typedef enum {
    PD_INPUT_INACTIVE    = 0,
    PD_INPUT_PASSTHROUGH = 1,
    PD_INPUT_VEL_RAMP    = 2,
} pd_input_mode_t;

typedef enum {
    PD_STORAGE_SAVE  = 1,
    PD_STORAGE_ERASE = 2, /* revient aux valeurs par défaut */
} pd_storage_op_t;

typedef enum {
    PD_REBOOT_NORMAL = 0,
    PD_REBOOT_DFU    = 1, /* bootloader USB DFU */
} pd_reboot_action_t;

/** Codes de retour (paramètres, stockage, changements d'état). */
typedef enum {
    PD_OK           = 0,
    PD_E_UNKNOWN_ID = 1,
    PD_E_READ_ONLY  = 2,
    PD_E_RANGE      = 3,
    PD_E_TYPE       = 4,
    PD_E_BUSY       = 5, /* refusé : moteur armé */
    PD_E_OPCODE     = 6,
    PD_E_KEY        = 7,
    PD_E_FAILED     = 8,
    PD_E_UNSUPPORTED = 9,
} pd_status_t;

/* ------------------------------------------------------------------ paramètres */

typedef enum { PD_T_U32 = 0, PD_T_I32 = 1, PD_T_F32 = 2, PD_T_BOOL = 3 } pd_type_t;

enum {
    PD_PARAM_OP_READ  = 0,
    PD_PARAM_OP_WRITE = 1,
};

/* Drapeaux d'un paramètre */
#define PD_PF_RO            0x01u /* lecture seule */
#define PD_PF_PERSIST       0x02u /* sauvegardé en flash (information pour l'application) */
#define PD_PF_DISARMED_ONLY 0x04u /* écriture refusée si un axe est en boucle fermée */

typedef struct {
    uint16_t    id;
    uint8_t     type;  /* pd_type_t ; PD_T_BOOL pointe sur un bool */
    uint8_t     flags;
    void       *ptr;   /* uint32_t*, int32_t*, float* ou bool* */
    double      min;   /* bornes inclusives (ignorées pour PD_T_BOOL) */
    double      max;
    const char *name;
} pd_param_t;

/* ------------------------------------------------------------------ messages cycliques */

typedef enum {
    PD_CYC_SYS_HEARTBEAT = 0,
    PD_CYC_AXIS_HEARTBEAT, /* les deux axes */
    PD_CYC_ENCODER,        /* les deux axes */
    PD_CYC_IQ,             /* les deux axes */
    PD_CYC_BUS,
    PD_CYC_WHEEL_VEL,
    PD_CYC_COUNT
} pd_cyclic_t;

typedef struct {
    uint8_t  hw_rev;
    uint8_t  fw_major, fw_minor, fw_patch;
    uint32_t git_hash; /* 24 bits de poids faible utilisés */
} pd_version_t;

typedef struct {
    uint32_t base_node;               /* 0..PD_BASE_NODE_MAX */
    uint32_t period_ms[PD_CYC_COUNT]; /* 0 = désactivé */
    uint32_t cmd_timeout_ms;          /* watchdog des consignes, 0 = désactivé */
    pd_version_t version;
    const pd_param_t *params;
    size_t   n_params;
} pd_proto_config_t;

/* ------------------------------------------------------------------ interface application */

typedef struct {
    float    pos, vel;                 /* [tr], [tr/s] */
    float    iq_setpoint, iq_measured; /* [A] */
    uint32_t error, disarm_reason;
    uint8_t  state, control_mode, flags;
} pd_axis_status_t;

typedef struct {
    float    vbus, ibus;
    uint32_t error, last_disarm_reason;
    uint8_t  state;
} pd_board_status_t;

/** Toutes les fonctions sont facultatives (NULL → commande ignorée), sauf send. axis = 0 ou 1, -1 = tous. */
typedef struct {
    bool        (*send)(void *ctx, const pd_frame_t *f);
    void        (*get_axis)(void *ctx, uint8_t axis, pd_axis_status_t *out);
    void        (*get_board)(void *ctx, pd_board_status_t *out);
    pd_status_t (*set_state)(void *ctx, uint8_t axis, uint32_t state);
    pd_status_t (*set_controller_mode)(void *ctx, uint8_t axis, uint32_t control_mode, uint32_t input_mode);
    void        (*set_input_pos)(void *ctx, uint8_t axis, float pos, float vel_ff, float torque_ff);
    void        (*set_input_vel)(void *ctx, uint8_t axis, float vel, float torque_ff);
    void        (*set_input_torque)(void *ctx, uint8_t axis, float torque);
    void        (*set_limits)(void *ctx, uint8_t axis, float vel_limit, float current_limit);
    void        (*set_pos_gain)(void *ctx, uint8_t axis, float pos_gain);
    void        (*set_vel_gains)(void *ctx, uint8_t axis, float vel_gain, float vel_integrator_gain);
    void        (*estop)(void *ctx, int axis);
    void        (*clear_errors)(void *ctx, int axis);
    void        (*watchdog_expired)(void *ctx, uint8_t axis); /* l'application désarme et lève une erreur */
    pd_status_t (*storage)(void *ctx, uint8_t op);
    void        (*reboot)(void *ctx, uint8_t action);
    void        (*param_changed)(void *ctx, const pd_param_t *param);
    /** Contrôle de cohérence avant écriture (après les bornes) : new_value pointe sur la valeur
     *  du type du paramètre (uint32_t, int32_t, float ou bool). Renvoie PD_OK pour accepter. */
    pd_status_t (*param_check)(void *ctx, const pd_param_t *param, const void *new_value);
} pd_backend_t;

typedef struct {
    uint32_t rx_frames;   /* trames qui nous étaient adressées */
    uint32_t rx_bad_len;  /* longueur inattendue → ignorées */
    uint32_t rx_unknown;  /* commande inconnue → ignorées */
    uint32_t rx_invalid;  /* valeur non finie (NaN, inf) → consigne ignorée */
    uint32_t tx_frames;
    uint32_t tx_dropped;  /* send() a refusé */
    uint32_t watchdog_trips;
} pd_proto_stats_t;

typedef struct {
    pd_proto_config_t   cfg;  /* modifiable à chaud (ex. via la table de paramètres) */
    const pd_backend_t *be;
    void               *ctx;
    uint32_t            next_due[PD_CYC_COUNT];
    bool                started;
    uint8_t             sys_seq;
    uint8_t             axis_seq[PD_NUM_AXES];
    bool                wd_active[PD_NUM_AXES];
    uint32_t            wd_last_ms[PD_NUM_AXES];
    pd_proto_stats_t    stats;
} pd_proto_t;

/* ------------------------------------------------------------------ API */

/** Valeurs par défaut : base 0x10, heartbeats 100 ms, codeurs 10 ms, bus 100 ms, watchdog 200 ms. */
void pd_proto_default_config(pd_proto_config_t *cfg);

void pd_proto_init(pd_proto_t *p, const pd_proto_config_t *cfg, const pd_backend_t *be, void *ctx);

/** Traite une trame reçue. Renvoie true si elle était adressée à cette carte. */
bool pd_proto_handle_rx(pd_proto_t *p, const pd_frame_t *f, uint32_t now_ms);

/** Messages cycliques et watchdog des consignes. */
void pd_proto_poll(pd_proto_t *p, uint32_t now_ms);

/** Construit un message d'émission (pour un envoi hors cycle). Renvoie false si cmd n'est pas un message tx. */
bool pd_proto_build_axis_msg(pd_proto_t *p, uint8_t axis, uint8_t cmd, pd_frame_t *out);
bool pd_proto_build_sys_msg(pd_proto_t *p, uint8_t cmd, pd_frame_t *out);

const pd_param_t *pd_proto_find_param(const pd_proto_t *p, uint16_t id);

/* ------------------------------------------------------------------ outils d'encodage (petit-boutiste) */

static inline void pd_put_u16(uint8_t *b, uint16_t v) { b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); }
static inline void pd_put_u32(uint8_t *b, uint32_t v)
{
    b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); b[2] = (uint8_t)(v >> 16); b[3] = (uint8_t)(v >> 24);
}
static inline uint16_t pd_get_u16(const uint8_t *b) { return (uint16_t)(b[0] | (b[1] << 8)); }
static inline uint32_t pd_get_u32(const uint8_t *b)
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}
static inline void pd_put_f32(uint8_t *b, float v)
{
    union { float f; uint32_t u; } c; c.f = v; pd_put_u32(b, c.u);
}
static inline float pd_get_f32(const uint8_t *b)
{
    union { float f; uint32_t u; } c; c.u = pd_get_u32(b); return c.f;
}

#ifdef __cplusplus
}
#endif

#endif /* PD_PROTO_H */
