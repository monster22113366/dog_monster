#include "mw_can.h"

static mw_tx_fn sender;
static mw_motor_t table[MW_BUS_NUM][MW_NODE_NUM];

void mw_init(mw_tx_fn tx)
{ memset(table, 0, sizeof(table)); sender = tx; }

const mw_motor_t *mw_get(uint8_t bus, uint8_t node)
{ return bus < MW_BUS_NUM && node < MW_NODE_NUM ? &table[bus][node] : NULL; }


void mw_send(uint8_t bus, uint8_t node, uint8_t cmd, const void *payload, uint8_t len)
{
    uint8_t data[8] = {0};
    if (!sender || bus >= MW_BUS_NUM || node >= MW_NODE_NUM || cmd > 31) return;
    if (payload) memcpy(data, payload, len > 8 ? 8 : len);
    sender(bus, ((uint16_t)node << 5) | cmd, data);
}

static void read_pair(void *a, void *b, const uint8_t *data)
{ memcpy(a, data, 4); memcpy(b, data + 4, 4); }

void mw_recv(uint8_t bus, uint16_t can_id, const uint8_t *data, uint8_t len)
{
    uint16_t node = can_id >> 5;
    mw_motor_t *m;
    if (!data || len != 8 || bus >= MW_BUS_NUM || node >= MW_NODE_NUM) return;
    m = &table[bus][node];
    switch (can_id & 31) {
    case MW_CMD_HEARTBEAT:
        memcpy(&m->axis_error, data, 4); m->state = data[4];
        m->motor_err = data[5] & 1; m->encoder_err = (data[5] >> 1) & 1;
        m->controller_err = (data[5] >> 2) & 1; m->system_err = (data[5] >> 3) & 1;
        m->traj_done = data[5] >> 7; m->life = data[7];
        break;
    case MW_CMD_ERROR: memcpy(&m->error, data, 4); break;
    case MW_CMD_ENCODER: read_pair(&m->pos, &m->vel, data); break;
    case MW_CMD_COUNT: read_pair(&m->shadow_count, &m->count_in_cpr, data); break;
    case MW_CMD_IQ: read_pair(&m->iq_set, &m->iq_meas, data); break;
    case MW_CMD_BUS: read_pair(&m->bus_v, &m->bus_i, data); break;
    case MW_CMD_TORQUES: read_pair(&m->torque_set, &m->torque, data); break;
    case MW_CMD_POWERS: read_pair(&m->elec_power, &m->mech_power, data); break;
    default: return;
    }
    ++m->rx_count;
}
