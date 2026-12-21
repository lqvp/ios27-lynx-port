/*
 * A minimal ACPM client for the Pixel 7a's sub-PMIC (S2MPG13), shared by the drivers that
 * need one or two PMIC bits: Wi-Fi's rails and the AoC's sensor rails. This is the same
 * channel-and-reply IPC as the probe from which the Wi-Fi driver was written (probes/acpm.c,
 * MIT), made safe for more than one caller by a mutex. Only read and masked-update requests
 * are offered; each caller decides which register and bits it may touch.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <machine/machine_routines.h>

extern void lynx_tlog(const char *fmt, ...) __printflike(1, 2);
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

static inline uint32_t r32(vm_offset_t b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static inline void w32(vm_offset_t b, uint32_t o, uint32_t v) { *(volatile uint32_t *)(b + o) = v; __asm__ volatile ("dsb sy" ::: "memory"); }

static uint64_t
now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000;
}

#define ACPM_MBOX       0x18210000u
#define ACPM_SRAM       0x18500000u
#define ACPM_SRAM_SIZE  0x48000u
#define ACPM_INITDATA   0xa000u
#define ACPM_CH_ID      2u
#define ACPM_PMIC_ADDR  1u
#define ACPM_GPIO_ADDR  0x0cu           /* the S2MPG13's GPIO register bank is another speedy address */
#define ACPM_SPEEDY     1u              /* the sub-PMIC (S2MPG13) is on speedy channel 1 */
#define ACPM_INTGR1     0x40u
#define ACPM_INTCR0     0x24u
#define ACPM_INTSR0     0x2cu
#define ACPM_STRIDE     0x48u
#define INIT_CH_TAB     0x08u
#define INIT_AP_MAX     0x18u
#define D_ID            0u
#define D_TYPE          3u
#define D_RX_REAR       4u
#define D_RX_FRONT      5u
#define D_RX_BASE       6u
#define D_TX_REAR       10u
#define D_TX_FRONT      11u
#define D_TX_BASE       12u
#define D_Q_LEN         13u
#define D_Q_ELEM        14u
#define FUNC_READ       0u
#define FUNC_UPDATE     2u
#define SEQ_SHIFT       16u
#define RET_SHIFT       24u

static vm_offset_t acpm_mbox, acpm_sram;
static bool acpm_ready;

/* the channel's descriptor and queue pointers, read and validated once per transaction */
struct acpm_chan {
	uint32_t rr, rf, sr, sf, qlen, esz_b;
	vm_offset_t req_rear, req_front, req_base, rsp_rear, rsp_front, rsp_base;
};

static int
acpm_describe(uint32_t channel_id, struct acpm_chan *h)
{
	uintptr_t init = acpm_sram + ACPM_INITDATA;
	uint32_t n, tab, id = 0, off, bytes, idx;
	vm_offset_t desc;

	h->req_rear = h->req_front = h->req_base = h->rsp_rear = h->rsp_front = h->rsp_base = 0;
	h->rr = h->rf = h->sr = h->sf = h->qlen = h->esz_b = 0;
	n = r32(init, INIT_AP_MAX);
	tab = r32(init, INIT_CH_TAB);
	if (n < 1 || n > 32 || (tab & 3u) || (uint64_t)tab + (uint64_t)n * ACPM_STRIDE > ACPM_SRAM_SIZE) {
		return -1;
	}
	for (idx = 0; idx < n; idx++) {
		id = r32(acpm_sram + tab, idx * ACPM_STRIDE + 4 * D_ID);
		if (id == channel_id) {
			break;
		}
	}
	if (idx == n) {
		return -2;
	}
	desc = acpm_sram + tab + idx * ACPM_STRIDE;
	{
		uint32_t type = r32(desc, 4 * D_TYPE);

		if (type != 1 && type != 2) {           /* TYPE_QUEUE / TYPE_BUFFER; both still carry commands in upstream */
			return -3;
		}
	}
	h->qlen = r32(desc, 4 * D_Q_LEN);
	h->esz_b = r32(desc, 4 * D_Q_ELEM);      /* q_elem_size, bytes (elem_unit 1) */
	if (h->qlen < 3 || h->qlen > 256) {
		return -40;
	}
	if (h->esz_b < 16 || h->esz_b > 64 || (h->esz_b & 3u)) {
		return -41;
	}
	/* the four pointer words and the two queue buffers, all SRAM offsets, bounds-checked */
	bytes = h->qlen * h->esz_b;
	off = r32(desc, 4 * D_RX_REAR);
	if ((off & 3u) || off > ACPM_SRAM_SIZE - 4) {
		return -5;
	}
	h->req_rear = acpm_sram + off;
	off = r32(desc, 4 * D_RX_FRONT);
	if ((off & 3u) || off > ACPM_SRAM_SIZE - 4) {
		return -5;
	}
	h->req_front = acpm_sram + off;
	off = r32(desc, 4 * D_TX_REAR);
	if ((off & 3u) || off > ACPM_SRAM_SIZE - 4) {
		return -5;
	}
	h->rsp_rear = acpm_sram + off;
	off = r32(desc, 4 * D_TX_FRONT);
	if ((off & 3u) || off > ACPM_SRAM_SIZE - 4) {
		return -5;
	}
	h->rsp_front = acpm_sram + off;
	off = r32(desc, 4 * D_RX_BASE);
	if ((off & 3u) || (uint64_t)off + bytes > ACPM_SRAM_SIZE) {
		return -6;
	}
	h->req_base = acpm_sram + off;
	off = r32(desc, 4 * D_TX_BASE);
	if ((off & 3u) || (uint64_t)off + bytes > ACPM_SRAM_SIZE) {
		return -6;
	}
	h->rsp_base = acpm_sram + off;
	h->rr = r32(h->req_rear, 0);
	h->rf = r32(h->req_front, 0);
	h->sr = r32(h->rsp_rear, 0);
	h->sf = r32(h->rsp_front, 0);
	if (h->rr >= h->qlen || h->rf >= h->qlen || h->sr >= h->qlen || h->sf >= h->qlen) {
		return -7;
	}
	return 0;
}

/*
 * One 4-word request and its optional reply on any normal ACPM IPC channel.
 * w0 gets the sequence number; response=false returns after the doorbell, as
 * exynos-acpm does for the always-on bus domains. This is the transport only:
 * each protocol interprets the four words itself.
 */
static int
acpm_xfer_raw(uint32_t channel_id, uint32_t in[4], bool response, uint32_t out[4])
{
	static uint32_t seq = 1;
	struct acpm_chan h;
	uint32_t req[4], rep[4], nf, sf, sr;
	vm_offset_t slot, ent;
	int e;

	seq = seq % 63u + 1u;
	req[0] = in[0] | (seq << SEQ_SHIFT);
	req[1] = in[1];
	req[2] = in[2];
	req[3] = in[3];
	if ((e = acpm_describe(channel_id, &h)) != 0) {
		return e;
	}
	if (h.sf != h.sr) {
		w32(h.rsp_rear, 0, h.sf);                   /* discard stale replies, as upstream's pre-send response drain */
		w32(acpm_mbox + ACPM_INTCR0, 0, 1u << channel_id);
		h.sr = h.sf;
	}
	nf = (h.rf + 1) % h.qlen;
	if ((h.rf + 2) % h.qlen == h.sf || nf == h.rr) { /* the full conditions of acpm_ipc.c:712/:723 */
		return -9;
	}
	slot = h.req_base + h.esz_b * h.rf;
	for (uint32_t i = 0; i < h.esz_b / 4; i++) {
		w32(slot, 4 * i, i < 4 ? req[i] : 0);
	}
	w32(h.req_front, 0, nf);                        /* published: the APM may run it from here on */
	w32(acpm_mbox + ACPM_INTGR1, 0, 1u << channel_id);
	if (!response) {
		return 0;
	}
	for (uint64_t until = now_ms() + 500;;) {       /* DVFS PLL changes can outlast the probe's 50 ms */
		sf = r32(h.rsp_front, 0);
		sr = r32(h.rsp_rear, 0);
		if (sf == sr) {
			if (now_ms() >= until) {
				return -10;
			}
			delay(1000);
			continue;
		}
		if (sf >= h.qlen || sr >= h.qlen) {
			return -11;
		}
		ent = h.rsp_base + h.esz_b * sr;
		for (int i = 0; i < 4; i++) {
			rep[i] = r32(ent, 4 * i);
		}
		sr = (sr + 1) % h.qlen;
		w32(h.rsp_rear, 0, sr);                     /* consume exactly the entry just read */
		w32(acpm_mbox + ACPM_INTCR0, 0, 1u << channel_id);
		if (((rep[0] >> SEQ_SHIFT) & 0x3fu) == seq) {
			if (out) {
				for (int i = 0; i < 4; i++) {
					out[i] = rep[i];
				}
			}
			return 0;
		}
	}
}

/* The PMIC protocol: w0 carries REG | (pmic_addr << 8) | (speedy << 12); w1 is FUNC_READ
 * (0) or FUNC_UPDATE | (val << 8) | (mask << 16). Its reply's value is (rep[1] >> 8) & 0xff,
 * and its top byte is the protocol's error return. No retry, no rollback past the publish point.
 */
static int
acpm_xfer(uint32_t w0, uint32_t w1, uint32_t *value)
{
	uint32_t in[4] = { w0, w1, 0, 0 }, rep[4] = { 0, 0, 0, 0 };
	int e = acpm_xfer_raw(ACPM_CH_ID, in, true, rep);

	if (e) {
		return e;
	}
	if ((rep[1] >> RET_SHIFT) != 0) {
		return -13;
	}
	*value = (rep[1] >> 8) & 0xffu;
	return 0;
}


static LCK_GRP_DECLARE(acpm_lck_grp, "lynx_acpm");
static LCK_MTX_DECLARE(acpm_lock, &acpm_lck_grp);

static bool
acpm_init(void)
{
	if (acpm_ready) {
		return true;
	}
	acpm_mbox = ml_io_map(ACPM_MBOX, 0x1000);
	acpm_sram = ml_io_map(ACPM_SRAM, ACPM_SRAM_SIZE);
	acpm_ready = acpm_mbox != 0 && acpm_sram != 0;
	return acpm_ready;
}

/* A generic response-bearing four-word ACPM request. The input words are replaced by the reply. */
int
lynx_acpm_xfer(uint32_t channel, uint32_t cmd[4])
{
	uint32_t in[4], out[4] = { 0, 0, 0, 0 };
	int e;

	for (int i = 0; i < 4; i++) {
		in[i] = cmd[i];
	}
	lck_mtx_lock(&acpm_lock);
	if (!acpm_init()) {
		e = -100;
	} else {
		e = acpm_xfer_raw(channel, in, true, out);
	}
	lck_mtx_unlock(&acpm_lock);
	if (!e) {
		for (int i = 0; i < 4; i++) {
			cmd[i] = out[i];
		}
	}
	return e;
}

/* Read one S2MPG13 register. 0 and *value its byte, or a negative transport/layout error. */
int
lynx_acpm_pmic13_read(uint8_t reg, uint32_t *value)
{
	int e;

	lck_mtx_lock(&acpm_lock);
	if (!acpm_init()) {
		e = -100;
	} else {
		e = acpm_xfer((reg & 0xffu) | (ACPM_PMIC_ADDR << 8) | (ACPM_SPEEDY << 12), FUNC_READ, value);
	}
	lck_mtx_unlock(&acpm_lock);
	return e;
}

static int
pmic13_update_addr(uint8_t addr, uint8_t reg, uint32_t bits, uint32_t mask, uint32_t *value)
{
	int e;
	uint32_t dummy = 0;

	if (value == NULL) {
		value = &dummy;
	}
	lck_mtx_lock(&acpm_lock);
	if (!acpm_init()) {
		e = -100;
	} else {
		e = acpm_xfer((reg & 0xffu) | ((uint32_t)addr << 8) | (ACPM_SPEEDY << 12), FUNC_UPDATE |
		    ((bits & 0xffu) << 8) | ((mask & 0xffu) << 16), value);
	}
	lck_mtx_unlock(&acpm_lock);
	return e;
}

/* Set the masked bits of one S2MPG13 PMIC register. 0 and *value what the reply carried, or a negative error. */
int
lynx_acpm_pmic13_update(uint8_t reg, uint32_t bits, uint32_t mask, uint32_t *value)
{
	return pmic13_update_addr(ACPM_PMIC_ADDR, reg, bits, mask, value);
}

static int
pmic13_read_addr(uint8_t addr, uint8_t reg, uint32_t *value)
{
	int e;

	lck_mtx_lock(&acpm_lock);
	if (!acpm_init()) {
		e = -100;
	} else {
		e = acpm_xfer((reg & 0xffu) | ((uint32_t)addr << 8) | (ACPM_SPEEDY << 12), FUNC_READ, value);
	}
	lck_mtx_unlock(&acpm_lock);
	return e;
}

/* The GPIO bank of the same chip (the camera rails' enables live there), speedy address 0x0c. */
int
lynx_acpm_pmic13_gpio_read(uint8_t reg, uint32_t *value)
{
	return pmic13_read_addr(ACPM_GPIO_ADDR, reg, value);
}

int
lynx_acpm_pmic13_gpio_update(uint8_t reg, uint32_t bits, uint32_t mask, uint32_t *value)
{
	return pmic13_update_addr(ACPM_GPIO_ADDR, reg, bits, mask, value);
}


#define ACPM_DVFS_CH            0u     /* lynx cal_if/acpm-ipc-channel */
#define ACPM_DVFS_INT           1u
#define ACPM_DVFS_CAM           10u
#define ACPM_DVFS_FREQ_REQ      0u
#define ACPM_DVFS_FREQ_GET      1u

/* CAM/INTCAM are response channels; INT/MIF/CPUCLx are fire-and-forget in exynos-acpm. */
int
lynx_acpm_dvfs_set_rate(uint32_t domain, uint32_t rate_khz, uint32_t reply[4])
{
	uint32_t in[4] = { domain, rate_khz, ACPM_DVFS_FREQ_REQ, 0 };
	bool response = !(domain >= ACPM_DVFS_INT && domain <= 4);      /* only MIF/INT/CPUCL0/1/2 are fire-and-forget */
	int e;

	lck_mtx_lock(&acpm_lock);
	if (!acpm_init()) {
		e = -100;
	} else {
		e = acpm_xfer_raw(ACPM_DVFS_CH, in, response, reply);
	}
	lck_mtx_unlock(&acpm_lock);
	if (!e && response && reply && reply[3]) {
		e = (int)reply[3];
	}
	return e;
}

int
lynx_acpm_dvfs_get_rate(uint32_t domain, uint32_t *rate_khz, uint32_t reply[4])
{
	uint32_t local[4] = { 0, 0, 0, 0 };
	uint32_t in[4] = { domain, 0, ACPM_DVFS_FREQ_GET, 0 };
	int e;

	if (!reply) {
		reply = local;
	}
	lck_mtx_lock(&acpm_lock);
	if (!acpm_init()) {
		e = -100;
	} else {
		e = acpm_xfer_raw(ACPM_DVFS_CH, in, true, reply);
	}
	lck_mtx_unlock(&acpm_lock);
	if (!e && reply[3]) {
		e = (int)reply[3];
	}
	if (!e && rate_khz) {
		*rate_khz = reply[1];
	}
	return e;
}

/* MIF (domain 0) is a response channel and a vote that early can hang the
 * IPC wait; the CPU clusters are fire-and-forget. Without a cpufreq driver every cluster idles at the bootloader level
 * (~1.2/0.9-1.2/1.0-1.1 GHz - omamobile CPUFREQ-PLAN section 1), which is the
 * desktop-class UI lag users see. The firmware owns voltages and clamps every
 * request to its own limits, so voting stock's battery-current-limited levels
 * (little 1803, mid 1999, big 2252 MHz) is the safe ceiling. cpu_boost=0 opts out. */
void
lynx_acpm_cpu_boost(void)
{
	uint32_t boost = 1;
	static const struct { uint32_t domain, khz; const char *name; } votes[] = {
		{ 2, 1803000, "CPUCL0" },
		{ 3, 1999000, "CPUCL1" },
		{ 4, 2252000, "CPUCL2" },
	};
	uint32_t reply[4] = { 0, 0, 0, 0 };

	/* Explicit opt-in only: the acpm mailbox must never be touched on boards
	 * that do not have one, and the lynx images pass cpu_boost=1. */
	if (!PE_parse_boot_argn("cpu_boost", &boost, sizeof(boost)) || !boost) {
		return;
	}
	for (unsigned int i = 0; i < sizeof(votes) / sizeof(votes[0]); i++) {
		/* SET only: the GET is a response-channel transaction whose wait can
		 * hang if the firmware has not brought the channel up yet this early. */
		int err = lynx_acpm_dvfs_set_rate(votes[i].domain, votes[i].khz, reply);

		lynx_tlog("lynx_acpm: cpu boost %s want %u kHz err %d\n",
		    votes[i].name, votes[i].khz, err);
	}
}
