/*
 * The Pixel 7a's motion sensors, through Google's USF (Unified Sensor Framework) service on the AoC:
 * boot-arg usf=1, once aoc=3 has the DSP online. The wire protocol here is the one recovered from
 * stock libusf.so/sensors.usf.so (omarchy-mobile's device/cheetah/USF-PROTOCOL.md): every AoC queue
 * message is one bare FlatBuffer UsfMsg {type, data}; requests and responses carry an envelope
 * {message id, request id, handle/status, payload}; samples are compact binary batches.
 *
 * The registry scripts are the phone's own /vendor/etc/sensors/registry files, kept out of git in
 * firmware/lynx/fw/sensors/ and read out of the small image. They are written only into the AoC's RAM,
 * exactly as Android's sensor HAL does at every boot. The samples are put into the generic motion
 * sysctls of bsd/dev/board/ssc.c, which backboardd's injected HID services already read.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <sys/board/motion.h>
#include "kernel.h"

extern kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
extern kern_return_t thread_terminate(thread_t thread);
extern void lynx_tlog(const char *fmt, ...) __printflike(1, 2);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

/* hakios.lynx_aoc.c */
extern void *lynx_aoc_usf_service(const char *name);
extern bool lynx_aoc_usf_write(void *svc, const void *msg, uint32_t len);
extern int lynx_aoc_usf_read(void *svc, void *buf, uint32_t cap, int ms);
extern void lynx_aoc_usf_describe(void *svc);

/* bsd/dev/board/ssc.c: the sysctls and rings inject.c reads */
extern void hakios_motion_backend_found(unsigned sensor);
extern void hakios_motion_backend_sample(unsigned sensor, uint64_t hub_time, const uint32_t v[3], int32_t accuracy);
extern void hakios_motion_backend_streaming(unsigned sensor, bool on);
extern uint32_t hakios_motion_backend_wanted(void);

#define say lynx_tlog

#define USF_SERVICE             "com.google.usf"
#define USF_SERVICE_NWU         "com.google.usf.non_wake_up"
#define USF_MAX_MSG             1012u
#define USF_CHUNK               896u

#define MSG_REQ                 1u
#define MSG_RESP                2u
#define MSG_FRAG                3u
#define MSG_BATCH               4u
#define MSG_EVENT               5u
#define MSG_COMPACT             9u

#define REQ_ECHO                1u
#define REQ_GET_SERVER          3u
#define REQ_SENSOR_INFO         4u
#define REQ_SENSOR_LIST         5u
#define REQ_START_SAMPLING      8u
#define REQ_STOP_SAMPLING       9u
#define REQ_REGISTRY_GET        21u
#define REQ_REGISTRY_SET        22u
#define REQ_REGISTRY_LOAD_SCRIPT 24u
#define REQ_GET_TIME            25u
#define REQ_DISPLAY_INFO        1001u

#define SERVER_MGR_HANDLE       1u

/* /dev/acd-com.google.usf is Linux's channelized AoC device: the kernel prepends a
 * 32-bit channel index to every USF FlatBuffer, after telling the AoC to open that channel. */
#define AOCC_CMD_OPEN_CHANNEL   0u
#define USF_AOCC_CHANNEL        2u

static const uint8_t uuid_sensor_mgr[16] = { 0x6b,0x31,0xcb,0xf0,0x74,0x4a,0x14,0xa1,0xd4,0xe8,0xae,0x8a,0x3e,0x09,0xfc,0x4d };
static const uint8_t uuid_registry[16]   = { 0xd7,0x6a,0x14,0xcc,0x26,0x4d,0xee,0xa1,0xc6,0x40,0x6f,0x8b,0x46,0x16,0x82,0xc0 };
static const uint8_t uuid_display[16]    = { 0xa8,0x8e,0xc6,0x24,0x10,0x40,0x2a,0xed,0xca,0xb9,0xa5,0xaa,0xd6,0xa2,0xee,0xd2 };
static const uint8_t uuid_time[16]       = { 0x8b,0xb8,0x1b,0x18,0x25,0x4c,0x29,0x9f,0x0a,0x45,0xde,0xb4,0xd8,0xcb,0xc5,0x41 };

#define USF_ACCEL               1u
#define USF_GYRO                2u
#define USF_PROXIMITY           3u
#define USF_MAG                 6u
#define USF_LIGHT               9u
#define USF_DEVICE_PICKUP       17u
#define USF_STEP_COUNTER        30u

#define RPT_CONTINUOUS          1u
#define RPT_ON_CHANGE           2u
#define RPT_ONE_SHOT            3u

#define DISP_ON                 1u
#define USF_CLIENT_ID           0x4c494e58u     /* "LINX" */

/* ---- a minimal FlatBuffers builder, back-to-front as flatbuffers::FlatBufferBuilder ------------- */

#define FB_CAP                  16384u
#define FB_MAX_SLOTS            24u

typedef struct fb {
	uint8_t mem[FB_CAP];
	size_t size;
	unsigned minalign;
	uint32_t fields[FB_MAX_SLOTS];
	size_t table_start;
	bool overflow;
} fb_t;

static fb_t fb_payload, fb_envelope, fb_outer;

static void
fb_reset(fb_t *b)
{
	b->size = 0;
	b->minalign = 1;
	b->table_start = 0;
	b->overflow = false;
	bzero(b->fields, sizeof(b->fields));
}

static void
fb_prepend(fb_t *b, const void *data, size_t len)
{
	if (len > FB_CAP - b->size) {
		b->overflow = true;
		return;
	}
	memcpy(b->mem + FB_CAP - b->size - len, data, len);
	b->size += len;
}

static void
fb_pad(fb_t *b, size_t len)
{
	static const uint8_t zero[16];

	while (len != 0 && !b->overflow) {
		size_t n = len > sizeof(zero) ? sizeof(zero) : len;
		fb_prepend(b, zero, n);
		len -= n;
	}
}

static void
fb_prep(fb_t *b, size_t align, size_t additional)
{
	size_t pad;

	if (align > b->minalign) {
		b->minalign = (unsigned)align;
	}
	pad = (align - ((b->size + additional) % align)) % align;
	fb_pad(b, pad);
}

static void
fb_add_scalar(fb_t *b, unsigned slot, const void *value, size_t size)
{
	if (slot >= FB_MAX_SLOTS) {
		b->overflow = true;
		return;
	}
	fb_prep(b, size, 0);
	fb_prepend(b, value, size);
	b->fields[slot] = (uint32_t)b->size;
}

static void
fb_add_u8(fb_t *b, unsigned slot, uint8_t value)
{
	fb_add_scalar(b, slot, &value, 1);
}

static void
fb_add_bool(fb_t *b, unsigned slot, bool value)
{
	uint8_t v = value != 0;
	fb_add_scalar(b, slot, &v, 1);
}

static void
fb_add_u32(fb_t *b, unsigned slot, uint32_t value)
{
	fb_add_scalar(b, slot, &value, 4);
}

static void
fb_add_u64(fb_t *b, unsigned slot, uint64_t value)
{
	fb_add_scalar(b, slot, &value, 8);
}

static void
fb_add_f32(fb_t *b, unsigned slot, uint32_t bits)
{
	fb_add_scalar(b, slot, &bits, 4);
}

static void
fb_add_offset(fb_t *b, unsigned slot, uint32_t off)
{
	uint32_t rel;

	if (slot >= FB_MAX_SLOTS) {
		b->overflow = true;
		return;
	}
	fb_prep(b, 4, 0);
	rel = (uint32_t)b->size + 4 - off;
	fb_prepend(b, &rel, 4);
	b->fields[slot] = (uint32_t)b->size;
}

static uint32_t
fb_create_bytes(fb_t *b, const void *data, size_t len, size_t align)
{
	fb_prep(b, 4, len);
	fb_prep(b, align, len);
	fb_prepend(b, data, len);
	fb_prep(b, 4, 0);
	fb_prepend(b, &len, 4);
	return (uint32_t)b->size;
}

static uint32_t
fb_create_cstring(fb_t *b, const char *s)
{
	return fb_create_bytes(b, s, strlen(s) + 1, 8);
}

static uint32_t
fb_create_u32_vector(fb_t *b, const uint32_t *values, size_t n)
{
	fb_prep(b, 4, 4 * n);
	for (size_t i = n; i-- != 0;) {
		fb_prepend(b, &values[i], 4);
	}
	fb_prepend(b, &n, 4);
	return (uint32_t)b->size;
}

static uint32_t
fb_create_offset_vector(fb_t *b, const uint32_t *offsets, size_t n)
{
	fb_prep(b, 4, 4 * n);
	for (size_t i = n; i-- != 0;) {
		uint32_t rel;
		fb_prep(b, 4, 0);
		rel = (uint32_t)b->size + 4 - offsets[i];
		fb_prepend(b, &rel, 4);
	}
	fb_prepend(b, &n, 4);
	return (uint32_t)b->size;
}

static void
fb_start_table(fb_t *b)
{
	bzero(b->fields, sizeof(b->fields));
	b->table_start = b->size;
}

static uint32_t
fb_end_table(fb_t *b)
{
	uint8_t vt[4 + 2 * FB_MAX_SLOTS];
	uint32_t obj, vt_off, nslots = 0;
	int32_t soffset;
	size_t table_pos;

	fb_prep(b, 4, 0);
	{ uint32_t z = 0; fb_prepend(b, &z, 4); }    /* soffset placeholder */
	obj = (uint32_t)b->size;
	for (unsigned i = 0; i < FB_MAX_SLOTS; i++) {
		if (b->fields[i] != 0) {
			nslots = i + 1;
		}
	}
	uint16_t *w = (uint16_t *)vt;
	w[0] = (uint16_t)(4 + 2 * nslots);
	w[1] = (uint16_t)(obj - b->table_start);
	for (unsigned i = 0; i < nslots; i++) {
		w[2 + i] = b->fields[i] != 0 ? (uint16_t)(obj - b->fields[i]) : 0;
	}
	fb_prepend(b, vt, 4 + 2 * nslots);
	vt_off = (uint32_t)b->size;
	table_pos = FB_CAP - obj;
	soffset = (int32_t)(vt_off - obj);
	memcpy(b->mem + table_pos, &soffset, 4);
	return obj;
}

static size_t
fb_finish_root(fb_t *b, uint32_t root, const uint8_t **out)
{
	uint32_t rel;

	fb_prep(b, b->minalign, 4);
	fb_prep(b, 4, 0);
	rel = (uint32_t)b->size + 4 - root;
	fb_prepend(b, &rel, 4);
	if (b->overflow) {
		return 0;
	}
	*out = b->mem + FB_CAP - b->size;
	return b->size;
}

/* ---- the USF tables used here ------------------------------------------------------------------ */

static size_t
encode_get_server_payload(const uint8_t uuid[16], const uint8_t **out)
{
	uint32_t u, root;
	fb_reset(&fb_payload);
	u = fb_create_bytes(&fb_payload, uuid, 16, 8);
	fb_start_table(&fb_payload);
	fb_add_offset(&fb_payload, 0, u);
	root = fb_end_table(&fb_payload);
	return fb_finish_root(&fb_payload, root, out);
}

static size_t
encode_cstring_payload(const char *s, const uint8_t **out)
{
	uint32_t u, root;
	fb_reset(&fb_payload);
	u = fb_create_cstring(&fb_payload, s);
	fb_start_table(&fb_payload);
	fb_add_offset(&fb_payload, 0, u);
	root = fb_end_table(&fb_payload);
	return fb_finish_root(&fb_payload, root, out);
}

static size_t
encode_stop_payload(uint32_t sampling_id, const uint8_t **out)
{
	uint32_t root;
	fb_reset(&fb_payload);
	fb_start_table(&fb_payload);
	fb_add_u32(&fb_payload, 0, sampling_id);
	root = fb_end_table(&fb_payload);
	return fb_finish_root(&fb_payload, root, out);
}

static size_t
encode_start_payload(uint32_t mode, uint64_t period_ns, uint32_t client, const uint8_t **out)
{
	uint32_t root;
	fb_reset(&fb_payload);
	fb_start_table(&fb_payload);
	/* Every field is written, as UsfStartSamplingReq::Finish does (force defaults). */
	fb_add_u64(&fb_payload, 1, period_ns);
	fb_add_u64(&fb_payload, 2, 0);                  /* no batching latency */
	fb_add_u64(&fb_payload, 10, client);
	fb_add_u32(&fb_payload, 0, mode);
	fb_add_u32(&fb_payload, 6, 0);                  /* batches as messages here */
	fb_add_u32(&fb_payload, 7, 0);
	fb_add_u32(&fb_payload, 8, 0);
	fb_add_u32(&fb_payload, 9, 3);                  /* transform level */
	fb_add_u32(&fb_payload, 15, 1);                 /* as UsfApiImpl */
	fb_add_u32(&fb_payload, 16, 0);                 /* new subscription */
	fb_add_bool(&fb_payload, 3, false);
	fb_add_bool(&fb_payload, 4, false);
	fb_add_bool(&fb_payload, 5, false);             /* wake channel */
	fb_add_bool(&fb_payload, 11, false);            /* sensor-core time, not Android time */
	fb_add_bool(&fb_payload, 12, false);
	fb_add_bool(&fb_payload, 13, false);
	fb_add_bool(&fb_payload, 14, false);
	root = fb_end_table(&fb_payload);
	return fb_finish_root(&fb_payload, root, out);
}

static size_t
encode_registry_load_payload(const void *script, size_t len, uint32_t cdt, uint32_t mlb, const uint8_t **out)
{
	uint32_t s, root;
	fb_reset(&fb_payload);
	s = fb_create_bytes(&fb_payload, script, len, 8);
	fb_start_table(&fb_payload);
	fb_add_offset(&fb_payload, 0, s);
	fb_add_u32(&fb_payload, 1, cdt);
	fb_add_u32(&fb_payload, 2, mlb);
	root = fb_end_table(&fb_payload);
	return fb_finish_root(&fb_payload, root, out);
}

static uint32_t
emit_registry_prop(fb_t *b, const char *name, const char *value)
{
	uint32_t n, v, root;
	n = fb_create_cstring(b, name);
	v = fb_create_cstring(b, value);
	fb_start_table(b);
	fb_add_offset(b, 0, n);
	fb_add_offset(b, 1, v);
	root = fb_end_table(b);
	return root;
}

static size_t
encode_registry_set_payload(const char *path, const char *const names[4], const char *const values[4], unsigned count,
    const uint8_t **out)
{
	uint32_t props[4], vec, p, root;
	fb_reset(&fb_payload);
	for (unsigned i = 0; i < count; i++) {
		props[i] = emit_registry_prop(&fb_payload, names[i], values[i]);
	}
	vec = fb_create_offset_vector(&fb_payload, props, count);
	p = fb_create_cstring(&fb_payload, path);
	fb_start_table(&fb_payload);
	fb_add_offset(&fb_payload, 0, p);
	fb_add_offset(&fb_payload, 1, vec);
	root = fb_end_table(&fb_payload);
	return fb_finish_root(&fb_payload, root, out);
}

static size_t
encode_display_info_payload(uint32_t brightness, uint32_t status, uint32_t refresh, const uint8_t **out)
{
	uint32_t root;
	fb_reset(&fb_payload);
	fb_start_table(&fb_payload);
	fb_add_u32(&fb_payload, 0, brightness);
	fb_add_u8(&fb_payload, 1, (uint8_t)status);
	fb_add_u32(&fb_payload, 2, refresh);
	fb_add_u8(&fb_payload, 3, 0);                   /* the primary panel */
	fb_add_f32(&fb_payload, 4, 0);                  /* no histogram leakage/luma yet */
	fb_add_f32(&fb_payload, 5, 0);
	fb_add_u32(&fb_payload, 6, 90);                 /* lynx's panel operation rate */
	fb_add_u32(&fb_payload, 7, 0);
	root = fb_end_table(&fb_payload);
	return fb_finish_root(&fb_payload, root, out);
}

static size_t
encode_envelope(uint32_t id, uint32_t req, uint32_t handle, const uint8_t *payload, size_t plen, const uint8_t **out)
{
	uint32_t p = 0, root;
	fb_reset(&fb_envelope);
	if (payload != NULL && plen != 0) {
		p = fb_create_bytes(&fb_envelope, payload, plen, 8);
	}
	fb_start_table(&fb_envelope);
	fb_add_u32(&fb_envelope, 0, id);
	fb_add_u32(&fb_envelope, 1, req);
	fb_add_u32(&fb_envelope, 2, handle);
	if (p != 0) {
		fb_add_offset(&fb_envelope, 3, p);
	}
	root = fb_end_table(&fb_envelope);
	return fb_finish_root(&fb_envelope, root, out);
}

static size_t
encode_outer(uint32_t type, const uint8_t *data, size_t len, const uint8_t **out)
{
	uint32_t d, root;
	fb_reset(&fb_outer);
	d = fb_create_bytes(&fb_outer, data, len, 8);
	fb_start_table(&fb_outer);
	fb_add_u32(&fb_outer, 0, type);
	fb_add_offset(&fb_outer, 1, d);
	root = fb_end_table(&fb_outer);
	return fb_finish_root(&fb_outer, root, out);
}

static size_t
encode_request(uint32_t id, uint32_t req, uint32_t handle, const uint8_t *payload, size_t plen, const uint8_t **out)
{
	const uint8_t *env = NULL;
	size_t elen = encode_envelope(id, req, handle, payload, plen, &env);
	if (elen == 0) {
		return 0;
	}
	return encode_outer(MSG_REQ, env, elen, out);
}

static size_t
encode_frag(uint32_t total, uint32_t offset, const uint8_t *chunk, size_t len, const uint8_t **out)
{
	const uint8_t *payload = NULL;
	size_t plen;
	uint32_t c, root;
	fb_reset(&fb_payload);
	c = fb_create_bytes(&fb_payload, chunk, len, 8);
	fb_start_table(&fb_payload);
	fb_add_u32(&fb_payload, 0, 1);
	fb_add_u32(&fb_payload, 1, total);
	fb_add_u32(&fb_payload, 2, offset);
	fb_add_offset(&fb_payload, 3, c);
	root = fb_end_table(&fb_payload);
	plen = fb_finish_root(&fb_payload, root, &payload);
	if (plen == 0) {
		return 0;
	}
	return encode_outer(MSG_FRAG, payload, plen, out);
}

/* ---- a bounded FlatBuffers reader --------------------------------------------------------------- */

typedef struct {
	const uint8_t *buf;
	size_t len, pos, vt;
	uint16_t vt_size, obj_size;
} fbt_t;

static uint16_t
rd16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t
rd32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint64_t
rd64(const uint8_t *p)
{
	return (uint64_t)rd32(p) | (uint64_t)rd32(p + 4) << 32;
}

static bool
fb_table_at(fbt_t *t, const uint8_t *buf, size_t len, size_t pos)
{
	int32_t soff;
	if (pos + 4 > len) {
		return false;
	}
	soff = (int32_t)rd32(buf + pos);
	if (soff < 0 || (size_t)soff > pos) {
		return false;
	}
	t->buf = buf;
	t->len = len;
	t->pos = pos;
	t->vt = pos - (size_t)soff;
	if (t->vt + 4 > len) {
		return false;
	}
	t->vt_size = rd16(buf + t->vt);
	t->obj_size = rd16(buf + t->vt + 2);
	return t->vt_size >= 4 && t->vt + t->vt_size <= len;
}

static bool
fb_root_table(fbt_t *t, const uint8_t *buf, size_t len)
{
	uint32_t off;
	if (len < 8) {
		return false;
	}
	off = rd32(buf);
	if (off < 1 || off > len - 4) {
		return false;
	}
	return fb_table_at(t, buf, len, off);
}

static size_t
fb_field(fbt_t *t, unsigned slot)
{
	size_t vo = 4 + 2 * slot;
	if (vo >= t->vt_size) {
		return 0;
	}
	return rd16(t->buf + t->vt + vo);
}

static uint32_t
fb_u32(fbt_t *t, unsigned slot, uint32_t missing)
{
	size_t f = fb_field(t, slot), p = t->pos + f;
	return f != 0 && p + 4 <= t->len ? rd32(t->buf + p) : missing;
}

static uint64_t
fb_u64(fbt_t *t, unsigned slot, uint64_t missing)
{
	size_t f = fb_field(t, slot), p = t->pos + f;
	return f != 0 && p + 8 <= t->len ? rd64(t->buf + p) : missing;
}

static const uint8_t *
fb_bytes(fbt_t *t, unsigned slot, size_t *lenp)
{
	size_t f = fb_field(t, slot), p, vec;
	uint32_t n;
	if (f == 0) {
		return NULL;
	}
	p = t->pos + f;
	if (p + 4 > t->len) {
		return NULL;
	}
	vec = p + rd32(t->buf + p);
	if (vec + 4 > t->len) {
		return NULL;
	}
	n = rd32(t->buf + vec);
	if ((size_t)n > t->len - vec - 4) {
		return NULL;
	}
	*lenp = n;
	return t->buf + vec + 4;
}

static bool
fb_u32_vector(fbt_t *t, unsigned slot, uint32_t *out, unsigned cap, unsigned *count)
{
	size_t f = fb_field(t, slot), p, vec;
	uint32_t n;
	if (f == 0) {
		return false;
	}
	p = t->pos + f;
	if (p + 4 > t->len) {
		return false;
	}
	vec = p + rd32(t->buf + p);
	if (vec + 4 > t->len) {
		return false;
	}
	n = rd32(t->buf + vec);
	if ((size_t)n * 4 > t->len - vec - 4) {
		return false;
	}
	*count = n < cap ? n : cap;
	for (unsigned i = 0; i < *count; i++) {
		out[i] = rd32(t->buf + vec + 4 + 4 * i);
	}
	return true;
}

static unsigned
fb_table_vector(fbt_t *t, unsigned slot, size_t *positions, unsigned cap)
{
	size_t f = fb_field(t, slot), p, vec;
	uint32_t n;
	if (f == 0) {
		return 0;
	}
	p = t->pos + f;
	if (p + 4 > t->len) {
		return 0;
	}
	vec = p + rd32(t->buf + p);
	if (vec + 4 > t->len) {
		return 0;
	}
	n = rd32(t->buf + vec);
	if ((size_t)n * 4 > t->len - vec - 4) {
		return 0;
	}
	if (n > cap) {
		n = cap;
	}
	for (unsigned i = 0; i < n; i++) {
		size_t at = vec + 4 + 4 * i;
		positions[i] = at + rd32(t->buf + at);
	}
	return n;
}

static bool
decode_outer(const uint8_t *buf, size_t len, uint32_t *type, const uint8_t **data, size_t *dlen)
{
	fbt_t t;
	if (!fb_root_table(&t, buf, len)) {
		return false;
	}
	*type = fb_u32(&t, 0, 0);
	*data = fb_bytes(&t, 1, dlen);
	return *data != NULL;
}

static bool
decode_envelope(const uint8_t *buf, size_t len, uint32_t *id, uint32_t *req, uint32_t *hs, const uint8_t **payload,
    size_t *plen)
{
	fbt_t t;
	if (!fb_root_table(&t, buf, len)) {
		return false;
	}
	*id = fb_u32(&t, 0, 0);
	*req = fb_u32(&t, 1, 0);
	*hs = fb_u32(&t, 2, 0);
	*payload = fb_bytes(&t, 3, plen);
	if (*payload == NULL) {
		*plen = 0;
	}
	return true;
}

/* ---- the client -------------------------------------------------------------------------------- */

#define MAX_SENSOR_HANDLES      64u

static struct usf_sensor {
	bool there, active;
	uint32_t handle, type, index, sampling_id;
	char name[48], vendor[32], path[96];
} sensors[HAKIOS_MOTION_SENSORS];

static struct {
	void *svc, *nwu;
	bool running;
	uint32_t req_id;
	uint32_t registry, manager, display, time_server;
	uint32_t sent, received, compact, bad;
	uint32_t list_count, announced;
} usf;

static uint8_t rxbuf[1200];
static uint8_t response_payload[1024];
static size_t response_len;
static uint32_t response_id, response_mid, response_status;
static volatile bool response_seen;
static uint8_t reassembly[32768];
static size_t reassembly_len, reassembly_total;
static uint8_t registry_script[16384];
static uint8_t fragmented_copy[20480];

static void
copy_cstring(char *dst, size_t cap, const uint8_t *src, size_t len)
{
	size_t n = 0;
	if (cap == 0) {
		return;
	}
	while (n + 1 < cap && n < len && src[n] != 0) {
		dst[n] = (char)src[n];
		n++;
	}
	dst[n] = 0;
}

static int
motion_for_usf_type(uint32_t type)
{
	switch (type) {
	case USF_ACCEL: return HAKIOS_MOTION_ACCEL;
	case USF_GYRO: return HAKIOS_MOTION_GYRO;
	case USF_MAG: return HAKIOS_MOTION_MAG;
	case USF_LIGHT: return HAKIOS_MOTION_LIGHT;
	case USF_PROXIMITY: return HAKIOS_MOTION_PROXIMITY;
	case USF_STEP_COUNTER: return HAKIOS_MOTION_STEPS;
	case USF_DEVICE_PICKUP: return HAKIOS_MOTION_PICKUP;
	default: return -1;
	}
}

static void
process_compact(const uint8_t *data, size_t len)
{
	uint32_t format, client, sampling, type_count_n, type, count, n;
	size_t at, stride;
	int motion;

	if (len < 16) {
		return;
	}
	format = rd32(data);
	if (format != 1 && format != 2) {
		if (usf.bad++ < 8) {
			say("lynx usf: compact batch format %u not read yet\n", format);
		}
		return;
	}
	client = rd32(data + 4);
	sampling = rd32(data + 8);
	uint64_t wide = rd32(data + 12);
	if (format == 2) {
		if (len < 17) {
			return;
		}
		wide |= (uint64_t)data[16] << 32;
	}
	type_count_n = (uint32_t)wide;
	type = type_count_n & 0xffff;
	count = (type_count_n >> 16) & 0x3ff;
	n = format == 1 ? (type_count_n >> 26) & 0x3f : (uint32_t)(wide >> 26) & 0x3ff;
	motion = motion_for_usf_type(type);
	if (motion < 0 || n == 0 || n > 8) {
		return;
	}
	stride = 8 + 4 * n;
	at = format == 1 ? 16 : 17;
	for (uint32_t i = 0; i < count && at + stride <= len; i++, at += stride) {
		uint64_t packed = rd64(data + at);
		uint64_t hub_time = packed & ((1ull << 60) - 1);
		int32_t accuracy = (int32_t)(packed >> 60);
		uint32_t v[3] = { 0, 0, 0 };
		for (uint32_t k = 0; k < n && k < 3; k++) {
			v[k] = rd32(data + at + 8 + 4 * k);
		}
		if (motion == HAKIOS_MOTION_PROXIMITY) {
			uint32_t raw = v[0];
			v[0] = (v[0] & 0x80000000u) == 0 && v[0] < 0x40200000u ? 1 : 0;   /* float bits: under 2.5 cm is near */
			v[1] = raw;
			v[2] = 0;
		}
		hakios_motion_backend_sample((unsigned)motion, hub_time, v, accuracy);
	}
	usf.compact += count;
	(void)client;
	(void)sampling;
}

static void process_message(const uint8_t *buf, size_t len);

static void
process_frag(const uint8_t *data, size_t len)
{
	fbt_t t;
	const uint8_t *chunk;
	size_t clen;
	uint32_t total, offset;
	if (!fb_root_table(&t, data, len)) {
		return;
	}
	total = fb_u32(&t, 1, 0);
	offset = fb_u32(&t, 2, 0);
	chunk = fb_bytes(&t, 3, &clen);
	if (chunk == NULL || total == 0 || total > sizeof(reassembly)) {
		reassembly_len = reassembly_total = 0;
		return;
	}
	if (offset == 0) {
		reassembly_len = 0;
		reassembly_total = total;
	}
	if (reassembly_total != total || offset != reassembly_len || clen > total - reassembly_len) {
		reassembly_len = reassembly_total = 0;
		usf.bad++;
		return;
	}
	memcpy(reassembly + reassembly_len, chunk, clen);
	reassembly_len += clen;
	if (reassembly_len == reassembly_total) {
		process_message(reassembly, reassembly_len);
		reassembly_len = reassembly_total = 0;
	}
}

static void
process_message(const uint8_t *buf, size_t len)
{
	uint32_t type, id, req, hs;
	const uint8_t *data, *payload;
	size_t dlen, plen;

	if (!decode_outer(buf, len, &type, &data, &dlen)) {
		usf.bad++;
		return;
	}
	usf.received++;
	if (type == MSG_COMPACT) {
		process_compact(data, dlen);
		return;
	}
	if (type == MSG_FRAG) {
		process_frag(data, dlen);
		return;
	}
	if (type != MSG_RESP || !decode_envelope(data, dlen, &id, &req, &hs, &payload, &plen)) {
		return;
	}
	response_mid = id;
	response_id = req;
	response_status = hs;
	response_len = plen < sizeof(response_payload) ? plen : sizeof(response_payload);
	if (response_len != 0 && payload != NULL) {
		memcpy(response_payload, payload, response_len);
	}
	response_seen = true;
}

static bool
usf_write_channel(const void *msg, size_t len)
{
	uint8_t framed[USF_MAX_MSG + 4];

	if (len + 4 > sizeof(framed)) {
		return false;
	}
	*(uint32_t *)framed = USF_AOCC_CHANNEL;
	memcpy(framed + 4, msg, len);
	for (unsigned retry = 0; retry < 100; retry++) {
		if (lynx_aoc_usf_write(usf.svc, framed, (uint32_t)len + 4)) {
			usf.sent++;
			return true;
		}
		delay(1000);
	}
	return false;
}

static bool
usf_open_channel(void)
{
	uint32_t cmd[3] = { 0, AOCC_CMD_OPEN_CHANNEL, USF_AOCC_CHANNEL };

	for (unsigned retry = 0; retry < 100; retry++) {
		if (lynx_aoc_usf_write(usf.svc, cmd, sizeof(cmd))) {
			return true;
		}
		delay(1000);
	}
	return false;
}

static bool
usf_send_raw(const void *msg, size_t len)
{
	const uint8_t *m = msg;
	if (len <= USF_MAX_MSG) {
		return usf_write_channel(msg, len);
	}
	if (len > sizeof(fragmented_copy)) {
		return false;
	}
	memcpy(fragmented_copy, msg, len);      /* encode_frag reuses the builder storage msg points into */
	m = fragmented_copy;
	for (size_t off = 0; off < len; off += USF_CHUNK) {
		size_t n = len - off < USF_CHUNK ? len - off : USF_CHUNK;
		const uint8_t *frag = NULL;
		size_t flen = encode_frag((uint32_t)len, (uint32_t)off, m + off, n, &frag);
		if (flen == 0 || flen > USF_MAX_MSG || !usf_write_channel(frag, flen)) {
			return false;
		}
	}
	return true;
}

static void
process_channel_message(const uint8_t *buf, size_t len)
{
	uint32_t channel;

	if (len < 4) {
		return;
	}
	channel = rd32(buf) & 0x7fffffffu;
	if (channel != USF_AOCC_CHANNEL) {
		return;
	}
	process_message(buf + 4, len - 4);
}

static int
usf_request(uint32_t id, uint32_t handle, const uint8_t *payload, size_t plen, uint8_t *out, size_t cap, int timeout_ms)
{
	const uint8_t *msg = NULL;
	uint32_t rid = ++usf.req_id;
	size_t mlen = encode_request(id, rid, handle, payload, plen, &msg);
	int result = -1;

	if (mlen == 0) {
		say("lynx usf: request %u too large or badly built\n", id);
		return -1;
	}
	response_seen = false;
	if (!usf_send_raw(msg, mlen)) {
		say("lynx usf: request %u could not be written\n", id);
		return -1;
	}
	for (int waited = 0; waited < timeout_ms; waited++) {
		int n = lynx_aoc_usf_read(usf.svc, rxbuf, sizeof(rxbuf), 1);
		if (n > 0 && (size_t)n <= sizeof(rxbuf)) {
			process_channel_message(rxbuf, (size_t)n);
		}
		if (response_seen && response_id == rid) {
			if (response_status != 0) {
				say("lynx usf: request %u handle %u: status %u\n", id, handle, response_status);
				return -(int)response_status;
			}
			result = (int)(response_len < cap ? response_len : cap);
			if (out != NULL && result > 0) {
				memcpy(out, response_payload, (size_t)result);
			}
			return result;
		}
	}
	say("lynx usf: request %u handle %u: no answer in %d ms (messages in %u out %u)\n",
	    id, handle, timeout_ms, usf.received, usf.sent);
	return -1000;
}

static uint32_t
get_server(const uint8_t uuid[16])
{
	const uint8_t *payload = NULL;
	uint8_t answer[64];
	size_t plen = encode_get_server_payload(uuid, &payload);
	int n = usf_request(REQ_GET_SERVER, SERVER_MGR_HANDLE, payload, plen, answer, sizeof(answer), 1000);
	fbt_t t;
	if (n < 0) {
		say("lynx usf: GetServer: error %d\n", n);
		return 0;
	}
	if (!fb_root_table(&t, answer, (size_t)n)) {
		say("lynx usf: GetServer: %d bytes not a table\n", n);
		return 0;
	}
	{
		uint32_t handle = fb_u32(&t, 0, 0);
		say("lynx usf: GetServer: handle %u\n", handle);
		return handle;
	}
}

static uint32_t
get_server_retry(const uint8_t uuid[16], unsigned tries)
{
	uint32_t handle = 0;

	for (unsigned i = 0; i < tries && handle == 0; i++) {
		handle = get_server(uuid);
		if (handle == 0 && i + 1 < tries) {
			IOSleep(500);
		}
	}
	return handle;
}

static bool
registry_loaded(uint32_t registry)
{
	const uint8_t *payload = NULL;
	uint8_t answer[1024];
	size_t plen = encode_cstring_payload("/", &payload);
	int n = usf_request(REQ_REGISTRY_GET, registry, payload, plen, answer, sizeof(answer), 1000);
	if (n < 0) {
		return false;
	}
	fbt_t root;
	size_t positions[64];
	unsigned count;
	if (!fb_root_table(&root, answer, (size_t)n)) {
		return false;
	}
	count = fb_table_vector(&root, 0, positions, 64);
	for (unsigned i = 0; i < count; i++) {
		fbt_t prop;
		const uint8_t *name, *value;
		size_t nl, vl;
		if (!fb_table_at(&prop, answer, (size_t)n, positions[i])) {
			continue;
		}
		name = fb_bytes(&prop, 0, &nl);
		value = fb_bytes(&prop, 1, &vl);
		if (name != NULL && value != NULL && nl == 7 && vl == 2 && memcmp(name, "loaded", 7) == 0 && memcmp(value, "1", 2) == 0) {
			return true;
		}
	}
	return false;
}

static bool
registry_set(uint32_t registry, const char *path, const char *const names[4], const char *const values[4], unsigned count)
{
	const uint8_t *payload = NULL;
	size_t plen = encode_registry_set_payload(path, names, values, count, &payload);
	return usf_request(REQ_REGISTRY_SET, registry, payload, plen, NULL, 0, 2000) >= 0;
}

static void
panel_value(char *dst, size_t cap, const char *text, const char *key)
{
	size_t nk = strlen(key), n = 0;
	const char *at = text;

	while (*at != 0) {
		const char *end = strchr(at, '\n');
		if (end == NULL) {
			end = at + strlen(at);
		}
		if ((size_t)(end - at) > nk && memcmp(at, key, nk) == 0 && at[nk] == '=') {
			const char *v = at + nk + 1;
			while (v + n < end && n + 1 < cap) {
				dst[n] = v[n];
				n++;
			}
			dst[n] = 0;
			return;
		}
		at = *end == '\n' ? end + 1 : end;
	}
}

static void
load_panel_values(char values[4][40])
{
	uint64_t size = 0;
	const uint8_t *file = hakios_image_file("fw/sensors", "panel", &size, NULL);
	static char text[256];

	strlcpy(values[0], "panel-a", 40);
	strlcpy(values[1], "unknown", 40);
	strlcpy(values[2], "0", 40);
	strlcpy(values[3], "0", 40);
	if (file == NULL || size == 0 || size >= sizeof(text)) {
		return;
	}
	memcpy(text, file, size);
	text[size] = 0;
	panel_value(values[0], 40, text, "panel_name");
	panel_value(values[1], 40, text, "panel_serial");
	panel_value(values[2], 40, text, "panel_is_original");
	panel_value(values[3], 40, text, "panel_ext_info");
}

static bool
load_registry(void)
{
	static const char *const scripts[] = { "lynx_pvt.reg", "power.reg", "motion_state.reg" };
	static const char *const panel_names[4] = { "panel_name", "panel_serial", "panel_is_original", "panel_ext_info" };
	static char panel_text[4][40];
	static const char *panel_values[4];
	uint32_t cdt = 0x56100, mlb = 0;

	load_panel_values(panel_text);
	for (unsigned i = 0; i < 4; i++) {
		panel_values[i] = panel_text[i];
	}

	PE_parse_boot_argn("usf_cdt", &cdt, sizeof(cdt));
	PE_parse_boot_argn("usf_mlb", &mlb, sizeof(mlb));
	{
		const uint8_t *echo_payload = NULL;
		size_t echo_len = encode_cstring_payload("usf", &echo_payload);
		int er = usf_request(REQ_ECHO, SERVER_MGR_HANDLE, echo_payload, echo_len, NULL, 0, 1000);
		say("lynx usf: echo through the server manager: %d\n", er);
	}
	usf.registry = get_server_retry(uuid_registry, 12);
	if (usf.registry == 0) {
		say("lynx usf: no registry server\n");
		return false;
	}
	if (registry_loaded(usf.registry)) {
		say("lynx usf: the AoC registry is already loaded\n");
		return true;
	}
	if (!registry_set(usf.registry, "/dev/display_info/0", panel_names, panel_values, 4)) {
		say("lynx usf: the panel's registry properties were refused (the base registry values are used)\n");
	}
	for (unsigned i = 0; i < sizeof(scripts) / sizeof(scripts[0]); i++) {
		uint64_t size = 0;
		const uint8_t *file = hakios_image_file("fw/sensors", scripts[i], &size, NULL);
		const uint8_t *payload = NULL;
		size_t plen;
		int r;
		if (file == NULL || size == 0 || size + 1 > sizeof(registry_script)) {
			say("lynx usf: no fw/sensors/%s in the small image: sensors stay incomplete\n", scripts[i]);
			return false;
		}
		memcpy(registry_script, file, size);
		registry_script[size] = 0;
		plen = encode_registry_load_payload(registry_script, (size_t)size + 1, cdt, mlb, &payload);
		r = usf_request(REQ_REGISTRY_LOAD_SCRIPT, usf.registry, payload, plen, NULL, 0, 10000);
		if (r < 0) {
			say("lynx usf: %s refused/error %d\n", scripts[i], r);
			return false;
		}
		say("lynx usf: loaded %s (%llu bytes)\n", scripts[i], size);
	}
	{
		static const char *const names[1] = { "loaded" };
		static const char *const values[1] = { "1" };
		const char *const n4[4] = { names[0], NULL, NULL, NULL };
		const char *const v4[4] = { values[0], NULL, NULL, NULL };
		if (!registry_set(usf.registry, "/", n4, v4, 1)) {
			say("lynx usf: registry loaded=1 refused\n");
			return false;
		}
	}
	say("lynx usf: REGISTRY LOADED (CDT %#x MLB %u)\n", cdt, mlb);
	return true;
}

static void
parse_sensor_info(uint32_t handle, const uint8_t *buf, size_t len)
{
	fbt_t t;
	const uint8_t *s;
	size_t n;
	uint32_t type, index;
	int motion;
	if (!fb_root_table(&t, buf, len)) {
		return;
	}
	type = fb_u32(&t, 1, 0);
	index = fb_u32(&t, 11, 0);
	motion = motion_for_usf_type(type);
	if (motion < 0) {
		return;
	}
	if (sensors[motion].there && sensors[motion].index == 0 && index != 0) {
		return;
	}
	sensors[motion].there = true;
	sensors[motion].handle = handle;
	sensors[motion].type = type;
	sensors[motion].index = index;
	sensors[motion].active = false;
	sensors[motion].sampling_id = 0;
	s = fb_bytes(&t, 0, &n);
	if (s != NULL) {
		copy_cstring(sensors[motion].name, sizeof(sensors[motion].name), s, n);
	}
	s = fb_bytes(&t, 7, &n);
	if (s != NULL) {
		copy_cstring(sensors[motion].vendor, sizeof(sensors[motion].vendor), s, n);
	}
	s = fb_bytes(&t, 10, &n);
	if (s != NULL) {
		copy_cstring(sensors[motion].path, sizeof(sensors[motion].path), s, n);
	}
}

static unsigned
enumerate_sensors(void)
{
	uint8_t answer[1024], info[1024];
	uint32_t handles[MAX_SENSOR_HANDLES], count = 0;
	unsigned found = 0;
	int n;
	fbt_t t;

	n = usf_request(REQ_SENSOR_LIST, usf.manager, NULL, 0, answer, sizeof(answer), 2000);
	usf.list_count = 0;
	if (n < 0 || !fb_root_table(&t, answer, (size_t)n) || !fb_u32_vector(&t, 0, handles, MAX_SENSOR_HANDLES, &count)) {
		say("lynx usf: sensor list error %d\n", n);
		return 0;
	}
	usf.list_count = count;
	for (unsigned i = 0; i < count; i++) {
		n = usf_request(REQ_SENSOR_INFO, handles[i], NULL, 0, info, sizeof(info), 1000);
		if (n >= 0) {
			parse_sensor_info(handles[i], info, (size_t)n);
		}
	}
	for (unsigned s = 0; s < HAKIOS_MOTION_SENSORS; s++) {
		if (sensors[s].there) {
			found++;
			hakios_motion_backend_found(s);
			if ((usf.announced & (1u << s)) == 0) {
				usf.announced |= 1u << s;
				say("lynx usf: %s: handle %u type %u index %u, \"%s\" (%s)\n",
				    s == HAKIOS_MOTION_ACCEL ? "accelerometer" : s == HAKIOS_MOTION_GYRO ? "gyroscope" :
				    s == HAKIOS_MOTION_MAG ? "magnetometer" : s == HAKIOS_MOTION_LIGHT ? "light sensor" :
				    s == HAKIOS_MOTION_PROXIMITY ? "proximity" : s == HAKIOS_MOTION_STEPS ? "step counter" : "pick-up",
				    sensors[s].handle, sensors[s].type, sensors[s].index, sensors[s].name, sensors[s].path);
			}
		}
	}
	return found;
}

static bool
start_sensor(unsigned s)
{
	const uint8_t *payload = NULL;
	uint8_t answer[64];
	uint32_t mode = s == HAKIOS_MOTION_PICKUP ? RPT_ONE_SHOT : s <= HAKIOS_MOTION_MAG ? RPT_CONTINUOUS : RPT_ON_CHANGE;
	uint64_t period = mode == RPT_CONTINUOUS ? 20000000ull : mode == RPT_ON_CHANGE ? 200000000ull : 0;
	size_t plen;
	int n;
	fbt_t t;

	if (!sensors[s].there || sensors[s].active) {
		return sensors[s].active;
	}
	plen = encode_start_payload(mode, period, USF_CLIENT_ID + s, &payload);
	n = usf_request(REQ_START_SAMPLING, sensors[s].handle, payload, plen, answer, sizeof(answer), 2000);
	if (n < 0 && mode == RPT_ONE_SHOT) {
		/* Some firmware exposes the lift gesture as an on-change virtual sensor instead. */
		mode = RPT_ON_CHANGE;
		period = 200000000ull;
		plen = encode_start_payload(mode, period, USF_CLIENT_ID + s, &payload);
		n = usf_request(REQ_START_SAMPLING, sensors[s].handle, payload, plen, answer, sizeof(answer), 2000);
	}
	if (n < 0 || !fb_root_table(&t, answer, (size_t)n)) {
		say("lynx usf: sensor %u start error %d\n", s, n);
		return false;
	}
	sensors[s].sampling_id = fb_u32(&t, 0, 0);
	sensors[s].active = sensors[s].sampling_id != 0;
	hakios_motion_backend_streaming(s, sensors[s].active);
	if (sensors[s].active) {
		say("lynx usf: \"%s\" started, sampling id %u\n", sensors[s].name, sensors[s].sampling_id);
	}
	return sensors[s].active;
}

static void
stop_sensor(unsigned s)
{
	const uint8_t *payload = NULL;
	size_t plen;
	if (!sensors[s].active) {
		return;
	}
	plen = encode_stop_payload(sensors[s].sampling_id, &payload);
	(void)usf_request(REQ_STOP_SAMPLING, sensors[s].handle, payload, plen, NULL, 0, 1000);
	sensors[s].active = false;
	hakios_motion_backend_streaming(s, false);
}

static void
follow_wanted(void)
{
	uint32_t want = hakios_motion_backend_wanted();
	for (unsigned s = 0; s < HAKIOS_MOTION_SENSORS; s++) {
		bool should = ((want >> s) & 1) && sensors[s].there;
		if (should && !sensors[s].active) {
			start_sensor(s);
		} else if (!should && sensors[s].active) {
			stop_sensor(s);
		}
	}
}

static void
send_display_info(void)
{
	const uint8_t *payload = NULL;
	size_t plen;
	usf.display = get_server(uuid_display);
	if (usf.display == 0) {
		return;
	}
	/* Lynx's panel: Samsung s6e3fc5, 90 Hz. Half-scale DBV until the backlight driver reports its real one. */
	plen = encode_display_info_payload(512, DISP_ON, 90, &payload);
	if (usf_request(REQ_DISPLAY_INFO, usf.display, payload, plen, NULL, 0, 2000) >= 0) {
		say("lynx usf: display state reported (on, 90 Hz, DBV 512)\n");
	}
}

static void
usf_thread(__unused void *parameter, __unused wait_result_t result)
{
	unsigned found = 0;
	uint64_t last_said = 0;

	/* The service entries are firmware-created, but not necessarily in the same instant as EP7 boot. */
	for (unsigned round = 0; round < 100 && usf.svc == NULL; round++) {
		usf.svc = lynx_aoc_usf_service(USF_SERVICE);
		usf.nwu = lynx_aoc_usf_service(USF_SERVICE_NWU);
		if (usf.svc == NULL) {
			IOSleep(100);
		}
	}
	if (usf.svc == NULL) {
		say("lynx usf: no %s service on the AoC\n", USF_SERVICE);
		goto out;
	}
	say("lynx usf: service %s there%s\n", USF_SERVICE, usf.nwu != NULL ? " (and its non-wake-up one)" : "");
	lynx_aoc_usf_describe(usf.svc);
	if (!usf_open_channel()) {
		say("lynx usf: could not open AoC channel %u\n", USF_AOCC_CHANNEL);
		goto out;
	}
	if (!load_registry()) {
		say("lynx usf: stopping before sensor enumeration\n");
		goto out;
	}
	usf.manager = get_server_retry(uuid_sensor_mgr, 8);
	if (usf.manager == 0) {
		say("lynx usf: no sensor manager\n");
		goto out;
	}
	/* Physical sensors are created asynchronously after loaded=1; take the list once it has been
	 * unchanged for two reads half a second apart (Android's HAL does the equivalent after 500 ms). */
	unsigned last_count = 0, stable = 0;
	for (unsigned round = 0; round < 30 && stable < 2; round++) {
		found = enumerate_sensors();
		if (usf.list_count != 0 && usf.list_count == last_count) {
			stable++;
		} else {
			stable = 0;
			last_count = usf.list_count;
		}
		if (stable < 2) {
			IOSleep(500);
		}
	}
	say("lynx usf: %u of the seven sensors used here are there\n", found);
	send_display_info();
	follow_wanted();
	for (;;) {
		int n = lynx_aoc_usf_read(usf.svc, rxbuf, sizeof(rxbuf), 0);
		if (n > 0 && (size_t)n <= sizeof(rxbuf)) {
			process_channel_message(rxbuf, (size_t)n);
		} else {
			IOSleep(2);
		}
		follow_wanted();
		uint64_t now = mach_absolute_time(), ns;
		absolutetime_to_nanoseconds(now - last_said, &ns);
		if (last_said == 0 || ns > 60000000000ull) {
			say("lynx usf: %u messages out, %u in, %u compact samples, %u odd\n", usf.sent, usf.received,
			    usf.compact, usf.bad);
			last_said = now;
		}
	}
out:
	thread_terminate(current_thread());
}

void
lynx_usf_start(void)
{
	uint32_t on = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("usf", &on, sizeof(on)) || on == 0 || usf.running) {
		return;
	}
	usf.running = true;
	if (kernel_thread_start(usf_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		usf.running = false;
	}
}
