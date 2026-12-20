/*
 * The Pixel 7a's camera sensors, as far as a first power-and-identify probe can go without LWIS.
 * boot-arg lynx_cam=N:
 *
 *   1   wake the SLG51002 camera PMIC (S2MPG13 GPIO 0/1/3 high), read its chip ID and check the
 *       voltage selectors of the camera rails. No sensor rail is enabled.
 *   2   power the main IMX787 in the stock order, give it MCLK and read its Sony model ID, then
 *       power it down again.
 *   3   the same for the front IMX712.
 *   4   the same for the ultrawide IMX712.
 *   5   all three, one after another.
 *
 * Facts are the phone's live device tree and Google's GPL gs201 drivers. The three sensors are all
 * at I2C 0x1a with 16-bit register addresses and 8-bit values. hsi2c_1/2/3 are gpp2/4/6 pins 0/1;
 * the camera PMIC is hsi2c_8, gpp16 pins 0/1, address 0x75. The buses are bit-banged: a probe's few
 * transfers do not need the USI/HSI2C clock tree. MCLK pads are gpp9-0 (CIS_CLK3, main), gpp5-0
 * (CIS_CLK1, front) and gpp3-0 (CIS_CLK0, ultrawide), all oscillator/1, about 24.576 MHz where the
 * device tree asks for 24 MHz. Reset lines are active high.
 *
 * No frame is captured here. Capture is CSIS/DC-PHY/WDMA work; this probe exists to prove the power
 * rails, clocks, resets and sensor I2C before that much larger piece is written.
 */
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <vm/vm_kern_xnu.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern int lynx_acpm_pmic13_read(uint8_t reg, uint32_t *value);
extern int lynx_acpm_pmic13_update(uint8_t reg, uint32_t bits, uint32_t mask, uint32_t *value);
extern int lynx_acpm_pmic13_gpio_read(uint8_t reg, uint32_t *value);
extern int lynx_acpm_pmic13_gpio_update(uint8_t reg, uint32_t bits, uint32_t mask, uint32_t *value);
extern int lynx_acpm_dvfs_set_rate(uint32_t domain, uint32_t rate_hz, uint32_t reply[4]);
extern int lynx_acpm_dvfs_get_rate(uint32_t domain, uint32_t *rate_hz, uint32_t reply[4]);
extern void lynx_tlog(const char *fmt, ...) __printflike(1, 2);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern uint64_t kvtophys(vm_offset_t va);
extern void clean_dcache(vm_offset_t addr, unsigned count, int phys);
extern void flush_dcache(vm_offset_t addr, unsigned count, int phys);
extern uint64_t loader_sound[3];

#define PINCTRL_PERIC0          0x10840000ull
#define CMU_TOP                 0x1e080000ull
#define GPP3                    0x060u
#define GPP5                    0x0a0u
#define GPP9                    0x120u
#define GPP16                   0x200u
#define GPP2                    0x040u
#define GPP4                    0x080u
#define GPP6                    0x0c0u

#define SLG_ADDR                0x75u
#define SLG_MATRIX              0x110du
#define SLG_PATN_ID_B0          0x1105u
#define SLG_FAULT_LOG1          0x1115u
#define SENSOR_ADDR             0x1au

#define S2M_LDO12_CTRL          0x37u
#define S2M_LDO12_VSEL_1V8      0x2cu             /* group 6: 0.7 V + 44 * 25 mV */
#define S2M_GPIO0_SET           0x05u
#define S2M_GPIO_OUT_HIGH       0x60u             /* bit 5 output level, bit 6 output enable */
#define CMU_PERIC0              0x10800000ull
#define SYSREG_PERIC0           0x10821000ull
#define HSI2C1_BASE             0x10900000ull
#define HSI2C2_BASE             0x10910000ull

#define HSI2C_CTL               0x00u
#define HSI2C_FIFO_CTL          0x04u
#define HSI2C_TRAILING_CTL      0x08u
#define HSI2C_INT_ENABLE        0x20u
#define HSI2C_INT_STATUS        0x24u
#define HSI2C_FIFO_STATUS       0x30u
#define HSI2C_TX_DATA           0x34u
#define HSI2C_RX_DATA           0x38u
#define HSI2C_CONF              0x40u
#define HSI2C_AUTO_CONF         0x44u
#define HSI2C_TIMEOUT           0x48u
#define HSI2C_TRANS_STATUS      0x50u
#define HSI2C_TIMING_FS1        0x60u
#define HSI2C_TIMING_FS2        0x64u
#define HSI2C_TIMING_FS3        0x68u
#define HSI2C_ADDR              0x70u
#define USI_CON                 0xc4u

#define HSI2C_MASTER            (1u << 3)
#define HSI2C_RXCHON            (1u << 6)
#define HSI2C_TXCHON            (1u << 7)
#define HSI2C_SW_RST            (1u << 31)
#define HSI2C_RXFIFO_EN         1u
#define HSI2C_TXFIFO_EN         2u
#define HSI2C_INT_TRANSFER_DONE (1u << 7)
#define HSI2C_RX_FIFO_EMPTY     (1u << 24)
#define HSI2C_TX_FIFO_FULL      (1u << 7)
#define HSI2C_TX_FIFO_EMPTY     (1u << 8)
#define HSI2C_AUTO_MODE         (1u << 31)
#define HSI2C_READ_WRITE        (1u << 16)
#define HSI2C_STOP_AFTER_TRANS  (1u << 17)
#define HSI2C_MASTER_RUN        (1u << 31)
#define HSI2C_TIMEOUT_EN        (1u << 31)
#define HSI2C_NO_DEV            (1u << 3)
#define HSI2C_NO_DEV_ACK        (1u << 2)
#define HSI2C_TRANS_ABORT       (1u << 1)
#define HSI2C_TRANS_DONE        1u

static vm_offset_t pins, cmu, cmu_peric0, sysreg_peric0, hsi2c2;
static vm_offset_t hsi2c_base_sel;

static inline uint32_t rd(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void wr(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; __asm__ volatile ("dsb sy" ::: "memory"); }
static inline void rmw(vm_offset_t a, uint32_t clr, uint32_t set) { wr(a, (rd(a) & ~clr) | set); }
static uint32_t i2c_half_us = 5;
static void i2c_delay(void) { delay_for_interval(i2c_half_us, NSEC_PER_USEC); }

struct i2c_bus {
	uint32_t bank;
	uint32_t scl_pin, sda_pin;
	uint32_t pull;
};

static const struct i2c_bus bus_main = { GPP2, 0, 1, 3 };
static const struct i2c_bus bus_front = { GPP4, 0, 1, 3 };
static const struct i2c_bus bus_uw = { GPP6, 0, 1, 3 };
static const struct i2c_bus bus_slg = { GPP16, 0, 1, 0 };

static void
line(const struct i2c_bus *bus, unsigned pin, bool high)
{
	vm_offset_t con = pins + bus->bank;
	uint32_t v = rd(con) & ~(0xfu << (4 * pin));

	wr(con, high ? v : (v | (1u << (4 * pin))));
}

static bool
line_in(const struct i2c_bus *bus, unsigned pin)
{
	return (rd(pins + bus->bank + 4) >> pin) & 1u;
}

static void
scl_high(const struct i2c_bus *bus)
{
	line(bus, bus->scl_pin, true);
	for (int i = 0; i < 200 && !line_in(bus, bus->scl_pin); i++) {
		i2c_delay();
	}
}

static void
i2c_start(const struct i2c_bus *bus)
{
	line(bus, bus->sda_pin, true);
	scl_high(bus);
	i2c_delay();
	line(bus, bus->sda_pin, false);
	i2c_delay();
	line(bus, bus->scl_pin, false);
	i2c_delay();
}

static void
i2c_stop(const struct i2c_bus *bus)
{
	line(bus, bus->sda_pin, false);
	i2c_delay();
	scl_high(bus);
	i2c_delay();
	line(bus, bus->sda_pin, true);
	i2c_delay();
}

static bool
i2c_put(const struct i2c_bus *bus, uint8_t byte)
{
	bool ack;

	for (int bit = 7; bit >= 0; bit--) {
		line(bus, bus->sda_pin, (byte >> bit) & 1);
		i2c_delay();
		scl_high(bus);
		i2c_delay();
		line(bus, bus->scl_pin, false);
	}
	line(bus, bus->sda_pin, true);
	i2c_delay();
	scl_high(bus);
	i2c_delay();
	ack = !line_in(bus, bus->sda_pin);
	line(bus, bus->scl_pin, false);
	i2c_delay();
	return ack;
}

static uint8_t
i2c_get(const struct i2c_bus *bus, bool ack)
{
	uint8_t byte = 0;

	line(bus, bus->sda_pin, true);
	for (int bit = 0; bit < 8; bit++) {
		i2c_delay();
		scl_high(bus);
		i2c_delay();
		byte = (uint8_t)((byte << 1) | (line_in(bus, bus->sda_pin) ? 1 : 0));
		line(bus, bus->scl_pin, false);
	}
	line(bus, bus->sda_pin, !ack);
	i2c_delay();
	scl_high(bus);
	i2c_delay();
	line(bus, bus->scl_pin, false);
	line(bus, bus->sda_pin, true);
	i2c_delay();
	return byte;
}

static bool
i2c_read16v8(const struct i2c_bus *bus, uint8_t chip, uint16_t reg, uint8_t *data, unsigned count)
{
	bool ok;

	i2c_start(bus);
	ok = i2c_put(bus, (uint8_t)(chip << 1)) && i2c_put(bus, (uint8_t)(reg >> 8)) && i2c_put(bus, (uint8_t)reg);
	if (ok) {
		i2c_start(bus);
		ok = i2c_put(bus, (uint8_t)(chip << 1 | 1));
		for (unsigned i = 0; ok && i < count; i++) {
			data[i] = i2c_get(bus, i + 1 < count);
		}
	}
	i2c_stop(bus);
	return ok;
}

static bool
i2c_probe_addr(const struct i2c_bus *bus, uint8_t chip)
{
	bool ack;

	i2c_start(bus);
	ack = i2c_put(bus, (uint8_t)(chip << 1));
	i2c_stop(bus);
	return ack;
}

static bool
i2c_write16v8(const struct i2c_bus *bus, uint8_t chip, uint16_t reg, uint8_t value)
{
	bool ok;

	i2c_start(bus);
	ok = i2c_put(bus, (uint8_t)(chip << 1)) && i2c_put(bus, (uint8_t)(reg >> 8)) && i2c_put(bus, (uint8_t)reg) &&
	    i2c_put(bus, value);
	i2c_stop(bus);
	return ok;
}

static void
bus_prepare(const struct i2c_bus *bus)
{
	rmw(pins + bus->bank + 4, 3u, 0);                /* when driven as an output, the pin drives low */
	rmw(pins + bus->bank + 8, 0xffu, bus->pull | (bus->pull << 4));
	rmw(pins + bus->bank, 0xffu, 0);                 /* both pins inputs; the pull-ups own the bus */
}

/* SLG51002 facts. LDO1-5 are the high-voltage outputs (1.2 V base, 10 mV/step); LDO6-8 are low voltage
 * (0.4 V base, 5 mV/step). MINV/MAXV are selector offsets of the OTP range, as Google's driver reads them. */
static const uint16_t slg_vsel[8] = { 0x2000, 0x2200, 0x2300, 0x2500, 0x2700, 0x2900, 0x3100, 0x3200 };
static const uint16_t slg_minv[8] = { 0x2060, 0x2260, 0x2360, 0x2560, 0x2760, 0x2960, 0x3160, 0x3260 };
static const uint16_t slg_maxv[8] = { 0x2061, 0x2261, 0x2361, 0x2561, 0x2761, 0x2961, 0x3161, 0x3261 };
static const uint16_t slg_actual[8] = { 0x2066, 0x2266, 0x2366, 0x2566, 0x2766, 0x2967, 0x3167, 0x3267 };
static const uint32_t slg_base_uv[8] = { 1200000, 1200000, 1200000, 1200000, 1200000, 400000, 400000, 400000 };
static const uint32_t slg_step_uv[8] = { 10000, 10000, 10000, 10000, 10000, 5000, 5000, 5000 };
static const uint32_t slg_want_uv[8] = { 2850000, 2800000, 1800000, 2850000, 2850000, 1200000, 1200000, 1050000 };
static uint8_t slg_matrix_before;
static bool slg_matrix_read, slg_awake;

static bool
slg_read(uint16_t reg, uint8_t *value)
{
	return i2c_read16v8(&bus_slg, SLG_ADDR, reg, value, 1);
}

static bool
slg_write(uint16_t reg, uint8_t value)
{
	return i2c_write16v8(&bus_slg, SLG_ADDR, reg, value);
}

/* Set one PMIC GPIO high as Google's probe does: GPIO1 PP3200_BB_CAM, GPIO3 PP1300_CAM and GPIO0 the SLG's CS. */
static const uint8_t fixed_gpio_regs[] = { S2M_GPIO0_SET, S2M_GPIO0_SET + 1, S2M_GPIO0_SET + 3 };
static uint32_t fixed_gpio_before[3];
static bool fixed_gpio_known;

static bool
camera_fixed_rails_on(void)
{
	uint32_t value = 0;

	for (unsigned i = 0; i < sizeof(fixed_gpio_regs); i++) {
		if (!fixed_gpio_known && lynx_acpm_pmic13_gpio_read(fixed_gpio_regs[i], &fixed_gpio_before[i]) != 0) {
			lynx_tlog("lynx_cam: S2MPG13 GPIO register 0x%x did not read\n", fixed_gpio_regs[i]);
			return false;
		}
		if (lynx_acpm_pmic13_gpio_update(fixed_gpio_regs[i], S2M_GPIO_OUT_HIGH, S2M_GPIO_OUT_HIGH, &value) != 0) {
			lynx_tlog("lynx_cam: S2MPG13 GPIO register 0x%x did not answer\n", fixed_gpio_regs[i]);
			return false;
		}
		lynx_tlog("lynx_cam: S2MPG13 GPIO register 0x%x before 0x%x after-reply 0x%x\n", fixed_gpio_regs[i],
		    fixed_gpio_before[i], value);
	}
	fixed_gpio_known = true;
	delay_for_interval(10, NSEC_PER_MSEC);          /* CS high to ready is about 10 ms */
	{
		uint32_t status = 0;
		if (lynx_acpm_pmic13_gpio_read(0x04, &status) == 0) {
			lynx_tlog("lynx_cam: S2MPG13 GPIO input status 0x%x\n", status);
		}
	}
	return true;
}

static void
camera_fixed_rails_restore(void)
{
	uint32_t value = 0;

	if (!fixed_gpio_known) {
		return;
	}
	for (unsigned i = 0; i < sizeof(fixed_gpio_regs); i++) {
		(void)lynx_acpm_pmic13_gpio_update(fixed_gpio_regs[i], fixed_gpio_before[i] & S2M_GPIO_OUT_HIGH,
		    S2M_GPIO_OUT_HIGH, &value);
	}
	lynx_tlog("lynx_cam: S2MPG13 camera GPIOs restored\n");
}

static bool
slg_wake_and_check(void)
{
	uint8_t id[3] = { 0, 0, 0 }, fault = 0;
	bool ok = true;

	if (slg_awake) {
		return true;
	}
	if (!camera_fixed_rails_on()) {
		return false;
	}
	if (!i2c_read16v8(&bus_slg, SLG_ADDR, SLG_PATN_ID_B0, id, 3)) {
		lynx_tlog("lynx_cam: the SLG51002 did not answer at 0x75 on gpp16-0/1\n");
		return false;
	}
	(void)slg_read(SLG_FAULT_LOG1, &fault);
	lynx_tlog("lynx_cam: SLG51002 chip id 0x%x, fault log 0x%x\n", id[2] << 16 | id[1] << 8 | id[0], fault);
	for (unsigned i = 0; i < 8; i++) {
		uint8_t minv = 0, maxv = 0, actual = 0, vsel = 0;
		uint32_t target_index, required, actual_uv;

		if (!slg_read(slg_minv[i], &minv) || !slg_read(slg_maxv[i], &maxv) || !slg_read(slg_actual[i], &actual) ||
		    !slg_read(slg_vsel[i], &vsel)) {
			lynx_tlog("lynx_cam: SLG LDO%u: the selector registers did not read\n", i + 1);
			ok = false;
			continue;
		}
		if (slg_want_uv[i] < slg_base_uv[i] || (slg_want_uv[i] - slg_base_uv[i]) % slg_step_uv[i] != 0) {
			ok = false;
			continue;
		}
		target_index = (slg_want_uv[i] - slg_base_uv[i]) / slg_step_uv[i];
		if (target_index < minv || target_index > (uint32_t)minv + maxv) {
			lynx_tlog("lynx_cam: SLG LDO%u: %u uV outside the OTP range (selectors %u-%u)\n", i + 1,
			    slg_want_uv[i], minv, (uint32_t)minv + maxv);
			ok = false;
			continue;
		}
		required = target_index;                 /* the register takes the absolute selector */
		actual_uv = slg_base_uv[i] + actual * slg_step_uv[i];
		lynx_tlog("lynx_cam: SLG LDO%u: selector actual %u (%u uV), programmed %u, wanted selector %u\n", i + 1,
		    actual, actual_uv, vsel, required);
		if (actual != required) {
			if (!slg_write(slg_vsel[i], (uint8_t)required)) {
				lynx_tlog("lynx_cam: SLG LDO%u: writing selector %u failed; the rail is not used\n", i + 1,
				    required);
				ok = false;
			} else {
				lynx_tlog("lynx_cam: SLG LDO%u: selector written to %u\n", i + 1, required);
			}
		}
	}
	if (!slg_matrix_read) {
		if (slg_read(SLG_MATRIX, (uint8_t *)&slg_matrix_before)) {
			slg_matrix_read = true;
		}
	}
	slg_awake = ok;
	return ok;
}

static bool
slg_rail(unsigned ldo, bool on)
{
	uint8_t matrix = 0, before;

	if (!slg_read(SLG_MATRIX, &matrix)) {
		lynx_tlog("lynx_cam: SLG matrix did not read\n");
		return false;
	}
	before = matrix;
	if (on) {
		matrix |= 1u << (ldo - 1);
	} else {
		matrix &= ~(1u << (ldo - 1));
	}
	if (!slg_write(SLG_MATRIX, matrix)) {
		lynx_tlog("lynx_cam: SLG matrix did not write\n");
		return false;
	}
	{
		uint8_t after = 0, status = 0;
		bool rok = slg_read(SLG_MATRIX, &after);
		bool sok = ldo <= 8 && slg_read(slg_vsel[ldo - 1] + 0xc1, &status);
		lynx_tlog("lynx_cam: SLG LDO%u %s: matrix 0x%x->0x%x readback %s0x%x status %s0x%x\n", ldo,
		    on ? "on" : "off", before, matrix, rok ? "" : "unread:", after, sok ? "" : "unread:", status);
	}
	return true;
}

static bool
camio_rail(bool on)
{
	uint32_t value = 0;
	int e;

	if ((e = lynx_acpm_pmic13_read(S2M_LDO12_CTRL, &value)) != 0) {
		lynx_tlog("lynx_cam: S2MPG13 LDO12S did not read (%d)\n", e);
		return false;
	}
	if ((value & 0x3fu) != S2M_LDO12_VSEL_1V8) {
		lynx_tlog("lynx_cam: S2MPG13 LDO12S selector 0x%x is not 1.8 V's 0x%x: not touched\n", value & 0x3f,
		    S2M_LDO12_VSEL_1V8);
		return false;
	}
	e = lynx_acpm_pmic13_update(S2M_LDO12_CTRL, on ? 0x80u : 0, 0x80u, &value);
	if (e != 0) {
		lynx_tlog("lynx_cam: S2MPG13 LDO12S enable update failed (%d)\n", e);
		return false;
	}
	{
		uint32_t after = 0;
		int re = lynx_acpm_pmic13_read(S2M_LDO12_CTRL, &after);
		lynx_tlog("lynx_cam: S2MPG13 LDO12S %s: reply 0x%x readback %s0x%x\n", on ? "on" : "off", value,
		    re ? "err:" : "", re ? 0 : after);
	}
	return true;
}

struct mclk_info {
	uint32_t bank, mux, div, gate, qch;
};
static const struct mclk_info mclk_main = { GPP9, 0x101c, 0x1820, 0x2044, 0x3010 };
static const struct mclk_info mclk_front = { GPP5, 0x1014, 0x1818, 0x203c, 0x3008 };
static const struct mclk_info mclk_uw = { GPP3, 0x1010, 0x1814, 0x2038, 0x3004 };

/* Stock feeds the sensors exactly 26 MHz, and the only clkcmu parent that can
 * produce it is the spare PLL: oscclk is 24.576 MHz and every shared-PLL path
 * divides to some other rate. The debugfs clk rate (26 MHz, recalculated from
 * registers with NOCACHE) proves it. The spare PLL is a frac-N pll0518x:
 * mdiv/pdiv/sdiv live in CON3, kdiv in CON4, enable bit31 and output mux bit4
 * in CON0. mdiv 101 + kdiv 36864/65536 = x101.5625 of 24.576 MHz = exactly
 * 2496 MHz; sdiv 3 -> 312 MHz; the CIS divider /12 -> exactly 26 MHz. */
/* PLL_SHARED2 is off in the hakios boot chain (con3 bit31 reads 0) but it is
 * the parent stock selects for the CIS mclk mux. It is a pll0517x integer PLL:
 * mdiv 358 pdiv 11 sdiv 0 of 24.576 MHz = 800.1 MHz. */
static void
shared2_pll_on(void)
{
	uint32_t con3 = rd(cmu + 0x1cc);
	if (con3 & (1u << 31)) {
		return;
	}
	lynx_tlog("lynx_cam: shared2 enabling, con3 was 0x%x\n", con3);
	wr(cmu + 0x1cc, (1u << 31) | (1u << 28) | (358u << 16) | (11u << 8) | 0u);
	delay_for_interval(100, NSEC_PER_USEC);
	for (int i = 0; i < 5000; i++) {
		if (rd(cmu + 0x1cc) & (1u << 29)) {
			break;
		}
		delay_for_interval(1, NSEC_PER_USEC);
	}
	wr(cmu + 0x1c0, 1u << 4);                          /* CON0: select the PLL output */
	lynx_tlog("lynx_cam: shared2 con3 0x%x lock %s\n", rd(cmu + 0x1cc),
	    (rd(cmu + 0x1cc) & (1u << 29)) ? "yes" : "NO");
}

static bool spare_pll_ready;
static void
spare_pll_26m(void)
{
	if (spare_pll_ready) {
		return;
	}
	/* pll0518x enable is CON3 bit31 and STABLE is CON3 bit29 - CON0 only has the
	 * output mux select (bit4) and MUX_BUSY (bit16). The earlier writes targeted
	 * CON0 which is why the PLL never locked. */
	/* mdiv84/pdiv2/sdiv2/kdiv41643: VCO = 24.576x(84+0.6354)/2 = 1040 MHz (the
	 * pll0518x VCO range is 600-1200, the earlier 2496 MHz target could never
	 * lock). fout = 260 MHz, the CIS divider /10 gives exactly 26 MHz.
	 * Sequence: locktime first, then MPS with hardware lock detect, then
	 * enable, wait, then the output mux - the STABLE bit only works with
	 * USE_HW_LOCK_DET (CON3 bit28) set. */
	/* con1 reads 0x10000001 at boot: AUTO_PLL_CTRL + automatic clock gating keep
	 * the PLL off no matter what CON3 says. Force manual control first. */
	wr(cmu + 0x244, 2u);                                     /* CON1: MANUAL_PLL_CTRL, no auto */
	wr(cmu + 0x14, 3000u);                                   /* PLL_LOCKTIME: 3000 fin cycles */
	wr(cmu + 0x24c, (1u << 28) | (84u << 16) | (2u << 8) | 2u); /* CON3: hw lock det + mdiv 84 pdiv 2 sdiv 2 */
	rmw(cmu + 0x250, 0xffffu, 41643u);                       /* CON4: kdiv = 0.6354 x 65536 */
	rmw(cmu + 0x24c, 1u << 31, 1u << 31);                    /* CON3: enable */
	delay_for_interval(100, NSEC_PER_USEC);
	for (int i = 0; i < 5000; i++) {
		if (rd(cmu + 0x24c) & (1u << 29)) {
			break;
		}
		delay_for_interval(1, NSEC_PER_USEC);
	}
	wr(cmu + 0x240, 1u << 4);                                /* CON0: select the PLL output */
	lynx_tlog("lynx_cam: pll_spare con0 0x%x con1 0x%x con3 0x%x con4 0x%x lock %s\n",
	    rd(cmu + 0x240), rd(cmu + 0x244), rd(cmu + 0x24c), rd(cmu + 0x250),
	    (rd(cmu + 0x24c) & (1u << 29)) ? "yes" : "NO");
	spare_pll_ready = true;
}

static uint32_t mclk_variant;
static uint32_t mclk_mux_sel;                         /* direct FIN: 24.576 MHz on this phone */
static uint32_t mclk_div_sel;

static uint32_t bootarg_cam_mclk_touch = 1;
static uint32_t bootarg_cam_streamfirst = 0;
static uint32_t bootarg_cam_pattern = 0;
static uint32_t bootarg_cam_waitms = 0;
static uint32_t bootarg_cam_mclk_pll = 0;

static void
mclk_on(const struct mclk_info *m)
{
	uint32_t qch_before = rd(cmu + m->qch), gate_before = rd(cmu + m->gate);
	uint32_t gate = 3u << 20, qch = 6u;

	/* QCH truth: stock writes 0x4 (IGNORE_FORCE_PM_EN only) - the clock then ignores power management and always passes. ENABLE/CLOCK_REQ bits are for the request-driven path which stays idle in xnu. lynx_cam=6 probes four interpretations of the QCH/gate bits in one boot.
	 * Variant 0 is the original guess. Variant 1 enables the QCH itself (bit 0),
	 * variant 2 also requests its clock (bit 1), and variant 3 uses only the
	 * upstream clock framework's CG_VAL bit in the gate register. */
	if (mclk_variant == 1 || mclk_variant == 3 || mclk_variant == 5) {
		qch = 7u;
	}
	if (mclk_variant >= 4) {
		rmw(cmu + 0x800, 0x30000000u, 0);              /* no CMU_TOP power management/clock gating */
	}
	if (!bootarg_cam_mclk_touch) {
		return;
	}
	/* The spare-PLL path is dead on this boot chain (the enable never sticks,
	 * same as the shared PLLs), and selecting it kills the sensor clock mid-init.
	 * oscclk/1 at 24.576 MHz it is; the frequency-precision theory was already
	 * disproven by the shared2 26.6 MHz test. */
	/* The clk trace proves stock never touches any PLL for the CIS clocks and
	 * leaves the boot-time mux/div alone: the only operations are clk_enable
	 * (gate) and the DFTMUX enable, which is bit0 ENABLE of the QCH - our
	 * 0x2 was CLOCK_REQ only, meaning the mclk was gated off entirely. */
	rmw(cmu + 0x800, 0x30000000u, 0);              /* no CMU_TOP power management gating of clkcmu outputs */
	rmw(cmu + m->mux, 7u, mclk_mux_sel);
	rmw(cmu + m->div, 0x1fu, mclk_div_sel);
	rmw(cmu + m->gate, (1u << 28) | (3u << 20), gate);
	if (bootarg_cam_mclk_pll) {
		/* Drive CIS_CLK1 from PLL_SHARED0/3 with divider 5 instead of the
		 * oscclk parent: an entirely different physical clock path. ~26.6MHz. */
		/* shared2 is in bypass like the rest: parent 3 yields ~13 MHz oscclk/2,
		 * inside the sensor's 6-64 MHz window but on a different mux path. */
		rmw(cmu + m->div, 0x1fu, 0);
		rmw(cmu + m->mux, 7u, 3);
		lynx_tlog("lynx_cam: mclk switched to PLL parent: mux %x div %x\n",
		    rd(cmu + m->mux), rd(cmu + m->div));
	}   /* manual gate, HWACG off, value on */
	rmw(cmu + m->qch, 7u, qch);
	lynx_tlog("lynx_cam: mclk mode %u mux 0x%x div 0x%x gate 0x%x->0x%x qch 0x%x->0x%x pincon 0x%x dbgmux 0x%x dbgdiv 0x%x\n", mclk_variant,
	    rd(cmu + m->mux), rd(cmu + m->div), gate_before, rd(cmu + m->gate), qch_before, rd(cmu + m->qch), rd(pins + m->bank),
	    rd(cmu + m->mux + 0x4000), rd(cmu + m->div + 0x4000));
	/* The experiment builds accidentally added ~100 ms here, and in those builds
	 * the sensor streamed; the clean build with no delay does not. The clock
	 * chain apparently needs a long settle before the sensor powers up. */
	delay_for_interval(200, NSEC_PER_MSEC);
}

/* The stock dtbo power-up sequence for the imx787 switches the pin to its mclk
 * function only as the LAST step, after the rails and after reset release:
 * "s2mpg13_ldo12, ldo5, ldo4, ldo1, ldo3, ldo8, reset, mclk_on". The CMU clock
 * itself is enabled early (the clk trace shows that), but the clock only
 * reaches the sensor's XCLK pin once the pinmux flips. */
static void
mclk_pinmux_on(const struct mclk_info *m)
{
	rmw(pins + m->bank + 4, 1u, 0);
	rmw(pins + m->bank + 8, 0xfu, 0);                 /* pull none */
	rmw(pins + m->bank + 12, 0xfu, 1u);               /* the device tree's drive strength 1 */
	rmw(pins + m->bank, 0xfu, 0x2u);                /* pin 0, function 2: the clock */
	lynx_tlog("lynx_cam: mclk pinmux on: con 0x%x dat 0x%x (want fn2 in low nibble)\n", rd(pins + m->bank), rd(pins + m->bank + 4));
	/* Clock presence test: flip the pad to gpio input briefly and count DAT
	 * transitions over a fixed sample loop. Any toggling means the clock
	 * reaches the pad; a flat line means it never leaves the CMU. */
	if (0 && m == &mclk_main) {
		uint32_t save = rd(pins + m->bank);
		/* fn2 stays: the clock only drives the pad in function mode, so input
		 * mode sampling measured a floating pad. The exynos DAT register reads
		 * the pad level in any mode, so sample without touching CON. */
		delay_for_interval(20, NSEC_PER_USEC);
		uint32_t prev = (rd(pins + m->bank + 4) & 1u), trans = 0, ones = 0;
		for (unsigned i = 0; i < 20000; i++) {
			uint32_t v = rd(pins + m->bank + 4) & 1u;
			if (v != prev) {
				trans++;
				prev = v;
			}
			ones += v;
		}
		wr(pins + m->bank, save);
		lynx_tlog("lynx_cam: MCLK PINSAMPLE trans %u ones %u of 20000 (toggling means clock reaches the pad)\n", trans, ones);
		/* Positive control: drive the pad as a gpio output and toggle it in a
		 * busy loop - the sampler must see transitions, proving the DAT read
		 * path works on this pin. */
		{
			wr(pins + m->bank, (save & ~0xfu) | 1u);      /* output */
			uint32_t pv = 0, tr = 0;
			for (unsigned i = 0; i < 20000; i++) {
				uint32_t bit = i & 1u;
				rmw(pins + m->bank + 4, 1u, bit);
				uint32_t v = rd(pins + m->bank + 4) & 1u;
				if (v != pv) {
					tr++;
					pv = v;
				}
			}
			lynx_tlog("lynx_cam: MCLK POSCTL trans %u of 20000 (must be nonzero)\n", tr);
		}
		wr(pins + m->bank, save);
	}
}

static void
mclk_off(const struct mclk_info *m)
{
	rmw(pins + m->bank + 4, 1u, 0);
	rmw(pins + m->bank + 8, 0xfu, 1u);                /* mclk_off is pull-down */
	rmw(pins + m->bank + 12, 0xfu, 1u);
	rmw(pins + m->bank, 0xfu, 0x1u);                /* function 1, output low: the device tree's mclk_off */
	rmw(cmu + m->gate, 3u << 20, 0);
}

static void
reset_line(const struct i2c_bus *bus, unsigned pin, bool high)
{
	rmw(pins + bus->bank + 8, 0xfu << (pin * 4), 1u << (pin * 4));
	if (high) {
		rmw(pins + bus->bank + 4, 1u << pin, 0);
		rmw(pins + bus->bank, 0xfu << (4 * pin), 1u << (4 * pin));
		rmw(pins + bus->bank + 4, 0, 1u << pin);
	} else {
		rmw(pins + bus->bank + 4, 1u << pin, 0);
		rmw(pins + bus->bank, 0xfu << (4 * pin), 1u << (4 * pin));
	}
}

struct sensor_info {
	const char *name, *model;
	const struct i2c_bus *bus;
	const struct mclk_info *mclk;
	unsigned reset_pin;
	uint8_t rails[5], rail_delays_ms[5], rail_count;
	uint8_t final_delay_ms;
	const char *fwname;
	uint32_t link_id;
};
static const struct sensor_info sensors[] = {
	{ "main", "IMX787", &bus_main, &mclk_main, 2, { 5, 4, 1, 3, 8 }, { 1, 0, 1, 1, 1 }, 5, 1, "lynx-imx787.bin", 1 },
	{ "front", "IMX712", &bus_front, &mclk_front, 2, { 2, 7, 0, 0, 0 }, { 1, 1, 0, 0, 0 }, 2, 1, "lynx-imx712.bin", 4 },
	{ "ultrawide", "IMX712-UW", &bus_uw, &mclk_uw, 3, { 2, 6, 0, 0, 0 }, { 1, 1, 0, 0, 0 }, 2, 10, "lynx-imx712.bin", 6 },
};

static uint32_t final_delay_override;
static uint32_t bootarg_cam_sweep;
static uint32_t bootarg_cam_sensor = 1;

static bool hsi2c_write16v8(uint8_t addr, uint16_t reg, uint8_t val);
static bool hsi2c_read16v8(uint8_t addr, uint16_t reg, uint8_t *val, unsigned len);

/* Software-only MCLK hunt: the sensor's own frame counter 0x0005 increments only when
 * its PLL locks and the pixel pipeline runs, so it is a frequency detector needing no
 * scope. Sweep mux/div pairs, re-arm streaming each time, and watch it. */
static void
cam_mclk_sweep(const struct mclk_info *m)
{
	static const uint32_t muxes[6] = { 0, 1, 2, 3, 4, 5 };
	static const uint32_t divs[7] = { 0, 4, 9, 14, 15, 19, 29 };

	for (unsigned mi = 0; mi < 6; mi++) {
		for (unsigned di = 0; di < 7; di++) {
			uint8_t fc0 = 0, fc1 = 0, st = 0;

			rmw(cmu + m->mux, 7u, muxes[mi]);
			rmw(cmu + m->div, 0x1fu, divs[di]);
			delay_for_interval(2, NSEC_PER_MSEC);
			(void)hsi2c_write16v8(SENSOR_ADDR, 0x0100, 0);
			delay_for_interval(4, NSEC_PER_MSEC);
			(void)hsi2c_write16v8(SENSOR_ADDR, 0x0100, 1);
			delay_for_interval(40, NSEC_PER_MSEC);
			(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &fc0, 1);
			delay_for_interval(30, NSEC_PER_MSEC);
			(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &fc1, 1);
			(void)hsi2c_read16v8(SENSOR_ADDR, 0x0100, &st, 1);
			lynx_tlog("lynx_camcap: sweep mux%u div%u fc %02x->%02x stream %x\n",
			    muxes[mi], divs[di], fc0, fc1, st);
		}
	}
}

static const struct sensor_info *cam_s;
static uint32_t cam_link_id = 4;

static unsigned
mclk_quick_sample(const struct mclk_info *m)
{
	uint32_t last = rd(pins + m->bank + 4) & 1u, transitions = 0;

	for (unsigned i = 0; i < 2000; i++) {
		uint32_t now = rd(pins + m->bank + 4) & 1u;
		transitions += now != last;
		last = now;
	}
	return transitions;
}

static void
mclk_sample(const struct sensor_info *s)
{
	uint32_t last = (rd(pins + s->mclk->bank + 4) & 1u), ones = last, transitions = 0;

	for (unsigned i = 0; i < 20000; i++) {
		uint32_t now = rd(pins + s->mclk->bank + 4) & 1u;
		ones += now;
		transitions += now != last;
		last = now;
	}
	lynx_tlog("lynx_cam: %s mclk pin samples: %u/20000 high, %u transitions\n", s->name, ones, transitions);
}

/* The front sensor's pads cannot be bit-banged while USI2 is held in reset: diag10 proved that a
 * driven-low GPIO still reads high. Google's hsi2c driver owns those pads instead. This is the
 * polling subset of drivers/i2c/busses/i2c-exynos5.c, enough for power-on identification. */
static bool
hsi2c_wait(uint32_t (*pred)(uint32_t, uint32_t), uint32_t a, uint32_t b, unsigned spins)
{
	while (spins--) {
		if (pred(a, b)) {
			return true;
		}
		delay_for_interval(1, NSEC_PER_USEC);
	}
	return false;
}
static uint32_t pin_test_active, pin_test_last4, pin_test_last5, pin_test_scl, pin_test_mclk, pin_test_scl_ones, pin_test_mclk_ones;
static uint32_t hsi2c_fifo_not_full(uint32_t v, uint32_t unused) { (void)unused; return !(v & HSI2C_TX_FIFO_FULL); }
static uint32_t hsi2c_rx_ready(uint32_t v, uint32_t unused) { (void)unused; return !(v & HSI2C_RX_FIFO_EMPTY); }
static uint32_t hsi2c_done_pred(uint32_t isr, uint32_t fsr) { return (isr & HSI2C_INT_TRANSFER_DONE) && (fsr & HSI2C_TX_FIFO_EMPTY); }

struct usi_conf {
	uint32_t user_mux, ip_div, ipclk, pclk, rstnsync, qch, swconf_off;
	uint32_t bank;
};
/* USI2 -> hsi2c@10910000 (front sensor), USI1 -> hsi2c@10900000 (main sensor). */
static const struct usi_conf usi_front = {
	.user_mux = 0x660, .ip_div = 0x1814, .ipclk = 0x2070, .pclk = 0x2074,
	.rstnsync = 0x20cc, .qch = 0x3078, .swconf_off = 4, .bank = GPP4,
};
static const struct usi_conf usi_main = {
	.user_mux = 0x650, .ip_div = 0x1810, .ipclk = 0x2068, .pclk = 0x206c,
	.rstnsync = 0x20c8, .qch = 0x3074, .swconf_off = 0, .bank = GPP2,
};
static const struct usi_conf *usi_sel = &usi_front;

static void
hsi2c_front_clocks(void)
{
	/* PERIC0 NOC is 399.36/6 = 66.56 MHz and PERIC0 IP is 399.36 MHz in the stock clock
	 * driver. The USI divides IP by two for the hsi2c block's 199.68 MHz IP clock. */
	rmw(cmu + 0x10ec, 3u, 1u);                       /* CLKCMU_PERIC0_NOC: PLL_SHARED2_DIV2 */
	rmw(cmu + 0x18e8, 0xfu, 5u);                     /* /6 */
	rmw(cmu + 0x210c, 3u << 20, 3u << 20);
	rmw(cmu + 0x10e8, 3u, 1u);                       /* CLKCMU_PERIC0_IP: PLL_SHARED2_DIV2 */
	rmw(cmu + 0x18e4, 0xfu, 0u);                     /* /1 */
	rmw(cmu + 0x2108, 3u << 20, 3u << 20);

	rmw(cmu_peric0 + 0x800, 0x30000000u, 0);          /* no CMU_PERIC0 automatic clock gating */
	rmw(cmu_peric0 + 0x600, 1u << 4, 1u << 4);        /* NOC user mux: CLKCMU_PERIC0_NOC */
	rmw(cmu_peric0 + usi_sel->user_mux, 1u << 4, 1u << 4);   /* USI user mux: CLKCMU_PERIC0_IP */
	rmw(cmu_peric0 + usi_sel->ip_div, 0xfu, 1u);              /* IP clock /2 = 199.68 MHz */
	rmw(cmu_peric0 + usi_sel->rstnsync, 3u << 20, 3u << 20);  /* reset-synchronizer clock */
	rmw(cmu_peric0 + usi_sel->ipclk, 3u << 20, 3u << 20);     /* USI IPCLK */
	rmw(cmu_peric0 + usi_sel->pclk, 3u << 20, 3u << 20);      /* USI PCLK */
	rmw(cmu_peric0 + usi_sel->qch, 3u, 2u);                   /* QCH clock request */
	delay_for_interval(1, NSEC_PER_MSEC);
}

static void
hsi2c_front_init(void)
{
	uint32_t fs_div = 199680000u / (385000u * 16u);
	uint32_t fscl_h = ((9u * 199u) / ((fs_div + 1u) * 10u));
	uint32_t fscl_h_bits = ((0xffffffffu >> fscl_h) << fscl_h) & 0xffu;
	uint32_t start_hold = fscl_h ? fscl_h - 1u : 0;
	uint32_t start_bits = ((0xffffffffu >> start_hold) << start_hold) & 0xffu;

	hsi2c_front_clocks();
	rmw(sysreg_peric0 + usi_sel->swconf_off, 7u, 4u);           /* USI SW_CONF: I2C */
	wr(hsi2c2 + USI_CON, 0);                          /* release USI reset */
	delay_for_interval(100, NSEC_PER_USEC);

	/* Native pad ownership matches the stock working state: function 3, internal pull-ups. */
	rmw(pins + usi_sel->bank + 12, 0xffu, 0);
	rmw(pins + usi_sel->bank + 8, 0xffu, 0x33u);
	rmw(pins + usi_sel->bank, 0xffu, 0x33u);

	rmw(hsi2c2 + HSI2C_CTL, 0, HSI2C_SW_RST);
	rmw(hsi2c2 + HSI2C_CTL, HSI2C_SW_RST, 0);
	wr(hsi2c2 + HSI2C_TIMING_FS1, start_bits << 16);
	wr(hsi2c2 + HSI2C_TIMING_FS2, fscl_h_bits);
	wr(hsi2c2 + HSI2C_TIMING_FS3, fs_div << 16);
	wr(hsi2c2 + HSI2C_CTL, HSI2C_MASTER);
	rmw(hsi2c2 + HSI2C_CONF, 0, HSI2C_AUTO_MODE);
	lynx_tlog("lynx_cam: hsi2c2 regs ctl 0x%x conf 0x%x fs1 0x%x fs2 0x%x fs3 0x%x usi 0x%x swconf 0x%x\n",
	    rd(hsi2c2 + HSI2C_CTL), rd(hsi2c2 + HSI2C_CONF), rd(hsi2c2 + HSI2C_TIMING_FS1),
	    rd(hsi2c2 + HSI2C_TIMING_FS2), rd(hsi2c2 + HSI2C_TIMING_FS3), rd(hsi2c2 + USI_CON), rd(sysreg_peric0 + 4));
}

static bool
hsi2c_xfer(uint8_t addr, const uint8_t *out, unsigned out_len, uint8_t *in, unsigned in_len, bool final_stop)
{
	uint32_t ctl, auto_conf, trig = out_len ? out_len : in_len;
	unsigned pos = 0, spins;

	if (trig > 8) {
		trig = 8;
	}
	wr(hsi2c2 + HSI2C_TIMEOUT, rd(hsi2c2 + HSI2C_TIMEOUT) & ~HSI2C_TIMEOUT_EN);
	wr(hsi2c2 + HSI2C_TRAILING_CTL, 0xffffffu);
	wr(hsi2c2 + HSI2C_FIFO_CTL, HSI2C_RXFIFO_EN | HSI2C_TXFIFO_EN | (trig << 4) | (trig << 16));
	wr(hsi2c2 + HSI2C_INT_STATUS, rd(hsi2c2 + HSI2C_INT_STATUS));

	ctl = rd(hsi2c2 + HSI2C_CTL);
	if (in_len) {
		ctl = (ctl & ~HSI2C_TXCHON) | HSI2C_RXCHON;
	} else {
		ctl = (ctl & ~HSI2C_RXCHON) | HSI2C_TXCHON;
	}
	auto_conf = rd(hsi2c2 + HSI2C_AUTO_CONF) & ~0xffffu;
	auto_conf &= ~(HSI2C_READ_WRITE | HSI2C_STOP_AFTER_TRANS);
	if (in_len) {
		auto_conf |= HSI2C_READ_WRITE;
	}
	if (final_stop) {
		auto_conf |= HSI2C_STOP_AFTER_TRANS;
	}
	auto_conf |= in_len ? in_len : out_len;
	rmw(hsi2c2 + HSI2C_ADDR, 0x3ffu | (0x3ffu << 10) | (0xffu << 24), (7u << 24) | ((uint32_t)addr << 10));
	wr(hsi2c2 + HSI2C_CTL, ctl);
	wr(hsi2c2 + HSI2C_INT_ENABLE, HSI2C_INT_TRANSFER_DONE);
	wr(hsi2c2 + HSI2C_AUTO_CONF, auto_conf);
	wr(hsi2c2 + HSI2C_AUTO_CONF, auto_conf | HSI2C_MASTER_RUN);

	if (out_len) {
		for (spins = 200000; pos < out_len && spins; spins--) {
			if (!(rd(hsi2c2 + HSI2C_FIFO_STATUS) & HSI2C_TX_FIFO_FULL)) {
				wr(hsi2c2 + HSI2C_TX_DATA, out[pos++]);
			}
		}
		if (pos != out_len) {
			lynx_tlog("lynx_cam: hsi2c tx fifo stalled at %u/%u status 0x%x\n", pos, out_len,
			    rd(hsi2c2 + HSI2C_TRANS_STATUS));
			return false;
		}
		for (spins = 200000; spins; spins--) {
			uint32_t isr = rd(hsi2c2 + HSI2C_INT_STATUS), fsr = rd(hsi2c2 + HSI2C_FIFO_STATUS);
			if (hsi2c_done_pred(isr, fsr)) {
				break;
			}
			delay_for_interval(1, NSEC_PER_USEC);
		}
	} else {
		for (spins = 200000; pos < in_len && spins; spins--) {
			if (pin_test_active) {
				uint32_t n4 = rd(pins + GPP4 + 4) & 1u;
				uint32_t n5 = rd(pins + GPP5 + 4) & 1u;
				pin_test_scl += n4 != pin_test_last4;
				pin_test_scl_ones += n4;
				pin_test_mclk += n5 != pin_test_last5;
				pin_test_mclk_ones += n5;
				pin_test_last4 = n4;
				pin_test_last5 = n5;
			}
			if (!(rd(hsi2c2 + HSI2C_FIFO_STATUS) & HSI2C_RX_FIFO_EMPTY)) {
				in[pos++] = (uint8_t)rd(hsi2c2 + HSI2C_RX_DATA);
			} else {
				delay_for_interval(1, NSEC_PER_USEC);
			}
		}
	}
	if (spins == 0 || (in_len && pos != in_len)) {
		lynx_tlog("lynx_cam: hsi2c timeout: int 0x%x fifo 0x%x trans 0x%x auto 0x%x got %u\n",
		    rd(hsi2c2 + HSI2C_INT_STATUS), rd(hsi2c2 + HSI2C_FIFO_STATUS), rd(hsi2c2 + HSI2C_TRANS_STATUS),
		    rd(hsi2c2 + HSI2C_AUTO_CONF), pos);
		return false;
	}
	wr(hsi2c2 + HSI2C_INT_STATUS, rd(hsi2c2 + HSI2C_INT_STATUS));
	uint32_t trans = rd(hsi2c2 + HSI2C_TRANS_STATUS);
	if (trans & (HSI2C_NO_DEV | HSI2C_NO_DEV_ACK | HSI2C_TRANS_ABORT)) {
		lynx_tlog("lynx_cam: hsi2c addr 0x%x nack/abort trans 0x%x int 0x%x\n", addr, trans,
		    rd(hsi2c2 + HSI2C_INT_STATUS));
		return false;
	}
	return true;
}

static bool
hsi2c_probe_addr(uint8_t addr)
{
	uint8_t byte;
	return hsi2c_xfer(addr, NULL, 0, &byte, 1, true);
}

static bool
hsi2c_read16v8(uint8_t addr, uint16_t reg, uint8_t *data, unsigned count)
{
	uint8_t rr[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };
	if (!hsi2c_xfer(addr, rr, 2, NULL, 0, false)) {
		return false;
	}
	return hsi2c_xfer(addr, NULL, 0, data, count, true);
}

/* After a NACK the engine's state machine wedges and every later transfer
 * fails with it; a reset plus the mode registers brings it back. */
static void
hsi2c_recover(void)
{
	uint32_t fs_div = 199680000u / (385000u * 16u);
	uint32_t fscl_h = ((9u * 199u) / ((fs_div + 1u) * 10u));
	uint32_t fscl_h_bits = ((0xffffffffu >> fscl_h) << fscl_h) & 0xffu;
	uint32_t start_hold = fscl_h ? fscl_h - 1u : 0;
	uint32_t start_bits = ((0xffffffffu >> start_hold) << start_hold) & 0xffu;

	rmw(hsi2c2 + HSI2C_CTL, 0, HSI2C_SW_RST);
	rmw(hsi2c2 + HSI2C_CTL, HSI2C_SW_RST, 0);
	wr(hsi2c2 + HSI2C_TIMING_FS1, start_bits << 16);
	wr(hsi2c2 + HSI2C_TIMING_FS2, fscl_h_bits);
	wr(hsi2c2 + HSI2C_TIMING_FS3, fs_div << 16);
	wr(hsi2c2 + HSI2C_CTL, HSI2C_MASTER);
	rmw(hsi2c2 + HSI2C_CONF, 0, HSI2C_AUTO_MODE);
}

static bool
hsi2c_write16v8(uint8_t addr, uint16_t reg, uint8_t value)
{
	uint8_t out[3] = { (uint8_t)(reg >> 8), (uint8_t)reg, value };
	return hsi2c_xfer(addr, out, 3, NULL, 0, true);
}

static bool
camera_map_hsi2c(vm_offset_t base)
{
	if (cmu_peric0 == 0) {
		cmu_peric0 = ml_io_map(CMU_PERIC0, 0x8000);
	}
	if (sysreg_peric0 == 0) {
		sysreg_peric0 = ml_io_map(SYSREG_PERIC0, 0x1000);
	}
	hsi2c2 = ml_io_map(base, 0x1000);
	if (!cmu_peric0 || !sysreg_peric0 || !hsi2c2) {
		lynx_tlog("lynx_cam: could not map PERIC0 CMU/sysreg/hsi2c\n");
		return false;
	}
	return true;
}
static bool
camera_map_hsi2c2(void)
{
	return camera_map_hsi2c(HSI2C2_BASE);
}

static void
pin_drive_test(const struct i2c_bus *bus)
{
	for (unsigned pin = 0; pin < 2; pin++) {
		unsigned rise = 201;
		line(bus, pin, false);
		delay_for_interval(20, NSEC_PER_USEC);
		lynx_tlog("lynx_cam: pin%u driven low: dat 0x%x con 0x%x pud 0x%x\n", pin,
		    rd(pins + bus->bank + 4), rd(pins + bus->bank), rd(pins + bus->bank + 8));
		line(bus, pin, true);
		for (unsigned i = 0; i <= 200; i++) {
			if (line_in(bus, pin)) {
				rise = i;
				break;
			}
			delay_for_interval(1, NSEC_PER_USEC);
		}
		lynx_tlog("lynx_cam: pin%u released: high after %u us, dat 0x%x\n", pin, rise, rd(pins + bus->bank + 4));
	}
}

static unsigned
scan_bus(const struct sensor_info *s)
{
	unsigned count = 0;

	for (uint8_t addr = 0x08; addr < 0x78; addr++) {
		if (i2c_probe_addr(s->bus, addr)) {
			lynx_tlog("lynx_cam: %s scan: I2C address 0x%x acknowledges\n", s->name, addr);
			count++;
		}
	}
	lynx_tlog("lynx_cam: %s scan complete: %u addresses\n", s->name, count);
	return count;
}

static bool
sensor_power(const struct sensor_info *s, bool on)
{
	if (!slg_wake_and_check()) {
		return false;
	}
	if (on) {
		/* Stock truth from the clk/regulator/gpio trace: MCLK is prepared, enabled and
		 * rate-set BEFORE every rail, so by the time reset releases the clock has been
		 * stable for milliseconds. Sony sensors need XCLK present before XCLR releases;
		 * feeding it only afterwards leaves the sensor clocked wrong forever. */
		mclk_on(s->mclk);
		/* XCLR must be driven low BEFORE the rails ramp and held there, so the
		 * sensor's internal power-on reset runs with the reset asserted. On stock
		 * the pin is low from the previous power-down; in a fresh xnu boot its
		 * state is undefined without this. */
		reset_line(s->bus, s->reset_pin, false);
		delay_for_interval(1, NSEC_PER_MSEC);
		if (!camio_rail(true)) {
			return false;
		}
		delay_for_interval(1, NSEC_PER_MSEC);
		for (unsigned i = 0; i < s->rail_count; i++) {
			if (!slg_rail(s->rails[i], true)) {
				return false;
			}
			delay_for_interval(s->rail_delays_ms[i], NSEC_PER_MSEC);
		}
		if (s->mclk == &mclk_front && mclk_mux_sel == 0 && mclk_div_sel == 0 && bootarg_cam_mclk_touch && !bootarg_cam_mclk_pll) {
			/* The direct oscclk path never reaches the pad on this phone (the pin
			 * comparison proved the clock dead while SCL toggled). Sweep the parent/
			 * divider space once per boot and keep the first combination that makes
			 * the pad toggle; ~25 MHz is close enough to the sensor's 24.576 MHz. */
			static const uint8_t trials[][3] = {
				{ 0, 0, 0 }, { 0, 0, 1 }, { 0, 0, 2 }, { 3, 31, 0 }, { 3, 31, 1 }, { 1, 15, 0 }, { 2, 15, 0 }, { 4, 15, 0 }, { 5, 7, 0 },
			};
			for (unsigned t = 0; t < sizeof(trials) / sizeof(trials[0]); t++) {
				rmw(cmu + s->mclk->mux, 7u, trials[t][0]);
				rmw(cmu + s->mclk->div, 0x1fu, trials[t][1]);
				if (trials[t][2] == 0) {
					wr(cmu + s->mclk->gate, 3u << 20);                       /* manual+enable */
				} else if (trials[t][2] == 1) {
					wr(cmu + s->mclk->gate, 2u << 20);                       /* bit21 only */
				} else {
					wr(cmu + s->mclk->gate, 1u << 20);                       /* bit20 only */
				}
				delay_for_interval(100, NSEC_PER_USEC);
				unsigned tr = mclk_quick_sample(s->mclk);
				lynx_tlog("lynx_cam: mclk trial mux %u div %u gm %u: %u transitions\n", trials[t][0], trials[t][1], trials[t][2], tr);
				if (tr > 5) {
					mclk_mux_sel = trials[t][0];
					mclk_div_sel = trials[t][1];
					break;
				}
			}
		}
		/* Stock dtbo order: rails, then reset release, and only THEN the mclk
		 * pinmux. The sensor boots its own state machine clockless and picks up
		 * XCLK when it appears; feeding the clock before reset is explicitly not
		 * what the retail sequence does. */
		reset_line(s->bus, s->reset_pin, true);
		delay_for_interval(1, NSEC_PER_MSEC);
		mclk_pinmux_on(s->mclk);
		delay_for_interval(1, NSEC_PER_MSEC);
		lynx_tlog("lynx_cam: %s reset pin dat 0x%x con 0x%x\n", s->name, rd(pins + s->bus->bank + 4), rd(pins + s->bus->bank));
		delay_for_interval(final_delay_override ? final_delay_override : s->final_delay_ms, NSEC_PER_MSEC);
		return true;
	}

	mclk_off(s->mclk);
	delay_for_interval(1, NSEC_PER_MSEC);
	reset_line(s->bus, s->reset_pin, false);
	delay_for_interval(1, NSEC_PER_MSEC);
	for (int i = (int)s->rail_count - 1; i >= 0; i--) {
		(void)slg_rail(s->rails[i], false);
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	(void)camio_rail(false);
	return true;
}

static void
sensor_probe(const struct sensor_info *s)
{
	uint8_t id[2] = { 0, 0 }, zero[2] = { 0, 0 };
	bool ack;

	if (!sensor_power(s, true)) {
		lynx_tlog("lynx_cam: %s: power-up failed; trying to power down\n", s->name);
		(void)sensor_power(s, false);
		return;
	}
	lynx_tlog("lynx_cam: %s powered: SCL %d SDA %d, address 0x1a probe %s\n", s->name,
	    line_in(s->bus, s->bus->scl_pin), line_in(s->bus, s->bus->sda_pin),
	    i2c_probe_addr(s->bus, SENSOR_ADDR) ? "ack" : "nack");
	{
		static const uint8_t addrs[] = { 0x10, 0x1a, 0x20, 0x34, 0x36 };
		for (unsigned ai = 0; ai < sizeof(addrs); ai++) {
			if (i2c_probe_addr(s->bus, addrs[ai])) {
				lynx_tlog("lynx_cam: %s: I2C address 0x%x acknowledges\n", s->name, addrs[ai]);
			}
		}
	}
	ack = i2c_read16v8(s->bus, SENSOR_ADDR, 0x0016, id, 2);
	if (ack) {
		lynx_tlog("lynx_cam: %s (%s): sensor model id 0x%02x%02x at I2C 0x1a\n", s->name, s->model, id[0], id[1]);
	} else {
		lynx_tlog("lynx_cam: %s (%s): no answer at I2C 0x1a register 0x0016\n", s->name, s->model);
	}
	if (i2c_read16v8(s->bus, SENSOR_ADDR, 0x0000, zero, 2)) {
		lynx_tlog("lynx_cam: %s: registers 0x0000/1 read 0x%02x%02x\n", s->name, zero[0], zero[1]);
	}
	(void)sensor_power(s, false);
	lynx_tlog("lynx_cam: %s powered down after the probe\n", s->name);
}


/* ---------------------------------------------------------------------------
 * First raw-frame diagnostic (boot-arg lynx_camcap=1): the front IMX712,
 * CSIS link 4, four D-PHY lanes, CSIS WDMA context 0 channel 0. This is not
 * the final camera driver: it is a bounded power/register/DMA proof built
 * from the Omarchy gs201 CSIS and DC-PHY drivers and from the mode/PHY data
 * extracted privately from the phone's own camera HAL.
 */

#define PMU_BASE                0x18060000ull
#define PMU_CSIS_CONFIG         0x2400u
#define PMU_CSIS_STATUS         0x2404u
#define PMU_PHY_CTRL_DCPHY      0x3ebcu
#define CMU_CSIS                0x1a400000ull
#define CSIS_SYSREG             0x1a420000ull
#define CSIS_LINK0              0x1a440000ull
#define CSIS_LINK4              0x1a480000ull
#define CSIS_EBUF               0x1a4c0000ull
#define CSIS_DMA                0x1a4d0000ull
#define CSIS_PHY                0x1a4f0000ull
#define CSIS_WDMA_CTX0          0x1000u                          /* stock io_history: ctrl/ints at +0x1000/+0x1408 */
#define CSIS_WDMA_CH0           0x0000u

#define CLK_CON_MUX_CIS_NOC     0x1048u
#define CLK_CON_DIV_CIS_NOC     0x1844u
#define CLK_CON_GAT_CIS_NOC     0x206cu
#define CMU_CSIS_USER_MUX       0x0600u

#define FRAME_W                 2312u
#define FRAME_H                 1304u
/* The WDMA wants each line stride 64-byte aligned (Omarchy CAM4): 2630 bytes
 * of packed RAW10 become 2688 bytes a line. The 4 MiB allocation still holds it.
 */
#define FRAME_STRIDE            ((FRAME_W * 10 / 8 + 63) & ~63u)
#define FRAME_SIZE              (FRAME_STRIDE * FRAME_H)
#define FRAME_ALLOC             0x400000u


static int cam_smc4(uint64_t command, uint64_t a1, uint64_t a2, uint64_t a3);

#define PMU_PDP_CONFIG          0x2480u
#define PMU_PDP_STATUS          0x2484u
#define S2MPU_CSIS0             0x1a520000ull
#define S2MPU_CSIS1             0x1a550000ull
#define SYSMMU_CSIS0            0x1a510000ull
#define SYSMMU_CSIS1            0x1a540000ull

static int
cam_pmu_write(uint64_t pa, uint32_t value)
{
	return cam_smc4(0x82000504ULL, pa, 1, value);       /* SMC_CMD_PRIV_REG, write */
}

static int
cam_pmu_set_atomic(uint32_t offset, unsigned int bit)
{
	return cam_pmu_write(PMU_BASE + (offset | 0xc000u), bit);
}

static int
cam_pmu_clr_atomic(uint32_t offset, unsigned int bit)
{
	return cam_pmu_write(PMU_BASE + (offset | 0x8000u), bit);
}

static bool
cam_domain_on(vm_offset_t pmu, uint32_t cfg, uint32_t status, uint32_t smc_id, const char *name)
{
	if (!(rd(pmu + status) & 1)) {
		lynx_tlog("lynx_camcap: %s power-on SMC write err %d\n", name, cam_pmu_set_atomic(cfg, 0));
		for (int i = 0; i < 1000 && !(rd(pmu + status) & 1); i++) {
			delay_for_interval(1, NSEC_PER_MSEC);
		}
		lynx_tlog("lynx_camcap: %s power-on status 0x%x, TZPC restore %d\n",
		    name, rd(pmu + status), cam_smc4(0x82000410ULL, 1, smc_id, 2));
	}
	return (rd(pmu + status) & 1) != 0;
}

static void
cam_s2mpu_open(void)
{
	static const uint64_t blocks[2] = { S2MPU_CSIS0, S2MPU_CSIS1 };

	/* CTRL0 = 0 passes everything, as the AoC driver does for its v8 blocks. The
	 * capture is a local hardware diagnostic; a production driver must instead
	 * describe only its frame buffer to the protection unit.
	 */
	for (unsigned int i = 0; i < 2; i++) {
		vm_offset_t s = ml_io_map(blocks[i], 0x1000);
		uint32_t before;

		if (!s) {
			lynx_tlog("lynx_camcap: could not map s2mpu_csis%u\n", i);
			continue;
		}
		uint32_t level = 1;
		PE_parse_boot_argn("cam_s2mpu", &level, sizeof(level));
		lynx_tlog("lynx_camcap: s2mpu_csis%u VERSION 0x%x, FAULT_STATUS 0x%x%s\n", i,
		    rd(s + 0x60), rd(s + 0x2000), level < 2 ? " (read-only)" : "");
		if (level >= 2) {
			before = rd(s);
			if (before & 1) {
				wr(s, 0);
			}
			lynx_tlog("lynx_camcap: s2mpu_csis%u CTRL0 0x%x -> 0x%x\n", i, before, rd(s));
		}
	}
}

static uint16_t
le16p(const uint8_t *p)
{
	return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t
le32p(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int
cam_smc4(uint64_t command, uint64_t a1, uint64_t a2, uint64_t a3)
{
#if defined(__arm64__) || defined(__aarch64__)
	register uint64_t x0 __asm__("x0") = command;
	register uint64_t x1 __asm__("x1") = a1;
	register uint64_t x2 __asm__("x2") = a2;
	register uint64_t x3 __asm__("x3") = a3;
	register uint64_t x4 __asm__("x4") = 0;
	register uint64_t x5 __asm__("x5") = 0;
	register uint64_t x6 __asm__("x6") = 0;
	register uint64_t x7 __asm__("x7") = 0;

	__asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4), "+r" (x5), "+r" (x6),
	    "+r" (x7) : : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	return (int32_t)x0;
#else
	(void)command, (void)a1, (void)a2, (void)a3;
	return -1;
#endif
}

static bool
cam_write_table(const uint8_t *table, uint32_t count)
{
	for (uint32_t i = 0; i < count; i++) {
		uint16_t reg = le16p(table + 4 * i);
		uint8_t val = table[4 * i + 2];

		if (!hsi2c_write16v8(SENSOR_ADDR, reg, val)) {
			lynx_tlog("lynx_camcap: sensor table write %u failed at 0x%04x=0x%02x\n", i, reg, val);
			return false;
		}
		if (table[4 * i + 3]) {
			delay_for_interval(table[4 * i + 3], NSEC_PER_MSEC);
		}
		delay_for_interval(150, NSEC_PER_USEC);    /* match stock's ~150us inter-write spacing */
	}
	return true;
}

/* The captured retail sequence: every single write the stock kernel makes to
 * the main sensor before stream-on, in order, recovered by a kprobe on the
 * lwis i2c_write. The extracted OSCS table is missing 377 registers including
 * the sensor PLL programming (0x0303/0x0306/0x0307 read zero in it), which is
 * why the sensor never emitted a packet no matter how exact the receiver was.
 * Entries are big-endian 16-bit register plus one value byte; the stream-on
 * write itself is excluded and done by the caller. */
static bool
cam_replay_stock(void)
{
	uint64_t size = 0;
	const uint8_t *fw = hakios_image_file("fw", "lynx-imx787-stock.bin", &size, NULL);

	if (!fw || size < 12 || le32p(fw) != 0x494d5838) {
		return false;
	}
	uint32_t count = le16p(fw + 4);
	const uint8_t *pos = fw + 8;
	uint32_t done = 0;
	for (uint32_t i = 0; i < count; i++) {
		uint16_t reg = (pos[0] << 8) | pos[1];
		uint8_t val = pos[2];
		pos += 3;
		if (reg == 0x0100) {
			break;
		}
		if (reg == 0xffff) {
			delay_for_interval(val ? val : 1, NSEC_PER_MSEC);
			continue;
		}
		/* The capture includes writes the sensor NACKs (the HAL's read-only
		 * status pings come back as writes in the kprobe): keep going. */
		if (!hsi2c_write16v8(SENSOR_ADDR, reg, val)) {
			lynx_tlog("lynx_camcap: stock replay nack at 0x%x (ignored)\n", reg);
			hsi2c_recover();
		}
		done++;
	}
	lynx_tlog("lynx_camcap: stock sequence replayed: %u writes\n", done);
	{
		/* Verify the expanded batch landed: read back a few 0xccNN region regs.
		 * If they mismatch, the batch is a window/FIFO write needing a real
		 * single-transaction multi-byte write instead. */
		static const uint16_t batch_regs[] = { 0xcc00, 0xcc10, 0xcd00, 0xd000, 0xdb00 };
		for (unsigned i = 0; i < sizeof(batch_regs)/sizeof(batch_regs[0]); i++) {
			uint8_t v = 0;
			int ok = hsi2c_read16v8(SENSOR_ADDR, batch_regs[i], &v, 1);
			lynx_tlog("lynx_camcap: batchreg %04x = %02x (ok %d)\n", batch_regs[i], v, ok);
		}
	}
	return done != 0;
}

/* The Omarchy OSCS v1 sensor file. Register entries are four bytes: little-endian
 * 16-bit address, 8-bit value and an unused delay byte. The extractor removes the
 * streaming write; this diagnostic writes 0x0100=1 itself after the receiver is ready.
 */
static bool
cam_load_imx712(uint32_t *link_freq, const char *fwname)
{
	uint64_t size = 0;
	const uint8_t *fw = hakios_image_file("fw", fwname, &size, NULL);
	uint32_t modes, init_off, init_count, mode_off, mode_count;

	if (!fw || size < 56 || le32p(fw) != 0x5343534f || le16p(fw + 4) != 1) {
		lynx_tlog("lynx_camcap: fw/lynx-imx712.bin missing or not OSCS v1\n");
		return false;
	}
	modes = le16p(fw + 6);
	init_off = le32p(fw + 20);
	init_count = le32p(fw + 24);
	if (!modes || (le16p(fw + 8) != 0x712 && le16p(fw + 8) != 0x787) || init_off + init_count * 4 > size) {
		lynx_tlog("lynx_camcap: fw/lynx-imx712.bin has an unexpected header\n");
		return false;
	}
	mode_off = le32p(fw + 28 + 20);
	mode_count = le32p(fw + 28 + 24);
	if (mode_off + mode_count * 4 > size) {
		lynx_tlog("lynx_camcap: fw/lynx-imx712.bin has a truncated mode table\n");
		return false;
	}
	lynx_tlog("lynx_camcap: fw mode %ux%u\n", le16p(fw + 28), le16p(fw + 30));
	*link_freq = le32p(fw + 28 + 12);
	lynx_tlog("lynx_camcap: programming IMX712: %u init writes, %u mode writes, link frequency %u Hz\n",
	    init_count, mode_count, *link_freq);
	if (!cam_write_table(fw + init_off, init_count)) {
		return false;
	}
	if (!cam_write_table(fw + mode_off, mode_count)) {
		return false;
	}
	return true;
}

/* ODPH v1, the compact DC-PHY settings file extracted by the same tool. */
struct cam_phy_settings {
	const uint8_t *ops;
	const uint8_t *rates;
	uint16_t nops, nrates;
	uint8_t cols;
	uint32_t min_rate, max_rate;
};

static bool
cam_phy_section(const uint8_t *fw, uint64_t size, unsigned int kind, struct cam_phy_settings *out)
{
	const uint8_t *pos;

	if (!fw || size < 12 || le32p(fw) != 0x4850444f || le16p(fw + 4) != 1) {
		return false;
	}
	pos = fw + 12;
	for (unsigned int s = 0; s < le16p(fw + 6); s++) {
		uint8_t type, cols;
		uint16_t nops, nrates;
		uint32_t minr, maxr;
		uint64_t need;

		if ((uint64_t)(pos - fw) + 16 > size) {
			return false;
		}
		type = pos[0];
		cols = pos[1];
		nops = le16p(pos + 2);
		nrates = le16p(pos + 4);
		minr = le32p(pos + 8);
		maxr = le32p(pos + 12);
		pos += 16;
		need = (uint64_t)nops * 12 + (uint64_t)nrates * (4 + 4 * cols);
		if ((uint64_t)(pos - fw) + need > size) {
			return false;
		}
		if (type == kind) {
			out->ops = pos;
			out->rates = pos + (uint64_t)nops * 12;
			out->nops = nops;
			out->nrates = nrates;
			out->cols = cols;
			out->min_rate = minr;
			out->max_rate = maxr;
			return nrates != 0;
		}
		pos += need;
	}
	return false;
}

static void
cam_phy_update(vm_offset_t base, uint32_t mask, uint32_t value)
{
	wr(base, (rd(base) & ~mask) | (value & mask));
}

static void
cam_phy_block(const struct cam_phy_settings *set, const uint8_t *row, unsigned int block, vm_offset_t base)
{
	for (unsigned int i = 0; i < set->nops; i++) {
		const uint8_t *op = set->ops + i * 12;
		uint32_t value = le32p(op + 4), mask = le32p(op + 8);

		if (op[0] != block) {
			continue;
		}
		if (op[1] == 0) {
			wr(base + le16p(op + 2), value);
		} else if (op[1] == 1) {
			cam_phy_update(base + le16p(op + 2), mask, value);
		} else if (op[1] == 2 && value < set->cols) {
			cam_phy_update(base + le16p(op + 2), mask, le32p(row + 4 * value));
		}
	}
}

/* The main sensor's dcphy program, transcribed write-for-write from the clean
 * kprobe capture of a working retail stream-on (the capture was never polluted;
 * the earlier "garbage" verdict was itself the error). Truth for link 1:
 * bias block first, then lane blocks at phy+0x1c00 (data), 0x1d00 (clock),
 * 0x1e00 (data) - a two-data-lane configuration matching the sensor's 0x0114=2.
 * Each lane writes +0x00=1 FIRST and the rest after; the two +0x30 writes are
 * the HAL's settle modify operations (val 9 then 0). */
static void
cam_phy_lane_stock(vm_offset_t lane)
{
	wr(lane + 0x00, 1);
	wr(lane + 0x04, 0x1450);
	wr(lane + 0x08, 0x9);
	wr(lane + 0x0c, 0x82b8);
	wr(lane + 0x10, 0x1);
	wr(lane + 0x14, 0x8600);
	wr(lane + 0x18, 0x4000);
	wr(lane + 0x1c, 0x200);
	wr(lane + 0x20, 0x638);
	wr(lane + 0x24, 0x40);
	wr(lane + 0x30, 0x9);
	wr(lane + 0x34, 0x32);
	wr(lane + 0x64, 0x1503);
	wr(lane + 0x68, 0x32);
}

static void
cam_phy_slave0_stock(vm_offset_t phy)
{
	wr(phy + 0x1000, 0x10);
	wr(phy + 0x1004, 0x110);
	wr(phy + 0x1008, 0x3223);
	wr(phy + 0x100c, 0x0);
	wr(phy + 0x1010, 0x40);
	cam_phy_lane_stock(phy + 0x1c00);
	cam_phy_lane_stock(phy + 0x1d00);
	cam_phy_lane_stock(phy + 0x1e00);
	lynx_tlog("lynx_camcap: link1 phy truth program done\n");
}

static bool
cam_phy_on(vm_offset_t phy, vm_offset_t sysreg, vm_offset_t pmu, unsigned int lanes, uint32_t lane_rate_hz)
{
	uint64_t fwsize = 0;
	const uint8_t *fw = hakios_image_file("fw", "lynx-dcphy.bin", &fwsize, NULL);
	struct cam_phy_settings set;
	const uint8_t *row = NULL;
	uint32_t rate = lane_rate_hz / 1000000;
	vm_offset_t linkbase = phy + 0x2b00;                 /* link 4's two-lane slave */
	uint32_t reset_mask = (1u << 4) | (1u << 1);  /* slave 4 for the front link, slave 1 for the main (imx787/cs1 phy, dtbo reset bit 1) */

	if (!cam_phy_section(fw, fwsize, 0, &set)) {
		lynx_tlog("lynx_camcap: fw/lynx-dcphy.bin missing or has no D-PHY section\n");
		return false;
	}
	if (rate < set.min_rate || rate > set.max_rate) {
		lynx_tlog("lynx_camcap: lane rate %u Mbps outside ODPH %u-%u\n", rate, set.min_rate, set.max_rate);
		return false;
	}
	for (int i = set.nrates - 1; i >= 0; i--) {
		const uint8_t *r = set.rates + (uint64_t)i * (4 + 4 * set.cols);
		if (le32p(r) <= rate) {
			row = r + 4;
			break;
		}
	}
	if (!row) {
		row = set.rates + 4;
	}
	lynx_tlog("lynx_camcap: ODPH D-PHY: %u operations, rate %u Mbps, row rate %u Mbps\n",
	    set.nops, rate, le32p(row - 4));

	/* PMU PHY_CTRL bit 0 set bypasses isolation; the paired slaves then come out of reset. */
	int32_t iso_off = 0;
	(void)PE_parse_boot_argn("cam_isooff", &iso_off, sizeof(iso_off));
	if (iso_off) {
		lynx_tlog("lynx_camcap: PHY isolation CLEAR SMC err %d\n", cam_pmu_clr_atomic(PMU_PHY_CTRL_DCPHY, 0));
	} else {
		lynx_tlog("lynx_camcap: PHY isolation SMC err %d\n", cam_pmu_set_atomic(PMU_PHY_CTRL_DCPHY, 0));
	}
	lynx_tlog("lynx_camcap: PHY isolation write done, pmu 0x%x\n", rd(pmu + PMU_PHY_CTRL_DCPHY));
	rmw(sysreg + 0x500, 0, reset_mask);
	lynx_tlog("lynx_camcap: PHY reset write done, sysreg 0x%x\n", rd(sysreg + 0x500));
	delay_for_interval(200, NSEC_PER_USEC);

	/* link 4: clock at +0x2b00, data lanes at +0x2c00/2d00 and then the paired slave's +0x2e00/2f00. */
	lynx_tlog("lynx_camcap: PHY lane-off clock write\n");
	wr(linkbase, 0);
	lynx_tlog("lynx_camcap: PHY lane-off clock done\n");
	for (unsigned int i = 0; i < lanes; i++) {
		lynx_tlog("lynx_camcap: PHY lane-off data%u write\n", i);
		wr(linkbase + (i + 1) * 0x100, 0);
		lynx_tlog("lynx_camcap: PHY lane-off data%u done\n", i);
	}
	delay_for_interval(200, NSEC_PER_USEC);
	lynx_tlog("lynx_camcap: PHY bias block start\n");
	cam_phy_block(&set, row, 0, phy + 0x1000);
	lynx_tlog("lynx_camcap: PHY clock lane block start\n");
	cam_phy_block(&set, row, 2, linkbase);
	for (unsigned int i = 0; i < lanes; i++) {
		lynx_tlog("lynx_camcap: PHY data lane%u block start\n", i);
		cam_phy_block(&set, row, 1, linkbase + (i + 1) * 0x100);
		lynx_tlog("lynx_camcap: PHY data lane%u block done\n", i);
	}
	delay_for_interval(200, NSEC_PER_USEC);
	if (cam_s == &sensors[0]) {
		cam_phy_slave0_stock(phy);
		delay_for_interval(200, NSEC_PER_USEC);
	}
	lynx_tlog("lynx_camcap: PHY on: isolation 0x%x reset 0x%x lane0 TIME_CON0 0x%x\n",
	    rd(pmu + PMU_PHY_CTRL_DCPHY), rd(sysreg + 0x500), rd(linkbase + 0x100 + 0x30));
	return true;
}

#define SYSMMU_CTRL             0x000u
#define SYSMMU_CTRL_ENABLE      1u
#define SYSMMU_CTRL_BLOCK       2u
#define SYSMMU_VM_CTRL          0x8000u
#define SYSMMU_VM_FLPT_BASE     0x800cu
#define SYSMMU_VM_ALL_INV       0x8010u
#define SYSMMU_VID_ENABLE       1u
#define SYSMMU_VID_STALL        8u
#define SYSMMU_SECT             2u
#define SYSMMU_SHAREABLE        0x40u
#define SYSMMU_LV1_ENTRIES      65536u
#define SYSMMU_LV1_SIZE         (SYSMMU_LV1_ENTRIES * 4u)
#define SYSMMU_SECTION          0x100000u

/* The WDMA has only 32 address bits while Lynx DRAM is above 4 GiB. Give each
 * CSIS SysMMU the same small VID0 translation: the frame's low32 IOVA sections
 * to their real physical sections. The frame base is aligned to 1 MiB first.
 */
static bool
cam_sysmmu_frame_map(vm_offset_t mmu, vm_offset_t table, uint64_t table_pa, uint64_t frame_pa, const char *name)
{
	uint32_t before = rd(mmu + SYSMMU_CTRL);
	uint32_t version = rd(mmu + 0x34);
	uint32_t iova = (uint32_t)frame_pa;
	uint32_t sections = (FRAME_SIZE + SYSMMU_SECTION - 1) / SYSMMU_SECTION;

	if ((iova >> 20) + sections > SYSMMU_LV1_ENTRIES) {
		lynx_tlog("lynx_camcap: sysmmu_%s: IOVA 0x%x wraps the 32-bit window\n", name, iova);
		return false;
	}
	for (uint32_t i = 0; i < sections; i++) {
		uint32_t index = (iova >> 20) + i;
		uint64_t pa = frame_pa + (uint64_t)i * SYSMMU_SECTION;
		*(volatile uint32_t *)(table + 4 * index) = (uint32_t)(pa >> 4) | SYSMMU_SECT | SYSMMU_SHAREABLE;
	}
	clean_dcache(table, SYSMMU_LV1_SIZE, FALSE);

	wr(mmu + SYSMMU_CTRL, before | SYSMMU_CTRL_BLOCK);
	wr(mmu + SYSMMU_VM_FLPT_BASE, (uint32_t)(table_pa >> 12));
	wr(mmu + SYSMMU_VM_ALL_INV, 1);
	wr(mmu + SYSMMU_VM_CTRL, SYSMMU_VID_STALL | SYSMMU_VID_ENABLE);
	wr(mmu + SYSMMU_CTRL, before | SYSMMU_CTRL_ENABLE);
	__asm__ volatile ("dsb sy" ::: "memory");
	lynx_tlog("lynx_camcap: sysmmu_%s: version 0x%x ctrl 0x%x->0x%x vmctrl 0x%x flpt 0x%x iova 0x%x sections %u\n",
	    name, version, before, rd(mmu + SYSMMU_CTRL), rd(mmu + SYSMMU_VM_CTRL),
	    rd(mmu + SYSMMU_VM_FLPT_BASE), iova, sections);
	return (rd(mmu + SYSMMU_CTRL) & SYSMMU_CTRL_ENABLE) != 0;
}

static void
cam_clock_on(vm_offset_t cmu_csis)
{
	lynx_tlog("lynx_cam: BOOT pll con0 lf/sh0/1/2/3/spare: %x %x %x %x %x %x; mux/div/gate/qch/dbgmux/dbgdiv raw %x/%x/%x/%x/%x/%x\n",
	    rd(cmu + 0x100), rd(cmu + 0x140), rd(cmu + 0x180), rd(cmu + 0x1c0), rd(cmu + 0x200), rd(cmu + 0x240),
	    rd(cmu + 0x1014), rd(cmu + 0x1818), rd(cmu + 0x203c), rd(cmu + 0x3008), rd(cmu + 0x5014), rd(cmu + 0x5818));
	/* The shared PLLs come up disabled (con0 bit31 clear) in this boot chain,
	 * so every CLKCMU parent collapses to oscclk and CSIS_NOC runs at ~2.6 MHz:
	 * far too slow for the 4-lane data path. Lock SHARED2 at 832 MHz so
	 * shared2_div2/5 gives ~83 MHz, matching stock's ~80 MHz NOC clock. */
	{
		uint32_t con0 = rd(cmu + 0x1c0);              /* PLL_CON0_PLL_SHARED2 */
		if (!(con0 & (1u << 31))) {
			wr(cmu + 0x1cc, (32u << 16) | (1u << 8) | 0);   /* CON3: mdiv 32, pdiv 1, sdiv 0 -> 832 MHz */
			wr(cmu + 0x1c0, (1u << 31) | 0x10u);        /* enable + keep the PLL output mux set */
			for (int i = 0; i < 2000 && !(rd(cmu + 0x1c0) & (1u << 29)); i++) {
				delay_for_interval(1, NSEC_PER_USEC);
			}
			lynx_tlog("lynx_cam: pll_shared2 con0 %x con3 %x lock %s\n", rd(cmu + 0x1c0), rd(cmu + 0x1cc),
			    (rd(cmu + 0x1c0) & (1u << 29)) ? "yes" : "NO");
		}
	}
	uint32_t before_mux = rd(cmu + CLK_CON_MUX_CIS_NOC);
	uint32_t before_div = rd(cmu + CLK_CON_DIV_CIS_NOC);
	uint32_t before_gate = rd(cmu + CLK_CON_GAT_CIS_NOC);
	uint32_t before_user = rd(cmu_csis + CMU_CSIS_USER_MUX);

	/* CSIS_NOC: PLL_SHARED2_DIV2 (parent 5) /1, then ungate it. Parent 5 is the
	 * fixed 400 MHz choice of this mux.
	 * The Q-channels in CMU_CSIS gate themselves; the user mux chooses CMU_TOP's clock.
	 */
	rmw(cmu + CLK_CON_MUX_CIS_NOC, 7, 5);
	for (int i = 0; i < 1000 && (rd(cmu + CLK_CON_MUX_CIS_NOC) & (1u << 16)); i++) {
		delay_for_interval(1, NSEC_PER_USEC);
	}
	/* Stock's CSIS clock chain, measured on the retail kernel through debugfs:
	 * shared2 (798.72 MHz) /2 fixed = 399.36, CLKCMU divider register 2 (/3) =
	 * 133.12 MHz into CMU_CSIS, internal /2 = the 66.56 MHz NOCP the blocks run
	 * at. The boot divider value 5 halves that to 33 MHz: too slow to drain four
	 * 906 Mbps lanes. */
	rmw(cmu + CLK_CON_DIV_CIS_NOC, 0xfu, 2u);
	for (int i = 0; i < 1000 && (rd(cmu + CLK_CON_DIV_CIS_NOC) & (1u << 16)); i++) {
		delay_for_interval(1, NSEC_PER_USEC);
	}
	rmw(cmu + CLK_CON_GAT_CIS_NOC, 0, 3u << 20);
	rmw(cmu_csis + CMU_CSIS_USER_MUX, 1u << 4, 1u << 4);
	/* The single DT clock is the CSIS NOC source, but the diagnostic touches the link
	 * wrappers, EBUF, WDMA and sysreg directly. Force their leaf clocks and request the
	 * matching QCHs; otherwise the first PHY lane store aborts the SoC. */
	/* Every MIPI PHY link wrapper, not just 4 and 5: the main sensor's lanes
	 * live in slave 1, and an unclocked wrapper silently drops the lane writes
	 * (the readback stays zero). */
	static const uint32_t csis_gates[] = {
		0x2014,                         /* C2_CSIS */
		0x2018,                         /* CSIS DMA */
		0x201c,                         /* EBUF */
		0x206c, 0x2070, 0x2074, 0x2078, 0x207c, 0x2080, 0x2084, 0x2088,
		0x2118,                         /* SYSREG */
	};
	static const uint32_t csis_qchs[] = {
		0x3050, 0x3054, 0x3058,         /* C2/CSIS DMA/EBUF */
		0x30b0, 0x30b4, 0x30b8, 0x30bc, 0x30c0, 0x30c4, 0x30c8, 0x30cc,
		0x3100, 0x3120,                 /* host interface/SYSREG */
	};
	for (unsigned int i = 0; i < sizeof(csis_gates) / sizeof(csis_gates[0]); i++) {
		rmw(cmu_csis + csis_gates[i], 3u << 20, 3u << 20);
	}
	for (unsigned int i = 0; i < sizeof(csis_qchs) / sizeof(csis_qchs[0]); i++) {
		rmw(cmu_csis + csis_qchs[i], 6u, 6u);
	}
	delay_for_interval(1000, NSEC_PER_USEC);
	lynx_tlog("lynx_camcap: clocks: mux 0x%x->0x%x div 0x%x->0x%x gate 0x%x->0x%x user 0x%x->0x%x phywrap4/5 qch 0x%x/0x%x gates 0x%x/0x%x\n",
	    before_mux, rd(cmu + CLK_CON_MUX_CIS_NOC), before_div, rd(cmu + CLK_CON_DIV_CIS_NOC),
	    before_gate, rd(cmu + CLK_CON_GAT_CIS_NOC), before_user, rd(cmu_csis + CMU_CSIS_USER_MUX),
	    rd(cmu_csis + 0x30c0), rd(cmu_csis + 0x30c4), rd(cmu_csis + 0x207c), rd(cmu_csis + 0x2080));
}

static void
cam_link_start(vm_offset_t link)
{
	/* gs201-csis-link-start for one RAW10 channel, VC 0, quad pixel mode. */
	rmw(link + 0x04, 0, 2);                                      /* soft reset */
	delay_for_interval(1000, NSEC_PER_USEC);
	rmw(link + 0x690, 0, 1u << 23);
	wr(link + 0x14, ~0u);                                   /* INT_SRC0/1 are write-1-to-clear (gs201-csis) */
	wr(link + 0x1c, ~0u);
	if (cam_s == &sensors[0]) {
		/* The sensor now runs the captured retail mode; the link channel setup
		 * comes from the same capture: three real channels, RAW10 interleaved. */
		wr(link + 0x40, 0x20ac);
		wr(link + 0x44, (1304u << 16) | 2312u);
		wr(link + 0x50, 0x120ac);
		wr(link + 0x54, 0x1460908);
		wr(link + 0x60, 0x2048);
		wr(link + 0x64, 0x20908);
		wr(link + 0x70, 0x320fc);
		wr(link + 0x74, 0);
	} else {
		for (unsigned int ch = 0; ch < 4; ch++) {
			uint32_t dt = ch == 0 ? 0x2b : 0x3f;                    /* RAW10 / unused */
			uint32_t vc = ch == 0 ? 0 : 15;
			wr(link + 0x40 + ch * 0x10, ((dt & 0x3f) << 2) | (2u << 12) | ((vc & 0xf) << 16));
			wr(link + 0x44 + ch * 0x10, ch == 0 ? ((FRAME_H << 16) | FRAME_W) : 0);
		}
	}
	if (cam_s != &sensors[0]) {
		wr(link + 0x70, 0x320fc);                                    /* stock writes CH3 = VC3/unused explicitly */
	}
	wr(link + 0x600, 0x7fff7fff);                                /* stock's LRTE value */
	wr(link + 0x0c, 0xf);
	wr(link + 0x704, 0x1f);
	wr(link + 0x10, (0x77 | (0xfffu << 12)));                        /* stock runtime INT_MSK0 */
	wr(link + 0x18, 0x7f);
	wr(link + 0x20, 0);                                          /* stock runtime INT_MSK_FS = 0 */
	wr(link + 0x28, 0);                                          /* stock runtime INT_MSK_FE = 0 */
	wr(link + 0x04, cam_s == &sensors[0] ? 0x204e01 : (1 | ((4 - 1) << 8) | (3u << 10) | (2u << 13)));
	lynx_tlog("lynx_camcap: link4 on: version 0x%x cmn 0x%x phy_cmn 0x%x cfg0 0x%x\n",
	    rd(link), rd(link + 4), rd(link + 0x704), rd(link + 0x40));

	/* The link window extends past 0x3000 into the CSI protocol engine's glue
	 * registers, which stock programs per mode and we never touched: the
	 * capture of the retail kernel's cold camera open (kprobe on
	 * lwis_ioreg_register_io) shows this exact block. Without it the link
	 * never decodes a packet no matter how perfect everything else is.
	 * The resolution fields carry the mode's dimensions. */
	static const struct { uint16_t off; uint32_t val; } glue[] = {
		{ 0x3288, 0x0 }, { 0x3214, 0x0 }, { 0x3300, 0x0 }, { 0x3308, 0xc0 },
		{ 0x3304, 0x1 }, { 0x330c, 0x100 }, { 0x3324, 0x101 }, { 0x3328, 0x10 },
		{ 0x332c, 0x1 }, { 0x3330, 0x384201 }, { 0x3334, 0x40012c },
		{ 0x3338, 0x2003212c }, { 0x333c, 0x21c201 }, { 0x3340, 0x4000c8 },
		{ 0x3344, 0x2001912c }, { 0x3348, 0x4ec201 }, { 0x334c, 0x4000c8 },
		{ 0x3350, 0x2001912c }, { 0x3310, 0x4007c09 }, { 0x3314, 0x70f880 },
		{ 0x3318, 0x8010029 }, { 0x331c, 0x2901c3d }, { 0x3320, 0x3e20040 },
		{ 0x3354, 0x1924b086 }, { 0x3358, 0x5718c81 }, { 0x335c, 0x6013851 },
		{ 0x3378, 0xcc25882 }, { 0x337c, 0x5d1a486 }, { 0x3380, 0x6a15458 },
		{ 0x339c, 0xcc25881 }, { 0x33a0, 0x5e1a887 }, { 0x33a4, 0x6b15c59 },
		{ 0x33c0, 0x26699a66 }, { 0x33c4, 0x10040100 }, { 0x33c8, 0x10040100 },
		{ 0x33cc, 0x10040100 }, { 0x33d0, 0x10040100 }, { 0x33d4, 0x10040100 },
		{ 0x33d8, 0x10040100 }, { 0x33dc, 0x10040100 }, { 0x33e0, 0x10040100 },
		{ 0x33e4, 0x10040100 }, { 0x33e8, 0x2ad5e500 }, { 0x33ec, 0x226ffff8 },
		{ 0x33f0, 0x0 }, { 0x33f4, 0x2c85f500 }, { 0x33f8, 0x3fffffff },
		{ 0x3400, 0xe9 }, { 0x3404, 0x2cc5f500 }, { 0x3408, 0x3fffffff },
		{ 0x340c, 0x2a9 },
	};
	for (unsigned int i = 0; i < sizeof(glue) / sizeof(glue[0]); i++) {
		wr(link + glue[i].off, glue[i].val);
	}
	wr(link + 0x3200, 0x14);
	wr(link + 0x3268, 0x1ec00);
	wr(link + 0x326c, 0x5d00);
	wr(link + 0x3270, 0x1780);
	wr(link + 0x3274, 0x600);
	wr(link + 0x3278, 0x180);
	wr(link + 0x328c, 0x460);
	wr(link + 0x327c, 0xf600);
	wr(link + 0x3290, 0x400001);
	wr(link + 0x3218, 0x111);
	wr(link + 0x321c, 0x5);
	wr(link + 0x3230, 0x19a019a);
	wr(link + 0x3234, 0x2000200);
	wr(link + 0x3238, 0x2000200);
	wr(link + 0x323c, 0x20202640);
	wr(link + 0x3240, 0x4010);
	wr(link + 0x3244, 0x0);
	wr(link + 0x3248, 0x600400);
	wr(link + 0x324c, 0x1000006);
	wr(link + 0x3254, 0x3);
	wr(link + 0x3250, 0x0);
	wr(link + 0x3204, FRAME_W);
	wr(link + 0x3208, FRAME_H);
	wr(link + 0x3420, 0x8b0000 | FRAME_W);
	wr(link + 0x341c, 0x2008421);
}

static void
cam_route_and_wdma(vm_offset_t sysreg, vm_offset_t ebuf, vm_offset_t dma, uint64_t phys, uint32_t link_id)
{
	/* Stock's cold-open capture writes the streaming channel at dma + 0x2000
	 * for the link-1 main sensor (contexts are per-link slots, not one base). */
	vm_offset_t wdma = dma + (link_id == 1 ? 0x2000 : CSIS_WDMA_CTX0);
	vm_offset_t ch = wdma + CSIS_WDMA_CH0;

	/* Stock's live stream-on sequence, recovered with a frida ioctl trace of the
	 * retail camera HAL (every write below is a write stock performs, in stock's
	 * order): SC_CON0-2 start at 7 and CON0 returns to 0 for the WDMA path,
	 * EBUF is written 2/2 with +0x14 = 1, the link-select bit in sysreg 0x488
	 * is bit 4 (not bit 28), and the WDMA register group is at dma + 0x1000
	 * with channels 0x100 apart. Format 0x1e, resolution width-only and stride
	 * 0x1200 are stock's SBWC values; nonzero memory still proves reception. */
	/* Stock's cold-open capture: the SC muxes probe at 7 (parked) and the one
	 * that selects the streaming link carries the link id itself -- link 0
	 * streamed with SC_CON1 = 0. */
	/* Truth from the clean capture: the SC muxes sit at 7/7/7 and only SC_CON1
	 * (0x40c) is rewritten to 0 for the streaming path; SC_CON0/2 keep 7. */
	wr(sysreg + 0x408, 7);
	wr(sysreg + 0x40c, 7);
	wr(sysreg + 0x410, 7);
	wr(sysreg + 0x414, 0);
	wr(sysreg + 0x430, 1);
	wr(sysreg + 0x40c, 0);
	wr(sysreg + 0x488, 1u << (8 + link_id));   /* stock truth: exactly 0x200 for link 1 - the bit-9 position, nothing else */
	/* omamobile's gs201 camera bring-up found that programming the EBUF as stock
	 * does stalls the stream before the first frame start; bypassing it (control
	 * bit 0) is what works. Test the bypass. */
	wr(ebuf + 0x00, 1);

	wr(dma + 0x14, 1);
	wr(dma + 0x08, 1);
	for (int i = 0; i < 1000 && (rd(dma + 0x08) & 1); i++) {
		delay_for_interval(10, NSEC_PER_USEC);
	}
	wr(dma + 0x08, 2);
	wr(dma + 0x100, 1);
	wr(dma + 0x48, 0x100);
	wr(dma + 0xa0, 3);

	for (unsigned int c = 0; c < 4; c++) {
		wr(wdma + 0xc4 + c * 0x100, 1);                          /* stock enables each channel so */
	}
	wr(wdma + 0x400, 0);
	wr(ch + 0x000, 1);                                           /* stock's ctrl preload sequence */
	wr(ch + 0x004, 0x1e);                                        /* stock's format value */
	wr(ch + 0x000, 0);
	for (unsigned int n = 1; n <= 32; n++) {
		wr(ch + 0x010 + 4 * (n - 1), 0xdeadbeef);                /* stock poisons the slots first */
	}
	rmw(sysreg + 0x500, 0, 1u << link_id);                     /* stock: phy reset release bit */
	wr(ch + 0x0a8, 0x1400);                                      /* stock's cold-open stride */
	wr(ch + 0x010, (uint32_t)phys);
	wr(wdma + 0x4c4, 0x40);
	wr(wdma + 0x444, (uint32_t)phys);
	wr(ch + 0x008, 0x80000000);
	wr(ch + 0x00c, 0x7fffffff);
	wr(ch + 0x004, 0x1e);
	wr(ch + 0x0a4, FRAME_W);                                     /* stock writes width only */
	wr(ch + 0x0b0, 1);
	wr(ch + 0x000, 0xf83);
	wr(wdma + 0x440, 5);
	wr(wdma + 0x420, 0);
	lynx_tlog("lynx_camcap: route/WDMA: SC 0x%x/0x%x/0x%x ebuf_in 0x%x ebuf 0x%x dma48 0x%x ctrl 0x%x addr 0x%x sel488 0x%x\n",
	    rd(sysreg + 0x408), rd(sysreg + 0x40c), rd(sysreg + 0x410), rd(sysreg + 0x430), rd(ebuf), rd(dma + 0x48),
	    rd(ch), rd(ch + 0x10), rd(sysreg + 0x488));
}

static uint32_t
cam_count_nonzero(vm_offset_t buf, uint32_t size)
{
	volatile uint8_t *p = (volatile uint8_t *)buf;
	uint32_t n = 0;

	for (uint32_t i = 0; i < size; i += 16) {
		if (p[i]) {
			n++;
		}
	}
	return n;
}

static void
cam_dvfs_vote400(uint32_t old[2], int err[2])
{
	static const uint32_t domains[2] = { 10, 1 };    /* CAM, INT */
	static const char *names[2] = { "CAM", "INT" };
	uint32_t reply[4] = { 0, 0, 0, 0 };

	/* Omarchy CAM4: a four-lane D-PHY link is clean only with CAM at 400 MHz,
	 * and the WDMA needs the INT bus at 400 MHz as well. ACPM owns the voltage
	 * transition; the fixed CMU mux parent above selects the matching clock.
	 */
	for (unsigned int i = 0; i < 2; i++) {
		reply[0] = reply[1] = reply[2] = reply[3] = 0;
		old[i] = 0;
		err[i] = lynx_acpm_dvfs_get_rate(domains[i], &old[i], reply);
		lynx_tlog("lynx_camcap: DVFS %s old %u kHz get err %d reply %x/%x/%x/%x\n",
		    names[i], old[i], err[i], reply[0], reply[1], reply[2], reply[3]);
		/* omamobile: a C-PHY link streams clean only with CAM at 533 MHz;
		 * D-PHY needed 400. The main sensor is C-PHY. */
		uint32_t want = domains[i] == 10 && cam_s == &sensors[0] ? 533000u : 400000u;
		err[i] = lynx_acpm_dvfs_set_rate(domains[i], want, reply);
		lynx_tlog("lynx_camcap: DVFS %s -> %u kHz err %d reply %x/%x/%x/%x\n",
		    names[i], want, err[i], reply[0], reply[1], reply[2], reply[3]);
	}
}

static void
cam_dvfs_restore(const uint32_t old[2])
{
	static const uint32_t domains[2] = { 10, 1 };
	uint32_t reply[4] = { 0, 0, 0, 0 };

	for (unsigned int i = 0; i < 2; i++) {
		if (old[i]) {
			int e = lynx_acpm_dvfs_set_rate(domains[i], old[i], reply);
			lynx_tlog("lynx_camcap: DVFS domain %u restored to %u kHz err %d\n", domains[i], old[i], e);
		}
	}
}

static void
cam_capture_front(void)
{
	vm_offset_t pmu = ml_io_map(PMU_BASE, 0x10000);
	vm_offset_t cmu_csis = ml_io_map(CMU_CSIS, 0x8000);
	vm_offset_t sysreg = ml_io_map(CSIS_SYSREG, 0x1000);
	vm_offset_t link = ml_io_map(CSIS_LINK0 + cam_link_id * 0x10000u, 0x1000);
	vm_offset_t ebuf = ml_io_map(CSIS_EBUF, 0x1000);
	vm_offset_t dma = ml_io_map(CSIS_DMA, 0x10000);
	vm_offset_t phy = ml_io_map(CSIS_PHY, 0x10000);
	vm_offset_t frame = 0;
	uint64_t phys = 0;
	uint32_t linkfreq = 0;
	uint32_t dvfs_old[2] = { 0, 0 };
	int dvfs_err[2] = { 0, 0 };

	if (!pmu || !cmu_csis || !sysreg || !link || !ebuf || !dma || !phy) {
		lynx_tlog("lynx_camcap: could not map the camera blocks\n");
		return;
	}
	lynx_tlog("lynx_camcap: initial: pd cfg/status 0x%x/0x%x phyiso 0x%x\n",
	    rd(pmu + PMU_CSIS_CONFIG), rd(pmu + PMU_CSIS_STATUS), rd(pmu + PMU_PHY_CTRL_DCPHY));
	if (!cam_domain_on(pmu, PMU_CSIS_CONFIG, PMU_CSIS_STATUS, 0x1a410204, "pd-csis") ||
	    !cam_domain_on(pmu, PMU_PDP_CONFIG, PMU_PDP_STATUS, 0x1aa10204, "pd-pdp")) {
		lynx_tlog("lynx_camcap: a camera power domain is off; stop\n");
		return;
	}
	cam_s2mpu_open();
	lynx_tlog("lynx_camcap: powered: phyreset 0x%x linkver 0x%x ebuf 0x%x dma ctrl 0x%x\n",
	    rd(sysreg + 0x500), rd(link), rd(ebuf), rd(dma + 8));
	cam_clock_on(cmu_csis);
	/* One spare MiB lets the frame start on a SysMMU section boundary even when
	 * the contiguous allocation itself does not.
	 */
	if (kmem_alloc_contig(kernel_map, &frame, FRAME_ALLOC + SYSMMU_SECTION, 0, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		lynx_tlog("lynx_camcap: no contiguous frame buffer\n");
		return;
	}
	{
		uint64_t raw_phys = kvtophys(frame);
		uint64_t aligned = (raw_phys + SYSMMU_SECTION - 1) & ~(uint64_t)(SYSMMU_SECTION - 1);

		frame += aligned - raw_phys;
		phys = aligned;
	}
	clean_dcache(frame, FRAME_ALLOC, FALSE);
	lynx_tlog("lynx_camcap: frame buffer va 0x%lx phys 0x%llx iova 0x%x size %u (frame %u)\n",
	    frame, phys, (uint32_t)phys, FRAME_ALLOC, FRAME_SIZE);
	/* The address written to the WDMA is its low32 IOVA; the SysMMUs translate it
	 * back to the real high physical address. High DRAM is therefore fine.
	 */
	{
		vm_offset_t table = 0;
		vm_offset_t mmu0 = ml_io_map(SYSMMU_CSIS0, 0x10000);
		vm_offset_t mmu1 = ml_io_map(SYSMMU_CSIS1, 0x10000);
		bool ok = false;

		if (mmu0 && mmu1 && kmem_alloc_contig(kernel_map, &table, SYSMMU_LV1_SIZE * 2, 0, 0, 0,
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) == KERN_SUCCESS) {
			uint64_t raw_table = kvtophys(table);
			uint64_t aligned_table = (raw_table + SYSMMU_LV1_SIZE - 1) & ~(uint64_t)(SYSMMU_LV1_SIZE - 1);

			table += aligned_table - raw_table;
			ok = cam_sysmmu_frame_map(mmu0, table, aligned_table, phys, "csis0") &&
			    cam_sysmmu_frame_map(mmu1, table, aligned_table, phys, "csis1");
		}
		if (!ok) {
			lynx_tlog("lynx_camcap: the CSIS System MMUs could not be programmed; stop\n");
			return;
		}
	}
	(void)PE_parse_boot_argn("cam_mclk_mux", &mclk_mux_sel, sizeof(mclk_mux_sel));
	(void)PE_parse_boot_argn("cam_mclk_touch", &bootarg_cam_mclk_touch, sizeof(bootarg_cam_mclk_touch));
	(void)PE_parse_boot_argn("cam_mclk_div", &mclk_div_sel, sizeof(mclk_div_sel));
	(void)PE_parse_boot_argn("cam_mclk_pll", &bootarg_cam_mclk_pll, sizeof(bootarg_cam_mclk_pll));
	(void)PE_parse_boot_argn("cam_sensor", &bootarg_cam_sensor, sizeof(bootarg_cam_sensor));
	(void)PE_parse_boot_argn("cam_sweep", &bootarg_cam_sweep, sizeof(bootarg_cam_sweep));
	cam_s = &sensors[bootarg_cam_sensor == 0 ? 0 : 1];
	cam_link_id = cam_s->link_id;
	usi_sel = (cam_s == &sensors[0]) ? &usi_main : &usi_front;
	if (!sensor_power(cam_s, true)) {
		lynx_tlog("lynx_camcap: %s sensor power-up failed\n", cam_s->name);
		return;
	}
	if (!camera_map_hsi2c(cam_s == &sensors[0] ? HSI2C1_BASE : HSI2C2_BASE)) {
		(void)sensor_power(cam_s, false);
		return;
	}
	hsi2c_front_init();
	{
		uint8_t ids[2] = { 0, 0 }, id0, id1;
		bool idok = hsi2c_read16v8(SENSOR_ADDR, 0x0016, ids, 2);

		id0 = ids[0];
		id1 = ids[1];

		uint8_t want1 = (cam_s == &sensors[0]) ? 0x87 : 0x12;
		lynx_tlog("lynx_camcap: %s sensor model ID %s0x%02x%02x\n", cam_s->name, idok ? "" : "unread: ", id0, id1);
		if (!idok || id0 != 0x07 || id1 != want1) {
			(void)sensor_power(cam_s, false);
			return;
		}
	}
	if (bootarg_cam_streamfirst) {
		/* Alternate Sony ordering: assert streaming before the mode table. */
		/* Stock configures the phy ~24 ms before stream-on; replicate the cadence. */
		delay_for_interval(24, NSEC_PER_MSEC);
		if (!hsi2c_write16v8(SENSOR_ADDR, 0x0100, 1)) {
			lynx_tlog("lynx_camcap: early stream write failed\n");
		}
	}
	if (cam_s == &sensors[0] && cam_replay_stock()) {
		linkfreq = 456000000;
	} else if (!cam_load_imx712(&linkfreq, cam_s->fwname)) {
		(void)sensor_power(cam_s, false);
		return;
	}
	{
		int32_t mode = 0;
		if (PE_parse_boot_argn("lynx_camcap", &mode, sizeof(mode)) && mode == 2) {
			/* CCS test_pattern_mode 2: colour bars. This separates a dark lens
			 * or tuning problem from receiver/DMA silence on the first port.
			 */
			lynx_tlog("lynx_camcap: CCS colour-bar test pattern write %s\n",
			    hsi2c_write16v8(SENSOR_ADDR, 0x0601, 2) ? "ok" : "failed");
		}
	}
	{
		uint8_t rb[8] = { 0 };
		static const uint16_t regs[8] = { 0x0112, 0x0114, 0x0342, 0x0343, 0x0306, 0x0307, 0x0820, 0x0821 };

		for (unsigned int i = 0; i < 8; i++) {
			(void)hsi2c_read16v8(SENSOR_ADDR, regs[i], rb + i, 1);
		}
		lynx_tlog("lynx_camcap: IMX712 readback 0112/0114 %02x/%02x 0342/3 %02x/%02x 0306/7 %02x/%02x 0820/1 %02x/%02x\n",
		    rb[0], rb[1], rb[2], rb[3], rb[4], rb[5], rb[6], rb[7]);
	}
	cam_dvfs_vote400(dvfs_old, dvfs_err);
	/* Upstream routes and arms the WDMA before powering the PHY/link. */
	cam_route_and_wdma(sysreg, ebuf, dma, phys, cam_link_id);
	if (!cam_phy_on(phy, sysreg, pmu, cam_link_id, linkfreq * 2)) {
		cam_dvfs_restore(dvfs_old);
		(void)sensor_power(cam_s, false);
		return;
	}
	cam_link_start(link);
	delay_for_interval(2, NSEC_PER_MSEC);
	lynx_tlog("lynx_camcap: starting IMX712 streaming\n");
	/* 0x0808 is the IMX CSI transmitter enable that the extracted OSCS table
	 * omits: on stock it reads back 1 during streaming while we never wrote it.
	 * Without it the sensor accepts the mode table but never drives the lanes. */
	/* Stock never writes 0x0808/0x4000/0x3100 and reads all of them as 0 while
	 * streaming; the early OSCS-theory writes here were wrong and actively
	 * diverged from the capture. */
	if (bootarg_cam_pattern) {
		(void)hsi2c_write16v8(SENSOR_ADDR, 0x0601, 1);      /* solid test pattern */
	}
	/* Stock waits ~64ms after the mode table before the grouped-parameter
	 * protocol (kprobe timestamps): the sensor PLL locks during that gap. */
	delay_for_interval(70, NSEC_PER_MSEC);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0104, 1);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x3004, 0);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0104, 0);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0138, 1);
	if (!hsi2c_write16v8(SENSOR_ADDR, 0x0100, 1)) {
		lynx_tlog("lynx_camcap: streaming write failed\n");
		cam_dvfs_restore(dvfs_old);
		(void)sensor_power(cam_s, false);
		return;
	}
	/* Stock commits one exposure cycle ~9 ms AFTER stream-on, every frame
	 * thereafter: group hold, exposure/gain, 0x3100, release. The sensor may
	 * need this first commit to actually start the readout. */
	delay_for_interval(9, NSEC_PER_MSEC);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0104, 1);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x020e, 1);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x020f, 0);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0204, 0);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0205, 0xe7);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0202, 2);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0203, 0xe4);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0340, 0xf);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0341, 0x38);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x3100, 0);
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0104, 0);
	/* Re-program the phy lanes and restart the link AFTER streaming has begun,
	 * in case the dphy deskew/calibration needs the live clock lane. Cheap
	 * experiment: the registers are write-only state, so this is idempotent. */
	if (1) {
		cam_phy_lane_stock(phy + 0x1c00);
		cam_phy_lane_stock(phy + 0x1d00);
		cam_phy_lane_stock(phy + 0x1e00);
		lynx_tlog("lynx_camcap: phy lanes re-programmed after stream-on\n");
	}
	{
		uint8_t stream = 0;
		bool stream_ok = hsi2c_read16v8(SENSOR_ADDR, 0x0100, &stream, 1);
		vm_offset_t gpio_alive = ml_io_map(0x180d0000ull, 0x1000);

		if (bootarg_cam_sweep) {
		cam_mclk_sweep(cam_s->mclk);
	}
	{
		uint8_t fa = 0, fb = 0, fc = 0;
		(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &fa, 1);
		delay_for_interval(150, NSEC_PER_MSEC);
		(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &fb, 1);
		delay_for_interval(150, NSEC_PER_MSEC);
		(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &fc, 1);
		lynx_tlog("lynx_camcap: SENSOR FRAME COUNTER %02x -> %02x -> %02x (moving means the sensor emits)\n", fa, fb, fc);
	}
	{
		/* The one clock-path element stock drives and we do not: GATE_DFTMUX,
		 * whose hardware register is the CIS_CLKn DMYQCH. Try the plausible
		 * qch values one at a time, restore after each, then try stronger
		 * pad drive. The sensor frame counter is the verdict. */
		uint32_t save_qch = rd(cmu + cam_s->mclk->qch);
		uint32_t save_pin = rd(pins + cam_s->mclk->bank);
		/* Full sweep: gate bits x qch bits. CG_VAL/MANUAL polarity is unverified
		 * (boot reads 0x200000) so try every combination with a 400 ms window -
		 * at 15 fps a working clock moves the frame counter by ~6. */
		static const uint32_t gates[] = {  };
		static const uint32_t qv[] = { 4, 6, 7, 3, 1, 2, 0 };
		uint32_t save_gate = rd(cmu + cam_s->mclk->gate);
		for (unsigned g = 0; g < sizeof(gates) / sizeof(gates[0]); g++) {
			for (unsigned t = 0; t < sizeof(qv) / sizeof(qv[0]); t++) {
				uint8_t x0 = 0, x1 = 0;
				wr(cmu + cam_s->mclk->gate, gates[g]);
				wr(cmu + cam_s->mclk->qch, qv[t]);
				delay_for_interval(100, NSEC_PER_MSEC);
				(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &x0, 1);
				delay_for_interval(400, NSEC_PER_MSEC);
				(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &x1, 1);
				lynx_tlog("lynx_camcap: CLKTRIAL gate %x qch %x -> fc %02x/%02x%s\n",
				    gates[g], qv[t], x0, x1, x0 != x1 ? " MOVED" : "");
			}
		}
		wr(cmu + cam_s->mclk->gate, save_gate);
		wr(cmu + cam_s->mclk->qch, save_qch);
		/* The gs201 vclk LUT proves stock's mux select is 3 (PLL_SHARED2_DIV2,
		 * 400 MHz), not oscclk. Sweep the divider around 400/26=15.4. */
		if (0) {
			uint32_t save_mux = rd(cmu + cam_s->mclk->mux);
			uint32_t save_div = rd(cmu + cam_s->mclk->div);
			for (uint32_t d = 13; d <= 18; d++) {
				uint8_t x0 = 0, x1 = 0;
				rmw(cmu + cam_s->mclk->mux, 7u, 3u);
				rmw(cmu + cam_s->mclk->div, 0x1fu, d);
				delay_for_interval(100, NSEC_PER_MSEC);
				(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &x0, 1);
				delay_for_interval(400, NSEC_PER_MSEC);
				(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &x1, 1);
				lynx_tlog("lynx_camcap: CLKTRIAL mux3 div %u -> fc %02x/%02x%s\n",
				    d, x0, x1, x0 != x1 ? " MOVED" : "");
			}
			wr(cmu + cam_s->mclk->mux, save_mux);
			wr(cmu + cam_s->mclk->div, save_div);
		}
		{
			uint8_t x0 = 0, x1 = 0;
			wr(pins + cam_s->mclk->bank, (save_pin & ~0xfu) | 2u | (3u << 6));
			delay_for_interval(20, NSEC_PER_MSEC);
			(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &x0, 1);
			delay_for_interval(150, NSEC_PER_MSEC);
			(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &x1, 1);
			lynx_tlog("lynx_camcap: CLKTRIAL drv3 -> fc %02x/%02x%s\n", x0, x1, x0 != x1 ? " MOVED" : "");
			wr(pins + cam_s->mclk->bank, save_pin);
		}
	}
		{
		uint8_t hist[10] = {0};
		for (int i = 0; i < 10; i++) {
			delay_for_interval(400, NSEC_PER_MSEC);
			(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &hist[i], 1);
		}
		lynx_tlog("lynx_camcap: FC-RATE history %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x (400ms steps)\n",
		    hist[0], hist[1], hist[2], hist[3], hist[4], hist[5], hist[6], hist[7], hist[8], hist[9]);
	{
		static const uint16_t bigregs[] = {
		    0x0300,0x0301,0x0302,0x0303,0x0304,0x0305,0x0306,0x0307,0x0308,0x0309,0x030a,0x030b,0x030c,0x030d,0x030e,0x030f,
		    0x0310,0x0400,0x0401,0x0402,0x0403,0x0404,0x0405,0x0406,0x0407,0x0408,0x0409,0x040a,0x040b,0x040c,0x040d,0x040e,0x040f,
		    0x0100,0x0104,0x0808,0x3093,0x4009,0x4319,0x0111,0x0114,0x3004,0x3100,0x0138,0x0601 };
		uint8_t bv[sizeof(bigregs)/sizeof(bigregs[0])] = { 0 };
		for (unsigned bi = 0; bi < sizeof(bigregs)/sizeof(bigregs[0]); bi++)
			(void)hsi2c_read16v8(SENSOR_ADDR, bigregs[bi], bv + bi, 1);
		lynx_tlog("lynx_camcap: BIGDUMP %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x %02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
		    bv[0],bv[1],bv[2],bv[3],bv[4],bv[5],bv[6],bv[7],bv[8],bv[9],bv[10],bv[11],bv[12],bv[13],bv[14],bv[15],
		    bv[16],bv[17],bv[18],bv[19],bv[20],bv[21],bv[22],bv[23],bv[24],bv[25],bv[26],bv[27],bv[28],bv[29],bv[30],bv[31],
		    bv[32],bv[33],bv[34],bv[35],bv[36],bv[37],bv[38],bv[39],bv[40],bv[41],bv[42],bv[43]);
	}
	}
lynx_tlog("lynx_camcap: stream readback %s0x%x, FIN strap %u, mclk mux/div 0x%x/0x%x\n",
		    stream_ok ? "" : "unread ", stream, gpio_alive ? ((rd(gpio_alive + 0x24) >> 6) & 1) : 9,
		    rd(cmu + mclk_front.mux), rd(cmu + mclk_front.div));
		/* Dump registers where stock reads non-zero but the OSCS table never
		 * writes, so they can be diffed against the stock runtime values. */
		static const uint16_t sus_regs[] = {
			0x0808, 0x3050, 0x3051, 0x3093, 0x30a0, 0x3100, 0x3131, 0x3154,
			0x3156, 0x315c, 0x3160, 0x3161, 0x3180, 0x3181, 0x3182, 0x3185,
			0x4000, 0x4001, 0x4009, 0x4014, 0x401c, 0x4020, 0x4024, 0x4025,
			0x4100, 0x4104, 0x4201, 0x4300, 0x4319, 0x4326, 0x4330, 0x4340,
			0x435c, 0x4362, 0x4365, 0x0105, 0x0111, 0x0210, 0x0212, 0x0214,
		};
		for (unsigned i = 0; i < sizeof(sus_regs)/sizeof(sus_regs[0]); i++) {
			uint8_t v = 0xff;
			bool ok = hsi2c_read16v8(SENSOR_ADDR, sus_regs[i], &v, 1);
			lynx_tlog("lynx_camcap: susreg %04x = %02x%s\n", sus_regs[i], v, ok ? "" : " ERR");
		}
		/* Full sweep of the same ranges dumped on stock via the lwis prober:
		 * every non-zero value stock has in 0x0100-0x021f and 0x0300-0x0350. */
		for (unsigned a = 0x0100; a <= 0x021f; a++) {
			uint8_t v = 0;
			if (hsi2c_read16v8(SENSOR_ADDR, a, &v, 1) && v) {
				lynx_tlog("lynx_camcap: sr %04x = %02x\n", a, v);
			}
		}
		for (unsigned a = 0x0300; a <= 0x0350; a++) {
			uint8_t v = 0;
			if (hsi2c_read16v8(SENSOR_ADDR, a, &v, 1) && v) {
				lynx_tlog("lynx_camcap: sr %04x = %02x\n", a, v);
			}
		}
	}
	if (cam_s != &sensors[0]) {
		/* Decisive clock-path experiment: bit-bang a ~20 MHz clock onto the MCLK pad
		 * as a plain GPIO output while the sensor is already streaming. If the link
		 * frame counter moves afterwards, the sensor is fine and only the clock
		 * distribution inside the SoC is broken. */
		uint32_t con_save = rd(pins + GPP5);
		uint32_t c0 = 0, c1 = 0, c2 = 0, c3 = 0, lp = 0;

		wr(pins + GPP5, (con_save & ~0xfu) | 1u);                    /* GPIO output mode */
		/* Interleave banging with frame-counter reads so a sensor that locks
		 * mid-stream is observed while the clock still runs. */
		for (unsigned chunk = 0; chunk < 10; chunk++) {
			for (unsigned i = 0; i < 400000; i++) {
				wr(pins + GPP5 + 4, 1);
				wr(pins + GPP5 + 4, 0);
			}
			uint32_t f = rd(link + 0x500);
			if (f || chunk == 9) {
				lynx_tlog("lynx_camcap: BITBANG chunk %u frmcnt %x\n", chunk, f);
			}
		}
		c0 = rd(link + 0x500); c1 = rd(link + 0x504); c2 = rd(link + 0x508); c3 = rd(link + 0x50c);
		lp = rd(link + 0x6a0);
		wr(pins + GPP5, con_save);                                  /* restore function 2 */
		lynx_tlog("lynx_camcap: BITBANG clock test: frmcnt %x/%x/%x/%x lastpkt 0x%x (nonzero means sensor can stream)\n",
		    c0, c1, c2, c3, lp);
	}
	{
		uint8_t sink[64];

		/* During a 64-byte read the engine clocks SCL in its pinmux function the whole
		 * time. If the pinctrl DAT input reflects the pad in an alt function, gpp4-0
		 * must show hundreds of transitions while gpp5-0 (MCLK) shows thousands at
		 * 24.576 MHz. No MCLK transitions with live SCL means the clock is dead. */
		pin_test_active = 1;
		pin_test_scl = pin_test_mclk = pin_test_scl_ones = pin_test_mclk_ones = 0;
		pin_test_last4 = rd(pins + GPP4 + 4) & 1u;
		pin_test_last5 = rd(pins + GPP5 + 4) & 1u;
		bool rd_ok = hsi2c_read16v8(SENSOR_ADDR, 0x0000, sink, 64);
		pin_test_active = 0;
		lynx_tlog("lynx_camcap: pin compare during 64B read (ok %d): scl gpp4-0 trans %u ones %u; mclk gpp5-0 trans %u ones %u\n",
		    rd_ok, pin_test_scl, pin_test_scl_ones, pin_test_mclk, pin_test_mclk_ones);
	}
	{
		/* Read back the register set also sampled on stock through the lwis
		 * ioctl prober, so write-vs-readback differences (e.g. writes dropped
		 * by a powered-down domain) become visible. */
		static const uint32_t rb[][2] = {
			{4,0x00},{4,0x04},{4,0x0c},{4,0x10},{4,0x18},{4,0x20},{4,0x28},
			{4,0x40},{4,0x44},{4,0x70},{4,0x600},{4,0x690},{4,0x6a0},{4,0x704},
			{8,0x00},{8,0x04},{8,0x14},{8,0xd4},
			{9,0x08},{9,0x14},{9,0x1000},{9,0x1004},{9,0x10a4},{9,0x10a8},{9,0x1444},{9,0x14c4},
			{11,0x408},{11,0x40c},{11,0x410},{11,0x430},{11,0x488},{11,0x500},
		};
		vm_offset_t bases[12] = {0};
		bases[4] = link; bases[8] = ebuf; bases[9] = dma; bases[11] = sysreg;
		for (unsigned i = 0; i < sizeof(rb)/sizeof(rb[0]); i++) {
			vm_offset_t b = bases[rb[i][0]];
			if (b) lynx_tlog("lynx_camcap: rb bid%u +%02x = %x\n", rb[i][0], rb[i][1], rd(b + rb[i][1]));
		}
		static const uint32_t phyoffs[] = {
			0x2c44,0x2c48,0x2c4c,0x2c50,    /* stock streaming: 0 0 0 0x81a */
			0x2d44,0x2d48,0x2d4c,0x2d50,
			0x2e44,0x2e48,0x2e4c,0x2e50,
			0x2f44,0x2f48,0x2f4c,0x2f50,
			0x2b20,0x2b24,0x2b30,0x2b40};
		for (unsigned i = 0; i < sizeof(phyoffs)/sizeof(phyoffs[0]); i++)
			lynx_tlog("lynx_camcap: rb phy +%x = %x\n", phyoffs[i], rd(phy + phyoffs[i]));
	}
	if (bootarg_cam_waitms) {
		delay_for_interval(bootarg_cam_waitms, NSEC_PER_MSEC);
	}
	{
		uint8_t q0 = 0, q1 = 0;
		(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &q0, 1);
		lynx_tlog("lynx_camcap: pre-poll fc %02x; lanes: c50 %x d50 %x e50 %x; sysreg500 %x\n", q0,
		    rd(phy + 0x1c50), rd(phy + 0x1d50), rd(phy + 0x1e50), rd(sysreg + 0x500));
		lynx_tlog("lynx_camcap: link cfg rb: 04 %x 40 %x 44 %x 54 %x 64 %x 0c %x 600 %x 704 %x 690 %x 18 %x\n",
		    rd(link + 0x4), rd(link + 0x40), rd(link + 0x44), rd(link + 0x54), rd(link + 0x64),
		    rd(link + 0xc), rd(link + 0x600), rd(link + 0x704), rd(link + 0x690), rd(link + 0x18));
		lynx_tlog("lynx_camcap: ebuf cfg rb: 14 %x 18 %x 1c %x 20 %x 24 %x 28 %x; wdma2k: 0 %x 4 %x a4 %x a8 %x\n",
		    rd(ebuf + 0x14), rd(ebuf + 0x18), rd(ebuf + 0x1c), rd(ebuf + 0x20), rd(ebuf + 0x24), rd(ebuf + 0x28),
		    rd(dma + 0x2000), rd(dma + 0x2004), rd(dma + 0x20a4), rd(dma + 0x20a8));
		lynx_tlog("lynx_camcap: sysreg rb: 408 %x 40c %x 410 %x 414 %x 430 %x 488 %x 500 %x\n",
		    rd(sysreg + 0x408), rd(sysreg + 0x40c), rd(sysreg + 0x410), rd(sysreg + 0x414),
		    rd(sysreg + 0x430), rd(sysreg + 0x488), rd(sysreg + 0x500));
	{
		/* Rate probe: walk mux/div configs, measure the sensor frame rate and
		 * whether the phy/link sees anything for each. Non-destructive: the
		 * original config is restored at the end. */
		uint32_t save_mux = rd(cmu + cam_s->mclk->mux);
		uint32_t save_div = rd(cmu + cam_s->mclk->div);
		static const struct { uint32_t mux, div; } probe[] = {
			{ 0, 0 },   /* oscclk direct /1: 24.576 MHz (current config) */
			{ 0, 1 },   /* oscclk /2: 12.288 MHz */
			{ 3, 15 },  /* shared2/2 /16 */
			{ 3, 7 },   /* shared2/2 /8 */
			{ 3, 0 },   /* shared2/2 undivided */
			{ 6, 0 },   /* oscclk pad direct */
		};
		for (unsigned pi = 0; pi < sizeof(probe)/sizeof(probe[0]); pi++) {
			uint8_t fa = 0, fb = 0;
			rmw(cmu + cam_s->mclk->mux, 7u, probe[pi].mux);
			rmw(cmu + cam_s->mclk->div, 0x1fu, probe[pi].div);
			delay_for_interval(300, NSEC_PER_MSEC);
			(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &fa, 1);
			delay_for_interval(400, NSEC_PER_MSEC);
			(void)hsi2c_read16v8(SENSOR_ADDR, 0x0005, &fb, 1);
			lynx_tlog("lynx_camcap: RATEPROBE mux%u div%u fc %02x/%02x linkfrmcnt %x lanes %x/%x/%x src %x\n",
			    probe[pi].mux, probe[pi].div, fa, fb, rd(link + 0x500),
			    rd(phy + 0x1c50), rd(phy + 0x1d50), rd(phy + 0x1e50), rd(link + 0x14));
		}
		wr(cmu + cam_s->mclk->mux, save_mux);
		wr(cmu + cam_s->mclk->div, save_div);
	}
		lynx_tlog("lynx_camcap: phy write-readback: c00 %x c04 %x c08 %x c34 %x c64 %x bias0 %x bias8 %x\n",
		    rd(phy + 0x1c00), rd(phy + 0x1c04), rd(phy + 0x1c08), rd(phy + 0x1c34), rd(phy + 0x1c64),
		    rd(phy + 0x1000), rd(phy + 0x1008));
		(void)q1;
	}
	for (int round = 0; round < 6; round++) {
		/* Stock re-commits exposure every frame; replicate the cadence in case
		 * the sensor output pipeline depends on it. */
		(void)hsi2c_write16v8(SENSOR_ADDR, 0x0104, 1);
		(void)hsi2c_write16v8(SENSOR_ADDR, 0x0202, 2);
		(void)hsi2c_write16v8(SENSOR_ADDR, 0x0203, 0xe4);
		(void)hsi2c_write16v8(SENSOR_ADDR, 0x3100, 0);
		(void)hsi2c_write16v8(SENSOR_ADDR, 0x0104, 0);
		delay_for_interval(100, NSEC_PER_MSEC);
		lynx_tlog("lynx_camcap: poll%d: link src0/1 0x%x/0x%x fs/fe 0x%x/0x%x frmcnt 0x%x/%x/%x/%x lastpkt 0x%x; wdma src 0x%x ctrl 0x%x; dbg v/h 0x%x/0x%x; nz %u\n",
		    round, rd(link + 0x14), rd(link + 0x1c), rd(link + 0x24), rd(link + 0x2c),
		    rd(link + 0x500), rd(link + 0x504), rd(link + 0x508), rd(link + 0x50c), rd(link + 0x6a0),
		    rd(dma + CSIS_WDMA_CTX0 + 0x408), rd(dma + CSIS_WDMA_CTX0 + 0), rd(dma + 0x144), rd(dma + 0x154),
		    cam_count_nonzero(frame, 4096));
	}
	(void)hsi2c_write16v8(SENSOR_ADDR, 0x0100, 0);
	/* Stop the DMA and receiver before the sensor's rails and clock go away. */
	wr(dma + CSIS_WDMA_CTX0 + CSIS_WDMA_CH0, 0xf82);
	for (int i = 0; i < 500 && !(rd(dma + CSIS_WDMA_CTX0 + 0x408) & (1u << 16)); i++) {
		delay_for_interval(100, NSEC_PER_USEC);
	}
	wr(dma + CSIS_WDMA_CTX0 + 0x404, 0);
	wr(dma + CSIS_WDMA_CTX0 + 0x408, ~0u);
	wr(dma + CSIS_WDMA_CTX0 + 0x400, 0);
	wr(dma + CSIS_WDMA_CTX0 + CSIS_WDMA_CH0, 0xf83);
	wr(dma + CSIS_WDMA_CTX0 + CSIS_WDMA_CH0 + 4, 7);
	wr(dma + CSIS_WDMA_CTX0 + CSIS_WDMA_CH0, 0);
	wr(link + 0x10, 0);
	wr(link + 0x18, 0);
	rmw(link + 4, 1, 0);
	wr(link + 0x704, 0);
	wr(phy + 0x2b00, 0);
	for (unsigned int i = 0; i < 4; i++) {
		wr(phy + 0x2b00 + (i + 1) * 0x100, 0);
	}
	rmw(sysreg + 0x500, (1u << 4) | (1u << 5), 0);
	(void)cam_pmu_clr_atomic(PMU_PHY_CTRL_DCPHY, 0);
	flush_dcache(frame, FRAME_ALLOC, FALSE);
	{
		volatile uint8_t *b = (volatile uint8_t *)frame;
		uint32_t nz = 0, mn = 255, mx = 0;
		uint64_t sum = 0;
		for (uint32_t i = 0; i < FRAME_SIZE; i += 251) {
			uint8_t v = b[i];
			nz += v != 0;
			sum += v;
			if (v < mn) {
				mn = v;
			}
			if (v > mx) {
				mx = v;
			}
		}
		lynx_tlog("lynx_camcap: frame bytes: %02x %02x %02x %02x %02x %02x %02x %02x; samples nz %u min %u max %u mean millibyte %llu\n",
		    b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], nz, mn, mx,
		    sum * 1000 / ((FRAME_SIZE + 250) / 251));
	}
	/* loader_sound is the return path's bulk-export slot: physical address,
	 * length, kernel address. The loader offers it to the host as camera.raw.
	 */
	loader_sound[0] = phys;
	loader_sound[1] = FRAME_SIZE;
	loader_sound[2] = frame;
	cam_dvfs_restore(dvfs_old);
	(void)sensor_power(cam_s, false);
	lynx_tlog("lynx_camcap: front sensor powered down; capture diagnostic complete\n");
}

void
lynx_camera_init(void)
{
	int32_t asked = 0, cap = 0;
	bool have_cam = PE_parse_boot_argn("lynx_cam", &asked, sizeof(asked));
	bool have_cap = PE_parse_boot_argn("lynx_camcap", &cap, sizeof(cap));

	if ((!have_cam || asked == 0) && (!have_cap || cap == 0)) {
		return;
	}
	pins = ml_io_map(PINCTRL_PERIC0, 0x1000);
	cmu = ml_io_map(CMU_TOP, 0x8000);
	if (pins == 0 || cmu == 0) {
		lynx_tlog("lynx_cam: could not map PERIC0 pinctrl or CMU_TOP\n");
		return;
	}
	lynx_tlog("lynx_cam: probe level %d; gpp2 0x%x/0x%x gpp4 0x%x/0x%x gpp6 0x%x/0x%x gpp16 0x%x/0x%x\n", asked,
	    rd(pins + GPP2), rd(pins + GPP2 + 4), rd(pins + GPP4), rd(pins + GPP4 + 4), rd(pins + GPP6),
	    rd(pins + GPP6 + 4), rd(pins + GPP16), rd(pins + GPP16 + 4));
	bus_prepare(&bus_main);
	bus_prepare(&bus_front);
	bus_prepare(&bus_uw);
	bus_prepare(&bus_slg);
	delay_for_interval(1, NSEC_PER_MSEC);
	if (!line_in(&bus_slg, 0) || !line_in(&bus_slg, 1)) {
		lynx_tlog("lynx_cam: the SLG51002 bus is not pulled up before the probe (SCL %d SDA %d)\n",
		    line_in(&bus_slg, 0), line_in(&bus_slg, 1));
	}
	if (have_cap && (cap == 1 || cap == 2)) {
		cam_capture_front();
		camera_fixed_rails_restore();
		return;
	}
	if (asked == 1) {
		(void)slg_wake_and_check();
		camera_fixed_rails_restore();
		return;
	}
	if (asked >= 2 && asked <= 4) {
		sensor_probe(&sensors[asked - 2]);
		camera_fixed_rails_restore();
		return;
	}
	if (asked == 8) {
		uint8_t id[2];
		for (mclk_mux_sel = 0; mclk_mux_sel < 8; mclk_mux_sel++) {
			lynx_tlog("lynx_cam: front power cycle with mclk mux %u\n", mclk_mux_sel);
			if (!sensor_power(&sensors[1], true)) {
				continue;
			}
			if (mclk_mux_sel == 0) {
				scan_bus(&sensors[1]);
			}
			lynx_tlog("lynx_cam: mux %u controls: EEPROM 0x50 %s, sensor 0x1a %s\n", mclk_mux_sel,
			    i2c_probe_addr(&bus_front, 0x50) ? "ack" : "nack",
			    i2c_probe_addr(&bus_front, SENSOR_ADDR) ? "ack" : "nack");
			if (i2c_read16v8(&bus_front, SENSOR_ADDR, 0x0016, id, 2)) {
				lynx_tlog("lynx_cam: front mux %u model 0x%x 0x%x\n", mclk_mux_sel, id[0], id[1]);
			}
			sensor_power(&sensors[1], false);
		}
		mclk_mux_sel = 0;
		camera_fixed_rails_restore();
		return;
	}
	if (asked == 9) {
		uint8_t id[2];
		if (sensor_power(&sensors[1], true)) {
			scan_bus(&sensors[1]);
			lynx_tlog("lynx_cam: controls: EEPROM 0x50 %s, sensor 0x1a %s\n",
			    i2c_probe_addr(&bus_front, 0x50) ? "ack" : "nack",
			    i2c_probe_addr(&bus_front, SENSOR_ADDR) ? "ack" : "nack");
			if (i2c_read16v8(&bus_front, SENSOR_ADDR, 0x0016, id, 2)) {
				lynx_tlog("lynx_cam: front model 0x%x 0x%x\n", id[0], id[1]);
			} else {
				lynx_tlog("lynx_cam: front model register still unread\n");
			}
			sensor_power(&sensors[1], false);
		}
		camera_fixed_rails_restore();
		return;
	}
	if (asked == 11) {
		uint8_t id[2];
		if (!camera_map_hsi2c2()) {
			return;
		}
		if (sensor_power(&sensors[1], true)) {
			hsi2c_front_init();
			lynx_tlog("lynx_cam: native controls: EEPROM 0x50 %s, sensor 0x1a %s\n",
			    hsi2c_probe_addr(0x50) ? "ack" : "nack",
			    hsi2c_probe_addr(SENSOR_ADDR) ? "ack" : "nack");
			if (hsi2c_read16v8(SENSOR_ADDR, 0x0016, id, 2)) {
				lynx_tlog("lynx_cam: native front model 0x%x 0x%x\n", id[0], id[1]);
			} else {
				lynx_tlog("lynx_cam: native front model register still unread\n");
			}
			sensor_power(&sensors[1], false);
		}
		camera_fixed_rails_restore();
		return;
	}
	if (asked == 10) {
		uint8_t id[2];
		i2c_half_us = 20;
		if (sensor_power(&sensors[1], true)) {
			pin_drive_test(&bus_front);
			scan_bus(&sensors[1]);
			lynx_tlog("lynx_cam: controls: EEPROM 0x50 %s, sensor 0x1a %s\n",
			    i2c_probe_addr(&bus_front, 0x50) ? "ack" : "nack",
			    i2c_probe_addr(&bus_front, SENSOR_ADDR) ? "ack" : "nack");
			if (i2c_read16v8(&bus_front, SENSOR_ADDR, 0x0016, id, 2)) {
				lynx_tlog("lynx_cam: front model 0x%x 0x%x\n", id[0], id[1]);
			} else {
				lynx_tlog("lynx_cam: front model register still unread\n");
			}
			sensor_power(&sensors[1], false);
		}
		i2c_half_us = 5;
		camera_fixed_rails_restore();
		return;
	}
	if (asked == 5) {
		for (unsigned i = 0; i < sizeof(sensors) / sizeof(sensors[0]); i++) {
			sensor_probe(&sensors[i]);
		}
		camera_fixed_rails_restore();
		return;
	}
	if (asked == 6) {
		for (mclk_variant = 0; mclk_variant < 4; mclk_variant++) {
			lynx_tlog("lynx_cam: front probe with mclk variant %u\n", mclk_variant);
			sensor_probe(&sensors[1]);
		}
		mclk_variant = 0;
		camera_fixed_rails_restore();
		return;
	}
	if (asked == 7) {
		for (mclk_variant = 0; mclk_variant < 6; mclk_variant++) {
			final_delay_override = mclk_variant >= 2 ? 10 : 0;
			lynx_tlog("lynx_cam: front probe with clock/power variant %u\n", mclk_variant);
			sensor_probe(&sensors[1]);
		}
		final_delay_override = 0;
		mclk_variant = 0;
		camera_fixed_rails_restore();
		return;
	}
	lynx_tlog("lynx_cam: level %d is not implemented\n", asked);
}
